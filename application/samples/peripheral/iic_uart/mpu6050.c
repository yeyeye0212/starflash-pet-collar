#include "mpu6050.h"
#include "pinctrl.h"
#include "i2c.h"
#include "soc_osal.h"
#include "errcode.h"
#include "osal_debug.h"
#include "cmsis_os2.h"
#include "app_init.h"
#include <stdint.h>
#include <stddef.h>

/* ==================== 硬件配置 ==================== */
#define MPU_I2C_ADDR              0x68
#define MPU_WHO_AM_I_REG          0x75
#define MPU6050_CHIP_ID           0x68
#define MPU6500_CHIP_ID           0x70

#define I2C_BUS_NUM               1
#define MPU_SDA_PIN               15
#define MPU_SCL_PIN               16
#define I2C_MODE_NUM              2
#define I2C_BAUDRATE              100000

/* MPU寄存器 */
#define MPU_REG_SMPLRT_DIV        0x19
#define MPU_REG_CONFIG            0x1A
#define MPU_REG_GYRO_CONFIG       0x1B
#define MPU_REG_ACCEL_CONFIG      0x1C
#define MPU_REG_ACCEL_XOUT_H      0x3B
#define MPU_REG_GYRO_XOUT_H       0x43
#define MPU_REG_PWR_MGMT_1        0x6B

/*
 * 主循环建议每50ms调用一次识别函数，即20Hz。
 * 硬件内部设置为100Hz，并开启DLPF，减少机械振动和高频噪声。
 */
#define MPU_SAMPLE_DIV            9
#define MPU_DLPF_CFG              3

/* ==================== 滤波与识别参数 ==================== */
/*
 * 一阶低通滤波：
 * state += (input - state) / 2^shift
 * ACC shift=2 -> alpha=1/4
 * GYRO shift=2 -> alpha=1/4
 */
#define ACC_FILTER_SHIFT          2
#define GYRO_FILTER_SHIFT         2
#define GYRO_DEADBAND             180

/* 正常重力范围 */
#define GRAVITY_MIN               12000
#define GRAVITY_MAX               21000

/*
 * 以下姿态阈值基于“上电时保持站立”的相对差值。
 * 你的旧代码中趴下约为3100~3500，坐下约为6200~6800，
 * 因此这里做了适当放宽。
 */
#define STAND_DELTA_MAX           1800
#define LIE_DELTA_MIN             2200
#define LIE_DELTA_MAX             5200
#define SIT_DELTA_MIN             5200
#define SIT_DELTA_MAX             9500

/* 静态判断 */
#define STATIC_GYRO_MAX           850
#define STATIC_ACC_STEP_MAX       700

/*
 * 前进/后退检测：
 * 模块站立时X轴主要承受重力，因此默认使用Z轴判断前后运动。
 * MOVE_FORWARD_SIGN=1 表示Z轴动态加速度为正时判前进；
 * 如果测试发现前后相反，只需改成-1。
 */
#define MOVE_AXIS                 2
#define MOVE_FORWARD_SIGN         1

#define MOVE_POSE_MAX             1500
#define MOVE_TRIGGER_THRESHOLD    700
#define MOVE_RELEASE_THRESHOLD    280
#define MOVE_CONFIRM_FRAMES       2
#define MOVE_HOLD_FRAMES          8
#define MOVE_BASE_TRACK_SHIFT     5

/* 防抖帧数，20Hz下4帧约200ms */
#define STATIC_CONFIRM_FRAMES     4
#define UNKNOWN_CONFIRM_FRAMES    6

/* ==================== 原始数据 ==================== */
static int16_t g_acc_raw[3] = {0};
static int16_t g_gyro_raw[3] = {0};
static int32_t g_gyro_offset[3] = {0};
static int16_t g_acc_base[3] = {0};

/* IIR滤波状态，Q8格式 */
static int32_t g_acc_iir_q8[3] = {0};
static int32_t g_gyro_iir_q8[3] = {0};
static uint8_t g_filter_initialized = 0;

/* 公开输出 */
int16_t filt_ax = 0;
int16_t filt_ay = 0;
int16_t filt_az = 0;
int16_t filt_gx = 0;
int16_t filt_gy = 0;
int16_t filt_gz = 0;

int32_t mpu_pose_delta = 0;
int32_t mpu_motion_score = 0;
/* 正数表示前进方向，负数表示后退方向 */
int32_t mpu_move_value = 0;
uint32_t mpu_i2c_error_count = 0;

/* 读取状态 */
static uint8_t g_acc_read_ok = 0;
static uint8_t g_gyro_read_ok = 0;

/* 识别状态 */
static ActionType g_output_action = ACTION_UNKNOWN;
static ActionType g_last_candidate = ACTION_UNKNOWN;
static uint8_t g_candidate_count = 0;
static uint8_t g_forward_count = 0;
static uint8_t g_backward_count = 0;
static uint8_t g_action_hold = 0;
static uint8_t g_move_armed = 1;

/* 前后运动轴的慢速基线，Q8格式 */
static int32_t g_move_base_q8 = 0;

/* 上一帧数据，用于计算运动变化量 */
static int16_t g_prev_ax = 0;
static int16_t g_prev_ay = 0;
static int16_t g_prev_az = 0;
static uint8_t g_prev_acc_valid = 0;

/* ==================== 小工具 ==================== */
static int32_t abs32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static int16_t apply_deadband(int16_t value, int16_t deadband)
{
    if (value > -deadband && value < deadband) {
        return 0;
    }
    return value;
}

/* 64位整数平方根，避免依赖libm */
static uint32_t isqrt_u64(uint64_t value)
{
    uint64_t result = 0;
    uint64_t bit = (uint64_t)1 << 62;

    while (bit > value) {
        bit >>= 2;
    }

    while (bit != 0) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }

    return (uint32_t)result;
}

static int16_t iir_filter_q8(int16_t input, int32_t *state_q8, uint8_t shift)
{
    int32_t target = ((int32_t)input) << 8;
    *state_q8 += (target - *state_q8) >> shift;
    return (int16_t)(*state_q8 >> 8);
}

/* ==================== IO与I2C ==================== */
static errcode_t mpu_i2c_pin_init(void)
{
    errcode_t ret;

    /*
     * 你当前工程中调用该函数后I2C已经验证可用，因此保留。
     * 如果以后发现它影响其他外设，可把全局pin初始化移到系统最早期只调用一次。
     */
    uapi_pin_init();

    ret = uapi_pin_set_mode(MPU_SDA_PIN, I2C_MODE_NUM);
    if (ret != ERRCODE_SUCC) {
        osal_printk("[MPU] IO%d设置I2C模式失败: %d\r\n", MPU_SDA_PIN, ret);
        return ret;
    }
    uapi_pin_set_pull(MPU_SDA_PIN, PIN_PULL_TYPE_UP);

    ret = uapi_pin_set_mode(MPU_SCL_PIN, I2C_MODE_NUM);
    if (ret != ERRCODE_SUCC) {
        osal_printk("[MPU] IO%d设置I2C模式失败: %d\r\n", MPU_SCL_PIN, ret);
        return ret;
    }
    uapi_pin_set_pull(MPU_SCL_PIN, PIN_PULL_TYPE_UP);

    osal_printk("[MPU] IO%d/IO%d I2C引脚配置完成\r\n",
                MPU_SDA_PIN, MPU_SCL_PIN);
    return ERRCODE_SUCC;
}

static errcode_t mpu_i2c_bus_init(void)
{
    errcode_t ret = uapi_i2c_master_init(I2C_BUS_NUM, I2C_BAUDRATE, 0);
    if (ret != ERRCODE_SUCC) {
        osal_printk("[MPU] I2C%d初始化失败: %d\r\n", I2C_BUS_NUM, ret);
        return ret;
    }

    osal_printk("[MPU] I2C%d初始化成功，%dHz\r\n",
                I2C_BUS_NUM, I2C_BAUDRATE);
    return ERRCODE_SUCC;
}

static errcode_t mpu_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t buffer[2] = {reg, value};
    i2c_data_t data = {0};

    data.send_buf = buffer;
    data.send_len = 2;
    data.receive_buf = NULL;
    data.receive_len = 0;

    return uapi_i2c_master_write(I2C_BUS_NUM, MPU_I2C_ADDR, &data);
}

static errcode_t mpu_read_len(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    i2c_data_t data = {0};

    data.send_buf = &reg;
    data.send_len = 1;
    data.receive_buf = buffer;
    data.receive_len = length;

    return uapi_i2c_master_writeread(I2C_BUS_NUM, MPU_I2C_ADDR, &data);
}

static uint8_t mpu_read_reg(uint8_t reg, errcode_t *ret_out)
{
    uint8_t value = 0;
    errcode_t ret = mpu_read_len(reg, &value, 1);

    if (ret_out != NULL) {
        *ret_out = ret;
    }
    return value;
}

/* ==================== 数据读取 ==================== */
void mpu_read_acc(void)
{
    uint8_t buffer[6];
    errcode_t ret = mpu_read_len(MPU_REG_ACCEL_XOUT_H, buffer, 6);

    if (ret != ERRCODE_SUCC) {
        g_acc_read_ok = 0;
        mpu_i2c_error_count++;

        /* 每20次错误打印一次，防止刷屏 */
        if ((mpu_i2c_error_count % 20U) == 1U) {
            osal_printk("[MPU] ACC读取失败: %d, count=%u\r\n",
                        ret, mpu_i2c_error_count);
        }
        return;
    }

    g_acc_raw[0] = (int16_t)(((uint16_t)buffer[0] << 8) | buffer[1]);
    g_acc_raw[1] = (int16_t)(((uint16_t)buffer[2] << 8) | buffer[3]);
    g_acc_raw[2] = (int16_t)(((uint16_t)buffer[4] << 8) | buffer[5]);
    g_acc_read_ok = 1;
}

void mpu_read_gyro(void)
{
    uint8_t buffer[6];
    errcode_t ret = mpu_read_len(MPU_REG_GYRO_XOUT_H, buffer, 6);

    if (ret != ERRCODE_SUCC) {
        g_gyro_read_ok = 0;
        mpu_i2c_error_count++;

        if ((mpu_i2c_error_count % 20U) == 1U) {
            osal_printk("[MPU] GYRO读取失败: %d, count=%u\r\n",
                        ret, mpu_i2c_error_count);
        }
        return;
    }

    g_gyro_raw[0] = (int16_t)(((uint16_t)buffer[0] << 8) | buffer[1]);
    g_gyro_raw[1] = (int16_t)(((uint16_t)buffer[2] << 8) | buffer[3]);
    g_gyro_raw[2] = (int16_t)(((uint16_t)buffer[4] << 8) | buffer[5]);
    g_gyro_read_ok = 1;
}

/* ==================== 滤波 ==================== */
void mpu_update_filter_data(void)
{
    int16_t gyro_corrected[3];

    if (!g_acc_read_ok || !g_gyro_read_ok) {
        return;
    }

    gyro_corrected[0] = (int16_t)((int32_t)g_gyro_raw[0] - g_gyro_offset[0]);
    gyro_corrected[1] = (int16_t)((int32_t)g_gyro_raw[1] - g_gyro_offset[1]);
    gyro_corrected[2] = (int16_t)((int32_t)g_gyro_raw[2] - g_gyro_offset[2]);

    /* 第一次采样直接装载，避免旧版3点均值前两帧被0拉低 */
    if (!g_filter_initialized) {
        g_acc_iir_q8[0] = ((int32_t)g_acc_raw[0]) << 8;
        g_acc_iir_q8[1] = ((int32_t)g_acc_raw[1]) << 8;
        g_acc_iir_q8[2] = ((int32_t)g_acc_raw[2]) << 8;

        g_gyro_iir_q8[0] = ((int32_t)gyro_corrected[0]) << 8;
        g_gyro_iir_q8[1] = ((int32_t)gyro_corrected[1]) << 8;
        g_gyro_iir_q8[2] = ((int32_t)gyro_corrected[2]) << 8;

        g_filter_initialized = 1;
    }

    filt_ax = iir_filter_q8(g_acc_raw[0], &g_acc_iir_q8[0], ACC_FILTER_SHIFT);
    filt_ay = iir_filter_q8(g_acc_raw[1], &g_acc_iir_q8[1], ACC_FILTER_SHIFT);
    filt_az = iir_filter_q8(g_acc_raw[2], &g_acc_iir_q8[2], ACC_FILTER_SHIFT);

    filt_gx = iir_filter_q8(gyro_corrected[0], &g_gyro_iir_q8[0], GYRO_FILTER_SHIFT);
    filt_gy = iir_filter_q8(gyro_corrected[1], &g_gyro_iir_q8[1], GYRO_FILTER_SHIFT);
    filt_gz = iir_filter_q8(gyro_corrected[2], &g_gyro_iir_q8[2], GYRO_FILTER_SHIFT);

    filt_gx = apply_deadband(filt_gx, GYRO_DEADBAND);
    filt_gy = apply_deadband(filt_gy, GYRO_DEADBAND);
    filt_gz = apply_deadband(filt_gz, GYRO_DEADBAND);
}

/* ==================== 初始化与校准 ==================== */
int32_t mpu6050_init(void)
{
    errcode_t ret;
    uint8_t chip_id;
    int32_t gyro_sum[3] = {0};
    int32_t acc_sum[3] = {0};
    uint16_t valid_samples = 0;

    if (mpu_i2c_pin_init() != ERRCODE_SUCC) {
        return -1;
    }
    osal_msleep(10);

    if (mpu_i2c_bus_init() != ERRCODE_SUCC) {
        return -2;
    }
    osal_msleep(200);

    ret = mpu_write_reg(MPU_REG_PWR_MGMT_1, 0x00);
    if (ret != ERRCODE_SUCC) {
        osal_printk("[MPU] 唤醒失败: %d\r\n", ret);
        return -3;
    }
    osal_msleep(100);

    /*
     * 100Hz采样 + DLPF，适合人体/模型动作识别。
     * 旧代码DLPF关闭，机械振动和手抖更容易直接进入识别逻辑。
     */
    if (mpu_write_reg(MPU_REG_SMPLRT_DIV, MPU_SAMPLE_DIV) != ERRCODE_SUCC ||
        mpu_write_reg(MPU_REG_CONFIG, MPU_DLPF_CFG) != ERRCODE_SUCC ||
        mpu_write_reg(MPU_REG_GYRO_CONFIG, 0x00) != ERRCODE_SUCC ||
        mpu_write_reg(MPU_REG_ACCEL_CONFIG, 0x00) != ERRCODE_SUCC) {
        osal_printk("[MPU] 基础寄存器配置失败\r\n");
        return -4;
    }

    chip_id = mpu_read_reg(MPU_WHO_AM_I_REG, &ret);
    if (ret != ERRCODE_SUCC) {
        osal_printk("[MPU] WHO_AM_I读取失败: %d\r\n", ret);
        return -5;
    }

    if (chip_id == MPU6050_CHIP_ID) {
        osal_printk("[MPU] 检测到MPU6050，ID=0x%02X\r\n", chip_id);
    } else if (chip_id == MPU6500_CHIP_ID) {
        osal_printk("[MPU] 检测到MPU6500/兼容芯片，ID=0x%02X\r\n", chip_id);
    } else {
        osal_printk("[MPU] 不支持的WHO_AM_I=0x%02X\r\n", chip_id);
        return -6;
    }

    osal_printk("===== MPU校准：请保持站立姿势并完全静止 =====\r\n");

    /* 给芯片和DLPF一点稳定时间 */
    osal_msleep(800);

    /* 丢弃前50组 */
    for (uint16_t i = 0; i < 50; i++) {
        mpu_read_acc();
        mpu_read_gyro();
        osal_msleep(5);
    }

    /* 采集300组，约1.5秒 */
    for (uint16_t i = 0; i < 300; i++) {
        mpu_read_acc();
        mpu_read_gyro();

        if (!g_acc_read_ok || !g_gyro_read_ok) {
            osal_msleep(5);
            continue;
        }

        gyro_sum[0] += g_gyro_raw[0];
        gyro_sum[1] += g_gyro_raw[1];
        gyro_sum[2] += g_gyro_raw[2];

        acc_sum[0] += g_acc_raw[0];
        acc_sum[1] += g_acc_raw[1];
        acc_sum[2] += g_acc_raw[2];
        valid_samples++;

        osal_msleep(5);
    }

    if (valid_samples < 250) {
        osal_printk("[MPU] 校准有效样本不足: %u\r\n", valid_samples);
        return -7;
    }

    g_gyro_offset[0] = gyro_sum[0] / valid_samples;
    g_gyro_offset[1] = gyro_sum[1] / valid_samples;
    g_gyro_offset[2] = gyro_sum[2] / valid_samples;

    g_acc_base[0] = (int16_t)(acc_sum[0] / valid_samples);
    g_acc_base[1] = (int16_t)(acc_sum[1] / valid_samples);
    g_acc_base[2] = (int16_t)(acc_sum[2] / valid_samples);

    g_move_base_q8 = ((int32_t)g_acc_base[MOVE_AXIS]) << 8;

    /* 清空滤波和识别状态 */
    g_filter_initialized = 0;
    g_prev_acc_valid = 0;
    mpu_reset_action_state();

    osal_printk("[MPU] 校准完成\r\n");
    osal_printk("[MPU] gyro offset: %d %d %d\r\n",
                (int)g_gyro_offset[0],
                (int)g_gyro_offset[1],
                (int)g_gyro_offset[2]);
    osal_printk("[MPU] stand acc base: %d %d %d\r\n",
                g_acc_base[0], g_acc_base[1], g_acc_base[2]);

    return 0;
}

/* ==================== 动作识别 ==================== */
void mpu_reset_action_state(void)
{
    g_output_action = ACTION_UNKNOWN;
    g_last_candidate = ACTION_UNKNOWN;
    g_candidate_count = 0;
    g_forward_count = 0;
    g_backward_count = 0;
    g_action_hold = 0;
    g_move_armed = 1;
    mpu_move_value = 0;
}

static ActionType debounce_candidate(ActionType candidate)
{
    uint8_t required_frames;

    if (candidate == g_last_candidate) {
        if (g_candidate_count < 255) {
            g_candidate_count++;
        }
    } else {
        g_last_candidate = candidate;
        g_candidate_count = 1;
    }

    if (candidate == ACTION_UNKNOWN) {
        required_frames = UNKNOWN_CONFIRM_FRAMES;
    } else if (candidate == ACTION_FORWARD ||
               candidate == ACTION_BACKWARD) {
        required_frames = MOVE_CONFIRM_FRAMES;
    } else {
        required_frames = STATIC_CONFIRM_FRAMES;
    }

    if (g_candidate_count >= required_frames) {
        g_output_action = candidate;
    }

    return g_output_action;
}

ActionType mpu_recognize_action(void)
{
    int32_t dax;
    int32_t day;
    int32_t daz;
    uint64_t pose_delta_sq;
    uint64_t acc_mag_sq;
    uint32_t acc_mag;
    int32_t gyro_total;
    int32_t acc_step = 0;
    int32_t move_axis_value;
    int32_t move_base;
    int32_t move_signal;
    uint8_t normal_gravity;
    uint8_t is_still;
    uint8_t near_stand;
    ActionType stable_pose = ACTION_UNKNOWN;
    ActionType candidate = ACTION_UNKNOWN;

    if (!g_filter_initialized || !g_acc_read_ok || !g_gyro_read_ok) {
        return ACTION_UNKNOWN;
    }

    dax = (int32_t)filt_ax - g_acc_base[0];
    day = (int32_t)filt_ay - g_acc_base[1];
    daz = (int32_t)filt_az - g_acc_base[2];

    pose_delta_sq =
        (uint64_t)((int64_t)dax * dax) +
        (uint64_t)((int64_t)day * day) +
        (uint64_t)((int64_t)daz * daz);

    mpu_pose_delta = (int32_t)isqrt_u64(pose_delta_sq);

    acc_mag_sq =
        (uint64_t)((int64_t)filt_ax * filt_ax) +
        (uint64_t)((int64_t)filt_ay * filt_ay) +
        (uint64_t)((int64_t)filt_az * filt_az);

    acc_mag = isqrt_u64(acc_mag_sq);

    gyro_total =
        abs32(filt_gx) +
        abs32(filt_gy) +
        abs32(filt_gz);

    if (g_prev_acc_valid) {
        acc_step =
            abs32((int32_t)filt_ax - g_prev_ax) +
            abs32((int32_t)filt_ay - g_prev_ay) +
            abs32((int32_t)filt_az - g_prev_az);
    }

    g_prev_ax = filt_ax;
    g_prev_ay = filt_ay;
    g_prev_az = filt_az;
    g_prev_acc_valid = 1;

    mpu_motion_score = gyro_total + acc_step;

    normal_gravity =
        (acc_mag >= GRAVITY_MIN) &&
        (acc_mag <= GRAVITY_MAX);

    is_still =
        (gyro_total <= STATIC_GYRO_MAX) &&
        (acc_step <= STATIC_ACC_STEP_MAX);

    near_stand = (mpu_pose_delta <= MOVE_POSE_MAX);

    /* 先识别稳定姿态 */
    if (normal_gravity && is_still) {
        if (mpu_pose_delta <= STAND_DELTA_MAX) {
            stable_pose = ACTION_STAND;
        } else if (mpu_pose_delta >= LIE_DELTA_MIN &&
                   mpu_pose_delta < LIE_DELTA_MAX) {
            stable_pose = ACTION_LIE;
        } else if (mpu_pose_delta >= SIT_DELTA_MIN &&
                   mpu_pose_delta <= SIT_DELTA_MAX) {
            stable_pose = ACTION_SIT;
        }
    }

    /*
     * 稳定站立时缓慢跟踪运动轴基线。
     * 这样可抵消温漂和轻微安装偏差，但运动期间不会追着信号跑。
     */
    if (stable_pose == ACTION_STAND) {
        if (MOVE_AXIS == 0) {
            move_axis_value = filt_ax;
        } else if (MOVE_AXIS == 1) {
            move_axis_value = filt_ay;
        } else {
            move_axis_value = filt_az;
        }

        g_move_base_q8 +=
            ((((int32_t)move_axis_value) << 8) - g_move_base_q8)
            >> MOVE_BASE_TRACK_SHIFT;
    }

    if (MOVE_AXIS == 0) {
        move_axis_value = filt_ax;
    } else if (MOVE_AXIS == 1) {
        move_axis_value = filt_ay;
    } else {
        move_axis_value = filt_az;
    }

    move_base = g_move_base_q8 >> 8;
    move_signal = move_axis_value - move_base;

    /*
     * 统一方向：
     * mpu_move_value > 0 表示前进方向；
     * mpu_move_value < 0 表示后退方向。
     */
    mpu_move_value = move_signal * MOVE_FORWARD_SIGN;

    /* 动态动作输出保持，防止减速阶段立刻被判成反方向 */
    if (g_action_hold > 0) {
        g_action_hold--;
        return g_output_action;
    }

    /*
     * 必须先回到接近零的区域，才允许识别下一次移动。
     * 这是为了避免一次前进的减速冲击又被识别成后退。
     */
    if (abs32(mpu_move_value) <= MOVE_RELEASE_THRESHOLD) {
        g_move_armed = 1;
        g_forward_count = 0;
        g_backward_count = 0;
    }

    /*
     * 只在接近站立姿态、重力模长正常时区分前进和后退。
     * 趴下、坐下及大幅倾斜过程不会触发移动动作。
     */
    if (g_move_armed && near_stand && normal_gravity) {
        if (mpu_move_value >= MOVE_TRIGGER_THRESHOLD) {
            if (g_forward_count < 255) {
                g_forward_count++;
            }
            g_backward_count = 0;

            if (g_forward_count >= MOVE_CONFIRM_FRAMES) {
                g_output_action = ACTION_FORWARD;
                g_action_hold = MOVE_HOLD_FRAMES;
                g_move_armed = 0;
                g_forward_count = 0;
                return g_output_action;
            }
        } else if (mpu_move_value <= -MOVE_TRIGGER_THRESHOLD) {
            if (g_backward_count < 255) {
                g_backward_count++;
            }
            g_forward_count = 0;

            if (g_backward_count >= MOVE_CONFIRM_FRAMES) {
                g_output_action = ACTION_BACKWARD;
                g_action_hold = MOVE_HOLD_FRAMES;
                g_move_armed = 0;
                g_backward_count = 0;
                return g_output_action;
            }
        } else {
            g_forward_count = 0;
            g_backward_count = 0;
        }
    } else if (!near_stand) {
        g_forward_count = 0;
        g_backward_count = 0;
    }

    candidate = stable_pose;
    return debounce_candidate(candidate);
}

/* ==================== 独立测试任务 ==================== */
static void *mpu_task(const char *arg)
{
    unused(arg);

    if (mpu6050_init() != 0) {
        osal_printk("[MPU] 初始化失败，测试任务退出\r\n");
        return NULL;
    }

    while (1) {
        mpu_read_acc();
        mpu_read_gyro();
        mpu_update_filter_data();

        ActionType action = mpu_recognize_action();

        osal_printk(
            "ACC:%d %d %d | GYRO:%d %d %d | DELTA:%d MOT:%d MOVE:%d ACT:%d ERR:%u\r\n",
            filt_ax, filt_ay, filt_az,
            filt_gx, filt_gy, filt_gz,
            (int)mpu_pose_delta,
            (int)mpu_motion_score,
            (int)mpu_move_value,
            action,
            mpu_i2c_error_count);

        osal_msleep(50);
    }

    return NULL;
}

void mpu_entry(void)
{
    osal_task *task_handle = NULL;

    osal_kthread_lock();
    task_handle = osal_kthread_create(
        (osal_kthread_handler)mpu_task,
        0,
        "MpuTask",
        0x1400);

    if (task_handle != NULL) {
        osal_kthread_set_priority(task_handle, (osPriority_t)17);
        osal_kfree(task_handle);
    }

    osal_kthread_unlock();
}
