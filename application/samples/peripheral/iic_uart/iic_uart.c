#include "pinctrl.h"
#include "soc_osal.h"
#include "i2c.h"
#include "uart.h"
#include "osal_debug.h"
#include "cmsis_os2.h"
#include "app_init.h"
#include "sle_uart_server.h"
#include "errcode.h"
#include "mpu6050.h"
#include "dfplayer.h"
#include <string.h>
#include <stdio.h>

#define TASK_STACK 0x2000
#define TASK_PRIORITY ((osPriority_t)17)
#define TASK_SCAN_MS 50

/* SLE就绪等待计数：3秒 = 3000ms / 50ms = 60次循环 */
#define SLE_READY_CNT 60

static volatile uint8_t g_sle_ready = 0;
static uint32_t g_sle_wait_cnt = 0;
static ActionType g_last_action = ACTION_UNKNOWN; // 姿态防抖

/* ================= 核心：星闪接收回调（指令解析+打印） ================= */
void sle_server_rx_print(uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0)
    {
        return;
    }

    osal_printk("[SLE RECV] %.*s\r\n", len, data);
    const char *cmd = (const char *)data;

    // ---------- 1. 音量指令：Vol:数字（0-100百分比） ----------
    if (len >= 4 && strncmp(cmd, "Vol:", 4) == 0)
    {
        uint8_t vol_pct = 0;
        for (uint16_t i = 4; i < len; i++)
        {
            if (cmd[i] >= '0' && cmd[i] <= '9')
            {
                vol_pct = vol_pct * 10 + (cmd[i] - '0');
            }
            else
            {
                break;
            }
        }
        // 百分比 0-100 → DFPlayer音量 0-30 线性换算
        uint8_t vol_actual = (vol_pct * 30) / 100;
        if (vol_actual > 30)
            vol_actual = 30;

        dfplayer_set_volume(vol_actual);
        dfplayer_play_track(6);
        osal_printk("[DFP] 音量: %d%% → 等级%d\r\n", vol_pct, vol_actual);
        return;
    }

    // ---------- 2. 播放指令：Play:Music 数字（曲目1-5） ----------
    if (len >= 11 && strncmp(cmd, "Play:Music ", 11) == 0)
    {
        uint8_t track = 0;
        for (uint16_t i = 11; i < len; i++)
        {
            if (cmd[i] >= '0' && cmd[i] <= '9')
            {
                track = track * 10 + (cmd[i] - '0');
            }
            else
            {
                break;
            }
        }

        if (track >= 1 && track <= 5)
        {
            dfplayer_play_track(track);
            osal_printk("[DFP] 播放曲目: %d\r\n", track);
        }
        else
        {
            osal_printk("[DFP] 无效曲目编号\r\n");
        }
        return;
    }
}

/* ================= SLE安全发送封装 ================= */
static void sle_send_safe(uint8_t cmd)
{
    char buf[16];

    if (!g_sle_ready)
    {
        osal_printk("[SLE] stack not ready\r\n");
        return;
    }
    if (!sle_uart_client_is_connected())
    {
        osal_printk("[SLE] client not connected\r\n");
        return;
    }

    snprintf(buf, sizeof(buf), "pos%d\r\n", cmd);

    errcode_t ret = sle_uart_server_send_report_by_handle(
        (uint8_t *)buf,
        strlen(buf));

    if (ret != ERRCODE_SUCC)
    {
        osal_printk("[SLE] send fail\r\n");
    }
    else
    {
        osal_printk("[SLE] send ok: pos%d\r\n", cmd);
    }
}

/* ================= 主任务 ================= */
static void *task_entry(void *arg)
{
    (void)arg;
    ActionType curr_action;

    osal_printk("\r\n===== 宠物端主程序启动 =====\r\n");

    // MPU6050初始化（硬件I2C1，GPIO15=SDA GPIO16=SCL）
    int32_t mpu_ret = mpu6050_init();

    if (mpu_ret != 0)
    {
        osal_printk("[MPU6050] init FAIL, check wiring\r\n");
    }
    else
    {
        osal_printk("[MPU6050] init OK\r\n");
    }

    // DFPlayer音频模块初始化（UART2，GPIO8=TX GPIO7=RX）
    uint32_t dfp_ret = dfplayer_init();
    if (dfp_ret != ERRCODE_SUCC)
    {
        osal_printk("[DFPlayer] init FAIL\r\n");
    }
    else
    {
        osal_printk("[DFPlayer] init OK\r\n");
    }

    // 上电测试播放第1首
    osal_msleep(500);
    dfplayer_set_volume(25);
    osal_msleep(200);
    dfplayer_play_track(1);
    osal_printk("[DFP TEST] 手动触发播放第1首\r\n");
    osal_printk("[READY] MPU posture detect start\r\n");
        int8_t print_cnt = 0;
    while (1)
    {
        osal_msleep(TASK_SCAN_MS);
        // 1. MPU6050始终采样，不受星闪状态影响
        mpu_read_acc();
        mpu_read_gyro();
        mpu_update_filter_data();
        curr_action = mpu_recognize_action();

        // TASK_SCAN_MS = 50ms，每4次打印一次，即约200ms
        print_cnt++;
        if (print_cnt >= 4)
        {
            print_cnt = 0;

            osal_printk(
                "[MPU DATA] ACC:%d %d %d | GYRO:%d %d %d | ACT:%d\r\n",
                filt_ax,
                filt_ay,
                filt_az,
                filt_gx,
                filt_gy,
                filt_gz,
                curr_action);
        }
        // 等待星闪协议栈就绪
        if (g_sle_ready == 0)
        {
            g_sle_wait_cnt++;
            if (g_sle_wait_cnt >= SLE_READY_CNT)
            {
                g_sle_ready = 1;
                osal_printk("[SLE] stack ready, adv start\r\n");
            }
            continue;
        }

        // MPU6050采样+滤波+姿态识别
        mpu_read_acc();
        mpu_read_gyro();
        mpu_update_filter_data();
        curr_action = mpu_recognize_action();

        // 姿态变化时才发送，减少无效刷新
        if (curr_action != g_last_action && curr_action != ACTION_UNKNOWN)
        {
            g_last_action = curr_action;
            sle_send_safe((uint8_t)curr_action);
        }
    }

    return NULL;
}

/* ================= 任务入口 ================= */
static void app_init(void)
{
    osThreadAttr_t attr = {0};

    attr.name = "I2cUartTask";
    attr.stack_size = TASK_STACK;
    attr.priority = TASK_PRIORITY;

    osThreadNew((osThreadFunc_t)task_entry, NULL, &attr);
}

#ifdef CONFIG_SAMPLE_SUPPORT_IIC_UART
app_run(app_init);
#endif