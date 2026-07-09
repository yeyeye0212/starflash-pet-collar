#ifndef MPU6050_H
#define MPU6050_H

#include "common_def.h"
#include <stdint.h>

/*
 * 动作编号：
 * 0 前进
 * 1 后退
 * 2 坐下
 * 3 站立
 * 4 趴下
 * 5 未知/过渡姿态
 */
typedef enum {
    ACTION_FORWARD  = 0,
    ACTION_BACKWARD = 1,
    ACTION_SIT      = 2,
    ACTION_STAND    = 3,
    ACTION_LIE      = 4,
    ACTION_UNKNOWN  = 5
} ActionType;

extern int16_t filt_ax, filt_ay, filt_az;
extern int16_t filt_gx, filt_gy, filt_gz;

extern int32_t mpu_pose_delta;
extern int32_t mpu_motion_score;
extern int32_t mpu_move_value;      /* 正数前进，负数后退 */
extern uint32_t mpu_i2c_error_count;

int32_t mpu6050_init(void);
void mpu_read_acc(void);
void mpu_read_gyro(void);
void mpu_update_filter_data(void);
ActionType mpu_recognize_action(void);
void mpu_reset_action_state(void);
void mpu_entry(void);

#endif
