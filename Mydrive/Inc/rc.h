#ifndef RC_H
#define RC_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    RC_AIL  = 0, RC_ELE  = 1, RC_THR  = 2, RC_RUD  = 3,
    RC_AUX1 = 4, RC_AUX2 = 5, RC_AUX3 = 6, RC_AUX4 = 7,
} RcChannelIdx;

/* 油门解锁判据（归一化域，随标定宏一起生效，不受端点偏差影响） */
#define RC_THROTTLE_ARM_MAX     0.10f   /* 标准油门：最低位 10% 行程内 */

#ifdef FEATURE_ALT_ASSIST
/* 回中油门：辅助层以"回中=定高/怠速"工作，解锁 = 归一化油门处于回中窗口 */
#define RC_THR_ARM_WIN_LO_N     0.40f
#define RC_THR_ARM_WIN_HI_N     0.60f
#else
/* 标准油门：解锁 = 归一化油门处于最低位 */
#define RC_THR_ARM_WIN_LO_N     0.00f
#define RC_THR_ARM_WIN_HI_N     RC_THROTTLE_ARM_MAX
#endif

/* ---- 通道标定（参考 ArduPilot RCn_MIN/TRIM/MAX/DZ、Betaflight midrc/rxrange）----
 * 标称端点只用于归一化：超出部分由限幅吸收，回中偏差由死区吸收。
 * 若实测回中不是 1500、或端点不是 1000/2000，按实测值改这三个宏即可。 */
#define RC_CAL_MIN_US   1000u
#define RC_CAL_MID_US   1500u
#define RC_CAL_MAX_US   2000u
#define RC_STICK_DZ_ND  0.05f   /* 摇杆回中死区（归一化，满行程的 5%） */

/** 油门归一化 [0,1]（rc.c NormThr 复用，保证与摇杆归一化同源） */
static inline float Rc_ThrottleNorm(uint16_t us)
{
    float v = (float)((int32_t)us - (int32_t)RC_CAL_MIN_US)
            / (float)((int32_t)RC_CAL_MAX_US - (int32_t)RC_CAL_MIN_US);
    if (v < 0.0f) { v = 0.0f; }
    if (v > 1.0f) { v = 1.0f; }
    return v;
}

void Rc_Init(void);
void Rc_TaskStep(void);

#endif
