#ifndef __GAIT_H
#define __GAIT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <math.h>

#define PI_F       3.1415926f   // π
#define FAI        0.5f         // 占空比（摆动相占周期的时间）
#define TS         1.0f         // 周期

#define HEIGHT_MAX 200.0f
#define BASE_HEIGHT 200.0f
#define X_ZERO     20.0f
#define COG_OFFSET 0.0f   // ★ 重心前移补偿量(mm)，根据实际调整
#define PITCH_OFFSET 6.0f   // 后腿加长量(mm)，实测调整	

/* 足端坐标结构体 */
typedef struct {
    float x;  // 前向坐标 (mm)
    float y;  // 垂直坐标 (mm)
} FootPosition;

/* 步态相位状态 */
typedef struct {
    float xSwing;    // 摆动相的x坐标
    float ySwing;    // 摆动相的y坐标
    float xSupport;  // 支撑相的x坐标
    float ySupport;  // 支撑相的y坐标
    float sigma;     // 轨迹生成三角函数中的相位
} GaitPhaseState;

/* 步态模式枚举 */
typedef enum {
    GAIT_STAND = 0,
    GAIT_TROT,
    GAIT_PACE,
    GAIT_BOUND,
    GAIT_WALK,
    GAIT_JUMP,
    GAIT_CHECK
} GaitMode;

/* 全局足端位置 (4条腿) */
extern FootPosition g_footPositions[4];

/* 限制函数 (替代Arduino的constrain) */
static inline float constrainValue(float amt, float low, float high) {
    if (amt < low) return low;
    if (amt > high) return high;
    return amt;
}

/* 函数声明 */
GaitPhaseState gaitGenerator(uint8_t select, uint8_t height, int8_t stride, float t);
void gaitTrot(float t, uint8_t height, int8_t stride);
void gaitPace(float t, uint8_t height, int8_t stride);
void gaitBound(float t, uint8_t height, int8_t stride);
void gaitStand(void);
void gaitModeSelect(GaitMode mode, float t, uint8_t height, int8_t stride);

#ifdef __cplusplus
}
#endif

#endif /* __GAIT_H */
