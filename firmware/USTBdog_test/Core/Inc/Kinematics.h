#ifndef __KINEMATICS_H
#define __KINEMATICS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "Gait.h"

/* 机械腿杆长定义 (单位: mm) */
#define L1     90.0f
#define L2     160.0f
#define L3     160.0f
#define L4     90.0f
#define L5     80.0f

/* 关节角度结构体 (弧度) */
typedef struct {
    float alphaLeft;    // 左腿α角度
    float betaLeft;     // 左腿β角度
    float alphaRight;   // 右腿α角度
    float betaRight;    // 右腿β角度
} JointAngles;

/* 8个关节的最终角度 (度) */
extern float g_jointAngles[8];

/* 函数声明 */
void inverseKinematics(FootPosition leftFront, FootPosition rightFront,
                      FootPosition leftBack, FootPosition rightBack);
void calculateLegIK(float footX, float footY, uint8_t isLeftLeg, 
                          float *alpha, float *beta);

#ifdef __cplusplus
}
#endif

#endif /* __KINEMATICS_H */
