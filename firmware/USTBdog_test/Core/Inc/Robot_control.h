#ifndef __ROBOT_CONTROL_H
#define __ROBOT_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

/* 包含必要的头文件 */
#include "main.h"
#include "Gait.h"
#include "Kinematics.h"
#include "cybergear.h"

/* 电机配置 */
#define MOTOR_COUNT 8

/* 机器人状态枚举 */
typedef enum {
    ROBOT_STATE_INIT = 0,
    ROBOT_STATE_STAND,
    ROBOT_STATE_TROT,
    ROBOT_STATE_PACE,
    ROBOT_STATE_BOUND,
    ROBOT_STATE_ERROR,
    ROBOT_STATE_EMERGENCY_STOP
} RobotState;

/* 机器人控制参数结构体 */
typedef struct {
    GaitMode gaitMode;          // 当前步态模式
    RobotState state;           // 当前机器人状态
    float controlFrequency;     // 控制频率 (Hz)
    float gaitFrequency;        // 步态频率 (Hz)
    uint8_t gaitHeight;         // 步态抬腿高度 (0-60)
    int8_t gaitStride;          // 步态步幅 (-50~50)
    uint32_t lastControlTime;   // 上次控制时间戳
} RobotControlParams;

/* 全局外部声明 */
extern RobotControlParams g_robotCtrl;    // 机器人控制参数
extern const uint8_t g_motorIDMap[MOTOR_COUNT];  // 电机ID映射

/* 关节角度到电机位置转换系数 (需根据实际机械设计调整) */
extern const float g_jointToMotorGain[MOTOR_COUNT];
extern const float g_jointZeroOffset[MOTOR_COUNT];

/* 机器人初始化函数 */
void Robot_Init(void);

/* 机器人控制任务 (应在定时中断或主循环中调用) */
void Robot_Gait_Task(float dt);

/* 设置步态模式 */
void Robot_SetGaitMode(GaitMode mode);

/* 设置步态参数 */
void Robot_SetGaitParams(float freq, uint8_t height, int8_t stride);

/* 机器人停止 (急停) */
void Robot_EmergencyStop(void);

/* 恢复机器人运行 */
void Robot_Resume(void);

/* 获取机器人当前状态 */
RobotState Robot_GetState(void);

/* 获取电机状态 */
uint8_t Robot_GetMotorError(uint8_t motorIndex);

/* 关节角度转换为电机位置 */
float JointAngleToMotorPosition(float jointAngle, uint8_t jointIndex);

/* 安全位置限制函数 */
float Robot_SafePositionLimit(float position, uint8_t jointIndex);

/* 状态检查函数 */
uint8_t Robot_CheckStatus(void);

#ifdef __cplusplus
}
#endif

#endif /* __ROBOT_CONTROL_H */
