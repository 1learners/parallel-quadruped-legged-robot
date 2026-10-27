#include "main.h"
#include "Gait.h"
#include "Kinematics.h"
#include "cybergear.h"
#include "Robot_control.h"
#include "pc_communication.h"

#define SWING_KP    12.0f   // 摆动相：较软，快速跟踪
#define SWING_KD    0.5f
#define STANCE_KP   30.0f   // 支撑相：较硬，承载体重
#define STANCE_KD   1.5f

/* 全局变量 */
static float g_gaitPhase = 0.0f;  // 步态相位
static GaitMode g_currentGait = GAIT_STAND;

RobotControlParams g_robotCtrl = {
    .gaitMode        = GAIT_STAND,
    .state           = ROBOT_STATE_INIT,
    .controlFrequency = 200.0f,
    .gaitFrequency   = 1.0f,
    .gaitHeight      = 60,
    .gaitStride      = 80,
    .lastControlTime = 0
};

/* 电机ID映射: [左前α, 左前β, 右前α, 右前β, 左后α, 左后β, 右后α, 右后β] */
const uint8_t g_motorIDMap[8] = {1, 2, 3, 4, 5, 6, 7, 8};

/* 关节角度到电机位置的转换系数 (需要根据实际机械设计调整) */
//经过实际实验发现不需要乘减速比
const float g_jointToMotorGain[8] = {
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f
};

/* 关节零点偏移 (度) */
const float g_jointZeroOffset[8] = {
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};

/**
  * @brief  机器人初始化
  */
void Robot_Init(void)
{	
   for (int i = 0; i < 8; i++) {
        Init_Cyber(&Motors[i], g_motorIDMap[i]);

        Stop_Cyber(&Motors[i], 1);
        HAL_Delay(50);

        // ★ 不再设置 Position_mode，运控模式不需要设 RunMode
        Set_Cyber_ZeroPos(&Motors[i]);
        HAL_Delay(50);
    }

    HAL_Delay(500);

    for (int i = 0; i < 8; i++) {
        Start_Cyber(&Motors[i]);
        HAL_Delay(50);
    }

    // 站立初始化（用运控模式发送）
    g_currentGait = GAIT_STAND;
    g_gaitPhase = 0.0f;
    gaitStand();
    inverseKinematics(g_footPositions[0], g_footPositions[1],
                      g_footPositions[2], g_footPositions[3]);

    for (int i = 0; i < 8; i++) {
        float deg = g_jointAngles[i] * 180.0f / PI_F;
        float pos = JointAngleToMotorPosition(deg, i);
        Cyber_ControlMode(&Motors[g_motorIDMap[i] - 1],
                          0.0f,    // torque_ff: 无前馈
                          0.0f,    // vel_des: 站立速度为0
                          pos,     // pos_des: 目标角度(度)
                          30.0f,   // kp: 站立时较硬
                          1.0f);   // kd: 适度阻尼
        HAL_Delay(20);
    }
    HAL_Delay(500);
}

/**
  * @brief  关节角度转换为电机位置
  * @param  jointAngle: 关节角度 (度)
  * @param  jointIndex: 关节索引 (0-7)
  * @retval 电机目标位置 (度)
  */
float JointAngleToMotorPosition(float jointAngle, uint8_t jointIndex)
{
    // 基本转换公式: 电机角度 = (关节角度 + 零点偏移) * 增益
    // 注意: 需要考虑减速比、运动方向等
    float motorAngle = (jointAngle + g_jointZeroOffset[jointIndex]) * g_jointToMotorGain[jointIndex];
    
    // 限制电机角度范围 (例如: -180° ~ 180°)
    motorAngle = constrainValue(motorAngle, -90, 90);
    
    return motorAngle;
}

/**
  * @brief  机器人步态控制任务 (应在定时中断中调用)
  * @param  dt: 时间增量 (秒)
  */
void Robot_Gait_Task(float dt)
{
     static uint8_t sendGroup = 0;

    g_gaitPhase += dt;
    if (g_gaitPhase > TS) g_gaitPhase -= TS;

    gaitModeSelect(g_currentGait, g_gaitPhase, 60, 80);

    inverseKinematics(g_footPositions[0], g_footPositions[1],
                      g_footPositions[2], g_footPositions[3]);

    for (int i = 0; i < 8; i++) {
        if (isnan(g_jointAngles[i]) || isinf(g_jointAngles[i])) {
            Robot_EmergencyStop();
            return;
        }
    }

    // 判断每条腿是摆动相还是支撑相
    // Trot: 前半周期 leg0,3 摆动 / leg1,2 支撑; 后半周期反过来
    uint8_t swingLeg[4];
    if (g_gaitPhase <= TS * FAI) {
        swingLeg[0] = 1; swingLeg[1] = 0; swingLeg[2] = 0; swingLeg[3] = 1;
    } else {
        swingLeg[0] = 0; swingLeg[1] = 1; swingLeg[2] = 1; swingLeg[3] = 0;
    }

    uint8_t start = sendGroup * 2;
    for (int i = start; i < start + 2; i++) {
        float jointAngleDeg = g_jointAngles[i] * 180.0f / PI_F;
        float motorPosition = JointAngleToMotorPosition(jointAngleDeg, i);

        // 根据腿的相位选择 kp/kd
        uint8_t legIndex = i / 2;  // 关节0,1→腿0; 关节2,3→腿1; ...
        float kp, kd;
        if (swingLeg[legIndex]) {
            kp = SWING_KP;
            kd = SWING_KD;
        } else {
            kp = STANCE_KP;
            kd = STANCE_KD;
        }

        uint32_t t0 = HAL_GetTick();
        while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) {
            if (HAL_GetTick() - t0 > 3) break;
        }

        Cyber_ControlMode(&Motors[g_motorIDMap[i] - 1],
                          0.0f,          // torque_ff
                          0.0f,          // vel_des（位置跟踪时设0）
                          motorPosition, // pos_des (度)
                          kp,            // 刚度
                          kd);           // 阻尼
    }

    sendGroup = (sendGroup + 1) % 4;
}

/**
  * @brief  设置步态模式
  * @param  mode: 步态模式
  */
void Robot_SetGaitMode(GaitMode mode)
{
    g_currentGait = mode;
    g_gaitPhase = 0.0f;  // 重置相位
}

/**
  * @brief  机器人停止 (急停)
  */
void Robot_EmergencyStop(void)
{
    for (int i = 0; i < 8; i++) {
        Stop_Cyber(&Motors[i], 1);  // 停止并清除错误
    }
}
