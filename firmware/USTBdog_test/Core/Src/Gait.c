#include "Gait.h"
#include "Kinematics.h"   // 需要访问 L1~L5 等连杆参数

/* 全局足端位置数组: [0]左前, [1]右前, [2]左后, [3]右后 */
FootPosition g_footPositions[4] = {
    {0.0f, BASE_HEIGHT},  // 左前腿初始位置
    {0.0f, BASE_HEIGHT},  // 右前腿初始位置  
    {0.0f, BASE_HEIGHT},  // 左后腿初始位置
    {0.0f, BASE_HEIGHT}   // 右后腿初始位置
};

/* 内部函数：检查足端位置是否在逆运动学可解范围内 */
//static uint8_t isFootPosValid(FootPosition pos)
//{
//    float x = pos.x;
//    float y = pos.y;
//    
//    // 粗略的工作空间检查（基于连杆长度和关节限位）
//    float r_min = fabsf(L1 - L2);          // 最小伸展半径
//    float r_max = L1 + L2 - 5.0f;          // 最大伸展半径（留余量）
//    float r = sqrtf(x*x + y*y);
//    
//    if (r < r_min || r > r_max) return 0;
//    
//    // 避免逆运动学中根号内为负（简单预判）
//    // 实际逆解中会有更复杂的判别，这里只做基本过滤
//    return 1;
//}

/* 将足端位置约束到安全范围内 */
static FootPosition clampFootPos(FootPosition pos)
{
    // 简单限幅，确保逆解可算
    pos.x = constrainValue(pos.x, -L1 - L2 + 10, L1 + L2 - 10);
    pos.y = constrainValue(pos.y, 40.0f, L1 + L2 - 10);
    return pos;
}

/**
  * @brief  步态相位生成器
  * @param  select: 0-前半周期, 1-后半周期
  * @param  height: 抬腿高度 (0~HEIGHT_VARIATION_MAX)
  * @param  stride: 步幅 (-STRIDE_MAX ~ STRIDE_MAX)
  * @param  t: 当前时间相位 (0~TS)
  * @retval GaitPhaseState结构体
  */
GaitPhaseState gaitGenerator(uint8_t select, uint8_t height, int8_t stride, float t)
{
    GaitPhaseState phaseState;
    
    if (select == 0) {
        // 前半周期轨迹生成
        phaseState.sigma = 2.0f * PI_F * t / (FAI * TS);
    } else {
        // 后半周期轨迹生成
        phaseState.sigma = 2.0f * PI_F * (t - FAI * TS) / (FAI * TS);
    }

    // 摆动相轨迹
    phaseState.xSwing = stride * ((phaseState.sigma - sinf(phaseState.sigma)) / (2.0f * PI_F)) - stride / 2.0f;
    phaseState.ySwing = HEIGHT_MAX - height * (1.0f - cosf(phaseState.sigma)) / 2.0f;
    
    // 支撑相轨迹
    phaseState.ySupport = HEIGHT_MAX;
    phaseState.xSupport = stride / 2.0f - stride * ((phaseState.sigma - sinf(phaseState.sigma)) / (2.0f * PI_F));
    
    return phaseState;
}

/**
  * @brief  对角小跑步态 (Trot)
  */
void gaitTrot(float t, uint8_t height, int8_t stride)
{
    GaitPhaseState phaseState;
    FootPosition rawPos;
    
    if (t <= TS * FAI) {
        phaseState = gaitGenerator(0, height, stride, t);
        
        // 左前腿 - 摆动
        rawPos.x = phaseState.xSwing + X_ZERO - COG_OFFSET;
        rawPos.y = phaseState.ySwing;
        g_footPositions[0] = clampFootPos(rawPos);
        
        // 右前腿 - 支撑
        rawPos.x = phaseState.xSupport + X_ZERO - COG_OFFSET;
        rawPos.y = phaseState.ySupport;
        g_footPositions[1] = clampFootPos(rawPos);
        
        // 左后腿 - 支撑
        rawPos.x = phaseState.xSupport + X_ZERO - COG_OFFSET;
        rawPos.y = phaseState.ySupport + PITCH_OFFSET;
        g_footPositions[2] = clampFootPos(rawPos);
        
        // 右后腿 - 摆动
        rawPos.x = phaseState.xSwing + X_ZERO - COG_OFFSET;
        rawPos.y = phaseState.ySwing + PITCH_OFFSET;
        g_footPositions[3] = clampFootPos(rawPos);
    } 
    else if (t > TS * FAI && t <= TS) {
        phaseState = gaitGenerator(1, height, stride, t);
        
        // 左前腿 - 支撑
        rawPos.x = phaseState.xSupport + X_ZERO - COG_OFFSET;
        rawPos.y = phaseState.ySupport;
        g_footPositions[0] = clampFootPos(rawPos);
        
        // 右前腿 - 摆动
        rawPos.x = phaseState.xSwing + X_ZERO - COG_OFFSET;
        rawPos.y = phaseState.ySwing;
        g_footPositions[1] = clampFootPos(rawPos);
        
        // 左后腿 - 摆动
        rawPos.x = phaseState.xSwing + X_ZERO - COG_OFFSET;
        rawPos.y = phaseState.ySwing + PITCH_OFFSET;
        g_footPositions[2] = clampFootPos(rawPos);
        
        // 右后腿 - 支撑
        rawPos.x = phaseState.xSupport + X_ZERO - COG_OFFSET;
        rawPos.y = phaseState.ySupport + PITCH_OFFSET;
        g_footPositions[3] = clampFootPos(rawPos);
    }
}

/**
  * @brief  侧向溜步步态 (Pace)
  */
void gaitPace(float t, uint8_t height, int8_t stride)
{
    GaitPhaseState phaseState;
    FootPosition rawPos;
    
    if (t <= TS * FAI) {
        phaseState = gaitGenerator(0, height, stride, t);
        
        rawPos.x = phaseState.xSwing + X_ZERO;
        rawPos.y = phaseState.ySwing;
        g_footPositions[0] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSupport + X_ZERO;
        rawPos.y = phaseState.ySupport;
        g_footPositions[1] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSwing - X_ZERO;
        rawPos.y = phaseState.ySwing;
        g_footPositions[2] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSupport - X_ZERO;
        rawPos.y = phaseState.ySupport;
        g_footPositions[3] = clampFootPos(rawPos);
    } 
    else if (t > TS * FAI && t <= TS) {
        phaseState = gaitGenerator(1, height, stride, t);
        
        rawPos.x = phaseState.xSupport + X_ZERO;
        rawPos.y = phaseState.ySupport;
        g_footPositions[0] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSwing + X_ZERO;
        rawPos.y = phaseState.ySwing;
        g_footPositions[1] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSupport - X_ZERO;
        rawPos.y = phaseState.ySupport;
        g_footPositions[2] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSwing - X_ZERO;
        rawPos.y = phaseState.ySwing;
        g_footPositions[3] = clampFootPos(rawPos);
    }
}

/**
  * @brief  跳跃步态 (Bound)
  */
void gaitBound(float t, uint8_t height, int8_t stride)
{
    GaitPhaseState phaseState;
    FootPosition rawPos;
    
    if (t <= TS * FAI) {
        phaseState = gaitGenerator(0, height, stride, t);
        
        rawPos.x = phaseState.xSwing + X_ZERO;
        rawPos.y = phaseState.ySwing;
        g_footPositions[0] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSwing + X_ZERO;
        rawPos.y = phaseState.ySwing;
        g_footPositions[1] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSupport - X_ZERO;
        rawPos.y = phaseState.ySupport;
        g_footPositions[2] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSupport - X_ZERO;
        rawPos.y = phaseState.ySupport;
        g_footPositions[3] = clampFootPos(rawPos);
    } 
    else if (t > TS * FAI && t <= TS) {
        phaseState = gaitGenerator(1, height, stride, t);
        
        rawPos.x = phaseState.xSupport + X_ZERO;
        rawPos.y = phaseState.ySupport;
        g_footPositions[0] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSupport + X_ZERO;
        rawPos.y = phaseState.ySupport;
        g_footPositions[1] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSwing - X_ZERO;
        rawPos.y = phaseState.ySwing;
        g_footPositions[2] = clampFootPos(rawPos);
        
        rawPos.x = phaseState.xSwing - X_ZERO;
        rawPos.y = phaseState.ySwing;
        g_footPositions[3] = clampFootPos(rawPos);
    }
}

/**
  * @brief  站立姿态
  */
void gaitStand(void)
{
    FootPosition frontPos = {X_ZERO - COG_OFFSET, BASE_HEIGHT};
    FootPosition rearPos  = {X_ZERO - COG_OFFSET, BASE_HEIGHT + PITCH_OFFSET};
    
    g_footPositions[0] = clampFootPos(frontPos);
    g_footPositions[1] = clampFootPos(frontPos);
    g_footPositions[2] = clampFootPos(rearPos);
    g_footPositions[3] = clampFootPos(rearPos);
}

/**
  * @brief  步态初始化（设置初始足端位置）
  */
void gaitInit(void)
{
    gaitStand();
}

/**
  * @brief  步态模式选择器
  */
void gaitModeSelect(GaitMode mode, float t, uint8_t height, int8_t stride)
{
    switch (mode) {
        case GAIT_TROT:
            gaitTrot(t, height, stride);
            break;
        case GAIT_PACE:
            gaitPace(t, height, stride);
            break;
        case GAIT_BOUND:
            gaitBound(t, height, stride);
            break;
        case GAIT_STAND:
        default:
            gaitStand();
            break;
    }
}
