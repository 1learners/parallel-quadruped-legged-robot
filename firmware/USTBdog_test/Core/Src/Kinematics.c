#include "Kinematics.h"
#include <math.h>

/* 全局关节角度数组: 
   [0]左前alpha, [1]左前beta, [2]右前alpha, [3]右前beta,
   [4]左后alpha, [5]左后beta, [6]右后alpha, [7]右后beta */
float g_jointAngles[8] = {0};

/**
  * @brief  四足机器人逆运动学（基于五连杆模型）
  * @param  leftFront:  左前足足端位置（相对于左髋关节坐标系）
  * @param  rightFront: 右前足足端位置（相对于右髋关节坐标系）
  * @param  leftBack:   左后足足端位置（相对于左髋关节坐标系）
  * @param  rightBack:  右后足足端位置（相对于右髋关节坐标系）
  * @note   全局变量 g_jointAngles 会被填充
  */
void inverseKinematics(FootPosition leftFront, FootPosition rightFront,
                       FootPosition leftBack, FootPosition rightBack)
{
    float alpha1, alpha2, beta1, beta2;
    float a, b, c, d, e, f;
    float sqrt_alpha, sqrt_beta;
    float disc_alpha, disc_beta;

    // ---------- 左前腿 ----------
    a = 2 * leftFront.x * L1;
    b = 2 * leftFront.y * L1;
    c = leftFront.x * leftFront.x + leftFront.y * leftFront.y + L1*L1 - L2*L2;
    d = 2 * L4 * (leftFront.x - L5);
    e = 2 * L4 * leftFront.y;
    f = (leftFront.x - L5)*(leftFront.x - L5) + L4*L4 + leftFront.y*leftFront.y - L3*L3;
	
    disc_alpha = a*a + b*b - c*c;
    disc_beta  = d*d + e*e - f*f;
    if (disc_alpha < 0.0f) disc_alpha = 0.0f;
    if (disc_beta  < 0.0f) disc_beta  = 0.0f;
    sqrt_alpha = sqrtf(disc_alpha);
    sqrt_beta  = sqrtf(disc_beta);

    alpha1 = 2 * atan2f(b + sqrt_alpha, a + c);
    alpha2 = 2 * atan2f(b - sqrt_alpha, a + c);
    beta1  = 2 * atan2f(e + sqrt_beta,  d + f);
    beta2  = 2 * atan2f(e - sqrt_beta,  d + f);

    // 角度规范化到 [0, 2π)
    if (alpha1 < 0) alpha1 += 2*PI_F;
    if (alpha2 < 0) alpha2 += 2*PI_F;

    // 选择合理解
    g_jointAngles[0] = PI_F-((alpha1 >= PI_F/2) ? alpha1 : alpha2);
    g_jointAngles[1] = -((beta1 >= 0 && beta1 <= PI_F/2) ? beta1 : beta2);//由于电机顺时针为正装，所以要取负号

    // ---------- 右前腿 ----------
    a = 2 * rightFront.x * L1;
    b = 2 * rightFront.y * L1;
    c = rightFront.x * rightFront.x + rightFront.y * rightFront.y + L1*L1 - L2*L2;
    d = 2 * L4 * (rightFront.x - L5);
    e = 2 * L4 * rightFront.y;
    f = (rightFront.x - L5)*(rightFront.x - L5) + L4*L4 + rightFront.y*rightFront.y - L3*L3;

    disc_alpha = a*a + b*b - c*c;
    disc_beta  = d*d + e*e - f*f;
    if (disc_alpha < 0.0f) disc_alpha = 0.0f;
    if (disc_beta  < 0.0f) disc_beta  = 0.0f;
    sqrt_alpha = sqrtf(disc_alpha);
    sqrt_beta  = sqrtf(disc_beta);

    alpha1 = 2 * atan2f(b + sqrt_alpha, a + c);
    alpha2 = 2 * atan2f(b - sqrt_alpha, a + c);
    beta1  = 2 * atan2f(e + sqrt_beta,  d + f);
    beta2  = 2 * atan2f(e - sqrt_beta,  d + f);

    if (alpha1 < 0) alpha1 += 2*PI_F;
    if (alpha2 < 0) alpha2 += 2*PI_F;

    g_jointAngles[2] =-(PI_F-((alpha1 >= PI_F/2) ? alpha1 : alpha2));
    g_jointAngles[3] = (beta1 >= 0 && beta1 <= PI_F/2) ? beta1 : beta2;

    // ---------- 左后腿 ----------
    // 后腿坐标系可能需要镜像（例如 x 取反），这里假设传入的 leftBack 已是相对于左后髋关节的坐标
    a = 2 * leftBack.x * L1;
    b = 2 * leftBack.y * L1;
    c = leftBack.x * leftBack.x + leftBack.y * leftBack.y + L1*L1 - L2*L2;
    d = 2 * L4 * (leftBack.x - L5);
    e = 2 * L4 * leftBack.y;
    f = (leftBack.x - L5)*(leftBack.x - L5) + L4*L4 + leftBack.y*leftBack.y - L3*L3;

    disc_alpha = a*a + b*b - c*c;
    disc_beta  = d*d + e*e - f*f;
    if (disc_alpha < 0.0f) disc_alpha = 0.0f;
    if (disc_beta  < 0.0f) disc_beta  = 0.0f;
    sqrt_alpha = sqrtf(disc_alpha);
    sqrt_beta  = sqrtf(disc_beta);

    alpha1 = 2 * atan2f(b + sqrt_alpha, a + c);
    alpha2 = 2 * atan2f(b - sqrt_alpha, a + c);
    beta1  = 2 * atan2f(e + sqrt_beta,  d + f);
    beta2  = 2 * atan2f(e - sqrt_beta,  d + f);

    if (alpha1 < 0) alpha1 += 2*PI_F;
    if (alpha2 < 0) alpha2 += 2*PI_F;

    g_jointAngles[4] = -((beta1 >= 0 && beta1 <= PI_F/2) ? beta1 : beta2);
	g_jointAngles[5] = PI_F-((alpha1 >= PI_F/2) ? alpha1 : alpha2);
    // ---------- 右后腿 ----------
    a = 2 * rightBack.x * L1;
    b = 2 * rightBack.y * L1;
    c = rightBack.x * rightBack.x + rightBack.y * rightBack.y + L1*L1 - L2*L2;
    d = 2 * L4 * (rightBack.x - L5);
    e = 2 * L4 * rightBack.y;
    f = (rightBack.x - L5)*(rightBack.x - L5) + L4*L4 + rightBack.y*rightBack.y - L3*L3;

    disc_alpha = a*a + b*b - c*c;
    disc_beta  = d*d + e*e - f*f;
    if (disc_alpha < 0.0f) disc_alpha = 0.0f;
    if (disc_beta  < 0.0f) disc_beta  = 0.0f;
    sqrt_alpha = sqrtf(disc_alpha);
    sqrt_beta  = sqrtf(disc_beta);

    alpha1 = 2 * atan2f(b + sqrt_alpha, a + c);
    alpha2 = 2 * atan2f(b - sqrt_alpha, a + c);
    beta1  = 2 * atan2f(e + sqrt_beta,  d + f);
    beta2  = 2 * atan2f(e - sqrt_beta,  d + f);

    if (alpha1 < 0) alpha1 += 2*PI_F;
    if (alpha2 < 0) alpha2 += 2*PI_F;

    g_jointAngles[6] = (beta1 >= 0 && beta1 <= PI_F/2) ? beta1 : beta2;
	g_jointAngles[7] = -(PI_F-((alpha1 >= PI_F/2) ? alpha1 : alpha2));
}
