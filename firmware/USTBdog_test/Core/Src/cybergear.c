#include "main.h"
#include "can.h"
#include "cybergear.h"
#include "math.h"
#include "Gait.h"
 
Cyber_Motor Motors[MOTOR_COUNT]; //电机数组
 
#define can_txd() HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box)//CAN发送宏定义
volatile uint32_t g_canRxCount = 0;
 
/***************************************初始化**************************************/

//@brief          小米电机初始化参数
void Init_Cyber(Cyber_Motor *Motor,uint8_t Can_Id)
{
    Motor->CAN_ID=Can_Id;       //ID设置 
}
 
//@brief          使能电机
void Start_Cyber(Cyber_Motor *Motor)
{
    // 改为局部变量，避免多电机调用时的冲突
    CAN_TxHeaderTypeDef txMsg;
    uint8_t tx_data[8] = {0};
    uint32_t send_mail_box;
    
    // 初始化报文头 (这部分和Init_Cyber里重复，可考虑提炼成函数)
    txMsg.StdId = 0;
    txMsg.ExtId = Communication_Type_MotorEnable << 24 | Master_CAN_ID << 8 | Motor->CAN_ID;
    txMsg.IDE = CAN_ID_EXT;
    txMsg.RTR = CAN_RTR_DATA;
    txMsg.DLC = 0x08;
    
    // 调用发送函数
    HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box);
}
 
//@brief          停止电机
void Stop_Cyber(Cyber_Motor *Motor,uint8_t clear_error)
{
	// 1. 声明局部变量
    CAN_TxHeaderTypeDef txMsg;
    uint8_t tx_data[8] = {0};
    uint32_t send_mail_box;
    
    // 2. 配置本次发送的报文头
    txMsg.StdId = 0;
    txMsg.ExtId = Communication_Type_MotorStop << 24 | Master_CAN_ID << 8 | Motor->CAN_ID;
    txMsg.IDE = CAN_ID_EXT;
    txMsg.RTR = CAN_RTR_DATA;
    txMsg.DLC = 0x08; // 数据长度为8
    
    // 3. 填充数据
    tx_data[0] = clear_error;
    
    // 4. 发送
    HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box);
}
 
 
/*****************************设置电机参数*****************************/
//@brief          设置电机模式(必须停止时调整！)
void Set_Cyber_Mode(Cyber_Motor *Motor,uint8_t Mode)
{	
	Set_Cyber_Parameter(Motor,RunMode_idx,Mode,'s');
}
 
//@brief          设置电机位置，单位弧度；补充value为角度时的内容
void Set_Cyber_Pos(Cyber_Motor *Motor, float value) 
{
    float pos = value * PI_F/ 180;
    Set_Cyber_Parameter(Motor, LocRef_idx, pos, 'f');
    Motor->des_pos = value;
}
 
//@brief          设置电机当前位置为零点
void Set_Cyber_ZeroPos(Cyber_Motor *Motor)
{
   // 1. 声明局部通信变量
    CAN_TxHeaderTypeDef txMsg;
    uint8_t tx_data[8] = {0}; // 初始化为0
    uint32_t send_mail_box;
    
    // 2. 配置CAN报文头
    txMsg.StdId = 0; // 标准ID清零，使用扩展ID
    // 扩展ID格式：[28:24]命令类型 | [23:8]主机ID | [7:0]目标电机ID
    txMsg.ExtId = Communication_Type_SetPosZero << 24 | Master_CAN_ID << 8 | Motor->CAN_ID;
    txMsg.IDE = CAN_ID_EXT;     // 使用扩展帧
    txMsg.RTR = CAN_RTR_DATA;   // 数据帧
    txMsg.DLC = 0x08;           // 数据长度为8字节（即使只使用部分）
    
    // 3. 填充数据域：根据协议，Byte[0] = 1 表示执行设置零点操作
    tx_data[0] = 1;
    // tx_data[1]~[7] 已由初始化保证为0
    
    // 4. 发送CAN帧
    HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box);
}
 
//@brief          设置电机运动限速，单位弧度/s
void Set_Cyber_limitSp(Cyber_Motor *Motor, float value) {
    Set_Cyber_Parameter(Motor, LimitSpd_idx, value, 'f');
    Motor->max_vel = value;
}
 
//@brief          设置电机运动最大扭矩，单位Nm
void Set_Cyber_limitTor(Cyber_Motor *Motor, float value)
{
    Set_Cyber_Parameter(Motor, LimitTorque_idx, value, 'f');
    Motor->max_tor = value;
}
 
//@brief          设置电机当前圈数
void Set_Cyber_RotNum(Cyber_Motor *Motor, float value)
{
    Set_Cyber_Parameter(Motor, Rotation_idx, value, 'f');
    //Motor->max_tor = value;
}
 
void Read_Cyber_Pos(Cyber_Motor *Motor)
{
    Read_Cyber_Parameter(Motor, LocRef_idx);
}
 
/***************************************反馈帧处理回调函数 负责接回传信息 ***************************************/
//@brief          请求指定电机的状态反馈信息 (多电机安全版本)
void request_motor_feedback(Cyber_Motor *Motor)
{
    // 1. 声明局部通信变量
    CAN_TxHeaderTypeDef txMsg;
    uint8_t tx_data[8] = {0}; // 数据区全0，符合协议要求
    uint32_t send_mail_box;
    
    // 2. 配置CAN报文头
    txMsg.StdId = 0; // 标准ID清零，使用扩展ID
    // 扩展ID格式：[28:24]命令类型(2) | [23:8]主机ID | [7:0]目标电机ID
    txMsg.ExtId = Communication_Type_MotorRequest << 24 | Master_CAN_ID << 8 | Motor->CAN_ID;
    txMsg.IDE = CAN_ID_EXT;     // 使用扩展帧
    txMsg.RTR = CAN_RTR_DATA;   // 数据帧
    txMsg.DLC = 0x08;           // 数据长度为8字节
    
    // 3. 发送CAN帧（数据区tx_data已初始化为0）
    HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box);
}
/**
  * @brief          电机回复帧数据处理函数 (已修正字节序)
  * @param[in]      Motor:对应控制电机结构体   
  * @param[in]      DataFrame:数据帧
  * @param[in]      IDFrame:扩展ID帧
  * @retval         None
  */
void Motor_Data_Handler(Cyber_Motor *Motor, uint8_t DataFrame[8], uint32_t IDFrame)
{	
    // 修正：DataFrame[1]是高字节，DataFrame[0]是低字节
    uint16_t raw_pos = (DataFrame[1] << 8) | DataFrame[0];
    uint16_t raw_vel = (DataFrame[3] << 8) | DataFrame[2];
    uint16_t raw_tor = (DataFrame[5] << 8) | DataFrame[4];
    uint16_t raw_temp = (DataFrame[7] << 8) | DataFrame[6]; // 温度也遵循同样规则
    
    Motor->pre_pos = uint16_to_float(raw_pos, MIN_P, MAX_P, 16);
    Motor->pre_vel = uint16_to_float(raw_vel, V_MIN, V_MAX, 16);
    Motor->pre_tor = uint16_to_float(raw_tor, T_MIN, T_MAX, 16);
    Motor->pre_temperature = raw_temp * Temp_Gain;
    Motor->error_code = (IDFrame & 0x1F0000) >> 16; // 这部分提取正确
}
 
/***************************************电机信息接受和发送**************************************/
 
/**
  * @brief          hal库CAN回调函数,接收电机数据
  * @param[in]      hcan:CAN句柄指针
  * @retval         none
  */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	g_canRxCount++;
	
	CAN_RxHeaderTypeDef rxMsg;
    uint8_t rx_data[8];
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rxMsg, rx_data);//接收报文
    uint8_t received_motor_id = Get_Motor_ID(rxMsg.ExtId);//解析出发送此状态帧的电机ID
	 if (received_motor_id >= 1 && received_motor_id <= MOTOR_COUNT)
    {
        Cyber_Motor *target_motor = &Motors[received_motor_id - 1];//根据ID找到对应的电机结构体（假设ID从1开始，数组索引从0开始）
		Motor_Data_Handler(target_motor, rx_data, rxMsg.ExtId);//将数据传递给正确的电机对象处理
    }
}
 
 
 
//@brief          小米运控模式指令
void Cyber_ControlMode(Cyber_Motor *Motor,float tor, float vel_rpm, float pos_deg, float kp, float kd)
{
     // 1. 声明局部变量，避免多电机调用冲突
    CAN_TxHeaderTypeDef txMsg;
    uint8_t tx_data[8]; // 暂不需初始化，因为后面会完全填充
    uint32_t send_mail_box;

    // 2. 单位转换 (修正关键错误)
    float pos_rad = pos_deg *PI_F / 180.0f;         // 度 转 弧度
    float vel_rads = vel_rpm * PI_F / 30.0f;         // RPM 转 rad/s (修正处)

    // 3. 配置CAN扩展帧ID (符合CyberGear协议格式)
    txMsg.StdId = 0;
    // 协议: [28:24]=类型(1) | [23:8]=扭矩数据 | [7:0]=目标电机ID
    txMsg.ExtId = Communication_Type_MotionControl << 24 | 
                  float_to_uint(tor, T_MIN, T_MAX, 16) << 8 | 
                  Motor->CAN_ID;
    txMsg.IDE = CAN_ID_EXT;   // 扩展帧
    txMsg.RTR = CAN_RTR_DATA; // 数据帧
    txMsg.DLC = 0x08;         // 数据长度为8字节

    // 4. 填充数据字节 (注意高低字节顺序)
    uint16_t temp_val; // 临时变量，用于拆分高低字节

    temp_val = float_to_uint(pos_rad, P_MIN, P_MAX, 16);
    tx_data[0] = temp_val >> 8; // 高字节
    tx_data[1] = temp_val;      // 低字节

    temp_val = float_to_uint(vel_rads, V_MIN, V_MAX, 16);
    tx_data[2] = temp_val >> 8;
    tx_data[3] = temp_val;

    temp_val = float_to_uint(kp, KP_MIN, KP_MAX, 16);
    tx_data[4] = temp_val >> 8;
    tx_data[5] = temp_val;

    temp_val = float_to_uint(kd, KD_MIN, KD_MAX, 16);
    tx_data[6] = temp_val >> 8;
    tx_data[7] = temp_val;

    // 5. 发送
    HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box);
}
 
 
 
/***************************************暂时不用***************************************/
//@brief          设置电机CANID
void set_CANID_cybergear(Cyber_Motor *Motor,uint8_t CAN_ID)
{
	 CAN_TxHeaderTypeDef txMsg;
    uint8_t tx_data[8] = {0}; // 协议中数据区为空
    uint32_t send_mail_box;
    
    txMsg.StdId = 0;
    // 注意协议：Bit16~23为新ID， Bit7~0为当前ID
    txMsg.ExtId = Communication_Type_CanID << 24 | CAN_ID << 16 | Master_CAN_ID << 8 | Motor->CAN_ID;
    txMsg.IDE = CAN_ID_EXT;
    txMsg.RTR = CAN_RTR_DATA;
    txMsg.DLC = 0x08; // 即使数据为空，长度也为8
    
    HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box);
    
    // 更新本地软件结构体的ID记录
    Motor->CAN_ID = CAN_ID;
}
//@brief          电流控制模式下设置电流
void Set_Cyber_Cur(Cyber_Motor *Motor,float Current)
{
	Set_Cyber_Parameter(Motor,IqRef_idx,Current,'f');
}
 
/**
  * @brief          提取电机回复帧扩展ID中的电机CANID
  * @param[in]      CAN_ID_Frame:电机回复帧中的扩展CANID   
  * @retval         电机CANID
  */
uint32_t Get_Motor_ID(uint32_t CAN_ID_Frame)
{
	return (CAN_ID_Frame&0xFFFF)>>8;
}
 
 
//@brief          小米电机ID检查
void Check_cyber(uint8_t ID)
{
    CAN_TxHeaderTypeDef txMsg;
    uint8_t tx_data[8] = {0};
    uint32_t send_mail_box;
    
    txMsg.StdId = 0;
    txMsg.ExtId = Communication_Type_GetID << 24 | Master_CAN_ID << 8 | ID;
    txMsg.IDE = CAN_ID_EXT;
    txMsg.RTR = CAN_RTR_DATA;
    txMsg.DLC = 0x08;
    
    HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box);
}
 
 
/***************************************电机内部协议***************************************/
/**
  * @brief          将浮点数转换为4字节数组 (IEEE 754 协议)
  * @param[in]      f: 输入的浮点数
  * @param[out]     byte_array: 用于存储结果的4字节数组指针
  * @retval         none
  * @description    : 线程安全版本，调用者需提供存储数组。
  */
void Float_to_Byte(float f, uint8_t *byte_array)
{
    // 方法1：通过指针别名进行位操作（直接，但需注意内存对齐）
    uint32_t longdata = *(uint32_t*)&f;
    byte_array[0] = (uint8_t)((longdata >> 24) & 0xFF);
    byte_array[1] = (uint8_t)((longdata >> 16) & 0xFF);
    byte_array[2] = (uint8_t)((longdata >> 8) & 0xFF);
    byte_array[3] = (uint8_t)(longdata & 0xFF);
    
    // 方法2：使用联合体（无需担心严格别名规则，更安全）
    // union {
    //     float f_val;
    //     uint32_t u32_val;
    // } converter;
    // converter.f_val = f;
    // byte_array[0] = (uint8_t)((converter.u32_val >> 24) & 0xFF);
    // byte_array[1] = (uint8_t)((converter.u32_val >> 16) & 0xFF);
    // byte_array[2] = (uint8_t)((converter.u32_val >> 8) & 0xFF);
    // byte_array[3] = (uint8_t)(converter.u32_val & 0xFF);
}
 
/**
  * @brief          小米电机回文16位数据转浮点
  * @param[in]      x:16位回文
  * @param[in]      x_min:对应参数下限
  * @param[in]      x_max:对应参数上限
  * @param[in]      bits:参数位数
  * @retval         返回浮点值
  */
float uint16_to_float(uint16_t x,float x_min,float x_max,int bits)
{
    uint32_t span = (1 << bits) - 1;
    float offset = x_max - x_min;
    return offset * x / span + x_min;
}
 
/**
  * @brief          小米电机发送浮点转16位数据
  * @param[in]      x:浮点
  * @param[in]      x_min:对应参数下限
  * @param[in]      x_max:对应参数上限
  * @param[in]      bits:参数位数
  * @retval         返回浮点值
  */
int float_to_uint(float x, float x_min, float x_max, int bits)
{
  float span = x_max - x_min;
  float offset = x_min;
  if(x > x_max) x=x_max;
  else if(x < x_min) x= x_min;
  return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}
 
/**
  * @brief          写入电机参数
  * @param[in]      Motor:对应控制电机结构体
  * @param[in]      Index:写入参数对应地址
  * @param[in]      Value:写入参数值
  * @param[in]      Value_type:写入参数数据类型
  * @retval         none
  */
void Set_Cyber_Parameter(Cyber_Motor *Motor,uint16_t Index,float Value,char Value_type)
{
	 // 1. 声明局部变量
    CAN_TxHeaderTypeDef txMsg;
    uint8_t tx_data[8] = {0}; // 务必初始化为0
    uint32_t send_mail_box;
    
	// ★ 等待邮箱可用，防止连续发送丢帧
    uint32_t t0 = HAL_GetTick();
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) {
        if (HAL_GetTick() - t0 > 10) break;
	}	
	
    // 2. 配置报文头
    txMsg.StdId = 0;
    txMsg.ExtId = Communication_Type_SetSingleParameter << 24 | Master_CAN_ID << 8 | Motor->CAN_ID;
    txMsg.IDE = CAN_ID_EXT;
    txMsg.RTR = CAN_RTR_DATA;
    txMsg.DLC = 0x08;
    
    // 3. 填充数据：索引(2字节) + 值(4字节) + 保留(2字节)
    memcpy(&tx_data[0], &Index, 2); // 拷贝索引到字节0,1
    
    if(Value_type == 'f') {
        // 拷贝浮点数到字节4,5,6,7
        memcpy(&tx_data[4], &Value, sizeof(Value));
    }
    else if(Value_type == 's') {
        // 单字节数据放在字节4
        tx_data[4] = (uint8_t)Value;
    }
    // 字节2,3为0，已由初始化保证
    
    // 4. 发送
    HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box);
}
 
/**
  * @brief          读取电机的单个参数 (多电机安全版本)
  * @param[in]      Motor: 目标电机结构体指针
  * @param[in]      Index: 要读取的参数索引 (参考xiaomi_driver.h中的ControlTable)
  * @retval         none
  */
void Read_Cyber_Parameter(Cyber_Motor *Motor, uint16_t Index)
{
    // 1. 声明局部通信变量
    CAN_TxHeaderTypeDef txMsg;
    uint8_t tx_data[8] = {0}; // 初始化为0
    uint32_t send_mail_box;
    
    // 2. 配置CAN报文头
    txMsg.StdId = 0; // 标准ID清零，使用扩展ID
    // 扩展ID格式：[28:24]命令类型(0x11) | [23:8]主机ID | [7:0]目标电机ID
    txMsg.ExtId = Communication_Type_GetSingleParameter << 24 | 
                  Master_CAN_ID << 8 | 
                  Motor->CAN_ID;
    txMsg.IDE = CAN_ID_EXT;     // 使用扩展帧
    txMsg.RTR = CAN_RTR_DATA;   // 数据帧
    txMsg.DLC = 0x08;           // 数据长度为8字节
    
    // 3. 填充数据域：前2字节为参数索引 (注意字节序)
    // 按照协议和既有代码习惯，采用小端序(低字节在前)
    tx_data[0] = Index & 0xFF;        // 索引低字节 (原代码中的 Index)
    tx_data[1] = (Index >> 8) & 0xFF; // 索引高字节 (原代码中的 Index>>8)
    // tx_data[2]~[7] 已初始化为0，符合协议要求
    
    // 4. 发送CAN帧
    HAL_CAN_AddTxMessage(&hcan1, &txMsg, tx_data, &send_mail_box);
}
