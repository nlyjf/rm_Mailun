#include "super_cap.h"
#include "memory.h"
#include "stdlib.h"
#include "bsp_can.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "FreeRTOS.h"

volatile pm01_od_t pm01_od;
uint16_t pm01_access_id;
volatile uint16_t pm01_response_flg;
volatile uint32_t can_pix = 0;
volatile uint32_t CAN_ID[3]={0x611,0x612,0x613};
SuperCap_Callback_t SuperCap_Callback[22] = {0};

void MessageVector_Init()
{
	SuperCap_Callback[0] = PM01_response_RunningState;
	SuperCap_Callback[1] = PM01_response_PowerSet;
	SuperCap_Callback[2] = PM01_response_VoltSet;
	SuperCap_Callback[3] = PM01_response_CurrtSet;
	SuperCap_Callback[16] = PM01_response_CMD;
	SuperCap_Callback[17] = PM01_Response_PowerIn;
	SuperCap_Callback[18] = PM01_Response_PowerOut;
	SuperCap_Callback[19] = PM01_Response_State;
}

/**
 * @brief 初始化超级电容模块
 * 
 * 该函数根据提供的配置结构体初始化超级电容模块，包括注册CAN ID和设置PM01模块的参数。
 * 
 * @param supercap_config 指向超级电容初始化配置结构体的指针
 * @return SuperCapInstance* 返回超级电容实例的指针//SuperCap_Init_Config_s *supercap_config
 */
SuperCapInstance *SuperCapInit()
{
    // 定义需要注册的CAN ID列表
    const uint16_t can_ids[] = {0x600, 0x601, 0x602, 0x603, 0x610, 0x611, 0x612, 0x613};
    // 计算CAN ID的数量
    const int can_id_count = sizeof(can_ids) / sizeof(can_ids[0]);

    // 循环注册CAN配置
    CAN_Init_Config_s can_conf;
    can_conf.can_handle = &hcan1;

    for (int i = 0; i < can_id_count; i++)
    {
        can_conf.tx_id = can_ids[i];
        can_conf.rx_id = can_ids[i];
        // 注册CAN ID
        CANRegister(&can_conf);
    }

    // 发送PM01命令，参数分别为设备地址和命令
    pm01_cmd_send(2, 1);
    // 设置PM01模块的电压，参数分别为设备地址和电压值（单位为mV）
    pm01_voltage_set(2400, 1);
    // 设置PM01模块的电流，参数分别为设备地址和电流值（单位为mA）
    pm01_current_set(500, 1);
    // 设置PM01模块的功率，参数分别为设备地址和功率值（单位为mW）
    pm01_power_set(15000, 1);
}

/**
 * @brief 解析CAN接收数据并更新PM01的运行状态。
 *
 * 该函数从CAN接收数据中提取运行状态信息，并将其存储到全局变量pm01_od.Running_state中。
 * 运行状态由can_rx_data的前两个字节组成，通过位操作合并为一个16位值。
 *
 * @param can_rx_data 指向CAN接收数据缓冲区的指针，至少需要包含两个字节。
 * @return uint8_t 返回值未定义（函数未实现返回逻辑）。
 */
uint8_t PM01_response_RunningState(uint8_t *can_rx_data)
{
	pm01_od.Running_state = can_rx_data[0] << 8 | can_rx_data[1];
}

/**
 * @brief 解析CAN接收数据并更新PM01的功率设定值。
 *
 * 该函数从CAN接收数据中提取功率设定值信息，并将其存储到全局变量pm01_od.p_set中。
 * 功率设定值由can_rx_data的前两个字节组成，通过位操作合并为一个16位值。
 *
 * @param can_rx_data 指向CAN接收数据缓冲区的指针，至少需要包含两个字节。
 * @return uint8_t 返回值未定义（函数未实现返回逻辑）。
 */
uint8_t PM01_response_PowerSet(uint8_t *can_rx_data)
{
	pm01_od.p_set = can_rx_data[0] << 8 | can_rx_data[1];
}

/**
 * @brief 解析CAN接收数据并更新PM01的电压设定值。
 *
 * 该函数从CAN接收数据中提取电压设定值信息，并将其存储到全局变量pm01_od.v_set中。
 * 电压设定值由can_rx_data的前两个字节组成，通过位操作合并为一个16位值。
 *
 * @param can_rx_data 指向CAN接收数据缓冲区的指针，至少需要包含两个字节。
 * @return uint8_t 返回值未定义（函数未实现返回逻辑）。
 */
uint8_t PM01_response_VoltSet(uint8_t *can_rx_data)
{
	pm01_od.v_set = can_rx_data[0] << 8 | can_rx_data[1];
}

/**
 * @brief 解析CAN接收数据并更新PM01的电流设定值。
 *
 * 该函数从CAN接收数据中提取电流设定值信息，并将其存储到全局变量pm01_od.i_set中。
 * 电流设定值由can_rx_data的前两个字节组成，通过位操作合并为一个16位值。
 *
 * @param can_rx_data 指向CAN接收数据缓冲区的指针，至少需要包含两个字节。
 * @return uint8_t 返回值未定义（函数未实现返回逻辑）。
 */
uint8_t PM01_response_CurrtSet(uint8_t *can_rx_data)
{
	pm01_od.i_set = can_rx_data[0] << 8 | can_rx_data[1];
}

/**
 * 处理PM01模块命令响应的函数
 * @param can_rx_header 接收到的CAN报文头
 * @param can_rx_data 接收到的CAN报文数据
 * 该函数解析CAN报文数据，更新PM01模块的状态码和错误码
 */
uint8_t PM01_response_CMD(uint8_t *can_rx_data)
{
	uint16_t num;
	// 将接收到的数据组状态码
	num = (uint16_t)can_rx_data[0] << 8 | can_rx_data[1];
	pm01_od.sta_code.all = num;
	// 将接收到的数据组错误码
	num = (uint16_t)can_rx_data[2] << 8 | can_rx_data[3];
	pm01_od.err_code.all = num;
}

/**
 * 处理PM01模块输入功率响应的函数
 * @param can_rx_header 接收到的CAN报文头
 * @param can_rx_data 接收到的CAN报文数据
 * 该函数解析CAN报文数据，更新PM01模块的输入功率、电压和电流
 */
uint8_t PM01_Response_PowerIn(uint8_t *can_rx_data)
{
	pm01_od.p_in = (uint16_t)can_rx_data[0] << 8 | can_rx_data[1];
	pm01_od.v_in = (uint16_t)can_rx_data[2] << 8 | can_rx_data[3];
	pm01_od.i_in = (uint16_t)can_rx_data[4] << 8 | can_rx_data[5];
}

/**
 * 处理PM01模块输出功率响应的函数
 * @param can_rx_header 接收到的CAN报文头
 * @param can_rx_data 接收到的CAN报文数据
 * 该函数解析CAN报文数据，更新PM01模块的输出功率、电压和电流
 */
uint8_t PM01_Response_PowerOut(uint8_t *can_rx_data)
{
	pm01_od.p_out = (uint16_t)can_rx_data[0] << 8 | can_rx_data[1];
	pm01_od.v_out = (uint16_t)can_rx_data[2] << 8 | can_rx_data[3];
	pm01_od.i_out = (uint16_t)can_rx_data[4] << 8 | can_rx_data[5];
}

/**
 * 处理PM01模块状态响应的函数
 * @param can_rx_data 接收到的CAN报文数据
 * 该函数解析CAN报文数据，更新PM01模块的温度、总时间和运行时间
 */
uint8_t PM01_Response_State(uint8_t *can_rx_data)
{
	pm01_od.temp = (uint16_t)can_rx_data[0] << 8 | can_rx_data[1];
	pm01_od.total_time = (uint16_t)can_rx_data[2] << 8 | can_rx_data[3];
	pm01_od.run_time = (uint16_t)can_rx_data[4] << 8 | can_rx_data[5];
}

/**
 * @brief 发送PM01命令
 *
 * 该函数通过CAN总线发送命令给PM01模块。它构造了一个CAN消息，包含了要发送的新命令和一个保存标志。
 *
 * @param new_cmd 要发送的新命令，0表示关机，1表示负载开关关闭，2表示负载开关打开。
 * @param save_flg 保存标志，如果设置为0x01，表示需要保存命令。
 */
void pm01_cmd_send(uint16_t new_cmd, uint8_t save_flg)
{
	// 定义一个变量来存储发送的消息框编号
	uint32_t send_mail_box;

	// 初始化一个CAN发送消息头结构体
	CAN_TxHeaderTypeDef power_tx_message;

	uint8_t power_can_send_data[4];

	// 设置CAN消息的标准标识符
	power_tx_message.StdId = 0x600;
	// 设置CAN消息的标识符类型为标准标识符
	power_tx_message.IDE = CAN_ID_STD;
	power_tx_message.RTR = CAN_RTR_DATA;
	power_tx_message.DLC = 0x04;
	// 将新命令的高8位存入CAN消息的数据段
	power_can_send_data[0] = (uint8_t)(new_cmd >> 8);
	// 将新命令的低8位存入CAN消息的数据段
	power_can_send_data[1] = (uint8_t)(new_cmd & 0xFF);
	// 保留字节，用于未来扩展或特定命令格式要求
	power_can_send_data[2] = 0x00;
	// 根据保存标志是否为0x01来设置数据段的第四个字节
	power_can_send_data[3] = (save_flg == 0x01);

	// 调用HAL库函数，将构造好的CAN消息添加到发送队列中
	HAL_CAN_AddTxMessage(&hcan1, &power_tx_message, power_can_send_data, &send_mail_box);
}

/**
  * @brief          设置功率
  * @param[in]      new_power：新的功率值
					save_flg: 0x00: 不保存至EEPROM  0x01: 保存至EEPROM
  * @retval         none
  */
void pm01_power_set(uint16_t new_power, uint8_t save_flg)
{
	uint32_t send_mail_box;

	CAN_TxHeaderTypeDef power_tx_message;
	uint8_t power_can_send_data[8];

	// 配置CAN发送消息头，标准帧，数据帧，数据长度为4字节
	power_tx_message.StdId = 0x601; // 设置标准标识符为0x601
	power_tx_message.IDE = CAN_ID_STD;
	power_tx_message.RTR = CAN_RTR_DATA;
	power_tx_message.DLC = 0x04;

	// 将功率值拆分为高低字节并填充到发送缓冲区
	power_can_send_data[0] = (uint8_t)(new_power >> 8);
	power_can_send_data[1] = (uint8_t)(new_power & 0xFF);
	power_can_send_data[2] = 0x00;				 // 保留字段
	power_can_send_data[3] = (save_flg == 0x01); // 是否保存标志

	// 调用HAL库函数发送CAN消息
	HAL_CAN_AddTxMessage(&hcan1, &power_tx_message, power_can_send_data, &send_mail_box);
}

/**
  * @brief          设置输出电压
  * @param[in]      new_volt：新的电压值
					save_flg: 0x00: 不保存至EEPROM  0x01: 保存至EEPROM
  * @retval         none
  */
void pm01_voltage_set(uint16_t new_voltage, uint8_t save_flg)
{
	uint32_t send_mail_box;

	CAN_TxHeaderTypeDef power_tx_message;
	uint8_t power_can_send_data[8];

	// 配置CAN发送消息头，标准帧，数据帧，数据长度为4字节
	power_tx_message.StdId = 0x602; // 设置标准标识符为0x602
	power_tx_message.IDE = CAN_ID_STD;
	power_tx_message.RTR = CAN_RTR_DATA;
	power_tx_message.DLC = 0x04;

	// 将电压值拆分为高低字节并填充到发送缓冲区
	power_can_send_data[0] = (uint8_t)(new_voltage >> 8);
	power_can_send_data[1] = (uint8_t)(new_voltage & 0xFF);
	power_can_send_data[2] = 0x00;				 // 保留字段
	power_can_send_data[3] = (save_flg == 0x01); // 是否保存标志

	// 调用HAL库函数发送CAN消息
	HAL_CAN_AddTxMessage(&hcan1, &power_tx_message, power_can_send_data, &send_mail_box);
}

/**
  * @brief          设置输出电流
  * @param[in]      new_current：新的电流值
					save_flg: 0x00: 不保存至EEPROM  0x01: 保存至EEPROM
  * @retval         none
  */
void pm01_current_set(uint16_t new_current, uint8_t save_flg)
{
	uint32_t send_mail_box;

	CAN_TxHeaderTypeDef power_tx_message;
	uint8_t power_can_send_data[8];

	// 配置CAN发送消息头，标准帧，数据帧，数据长度为4字节
	power_tx_message.StdId = 0x603; // 设置标准标识符为0x603
	power_tx_message.IDE = CAN_ID_STD;
	power_tx_message.RTR = CAN_RTR_DATA;
	power_tx_message.DLC = 0x04;

	// 将电流值拆分为高低字节并填充到发送缓冲区
	power_can_send_data[0] = (uint8_t)(new_current >> 8);
	power_can_send_data[1] = (uint8_t)(new_current & 0xFF);
	power_can_send_data[2] = 0x00;				 // 保留字段
	power_can_send_data[3] = (save_flg == 0x01); // 是否保存标志

	// 调用HAL库函数发送CAN消息
	HAL_CAN_AddTxMessage(&hcan1, &power_tx_message, power_can_send_data, &send_mail_box);
}

/**
 * @brief 向PM01传感器请求数据
 * 
 * 该函数通过CAN总线发送一个远程帧来请求PM01传感器的数据。使用标准CAN ID来标识消息。
 * 
 * @param CAN_ID CAN消息的标识符
 * @return uint8_t 总是返回1，表示请求操作已被触发
 */
uint8_t PM01_RequestData(uint32_t CAN_ID)
{
    // 用于存储CAN控制器的发送邮箱编号
    uint32_t send_mail_box;

    // 初始化CAN传输消息结构体
    CAN_TxHeaderTypeDef tx_message; 

    tx_message.StdId = CAN_ID;
    tx_message.IDE = CAN_ID_STD;
    // 设置CAN消息的远程传输请求，表示这是一个远程帧
    tx_message.RTR = CAN_RTR_REMOTE;
    tx_message.DLC = 0x00;
    
    // 调用HAL库函数，将远程帧添加到CAN控制器的发送邮箱中
    HAL_CAN_AddTxMessage(&hcan1, &tx_message, NULL, &send_mail_box);

    return 1;
}

/**
 * @brief          轮询访问PM01参数，请以100Hz频率调用
 * @note           这里使用并未将设置记录进EEPROM，因为这个模块的设置是实时生效的，不需要保存到EEPROM。
 * @param[in]      none
 * @retval         none
 */
uint8_t PM01_Transmit_Poll(void)
{
	static uint32_t CAN_SaveID=0;
	static uint8_t Outof_Time=0;
	static uint8_t i=0;
	if(i>2){
		i=0;
	}
    // 检查 can_pix 是否在指定范围内
    if (CAN_SaveID!=CAN_ID[i])
    {
		
        // 调用请求数据函数，传入 can_pix + 1
		PM01_RequestData(CAN_ID[i++]);
		Outof_Time=0;
		return 1;
    }
    else
    {
        // 如果 can_pix 不在有效范围内，重置为默认值并记录异常
		PM01_RequestData(CAN_ID[i=0]);
		Outof_Time++;
		return 0;
        // 可根据需要添加日志记录或调试信息
        // printf("Warning: can_pix out of range, reset to 0x600\n");
    }
}