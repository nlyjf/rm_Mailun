#ifndef SUPER_CAP_H
#define SUPER_CAP_H

#include "bsp_can.h"

typedef union
{
    uint16_t all;
    struct
    {
        uint16_t rdy : 1;  /*!< bit0    就绪     */
        uint16_t run : 1;  /*!< bit1    运行     */
        uint16_t alm : 1;  /*!< bit2    报警     */
        uint16_t pwr : 1;  /*!< bit3    电源开关 */
        uint16_t load : 1; /*!< bit4    负载开关 */
        uint16_t cc : 1;   /*!< bit5    恒流     */
        uint16_t cv : 1;   /*!< bit6    恒压     */
        uint16_t cw : 1;   /*!< bit7    恒功率   */
        uint16_t revd : 7; /*!< bit8-14 保留     */
        uint16_t flt : 1;  /*!< bit15   故障     */
    } bit;

} csr_t;
#pragma pack(1)

typedef union
{
    uint16_t all;
    struct
    {
        uint16_t undervoltage : 1;        /*!< bit0  输入欠压 */
        uint16_t overvoltage : 1;         /*!< bit1  输入过压 */
        uint16_t overcurrent : 1;         /*!< bit2  输入过流 */
        uint16_t overpower : 1;           /*!< bit3  输入过功率 */
        uint16_t overtemperature : 1;     /*!< bit4  过温保护 */
        uint16_t undertemperature : 1;    /*!< bit5  低温保护 */
        uint16_t output_overvoltage : 1;  /*!< bit6 输出过压 */
        uint16_t output_overcurrent : 1;  /*!< bit7 输出过流 */
        uint16_t output_overpower : 1;    /*!< bit8 输出过功率 */
        uint16_t zero_drift : 1;          /*!< bit9 零漂过大 */
        uint16_t reverse_polarity : 1;    /*!< bit10 反接错误 */
        uint16_t losecontrol_fault : 1;   /*!< bit11 失控故障 */
        uint16_t communication_fault : 1; /*!< bit12 通信故障 */
        uint16_t eeprom_fault : 1;        /*!< bit13 EEPROM 故障 */
        uint16_t reserved : 2;            /*!< bit14-15 保留 */
    } bit;
} fault_status_t;
#pragma pack(1)

typedef struct mb_reg_type1
{
    csr_t sta_code;          /*!< 8100H 状态标志位     */
    fault_status_t err_code; /*!< 8101H 故障代码       */
    uint16_t ccr;            /*!< 8000H 控制寄存器     */
    uint16_t p_set;          /*!< 8001H 输入功率限制   */
    uint16_t v_set;          /*!< 8002H 输出电压设置   */
    uint16_t i_set;          /*!< 8003H 输出电流限制   */
    int16_t v_in;            /*!< 8102H 输入电压       */
    int16_t i_in;            /*!< 8103H 输入电流       */
    int16_t p_in;            /*!< 8104H 输入功率       */
    int16_t v_out;           /*!< 8105H 输出电压       */
    int16_t i_out;           /*!< 8106H 输出电流       */
    int16_t p_out;           /*!< 8107H 输出功率       */
    int16_t temp;            /*!< 8108H 温度           */
    uint16_t total_time;     /*!< 8109H 累计时间       */
    uint16_t run_time;       /*!< 810AH 运行时间       */
    uint16_t cap_percent;
} SuperCap_Msg_s;
#pragma pack()

typedef enum
{
    TYPE_NONE = 0,
    CMD,
    POWER,
    VOL,
    CURRENT,
    PERROR,
    PIN,
    POUT,
    TEMP,
} Cap_Type_e;

/* 超级电容实例 */
typedef struct
{
    CANInstance *can_ins;   // CAN实例
    SuperCap_Msg_s cap_msg; // 超级电容信息
    Cap_Type_e cap_send_type;
    uint8_t sender_group;
    uint8_t message_num;
} SuperCapInstance;

/* 超级电容初始化配置 */
typedef struct
{
    CAN_Init_Config_s can_config;
    Cap_Type_e cap_send_type;
} SuperCap_Init_Config_s;

/**
 * @brief 定义了一个结构体类型 `pm01_od_t`，用于表示设备的寄存器映射。
 *
 * 该结构体包含了设备的控制寄存器、状态寄存器、输入输出参数以及运行时间等信息。
 * 每个成员变量对应一个特定的寄存器地址，用于存储设备的相关数据。
 *
 */
typedef struct mb_reg_type
{
    uint8_t Running_state;
    csr_t sta_code;          /*!< 8100H 状态标志位     */
    fault_status_t err_code; /*!< 8101H 故障代码       */
    uint16_t ccr;            /*!< 控制寄存器  */
    uint16_t p_set;          /*!< 输入功率限制*/
    uint16_t v_set;          /*!< 输出电压设置*/
    uint16_t i_set;          /*!< 输出电流限制*/
    int16_t v_in;            /*!< 输入电压    */
    int16_t i_in;            /*!< 输入电流    */
    int16_t p_in;            /*!< 输入功率    */
    int16_t v_out;           /*!< 输出电压    */
    int16_t i_out;           /*!< 输出电流    */
    int16_t p_out;           /*!< 输出功率    */
    int16_t temp;            /*!< 温度        */
    uint16_t total_time;     /*!< 累计时间    */
    uint16_t run_time;       /*!< 运行时间    */
    uint16_t cap_percent;
} pm01_od_t;

typedef uint8_t (*SuperCap_Callback_t)(uint8_t *can_rx_data);

void MessageVector_Init();
SuperCapInstance *SuperCapInit();
uint8_t PM01_response_RunningState(uint8_t *can_rx_data);
uint8_t PM01_response_PowerSet(uint8_t *can_rx_data);
uint8_t PM01_response_VoltSet(uint8_t *can_rx_data);
uint8_t PM01_response_CurrtSet(uint8_t *can_rx_data);
uint8_t PM01_response_CMD(uint8_t *can_rx_data);
uint8_t PM01_Response_PowerIn(uint8_t *can_rx_data);
uint8_t PM01_Response_PowerOut(uint8_t *can_rx_data);
uint8_t PM01_Response_State(uint8_t *can_rx_data);
void pm01_cmd_send(uint16_t new_cmd, uint8_t save_flg);
void pm01_power_set(uint16_t new_power, uint8_t save_flg);
void pm01_voltage_set(uint16_t new_voltage, uint8_t save_flg);
void pm01_current_set(uint16_t new_current, uint8_t save_flg);
uint8_t PM01_Transmit_Poll(void);
#endif // !SUPER_CAP_Hd
