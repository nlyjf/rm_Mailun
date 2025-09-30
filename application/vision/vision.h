/**
 * @file vision.h
 * @author yanshuoyu
 * @brief  二阶差分前馈pid计算和根据跟踪精度决定是否开火
 * @version 1.0
 * @date 2025-5-15
 *
 *
 */

#ifndef VISION_H
#define VISION_H

#include "controller.h"
#include "stdint.h"
#include "master_process.h"
#include "stdbool.h"
#include "bsp_dwt.h"



typedef struct {
    // Yaw轴数据
    float yaw_pid_output;    // Yaw轴PID输出
    float yaw_feedforward;   // Yaw轴前馈值
    float yaw_final_output;  // Yaw轴最终输出
    float yaw_target_vel;    // Yaw轴目标速度（一阶差分）
    float yaw_target_acc;    // Yaw轴目标加速度（二阶差分）
    
    // Pitch轴数据
    float pitch_pid_output;  // Pitch轴PID输出
    float pitch_feedforward; // Pitch轴前馈值
    float pitch_final_output;// Pitch轴最终输出
    float pitch_target_vel;  // Pitch轴目标速度（一阶差分）
    float pitch_target_acc;  // Pitch轴目标加速度（二阶差分）
    
    // 误差信息
    float yaw_error;         // Yaw轴误差
    float pitch_error;       // Pitch轴误差
    
    // 目标状态
    uint8_t can_shoot;       // 是否可以射击
} GimbalDebugData_t;



typedef struct {
    float pid_output;    // PID输出
    float feedforward;   // 前馈值
    float final_output;  // 最终输出
    float error;         // 当前误差
    float target_vel;    // 目标速度
    float target_acc;    // 目标加速度
} AxisDebug_t;

/**
 * @brief 云台控制器参数结构体
 */
typedef struct {
    // PID参数
    float Kp;          // 比例系数
    float Ki;          // 积分系数
    float Kd;          // 微分系数
    
    // 前馈参数
    float Kff;         // 前馈系数，用于提高响应速度
    
    // 状态变量
    float integral;    // 积分项
    float last_error;  // 上次误差
    float last_target; // 上次目标值
    float target_vel;  // 目标值变化速率（一阶差分）
    float last_target_vel; // 上次目标值变化速率
    float target_acc;  // 目标值加速度（二阶差分）
    
    // 时间相关
    float last_time;   // 上次更新时间(秒)
    float dt;          // 采样时间间隔(秒)
    
    // 限制
    float integral_limit;  // 积分限幅
    float output_limit;    // 输出限幅

    AxisDebug_t debug; 
} GimbalController_t;

/**
 * @brief 云台追踪控制器状态结构体
 */
typedef struct {
    GimbalController_t yaw_controller;   // Yaw轴控制器
    GimbalController_t pitch_controller; // Pitch轴控制器
    uint8_t lost_time;                   // 目标丢失后继续射击的时间计数
    bool initialized;                    // 控制器是否已初始化

    // 调试数据
    float yaw_error;       // Yaw轴误差
    float pitch_error;     // Pitch轴误差
    bool can_shoot; 
} GimbalTracker_t;

/**
 * @brief 初始化云台追踪控制器
 * 
 * @return GimbalTracker_t* 返回控制器指针
 */
GimbalTracker_t* GimbalTrackerInit(void);

/**
 * @brief 更新云台追踪控制器参数
 * 
 * @param tracker 控制器指针
 * @param yaw_kp Yaw轴比例系数
 * @param yaw_ki Yaw轴积分系数
 * @param yaw_kd Yaw轴微分系数
 * @param yaw_kff Yaw轴前馈系数
 * @param pitch_kp Pitch轴比例系数
 * @param pitch_ki Pitch轴积分系数
 * @param pitch_kd Pitch轴微分系数
 * @param pitch_kff Pitch轴前馈系数
 */
void GimbalTrackerUpdateParams(GimbalTracker_t* tracker, 
                              float yaw_kp, float yaw_ki, float yaw_kd, float yaw_kff,
                              float pitch_kp, float pitch_ki, float pitch_kd, float pitch_kff);

/**
 * @brief 重置云台追踪控制器状态
 * 
 * @param tracker 控制器指针
 */
void GimbalTrackerReset(GimbalTracker_t* tracker);

/**
 * @brief 计算云台控制输出
 * 
 * @param tracker 控制器指针
 * @param target_yaw 目标Yaw角度
 * @param current_yaw 当前Yaw角度
 * @param target_pitch 目标Pitch角度
 * @param current_pitch 当前Pitch角度
 * @param yaw_output 输出Yaw控制量
 * @param pitch_output 输出Pitch控制量
 * @return true 可以射击
 * @return false 不适合射击
 */
bool GimbalTrackerCalculate(GimbalTracker_t* tracker, 
                          float target_yaw, float current_yaw,
                          float target_pitch, float current_pitch,
                          float* yaw_output, float* pitch_output);

/**
 * @brief 获取目标速度信息
 * 
 * @param tracker 控制器指针
 * @param yaw_vel 输出Yaw轴目标速度
 * @param pitch_vel 输出Pitch轴目标速度
 */
void GimbalTrackerGetVelocity(GimbalTracker_t* tracker, float* yaw_vel, float* pitch_vel);

/**
 * @brief 获取云台控制器调试数据
 * 
 * @param tracker 控制器指针
 * @param debug_data 输出调试数据结构
 */
void GimbalTrackerGetDebugData(GimbalTracker_t* tracker, GimbalDebugData_t* debug_data);

#endif //VISION_H

