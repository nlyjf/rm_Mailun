/**
 * @file vision.c
 * @author yanshuoyu
 * @brief  二阶差分前馈pid计算和根据跟踪精度决定是否开火
 * @version 1.0
 * @date 2025-5-15
 *
 *
 */

#include "vision.h"
#include <stdlib.h>
#include <math.h>
#include "bsp_dwt.h"

// 全局控制器实例
static GimbalTracker_t gimbal_tracker;

/**
 * @brief 低通滤波器，用于平滑差分计算
 * 
 * @param new_value 新值
 * @param old_value 旧值
 * @param alpha 滤波系数(0-1)，越大越接近新值
 * @return float 滤波后的值
 */
static float LowPassFilter(float new_value, float old_value, float alpha) {
    return alpha * new_value + (1.0f - alpha) * old_value;
}

/**
 * @brief 更新控制器状态(计算目标速度和加速度)
 * 
 * @param controller 控制器指针
 * @param target 目标值
 */
static void UpdateControllerState(GimbalController_t* controller, float target) {
    // 获取当前时间(秒)
    float current_time = DWT_GetTimeline_s();
    
    // 计算时间差
    float dt = current_time - controller->last_time;
    
    // 防止dt过小导致计算不稳定
    if(dt < 0.001f) { // 更小的阈值，因为DWT精度更高
        dt = 0.001f;
    }
    
    if(dt > 0.1f) { // 超过100ms未更新
        // 仅保存当前目标值和时间，不计算速度和加速度
        controller->last_target = target;
        controller->last_time = current_time;
        controller->dt = 0.01f; // 使用默认值
        
        // 速度和加速度置为0
        controller->target_vel = 0;
        controller->target_acc = 0;
        
        // 保存调试数据
        controller->debug.target_vel = 0;
        controller->debug.target_acc = 0;
        
        return;
    }
    
    controller->dt = dt;
    
    // 计算目标值的变化率（一阶差分）
    float current_target_vel = (target - controller->last_target) / dt;
    if(fabs(current_target_vel) > 50.0f) {
        // 速度不合理，可能是由于目标突变或数据异常
        current_target_vel = 0;
    }

    // 使用低通滤波平滑速度计算，alpha=0.7是滤波系数，可以调整
    controller->target_vel = LowPassFilter(current_target_vel, controller->target_vel, 0.3f);//0.5f
    
    // 计算目标值的加速度（二阶差分）
    float current_target_acc = (controller->target_vel - controller->last_target_vel) / dt;
    if(fabs(current_target_acc) > 100.0f) {
        // 加速度不合理，可能是由于速度突变
        current_target_acc = 0;
    }

    // 使用低通滤波平滑加速度计算
    controller->target_acc = LowPassFilter(current_target_acc, controller->target_acc, 0.2f);//0.3f
    
    // 保存调试数据 - 速度和加速度
    controller->debug.target_vel = controller->target_vel;
    controller->debug.target_acc = controller->target_acc;

    // 更新历史数据
    controller->last_target = target;
    controller->last_target_vel = controller->target_vel;
    controller->last_time = current_time;
}

/**
 * @brief 二阶差分前馈PID控制器计算函数
 * 
 * @param controller 控制器指针
 * @param target 目标值
 * @param current 当前值
 * @return float 控制输出
 */
static float CalculateControlOutput(GimbalController_t* controller, float target, float current) {
    // 更新状态
    UpdateControllerState(controller, target);
    
    // 计算误差
    float error = target - current;
    
    // 更新积分项 - 使用较小的积分时间以减小积累效应
    //float integration_dt = controller->dt * 0.5f; // 减小积分作用
    // 更新积分项
    controller->integral += error * controller->dt;
    
    // 积分限幅
    if(controller->integral > controller->integral_limit) 
        controller->integral = controller->integral_limit;
    else if(controller->integral < -controller->integral_limit) 
        controller->integral = -controller->integral_limit;
    
    // 积分衰减 - 避免长时间积累
    //controller->integral *= 0.95f; // 每次计算衰减5%

    // 计算微分项（误差变化率）
    float derivative = (error - controller->last_error) / controller->dt;
    controller->last_error = error;
    
    // 计算PID输出
    float pid_output = controller->Kp * error + 
                      controller->Ki * controller->integral + 
                      controller->Kd * derivative;
    
    // 计算前馈项（考虑目标的速度和加速度特性）
    float feedforward = 0.0f;
    if(fabs(controller->target_vel) < 10.0f && fabs(controller->target_acc) < 20.0f) {
        // 使用较小的前馈系数
        feedforward = controller->Kff * 0.2f * (controller->target_vel + 0.05f * controller->target_acc);
    }

    // 计算总输出
    float output = pid_output + feedforward;
    
    // 输出限幅
    if(output > controller->output_limit)
        output = controller->output_limit;
    else if(output < -controller->output_limit)
        output = -controller->output_limit;
    

    // 保存精简调试数据
    controller->debug.error = error;
    controller->debug.pid_output = pid_output;
    controller->debug.feedforward = feedforward;
    controller->debug.final_output = output;

    return output;
}

/**
 * @brief 检查当前跟踪精度是否允许射击
 * 
 * @param tracker 控制器指针
 * @param yaw_error Yaw轴误差
 * @param pitch_error Pitch轴误差
 * @return true 跟踪精度足够高，可以射击
 * @return false 跟踪精度不足，不建议射击
 */
static bool CanShoot(GimbalTracker_t* tracker, float yaw_error, float pitch_error) {
    // 保存误差数据到调试结构
    tracker->yaw_error = yaw_error;
    tracker->pitch_error = pitch_error;
    
    // 基础精度判断
    bool accurate = (fabs(yaw_error) <= 0.8f && fabs(pitch_error) <= 0.8f);//0.8f
    
    // 目标运动速度判断
    bool stable_target = (fabs(tracker->yaw_controller.target_vel) < 0.7f && 
                         fabs(tracker->pitch_controller.target_vel) < 0.7f);//1.0f
    
    // 判断是否满足射击条件：精度足够高且目标相对稳定
    if(accurate && stable_target) {
        tracker->lost_time = 2; // 设置缓冲时间
        tracker->can_shoot = true;
        return true;
    } 
    // 或者在失去目标后的短暂时间内仍允许射击
    else if(tracker->lost_time > 0) {
        tracker->lost_time--;
        tracker->can_shoot = true;
        return true;
    }
    
    tracker->can_shoot = false;
    return false;
}

// // Yaw
// .Kp = 3.0f,  // 降低比例系数，减少大偏差时的过冲
// .Ki = 0.03f, // 适当降低积分系数
// .Kd = 0.3f,  // 增加微分系数，提高阻尼
// .Kff = 1.0f, // 增加前馈系数，提高对目标运动的预测能力

// // Pitch
// .Kp = 2.5f,
// .Ki = 0.02f,
// .Kd = 0.15f,
// .Kff = 0.8f,

GimbalTracker_t* GimbalTrackerInit(void) {
    // 初始化Yaw控制器
    gimbal_tracker.yaw_controller = (GimbalController_t){
        .Kp = 1.0f,         // 大幅降低，原值6.0f
        .Ki = 0.001f,       // 大幅降低，原值0.05f
        .Kd = 0,        // 大幅降低，原值0.2f
        .Kff = 0.1f,       // 大幅降低，原值0.8f    // 前馈系数
        .integral = 0,
        .last_error = 0,
        .last_target = 0,
        .target_vel = 0,
        .last_target_vel = 0,
        .target_acc = 0,
        .last_time = DWT_GetTimeline_s(),  // 使用DWT获取秒级时间戳
        .dt = 0.001f,
        .integral_limit = 0.5f,
        .output_limit = 30.0f
    };
    
    // 初始化Pitch控制器
    gimbal_tracker.pitch_controller = (GimbalController_t){
        .Kp = 1.0f,         // 大幅降低，原值5.0f
        .Ki = 0.005f,      // 大幅降低，原值0.03f
        .Kd = 0,       // 大幅降低，原值0.1f
        .Kff = 0.1f,       // 大幅降低，原值0.6f     // 前馈系数
        .integral = 0,
        .last_error = 0,
        .last_target = 0,
        .target_vel = 0,
        .last_target_vel = 0,
        .target_acc = 0,
        .last_time = DWT_GetTimeline_s(),  // 使用DWT获取秒级时间戳
        .dt = 0.001f,
        .integral_limit = 0.3f,
        .output_limit = 30.0f
    };
    
    gimbal_tracker.lost_time = 0;
    gimbal_tracker.initialized = true;
    
    return &gimbal_tracker;
}

void GimbalTrackerUpdateParams(GimbalTracker_t* tracker, 
                              float yaw_kp, float yaw_ki, float yaw_kd, float yaw_kff,
                              float pitch_kp, float pitch_ki, float pitch_kd, float pitch_kff) {
    if(tracker == NULL || !tracker->initialized) return;
    
    tracker->yaw_controller.Kp = yaw_kp;
    tracker->yaw_controller.Ki = yaw_ki;
    tracker->yaw_controller.Kd = yaw_kd;
    tracker->yaw_controller.Kff = yaw_kff;
    
    tracker->pitch_controller.Kp = pitch_kp;
    tracker->pitch_controller.Ki = pitch_ki;
    tracker->pitch_controller.Kd = pitch_kd;
    tracker->pitch_controller.Kff = pitch_kff;
}

void GimbalTrackerReset(GimbalTracker_t* tracker) {
    if(tracker == NULL || !tracker->initialized) return;
    
    // 重置Yaw控制器状态
    tracker->yaw_controller.integral = 0;
    tracker->yaw_controller.last_error = 0;
    tracker->yaw_controller.target_vel = 0;
    tracker->yaw_controller.target_acc = 0;
    tracker->yaw_controller.last_time = DWT_GetTimeline_s();  // 重置时间戳
    
    // 重置Pitch控制器状态
    tracker->pitch_controller.integral = 0;
    tracker->pitch_controller.last_error = 0;
    tracker->pitch_controller.target_vel = 0;
    tracker->pitch_controller.target_acc = 0;
    tracker->pitch_controller.last_time = DWT_GetTimeline_s();  // 重置时间戳
    
    // 重置丢失时间计数
    tracker->lost_time = 0;
}

bool GimbalTrackerCalculate(GimbalTracker_t* tracker, 
                          float target_yaw, float current_yaw,
                          float target_pitch, float current_pitch,
                          float* yaw_output, float* pitch_output) {
    if(tracker == NULL || !tracker->initialized || yaw_output == NULL || pitch_output == NULL) 
        return false;
    
    // 计算控制输出
    *yaw_output = CalculateControlOutput(&tracker->yaw_controller, target_yaw, current_yaw);
    *pitch_output = CalculateControlOutput(&tracker->pitch_controller, target_pitch, current_pitch);
    
    // 计算当前跟踪误差
    float yaw_error = target_yaw - current_yaw;
    float pitch_error = target_pitch - current_pitch;
    
    // 返回是否可以射击
    return CanShoot(tracker, yaw_error, pitch_error);
}

void GimbalTrackerGetVelocity(GimbalTracker_t* tracker, float* yaw_vel, float* pitch_vel) {
    if(tracker == NULL || !tracker->initialized) return;
    
    if(yaw_vel != NULL) {
        *yaw_vel = tracker->yaw_controller.target_vel;
    }
    
    if(pitch_vel != NULL) {
        *pitch_vel = tracker->pitch_controller.target_vel;
    }
}

/**
 * @brief 获取云台控制器调试数据
 * 
 * @param tracker 控制器指针
 * @param debug_data 输出调试数据结构
 */
void GimbalTrackerGetDebugData(GimbalTracker_t* tracker, GimbalDebugData_t* debug_data) {
    if(tracker == NULL || debug_data == NULL || !tracker->initialized) 
        return;
    
    // 填充调试数据结构 - PID输出、前馈和最终输出
    debug_data->yaw_pid_output = tracker->yaw_controller.debug.pid_output;
    debug_data->yaw_feedforward = tracker->yaw_controller.debug.feedforward;
    debug_data->yaw_final_output = tracker->yaw_controller.debug.final_output;
    
    debug_data->pitch_pid_output = tracker->pitch_controller.debug.pid_output;
    debug_data->pitch_feedforward = tracker->pitch_controller.debug.feedforward;
    debug_data->pitch_final_output = tracker->pitch_controller.debug.final_output;
    
    // 填充速度和加速度数据
    debug_data->yaw_target_vel = tracker->yaw_controller.debug.target_vel;
    debug_data->yaw_target_acc = tracker->yaw_controller.debug.target_acc;
    debug_data->pitch_target_vel = tracker->pitch_controller.debug.target_vel;
    debug_data->pitch_target_acc = tracker->pitch_controller.debug.target_acc;
    
    // 填充误差数据
    debug_data->yaw_error = tracker->yaw_error;
    debug_data->pitch_error = tracker->pitch_error;
    
    // 射击决策
    debug_data->can_shoot = tracker->can_shoot;
}
