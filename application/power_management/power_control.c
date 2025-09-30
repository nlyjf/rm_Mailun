#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "main.h"
#include "power_control.h"
#include "message_center.h"
#include "referee_task.h"
#include "super_cap.h"

#define MAX_CAPACITY 10

extern pm01_od_t pm01_od;
static Publisher_t *power_control_pub;
static Subscriber_t *power_control_sub;
static float reserve_energy = 20000;
static Chassis_Power_Data_s Chassis_power_get;
static Chassis_Power_Update_s Chassis_power_feed;
// 定义一个静态变量，用于存储当前的电源状态
// 该变量的作用域局限于本文件内，无法被其他文件访问
// 通过这种方式，可以确保电源状态的管理封装在本模块内，提高了代码的模块化和安全性
static Control_Node *current_power_state;
volatile int motor_current_limit = 0;
static RingBuffer *Power_Buffer;

/**
 * 初始化环形缓冲区
 *
 * @param capacity 缓冲区的容量，表示可以存储的Control_Node元素数量
 * @return 返回指向创建的RingBuffer结构的指针，如果初始化失败则返回NULL
 *
 * 此函数首先会检查容量参数是否有效，如果容量小于等于0，则返回NULL
 * 然后，函数会尝试分配RingBuffer结构体的空间，如果分配失败同样返回NULL
 * 接着，函数会尝试为缓冲区分配内存，并初始化RingBuffer结构体中的成员
 * 如果缓冲区内存分配失败，会释放之前分配的RingBuffer结构体空间，并返回NULL
 * 最后，函数会设置环形缓冲区的头尾指针和读写指针，并返回指向该缓冲区的指针
 */
RingBuffer *Buffer_Init(uint8_t capacity)
{
    // 检查容量参数是否有效
    if (capacity <= 0)
    {
        return NULL; // 容量无效
    }

    // 分配RingBuffer结构体空间
    RingBuffer *rb = malloc(sizeof(RingBuffer));
    // 检查是否成功分配空间
    if (rb == NULL)
    {
        return NULL; // 分配失败
    }

    // 为缓冲区分配内存
    rb->buffer = calloc(capacity, sizeof(Control_Node));
    // 检查缓冲区内存是否成功分配
    if (rb->buffer == NULL)
    {
        free(rb);    // 释放之前分配的空间
        return NULL; // 分配失败
    }

    // 初始化环形缓冲区的头尾指针和读写指针
    rb->head = rb->buffer;
    rb->tail = rb->buffer + capacity;
    rb->write_ptr = rb->buffer;
    rb->read_ptr = rb->buffer;
    // 设置缓冲区容量
    rb->capacity = capacity;

    // 返回指向初始化的环形缓冲区的指针
    return rb;
}

/**
 * 向环形缓冲区中添加数据
 * @param rb 指向环形缓冲区的指针
 * @param pm01_s 指向要添加的数据结构的指针
 * @return 0表示操作失败，1表示操作成功
 *
 * 此函数将pm01_s指向的数据添加到环形缓冲区中
 * 如果缓冲区已满，则自动覆盖最旧的数据
 */
static inline uint8_t Buffer_Add(RingBuffer *rb, pm01_od_t *pm01_s)
{
    // 检查参数有效性
    // if (rb == NULL || pm01_s == NULL)
    // {
    //     return 0; // 参数无效
    // }

    // 检查缓冲区是否已满
    if (rb->write_ptr + 1 == rb->read_ptr ||
        (rb->write_ptr == rb->tail - 1 && rb->read_ptr == rb->head))
    {
        // 缓冲区已满，移动读指针以覆盖旧数据
        rb->read_ptr = (rb->read_ptr + 1 == rb->tail) ? rb->head : rb->read_ptr + 1;
    }

    // 将数据写入缓冲区
    rb->write_ptr->current_point = pm01_s->i_out;
    rb->write_ptr->power_point = pm01_s->p_out;
    rb->write_ptr->votalge_point = pm01_s->v_out;

    // 移动写指针
    rb->write_ptr = (rb->write_ptr + 1 == rb->tail) ? rb->head : rb->write_ptr + 1;

    return 1; // 写入成功
}

/**
 * 从环形缓冲区中读取数据
 * @param rb 指向环形缓冲区的指针
 * @param data 指向存储读取数据的结构的指针
 * @return 0表示操作失败，1表示操作成功
 *
 * 此函数从环形缓冲区中读取数据，并将其存储在data指向的结构中
 * 如果缓冲区为空，则返回失败
 */
uint8_t Buffer_Read(RingBuffer *rb, Control_Node *data)
{
    // 检查参数有效性
    if (rb == NULL || data == NULL)
    {
        return 0; // 参数无效
    }

    // 检查缓冲区是否为空
    if (rb->read_ptr == rb->write_ptr)
    {
        return 0; // 缓冲区为空
    }

    // 从缓冲区读取数据
    *data = *rb->read_ptr;
    // 移动读指针
    rb->read_ptr = (rb->read_ptr + 1 == rb->tail) ? rb->head : rb->read_ptr + 1;

    return 1; // 读取成功
}

/**
 * 计算环形缓冲区中所有数据的平均值
 * @param rb 指向环形缓冲区的指针
 * @return 指向存储计算结果的Control_Node结构的指针
 *
 * 此函数读取缓冲区中的所有数据，并计算电流、功率和电压的平均值
 * 结果存储在静态变量node1中，并返回其地址
 */
__attribute__((optimize("O3"))) static inline Control_Node *Power_Coculate(RingBuffer *rb)
{
    static Control_Node node1 = {0};
    int sum_current = 0, sum_power = 0, sum_votalge = 0;

    // 检查参数有效性
    if (rb == NULL)
    {
        return 0;
    }

    // 读取并累加缓冲区中的所有数据
    for (uint8_t i = 0; i < MAX_CAPACITY; i++)
    {
        Buffer_Read(rb, &node1);
        sum_current += node1.current_point;
        sum_power += node1.power_point;
        sum_votalge += node1.votalge_point;
    }

    // 计算平均值
    node1.current_point = sum_current / MAX_CAPACITY;
    node1.power_point = sum_power / MAX_CAPACITY;
    node1.votalge_point = sum_votalge / MAX_CAPACITY;

    // 返回计算结果的指针
    return &node1;
}

/**
 * 初始化电源控制模块
 * 该函数在系统启动时配置电源控制相关的资源和参数
 */
void Power_Control_Init(void)
{
    // 初始化消息向量，用于后续的消息传递和处理
    MessageVector_Init();
    // 初始化电源缓冲区，MAX_CAPACITY定义了缓冲区的最大容量
    Power_Buffer = Buffer_Init(MAX_CAPACITY);
    // 初始化超级电容，为电源控制做准备
    SuperCapInit();

    // 注册一个订阅者，用于接收底盘电源数据
    power_control_sub = SubRegister("chassis_power", sizeof(Chassis_Power_Data_s));
    // 注册一个发布者，用于发送电源控制的更新数据
    power_control_pub = PubRegister("chassis_power_feed", sizeof(Chassis_Power_Update_s));
}

/**
 * 电源控制主函数
 * 该函数负责执行电源控制逻辑，包括数据采集、处理和能量计算
 * 优化级别设置为O3，以提高执行效率
 */
__attribute__((optimize("O3"))) inline void Power_Control()
{
    // 静态变量，用于跟踪缓冲区中的数据计数
    static uint8_t buffer_count = 1;
    // 将电源数据添加到缓冲区中
    Buffer_Add(Power_Buffer, &pm01_od);
    Chassis_power_feed.v_out = pm01_od.v_out;
    
    // 从订阅的消息中获取底盘电源数据
    SubGetMessage(power_control_sub, &Chassis_power_get);

    // 当缓冲区满时，计算当前电源状态，并更新储备能量，然后重置缓冲区计数
    (buffer_count == MAX_CAPACITY) ? (current_power_state = Power_Coculate(Power_Buffer),
                                      reserve_energy -= (float)current_power_state->power_point * 0.001, buffer_count = 1)
                                   : (buffer_count = buffer_count++);

    PubPushMessage(power_control_pub, &Chassis_power_feed);
}
