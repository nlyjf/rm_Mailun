#ifndef __POWER_CONTROL_H
#define __POWER_CONTROL_H

#include "bsp_can.h"

typedef struct power_control
{
    int16_t power_point;
    int16_t votalge_point;
    int16_t current_point;
    /* data */
}Control_Node;

typedef struct {
    Control_Node *buffer;       // 缓冲区数组
    Control_Node *head;         // 缓冲区起始地址
    Control_Node *tail;         // 缓冲区结束地址
    Control_Node *write_ptr;    // 写指针
    Control_Node *read_ptr;     // 读指针
    uint8_t capacity;           // 缓冲区容量
} RingBuffer;


void Power_Control_Init(void);
void Power_Control();


#endif
