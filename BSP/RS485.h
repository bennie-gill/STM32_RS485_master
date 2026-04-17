#ifndef __RS485_H
#define __RS485_H
#include "main.h"
#include "usart.h"
#include "gpio.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

#define RS485_RX_BUFFER_SIZE 64
extern uint8_t rx_buffer[RS485_RX_BUFFER_SIZE];

bool Send_to_Slave(uint8_t slave_addr, uint8_t sqe);
uint16_t Calculate_CRC16(uint8_t *data, uint16_t length);
void RS485_TX_MODE(void);
void RS485_RX_MODE(void);
void Process_Reply(uint8_t *rx_buffer,uint16_t len);
void Error_LED_On(void);
void Normal_LED_On(void);
void Error_LED_Off(void);
void Normal_LED_Off(void);
bool Three_Take_Two_Judgment(void);
void RS485_Poll_Slaves(void); // 轮询从机函数
void RS485_LED_Control_Task(void); // LED控制任务（处理自动熄灭）
void RS485_TxDone(void); // DMA 发送完成处理


typedef struct {
    uint8_t data1;
    uint8_t data2;
} SlaveData_TypeDef;

extern SlaveData_TypeDef slave_data[3]; // 存储从机数据的全局变量
extern uint32_t led_off_time; // LED自动熄灭时间戳
extern uint32_t error_led_off_time; // 错误LED自动熄灭时间戳
extern uint8_t current_slave_index; // 当前轮询从机索引（0/1/2）

#endif /* __RS485_H */

