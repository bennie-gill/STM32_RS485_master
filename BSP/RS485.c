#include "RS485.h"

// ===== 全局变量定义 =====
SlaveData_TypeDef slave_data[3] = {0};  // 初始化从机数据存储
uint32_t led_off_time = 0;              // LED自动熄灭时间戳
uint32_t error_led_off_time = 0;        // 错误LED自动熄灭时间戳
uint8_t current_slave_index = 0;        // 当前轮询从机索引（0/1/2）
uint8_t poll_sequence = 0;              // 轮询序列号（每次递增）
static uint8_t tx_buffer[9];           // DMA 发送缓冲，必须为静态或全局
static volatile bool rs485_tx_busy = false; // 发送忙标志

bool Send_to_Slave(uint8_t slave_addr, uint8_t seq)
{
    if (rs485_tx_busy) {
        return false; // 上一次发送尚未完成，避免重叠发送
    }

    tx_buffer[0] = 0x55; // 帧头
    tx_buffer[1] = 0xAA; // 帧头B
    tx_buffer[2] = slave_addr; // 从机地址
    tx_buffer[3] = 0x07; // 数据长度
    tx_buffer[4] = 0x01; // 信息类型
    tx_buffer[5] = seq; // 序列号
    tx_buffer[6] = 0x5A; // 指令字
    uint16_t crc = Calculate_CRC16(tx_buffer + 2, 5); // 从ID开始计算
    tx_buffer[7] = crc & 0xFF; // CRC低字节
    tx_buffer[8] = (crc >> 8) & 0xFF; // CRC高字节

    HAL_UART_AbortReceive(&huart1); // 停止当前 DMA 接收，避免与发送冲突
    RS485_TX_MODE(); // 切换到发送模式
    if (HAL_UART_Transmit_DMA(&huart1, tx_buffer, 9) != HAL_OK) {
        RS485_RX_MODE();
        HAL_UART_Receive_DMA(&huart1, rx_buffer, RS485_RX_BUFFER_SIZE);
        return false;
    }

    rs485_tx_busy = true;
    return true;
}

uint16_t Calculate_CRC16(uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFF; // 初始值
    for (uint16_t i = 0; i < length; i++) {
        crc ^= data[i]; // 将数据与CRC寄存器异或
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) { // 如果最低位为1
                crc >>= 1; // 右移一位
                crc ^= 0xA001; // 与多项式异或
            } else {
                crc >>= 1; // 直接右移一位
            }
        }
    }
    return crc;
}

void RS485_TX_MODE(void)
{
    HAL_GPIO_WritePin(RS485_GPIO_Port, RS485_Pin, GPIO_PIN_SET); // 发送使能
}

void RS485_RX_MODE(void)
{
    HAL_GPIO_WritePin(RS485_GPIO_Port, RS485_Pin, GPIO_PIN_RESET); // 接收使能
}

void Process_Reply(uint8_t *rx_buffer,uint16_t len)
{
    if(len < 10) return; // 最小长度检查
    
    // 验证帧头：从站回复为0x55 0xCC
    if(rx_buffer[0] != 0x55 || rx_buffer[1] != 0xCC) return;
    
    uint16_t received_crc = rx_buffer[9]<<8|rx_buffer[8]; // 取CRC值
    
    // CRC验证：从ID到数据字2共6个字节
    // 计算范围: rx_buffer[2](ID) ~ rx_buffer[7](数据字2)
    //   [2]ID  [3]长度  [4]类型  [5]序列  [6]数据1  [7]数据2
    if(received_crc == Calculate_CRC16(rx_buffer+2, 6))
    {
        uint8_t slave_addr = rx_buffer[2];
        if(slave_addr >= 1 && slave_addr <= 3)
        {
            slave_data[slave_addr-1].data1 = rx_buffer[6]; 
            slave_data[slave_addr-1].data2 = rx_buffer[7];
        }
    } // CRC校验
    else
    {
        Error_LED_On(); // CRC错误指示
    }
    
    if(Three_Take_Two_Judgment())
    {
        Normal_LED_On();
        led_off_time = HAL_GetTick();
    }
}

bool Three_Take_Two_Judgment(void)
{
    uint8_t same_count = 0;
   if(slave_data[0].data1 == slave_data[1].data1&&slave_data[0].data2 == slave_data[1].data2)
   {
       same_count++;
   }
    if(slave_data[0].data1 == slave_data[2].data1 && slave_data[0].data2 == slave_data[2].data2)
    {
         same_count++;
    }
     if(slave_data[1].data1 == slave_data[2].data1 && slave_data[1].data2 == slave_data[2].data2)
    {
            same_count++;
    }
  
    return same_count >= 2; // 至少两个相同
}

void Error_LED_On(void)
{
    HAL_GPIO_WritePin(ERROR_LED_GPIO_Port, ERROR_LED_Pin, GPIO_PIN_SET);
    error_led_off_time = HAL_GetTick(); // 记录点亮时间，用于自动熄灭
}
void Normal_LED_On(void)
{
    HAL_GPIO_WritePin(NORMAL_LED_GPIO_Port, NORMAL_LED_Pin, GPIO_PIN_SET);
}
void Error_LED_Off(void)
{
    HAL_GPIO_WritePin(ERROR_LED_GPIO_Port, ERROR_LED_Pin, GPIO_PIN_RESET);
}
void Normal_LED_Off(void)
{
    HAL_GPIO_WritePin(NORMAL_LED_GPIO_Port, NORMAL_LED_Pin, GPIO_PIN_RESET);
}

void RS485_TxDone(void)
{
    rs485_tx_busy = false;
}

void RS485_Poll_Slaves(void)
{
    if (rs485_tx_busy) {
        return; // 正在发送时跳过本次轮询，避免重复发送
    }

    // 轮询当前从机
    if (Send_to_Slave(current_slave_index + 1, poll_sequence)) {
        current_slave_index = (current_slave_index + 1) % 3;
        poll_sequence++; // uint8_t 自然回绕
    }
}


void RS485_LED_Control_Task(void)
{
    uint32_t current_time = HAL_GetTick();
    
    // 正常LED：10秒后自动熄灭
    if (led_off_time > 0 && current_time - led_off_time >= 10000)
    {
        Normal_LED_Off();
        led_off_time = 0; // 标记已熄灭
    }
    
    // 错误LED：5秒后自动熄灭（可根据需求调整）
    if (error_led_off_time > 0 && current_time - error_led_off_time >= 5000)
    {
        Error_LED_Off();
        error_led_off_time = 0; // 标记已熄灭
    }
}

