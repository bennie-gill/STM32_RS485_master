#include "RS485_Slave.h"
#include "RS485.h"

/* ===== 全局缓冲区 ===== */
uint8_t rs485_rx_buffer[RS485_RX_BUFFER_SIZE] = {0};
static uint8_t rs485_tx_buffer[RS485_RESPONSE_FRAME_LEN] = {0};

/* ===== CRC16 计算函数 ===== */
static uint16_t RS485_Slave_CalculateCrc(uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

uint16_t RS485_Calculate_CRC16(uint8_t *data, uint16_t length)
{
    return RS485_Slave_CalculateCrc(data, length);
}

void RS485_Slave_Init(void)
{
    RS485_RX_MODE();

    __HAL_UART_CLEAR_FLAG(&huart1, UART_FLAG_IDLE);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart1, rs485_rx_buffer, RS485_RX_BUFFER_SIZE);
}

/* ===== 请求帧校验 ===== */
static bool RS485_Slave_CheckRequest(const uint8_t *buffer, uint16_t len)
{
    if (len < RS485_REQUEST_FRAME_LEN) {
        return false;
    }

    if (buffer[0] != 0x55 || buffer[1] != 0xAA) {
        return false;
    }

    if (buffer[2] != RS485_SLAVE_ADDR) {
        return false;
    }

    if (buffer[3] != 0x07 || buffer[4] != 0x01) {
        return false;
    }

    uint16_t received_crc = buffer[7] | (buffer[8] << 8);
    uint16_t calc_crc = RS485_Slave_CalculateCrc((uint8_t *)&buffer[2], 5);
    return (received_crc == calc_crc);
}

/**
 * @brief 获取从机采样数据1（弱定义，可被用户重写）
 * @return 数据字1
 */
__weak
uint8_t RS485_Slave_GetData1(void)
{
    /* TODO: 根据实际从机传感器/状态填充数据 */
    return 0x12;
}

uint8_t RS485_Slave_GetData2(void)
{
    /* TODO: 根据实际从机传感器/状态填充数据 */
    return 0x34;
}

void RS485_Slave_SendResponse(uint8_t seq, uint8_t data1, uint8_t data2)
{
    /* 构造应答帧 */
    rs485_tx_buffer[0] = SLAVE_RESPONSE_HEADER1;     /* 0x55 */
    rs485_tx_buffer[1] = SLAVE_RESPONSE_HEADER2;     /* 0xCC */
    rs485_tx_buffer[2] = RS485_SLAVE_ADDR;           /* 从机地址 */
    rs485_tx_buffer[3] = 0x07;                       /* 数据长度 */
    rs485_tx_buffer[4] = 0x01;                       /* 类型 */
    rs485_tx_buffer[5] = seq;                        /* 序列号 */
    rs485_tx_buffer[6] = data1;                      /* 数据字1 */
    rs485_tx_buffer[7] = data2;                      /* 数据字2 */

    /* 计算 CRC（从地址开始，6字节） */
    uint16_t crc = RS485_Slave_CalculateCrc(&rs485_tx_buffer[2], 6);
    rs485_tx_buffer[8] = crc & 0xFF;
    rs485_tx_buffer[9] = (crc >> 8) & 0xFF;

    /* 切换到发送模式并发送 */
    RS485_TX_MODE();
    HAL_UART_Transmit_DMA(&huart1, rs485_tx_buffer, RS485_RESPONSE_FRAME_LEN);
}

/* ===== 处理主机请求 ===== */
bool RS485_Slave_ProcessRequest(void)
{
    uint16_t rx_len = RS485_RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart1.hdmarx);

    if (!RS485_Slave_CheckRequest(rs485_rx_buffer, rx_len)) {
        return false;
    }

    uint8_t seq = buffer[5];
    uint8_t data1 = RS485_Slave_GetData1();
    uint8_t data2 = RS485_Slave_GetData2();

    RS485_Slave_SendResponse(seq, data1, data2);
}

void RS485_Slave_HandleIdleLine(void)
{
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(&huart1);

        uint16_t dma_remain = __HAL_DMA_GET_COUNTER(huart1.hdmarx);
        uint16_t rx_len = RS485_RX_BUFFER_SIZE - dma_remain;

        /* 先停止接收，防止 DMA 继续写入 */
        HAL_UART_AbortReceive(&huart1);

        bool handled = false;
        if (rx_len >= RS485_REQUEST_FRAME_LEN) {
            handled = RS485_Slave_ProcessRequest(rs485_rx_buffer, rx_len);
        }

        /* 如果没有发送应答，继续重启接收 */
        if (!handled) {
            HAL_UART_Receive_DMA(&huart1, rs485_rx_buffer, RS485_RX_BUFFER_SIZE);
        }
    }
}
