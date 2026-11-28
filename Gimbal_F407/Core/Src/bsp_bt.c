/**
  ******************************************************************************
  * @file    bsp_bt.c
  * @brief   BSP 层: HC-05 蓝牙串口 (USART2, 9600)
  *
  * 接线:
  *   HC-05 TX  -> PA3 (USART2_RX)
  *   HC-05 RX  -> PA2 (USART2_TX)
  *   HC-05 VCC -> 5V
  *   HC-05 GND -> GND
  ******************************************************************************
  */

#include "bsp_bt.h"

#include "main.h"

#define BSP_BT_RX_SIZE 256u

static UART_HandleTypeDef s_huart2;

static uint8_t  s_rx_buf[BSP_BT_RX_SIZE];
static uint8_t  s_rx_byte;
static volatile uint32_t s_head;
static volatile uint32_t s_tail;

static volatile uint8_t s_mirror = 0u;

void BspBt_SetMirror(uint8_t on)
{
    s_mirror = on;
}

uint8_t BspBt_MirrorEnabled(void)
{
    return s_mirror;
}

void BspBt_Send(const uint8_t *data, size_t len)
{
    if (data == 0 || len == 0u) {
        return;
    }

    (void)HAL_UART_Transmit(&s_huart2, (uint8_t *)data, (uint16_t)len, 100u);
}

void BspBt_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA2 = USART2_TX, PA3 = USART2_RX */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    s_huart2.Instance          = USART2;
    s_huart2.Init.BaudRate     = 9600;   /* HC-05 出厂默认 */
    s_huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    s_huart2.Init.StopBits     = UART_STOPBITS_1;
    s_huart2.Init.Parity       = UART_PARITY_NONE;
    s_huart2.Init.Mode         = UART_MODE_TX_RX;
    s_huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    s_huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    (void)HAL_UART_Init(&s_huart2);

    HAL_NVIC_SetPriority(USART2_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    (void)HAL_UART_Receive_IT(&s_huart2, &s_rx_byte, 1u);
}

int BspBt_GetByte(void)
{
    if (s_tail == s_head) {
        return -1;
    }

    const uint8_t b = s_rx_buf[s_tail];
    s_tail = (s_tail + 1u) % BSP_BT_RX_SIZE;
    return (int)b;
}

/** 中断入口, 由 USART2_IRQHandler 调用 */
void BspBt_IrqHandler(void)
{
    HAL_UART_IRQHandler(&s_huart2);
}

/** 收到 1 字节: 入队并重新挂接收。
    真正的 HAL 回调在 bsp_uart.c 里, 那里按 Instance 分发到这里 ——
    HAL 的 RxCpltCallback 是弱符号, 全工程只能有一个强定义。 */
void BspBt_OnRxComplete(void)
{
    const uint32_t next = (s_head + 1u) % BSP_BT_RX_SIZE;

    if (next != s_tail) {
        s_rx_buf[s_head] = s_rx_byte;
        s_head = next;
    }

    (void)HAL_UART_Receive_IT(&s_huart2, &s_rx_byte, 1u);
}
