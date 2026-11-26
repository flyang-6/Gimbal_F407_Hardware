/**
  ******************************************************************************
  * @file    bsp_uart.c
  * @brief   BSP 层: USART1 非阻塞发送 (环形缓冲 + 中断发送)
  *
  * 为什么这么写:
  *   printf("Roll: %.2f ...") 一行约 45 字节。115200 波特下要 3.9ms,
  *   而控制任务是 10ms 周期 —— 阻塞式打印会吃掉 40% 的 CPU 时间,
  *   并让控制周期抖动。改成"任务只入队, 中断负责搬运"后,
  *   任务侧开销只有几十纳秒。
  *
  * 数据流:
  *   任务/printf --BspUart_Write()--> ring buffer --> USART1 中断 --> 引脚
  ******************************************************************************
  */

#include "bsp_uart.h"
#include "bsp_bt.h"
#include "usart.h"

#include "FreeRTOS.h"
#include "semphr.h"

#include <stdio.h>
#include <string.h>

#define BSP_UART_TX_BUF_SIZE 2048u

static uint8_t s_tx_buf[BSP_UART_TX_BUF_SIZE];

/* 生产者(任务)只改 s_head; 消费者(中断)只改 s_tail */
static volatile uint32_t s_head;
static volatile uint32_t s_tail;

static volatile uint8_t  s_tx_busy;  /* 1 = USART1 正在发 */
static volatile uint16_t s_tx_len;   /* 本次发送的字节数 */
static volatile uint32_t s_dropped;  /* 缓冲满丢掉的字节数 */

/*---------------------------------------------------------------------------*/
/* 接收: 中断每次收 1 字节, 丢进环形缓冲, 由任务侧取走                          */
/*---------------------------------------------------------------------------*/
#define BSP_UART_RX_BUF_SIZE 256u

static uint8_t s_rx_buf[BSP_UART_RX_BUF_SIZE];
static uint8_t s_rx_byte;                 /* HAL 的接收落脚点(必须常驻) */
static volatile uint32_t s_rx_head;       /* 中断写 */
static volatile uint32_t s_rx_tail;       /* 任务读 */

/* 打印互斥量: 保证同一时刻只有一个任务在 printf */
static SemaphoreHandle_t s_log_lock = NULL;

/**
  * @brief  启动一次发送。调用者需保证已关中断(见 prv_kick_critical)。
  */
static void prv_start_tx(void)
{
    uint32_t tail = s_tail;
    uint32_t head = s_head;
    uint32_t len;

    if (s_tx_busy || head == tail) {
        return;
    }

    /* 环形缓冲可能跨越末尾, 一次只发连续的一段 */
    len = (head > tail) ? (head - tail) : (BSP_UART_TX_BUF_SIZE - tail);

    s_tx_len  = (uint16_t)len;
    s_tx_busy = 1;

    if (HAL_UART_Transmit_IT(&huart1, &s_tx_buf[tail], (uint16_t)len) != HAL_OK) {
        s_tx_busy = 0; /* 启动失败(HAL 忙), 等下次调用再试 */
    }
}

/**
  * @brief  在临界区里安全地启动发送(任务与中断都会调用)。
  */
static void prv_kick(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    prv_start_tx();
    __set_PRIMASK(primask);
}

void BspUart_Init(void)
{
    s_head    = 0u;
    s_tail    = 0u;
    s_tx_busy = 0u;
    s_tx_len  = 0u;
    s_dropped = 0u;

    s_rx_head = 0u;
    s_rx_tail = 0u;
    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);

    /* 注意: 这里绝对不能创建互斥量!
       调度器启动前 uxCriticalNesting 的初值是 0xAAAAAAAA, FreeRTOS 的
       临界区退出时不会把 BASEPRI 清零, 结果是中断被永久屏蔽,
       SysTick 进不来, HAL_Delay/HAL 超时全部死等。
       互斥量改由 BspUart_InitMutex() 在任务里创建。 */

    /* 不让 stdio 在 newlib 里攒着不发 */
    (void)setvbuf(stdout, NULL, _IONBF, 0);
}

void BspUart_InitMutex(void)
{
    if (s_log_lock == NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        s_log_lock = xSemaphoreCreateMutex();
    }
}

void BspUart_Lock(void)
{
    if (s_log_lock != NULL) {
        (void)xSemaphoreTake(s_log_lock, portMAX_DELAY);
    }
}

void BspUart_Unlock(void)
{
    if (s_log_lock != NULL) {
        (void)xSemaphoreGive(s_log_lock);
    }
}

size_t BspUart_Write(const uint8_t *data, size_t len)
{
    size_t written = 0u;

    if (data == NULL) {
        return 0u;
    }

    while (written < len) {
        uint32_t head = s_head;
        uint32_t next = (head + 1u) % BSP_UART_TX_BUF_SIZE;

        if (next == s_tail) { /* 缓冲满: 丢弃剩余, 不阻塞 */
            s_dropped += (uint32_t)(len - written);
            break;
        }

        s_tx_buf[head] = data[written];
        s_head = next;
        written++;
    }

    prv_kick();
    return written;
}

uint32_t BspUart_DroppedBytes(void)
{
    return s_dropped;
}

int BspUart_GetByte(void)
{
    if (s_rx_tail == s_rx_head) {
        return -1;
    }

    const uint8_t b = s_rx_buf[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1u) % BSP_UART_RX_BUF_SIZE;
    return (int)b;
}

uint32_t BspUart_RxAvailable(void)
{
    const uint32_t head = s_rx_head;
    const uint32_t tail = s_rx_tail;

    return (head >= tail) ? (head - tail) : (BSP_UART_RX_BUF_SIZE - (tail - head));
}

/**
  * @brief  收到 1 字节: 入队并立刻重新挂上接收。
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {   /* 蓝牙 */
        BspBt_OnRxComplete();
        return;
    }

    if (huart->Instance != USART1) {
        return;
    }

    const uint32_t next = (s_rx_head + 1u) % BSP_UART_RX_BUF_SIZE;

    if (next != s_rx_tail) {  /* 满了就丢, 不阻塞 */
        s_rx_buf[s_rx_head] = s_rx_byte;
        s_rx_head = next;
    }

    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

/**
  * @brief  接收出错(溢出/噪声/帧错误): 清标志后重新挂接收, 否则会永久收不到数据。
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) {
        return;
    }

    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

/**
  * @brief  HAL 发送完成回调 (中断上下文)。继续搬下一段。
  */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) {
        return;
    }

    s_tail    = (s_tail + s_tx_len) % BSP_UART_TX_BUF_SIZE;
    s_tx_busy = 0u;

    prv_start_tx(); /* 已在中断里, 不需要再关中断 */
}

/*---------------------------------------------------------------------------*/
/* newlib 适配: 让 printf 走到上面的环形缓冲                                  */
/*---------------------------------------------------------------------------*/

/* syscalls.c 里的 _write 是 weak, 这里给强定义, printf 一次就整行入队 */
int _write(int file, char *ptr, int len)
{
    (void)file;
    return (int)BspUart_Write((const uint8_t *)ptr, (size_t)len);
}

/* 兼容直接调用 putchar 的代码 */
int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;

    (void)BspUart_Write(&c, 1u);
    return ch;
}
