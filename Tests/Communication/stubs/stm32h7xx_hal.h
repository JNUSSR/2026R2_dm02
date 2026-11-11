#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT };
enum HAL_UART_RxEventTypeTypeDef { HAL_UART_RXEVENT_TC, HAL_UART_RXEVENT_HT, HAL_UART_RXEVENT_IDLE };
enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_RX };
struct UART_HandleTypeDef { void *Instance; uint32_t RxState; };
extern int test_ports[10];
#define USART1 (&test_ports[0])
#define USART2 (&test_ports[1])
#define USART3 (&test_ports[2])
#define UART4 (&test_ports[3])
#define UART5 (&test_ports[4])
#define USART6 (&test_ports[5])
#define UART7 (&test_ports[6])
#define UART8 (&test_ports[7])
#define UART9 (&test_ports[8])
#define USART10 (&test_ports[9])
uint32_t HAL_GetTick();
uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(uint32_t);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *, uint16_t);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
#endif
