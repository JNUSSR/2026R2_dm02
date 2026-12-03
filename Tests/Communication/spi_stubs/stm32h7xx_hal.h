#ifndef TEST_SPI_HAL_H
#define TEST_SPI_HAL_H

#include <cstdint>

enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT };
enum GPIO_PinState { GPIO_PIN_RESET, GPIO_PIN_SET };
struct GPIO_TypeDef { uint32_t value; };
struct SPI_HandleTypeDef { void *Instance; };
struct TIM_TypeDef { uint32_t CNT; uint32_t ARR; uint32_t SR; };
struct TIM_HandleTypeDef { TIM_TypeDef *Instance; };

extern int test_spi_ports[6];
#define SPI1 (&test_spi_ports[0])
#define SPI2 (&test_spi_ports[1])
#define SPI3 (&test_spi_ports[2])
#define SPI4 (&test_spi_ports[3])
#define SPI5 (&test_spi_ports[4])
#define SPI6 (&test_spi_ports[5])
#define TIM_SR_UIF 1U

uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(uint32_t mask);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(
    SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(
    SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t, uint32_t);
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *);
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *);

#endif
