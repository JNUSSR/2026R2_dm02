#include "1_Middleware/Driver/SPI/drv_spi.h"

#include <cassert>
#include <cstdio>

int test_spi_ports[6]{};
bool init_finished = true;

namespace
{
uint32_t interruptMask = 0U;
uint32_t transferCount = 0U;
uint32_t callbackCount = 0U;
GPIO_TypeDef firstCs{};
GPIO_TypeDef secondCs{};
SPI_HandleTypeDef *currentSpi = nullptr;
Struct_SPI_Manage_Object *currentManager = nullptr;

void OnTransferComplete(uint8_t *, uint8_t *, uint16_t txLength, uint16_t rxLength)
{
    // Completion must release the old CS and ownership before the next DMA.
    assert(currentManager->Activate_GPIOx == nullptr);
    assert(firstCs.value == GPIO_PIN_SET);
    ++callbackCount;
    if (callbackCount == 1U)
    {
        assert(txLength == 2U && rxLength == 6U);
        assert(SPI_Transmit_Receive_Data(currentSpi, &secondCs, 2U,
                                         GPIO_PIN_RESET, 1U, 6U) == HAL_OK);
    }
    else
    {
        assert(txLength == 1U && rxLength == 6U);
        assert(secondCs.value == GPIO_PIN_SET);
    }
}
}

uint32_t __get_PRIMASK() { return interruptMask; }
void __disable_irq() { interruptMask = 1U; }
void __set_PRIMASK(uint32_t mask) { interruptMask = mask; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t, GPIO_PinState state)
{
    port->value = static_cast<uint32_t>(state);
}

HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef *, uint8_t *, uint16_t)
{
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *, uint8_t *, uint16_t, uint32_t)
{
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(
    SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t)
{
    ++transferCount;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(
    SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t, uint32_t)
{
    ++transferCount;
    return HAL_OK;
}

int main()
{
    TIM_TypeDef timer{123U, 3599999999U, 0U};
    TIM_HandleTypeDef timerHandle{&timer};
    SYS_Timestamp.Init(&timerHandle);
    assert(SYS_Timestamp.Get_Current_Timestamp() == 123U);
    assert(interruptMask == 0U);

    timer.CNT = 4U;
    timer.SR = TIM_SR_UIF;
    interruptMask = 1U;
    assert(SYS_Timestamp.Get_Current_Timestamp() == 3600000004ULL);
    assert(interruptMask == 1U);
    SYS_Timestamp.TIM_3600s_PeriodElapsedCallback();
    timer.SR = 0U;
    assert(SYS_Timestamp.Get_Current_Timestamp() == 3600000004ULL);
    interruptMask = 0U;

    Struct_SPI_Manage_Object *managers[] = {
        &SPI1_Manage_Object, &SPI2_Manage_Object, &SPI3_Manage_Object,
        &SPI4_Manage_Object, &SPI5_Manage_Object, &SPI6_Manage_Object};
    for (unsigned index = 0U; index < 6U; ++index)
    {
        SPI_HandleTypeDef spi{&test_spi_ports[index]};
        currentSpi = &spi;
        currentManager = managers[index];
        callbackCount = 0U;
        transferCount = 0U;
        firstCs.value = GPIO_PIN_SET;
        secondCs.value = GPIO_PIN_SET;
        SPI_Init(&spi, OnTransferComplete);
        assert(SPI_Transmit_Receive_Data(&spi, &firstCs, 1U,
                                         GPIO_PIN_RESET, 2U, 6U) == HAL_OK);
        assert(firstCs.value == GPIO_PIN_RESET);
        HAL_SPI_TxRxCpltCallback(&spi);
        assert(callbackCount == 1U && transferCount == 2U);
        // The outer completion must preserve the next transfer's ownership.
        assert(currentManager->Activate_GPIOx == &secondCs);
        assert(secondCs.value == GPIO_PIN_RESET);
        HAL_SPI_TxRxCpltCallback(&spi);
        assert(callbackCount == 2U);
        assert(currentManager->Activate_GPIOx == nullptr);
    }

    std::puts("SPI chain and timestamp wrap tests passed");
    return 0;
}
