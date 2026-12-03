// Original BMI088 driver by yssickjgd (1345578933@qq.com).
// Copyright USTC-RoboWalker (c) 2025.
#include "bsp_bmi088_accel.h"

#include "1_Middleware/System/Timestamp/sys_timestamp.h"
#include "main.h"

#include <cmath>
#include <cstddef>
#include <cstring>

const float GRAVITY_ACCELERATION = 9.788f;

static_assert(offsetof(Struct_BMI088_Accel_Register, ACC_CONF_RW) == 0x40U,
              "BMI088 ACC_CONF register mapping must match the datasheet");
static_assert(offsetof(Struct_BMI088_Accel_Register, ACC_SOFTRESET_WO) == 0x7EU,
              "BMI088 ACC_SOFTRESET register mapping must match the datasheet");

constexpr uint8_t Class_BMI088_Accel::RegisterConfig[Class_BMI088_Accel::InitInstructionCount][2];
constexpr Enum_BSP_BMI088_Accel_Range Class_BMI088_Accel::Range;

void Class_BMI088_Accel::Init()
{
    spi_ = &SPI2_Manage_Object;
    csPort_ = BMI088_ACCEL__SPI_CS_GPIO_Port;
    csPin_ = BMI088_ACCEL__SPI_CS_Pin;

    while (registers_.ACC_CHIP_ID_RO != 0x1EU)
    {
        (void)ReadRegister(0x00U);
        Namespace_SYS_Timestamp::Delay_Millisecond(2U);
    }

    (void)WriteRegister(0x7EU, 0xB6U);
    Namespace_SYS_Timestamp::Delay_Millisecond(100U);

    registers_.ACC_CHIP_ID_RO = 0U;
    while (registers_.ACC_CHIP_ID_RO != 0x1EU)
    {
        (void)ReadRegister(0x00U);
        Namespace_SYS_Timestamp::Delay_Millisecond(2U);
    }

    for (uint8_t i = 0U; i < InitInstructionCount; ++i)
    {
        uint8_t value = 0U;
        do
        {
            (void)WriteRegister(RegisterConfig[i][0], RegisterConfig[i][1]);
            // Covers the power-mode transition and configuration settling time.
            Namespace_SYS_Timestamp::Delay_Millisecond(50U);
            (void)ReadRegister(RegisterConfig[i][0]);
            Namespace_SYS_Timestamp::Delay_Millisecond(2U);
            value = reinterpret_cast<const uint8_t *>(&registers_)[RegisterConfig[i][0]];
        } while (value != RegisterConfig[i][1]);
    }

    ReadRegisters(0x12U, 6U);
    Namespace_SYS_Timestamp::Delay_Millisecond(2U);
}

void Class_BMI088_Accel::SPI_RxCpltCallback(const uint8_t *tx,
                                             const uint8_t *rx,
                                             uint16_t txLength,
                                             uint16_t rxLength)
{
    if (tx == nullptr || rx == nullptr || txLength == 0U || rxLength == 0U)
    {
        return;
    }

    const uint8_t address = static_cast<uint8_t>(tx[0] & ~ReadMask);
    if (address >= sizeof(registers_))
    {
        return;
    }
    const uint16_t dataOffset = static_cast<uint16_t>(txLength);
    const uint16_t copyLength = static_cast<uint16_t>(
        (address + rxLength <= sizeof(registers_)) ? rxLength : sizeof(registers_) - address);
    if (copyLength > 0U)
    {
        std::memcpy(reinterpret_cast<uint8_t *>(&registers_) + address,
                    rx + dataOffset, copyLength);
    }

    if (address == 0x12U && rxLength >= 6U)
    {
        const float scale = static_cast<float>(1U << (static_cast<uint8_t>(Range) + 1U)) *
                            1.5f * GRAVITY_ACCELERATION / 32768.0f;
        rawAccel_[0] = static_cast<float>(registers_.ACC_X_RO) * scale;
        rawAccel_[1] = static_cast<float>(registers_.ACC_Y_RO) * scale;
        rawAccel_[2] = static_cast<float>(registers_.ACC_Z_RO) * scale;
        valid_ = std::isfinite(rawAccel_[0]) && std::isfinite(rawAccel_[1]) &&
                 std::isfinite(rawAccel_[2]);
    }
}

uint8_t Class_BMI088_Accel::SPI_Request_Accel()
{
    valid_ = false;
    return ReadRegisters(0x12U, 6U);
}

void Class_BMI088_Accel::Get_Raw_Accel(float out[3]) const
{
    if (out != nullptr)
    {
        out[0] = rawAccel_[0];
        out[1] = rawAccel_[1];
        out[2] = rawAccel_[2];
    }
}

bool Class_BMI088_Accel::Get_Valid_Flag() const
{
    return valid_;
}

uint8_t Class_BMI088_Accel::ReadRegister(uint8_t address) const
{
    spi_->Tx_Buffer[0] = static_cast<uint8_t>(address | ReadMask);
    return SPI_Transmit_Receive_Data(spi_->SPI_Handler, csPort_, csPin_,
                                     GPIO_PIN_RESET, 1U + RxReserved, 1U);
}

uint8_t Class_BMI088_Accel::ReadRegisters(uint8_t address, uint16_t length) const
{
    spi_->Tx_Buffer[0] = static_cast<uint8_t>(address | ReadMask);
    return SPI_Transmit_Receive_Data(spi_->SPI_Handler, csPort_, csPin_,
                                    GPIO_PIN_RESET, 1U + RxReserved, length);
}

uint8_t Class_BMI088_Accel::WriteRegister(uint8_t address, uint8_t value) const
{
    spi_->Tx_Buffer[0] = address;
    spi_->Tx_Buffer[1] = value;
    return SPI_Transmit_Data(spi_->SPI_Handler, csPort_, csPin_,
                             GPIO_PIN_RESET, 2U);
}
