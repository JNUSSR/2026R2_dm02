#ifndef BSP_BMI088_ACCEL_H
#define BSP_BMI088_ACCEL_H

#include "bsp_bmi088_accel_register.h"
#include "1_Middleware/Driver/SPI/drv_spi.h"

enum Enum_BSP_BMI088_Accel_Range : uint8_t
{
    BMI088_ACCEL_RANGE_3G = 0x00,
    BMI088_ACCEL_RANGE_6G,
    BMI088_ACCEL_RANGE_12G,
    BMI088_ACCEL_RANGE_24G,
};

class Class_BMI088_Accel
{
public:
    void Init();
    void SPI_RxCpltCallback(const uint8_t *tx,
                            const uint8_t *rx,
                            uint16_t txLength,
                            uint16_t rxLength);
    uint8_t SPI_Request_Accel();
    void Get_Raw_Accel(float out[3]) const;
    bool Get_Valid_Flag() const;

private:
    static constexpr uint8_t ReadMask = 0x80U;
    static constexpr uint8_t RxReserved = 1U;
    static constexpr Enum_BSP_BMI088_Accel_Range Range = BMI088_ACCEL_RANGE_24G;
    static constexpr uint8_t InitInstructionCount = 6U;
    static constexpr uint8_t RegisterConfig[InitInstructionCount][2] = {
        {0x7D, 0x04},
        {0x7C, 0x00},
        {0x40, 0xAB},
        {0x41, static_cast<uint8_t>(Range)},
        {0x53, 0x0A}, // INT1 output enabled, active high, push-pull.
        {0x58, 0x04},
    };

    Struct_SPI_Manage_Object *spi_ = nullptr;
    GPIO_TypeDef *csPort_ = nullptr;
    uint16_t csPin_ = 0U;
    Struct_BMI088_Accel_Register registers_{};
    float rawAccel_[3]{};
    bool valid_ = false;

    uint8_t ReadRegister(uint8_t address) const;
    uint8_t ReadRegisters(uint8_t address, uint16_t length) const;
    uint8_t WriteRegister(uint8_t address, uint8_t value) const;
};

#endif
