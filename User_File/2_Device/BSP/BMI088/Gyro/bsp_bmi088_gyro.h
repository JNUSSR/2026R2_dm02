#ifndef BSP_BMI088_GYRO_H
#define BSP_BMI088_GYRO_H

#include "bsp_bmi088_gyro_register.h"
#include "1_Middleware/Driver/SPI/drv_spi.h"

enum Enum_BSP_BMI088_Gyro_Range : uint8_t
{
    BMI088_GYRO_RANGE_2000DPS = 0x00,
    BMI088_GYRO_RANGE_1000DPS,
    BMI088_GYRO_RANGE_500DPS,
    BMI088_GYRO_RANGE_250DPS,
    BMI088_GYRO_RANGE_125DPS,
};

class Class_BMI088_Gyro
{
public:
    void Init();
    void SPI_RxCpltCallback(const uint8_t *tx,
                            const uint8_t *rx,
                            uint16_t txLength,
                            uint16_t rxLength);
    uint8_t SPI_Request_Gyro();
    void Get_Raw_Gyro(float out[3]) const;
    bool Get_Valid_Flag() const;

private:
    static constexpr uint8_t ReadMask = 0x80U;
    static constexpr Enum_BSP_BMI088_Gyro_Range Range = BMI088_GYRO_RANGE_2000DPS;
    static constexpr uint8_t InitInstructionCount = 5U;
    static constexpr uint8_t RegisterConfig[InitInstructionCount][2] = {
        {0x0F, static_cast<uint8_t>(Range)},
        {0x10, 0x82},
        {0x15, 0x80},
        {0x16, 0x01}, // INT3 active high, push-pull, matching EXTI rising edge.
        {0x18, 0x01},
    };

    Struct_SPI_Manage_Object *spi_ = nullptr;
    GPIO_TypeDef *csPort_ = nullptr;
    uint16_t csPin_ = 0U;
    Struct_BMI088_Gyro_Register registers_{};
    float rawGyro_[3]{};
    bool valid_ = false;

    uint8_t ReadRegister(uint8_t address) const;
    uint8_t ReadRegisters(uint8_t address, uint16_t length) const;
    uint8_t WriteRegister(uint8_t address, uint8_t value) const;
};

#endif
