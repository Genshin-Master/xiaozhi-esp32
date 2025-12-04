#pragma once
#include <cstdint>
#include "SCS.hh"

// 寄存器与波特率常量（原 FT_Regs.h 中的 SMS_STS 部分）
namespace FT_Lib
{
    namespace SMS_STS
    {
        enum Baud : uint8_t
        {
            BAUD_1M = 0,
            BAUD_0_5M = 1,
            BAUD_250K = 2,
            BAUD_128K = 3,
            BAUD_115200 = 4,
            BAUD_76800 = 5,
            BAUD_57600 = 6,
            BAUD_38400 = 7,
        };

        // SMS/STS 特有寄存器（公共部分已提取到 SCS_REG）
        enum Reg : uint8_t
        {
            OFS_L = 31,
            OFS_H = 32,
            MODE = 33,

            ACC = 41,
            LOCK = 55,
        };
    } // namespace SMS_STS
} // namespace FT_Lib

class SMS_STS_Driver : public SCS
{
public:
    explicit SMS_STS_Driver(std::unique_ptr<ITransport> transport);
    ~SMS_STS_Driver() override = default;

    int write_position_ex(uint8_t id, int16_t position, uint16_t speed, uint8_t acc);
    int register_write_position_ex(uint8_t id, int16_t position, uint16_t speed, uint8_t acc);
    void sync_write_position_ex(const uint8_t ids[], uint8_t id_count,
                                const int16_t positions[], const uint16_t speeds[], const uint8_t acc[]);

    int wheel_mode(uint8_t id);
    int write_speed(uint8_t id, int16_t speed, uint8_t acc);

    int calibration_offset(uint8_t id);

    int unlock_eeprom_ex(uint8_t id);
    int lock_eeprom_ex(uint8_t id);
};
