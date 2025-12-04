#pragma once
#include <cstdint>
#include "SCS.hh"

// 寄存器与波特率常量（原 FT_Regs.h 中的 SCSCL 部分）
namespace FT_Lib
{
    namespace SCSCL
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

        // SCSCL 特有寄存器（公共部分已提取到 SCS_REG）
        enum Reg : uint8_t
        {
            LOCK = 48,
        };
    } // namespace SCSCL
} // namespace FT_Lib

class SCSCLDriver : public SCS
{
public:
    explicit SCSCLDriver(std::unique_ptr<ITransport> transport);
    ~SCSCLDriver() override = default;

    // C++ 风格接口（snake_case）
    int write_position(uint8_t id, uint16_t position, uint16_t time_ms, uint16_t speed);
    int register_write_position(uint8_t id, uint16_t position, uint16_t time_ms, uint16_t speed);

    void sync_write_positions(const uint8_t ids[], uint8_t id_count,
                              const uint16_t positions[], const uint16_t times[], const uint16_t speeds[]);

    int set_pwm_mode(uint8_t id);
    int write_pwm(uint8_t id, int16_t pwm_out);

    int unlock_eeprom(uint8_t id);
    int lock_eeprom(uint8_t id);
};
