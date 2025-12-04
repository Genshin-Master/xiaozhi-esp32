#include "SCSCL.hh"
#include <utility>
#include <cstring>

SCSCLDriver::SCSCLDriver(std::unique_ptr<ITransport> transport)
    : SCS(std::move(transport))
{
    std::memset(mem_, 0, sizeof(mem_));
    SCS::set_endian(1); // 大端
    SCS::set_level(1);  // 等级 1
}

// write position
int SCSCLDriver::write_position(uint8_t id, uint16_t position, uint16_t time_ms, uint16_t speed)
{
    uint8_t buf[6];
    host_to_scs(buf + 0, buf + 1, position);
    host_to_scs(buf + 2, buf + 3, time_ms);
    host_to_scs(buf + 4, buf + 5, speed);
    return generate_write(id, static_cast<uint8_t>(FT_Lib::SCS_REG::GOAL_POSITION_L), buf, 6);
}

int SCSCLDriver::register_write_position(uint8_t id, uint16_t position, uint16_t time_ms, uint16_t speed)
{
    uint8_t buf[6];
    host_to_scs(buf + 0, buf + 1, position);
    host_to_scs(buf + 2, buf + 3, time_ms);
    host_to_scs(buf + 4, buf + 5, speed);
    return register_write(id, static_cast<uint8_t>(FT_Lib::SCS_REG::GOAL_POSITION_L), buf, 6);
}

void SCSCLDriver::sync_write_positions(const uint8_t ids[], uint8_t id_count,
                                       const uint16_t positions[], const uint16_t times[], const uint16_t speeds[])
{
    // 临时缓冲，按原代码使用 32 * 6 大小上限
    uint8_t offbuf[32 * 6];
    for (uint8_t i = 0; i < id_count; ++i)
    {
        uint16_t t = times ? times[i] : 0;
        uint16_t v = speeds ? speeds[i] : 0;
        host_to_scs(offbuf + i * 6 + 0, offbuf + i * 6 + 1, positions[i]);
        host_to_scs(offbuf + i * 6 + 2, offbuf + i * 6 + 3, t);
        host_to_scs(offbuf + i * 6 + 4, offbuf + i * 6 + 5, v);
    }
    sync_write(ids, id_count, static_cast<uint8_t>(FT_Lib::SCS_REG::GOAL_POSITION_L), offbuf, 6);
}

int SCSCLDriver::set_pwm_mode(uint8_t id)
{
    uint8_t b[4] = {0, 0, 0, 0};
    return generate_write(id, static_cast<uint8_t>(FT_Lib::SCS_REG::MIN_ANGLE_LIMIT_L), b, 4);
}

int SCSCLDriver::write_pwm(uint8_t id, int16_t pwm_out)
{
    uint8_t buf[2];
    if (pwm_out < 0)
    {
        pwm_out = static_cast<int16_t>(-pwm_out);
        pwm_out |= (1 << 10);
    }
    host_to_scs(buf + 0, buf + 1, static_cast<uint16_t>(pwm_out));
    return generate_write(id, static_cast<uint8_t>(FT_Lib::SCS_REG::GOAL_TIME_L), buf, 2);
}

int SCSCLDriver::unlock_eeprom(uint8_t id)
{
    return write_byte(id, static_cast<uint8_t>(FT_Lib::SCSCL::LOCK), 0);
}

int SCSCLDriver::lock_eeprom(uint8_t id)
{
    return write_byte(id, static_cast<uint8_t>(FT_Lib::SCSCL::LOCK), 1);
}
