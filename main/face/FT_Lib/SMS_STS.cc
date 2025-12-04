#include "SMS_STS.hh"
#include <cstring>
#include <utility>

SMS_STS_Driver::SMS_STS_Driver(std::unique_ptr<ITransport> transport)
    : SCS(std::move(transport))
{
    SCS::set_endian(0); // 小端
    SCS::set_level(1);  // 等级 1
}

// WritePosEx
int SMS_STS_Driver::write_position_ex(uint8_t id, int16_t position, uint16_t speed, uint8_t acc)
{
    uint8_t buf[7];
    if (position < 0)
    {
        position = static_cast<int16_t>(-position);
        position |= static_cast<int16_t>(1 << 15);
    }
    buf[0] = acc;
    host_to_scs(buf + 1, buf + 2, static_cast<uint16_t>(position));
    host_to_scs(buf + 3, buf + 4, 0);
    host_to_scs(buf + 5, buf + 6, speed);
    return generate_write(id, static_cast<uint8_t>(FT_Lib::SMS_STS::ACC), buf, 7);
}

int SMS_STS_Driver::register_write_position_ex(uint8_t id, int16_t position, uint16_t speed, uint8_t acc)
{
    uint8_t buf[7];
    if (position < 0)
    {
        position = static_cast<int16_t>(-position);
        position |= static_cast<int16_t>(1 << 15);
    }
    buf[0] = acc;
    host_to_scs(buf + 1, buf + 2, static_cast<uint16_t>(position));
    host_to_scs(buf + 3, buf + 4, 0);
    host_to_scs(buf + 5, buf + 6, speed);
    return register_write(id, static_cast<uint8_t>(FT_Lib::SMS_STS::ACC), buf, 7);
}

void SMS_STS_Driver::sync_write_position_ex(const uint8_t ids[], uint8_t id_count,
                                            const int16_t positions[], const uint16_t speeds[], const uint8_t acc[])
{
    uint8_t offbuf[32 * 7];
    for (uint8_t i = 0; i < id_count; ++i)
    {
        int16_t pos = positions[i];
        if (pos < 0)
        {
            pos = static_cast<int16_t>(-pos);
            pos |= static_cast<int16_t>(1 << 15);
        }
        uint16_t sp = speeds ? speeds[i] : 0;
        offbuf[i * 7 + 0] = acc ? acc[i] : 0;
        host_to_scs(offbuf + i * 7 + 1, offbuf + i * 7 + 2, static_cast<uint16_t>(pos));
        host_to_scs(offbuf + i * 7 + 3, offbuf + i * 7 + 4, 0);
        host_to_scs(offbuf + i * 7 + 5, offbuf + i * 7 + 6, sp);
    }
    sync_write(ids, id_count, static_cast<uint8_t>(FT_Lib::SMS_STS::ACC), offbuf, 7);
}

int SMS_STS_Driver::wheel_mode(uint8_t id)
{
    return write_byte(id, static_cast<uint8_t>(FT_Lib::SMS_STS::MODE), 1);
}

int SMS_STS_Driver::write_speed(uint8_t id, int16_t speed, uint8_t acc)
{
    uint8_t buf[2];
    if (speed < 0)
    {
        speed = static_cast<int16_t>(-speed);
        speed |= static_cast<int16_t>(1 << 15);
    }
    // 原代码先 genWrite ACC then genWrite speed; 这里直接按照原逻辑实现
    uint8_t acc_buf[1] = {acc};
    generate_write(id, static_cast<uint8_t>(FT_Lib::SMS_STS::ACC), acc_buf, 1);

    host_to_scs(buf + 0, buf + 1, static_cast<uint16_t>(speed));
    generate_write(id, static_cast<uint8_t>(FT_Lib::SCS_REG::GOAL_SPEED_L), buf, 2);
    return 1;
}

int SMS_STS_Driver::calibration_offset(uint8_t id)
{
    return write_byte(id, static_cast<uint8_t>(FT_Lib::SCS_REG::TORQUE_ENABLE), 128);
}

int SMS_STS_Driver::unlock_eeprom_ex(uint8_t id)
{
    return write_byte(id, static_cast<uint8_t>(FT_Lib::SMS_STS::LOCK), 0);
}

int SMS_STS_Driver::lock_eeprom_ex(uint8_t id)
{
    return write_byte(id, static_cast<uint8_t>(FT_Lib::SMS_STS::LOCK), 1);
}
