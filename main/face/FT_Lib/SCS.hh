#pragma once
#include <cstdint>
#include "ITransport.hh"
#include <memory>

#ifndef NULL
#define NULL ((void *)0)
#endif

#define INST_PING 0x01
#define INST_READ 0x02
#define INST_WRITE 0x03
#define INST_REG_WRITE 0x04
#define INST_REG_ACTION 0x05
#define INST_SYNC_WRITE 0x83

// 错误码定义（与原 C 头相同）
enum scs_error_list
{
    SCS_ERR_NO_REPLY = 1,
    SCS_ERR_CRC_CMP = 2,
    SCS_ERR_SLAVE_ID = 3,
    SCS_ERR_BUFF_LEN = 4,
};

// 公共寄存器定义（多个驱动共享的内存布局部分）
namespace FT_Lib
{
    namespace SCS_REG
    {
        enum Reg : uint8_t
        {
            MODEL_L = 3,
            MODEL_H = 4,

            ID = 5,
            BAUD_RATE = 6,
            MIN_ANGLE_LIMIT_L = 9,
            MIN_ANGLE_LIMIT_H = 10,
            MAX_ANGLE_LIMIT_L = 11,
            MAX_ANGLE_LIMIT_H = 12,
            CW_DEAD = 26,
            CCW_DEAD = 27,

            TORQUE_ENABLE = 40,
            GOAL_POSITION_L = 42,
            GOAL_POSITION_H = 43,
            GOAL_TIME_L = 44,
            GOAL_TIME_H = 45,
            GOAL_SPEED_L = 46,
            GOAL_SPEED_H = 47,

            PRESENT_POSITION_L = 56,
            PRESENT_POSITION_H = 57,
            PRESENT_SPEED_L = 58,
            PRESENT_SPEED_H = 59,
            PRESENT_LOAD_L = 60,
            PRESENT_LOAD_H = 61,
            PRESENT_VOLTAGE = 62,
            PRESENT_TEMPERATURE = 63,
            MOVING = 66,
            PRESENT_CURRENT_L = 69,
            PRESENT_CURRENT_H = 70,
        };
    } // namespace SCS_REG
} // namespace FT_Lib

class SCS
{
public:
    explicit SCS(std::unique_ptr<ITransport> transport);
    virtual ~SCS() = default;

    // 配置接口
    void set_endian(uint8_t endian);
    uint8_t get_endian() const;
    void set_level(uint8_t level);
    int get_status() const;
    int get_last_error() const;

    // 基本协议操作（名称采用 C++ 风格 snake_case）
    int generate_write(uint8_t id, uint8_t mem_addr, const uint8_t *data, uint8_t len);
    int register_write(uint8_t id, uint8_t mem_addr, const uint8_t *data, uint8_t len);
    int register_action(uint8_t id);
    void sync_write(const uint8_t ids[], uint8_t id_count, uint8_t mem_addr, const uint8_t *data, uint8_t data_len);

    int write_byte(uint8_t id, uint8_t mem_addr, uint8_t value);
    int write_word(uint8_t id, uint8_t mem_addr, uint16_t value);

    int read(uint8_t id, uint8_t mem_addr, uint8_t *out_data, uint8_t len);
    int read_byte(uint8_t id, uint8_t mem_addr);
    int read_word(uint8_t id, uint8_t mem_addr);
    int ping(uint8_t id);

public:
    // 工具函数（protected，派生类可用）
    void host_to_scs(uint8_t *low, uint8_t *high, uint16_t data) const;
    uint16_t scs_to_host(uint8_t low, uint8_t high) const;

    // 低层帧辅助
    void write_buf(uint8_t id, uint8_t mem_addr, const uint8_t *data, uint8_t len, uint8_t inst);
    int check_head();
    int ack(uint8_t id);

    // 通过 transport_ 与硬件交互
    int write_scs(const uint8_t *data, int len);
    int read_scs(uint8_t *data, int len);
    void flush_read_scs();
    void flush_write_scs();

    // 公共接口
    // C++ 风格接口（snake_case）
    virtual void register_write_action(); // 对应原 RegWriteAction()
    virtual int enable_torque(uint8_t id, uint8_t enable);
    // 读取反馈（内部有缓存）
    virtual int feedback(int id);      // 填充内部缓存，返回已读长度或 -1
    virtual int read_position(int id); // id == -1 表示从内部缓存读取
    virtual int read_speed(int id);
    virtual int read_load(int id);
    virtual int read_voltage(int id);
    virtual int read_temperature(int id);
    virtual int read_moving(int id);
    virtual int read_current(int id);

protected:
    std::unique_ptr<ITransport> transport_; // 拥有传输对象的独占指针

    // 内部缓存，大小基于公共寄存器地址区间
    uint8_t mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_CURRENT_H) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L) + 1];

private:
    uint8_t endian_;     // 对应原 End（0 小端 1 大端）
    uint8_t level_;      // 对应原 Level（舵机返回等级）
    uint8_t status_;     // 对应原 u8Status
    uint8_t last_error_; // 对应原 u8Error
};
