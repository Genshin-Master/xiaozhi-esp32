#include "SCS.hh"
#include <utility>
#include <cstring> // for memset

SCS::SCS(std::unique_ptr<ITransport> transport)
    : transport_(std::move(transport)),
      endian_(0),
      level_(1),
      status_(0),
      last_error_(0)
{
}

// 配置 / 状态
void SCS::set_endian(uint8_t endian) { endian_ = endian; }
uint8_t SCS::get_endian() const { return endian_; }

void SCS::set_level(uint8_t level) { level_ = level; }
int SCS::get_status() const { return status_; }
int SCS::get_last_error() const { return last_error_; }

// 基本读写底层封装（使用 transport_）
int SCS::write_scs(const uint8_t *data, int len)
{
    if (!transport_)
        return -1;
    return transport_->write(data, len);
}
int SCS::read_scs(uint8_t *data, int len)
{
    if (!transport_)
        return -1;
    return transport_->read(data, len);
}
void SCS::flush_read_scs()
{
    if (!transport_)
        return;
    transport_->flush_read();
}
void SCS::flush_write_scs()
{
    if (!transport_)
        return;
    transport_->flush_write();
}

// 字节顺序转换
void SCS::host_to_scs(uint8_t *low, uint8_t *high, uint16_t data) const
{
    if (endian_)
    {
        // 大端：DataL 存高位
        *low = static_cast<uint8_t>(data >> 8);
        *high = static_cast<uint8_t>(data & 0xFF);
    }
    else
    {
        // 小端：DataL 存低位
        *high = static_cast<uint8_t>(data >> 8);
        *low = static_cast<uint8_t>(data & 0xFF);
    }
}

uint16_t SCS::scs_to_host(uint8_t low, uint8_t high) const
{
    uint16_t val = 0;
    if (endian_)
    {
        val = static_cast<uint16_t>(low);
        val <<= 8;
        val |= static_cast<uint16_t>(high);
    }
    else
    {
        val = static_cast<uint16_t>(high);
        val <<= 8;
        val |= static_cast<uint16_t>(low);
    }
    return val;
}

// write_buf: 构建并发送数据帧的前段（不包括尾校验，按照原逻辑连续调用 write_scs）
void SCS::write_buf(uint8_t id, uint8_t mem_addr, const uint8_t *data, uint8_t len, uint8_t inst)
{
    // 原始实现每次调用 writeSCS() 多次构建包，这里直接按原流程逐段 write
    uint8_t header[6];
    header[0] = 0xFF;
    header[1] = 0xFF;
    header[2] = id;
    uint8_t msgLen = 2; // 默认 Fun + Checksum?
    header[4] = inst;

    if (data && len)
    {
        msgLen += static_cast<uint8_t>(len + 1); // data + MemAddr
        header[3] = msgLen;
        header[5] = mem_addr;
        write_scs(header, 6);
    }
    else
    {
        header[3] = msgLen;
        // header layout for no-data case: send first 5 bytes (without MemAddr)
        write_scs(header, 5);
    }

    // checksum calculation and send data if any
    uint8_t check_sum = 0;
    check_sum = id + msgLen + inst + mem_addr;
    if (data && len)
    {
        for (uint8_t i = 0; i < len; ++i)
        {
            check_sum += data[i];
        }
        // 发送数据段
        write_scs(data, len);
    }
    check_sum = static_cast<uint8_t>(~check_sum);
    write_scs(&check_sum, 1);
}

// generate_write / register_write / register_action / sync_write
int SCS::generate_write(uint8_t id, uint8_t mem_addr, const uint8_t *data, uint8_t len)
{
    flush_read_scs();
    write_buf(id, mem_addr, data, len, INST_WRITE);
    flush_write_scs();
    return ack(id);
}

int SCS::register_write(uint8_t id, uint8_t mem_addr, const uint8_t *data, uint8_t len)
{
    flush_read_scs();
    write_buf(id, mem_addr, data, len, INST_REG_WRITE);
    flush_write_scs();
    return ack(id);
}

int SCS::register_action(uint8_t id)
{
    flush_read_scs();
    write_buf(id, 0, nullptr, 0, INST_REG_ACTION);
    flush_write_scs();
    return ack(id);
}

void SCS::sync_write(const uint8_t ids[], uint8_t id_count, uint8_t mem_addr, const uint8_t *data, uint8_t data_len)
{
    // 构建头
    uint8_t mes_len = static_cast<uint8_t>((data_len + 1) * id_count + 4);
    uint8_t head[7];
    head[0] = 0xFF;
    head[1] = 0xFF;
    head[2] = 0xFE; // broadcast id
    head[3] = mes_len;
    head[4] = INST_SYNC_WRITE;
    head[5] = mem_addr;
    head[6] = data_len;

    flush_read_scs();
    write_scs(head, 7);

    uint8_t sum = static_cast<uint8_t>(0xFE + mes_len + INST_SYNC_WRITE + mem_addr + data_len);
    // 每个 ID 后面跟 data_len 字节的数据
    for (uint8_t i = 0; i < id_count; ++i)
    {
        write_scs(&ids[i], 1);
        // data 的布局应该是按 id 索引排列，调用者需保证 data 长度为 id_count * data_len
        write_scs(data + i * data_len, data_len);
        sum = static_cast<uint8_t>(sum + ids[i]);
        for (uint8_t j = 0; j < data_len; ++j)
        {
            sum = static_cast<uint8_t>(sum + data[i * data_len + j]);
        }
    }
    sum = static_cast<uint8_t>(~sum);
    write_scs(&sum, 1);
    flush_write_scs();
}

// 写 1 字节 / 写 2 字节
int SCS::write_byte(uint8_t id, uint8_t mem_addr, uint8_t value)
{
    flush_read_scs();
    write_buf(id, mem_addr, &value, 1, INST_WRITE);
    flush_write_scs();
    return ack(id);
}

int SCS::write_word(uint8_t id, uint8_t mem_addr, uint16_t value)
{
    uint8_t buf[2];
    host_to_scs(&buf[0], &buf[1], value);
    flush_read_scs();
    write_buf(id, mem_addr, buf, 2, INST_WRITE);
    flush_write_scs();
    return ack(id);
}

// 读指令
int SCS::read(uint8_t id, uint8_t mem_addr, uint8_t *out_data, uint8_t len)
{
    uint8_t bLen = len;
    uint8_t param = bLen;
    flush_read_scs();
    write_buf(id, mem_addr, &param, 1, INST_READ);
    flush_write_scs();

    last_error_ = 0;

    if (!check_head())
    {
        last_error_ = SCS_ERR_NO_REPLY;
        return 0;
    }

    uint8_t header[3];
    if (read_scs(header, 3) != 3)
    {
        last_error_ = SCS_ERR_NO_REPLY;
        return 0;
    }

    if (header[0] != id && id != 0xFE)
    {
        last_error_ = SCS_ERR_SLAVE_ID;
        return 0;
    }
    if (header[1] != static_cast<uint8_t>(len + 2))
    {
        last_error_ = SCS_ERR_BUFF_LEN;
        return 0;
    }

    int got = read_scs(out_data, len);
    if (got != len)
    {
        last_error_ = SCS_ERR_NO_REPLY;
        return 0;
    }

    uint8_t tail;
    if (read_scs(&tail, 1) != 1)
    {
        last_error_ = SCS_ERR_NO_REPLY;
        return 0;
    }

    uint8_t cal = static_cast<uint8_t>(header[0] + header[1] + header[2]);
    for (int i = 0; i < got; ++i)
        cal = static_cast<uint8_t>(cal + out_data[i]);
    cal = static_cast<uint8_t>(~cal);
    if (cal != tail)
    {
        last_error_ = SCS_ERR_CRC_CMP;
        return 0;
    }

    status_ = header[2];
    return got;
}

int SCS::read_byte(uint8_t id, uint8_t mem_addr)
{
    uint8_t bDat;
    int s = read(id, mem_addr, &bDat, 1);
    if (s != 1)
        return -1;
    return bDat;
}

int SCS::read_word(uint8_t id, uint8_t mem_addr)
{
    uint8_t buf[2];
    int s = read(id, mem_addr, buf, 2);
    if (s != 2)
        return -1;
    uint16_t w = scs_to_host(buf[0], buf[1]);
    return static_cast<int>(w);
}

// Ping 与帧头处理
int SCS::ping(uint8_t id)
{
    uint8_t dummy = 0;
    flush_read_scs();
    write_buf(id, 0, nullptr, 0, INST_PING);
    flush_write_scs();

    status_ = 0;
    if (!check_head())
    {
        last_error_ = SCS_ERR_NO_REPLY;
        return -1;
    }

    last_error_ = 0;
    uint8_t buf[4];
    if (read_scs(buf, 4) != 4)
    {
        last_error_ = SCS_ERR_NO_REPLY;
        return -1;
    }
    if (buf[0] != id && id != 0xFE)
    {
        last_error_ = SCS_ERR_SLAVE_ID;
        return -1;
    }
    if (buf[1] != 2)
    {
        last_error_ = SCS_ERR_BUFF_LEN;
        return -1;
    }
    uint8_t cal = static_cast<uint8_t>(~(buf[0] + buf[1] + buf[2]));
    if (cal != buf[3])
    {
        last_error_ = SCS_ERR_CRC_CMP;
        return -1;
    }
    status_ = buf[2];
    return buf[0];
}

int SCS::check_head()
{
    uint8_t bDat = 0;
    uint8_t buf[2] = {0, 0};
    uint8_t cnt = 0;
    while (true)
    {
        int r = read_scs(&bDat, 1);
        if (r <= 0)
            return 0;
        buf[1] = buf[0];
        buf[0] = bDat;
        if (buf[0] == 0xFF && buf[1] == 0xFF)
            break;
        cnt++;
        if (cnt > 10)
            return 0;
    }
    return 1;
}

int SCS::ack(uint8_t id)
{
    uint8_t buf[4];
    last_error_ = 0;
    if (id != 0xFE && level_)
    {
        if (!check_head())
        {
            last_error_ = SCS_ERR_NO_REPLY;
            return 0;
        }
        status_ = 0;
        if (read_scs(buf, 4) != 4)
        {
            last_error_ = SCS_ERR_NO_REPLY;
            return 0;
        }
        if (buf[0] != id)
        {
            last_error_ = SCS_ERR_SLAVE_ID;
            return 0;
        }
        if (buf[1] != 2)
        {
            last_error_ = SCS_ERR_BUFF_LEN;
            return 0;
        }
        uint8_t cal = static_cast<uint8_t>(~(buf[0] + buf[1] + buf[2]));
        if (cal != buf[3])
        {
            last_error_ = SCS_ERR_CRC_CMP;
            return 0;
        }
        status_ = buf[2];
    }
    return 1;
}

void SCS::register_write_action()
{
    register_action(0xFE);
}

int SCS::enable_torque(uint8_t id, uint8_t enable)
{
    return write_byte(id, static_cast<uint8_t>(FT_Lib::SCS_REG::TORQUE_ENABLE), enable);
}

// 反馈读取（完整内存快照）
int SCS::feedback(int id)
{
    int nlen = read(static_cast<uint8_t>(id), static_cast<uint8_t>(FT_Lib::SCS_REG::PRESENT_POSITION_L), mem_, sizeof(mem_));
    if (nlen != static_cast<int>(sizeof(mem_)))
        return -1;
    return nlen;
}

int SCS::read_position(int id)
{
    int pos = -1;
    if (id == -1)
    {
        pos = mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
        pos <<= 8;
        pos |= mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_H) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
    }
    else
    {
        int r = read_word(static_cast<uint8_t>(id), static_cast<uint8_t>(FT_Lib::SCS_REG::PRESENT_POSITION_L));
        return r;
    }
    if (pos & (1 << 15))
    {
        pos = -(pos & ~(1 << 15));
    }
    return pos;
}

int SCS::read_speed(int id)
{
    int speed = -1;
    if (id == -1)
    {
        speed = mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_SPEED_L) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
        speed <<= 8;
        speed |= mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_SPEED_H) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
    }
    else
    {
        int r = read_word(static_cast<uint8_t>(id), static_cast<uint8_t>(FT_Lib::SCS_REG::PRESENT_SPEED_L));
        return r;
    }
    if (speed & (1 << 15))
    {
        speed = -(speed & ~(1 << 15));
    }
    return speed;
}

int SCS::read_load(int id)
{
    int load = -1;
    if (id == -1)
    {
        load = mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_LOAD_L) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
        load <<= 8;
        load |= mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_LOAD_H) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
    }
    else
    {
        int r = read_word(static_cast<uint8_t>(id), static_cast<uint8_t>(FT_Lib::SCS_REG::PRESENT_LOAD_L));
        return r;
    }
    if (load & (1 << 10))
    {
        load = -(load & ~(1 << 10));
    }
    return load;
}

int SCS::read_voltage(int id)
{
    int v = -1;
    if (id == -1)
    {
        v = mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_VOLTAGE) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
    }
    else
    {
        int r = read_byte(static_cast<uint8_t>(id), static_cast<uint8_t>(FT_Lib::SCS_REG::PRESENT_VOLTAGE));
        return r;
    }
    return v;
}

int SCS::read_temperature(int id)
{
    int t = -1;
    if (id == -1)
    {
        t = mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_TEMPERATURE) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
    }
    else
    {
        int r = read_byte(static_cast<uint8_t>(id), static_cast<uint8_t>(FT_Lib::SCS_REG::PRESENT_TEMPERATURE));
        return r;
    }
    return t;
}

int SCS::read_moving(int id)
{
    int m = -1;
    if (id == -1)
    {
        m = mem_[static_cast<int>(FT_Lib::SCS_REG::MOVING) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
    }
    else
    {
        int r = read_byte(static_cast<uint8_t>(id), static_cast<uint8_t>(FT_Lib::SCS_REG::MOVING));
        return r;
    }
    return m;
}

int SCS::read_current(int id)
{
    int cur = -1;
    if (id == -1)
    {
        cur = mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_CURRENT_H) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
        cur <<= 8;
        cur |= mem_[static_cast<int>(FT_Lib::SCS_REG::PRESENT_CURRENT_L) - static_cast<int>(FT_Lib::SCS_REG::PRESENT_POSITION_L)];
    }
    else
    {
        int r = read_word(static_cast<uint8_t>(id), static_cast<uint8_t>(FT_Lib::SCS_REG::PRESENT_CURRENT_L));
        return r;
    }
    if (cur & (1 << 15))
    {
        cur = -(cur & ~(1 << 15));
    }
    return cur;
}
