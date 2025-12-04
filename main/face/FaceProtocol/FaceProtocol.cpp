/**
 * @file FaceProtocol.cpp
 * @brief FaceProtocol 实现：帧构造、解析、ACK、重试与 RTT 统计。
 */
#include "FaceProtocol.h"
#include <esp_log.h>
#include <utility>

static const char *FP_TAG = "FaceProtoSimple";
static constexpr uint8_t H0 = 0xAAu;
static constexpr uint8_t H1 = 0x55u;

// CRC-8/ATM 查表（bit reversed 输入）。
static const uint8_t kCrc8AtmTable[256] = {
    0x00, 0x07, 0x0E, 0x09, 0x1C, 0x1B, 0x12, 0x15, 0x38, 0x3F, 0x36, 0x31, 0x24, 0x23, 0x2A, 0x2D,
    0x70, 0x77, 0x7E, 0x79, 0x6C, 0x6B, 0x62, 0x65, 0x48, 0x4F, 0x46, 0x41, 0x54, 0x53, 0x5A, 0x5D,
    0xE0, 0xE7, 0xEE, 0xE9, 0xFC, 0xFB, 0xF2, 0xF5, 0xD8, 0xDF, 0xD6, 0xD1, 0xC4, 0xC3, 0xCA, 0xCD,
    0x90, 0x97, 0x9E, 0x99, 0x8C, 0x8B, 0x82, 0x85, 0xA8, 0xAF, 0xA6, 0xA1, 0xB4, 0xB3, 0xBA, 0xBD,
    0xC7, 0xC0, 0xC9, 0xCE, 0xDB, 0xDC, 0xD5, 0xD2, 0xFF, 0xF8, 0xF1, 0xF6, 0xE3, 0xE4, 0xED, 0xEA,
    0xB7, 0xB0, 0xB9, 0xBE, 0xAB, 0xAC, 0xA5, 0xA2, 0x8F, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9D, 0x9A,
    0x27, 0x20, 0x29, 0x2E, 0x3B, 0x3C, 0x35, 0x32, 0x1F, 0x18, 0x11, 0x16, 0x03, 0x04, 0x0D, 0x0A,
    0x57, 0x50, 0x59, 0x5E, 0x4B, 0x4C, 0x45, 0x42, 0x6F, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7D, 0x7A,
    0x89, 0x8E, 0x87, 0x80, 0x95, 0x92, 0x9B, 0x9C, 0xB1, 0xB6, 0xBF, 0xB8, 0xAD, 0xAA, 0xA3, 0xA4,
    0xF9, 0xFE, 0xF7, 0xF0, 0xE5, 0xE2, 0xEB, 0xEC, 0xC1, 0xC6, 0xCF, 0xC8, 0xDD, 0xDA, 0xD3, 0xD4,
    0x69, 0x6E, 0x67, 0x60, 0x75, 0x72, 0x7B, 0x7C, 0x51, 0x56, 0x5F, 0x58, 0x4D, 0x4A, 0x43, 0x44,
    0x19, 0x1E, 0x17, 0x10, 0x05, 0x02, 0x0B, 0x0C, 0x21, 0x26, 0x2F, 0x28, 0x3D, 0x3A, 0x33, 0x34,
    0x4E, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5C, 0x5B, 0x76, 0x71, 0x78, 0x7F, 0x6A, 0x6D, 0x64, 0x63,
    0x3E, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2C, 0x2B, 0x06, 0x01, 0x08, 0x0F, 0x1A, 0x1D, 0x14, 0x13,
    0xAE, 0xA9, 0xA0, 0xA7, 0xB2, 0xB5, 0xBC, 0xBB, 0x96, 0x91, 0x98, 0x9F, 0x8A, 0x8D, 0x84, 0x83,
    0xDE, 0xD9, 0xD0, 0xD7, 0xC2, 0xC5, 0xCC, 0xCB, 0xE6, 0xE1, 0xE8, 0xEF, 0xFA, 0xFD, 0xF4, 0xF3};

static inline uint8_t bitrev8(uint8_t x)
{
    x = (uint8_t)(((x >> 1) & 0x55) | ((x & 0x55) << 1));
    x = (uint8_t)(((x >> 2) & 0x33) | ((x & 0x33) << 2));
    x = (uint8_t)((x >> 4) | (x << 4));
    return x;
}

FaceProtocol::FaceProtocol(std::unique_ptr<IByteStream> io) : io_(std::move(io)) {}
FaceProtocol::FaceProtocol(std::unique_ptr<IByteStream> io, const Config &cfg) : io_(std::move(io)), cfg_(cfg) {}
FaceProtocol::~FaceProtocol() { stop(); }

// 绑定底层回调并启动接收。
bool FaceProtocol::start()
{
    if (!io_)
        return false;
    io_->setOnBytes([this](const uint8_t *d, size_t n)
                    { onBytes(d, n); });
    resetParser();
    return io_->start();
}

// 停止底层（不强行清理解析缓冲——可根据需要扩展）。
void FaceProtocol::stop()
{
    if (io_)
    {
        io_->stop();
    }
}

// 注册或覆盖处理器。
void FaceProtocol::on(uint8_t type, Handler h)
{
    std::lock_guard<std::mutex> lk(mutex_);
    handlers_.push_back({type, std::move(h)});
}

// 构造完整帧：AA 55 type len params crc。
// NRVO优化，直接在调用方内存上构造 out，零拷贝。
std::vector<uint8_t> FaceProtocol::buildFrame(uint8_t type, const std::vector<uint8_t> &params)
{
    uint32_t len = 1 + 4 + (uint32_t)params.size() + 1; // type+len+params+crc
    std::vector<uint8_t> out;
    out.reserve(2 + len);
    out.push_back(H0);
    out.push_back(H1);
    out.push_back(type);
    out.push_back((uint8_t)((len >> 24) & 0xFF));
    out.push_back((uint8_t)((len >> 16) & 0xFF));
    out.push_back((uint8_t)((len >> 8) & 0xFF));
    out.push_back((uint8_t)(len & 0xFF));
    out.insert(out.end(), params.begin(), params.end());
    uint8_t c = calcCrc8(type, len, params.data(), params.size());
    out.push_back(c);
    return out;
}

// 计算 CRC8（包含头 AA 55）。
uint8_t FaceProtocol::calcCrc8(uint8_t type, uint32_t len, const uint8_t *params, size_t params_len)
{
    uint8_t crc = 0;
    crc = kCrc8AtmTable[crc ^ bitrev8(H0)];
    crc = kCrc8AtmTable[crc ^ bitrev8(H1)];
    crc = kCrc8AtmTable[crc ^ bitrev8(type)];
    crc = kCrc8AtmTable[crc ^ bitrev8((uint8_t)((len >> 24) & 0xFF))];
    crc = kCrc8AtmTable[crc ^ bitrev8((uint8_t)((len >> 16) & 0xFF))];
    crc = kCrc8AtmTable[crc ^ bitrev8((uint8_t)((len >> 8) & 0xFF))];
    crc = kCrc8AtmTable[crc ^ bitrev8((uint8_t)(len & 0xFF))];
    for (size_t i = 0; i < params_len; ++i)
        crc = kCrc8AtmTable[crc ^ bitrev8(params[i])];
    return crc;
}

// 发送命令：串行化进入事务 > 多次尝试写入并等待 ACK。
bool FaceProtocol::send(uint8_t type, const std::vector<uint8_t> &params)
{
    if (!io_)
        return false;
    if (type == 0xFFu)
        return false; // 保留 ACK 类型
    uint32_t frame_len = 6 + (uint32_t)params.size();
    if (frame_len > cfg_.max_frame_len)
    {
        ESP_LOGW(FP_TAG, "Frame too large: %u", (unsigned)frame_len);
        return false;
    }
    auto frame = buildFrame(type, params);
    bool success = false;
    {
        std::unique_lock<std::mutex> lk(mutex_);
        cv_tx_.wait(lk, [this]
                    { return !transaction_active_; });
        transaction_active_ = true;
    }
    for (int attempt = 0; attempt <= cfg_.max_retries; ++attempt)
    {
        std::unique_lock<std::mutex> lk(mutex_);
        awaiting_ack_ = true;
        ack_received_ = false;
        ack_ = Ack::ERR;
        send_tp_ = std::chrono::steady_clock::now();
        if (!io_)
        {
            break;
        }
        bool ok = io_->write(frame.data(), frame.size(), 500);
        if (!ok)
        {
            ESP_LOGW(FP_TAG, "write failed attempt %d", attempt);
            awaiting_ack_ = false;
            continue;
        }
        if (!cv_ack_.wait_for(lk, std::chrono::milliseconds(cfg_.ack_timeout_ms), [this]
                              { return ack_received_; }))
        {
            ESP_LOGW(FP_TAG, "ACK timeout attempt %d", attempt);
            awaiting_ack_ = false;
            lk.unlock();
            io_->flushInput();
            continue;
        }
        awaiting_ack_ = false;
        Ack a = ack_;
        if (a == Ack::OK || a == Ack::DONE)
        {
            success = true;
            break;
        }
        ESP_LOGW(FP_TAG, "ACK error attempt %d", attempt);
        lk.unlock();
        io_->flushInput();
    }
    {
        std::lock_guard<std::mutex> lk(mutex_);
        transaction_active_ = false;
        cv_tx_.notify_one();
    }
    return success;
}

// 回 ACK（在互斥下写出避免与命令交叉）。
void FaceProtocol::sendAck(Ack a)
{
    std::vector<uint8_t> params{static_cast<uint8_t>(a)};
    auto frame = buildFrame(0xFFu, params);
    std::lock_guard<std::mutex> lk(mutex_);
    if (io_)
    {
        io_->write(frame.data(), frame.size(), 200);
    }
}

// 重置解析状态机。
void FaceProtocol::resetParser()
{
    st_ = State::SYNC0;
    frame_type_ = 0;
    declared_len_ = 0;
    payload_crc_.clear();
}

// 校验并处理已完整接收的帧。
void FaceProtocol::handleCompleteFrame()
{
    if (payload_crc_.empty())
        return;
    uint8_t recv_crc = payload_crc_.back();
    std::vector<uint8_t> params(payload_crc_.begin(), payload_crc_.end() - 1);
    uint32_t expected_len = 5 + (uint32_t)payload_crc_.size(); // 5 = type(1) + len(4)
    if (declared_len_ != expected_len)
    {
        ESP_LOGW(FP_TAG, "Len mismatch declared=%u exp=%u", (unsigned)declared_len_, (unsigned)expected_len);
        resetParser();
        return;
    }
    uint8_t calc = calcCrc8(frame_type_, declared_len_, params.data(), params.size());
    if (calc != recv_crc)
    {
        ESP_LOGW(FP_TAG, "CRC mismatch recv=%02X calc=%02X", recv_crc, calc);
        resetParser();
        return;
    }
    Frame f;
    f.type = frame_type_;
    f.params = std::move(params);
    if (isAckFrame(f))
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (awaiting_ack_)
        {
            Ack st = Ack::ERR;
            uint8_t s = f.params[0];
            if (s == (uint8_t)Ack::OK)
                st = Ack::OK;
            else if (s == (uint8_t)Ack::DONE)
                st = Ack::DONE;
            else if (s == (uint8_t)Ack::ERR)
                st = Ack::ERR;
            else
                ESP_LOGW(FP_TAG, "Unknown ACK value %02X", s);
            ack_ = st;
            ack_received_ = true;
            auto t1 = std::chrono::steady_clock::now();
            last_rtt_us_ = std::chrono::duration_cast<std::chrono::microseconds>(t1 - send_tp_).count();
            cv_ack_.notify_one();
        }
    }
    else
    {
        std::vector<Entry> snapshot;
        {
            std::lock_guard<std::mutex> lk(mutex_);
            snapshot = handlers_;
        }
        bool handled = false;
        for (auto &e : snapshot)
        {
            if (e.type == f.type)
            {
                handled = e.handler(f.params);
                break;
            }
        }
        sendAck(handled ? Ack::OK : Ack::ERR);
    }
    resetParser();
}

// 原始字节入口：状态机增量解析。
void FaceProtocol::onBytes(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i)
    {
        uint8_t b = data[i];
        switch (st_)
        {
        case State::SYNC0:
            st_ = (b == H0) ? State::SYNC1 : State::SYNC0;
            break;
        case State::SYNC1:
            st_ = (b == H1) ? State::TYPE : State::SYNC0;
            break;
        case State::TYPE:
            frame_type_ = b;
            declared_len_ = 0;
            st_ = State::LEN0;
            break;
        case State::LEN0:
            declared_len_ |= (uint32_t)b << 24;
            st_ = State::LEN1;
            break;
        case State::LEN1:
            declared_len_ |= (uint32_t)b << 16;
            st_ = State::LEN2;
            break;
        case State::LEN2:
            declared_len_ |= (uint32_t)b << 8;
            st_ = State::LEN3;
            break;
        case State::LEN3:
            declared_len_ |= (uint32_t)b;
            if (declared_len_ < 6 || declared_len_ > cfg_.max_frame_len)
            {
                ESP_LOGW(FP_TAG, "Bad len %u", (unsigned)declared_len_);
                resetParser();
                break;
            }
            payload_crc_.clear();
            st_ = State::PAYLOAD;
            break;
        case State::PAYLOAD:
            payload_crc_.push_back(b);
            if (payload_crc_.size() >= (declared_len_ - 5))
                handleCompleteFrame();
            break;
        }
    }
}
