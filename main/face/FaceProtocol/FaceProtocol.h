#pragma once
#include <cstdint>
#include <cstddef>
#include <vector>
#include <functional>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include "ByteStream.h"

/**
 * @file FaceProtocol.h
 * @brief 简化版协议门面（Facade）：封装帧编解码、ACK 可靠性、重试与 RTT 统计、线程安全串行发送。
 *
 * 帧格式：
 *  AA 55 | type(1) | len(4,BE,=type+len+params+crc) | params(N,可空) | crc(1,CRC-8/ATM)
 *  ACK 帧的 type 固定为 0xFF，params[0] 为状态码：OK=0xAA，ERR=0xBB，DONE=0xCC。
 */
class FaceProtocol
{
public:
    /** ACK 状态 */
    enum class Ack : uint8_t
    {
        OK = 0xAA,
        ERR = 0xBB,
        DONE = 0xCC
    };

    /** 应用层处理器：返回是否成功处理（用于自动回 ACK）。 */
    using Handler = std::function<bool(const std::vector<uint8_t> &params)>;

    /** 运行参数 */
    struct Config
    {
        uint32_t ack_timeout_ms = 200;      ///< 单次等待 ACK 超时
        int max_retries = 3;                ///< 最大重试次数（含首次）
        uint32_t inter_retry_delay_ms = 10; ///< 重试间隔
        uint32_t max_frame_len = 2048;      ///< 最大允许帧长度（type+len+params+crc）
    };

    explicit FaceProtocol(std::unique_ptr<IByteStream> io);
    FaceProtocol(std::unique_ptr<IByteStream> io, const Config &cfg);
    ~FaceProtocol();

    /** 启动协议：注册底层回调并开始接收。 */
    bool start();
    /** 停止协议：停止底层并清理状态。 */
    void stop();

    /** 注册/覆盖处理器。 */
    void on(uint8_t type, Handler h);

    /** 发送命令并等待 ACK（OK/DONE 视为成功）。 */
    bool send(uint8_t type, const std::vector<uint8_t> &params);

    /** 最近一次成功事务的 RTT（微秒；负值表示尚无成功）。 */
    int64_t last_rtt_us() const { return last_rtt_us_; }

private:
    struct Frame
    {
        uint8_t type;
        std::vector<uint8_t> params;
    };
    static inline bool isAckFrame(const Frame &f) { return f.type == 0xFF && !f.params.empty(); }

    // 辅助：帧构造/CRC/发送 ACK
    std::vector<uint8_t> buildFrame(uint8_t type, const std::vector<uint8_t> &params);
    uint8_t calcCrc8(uint8_t type, uint32_t len, const uint8_t *params, size_t params_len);
    void sendAck(Ack a);

    // 接收与解析
    void onBytes(const uint8_t *data, size_t len);
    void resetParser();
    void handleCompleteFrame();

    // 解析状态机
    enum class State
    {
        SYNC0,
        SYNC1,
        TYPE,
        LEN0,
        LEN1,
        LEN2,
        LEN3,
        PAYLOAD
    };

private:
    std::unique_ptr<IByteStream> io_;
    Config cfg_{};

    // 业务处理
    struct Entry
    {
        uint8_t type;
        Handler handler;
    };
    std::vector<Entry> handlers_; // 受 mutex_ 保护；分发时使用快照

    // 并发：单互斥 + 两个条件变量（事务进入/ACK 等待分离）
    mutable std::mutex mutex_;
    std::condition_variable cv_tx_;  // 等待进入事务窗口
    std::condition_variable cv_ack_; // 等待 ACK
    bool transaction_active_ = false;
    bool awaiting_ack_ = false;
    bool ack_received_ = false;
    Ack ack_ = Ack::ERR;
    std::chrono::steady_clock::time_point send_tp_;
    int64_t last_rtt_us_ = -1;

    // 解析状态
    State st_ = State::SYNC0;
    uint8_t frame_type_ = 0;
    uint32_t declared_len_ = 0;
    std::vector<uint8_t> payload_crc_;
};
