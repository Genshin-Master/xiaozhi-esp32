#ifndef __APP_FACE_HANDLE_H__
#define __APP_FACE_HANDLE_H__

#include <stdint.h>
#include <stddef.h>
#include <functional>
#include <vector>
#include <string>

#include <driver/uart.h>
extern "C"
{
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
}

// 协议：
// header: 0xAA 0x55
// type:   1 byte (0x01 表情, 0x02 动作, 0x03 播放固件从机音频, 0x04 播放负载音频)
// len:    4 bytes, uint32，总字节数= type + len + params + crc，采用大端序 (big-endian)
// params: 可变
// crc:    1 byte（CRC-8/ATM over header(0xAA,0x55)+type+len(4B)+params，计算时不含自身）
// 应答： header(0xAA,0x55) + status(0xAA=收到,0xBB=出错) + crc
//        其中 ack 的 crc 计算同数据帧：CRC-8/ATM over header+status（不含自身）。

enum FaceAck : uint8_t
{
    FACE_ACK_OK = 0xAAu,
    FACE_ACK_ERR = 0xBBu,
    FACE_ACK_DONE = 0xCCu
};

class FaceUartSlave
{
public:
    struct Config
    {
        uart_port_t port = UART_NUM_2;
        int tx_io = -1;
        int rx_io = -1;
        int baud = 115200;
        int rx_buffer_size = 2048;
        int tx_buffer_size = 0; // 0=禁用 TX 环形缓存
        int task_stack = 4096;
        UBaseType_t task_prio = 8;
        const char *task_name = "face_uart_slave";
        size_t max_frame_len = 2048; // 安全上限
    };

    enum : uint8_t
    {
        CMD_SHOW_EXPRESSION = 0x01,
        CMD_DO_ACTION = 0x02,
        CMD_PLAY_FIRMWARE = 0x03,
        CMD_PLAY_PAYLOAD = 0x04,
        CMD_OPEN_AUDIO_CHANNEL = 0x05
    };

    // 回调：上层根据命令类型处理参数
    using Handler = std::function<bool(const std::vector<uint8_t> &)>;

    FaceUartSlave() = default;
    ~FaceUartSlave();

    bool init(const Config &cfg);
    void deinit();

    void send_ack(FaceAck status) const;

    void onShowExpression(Handler h) { on_show_expression_ = std::move(h); }
    void onDoAction(Handler h) { on_do_action_ = std::move(h); }
    void onPlayFirmware(Handler h) { on_play_firmware_ = std::move(h); }
    void onPlayPayload(Handler h) { on_play_payload_ = std::move(h); }
    void onOpenAudioChannel(Handler h) { on_open_audio_channel_ = std::move(h); }

private:
    // 解析状态机
    enum class State : uint8_t
    {
        SYNC0,
        SYNC1,
        TYPE,
        LEN0,
        LEN1,
        LEN2,
        LEN3,
        PAYLOAD // PAYLOAD 包含 params+crc 剩余
    };

    static void rx_task_trampoline(void *arg);
    void rx_task();

    void reset_frame();
    bool handle_complete_frame();
    uint8_t calc_crc8_atm() const; // CRC-8/ATM over header+type+len(4B)+params (excludes final CRC byte)

private:
    Config cfg_{};
    QueueHandle_t rx_queue_ = nullptr;
    TaskHandle_t rx_task_handle_ = nullptr;

    // 解析缓存
    State st_ = State::SYNC0;
    uint8_t type_ = 0;
    uint32_t len_ = 0;             // = type+len+params+crc 的总长度
    std::vector<uint8_t> payload_; // 存放 (params + crc)

    // 回调
    Handler on_show_expression_;
    Handler on_do_action_;
    Handler on_play_firmware_;
    Handler on_play_payload_;
    Handler on_open_audio_channel_;
};

#endif /* __APP_FACE_HANDLE_H__ */