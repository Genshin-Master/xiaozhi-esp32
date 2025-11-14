#ifndef __APP_FACE_MASTER_H__
#define __APP_FACE_MASTER_H__

#include <stdint.h>
#include <stddef.h>
#include <vector>

#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// 主机侧协议：
// 发送帧： header(0xAA,0x55) + type(1) + len(4,BE,=type+len+params+crc) + params(N) + crc(1,CRC-8/ATM over header+type+len+params)
// 应答帧： header(0xAA,0x55) + status(1:0xAA OK,0xBB ERR,0xCC DONE) + crc(1,CRC-8/ATM over header+status)

enum class FaceAckMaster : uint8_t
{
    OK = 0xAAu,
    ERR = 0xBBu,
    DONE = 0xCCu,
};

class FaceUartMaster
{
public:
    struct Config
    {
        uart_port_t port = UART_NUM_2;
        int tx_io = -1;
        int rx_io = -1;
        int baud = 115200;
        int rx_buffer_size = 2048;
        int tx_buffer_size = 0; // 默认禁用 UART 内部环形 TX 缓冲，直接写
        // 可靠性参数
        int ack_timeout_ms = 200; // 等待 ACK 的超时
        int max_retries = 3;      // 失败重传次数
    };

    enum : uint8_t
    {
        CMD_SHOW_EXPRESSION = 0x01,
        CMD_DO_ACTION = 0x02,
        CMD_PLAY_FIRMWARE = 0x03,
        CMD_PLAY_PAYLOAD = 0x04,
        CMD_OPEN_AUDIO_CHANNEL = 0x05,
    };

public:
    FaceUartMaster() = default;
    ~FaceUartMaster();

    bool init(const Config &cfg);
    void deinit();

    // 发送通用命令（带基础可靠性：ACK 校验与重传）。返回 true 表示收到 OK/DONE。
    bool send_command(uint8_t type, const std::vector<uint8_t> &params);

    // 便捷封装（可按需扩展）
    bool show_expression(const std::vector<uint8_t> &params) { return send_command(CMD_SHOW_EXPRESSION, params); }
    bool do_action(const std::vector<uint8_t> &params) { return send_command(CMD_DO_ACTION, params); }
    bool play_firmware(const std::vector<uint8_t> &params) { return send_command(CMD_PLAY_FIRMWARE, params); }
    bool play_payload(const std::vector<uint8_t> &params) { return send_command(CMD_PLAY_PAYLOAD, params); }
    bool open_audio_channel(const std::vector<uint8_t> &params) { return send_command(CMD_OPEN_AUDIO_CHANNEL, params); }

private:
    // ACK 接收状态机
    enum class AckState : uint8_t
    {
        SYNC0,
        SYNC1,
        STATUS,
        CRC
    };

    // 读 ACK（阻塞等待，直到超时）。返回 true=拿到合法 ACK，false=超时或损坏。
    bool read_ack(FaceAckMaster &ack, int timeout_ms);

    // 计算帧 CRC-8/ATM：覆盖 header(AA,55)+type+len(4,BE)+params
    uint8_t calc_crc8_atm(uint8_t type, uint32_t len, const uint8_t *params, size_t params_len) const;
    // 计算 ACK 的 CRC-8/ATM：覆盖 header(AA,55)+status
    uint8_t calc_crc8_atm_ack(uint8_t status) const;

private:
    Config cfg_{};
    bool inited_ = false;
};

#endif /* __APP_FACE_MASTER_H__ */
