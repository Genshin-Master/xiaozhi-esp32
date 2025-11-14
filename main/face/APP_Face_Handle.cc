extern "C"
{
#include <esp_log.h>
}

#include "APP_Face_Handle.h"

static const char *TAG = "FaceUartSlave";
static constexpr uint8_t FACE_ACK_H0 = 0xAAu;
static constexpr uint8_t FACE_ACK_H1 = 0x55u;

// CRC-8/ATM (CRC-8-ITU) table: poly=0x07, init=0x00, refin=false, refout=false, xorout=0x00
// 这里示例主机侧给出的算法对每个输入字节做 bit 反射后再查表，相当于支持 LSB-first 送入。
// 我们保持一致：对参与计算的每个字段字节 bitrev8() 再进行表驱动。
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

FaceUartSlave::~FaceUartSlave()
{
    deinit();
}

bool FaceUartSlave::init(const Config &cfg)
{
    cfg_ = cfg;

    uart_config_t uart_cfg{};
    uart_cfg.baud_rate = cfg_.baud;
    uart_cfg.data_bits = UART_DATA_8_BITS;
    uart_cfg.parity = UART_PARITY_DISABLE;
    uart_cfg.stop_bits = UART_STOP_BITS_1;
    uart_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_cfg.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(cfg_.port, cfg_.rx_buffer_size, cfg_.tx_buffer_size, 10, &rx_queue_, 0));
    ESP_ERROR_CHECK(uart_param_config(cfg_.port, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(cfg_.port, cfg_.tx_io, cfg_.rx_io, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    reset_frame();
    if (xTaskCreate(&FaceUartSlave::rx_task_trampoline, cfg_.task_name, cfg_.task_stack, this, cfg_.task_prio, &rx_task_handle_) != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create rx task");
        return false;
    }
    return true;
}

void FaceUartSlave::deinit()
{
    if (rx_task_handle_)
    {
        TaskHandle_t t = rx_task_handle_;
        rx_task_handle_ = nullptr;
        rx_queue_ = nullptr; // 让任务退出

        vTaskDelete(t);
    }
    // 释放 UART 驱动
    uart_driver_delete(cfg_.port);
}

void FaceUartSlave::rx_task_trampoline(void *arg)
{
    static_cast<FaceUartSlave *>(arg)->rx_task();
}

void FaceUartSlave::reset_frame()
{
    st_ = State::SYNC0;
    type_ = 0;
    len_ = 0;
    payload_.clear();
}

uint8_t FaceUartSlave::calc_crc8_atm() const
{
    // CRC-8/ATM 计算：覆盖 header(0xAA,0x55)+type+len(4B)+params(不含最终 CRC)。
    // 多项式 0x07, init=0x00, refin 通过手动 bit 反射实现, refout=false (我们不再对最终结果反射), xorout=0x00。
    uint8_t crc = 0;
    // header
    crc = kCrc8AtmTable[crc ^ bitrev8(0xAA)];
    crc = kCrc8AtmTable[crc ^ bitrev8(0x55)];
    // type
    crc = kCrc8AtmTable[crc ^ bitrev8(type_)];
    // len 按大端序高字节先参与 CRC
    crc = kCrc8AtmTable[crc ^ bitrev8(static_cast<uint8_t>((len_ >> 24) & 0xFF))];
    crc = kCrc8AtmTable[crc ^ bitrev8(static_cast<uint8_t>((len_ >> 16) & 0xFF))];
    crc = kCrc8AtmTable[crc ^ bitrev8(static_cast<uint8_t>((len_ >> 8) & 0xFF))];
    crc = kCrc8AtmTable[crc ^ bitrev8(static_cast<uint8_t>(len_ & 0xFF))];
    // params: payload_ 除去最后一个 CRC 字节
    if (payload_.size() > 1)
    {
        for (size_t i = 0; i + 1 < payload_.size(); ++i)
        {
            crc = kCrc8AtmTable[crc ^ bitrev8(payload_[i])];
        }
    }
    return crc; // 不再额外 bit 反射或 xorout
}

void FaceUartSlave::send_ack(FaceAck status) const
{
    // ACK: header(AA 55) + status + crc；crc = CRC-8/ATM(header+status)
    uint8_t st = static_cast<uint8_t>(status);
    uint8_t crc = 0;
    crc = kCrc8AtmTable[crc ^ bitrev8(FACE_ACK_H0)];
    crc = kCrc8AtmTable[crc ^ bitrev8(FACE_ACK_H1)];
    crc = kCrc8AtmTable[crc ^ bitrev8(st)];
    uint8_t ack[4];
    ack[0] = FACE_ACK_H0;
    ack[1] = FACE_ACK_H1;
    ack[2] = st;
    ack[3] = crc;
    (void)uart_write_bytes(cfg_.port, reinterpret_cast<const char *>(ack), sizeof(ack));
}

bool FaceUartSlave::handle_complete_frame()
{
    // payload_ = params... + crc(最后1字节)
    if (payload_.empty())
        return false;
    uint8_t recv_crc = payload_.back();
    uint8_t calc_crc = calc_crc8_atm(); // CRC-8/ATM
    if (recv_crc != calc_crc)
    {
        ESP_LOGW(TAG, "CRC mismatch: recv=%02X calc=%02X", recv_crc, calc_crc);
        send_ack(FACE_ACK_ERR);
        return false;
    }

    // 校验长度含义：len_ = type(1) + len(4) + params(N) + crc(1)
    size_t expected_payload = 1 + 4 + payload_.size();
    if (len_ != expected_payload)
    {
        ESP_LOGW(TAG, "Len mismatch: len=%u expected=%u", (unsigned)len_, (unsigned)expected_payload);
        send_ack(FACE_ACK_ERR);
        return false;
    }

    // 分发
    std::vector<uint8_t> params;
    params.assign(payload_.begin(), payload_.end() - 1); // 去掉 CRC
    bool ret = false;
    switch (type_)
    {
    case CMD_SHOW_EXPRESSION:
        if (on_show_expression_)
            ret = on_show_expression_(params);
        break;
    case CMD_DO_ACTION:
        if (on_do_action_)
            ret = on_do_action_(params);
        break;
    case CMD_PLAY_FIRMWARE:
        if (on_play_firmware_)
            ret = on_play_firmware_(params);
        break;
    case CMD_PLAY_PAYLOAD:
        if (on_play_payload_)
            ret = on_play_payload_(params);
        break;
    case CMD_OPEN_AUDIO_CHANNEL:
        if (on_open_audio_channel_)
            ret = on_open_audio_channel_(params);
        break;
    default:
        ESP_LOGW(TAG, "Unknown type: 0x%02X", type_);
        send_ack(FACE_ACK_ERR);
        return false;
    }

    if (!ret)
    {
        send_ack(FACE_ACK_ERR);
        ESP_LOGW(TAG, "Command handling failed");
    }
    else
    {
        send_ack(FACE_ACK_OK);
        ESP_LOGI(TAG, "Command handled successfully");
    }

    return true;
}

void FaceUartSlave::rx_task()
{
    std::vector<uint8_t> buf(256); // 固定缓冲
    uart_event_t event;

    while (true)
    {
        if (rx_queue_ == nullptr)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        // 阻塞等待串口事件，无忙轮询
        if (!xQueueReceive(rx_queue_, &event, portMAX_DELAY))
        {
            continue;
        }

        switch (event.type)
        {
        case UART_DATA:
        {
            size_t remaining = static_cast<size_t>(event.size);
            while (remaining > 0)
            {
                size_t chunk = remaining > buf.size() ? buf.size() : remaining;
                int n = uart_read_bytes(cfg_.port, buf.data(), chunk, 0); // 立即读取已在 FIFO 的数据
                if (n <= 0)
                {
                    break; // 读取异常或无数据
                }
                remaining -= static_cast<size_t>(n);
                for (int i = 0; i < n; ++i)
                {
                    uint8_t b = buf[i];
                    switch (st_)
                    {
                    case State::SYNC0:
                        st_ = (b == 0xAA) ? State::SYNC1 : State::SYNC0;
                        break;
                    case State::SYNC1:
                        st_ = (b == 0x55) ? State::TYPE : State::SYNC0;
                        break;
                    case State::TYPE:
                        type_ = b;
                        len_ = 0;
                        st_ = State::LEN0;
                        break;
                    case State::LEN0: // 接收大端序最高字节
                        len_ |= (uint32_t)b << 24;
                        st_ = State::LEN1;
                        break;
                    case State::LEN1:
                        len_ |= (uint32_t)b << 16;
                        st_ = State::LEN2;
                        break;
                    case State::LEN2:
                        len_ |= (uint32_t)b << 8;
                        st_ = State::LEN3;
                        break;
                    case State::LEN3: // 最低字节
                        len_ |= (uint32_t)b;
                        if (len_ < 6 || len_ > cfg_.max_frame_len)
                        {
                            ESP_LOGW(TAG, "Bad len: %u", (unsigned)len_);
                            reset_frame();
                            break;
                        }
                        payload_.clear();
                        st_ = State::PAYLOAD;
                        break;
                    case State::PAYLOAD:
                        payload_.push_back(b);
                        if (payload_.size() >= (len_ - 5))
                        {
                            handle_complete_frame();
                            reset_frame();
                        }
                        break;
                    }
                }
            }
            break;
        }
        case UART_FIFO_OVF:
            ESP_LOGW(TAG, "UART FIFO 溢出，清空输入");
            uart_flush_input(cfg_.port);
            xQueueReset(rx_queue_);
            send_ack(FACE_ACK_ERR);
            reset_frame();
            break;
        case UART_BUFFER_FULL:
            ESP_LOGW(TAG, "UART 环形缓冲区满，清空输入");
            uart_flush_input(cfg_.port);
            xQueueReset(rx_queue_);
            reset_frame();
            break;
        case UART_PARITY_ERR:
            ESP_LOGW(TAG, "UART 奇偶校验错误");
            break;
        case UART_FRAME_ERR:
            ESP_LOGW(TAG, "UART 帧错误");
            break;
        default:
            break;
        }
    }
}
