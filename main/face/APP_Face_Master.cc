#include "esp_log.h"
#include "APP_Face_Master.h"

static const char *TAG = "FaceUartMaster";
static constexpr uint8_t H0 = 0xAAu;
static constexpr uint8_t H1 = 0x55u;

// CRC-8/ATM table (poly=0x07, init=0x00, refin=false, refout=false, xorout=0x00)
static const uint8_t kCrc8AtmTable_Master[256] = {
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

static inline uint8_t bitrev8_master(uint8_t x)
{
    x = (uint8_t)(((x >> 1) & 0x55) | ((x & 0x55) << 1));
    x = (uint8_t)(((x >> 2) & 0x33) | ((x & 0x33) << 2));
    x = (uint8_t)((x >> 4) | (x << 4));
    return x;
}

FaceUartMaster::~FaceUartMaster()
{
    deinit();
}

bool FaceUartMaster::init(const Config &cfg)
{
    cfg_ = cfg;
    uart_config_t uart_cfg{};
    uart_cfg.baud_rate = cfg_.baud;
    uart_cfg.data_bits = UART_DATA_8_BITS;
    uart_cfg.parity = UART_PARITY_DISABLE;
    uart_cfg.stop_bits = UART_STOP_BITS_1;
    uart_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_cfg.source_clk = UART_SCLK_DEFAULT;

    esp_err_t err = uart_driver_install(cfg_.port, cfg_.rx_buffer_size, cfg_.tx_buffer_size, 0, nullptr, 0);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "uart_driver_install failed: %d", (int)err);
        return false;
    }
    ESP_ERROR_CHECK(uart_param_config(cfg_.port, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(cfg_.port, cfg_.tx_io, cfg_.rx_io, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    inited_ = true;
    return true;
}

void FaceUartMaster::deinit()
{
    if (inited_)
    {
        uart_driver_delete(cfg_.port);
        inited_ = false;
    }
}

uint8_t FaceUartMaster::calc_crc8_atm(uint8_t type, uint32_t len, const uint8_t *params, size_t params_len) const
{
    uint8_t crc = 0;
    // header
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master(H0)];
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master(H1)];
    // type
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master(type)];
    // len big-endian
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master((uint8_t)((len >> 24) & 0xFF))];
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master((uint8_t)((len >> 16) & 0xFF))];
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master((uint8_t)((len >> 8) & 0xFF))];
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master((uint8_t)(len & 0xFF))];
    // params
    for (size_t i = 0; i < params_len; ++i)
    {
        crc = kCrc8AtmTable_Master[crc ^ bitrev8_master(params[i])];
    }
    return crc;
}

uint8_t FaceUartMaster::calc_crc8_atm_ack(uint8_t status) const
{
    uint8_t crc = 0;
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master(H0)];
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master(H1)];
    crc = kCrc8AtmTable_Master[crc ^ bitrev8_master(status)];
    return crc;
}

bool FaceUartMaster::read_ack(FaceAckMaster &ack, int timeout_ms)
{
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    AckState st = AckState::SYNC0;
    uint8_t status = 0;
    uint8_t crc = 0;

    uint8_t b = 0;
    while (true)
    {
        TickType_t now = xTaskGetTickCount();
        if ((int)(deadline - now) <= 0)
        {
            return false; // timeout
        }
        int ms = (int)pdTICKS_TO_MS(deadline - now);
        if (ms > 50)
            ms = 50; // 分片读取，保持状态机推进
        int n = uart_read_bytes(cfg_.port, &b, 1, pdMS_TO_TICKS(ms));
        if (n <= 0)
        {
            continue; // 等待
        }
        switch (st)
        {
        case AckState::SYNC0:
            st = (b == H0) ? AckState::SYNC1 : AckState::SYNC0;
            break;
        case AckState::SYNC1:
            st = (b == H1) ? AckState::STATUS : AckState::SYNC0;
            break;
        case AckState::STATUS:
            status = b;
            st = AckState::CRC;
            break;
        case AckState::CRC:
            crc = b;
            {
                uint8_t calc = calc_crc8_atm_ack(status);
                if (calc != crc)
                {
                    ESP_LOGW(TAG, "ACK CRC mismatch: recv=%02X calc=%02X", crc, calc);
                    return false;
                }
                // 合法 ACK
                ack = static_cast<FaceAckMaster>(status);
                return true;
            }
        }
    }
}

bool FaceUartMaster::send_command(uint8_t type, const std::vector<uint8_t> &params)
{
    if (!inited_)
    {
        ESP_LOGE(TAG, "not initialized");
        return false;
    }

    // len = type(1) + len(4) + params(N) + crc(1)
    uint32_t len = 1 + 4 + (uint32_t)params.size() + 1;
    // 组帧
    std::vector<uint8_t> frame;
    frame.reserve(2 + len);
    frame.push_back(H0);
    frame.push_back(H1);
    frame.push_back(type);
    frame.push_back((uint8_t)((len >> 24) & 0xFF));
    frame.push_back((uint8_t)((len >> 16) & 0xFF));
    frame.push_back((uint8_t)((len >> 8) & 0xFF));
    frame.push_back((uint8_t)(len & 0xFF));
    frame.insert(frame.end(), params.begin(), params.end());
    uint8_t crc = calc_crc8_atm(type, len, params.data(), params.size());
    frame.push_back(crc);

    // 重传机制
    for (int attempt = 0; attempt <= cfg_.max_retries; ++attempt)
    {
        // 发送
        int written = uart_write_bytes(cfg_.port, (const char *)frame.data(), frame.size());
        if (written != (int)frame.size())
        {
            ESP_LOGW(TAG, "uart_write_bytes wrote %d/%u", written, (unsigned)frame.size());
        }

        // 等待 ACK
        FaceAckMaster ack;
        if (read_ack(ack, cfg_.ack_timeout_ms))
        {
            if (ack == FaceAckMaster::OK || ack == FaceAckMaster::DONE)
            {
                return true;
            }
            // 收到 ERR，进行重试
            ESP_LOGW(TAG, "Received ERR, retry %d", attempt);
        }
        else
        {
            ESP_LOGW(TAG, "ACK timeout or invalid, retry %d", attempt);
        }

        // 清理输入缓存，避免上次残留干扰
        uart_flush_input(cfg_.port);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    return false;
}
