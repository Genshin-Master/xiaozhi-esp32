#pragma once
#include "ByteStream.h"
#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <vector>
#include <esp_log.h>

/**
 * @file UartByteStreamEspIdf.h
 * @brief 基于 ESP-IDF UART 的 IByteStream 实现：最小封装，满足 FaceProtocol 需求。
 */
class UartByteStreamEspIdf : public IByteStream
{
public:
    /** UART 配置参数 */
    struct Config
    {
        uart_port_t port = UART_NUM_2;
        int tx_io = -1;
        int rx_io = -1;
        int baud = 115200;
        int rx_buffer_size = 2048;
        int tx_buffer_size = 0; // 0 = 阻塞写
        const char *task_name = "uart_rx_simple";
        int task_stack = 4096;
        UBaseType_t task_prio = 8;
    };

    explicit UartByteStreamEspIdf(const Config &c) : cfg_(c) {}
    ~UartByteStreamEspIdf() override { stop(); }

    bool start() override;
    void stop() override;
    bool write(const uint8_t *data, size_t len, int timeout_ms) override;
    void flushInput() override;
    void setOnBytes(OnBytes cb) override { on_bytes_ = std::move(cb); }

private:
    static void rxTaskTrampoline(void *arg) { static_cast<UartByteStreamEspIdf *>(arg)->rxTask(); }
    void rxTask();

private:
    Config cfg_{};
    OnBytes on_bytes_;
    QueueHandle_t rx_queue_ = nullptr;
    TaskHandle_t rx_task_ = nullptr;
    bool started_ = false;
};
