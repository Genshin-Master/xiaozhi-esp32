/**
 * @file UartByteStreamEspIdf.cpp
 * @brief ESP-IDF UART IByteStream 实现。
 */
#include "UartByteStreamEspIdf.h"

#define TAG_UART "UartByteStream"

bool UartByteStreamEspIdf::start()
{
    if (started_)
        return true;
    uart_config_t c{};
    c.baud_rate = cfg_.baud;
    c.data_bits = UART_DATA_8_BITS;
    c.parity = UART_PARITY_DISABLE;
    c.stop_bits = UART_STOP_BITS_1;
    c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    c.source_clk = UART_SCLK_DEFAULT;
    if (uart_driver_install(cfg_.port, cfg_.rx_buffer_size, cfg_.tx_buffer_size, 10, &rx_queue_, 0) != ESP_OK)
        return false;
    ESP_ERROR_CHECK(uart_param_config(cfg_.port, &c));
    ESP_ERROR_CHECK(uart_set_pin(cfg_.port, cfg_.tx_io, cfg_.rx_io, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    started_ = true;
    if (xTaskCreate(&UartByteStreamEspIdf::rxTaskTrampoline, cfg_.task_name, cfg_.task_stack, this, cfg_.task_prio, &rx_task_) != pdPASS)
    {
        uart_driver_delete(cfg_.port);
        started_ = false;
        return false;
    }
    return true;
}

void UartByteStreamEspIdf::stop()
{
    if (!started_)
        return;
    TaskHandle_t t = rx_task_;
    rx_task_ = nullptr;
    started_ = false;
    if (t)
        vTaskDelete(t);
    uart_driver_delete(cfg_.port);
}

bool UartByteStreamEspIdf::write(const uint8_t *data, size_t len, int /*timeout_ms*/)
{
    if (!started_)
        return false;
    int w = uart_write_bytes(cfg_.port, (const char *)data, len);
    return w == (int)len;
}

void UartByteStreamEspIdf::flushInput()
{
    if (!started_)
        return;
    uart_flush_input(cfg_.port);
}

void UartByteStreamEspIdf::rxTask()
{
    std::vector<uint8_t> buf(256);
    uart_event_t event;
    while (true)
    {
        if (!started_)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (!xQueueReceive(rx_queue_, &event, portMAX_DELAY))
            continue;
        switch (event.type)
        {
        case UART_DATA:
        {
            size_t remaining = (size_t)event.size;
            while (remaining > 0)
            {
                size_t chunk = remaining > buf.size() ? buf.size() : remaining;
                int n = uart_read_bytes(cfg_.port, buf.data(), chunk, 0);
                if (n <= 0)
                    break;
                remaining -= (size_t)n;
                if (on_bytes_)
                    on_bytes_(buf.data(), (size_t)n);
            }
            break;
        }
        case UART_FIFO_OVF:
        case UART_BUFFER_FULL:
            ESP_LOGW(TAG_UART, "UART input overflow, flushing");
            uart_flush_input(cfg_.port);
            xQueueReset(rx_queue_);
            break;
        case UART_PARITY_ERR:
            ESP_LOGW(TAG_UART, "UART parity error");
            break;
        case UART_FRAME_ERR:
            ESP_LOGW(TAG_UART, "UART frame error");
            break;
        default:
            break;
        }
    }
}
