#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <cstring>
#include "UartTransport.hh"

namespace ft
{
    namespace servo
    {

        static const char *TAG = "UartTransport";

        UartTransport::UartTransport(const Config &cfg)
            : port_(cfg.port), write_timeout_ms_(cfg.writeTimeoutMs), read_timeout_ms_(cfg.readTimeoutMs)
        {
            // UART 驱动安装应由调用者负责
        }

        UartTransport::~UartTransport()
        {
            // Do not uninstall UART driver here; caller manages lifecycle
        }

        int UartTransport::write(const uint8_t *data, int len)
        {
            if (!data || len <= 0)
                return 0;
            int written = uart_write_bytes(port_, reinterpret_cast<const char *>(data), len);
            if (written < 0)
            {
                ESP_LOGW(TAG, "uart_write_bytes error: %d", written);
                return -1;
            }
            return written;
        }

        int UartTransport::read(uint8_t *data, int len)
        {
            if (!data || len <= 0)
                return 0;
            // uart_read_bytes uses ticks timeout
            int r = uart_read_bytes(port_, data, static_cast<uint32_t>(len), pdMS_TO_TICKS(read_timeout_ms_));
            if (r < 0)
            {
                ESP_LOGW(TAG, "uart_read_bytes error: %d", r);
                return -1;
            }
            return r;
        }

        void UartTransport::flush_write()
        {
            // wait up to write_timeout_ms_
            uart_wait_tx_done(port_, pdMS_TO_TICKS(write_timeout_ms_));
        }

        void UartTransport::flush_read()
        {
            uart_wait_tx_done(port_, pdMS_TO_TICKS(write_timeout_ms_));
            uart_flush_input(port_);
        }

    } // namespace servo
} // namespace ft
