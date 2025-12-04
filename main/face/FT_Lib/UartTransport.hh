#pragma once
#include "ITransport.hh"
#include <cstdint>
#include "driver/uart.h"

namespace ft
{
    namespace servo
    {

        class UartTransport : public ITransport
        {
        public:
            struct Config
            {
                uart_port_t port = UART_NUM_1;
                int writeTimeoutMs = 20;
                int readTimeoutMs = 20;
            };

            explicit UartTransport(const Config &cfg);
            ~UartTransport() override;

            int write(const uint8_t *data, int len) override;
            int read(uint8_t *data, int len) override;
            void flush_write() override;
            void flush_read() override;

        private:
            uart_port_t port_;
            int write_timeout_ms_;
            int read_timeout_ms_;
        };

    } // namespace servo
} // namespace ft
