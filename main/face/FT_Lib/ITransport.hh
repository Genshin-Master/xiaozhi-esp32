#pragma once
#include <cstdint>

/// 抽象传输接口：用户提供 UART/串口实现，项目中应实现一个继承自 ITransport 的类。
class ITransport
{
public:
    virtual ~ITransport() = default;

    /// 写入 bytes，返回写入的字节数（或 -1 表示错误）
    virtual int write(const uint8_t *data, int len) = 0;

    /// 读取 bytes，返回实际读取的字节数（或 0 表示无可读，-1 表示错误）
    virtual int read(uint8_t *data, int len) = 0;

    /// 将写缓冲发送出去（如果实现有缓冲）
    virtual void flush_write() = 0;

    /// 读缓冲刷新 / 延时（如果实现需要）
    virtual void flush_read() = 0;
};
