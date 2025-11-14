#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>

/**
 * @file ByteStream.h
 * @brief 面向字节流的极简抽象，屏蔽具体传输实现（UART/SPI/TCP 等）。
 */

/**
 * @brief 字节流接口：负责原始字节的发送与接收回调。
 *
 * 约定：
 * - start() 之后，底层应开始接收数据并在内部线程调用 setOnBytes 绑定的回调。
 * - write() 为同步调用，返回写入是否成功；timeout_ms 由实现决定是否生效（0/负值表示不超时）。
 */
class IByteStream
{
public:
    using OnBytes = std::function<void(const uint8_t *data, size_t len)>;
    virtual ~IByteStream() = default;

    /** 启动底层传输（开始接收并产生 onBytes 回调）。 */
    virtual bool start() = 0;
    /** 停止底层传输（释放资源、停止回调）。 */
    virtual void stop() = 0;

    /**
     * @brief 同步写入字节数据。
     * @param data 数据指针。
     * @param len 字节数。
     * @param timeout_ms 写超时（实现可忽略或部分支持）。
     * @return 成功与否。
     */
    virtual bool write(const uint8_t *data, size_t len, int timeout_ms) = 0;

    /** 清空输入侧缓存（丢弃尚未上送的接收数据）。 */
    virtual void flushInput() = 0;

    /** 设置接收回调（在接收线程上下文触发）。 */
    virtual void setOnBytes(OnBytes cb) = 0;
};
