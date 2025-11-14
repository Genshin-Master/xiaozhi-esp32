// USB MIC + 后端硬件编解码器（组合模式）
// 设计目标：
// - 输入（麦克风）来自 USB UAC 主机回调，走内部环形缓冲（不可在回调里阻塞）
// - 输出（扬声器）委托给注入的后端 AudioCodec 实现，默认构造为 ES8388，但不再继承具体型号
// - 不直接依赖 usb_stream 头文件，暴露统一的 Feed 接口与回调 shim，便于板级完成注册

#ifndef _USB_AUDIO_CODEC_H
#define _USB_AUDIO_CODEC_H

#include "audio_codec.h"
#include <memory>
#include <freertos/FreeRTOS.h>
#include <freertos/ringbuf.h>
#include <cstddef>
#include <cstdint>
#include <atomic>
#include "audio/resampler/adf_resampler.h"

// 统一的 USB MIC 回调函数签名（避免直接包含第三方头）
// 注意：USB 主机侧回调通常在 USB Host 任务上下文执行，不能阻塞
using UsbMicCallback = void (*)(void *arg, const uint8_t *data, size_t bytes);

class UsbAudioCodec : public AudioCodec
{
public:
    // 组合注入：外部传入任意 AudioCodec 作为后端（拥有所有权）
    // input_reference/mic_rb_bytes 仅影响 USB MIC 路径与参考声道缓存
    UsbAudioCodec(std::unique_ptr<AudioCodec> backend,
                  bool input_reference = false,
                  size_t mic_rb_bytes = 16 * 1024);

    virtual ~UsbAudioCodec();

    // 覆盖：委托后端，外加 USB MIC 逻辑
    void Start() override;
    void SetOutputVolume(int volume) override;
    void EnableOutput(bool enable) override;
    void EnableInput(bool enable) override;
    void OutputData(std::vector<int16_t> &data) override;
    bool InputData(std::vector<int16_t> &data) override;

    // 初始化并启动 USB UAC Host（在 ESP32-P4 且存在 UAC 主机组件时可用）。
    // 返回 true 表示已成功安装并监听设备插拔事件；非 P4 或无组件时返回 false（但不报错）。
    bool InitializeUsbUac();

    // 将 USB MIC 转换后的 PCM 数据喂入内部环形缓冲（int16 小端，交织通道）
    // 通道数与采样率对齐到父类的 input_channels()/input_sample_rate()
    // 注意：该函数为非阻塞，溢出时会丢弃最旧数据（尽量避免在回调里阻塞）
    void FeedUsbMic(const void *data, size_t bytes);

private:
    // 后端硬件编解码器（拥有所有权）
    std::unique_ptr<AudioCodec> backend_;

    struct UacOpenArgs
    {
        UsbAudioCodec *self;
        uint8_t addr;
        uint8_t iface_num;
    };

    static void UacOpenStartTask(void *arg);

    RingbufHandle_t mic_rb_ = nullptr; // 存放 USB MIC 原始 PCM 的字节环形缓冲
    size_t mic_rb_bytes_ = 0;          // 环形缓冲大小（字节）
    volatile bool usb_mic_enabled_ = false;

    // 参考声道（来自回放路径）的环形缓冲（int16 单声道，采样率=父类 input_sample_rate）
    RingbufHandle_t ref_rb_ = nullptr;
    size_t ref_rb_bytes_ = 0;
    void FeedReference(const int16_t *data, size_t samples); // 非阻塞，溢出丢最旧

    // UAC 设备句柄（在头文件中不引入具体类型，使用 void* 保存）
    void *uac_mic_dev_ = nullptr;
    bool usb_host_installed_ = false;
    bool uac_host_installed_ = false;
    std::atomic<bool> uac_open_in_progress_{false}; // 避免重复并发打开/启动任务（原子防竞态）

    // 当前 UAC 输入位宽（bit resolution），用于在回调里做格式转换；默认按 24bit 处理
    uint8_t usb_in_bit_resolution_ = 24;
    uint8_t usb_in_channels_ = 2;             // 当前 UAC 输入通道数
    uint32_t usb_in_sample_rate_ = 48000;     // 当前 UAC 输入采样率（Hz）
    uint8_t out_channels_target_ = 1;         // 上层期望输出通道（默认单声道）
    uint32_t out_sample_rate_target_ = 16000; // 上层期望输出采样率（Hz）

    // 堆上的回调复用缓冲，避免占用任务栈
    uint8_t *uac_rx_buf_ = nullptr;     // 原始UAC读缓冲（字节）
    size_t uac_rx_buf_size_ = 0;        // 缓冲长度（字节）
    int16_t *uac_conv_buf_ = nullptr;   // 中间：通道下混/位宽转换后的 int16 (Fs_in)
    size_t uac_conv_buf_len_ = 0;       // 上述缓冲的样本数容量（int16个数）
    int16_t *uac_resamp_buf_ = nullptr; // 终态：重采样到 16k 的 int16 (Fs_out=16k)
    size_t uac_resamp_buf_len_ = 0;     // 重采样缓冲的样本数容量

    // ADF 重采样封装（若不可用则自动回退）：
    // - mic_resampler_: UAC(mono after downmix) -> target_fs (mono)
    // - ref_resampler_: playback_fs(mono) -> target_fs (mono)
    AdfResampler mic_resampler_;
    AdfResampler ref_resampler_;

    int Read(int16_t *dest, int samples) override;        // 从内部环形缓冲读取样本
                                                          // Write 直接复用父类实现（ES8388 输出），无需覆盖
    int Write(const int16_t *data, int samples) override; // 抓取回放PCM作为参考声道
};

#endif // _USB_AUDIO_CODEC_H
