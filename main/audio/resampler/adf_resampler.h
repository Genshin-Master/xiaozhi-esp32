// 轻量封装：优先使用 ESP-ADF 的重采样 API；若不可用则退回到简易线性/平均重采样
#pragma once

#include <cstdint>
#include <cstddef>

// 探测是否可包含 ADF-Libs 头文件（统一使用 esp_audio_effects 的采样率转换）
#if defined(__has_include)
#if __has_include("esp_ae_rate_cvt.h")
#include "esp_ae_rate_cvt.h"
#define HAVE_ADF_AE_RATE_CVT 1
#endif
#endif

class AdfResampler
{
public:
    AdfResampler() = default;
    ~AdfResampler();

    // 配置输入/输出参数（仅支持 int16 单声道数据流；多声道转换交由上层处理）
    bool Configure(uint32_t src_hz, uint8_t src_ch, uint32_t dst_hz, uint8_t dst_ch);
    void Reset();

    // 处理：in/out 均为 int16，单位为样本数（非字节）
    // 返回产生的输出样本数；失败返回 0
    int Process(const int16_t *in, int in_samples, int16_t *out, int out_cap_samples);

    inline uint32_t src_rate() const { return src_rate_; }
    inline uint32_t dst_rate() const { return dst_rate_; }

private:
    uint32_t src_rate_ = 0;
    uint32_t dst_rate_ = 0;
    uint8_t src_ch_ = 1;
    uint8_t dst_ch_ = 1;

#if defined(HAVE_ADF_AE_RATE_CVT)
    esp_ae_rate_cvt_handle_t ae_handle_ = nullptr;
#endif
};
