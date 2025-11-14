#include "adf_resampler.h"
#include <cstring>
#include <esp_log.h>

#define TAG_ADF_RESAMP "ADF_RESAMP"

#if defined(HAVE_ADF_AE_RATE_CVT)
// 使用 ESP-ADF-Libs esp_audio_effects 的采样率转换
#endif

AdfResampler::~AdfResampler()
{
#if defined(HAVE_ADF_AE_RATE_CVT)
    if (ae_handle_)
    {
        esp_ae_rate_cvt_close(ae_handle_);
        ae_handle_ = nullptr;
    }
#endif
}

bool AdfResampler::Configure(uint32_t src_hz, uint8_t src_ch, uint32_t dst_hz, uint8_t dst_ch)
{
    src_rate_ = src_hz;
    dst_rate_ = dst_hz;
    src_ch_ = src_ch ? src_ch : 1;
    dst_ch_ = dst_ch ? dst_ch : 1;
#if defined(HAVE_ADF_AE_RATE_CVT)
    if (ae_handle_)
    {
        esp_ae_rate_cvt_close(ae_handle_);
        ae_handle_ = nullptr;
    }
    esp_ae_rate_cvt_cfg_t cfg = {};
    cfg.src_rate = src_rate_;
    cfg.dest_rate = dst_rate_;
    cfg.channel = src_ch_;
    cfg.bits_per_sample = 16;                        // 本封装仅处理 int16
    cfg.complexity = 2;                              // 折中质量/速度
    cfg.perf_type = ESP_AE_RATE_CVT_PERF_TYPE_SPEED; // 更低 CPU
    esp_ae_err_t rc = esp_ae_rate_cvt_open(&cfg, &ae_handle_);
    if (rc == ESP_AE_ERR_OK && ae_handle_)
    {
        ESP_LOGI(TAG_ADF_RESAMP, "effects rate-cvt enabled: %u Hz/%uch -> %u Hz/%uch",
                 (unsigned)src_rate_, (unsigned)src_ch_, (unsigned)dst_rate_, (unsigned)dst_ch_);
        return true;
    }
    ESP_LOGW(TAG_ADF_RESAMP, "esp_ae_rate_cvt_open failed(%d), will fallback: %u Hz/%uch -> %u Hz/%uch",
             (int)rc, (unsigned)src_rate_, (unsigned)src_ch_, (unsigned)dst_rate_, (unsigned)dst_ch_);
    return false;
#else
    // 无 ADF 时总是返回 true，由 Process 走简化路径
    ESP_LOGI(TAG_ADF_RESAMP, "fallback simple resampler used: %u Hz/%uch -> %u Hz/%uch",
             (unsigned)src_rate_, (unsigned)src_ch_, (unsigned)dst_rate_, (unsigned)dst_ch_);
    return true;
#endif
}

void AdfResampler::Reset()
{
#if defined(HAVE_ADF_AE_RATE_CVT)
    // 无显式 reset 接口：按当前配置重开
    if (ae_handle_)
    {
        esp_ae_rate_cvt_close(ae_handle_);
        ae_handle_ = nullptr;
    }
    esp_ae_rate_cvt_cfg_t cfg = {};
    cfg.src_rate = src_rate_;
    cfg.dest_rate = dst_rate_;
    cfg.channel = src_ch_;
    cfg.bits_per_sample = 16;
    cfg.complexity = 2;
    cfg.perf_type = ESP_AE_RATE_CVT_PERF_TYPE_SPEED;
    (void)esp_ae_rate_cvt_open(&cfg, &ae_handle_);
#endif
}

int AdfResampler::Process(const int16_t *in, int in_samples, int16_t *out, int out_cap_samples)
{
    if (!in || in_samples <= 0 || !out || out_cap_samples <= 0)
    {
        return 0;
    }

#if defined(HAVE_ADF_AE_RATE_CVT)
    if (ae_handle_)
    {
        uint32_t out_num = (out_cap_samples > 0) ? (uint32_t)out_cap_samples : 0;
        esp_ae_err_t rc = esp_ae_rate_cvt_process(ae_handle_,
                                                  (esp_ae_sample_t) const_cast<int16_t *>(in), (uint32_t)in_samples,
                                                  (esp_ae_sample_t)out, &out_num);
        if (rc == ESP_AE_ERR_OK)
        {
            return (int)out_num;
        }
        return 0;
    }
#endif

    // 简易回退：常见比率优先，其它线性插值/抽取
    if (src_rate_ == dst_rate_)
    {
        int n = (in_samples < out_cap_samples) ? in_samples : out_cap_samples;
        std::memcpy(out, in, n * sizeof(int16_t));
        return n;
    }

    // 下采样常见：2:1、3:1 平均
    if (src_rate_ == 32000 && dst_rate_ == 16000)
    {
        int out_n = (in_samples / 2);
        if (out_n > out_cap_samples)
            out_n = out_cap_samples;
        for (int i = 0, o = 0; o < out_n; i += 2, ++o)
        {
            int32_t avg = (int32_t)in[i] + (int32_t)in[i + 1];
            out[o] = (int16_t)(avg / 2);
        }
        return out_n;
    }
    if (src_rate_ == 48000 && dst_rate_ == 16000)
    {
        int out_n = (in_samples / 3);
        if (out_n > out_cap_samples)
            out_n = out_cap_samples;
        for (int i = 0, o = 0; o < out_n; i += 3, ++o)
        {
            int32_t sum = (int32_t)in[i] + (int32_t)in[i + 1] + (int32_t)in[i + 2];
            out[o] = (int16_t)(sum / 3);
        }
        return out_n;
    }

    // 上采样常见：2x、3x 线性
    if ((src_rate_ == 8000 && dst_rate_ == 16000) || (src_rate_ == 16000 && dst_rate_ == 32000))
    {
        int out_n = (in_samples * 2);
        if (out_n > out_cap_samples)
            out_n = out_cap_samples;
        int o = 0;
        for (int i = 0; i < in_samples && (o + 1) < out_n; ++i)
        {
            int16_t a = in[i];
            int16_t b = (i + 1 < in_samples) ? in[i + 1] : a;
            out[o++] = a;
            out[o++] = (int16_t)(((int32_t)a + (int32_t)b) / 2);
        }
        return o;
    }
    if (src_rate_ == 16000 && dst_rate_ == 48000)
    {
        int out_n = (in_samples * 3);
        if (out_n > out_cap_samples)
            out_n = out_cap_samples;
        int o = 0;
        for (int i = 0; i < in_samples && (o + 2) < out_n; ++i)
        {
            int16_t a = in[i];
            int16_t b = (i + 1 < in_samples) ? in[i + 1] : a;
            out[o++] = a;
            out[o++] = (int16_t)((2 * (int32_t)a + (int32_t)b) / 3);
            out[o++] = (int16_t)(((int32_t)a + 2 * (int32_t)b) / 3);
        }
        return o;
    }

    // 兜底：最简单的抽取/插值
    if (src_rate_ > dst_rate_)
    {
        int M = (int)(src_rate_ / (dst_rate_ ? dst_rate_ : 1));
        if (M <= 0)
            M = 1;
        int out_n = in_samples / M;
        if (out_n > out_cap_samples)
            out_n = out_cap_samples;
        int o = 0;
        for (int i = 0; o < out_n && i < in_samples; i += M)
        {
            out[o++] = in[i];
        }
        return o;
    }
    else
    {
        int L = (int)(dst_rate_ / (src_rate_ ? src_rate_ : 1));
        if (L <= 0)
            L = 1;
        int o = 0;
        for (int i = 0; i < in_samples && o < out_cap_samples; ++i)
        {
            int16_t a = in[i];
            int16_t b = (i + 1 < in_samples) ? in[i + 1] : a;
            out[o++] = a;
            for (int m = 1; m < L && o < out_cap_samples; ++m)
            {
                int32_t v = (int32_t)a + m * ((int32_t)b - (int32_t)a) / L;
                out[o++] = (int16_t)v;
            }
        }
        return o;
    }
}
