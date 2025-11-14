// Rewritten cleanly to fix previous merge corruption and move UAC start to a background task
#include "usb_audio_codec.h"
#include <esp_log.h>
#include <cstring>
#include <memory>
#include <vector>

#define TAG_USBAC "UsbAudioCodec"

#include "usb/usb_host.h"
#include "usb/uac_host.h"
#include "esp_intr_alloc.h"
#include "esp_heap_caps.h"

// 通用缓冲分配助手：优先 INTERNAL|8BIT，再 DEFAULT；失败则按 1/2 缩小到最小阈值
namespace
{
    template <typename T>
    static T *alloc_with_fallback(size_t &io_elems, size_t min_elems, const char *what)
    {
        size_t try_elems = io_elems;
        T *ptr = nullptr;
        while (try_elems >= min_elems)
        {
            size_t bytes = try_elems * sizeof(T);
            void *p = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            if (!p)
                p = heap_caps_malloc(bytes, MALLOC_CAP_DEFAULT);
            if (p)
            {
                io_elems = try_elems;
                ptr = static_cast<T *>(p);
                break;
            }
            ESP_LOGW(TAG_USBAC, "Allocate %s %uB failed, try smaller", what ? what : "buffer", (unsigned)bytes);
            if (try_elems == min_elems)
                break;
            try_elems = try_elems / 2;
            if (try_elems < min_elems)
                try_elems = min_elems;
        }
        if (!ptr)
        {
            ESP_LOGE(TAG_USBAC, "Allocate %s failed (requested %u items of %uB)", what ? what : "buffer",
                     (unsigned)io_elems, (unsigned)sizeof(T));
        }
        return ptr;
    }
} // namespace

// USB Host Library 事件泵任务（Host Daemon）
static TaskHandle_t s_usb_host_lib_task = nullptr;
static void UsbHostLibDaemonTask(void *arg)
{
    ESP_LOGI(TAG_USBAC, "USB Host lib daemon started");
    while (true)
    {
        uint32_t flags = 0;
        esp_err_t r = usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (r != ESP_OK)
        {
            ESP_LOGW(TAG_USBAC, "usb_host_lib_handle_events: %s", esp_err_to_name(r));
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

// 打开并启动 UAC 设备的后台任务，避免在 USB Host 回调上下文里直接进行控制/传输
void UsbAudioCodec::UacOpenStartTask(void *arg)
{
    auto *args = reinterpret_cast<UacOpenArgs *>(arg);
    UsbAudioCodec *self = args->self;
    const uint8_t addr = args->addr;
    const uint8_t iface_num = args->iface_num;
    delete args;

    uac_host_device_config_t dev_cfg = {};
    dev_cfg.addr = addr;
    dev_cfg.iface_num = iface_num;
    dev_cfg.buffer_size = 8 * 1024;
    dev_cfg.buffer_threshold = 512;
    dev_cfg.callback_arg = self;
    dev_cfg.callback = [](uac_host_device_handle_t uac_dev_handle, const uac_host_device_event_t dev_event, void *cb_arg)
    {
        auto me = static_cast<UsbAudioCodec *>(cb_arg);
        if (!me)
            return;
        switch (dev_event)
        {
        case UAC_HOST_DEVICE_EVENT_RX_DONE:
        {
            uint32_t bytes_read = 0;
            size_t drained_total = 0;
            const size_t drain_limit = 8 * 1024;

            while (drained_total < drain_limit)
            {
                // 读入一块数据：优先使用预分配堆缓冲，必要时回退到小栈缓冲
                uint8_t *rx = me->uac_rx_buf_;
                size_t rx_cap = me->uac_rx_buf_size_;
                uint8_t small_stack_buf[384];
                if (!rx || rx_cap < 256)
                {
                    rx = small_stack_buf;
                    rx_cap = sizeof(small_stack_buf);
                }

                esp_err_t r = uac_host_device_read(uac_dev_handle, rx, rx_cap, &bytes_read, 0);
                if (r != ESP_OK || bytes_read == 0)
                    break;

                // 统一转换为 16bit，目标采样率与通道数遵循父类设置
                const uint8_t in_bits = me->usb_in_bit_resolution_;
                const uint8_t in_ch = me->usb_in_channels_ ? me->usb_in_channels_ : 1;
                const uint8_t out_ch_tgt = me->out_channels_target_ ? me->out_channels_target_ : 1;

                int16_t *mono = me->uac_conv_buf_;
                size_t mono_cap = me->uac_conv_buf_len_;
                int16_t *out16 = me->uac_resamp_buf_;
                size_t out_cap = me->uac_resamp_buf_len_;
                if (!mono || mono_cap == 0 || !out16 || out_cap == 0)
                {
                    // 缓冲尚未就绪，丢弃本次数据以避免向上层投喂非 int16 PCM
                    ESP_LOGW(TAG_USBAC, "UAC buffers not ready, drop %uB", (unsigned)bytes_read);
                    drained_total += bytes_read;
                    continue;
                }

                // 步骤1：位宽转换 + 下混为单声道（Fs_in）
                const size_t bytes_per_sample = (in_bits >= 24) ? 3 : 2;
                const size_t bpf = bytes_per_sample * in_ch;
                const size_t frames = bpf ? (bytes_read / bpf) : 0;
                size_t mono_count = 0;
                const uint8_t *p = rx;

                for (size_t f = 0; f < frames && mono_count < mono_cap; ++f)
                {
                    const uint8_t *pl = p + f * bpf;
                    // 读取左声道并转换为 int16
                    int16_t l16;
                    if (bytes_per_sample == 3)
                    {
                        int32_t l24 = (int32_t)((int32_t)((int8_t)pl[2]) << 16 | (pl[1] << 8) | pl[0]);
                        l16 = (int16_t)(l24 >> 8);
                    }
                    else
                    {
                        l16 = (int16_t)((pl[1] << 8) | pl[0]);
                    }

                    int16_t m16 = l16;
                    if (in_ch >= 2)
                    {
                        const uint8_t *pr = pl + bytes_per_sample;
                        int16_t r16;
                        if (bytes_per_sample == 3)
                        {
                            int32_t r24 = (int32_t)((int32_t)((int8_t)pr[2]) << 16 | (pr[1] << 8) | pr[0]);
                            r16 = (int16_t)(r24 >> 8);
                        }
                        else
                        {
                            r16 = (int16_t)((pr[1] << 8) | pr[0]);
                        }
                        m16 = (int16_t)(((int32_t)l16 + (int32_t)r16) / 2);
                    }
                    mono[mono_count++] = m16;
                }

                // 步骤2：重采样到目标采样率 out_fs（优先 ADF，自动回退简易算法）
                size_t out_count = (size_t)me->mic_resampler_.Process(mono, (int)mono_count, out16, (int)out_cap);

                // 步骤3：根据目标通道数进行上混或合入参考声道，输出交织格式
                if (out_count)
                {
                    if (out_ch_tgt == 2)
                    {
                        // 将参考声道数据读入 out16 尾部作为暂存（长度=out_count），不足以零填充
                        size_t max_pairs = out_cap / 2;
                        if (out_count > max_pairs)
                            out_count = max_pairs;
                        const size_t need_bytes = out_count * sizeof(int16_t);
                        size_t got = 0;
                        while (got < need_bytes && me->ref_rb_)
                        {
                            size_t chunk = 0;
                            uint8_t *p = (uint8_t *)xRingbufferReceiveUpTo(me->ref_rb_, &chunk, 0, need_bytes - got);
                            if (!p || chunk == 0)
                                break;
                            memcpy(((uint8_t *)out16) + out_count * sizeof(int16_t) + got, p, chunk);
                            got += chunk;
                            vRingbufferReturnItem(me->ref_rb_, p);
                        }
                        if (got < need_bytes)
                        {
                            memset(((uint8_t *)out16) + out_count * sizeof(int16_t) + got, 0, need_bytes - got);
                        }

                        // 在同一缓冲内原地交织：L=mic, R=ref
                        for (size_t i = out_count; i-- > 0;)
                        {
                            int16_t micv = out16[i];
                            int16_t refv = out16[out_count + i];
                            out16[2 * i] = micv;
                            out16[2 * i + 1] = refv;
                        }
                        me->FeedUsbMic(out16, (out_count * 2) * sizeof(int16_t));
                    }
                    else
                    {
                        me->FeedUsbMic(out16, out_count * sizeof(int16_t));
                    }
                }

                drained_total += bytes_read;
            }
            break;
        }
        case UAC_HOST_DEVICE_EVENT_TRANSFER_ERROR:
            ESP_LOGW(TAG_USBAC, "UAC transfer error");
            break;
        case UAC_HOST_DRIVER_EVENT_DISCONNECTED:
            ESP_LOGI(TAG_USBAC, "UAC device disconnected");
            if (me->uac_mic_dev_)
            {
                uac_host_device_close(reinterpret_cast<uac_host_device_handle_t>(me->uac_mic_dev_));
                me->uac_mic_dev_ = nullptr;
            }
            break;
        default:
            break;
        }
    };

    uac_host_device_handle_t handle = nullptr;
    esp_err_t err = uac_host_device_open(&dev_cfg, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG_USBAC, "uac_host_device_open failed: %s", esp_err_to_name(err));
        if (self)
            self->uac_open_in_progress_.store(false, std::memory_order_release);
        vTaskDelete(NULL);
        return;
    }

    // 先通过枚举获取设备能力（厂商/产品/接口 alt 设置与支持的采样率、位宽、通道等），
    // 同时基于枚举结果选择一个“可用且最优”的流配置，避免盲目尝试
    uac_host_stream_config_t chosen_cfg = {};
    bool have_cfg = false;
    // 选择更易转换到父类约定(input_sample_rate/input_channels)的设备侧格式
    const uint8_t desired_out_ch = (self && self->input_channels() >= 1)
                                       ? (uint8_t)((self->input_channels() > 2) ? 2 : self->input_channels())
                                       : (uint8_t)1;
    const uint32_t target_fs = (self && self->input_sample_rate() != 0)
                                   ? (uint32_t)self->input_sample_rate()
                                   : (uint32_t)16000;

    uac_host_dev_info_t info = {};
    if (uac_host_get_device_info(handle, &info) == ESP_OK)
    {
        ESP_LOGI(TAG_USBAC, "UAC dev: %04x:%04x addr=%u if=%u alts=%u type=%s",
                 (unsigned)info.VID, (unsigned)info.PID, (unsigned)info.addr,
                 (unsigned)info.iface_num, (unsigned)info.iface_alt_num,
                 info.type == UAC_STREAM_RX ? "RX(Mic)" : (info.type == UAC_STREAM_TX ? "TX(Spk)" : "?"));

        // 注意：很多 UAC1.0 设备的有效流在 alt=1，alt=0 仅为空占位。
        // 优先尝试 alt=1..max（包含上界），避免对 alt=0 的无效查询产生错误日志。
        uint8_t max_alt = info.iface_alt_num; // 某些实现里更像“最大 alt 号”而非“数量”
        bool printed_any = false;
        for (uint8_t alt = 1; alt <= max_alt; ++alt)
        {
            uac_host_dev_alt_param_t ap = {};
            if (uac_host_get_device_alt_param(handle, alt, &ap) == ESP_OK)
            {
                printed_any = true;
                if (ap.sample_freq_type == 0)
                {
                    ESP_LOGI(TAG_USBAC, "  alt=%u: fmt=%u ch=%u bits=%u freq=cont[%u..%u]",
                             (unsigned)alt, (unsigned)ap.format, (unsigned)ap.channels,
                             (unsigned)ap.bit_resolution, (unsigned)ap.sample_freq_lower, (unsigned)ap.sample_freq_upper);
                }
                else
                {
                    // 离散采样率列表
                    char buf[128];
                    size_t off = 0;
                    off += snprintf(buf + off, sizeof(buf) - off, "[");
                    for (int i = 0; i < ap.sample_freq_type && i < (int)UAC_FREQ_NUM_MAX; ++i)
                    {
                        off += snprintf(buf + off, sizeof(buf) - off, "%s%u",
                                        (i == 0 ? "" : ","), (unsigned)ap.sample_freq[i]);
                        if (off >= sizeof(buf))
                            break;
                    }
                    if (off < sizeof(buf))
                        snprintf(buf + off, sizeof(buf) - off, "]");
                    ESP_LOGI(TAG_USBAC, "  alt=%u: fmt=%u ch=%u bits=%u freq=%s",
                             (unsigned)alt, (unsigned)ap.format, (unsigned)ap.channels,
                             (unsigned)ap.bit_resolution, buf);
                }
            }
        }
        // 根据枚举结果，挑选与我们需求最贴近的一个配置：
        // 评分策略（分数越低越好）：
        //  +0: 采样率 == 目标采样率 target_fs
        //  +1: 简单有理关系（2:1、3:1、1:2、1:3）
        //  +3: 其他整比
        //  +4: 非整比或奇异值
        //  额外加分项：
        //  +1: 需要通道下混（ap.channels != desired_out_ch）
        //  +2: 位宽不是 16bit
        if (!have_cfg)
        {
            uint32_t best_score = 0xFFFFFFFFu;
            uac_host_stream_config_t best = {};
            auto score_freq = [&](uint32_t f) -> uint32_t
            {
                // ADF 可处理任意比率，仍优先 exact/2/3，其次其它整比，最后非整比
                if (f == 0 || target_fs == 0)
                    return 3;
                if (f == target_fs)
                    return 0;
                if ((f % target_fs) == 0)
                {
                    uint32_t r = f / target_fs;
                    if (r == 2 || r == 3)
                        return 1;
                    return 2;
                }
                if ((target_fs % f) == 0)
                {
                    uint32_t r = target_fs / f;
                    if (r == 2 || r == 3)
                        return 1;
                    return 2;
                }
                return 3; // 非整比略次，但可接受
            };
            auto consider = [&](const uac_host_dev_alt_param_t &ap, uint32_t f)
            {
                uint32_t s = score_freq(f);
                if (ap.channels != desired_out_ch)
                    s += 1;
                if (ap.bit_resolution != 16)
                    s += 2;
                if (s < best_score)
                {
                    best_score = s;
                    best.channels = ap.channels;
                    best.bit_resolution = ap.bit_resolution;
                    best.sample_freq = f;
                    best.flags = 0;
                }
            };
            for (uint8_t alt = 1; alt <= max_alt; ++alt)
            {
                uac_host_dev_alt_param_t ap = {};
                if (uac_host_get_device_alt_param(handle, alt, &ap) != ESP_OK)
                    continue;
                if (ap.format != 1)
                    continue; // 仅 PCM
                if (ap.sample_freq_type == 0)
                {
                    // 连续范围：优先考虑 target_fs 及其 2x、3x、1/2、1/3（若落在范围内）
                    const uint32_t cand[] = {target_fs,
                                             target_fs * 2,
                                             target_fs * 3,
                                             target_fs / 2,
                                             target_fs / 3};
                    for (uint32_t f : cand)
                    {
                        if (f >= ap.sample_freq_lower && f <= ap.sample_freq_upper && f >= 8000)
                        {
                            consider(ap, f);
                        }
                    }
                    // 兜底：下界
                    consider(ap, ap.sample_freq_lower);
                }
                else
                {
                    // 离散：挑选与 target_fs 分数最小的一个（优先 exact/simple ratio）
                    uint32_t local_best = 0xFFFFFFFFu;
                    uint32_t chosen_f = 0;
                    for (int i = 0; i < ap.sample_freq_type && i < (int)UAC_FREQ_NUM_MAX; ++i)
                    {
                        uint32_t f = ap.sample_freq[i];
                        uint32_t sf = score_freq(f);
                        if (sf < local_best)
                        {
                            local_best = sf;
                            chosen_f = f;
                        }
                        if (sf == 0) // perfect match
                            break;
                    }
                    if (chosen_f)
                        consider(ap, chosen_f);
                }
            }
            if (best_score != 0xFFFFFFFFu)
            {
                chosen_cfg = best;
                have_cfg = true;
                ESP_LOGI(TAG_USBAC, "Selected cfg via enum (scored): ch=%u bits=%u freq=%u score=%u (target=%uHz/%uch)",
                         (unsigned)best.channels, (unsigned)best.bit_resolution, (unsigned)best.sample_freq, (unsigned)best_score,
                         (unsigned)target_fs, (unsigned)desired_out_ch);
            }
        }

        // 如果没有任何 alt 被打印，且 max_alt==0，回退尝试 alt=0（兼容仅有 alt0 的设备）
        if (!printed_any && max_alt == 0)
        {
            uac_host_dev_alt_param_t ap = {};
            if (uac_host_get_device_alt_param(handle, 0, &ap) == ESP_OK)
            {
                if (ap.sample_freq_type == 0)
                {
                    ESP_LOGI(TAG_USBAC, "  alt=0: fmt=%u ch=%u bits=%u freq=cont[%u..%u]",
                             (unsigned)ap.format, (unsigned)ap.channels,
                             (unsigned)ap.bit_resolution, (unsigned)ap.sample_freq_lower, (unsigned)ap.sample_freq_upper);
                }
                else
                {
                    char buf[128];
                    size_t off = 0;
                    off += snprintf(buf + off, sizeof(buf) - off, "[");
                    for (int i = 0; i < ap.sample_freq_type && i < (int)UAC_FREQ_NUM_MAX; ++i)
                    {
                        off += snprintf(buf + off, sizeof(buf) - off, "%s%u",
                                        (i == 0 ? "" : ","), (unsigned)ap.sample_freq[i]);
                        if (off >= sizeof(buf))
                            break;
                    }
                    if (off < sizeof(buf))
                        snprintf(buf + off, sizeof(buf) - off, "]");
                    ESP_LOGI(TAG_USBAC, "  alt=0: fmt=%u ch=%u bits=%u freq=%s",
                             (unsigned)ap.format, (unsigned)ap.channels,
                             (unsigned)ap.bit_resolution, buf);
                }

                // 仅在还未选到配置时，考虑 alt=0 的可能（极少数设备）
                if (!have_cfg && ap.format == 1)
                {
                    uint32_t picked_freq = 0;
                    auto score_freq = [&](uint32_t f) -> uint32_t
                    {
                        if (f == 0 || target_fs == 0)
                            return 3;
                        if (f == target_fs)
                            return 0;
                        if ((f % target_fs) == 0)
                        {
                            uint32_t r = f / target_fs;
                            if (r == 2 || r == 3)
                                return 1;
                            return 2;
                        }
                        if ((target_fs % f) == 0)
                        {
                            uint32_t r = target_fs / f;
                            if (r == 2 || r == 3)
                                return 1;
                            return 2;
                        }
                        return 3;
                    };
                    if (ap.sample_freq_type == 0)
                    {
                        // 连续范围：优先 target_fs 及其 2x、3x、1/2、1/3；否则取下界
                        const uint32_t cand[] = {target_fs,
                                                 target_fs * 2,
                                                 target_fs * 3,
                                                 target_fs / 2,
                                                 target_fs / 3};
                        for (uint32_t f : cand)
                        {
                            if (f >= ap.sample_freq_lower && f <= ap.sample_freq_upper && f >= 8000)
                            {
                                picked_freq = f;
                                break;
                            }
                        }
                        if (!picked_freq)
                            picked_freq = ap.sample_freq_lower;
                    }
                    else if (ap.sample_freq_type > 0)
                    {
                        // 离散：选择与 target_fs 分数最优者，优先 exact
                        uint32_t best_s = 0xFFFFFFFFu;
                        uint32_t best_f = 0;
                        for (int i = 0; i < ap.sample_freq_type && i < (int)UAC_FREQ_NUM_MAX; ++i)
                        {
                            uint32_t f = ap.sample_freq[i];
                            uint32_t s = score_freq(f);
                            if (s < best_s)
                            {
                                best_s = s;
                                best_f = f;
                            }
                            if (s == 0)
                            {
                                best_f = f;
                                break;
                            }
                        }
                        picked_freq = best_f ? best_f : ap.sample_freq[0];
                    }
                    if (picked_freq)
                    {
                        chosen_cfg.channels = ap.channels;
                        chosen_cfg.bit_resolution = ap.bit_resolution;
                        chosen_cfg.sample_freq = picked_freq;
                        chosen_cfg.flags = 0;
                        have_cfg = true;
                        ESP_LOGI(TAG_USBAC, "Selected cfg via enum: alt=0 fmt=PCM ch=%u bits=%u freq=%u (target=%uHz/%uch)",
                                 (unsigned)ap.channels, (unsigned)ap.bit_resolution, (unsigned)picked_freq,
                                 (unsigned)target_fs, (unsigned)desired_out_ch);
                    }
                }
            }
        }
    }

    // 在启动之前，根据所选配置调整回调缓冲尺寸（尽量维持 3~5ms 数据量）
    if (have_cfg)
    {
        const uint32_t bytes_per_sec = (uint32_t)chosen_cfg.sample_freq * (uint32_t)chosen_cfg.channels * (uint32_t)(chosen_cfg.bit_resolution / 8);
        uint32_t bytes_per_ms = bytes_per_sec / 1000u;
        if (bytes_per_ms == 0)
            bytes_per_ms = 64; // 兜底
        const uint32_t target_ms = 4;
        uint32_t rx_size = bytes_per_ms * target_ms;
        if (rx_size < 512)
            rx_size = 512;
        if (rx_size > 4096)
            rx_size = 4096;
        if (self->uac_rx_buf_size_ != rx_size)
        {
            if (self->uac_rx_buf_)
            {
                free(self->uac_rx_buf_);
                self->uac_rx_buf_ = nullptr;
                self->uac_rx_buf_size_ = 0;
            }
            // 使用统一的健壮分配助手（单位=字节，元素类型为 uint8_t）
            size_t want_elems = rx_size; // bytes
            size_t min_elems = 256;      // 不低于 256B
            self->uac_rx_buf_ = alloc_with_fallback<uint8_t>(want_elems, min_elems, "UAC RX buffer");
            self->uac_rx_buf_size_ = self->uac_rx_buf_ ? (uint32_t)want_elems : 0;
        }
        const uint32_t bytes_per_frame = (uint32_t)(chosen_cfg.bit_resolution / 8) * (uint32_t)chosen_cfg.channels;
        uint32_t max_in_frames = self->uac_rx_buf_size_ / (bytes_per_frame ? bytes_per_frame : 1);
        if (max_in_frames == 0)
            max_in_frames = self->uac_rx_buf_size_ / 2;
        // 转换/重采样缓冲需求：先按单声道中间态，再按目标采样率与目标通道计算输出容量
        const uint8_t out_ch_tgt = desired_out_ch;
        const uint32_t in_fs = chosen_cfg.sample_freq;
        const uint32_t out_fs = target_fs;
        uint32_t conv_need = max_in_frames; // 中间：单声道 Fs_in
        // 估算输出帧数：ceil(max_in_frames * out_fs / in_fs) + 小裕度
        uint32_t resamp_frames = (in_fs > 0) ? (uint32_t)((((uint64_t)max_in_frames * (uint64_t)out_fs) + (in_fs - 1)) / in_fs) : max_in_frames;
        resamp_frames += 16;
        uint32_t resamp_need = resamp_frames * (uint32_t)out_ch_tgt;
        if (self->uac_conv_buf_len_ < conv_need)
        {
            if (self->uac_conv_buf_)
            {
                free(self->uac_conv_buf_);
                self->uac_conv_buf_ = nullptr;
                self->uac_conv_buf_len_ = 0;
            }
            size_t want_samples = conv_need;
            size_t min_samples = 32; // 至少 32 个样本
            self->uac_conv_buf_ = alloc_with_fallback<int16_t>(want_samples, min_samples, "UAC convert buffer");
            self->uac_conv_buf_len_ = self->uac_conv_buf_ ? want_samples : 0;
        }
        if (self->uac_resamp_buf_len_ < resamp_need)
        {
            if (self->uac_resamp_buf_)
            {
                free(self->uac_resamp_buf_);
                self->uac_resamp_buf_ = nullptr;
                self->uac_resamp_buf_len_ = 0;
            }
            size_t want_samples2 = resamp_need;
            size_t min_samples2 = 64; // 重采样输出适当更大一点的下限
            self->uac_resamp_buf_ = alloc_with_fallback<int16_t>(want_samples2, min_samples2, "UAC resample buffer");
            self->uac_resamp_buf_len_ = self->uac_resamp_buf_ ? want_samples2 : 0;
        }
    }

    // 基于所选配置启动，不再盲目尝试
    bool started = false;
    if (have_cfg)
    {
        const int max_retries = 5;
        for (int i = 0; i < max_retries; ++i)
        {
            err = uac_host_device_start(handle, &chosen_cfg);
            if (err == ESP_OK)
            {
                started = true;
                break;
            }
            if (err == ESP_ERR_NOT_FINISHED || err == ESP_ERR_INVALID_STATE || err == ESP_ERR_TIMEOUT)
            {
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
            ESP_LOGW(TAG_USBAC, "start via enum try#%d fail: %s", i + 1, esp_err_to_name(err));
            break;
        }
    }

    // 如未选到可用配置或启动失败，记录错误并退出

    if (!started)
    {
        ESP_LOGE(TAG_USBAC, "UAC RX stream start failed after retries");
        uac_host_device_close(handle);
        if (self)
        {
            self->uac_mic_dev_ = nullptr;
            self->uac_open_in_progress_.store(false, std::memory_order_release);
        }
        vTaskDelete(NULL);
        return;
    }

    if (self)
    {
        self->uac_mic_dev_ = handle;
        self->usb_in_bit_resolution_ = chosen_cfg.bit_resolution;
        self->usb_in_channels_ = chosen_cfg.channels;
        self->usb_in_sample_rate_ = chosen_cfg.sample_freq;
        self->out_channels_target_ = desired_out_ch;
        self->out_sample_rate_target_ = target_fs;
        // 配置 ADF 重采样器（mic: downmix 后单声道；ref: 从播放Fs到目标Fs）
        (void)self->mic_resampler_.Configure(self->usb_in_sample_rate_, 1, self->out_sample_rate_target_, 1);
        (void)self->ref_resampler_.Configure((uint32_t)self->output_sample_rate(), 1, self->out_sample_rate_target_, 1);
        // 我们在回调里将多通道/24bit 转为 目标采样率/16bit/目标通道数 提供给上层
        ESP_LOGI(TAG_USBAC, "UAC RX stream started: %u Hz, %ubit, ch=%u (presented as %uHz/%uch to app)",
                 (unsigned)chosen_cfg.sample_freq, (unsigned)chosen_cfg.bit_resolution, (unsigned)chosen_cfg.channels,
                 (unsigned)target_fs, (unsigned)desired_out_ch);
        self->uac_open_in_progress_.store(false, std::memory_order_release);
    }
    vTaskDelete(NULL);
}

// ========= UsbAudioCodec 实现 =========

UsbAudioCodec::UsbAudioCodec(std::unique_ptr<AudioCodec> backend,
                             bool input_reference,
                             size_t mic_rb_bytes)
    : backend_(std::move(backend)), mic_rb_bytes_(mic_rb_bytes)
{
    // 同步基础属性到包装类（用于上层读取 inline getter）
    input_reference_ = input_reference;
    if (backend_)
    {
        input_sample_rate_ = backend_->input_sample_rate();
        output_sample_rate_ = backend_->output_sample_rate();
        input_channels_ = backend_->input_channels();
        output_channels_ = backend_->output_channels();
        duplex_ = backend_->duplex();
        output_volume_ = backend_->output_volume();
    }

    mic_rb_ = xRingbufferCreate(mic_rb_bytes_, RINGBUF_TYPE_BYTEBUF);
    if (!mic_rb_)
    {
        ESP_LOGE(TAG_USBAC, "Create mic ringbuffer failed: %u bytes", (unsigned)mic_rb_bytes_);
    }
    // 参考环形缓冲，大小与 mic_rb 相同（可按需调整）
    ref_rb_bytes_ = mic_rb_bytes_;
    ref_rb_ = xRingbufferCreate(ref_rb_bytes_, RINGBUF_TYPE_BYTEBUF);
    if (!ref_rb_)
    {
        ESP_LOGE(TAG_USBAC, "Create ref ringbuffer failed: %u bytes", (unsigned)ref_rb_bytes_);
    }
}

UsbAudioCodec::~UsbAudioCodec()
{
    if (uac_mic_dev_)
    {
        uac_host_device_close(reinterpret_cast<uac_host_device_handle_t>(uac_mic_dev_));
        uac_mic_dev_ = nullptr;
    }
    if (uac_host_installed_)
    {
        uac_host_uninstall();
        uac_host_installed_ = false;
    }
    // 不在此处强制卸载 usb_host，以免影响其他客户端

    if (mic_rb_)
    {
        vRingbufferDelete(mic_rb_);
        mic_rb_ = nullptr;
    }
    if (ref_rb_)
    {
        vRingbufferDelete(ref_rb_);
        ref_rb_ = nullptr;
    }
    if (uac_rx_buf_)
    {
        free(uac_rx_buf_);
        uac_rx_buf_ = nullptr;
        uac_rx_buf_size_ = 0;
    }
    if (uac_conv_buf_)
    {
        free(uac_conv_buf_);
        uac_conv_buf_ = nullptr;
        uac_conv_buf_len_ = 0;
    }
    if (uac_resamp_buf_)
    {
        free(uac_resamp_buf_);
        uac_resamp_buf_ = nullptr;
        uac_resamp_buf_len_ = 0;
    }
}

void UsbAudioCodec::Start()
{
    if (backend_)
    {
        backend_->Start();
    }
    AudioCodec::Start();
}

void UsbAudioCodec::EnableInput(bool enable)
{
    if (enable == input_enabled_)
    {
        return;
    }

    if (!usb_mic_enabled_)
    {
        usb_mic_enabled_ = true;
        InitializeUsbUac();
    }

    if (backend_)
    {
        backend_->EnableInput(enable);
    }
    input_enabled_ = enable;
}

void UsbAudioCodec::EnableOutput(bool enable)
{
    if (backend_)
    {
        backend_->EnableOutput(enable);
    }
    output_enabled_ = enable;
}

void UsbAudioCodec::SetOutputVolume(int volume)
{
    if (backend_)
    {
        backend_->SetOutputVolume(volume);
    }
    // AudioCodec::SetOutputVolume(volume);
    output_volume_ = volume;
}

void UsbAudioCodec::OutputData(std::vector<int16_t> &data)
{
    // 先进行实际播放（委托后端）
    backend_->OutputData(data);
    Write(data.data(), data.size());
}

bool UsbAudioCodec::InputData(std::vector<int16_t> &data)
{
    // 当 USB MIC 未启用、未连接（句柄为空）或环形缓冲不存在时，退化为后台code的读取
    if (!usb_mic_enabled_ || !mic_rb_ || uac_mic_dev_ == nullptr)
    {
        if (!backend_)
            return false;
        return backend_->InputData(data);
    }

    int sample = Read(data.data(), data.size());
    if (sample > 0)
    {
        return true;
    }

    return false;
}

int UsbAudioCodec::Read(int16_t *dest, int samples)
{
    if (!dest || samples <= 0)
        return 0;

    const size_t want_bytes = samples * sizeof(int16_t);
    const TickType_t total_timeout_ticks = pdMS_TO_TICKS(1000);
    const TickType_t start_tick = xTaskGetTickCount();
    size_t copied = 0;

    while (copied < want_bytes)
    {
        TickType_t now = xTaskGetTickCount();
        TickType_t elapsed = now - start_tick;
        if (elapsed >= total_timeout_ticks)
            break;
        TickType_t remain = total_timeout_ticks - elapsed;

        size_t chunk = 0;
        uint8_t *p = (uint8_t *)xRingbufferReceiveUpTo(mic_rb_, &chunk, remain, want_bytes - copied); // 阻塞调用，让出CPU时间
        if (!p || chunk == 0)
            continue;
        memcpy(((uint8_t *)dest) + copied, p, chunk);
        copied += chunk;
        vRingbufferReturnItem(mic_rb_, p);
    }

    if (copied < want_bytes)
    {
        memset(((uint8_t *)dest) + copied, 0, want_bytes - copied);
    }

    return samples;
}

int UsbAudioCodec::Write(const int16_t *data, int samples)
{
    if (!data || samples <= 0)
        return 0;

    int written = samples;
    // 若 USB MIC 路径已启用且设备已连接，且上层期望 2 通道输入，则抓取播放PCM作为参考路径（目标Fs=父类input_sample_rate）
    if (usb_mic_enabled_ && uac_mic_dev_ != nullptr && input_channels() == 2 && data && samples > 0)
    {
        // 根据配置的 ADF/回退重采样器转换到目标 Fs 后喂入参考环形缓冲
        // 批处理以避免大栈：每次最多 256 输出样本
        const int16_t *p = data;
        int remain = samples;
        int16_t tmp[256];
        while (remain > 0)
        {
            int chunk_in = remain;
            if (chunk_in > 256)
                chunk_in = 256; // 输入分块
            int produced = ref_resampler_.Process(p, chunk_in, tmp, 256);
            if (produced > 0)
            {
                FeedReference(tmp, (size_t)produced);
            }
            p += chunk_in;
            remain -= chunk_in;
        }
    }

    return written;
}

bool UsbAudioCodec::InitializeUsbUac()
{
    if (!usb_host_installed_)
    {
        const usb_host_config_t host_cfg = {.skip_phy_setup = false, .intr_flags = ESP_INTR_FLAG_LEVEL1};
        esp_err_t e = usb_host_install(&host_cfg);
        if (e != ESP_OK)
        {
            ESP_LOGE(TAG_USBAC, "usb_host_install failed: %s", esp_err_to_name(e));
            return false;
        }
        usb_host_installed_ = true;
        if (!s_usb_host_lib_task)
        {
            xTaskCreatePinnedToCore(UsbHostLibDaemonTask, "usb_hostd", 4096, nullptr, 4, &s_usb_host_lib_task, 0);
        }
    }

    if (!uac_host_installed_)
    {
        uac_host_driver_config_t uac_cfg = {};
        uac_cfg.create_background_task = true;
        uac_cfg.task_priority = 4;
        uac_cfg.stack_size = 8192; // 提高栈空间，配合堆缓冲更稳妥
        uac_cfg.core_id = 0;
        uac_cfg.callback_arg = this;
        uac_cfg.callback = [](uint8_t addr, uint8_t iface_num, const uac_host_driver_event_t event, void *arg)
        {
            auto self = static_cast<UsbAudioCodec *>(arg);
            ESP_LOGI(TAG_USBAC, "UAC host driver event: addr=%u iface=%u event=%d", addr, iface_num, (int)event);
            if (event == UAC_HOST_DRIVER_EVENT_RX_CONNECTED)
            {
                if (self->uac_mic_dev_ == nullptr)
                {
                    bool expected = false;
                    if (self->uac_open_in_progress_.compare_exchange_strong(expected, true, std::memory_order_acq_rel))
                    {
                        auto *args = new UsbAudioCodec::UacOpenArgs{self, addr, iface_num};
                        xTaskCreatePinnedToCore(UsbAudioCodec::UacOpenStartTask, "uac_open_start", 4096, args, 4, NULL, 0);
                    }
                    // else: 已有打开任务在进行，忽略本次连接事件
                }
            }
        };

        esp_err_t err = uac_host_install(&uac_cfg);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG_USBAC, "uac_host_install failed: %s", esp_err_to_name(err));
            return false;
        }
        uac_host_installed_ = true;
    }

    return true;
}

void UsbAudioCodec::FeedUsbMic(const void *data, size_t bytes)
{
    if (!usb_mic_enabled_ || !mic_rb_ || !data || bytes == 0)
        return;
    size_t space = xRingbufferGetCurFreeSize(mic_rb_);
    if (space < bytes)
    {
        size_t need_free = bytes - space;
        while (need_free > 0)
        {
            size_t item_size = 0;
            uint8_t *old = (uint8_t *)xRingbufferReceiveUpTo(mic_rb_, &item_size, 0, need_free);
            if (!old || item_size == 0)
                break;
            vRingbufferReturnItem(mic_rb_, old);
            if (item_size >= need_free)
                need_free = 0;
            else
                need_free -= item_size;
        }
    }
    BaseType_t ok = xRingbufferSend(mic_rb_, data, bytes, 0);
    if (!ok)
    {
        size_t item_size = 0;
        uint8_t *old = (uint8_t *)xRingbufferReceiveUpTo(mic_rb_, &item_size, 0, mic_rb_bytes_);
        if (old)
            vRingbufferReturnItem(mic_rb_, old);
        (void)xRingbufferSend(mic_rb_, data, bytes, 0);
    }
}

void UsbAudioCodec::FeedReference(const int16_t *data, size_t samples)
{
    if (!data || samples == 0 || !ref_rb_)
        return;
    const size_t bytes = samples * sizeof(int16_t);
    size_t space = xRingbufferGetCurFreeSize(ref_rb_);
    if (space < bytes)
    {
        size_t need_free = bytes - space;
        while (need_free > 0)
        {
            size_t item_size = 0;
            uint8_t *old = (uint8_t *)xRingbufferReceiveUpTo(ref_rb_, &item_size, 0, need_free);
            if (!old || item_size == 0)
                break;
            vRingbufferReturnItem(ref_rb_, old);
            if (item_size >= need_free)
                need_free = 0;
            else
                need_free -= item_size;
        }
    }
    (void)xRingbufferSend(ref_rb_, (const void *)data, bytes, 0);
}
