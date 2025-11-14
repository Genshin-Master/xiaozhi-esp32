#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <memory>
#include <new>
#include <cmath>
#include "APP_Face_Emo.h"
#include "esp_log.h"

#include "APP_Face_Map.h"

#define TAG "APP_Face_Map"

static void statistics_report(FaceMap &face_map, Mouse_Shape_e shape)
{
    switch (shape)
    {
    case MOUSE_STATE_A:
        face_map.shape_a++;
        break;
    case MOUSE_STATE_O:
        face_map.shape_o++;
        break;
    case MOUSE_STATE_E:
        face_map.shape_e++;
        break;
    case MOUSE_STATE_I:
        face_map.shape_i++;
        break;
    case MOUSE_STATE_U:
        face_map.shape_u++;
        break;
    case MOUSE_STATE_V:
        face_map.shape_v++;
        break;
    case MOUSE_STATE_OFF:
        face_map.shape_off++;
        break;
    default:
        ESP_LOGI(TAG, "Unknown shape for statistics");
        break;
    }
}

static void print_statistics(FaceMap &face_map)
{

    uint32_t total = face_map.shape_a + face_map.shape_o + face_map.shape_e +
                     face_map.shape_u + face_map.shape_v + face_map.shape_off;
    float off_ratio = (total > 0) ? (static_cast<float>(face_map.shape_off) / static_cast<float>(total)) * 100.0f : 0.0f;
    float a_ratio = (total > 0) ? (static_cast<float>(face_map.shape_a) / static_cast<float>(total)) * 100.0f : 0.0f;
    float o_ratio = (total > 0) ? (static_cast<float>(face_map.shape_o) / static_cast<float>(total)) * 100.0f : 0.0f;
    float e_ratio = (total > 0) ? (static_cast<float>(face_map.shape_e) / static_cast<float>(total)) * 100.0f : 0.0f;
    float i_ratio = (total > 0) ? (static_cast<float>(face_map.shape_i) / static_cast<float>(total)) * 100.0f : 0.0f;
    float u_ratio = (total > 0) ? (static_cast<float>(face_map.shape_u) / static_cast<float>(total)) * 100.0f : 0.0f;
    float v_ratio = (total > 0) ? (static_cast<float>(face_map.shape_v) / static_cast<float>(total)) * 100.0f : 0.0f;

    ESP_LOGI(TAG, "OFF Ratio: %.2f%%", off_ratio);
    ESP_LOGI(TAG, "Mouth Shape Statistics:");
    ESP_LOGI(TAG, "A: %lu", face_map.shape_a);
    ESP_LOGI(TAG, "O: %lu", face_map.shape_o);
    ESP_LOGI(TAG, "E: %lu", face_map.shape_e);
    ESP_LOGI(TAG, "I: %lu", face_map.shape_i);
    ESP_LOGI(TAG, "U: %lu", face_map.shape_u);
    ESP_LOGI(TAG, "V: %lu", face_map.shape_v);
    ESP_LOGI(TAG, "OFF: %lu", face_map.shape_off);

    ESP_LOGI(TAG, "Total: %lu", total);
    ESP_LOGI(TAG, "A Ratio: %.2f%%", a_ratio);
    ESP_LOGI(TAG, "O Ratio: %.2f%%", o_ratio);
    ESP_LOGI(TAG, "E Ratio: %.2f%%", e_ratio);
    ESP_LOGI(TAG, "I Ratio: %.2f%%", i_ratio);
    ESP_LOGI(TAG, "U Ratio: %.2f%%", u_ratio);
    ESP_LOGI(TAG, "V Ratio: %.2f%%", v_ratio);
    ESP_LOGI(TAG, "OFF Ratio: %.2f%%", off_ratio);

    face_map.shape_a = 0;
    face_map.shape_o = 0;
    face_map.shape_e = 0;
    face_map.shape_i = 0;
    face_map.shape_u = 0;
    face_map.shape_v = 0;
    face_map.shape_off = 0;
}

FaceMap &FaceMap::getInstance()
{
    static FaceMap instance;
    return instance;
}

FaceMap::FaceMap()
{
    pcm_queue_ = xQueueCreate(kPoolSize, sizeof(PoolEntry *));
    if (!pcm_queue_)
    {
        ESP_LOGE(TAG, "Create queue failed");
    }
    mode_ = MAP_MODEL_MUSIC;
}

FaceMap::~FaceMap()
{
    if (task_handle_)
    {
        vTaskDelete(task_handle_);
    }
    // 队列无需手工删除其中元素（池静态），不显式删除队列以避免在退出时任务仍访问
}

void FaceMap::init()
{
    if (!pcm_queue_)
        return;
    if (!task_handle_)
    {
        xTaskCreate(taskTrampoline, "FaceMapTask", 4096, this, 5, &task_handle_);
    }
    ESP_LOGI(TAG, "FaceMap initialized (interval=%ums)", interval_ms_);
}

bool FaceMap::pushPCM(std::vector<int16_t> &&pcm)
{
    if (!pcm_queue_)
        return false;

    // 找空闲池条目（策略：优先未使用的；如果全满，复用最旧一帧=丢弃最旧）
    PoolEntry *entry = nullptr;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        for (auto &e : pool_)
        {
            if (!e.in_use)
            {
                entry = &e;
                break;
            }
        }
        if (!entry)
        {
            // 队列取最旧（注意：队列并发安全，取指针后在锁内复用其内容）
            PoolEntry *old_entry = nullptr;
            if (xQueueReceive(pcm_queue_, &old_entry, 0) == pdTRUE && old_entry)
            {
                old_entry->data.clear();
                entry = old_entry;
                stat_dropped_++;
            }
            else
            {
                stat_dropped_++;
                return false;
            }
        }

        // 在锁内完成占用与数据写入，建立与消费者释放的一致性
        entry->in_use = true;
        entry->data = std::move(pcm); // 零拷贝转移
        stat_pushed_++;
    }

    // 队列发送可在锁外（队列自身线程安全）；若失败，需要回滚占用
    if (xQueueSend(pcm_queue_, &entry, 0) != pdTRUE)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        entry->in_use = false;
        return false;
    }
    if (task_handle_)
        xTaskNotifyGive(task_handle_);
    return true;
}

float FaceMap::computeDB(int64_t square_sum, uint32_t sample_cnt) const
{
    if (sample_cnt == 0)
        return -120.0f;
    // RMS = sqrt(square_sum / N)
    double mean = static_cast<double>(square_sum) / static_cast<double>(sample_cnt);
    double rms = sqrt(mean);
    if (rms <= 1.0)
        return -90.0f; // 静音下限
    // 归一化到满幅 32768
    double db = 20.0 * log10(rms / 32768.0);
    return static_cast<float>(db);
}

void FaceMap::taskTrampoline(void *arg)
{
    reinterpret_cast<FaceMap *>(arg)->taskLoop();
    vTaskDelete(nullptr);
}

void FaceMap::resetAccum(bool close_mouth)
{
    acc_square_sum_ = 0;
    acc_sample_cnt_ = 0;
    if (close_mouth)
    {
        FaceEmo::setMouthShape(MOUSE_STATE_OFF);
    }
}

void FaceMap::mapDBToMouth(float db)
{
    ESP_LOGD(TAG, "Computed dB: %.2f", db);
    // 简单分级（可调曲线 / 滤波）
    Mouse_Shape_e shape = MOUSE_STATE_OFF;
    switch (mode_)
    {
    case MAP_MODEL_SPEAK:
        if (db < -25)
            shape = MOUSE_STATE_OFF;
        else if (db < -22)
            shape = MOUSE_STATE_V;
        else if (db < -19)
            shape = MOUSE_STATE_U;
        else if (db < -16)
            shape = MOUSE_STATE_I;
        else if (db < -13)
            shape = MOUSE_STATE_E;
        else if (db < -10)
            shape = MOUSE_STATE_O;
        else
            shape = MOUSE_STATE_A;
        // statistics_report(*this, shape);
        break;
    case MAP_MODEL_WHISTLE:
        if (db < -30)
            shape = MOUSE_STATE_OFF;
        else if (db < -20)
            shape = MOUSE_STATE_WHISTLE_1;
        else if (db < -15)
            shape = MOUSE_STATE_WHISTLE_2;
        else if (db < -10)
            shape = MOUSE_STATE_WHISTLE_3;
        else
            shape = MOUSE_STATE_WHISTLE_4;
        break;
    case MAP_MODEL_MUSIC: // 音乐模式不做映射
        shape = MOUSE_STATE_OFF;

    default:
        break;
    }

    FaceEmo::setMouthShape(shape);
}

bool FaceMap::fetchNextPCM()
{
    if (cur_pcm_ && cur_index_ < cur_pcm_->size())
    {
        return true;
    }
    // 当前帧用完，释放使用标记
    if (cur_entry_)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        cur_entry_->in_use = false;
        cur_entry_ = nullptr;
    }
    cur_pcm_ = nullptr;
    cur_index_ = 0;
    PoolEntry *entry = nullptr;
    if (xQueueReceive(pcm_queue_, &entry, 0) == pdTRUE && entry && entry->in_use && !entry->data.empty())
    {
        cur_entry_ = entry;
        cur_pcm_ = &entry->data;
        last_fetch_tick_ = xTaskGetTickCount();
        return true;
    }
    return false;
}

void FaceMap::taskLoop()
{
    const uint32_t samples_per_interval = (kSampleRate * interval_ms_) / 1000U;
    last_fetch_tick_ = xTaskGetTickCount();

    for (;;)
    {
        // 尝试获取或续用当前 PCM
        if (!fetchNextPCM())
        {
            // 无数据：检查是否超时
            if ((xTaskGetTickCount() - last_fetch_tick_) > kIdleTimeoutTicks)
            {
                if (acc_sample_cnt_ > 0)
                {
                    ESP_LOGI(TAG, "Idle timeout, discard partial (%u samples)", static_cast<unsigned int>(acc_sample_cnt_));
                    // print_statistics(*this);
                    resetAccum(true); // 丢弃并闭嘴
                }
                else
                {
                    // 已经空闲且闭嘴，挂起等待通知或超时再检查
                }
            }
            // 阻塞等待通知或 50ms 周期检查（避免死等）
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
            continue;
        }

        // 统计打印
        TickType_t now = xTaskGetTickCount();
        if ((now - last_stat_tick_) > pdMS_TO_TICKS(10000))
        {
            UBaseType_t queued = uxQueueMessagesWaiting(pcm_queue_);
            uint32_t pushed = 0, dropped = 0;
            {
                std::lock_guard<std::mutex> lock(mtx_);
                pushed = stat_pushed_;
                dropped = stat_dropped_;
            }
            ESP_LOGD(TAG, "stat pushed=%u dropped=%u queued=%u inuse=%u", (unsigned)pushed, (unsigned)dropped, (unsigned)queued, (unsigned)(cur_entry_ ? 1 : 0));
            last_stat_tick_ = now;
        }
        // 有当前 PCM 可消费
        auto &vec = *cur_pcm_;
        size_t remain = vec.size() - cur_index_;
        size_t need = samples_per_interval - acc_sample_cnt_;
        size_t take = (remain < need) ? remain : need;

        // 累计平方和
        const int16_t *data = vec.data() + cur_index_;
        for (size_t i = 0; i < take; ++i)
        {
            int64_t v = data[i];
            acc_square_sum_ += v * v;
        }
        acc_sample_cnt_ += static_cast<uint32_t>(take);
        cur_index_ += take;

        if (acc_sample_cnt_ >= samples_per_interval)
        {
            float db = computeDB(acc_square_sum_, acc_sample_cnt_);
            mapDBToMouth(db);
            ESP_LOGD(TAG, "Interval done: samples=%u db=%.2f", static_cast<unsigned int>(acc_sample_cnt_), db);
            resetAccum(false); // 不闭嘴，等待下一段
        }
        // 若当前 PCM 用尽，下轮会自动抓取下一帧
    }
}