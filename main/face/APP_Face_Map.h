#ifndef __APP_FACE_MAP_H__
#define __APP_FACE_MAP_H__

#include <stdint.h>
#include <vector>
#include <memory>
#include <mutex>
#include <atomic>
#include <freertos/queue.h>
#include <freertos/task.h>

typedef enum
{
    MAP_MODEL_SPEAK = 0,
    MAP_MODEL_WHISTLE = 1,
    MAP_MODEL_MUSIC = 2
} MapModle_e;

class FaceMap
{
public:
    // 计算分贝值：PCM->DB
    // 单例模式
    static FaceMap &getInstance();
    void init();
    // 推送一帧 PCM，采用对象池 + move 方式，避免大块复制；调用后pcm内容被转移
    bool pushPCM(std::vector<int16_t> &&pcm);

    // （可选）直接设置采样区间毫秒（需在 init 前调用）
    void setIntervalMs(uint16_t ms) { interval_ms_ = ms; }

    // 设置/获取映射模式（原子读写，避免跨任务竞争）
    void setMapMode(MapModle_e mode) { mode_.store(mode, std::memory_order_relaxed); }
    MapModle_e getMapMode() const { return mode_.load(std::memory_order_relaxed); }

    // 计算一次 dB（内部也会用到）。传入平方和与样本数。
    float computeDB(int64_t square_sum, uint32_t sample_cnt) const;

    uint32_t shape_a = 0;
    uint32_t shape_o = 0;
    uint32_t shape_e = 0;
    uint32_t shape_i = 0;
    uint32_t shape_u = 0;
    uint32_t shape_v = 0;
    uint32_t shape_off = 0;

private:
    FaceMap();                                    // 私有构造函数
    FaceMap(const FaceMap &) = delete;            // 禁止拷贝构造
    FaceMap &operator=(const FaceMap &) = delete; // 禁止赋值运算符
    ~FaceMap();                                   // 析构

    // FreeRTOS 任务函数
    static void taskTrampoline(void *arg);
    void taskLoop();

    // 取出 / 续用当前 PCM 缓冲，支持跨区间剩余样本
    bool fetchNextPCM();
    void mapDBToMouth(float db);
    void resetAccum(bool close_mouth);

    // RingbufHandle_t pcm_buffer = nullptr; // 环形缓冲区（存放 PoolEntry* 指针）
    QueueHandle_t pcm_queue_ = nullptr;  // 指针队列（存放 PoolEntry*）
    TaskHandle_t task_handle_ = nullptr; // 处理任务

    // 配置
    uint16_t interval_ms_ = 100;                   // 区间长度（毫秒）
    static constexpr uint32_t kSampleRate = 24000; // 采样率（与 I2S 输出保持一致）

    // 运行态
    std::atomic<MapModle_e> mode_{MAP_MODEL_MUSIC}; // 当前模式(原子)
    std::vector<int16_t> *cur_pcm_ = nullptr;       // 当前使用的 PCM（指向池中 data）
    struct PoolEntry
    {
        std::vector<int16_t> data;
        bool in_use = false;
    };
    static constexpr size_t kPoolSize = 16; // 可调；限制最大累计帧
    PoolEntry pool_[kPoolSize];
    PoolEntry *cur_entry_ = nullptr; // 当前帧对应的池条目
    // 统计
    uint32_t stat_pushed_ = 0;
    uint32_t stat_dropped_ = 0;
    TickType_t last_stat_tick_ = 0;
    size_t cur_index_ = 0;        // 当前 PCM 已消费到的下标
    int64_t acc_square_sum_ = 0;  // 当前区间累计平方和
    uint32_t acc_sample_cnt_ = 0; // 当前区间累计样本数

    TickType_t last_fetch_tick_ = 0;                                    // 最近成功获取数据的 tick
    static constexpr TickType_t kIdleTimeoutTicks = pdMS_TO_TICKS(500); // 500ms 超时

    // 环形缓冲区容量（可调）: 可存 30 个 shared_ptr
    static constexpr size_t kRingPtrSlots = kPoolSize; // 环形指针槽位与池大小一致

    // 互斥锁：保护对象池 pool_ 的占用/释放与数据写入，以及统计计数器
    mutable std::mutex mtx_;
};

#endif /* __APP_FACE_MAP_H__ */