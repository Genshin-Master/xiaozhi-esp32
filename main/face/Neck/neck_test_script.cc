#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <errno.h>
#include <initializer_list>
#include <string>
#include <sys/stat.h>
#include <vector>
#include "neck_test_script.h"
#include "neck_pose_lut.h"
namespace
{
    constexpr const char *TAG = "NeckTestScript";
    constexpr const char *kProgressPath = "/sdcard/neck/pose_lut_progress.txt";
    constexpr INT_Neck_Control::Pose kHomePose{0.0f, 0.0f, 0.0f};

    struct ProgressSnapshot
    {
        size_t total_points = 0;
        size_t completed = 0;
        size_t newly_completed = 0;
        size_t skipped_existing = 0;
        size_t failures = 0;
        float last_pitch = 0.0f;
        float last_roll = 0.0f;
        std::string last_state;
    };

    bool EnsureDirectoryRecursive(const std::string &dir)
    {
        if (dir.empty() || dir == "/" || dir == ".")
        {
            return true;
        }

        struct stat st{};
        if (stat(dir.c_str(), &st) == 0)
        {
            return S_ISDIR(st.st_mode);
        }

        size_t slash = dir.find_last_of('/');
        if (slash != std::string::npos)
        {
            if (!EnsureDirectoryRecursive(dir.substr(0, slash)))
            {
                return false;
            }
        }

        return mkdir(dir.c_str(), 0775) == 0 || errno == EEXIST;
    }

    bool EnsureParentDirectory(const char *path)
    {
        std::string dir(path);
        size_t slash = dir.find_last_of('/');
        if (slash == std::string::npos)
        {
            return true;
        }

        dir.resize(slash);
        if (dir.empty())
        {
            return true;
        }

        return EnsureDirectoryRecursive(dir);
    }

    void WriteProgressFile(const ProgressSnapshot &snapshot)
    {
        if (!EnsureParentDirectory(kProgressPath))
        {
            ESP_LOGW(TAG, "[NeckCalib] Failed to create progress dir: %s", kProgressPath);
            return;
        }

        FILE *fp = fopen(kProgressPath, "w");
        if (!fp)
        {
            ESP_LOGW(TAG, "[NeckCalib] Failed to write progress file: %s", kProgressPath);
            return;
        }

        fprintf(fp, "total=%u\n", static_cast<unsigned>(snapshot.total_points));
        fprintf(fp, "completed=%u\n", static_cast<unsigned>(snapshot.completed));
        fprintf(fp, "newly_completed=%u\n", static_cast<unsigned>(snapshot.newly_completed));
        fprintf(fp, "skipped_existing=%u\n", static_cast<unsigned>(snapshot.skipped_existing));
        fprintf(fp, "failures=%u\n", static_cast<unsigned>(snapshot.failures));
        fprintf(fp, "last_pitch=%.2f\n", snapshot.last_pitch);
        fprintf(fp, "last_roll=%.2f\n", snapshot.last_roll);
        fprintf(fp, "last_state=%s\n", snapshot.last_state.c_str());
        fclose(fp);
    }

    /*
     * RunAxisHoldRoutine 是三个“单轴保持”脚本的通用骨架：
     * - 调用方只需要传入一个设置目标值的 lambda（例如固定 yaw、pitch 或 roll）。
     * - targets 列表里填入希望验证的角度，代码会依次保持每个目标 4 秒，并每 0.5 秒打印一次实测姿态。
     * - 该函数是一个无限循环，需要放在独立任务里运行；停止测试时请从上层任务中杀掉它。
     * 想要自定义保持时间或日志频率，直接修改下面几个 constexpr TickType_t 即可。
     */
    template <typename AxisSetter>
    void RunAxisHoldRoutine(INT_Neck_Control &neck_control,
                            const char *log_tag,
                            AxisSetter &&apply_target,
                            std::initializer_list<float> targets)
    {
        const TickType_t hold_duration = pdMS_TO_TICKS(4000);
        const TickType_t log_period = pdMS_TO_TICKS(500);
        const TickType_t sample_period = pdMS_TO_TICKS(500);

        auto hold_with_logging = [&](float desired_value)
        {
            apply_target(desired_value);
            TickType_t start_tick = xTaskGetTickCount();
            TickType_t next_log_tick = start_tick;

            while ((xTaskGetTickCount() - start_tick) < hold_duration)
            {
                TickType_t now = xTaskGetTickCount();
                if ((int32_t)(now - next_log_tick) >= 0)
                {
                    auto pose = neck_control.getCurrentPose();
                    ESP_LOGI(TAG, "%s target=%.2f -> yaw=%.2f pitch=%.2f roll=%.2f",
                             log_tag, desired_value,
                             pose.yaw_deg, pose.pitch_deg, pose.roll_deg);
                    next_log_tick = now + log_period;
                }

                vTaskDelay(sample_period);
            }
        };

        while (true)
        {
            for (float value : targets)
            {
                hold_with_logging(value);
            }
        }
    }

    struct NeckPoseSegment
    {
        const char *name;
        INT_Neck_Control::Pose target;
        float tolerance_deg;
        uint32_t stable_ms;
    };

    constexpr NeckPoseSegment kYawOnlyScript[] = {
        {"Yaw Home", {0.0f, 0.0f, 0.0f}, 1.5f, 300},
        {"Yaw +25", {25.0f, 0.0f, 0.0f}, 1.5f, 300},
        {"Yaw -25", {-25.0f, 0.0f, 0.0f}, 1.5f, 300},
        {"Yaw +10", {10.0f, 0.0f, 0.0f}, 1.5f, 300},
        {"Yaw -10", {-10.0f, 0.0f, 0.0f}, 1.5f, 300},
    };
    constexpr size_t kYawOnlyScriptCount = sizeof(kYawOnlyScript) / sizeof(kYawOnlyScript[0]);
}

void RunYawOnlyNeckTest(INT_Neck_Control &neck_control)
{
    neck_control.init();

    const TickType_t sample_period = pdMS_TO_TICKS(50);
    const TickType_t log_period = pdMS_TO_TICKS(250);

    bool script_initialized = false;
    size_t script_index = 0;
    TickType_t command_start_tick = 0;
    TickType_t stable_since_tick = 0;
    TickType_t next_log_tick = 0;

    auto start_segment = [&](size_t index, TickType_t start_ticks)
    {
        const auto &segment = kYawOnlyScript[index];
        neck_control.setTargetPose(segment.target);
        command_start_tick = start_ticks;
        stable_since_tick = 0;
        ESP_LOGI(TAG, "[NeckScript] Segment %u/%u: %s -> yaw=%.1f pitch=%.1f roll=%.1f",
                 static_cast<unsigned>(index + 1), static_cast<unsigned>(kYawOnlyScriptCount), segment.name,
                 segment.target.yaw_deg, segment.target.pitch_deg, segment.target.roll_deg);
    };

    while (true)
    {
        const TickType_t now_ticks = xTaskGetTickCount();

        if (neck_control.isReady())
        {
            if (!script_initialized)
            {
                script_initialized = true;
                script_index = 0;
                start_segment(script_index, now_ticks);
                next_log_tick = now_ticks;
            }
        }
        else
        {
            script_initialized = false;
        }

        auto pose = neck_control.getCurrentPose();
        if ((int32_t)(now_ticks - next_log_tick) >= 0)
        {
            ESP_LOGI(TAG, "Neck Pose Roll: %.2f, Pitch: %.2f, Yaw: %.2f",
                     pose.roll_deg, pose.pitch_deg, pose.yaw_deg);
            next_log_tick = now_ticks + log_period;
        }

        if (script_initialized)
        {
            const auto &segment = kYawOnlyScript[script_index];
            auto within = [&](float actual, float target)
            {
                return std::fabs(actual - target) <= segment.tolerance_deg;
            };

            bool in_band = within(pose.yaw_deg, segment.target.yaw_deg) &&
                           within(pose.pitch_deg, segment.target.pitch_deg) &&
                           within(pose.roll_deg, segment.target.roll_deg);

            if (in_band)
            {
                if (stable_since_tick == 0)
                {
                    stable_since_tick = now_ticks;
                }
                else if ((now_ticks - stable_since_tick) >= pdMS_TO_TICKS(segment.stable_ms))
                {
                    float settle_ms = static_cast<float>(now_ticks - command_start_tick) * portTICK_PERIOD_MS;
                    ESP_LOGI(TAG, "[NeckScript] Segment %s settled in %.1f ms", segment.name, settle_ms);
                    script_index = (script_index + 1) % kYawOnlyScriptCount;
                    start_segment(script_index, now_ticks);
                }
            }
            else
            {
                stable_since_tick = 0;
            }
        }

        vTaskDelay(sample_period);
    }
}

/*
 * RunYawOnlyNeckTestCuston：验证 yaw 单轴保持能力的最简单脚本。
 * 使用方法：
 *   1. 在 Application::Start 内把该函数放到一个专用 FreeRTOS 任务里调用（因为它会永远循环）。
 *   2. 串口/monitor 中观察 [YawHold] 日志，确认 yaw 能够在 +30°/-30° 处稳定住。
 * 自定义：更改 initializer_list 里的角度即可扩展更多测试点；若要延长保持时长，调整 RunAxisHoldRoutine 中的 hold_duration。
 */
void RunYawOnlyNeckTestCuston(INT_Neck_Control &neck_control)
{
    neck_control.init();

    RunAxisHoldRoutine(neck_control,
                       "[YawHold]",
                       [&](float yaw_target)
                       {
                           neck_control.setTargetPose({yaw_target, 0.0f, 0.0f});
                       },
                       {30.0f, -30.0f});
}

/*
 * RunNeckPoseScan：自动扫描 pitch/roll 极限的例程。
 * 使用方法：
 *   1. 同样放到独立任务中运行，它会先跑一轮 pitch 目标，再跑一轮 roll 目标。
 *   2. 通过 ESP_LOGI/W 输出可看到每个段的实时姿态与是否“settled”或“timeout”。
 * 自定义：修改 pitch_targets / roll_targets 数组即可定义扫描栅格，tolerance_deg、stable_ms 与 segment_timeout 用于调节“判定稳定/超时”的条件。
 */
void RunNeckPoseScan(INT_Neck_Control &neck_control)
{
    neck_control.init();

    // 扫描脚本会依次遍历 pitch/roll 的预设角度列表，观察极限点是否可达
    // 并通过日志输出“已稳定”或“超时”信息，方便人工确认机械结构和 PID 状态。
    constexpr TickType_t sample_period = pdMS_TO_TICKS(50);
    constexpr TickType_t log_period = pdMS_TO_TICKS(500);
    constexpr TickType_t stable_ms = 400;
    constexpr TickType_t segment_timeout = pdMS_TO_TICKS(6000);
    constexpr float tolerance_deg = 1.0f;

    const std::array<float, 9> pitch_targets = {-40.0f, -30.0f, -20.0f, -10.0f, 0.0f,
                                                10.0f, 20.0f, 30.0f, 40.0f};
    const std::array<float, 9> roll_targets = {-40.0f, -30.0f, -20.0f, -10.0f, 0.0f,
                                               10.0f, 20.0f, 30.0f, 40.0f};

    auto run_segment = [&](const char *label, const INT_Neck_Control::Pose &target)
    {
        ESP_LOGI(TAG, "[NeckScan] Segment %s -> yaw=%.1f pitch=%.1f roll=%.1f",
                 label, target.yaw_deg, target.pitch_deg, target.roll_deg);
        neck_control.setTargetPose(target);

        TickType_t start = xTaskGetTickCount();
        TickType_t stable_since = 0;
        TickType_t next_log_tick = start;
        bool settled = false;

        while ((xTaskGetTickCount() - start) < segment_timeout)
        {
            TickType_t now = xTaskGetTickCount();
            auto pose = neck_control.getCurrentPose();
            if ((int32_t)(now - next_log_tick) >= 0)
            {
                ESP_LOGI(TAG, "[NeckScan] Pose yaw=%.2f pitch=%.2f roll=%.2f",
                         pose.yaw_deg, pose.pitch_deg, pose.roll_deg);
                next_log_tick = now + log_period;
            }

            auto within = [&](float actual, float desired)
            {
                return std::fabs(actual - desired) <= tolerance_deg;
            };

            bool in_band = within(pose.yaw_deg, target.yaw_deg) &&
                           within(pose.pitch_deg, target.pitch_deg) &&
                           within(pose.roll_deg, target.roll_deg);

            if (in_band)
            {
                if (stable_since == 0)
                {
                    stable_since = now;
                }
                else if ((now - stable_since) >= pdMS_TO_TICKS(stable_ms))
                {
                    settled = true;
                    break;
                }
            }
            else
            {
                stable_since = 0;
            }

            vTaskDelay(sample_period);
        }

        auto pose = neck_control.getCurrentPose();
        if (settled)
        {
            ESP_LOGI(TAG, "[NeckScan] %s settled -> measured yaw=%.2f pitch=%.2f roll=%.2f",
                     label, pose.yaw_deg, pose.pitch_deg, pose.roll_deg);
        }
        else
        {
            ESP_LOGW(TAG, "[NeckScan] %s timeout -> measured yaw=%.2f pitch=%.2f roll=%.2f",
                     label, pose.yaw_deg, pose.pitch_deg, pose.roll_deg);
        }

        vTaskDelay(pdMS_TO_TICKS(300));
    };

    while (true)
    {
        ESP_LOGI(TAG, "[NeckScan] ==== Pitch sweep ====");
        for (float pitch_target : pitch_targets)
        {
            run_segment("Pitch", INT_Neck_Control::Pose{0.0f, pitch_target, 0.0f});
        }

        ESP_LOGI(TAG, "[NeckScan] ==== Roll sweep ====");
        for (float roll_target : roll_targets)
        {
            run_segment("Roll", INT_Neck_Control::Pose{0.0f, 0.0f, roll_target});
        }
    }
}

void RunNeckPoseCalibration(INT_Neck_Control &neck_control)
{
    neck_control.init();

    // 标定流程概述：
    // 1) 构造 pitch/roll 栅格，并尝试加载已有 LUT，支持断点续扫；
    // 2) 每次测点前后都回到 home 姿态，保证舵机不存在累积偏差；
    // 3) 在目标点保持稳定一段时间后读取 2/3 号舵机的指令脉冲，写入 LUT；
    // 4) 每个点都会写入进度文件与 LUT，本轮或下次重启都可以继续；
    // 5) 最终汇总成功/失败列表，便于人工复查。
    constexpr TickType_t sample_period = pdMS_TO_TICKS(50);
    constexpr TickType_t log_period = pdMS_TO_TICKS(500);
    constexpr TickType_t stable_duration = pdMS_TO_TICKS(2000);
    constexpr TickType_t segment_timeout = pdMS_TO_TICKS(8000);
    constexpr float tolerance_deg = 1.0f;
    constexpr char kLutPath[] = "/sdcard/neck/pose_lut.bin";
    constexpr TickType_t home_timeout = pdMS_TO_TICKS(10000);
    constexpr TickType_t home_stable = pdMS_TO_TICKS(800);
    constexpr float home_tolerance = 1.0f;

    NeckPoseLookupTable lut;
    NeckPoseLookupTable::GridAxis pitch_axis{-25, 2, 26};
    NeckPoseLookupTable::GridAxis roll_axis{-18, 2, 19};

    bool lut_loaded = (lut.loadFromFile(kLutPath) == ESP_OK);
    if (lut_loaded)
    {
        const auto &loaded_pitch = lut.pitchAxis();
        const auto &loaded_roll = lut.rollAxis();
        bool mismatch = loaded_pitch.min_deg != pitch_axis.min_deg ||
                        loaded_pitch.step_deg != pitch_axis.step_deg ||
                        loaded_pitch.count != pitch_axis.count ||
                        loaded_roll.min_deg != roll_axis.min_deg ||
                        loaded_roll.step_deg != roll_axis.step_deg ||
                        loaded_roll.count != roll_axis.count;
        if (mismatch)
        {
            ESP_LOGW(TAG, "[NeckCalib] Existing LUT grid mismatch, starting fresh");
            lut.configureGrid(pitch_axis, roll_axis);
            lut_loaded = false;
        }
    }
    else
    {
        lut.configureGrid(pitch_axis, roll_axis);
    }

    std::array<float, 26> pitch_targets{};
    for (size_t i = 0; i < pitch_targets.size(); ++i)
    {
        pitch_targets[i] = static_cast<float>(pitch_axis.min_deg + static_cast<int>(i) * static_cast<int>(pitch_axis.step_deg));
    }

    std::array<float, 19> roll_targets{};
    for (size_t i = 0; i < roll_targets.size(); ++i)
    {
        roll_targets[i] = static_cast<float>(roll_axis.min_deg + static_cast<int>(i) * static_cast<int>(roll_axis.step_deg));
    }

    struct CalibrationStats
    {
        size_t total_points = 0;
        size_t already_valid = 0;
        size_t newly_valid = 0;
        size_t skipped = 0;
        size_t failed = 0;
    } stats;

    stats.total_points = pitch_targets.size() * roll_targets.size();

    for (size_t ri = 0; ri < roll_targets.size(); ++ri)
    {
        for (size_t pi = 0; pi < pitch_targets.size(); ++pi)
        {
            if (auto *slot = lut.mutableEntry(pi, ri); slot && (slot->flags & 0x1))
            {
                ++stats.already_valid;
            }
        }
    }

    auto publish_progress = [&](float pitch, float roll, const char *state)
    {
        ProgressSnapshot snapshot{};
        snapshot.total_points = stats.total_points;
        snapshot.completed = stats.already_valid + stats.newly_valid;
        snapshot.newly_completed = stats.newly_valid;
        snapshot.skipped_existing = stats.skipped;
        snapshot.failures = stats.failed;
        snapshot.last_pitch = pitch;
        snapshot.last_roll = roll;
        snapshot.last_state = state;
        WriteProgressFile(snapshot);
    };

    publish_progress(0.0f, 0.0f, "init");

    auto move_to_home = [&](const char *label) -> bool
    {
        ESP_LOGI(TAG, "[NeckCalib] Homing: %s", label);
        neck_control.setTargetPose(kHomePose);
        TickType_t start_tick = xTaskGetTickCount();
        TickType_t stable_since = 0;
        TickType_t next_log_tick = start_tick;

        while ((xTaskGetTickCount() - start_tick) < home_timeout)
        {
            TickType_t now = xTaskGetTickCount();
            auto pose = neck_control.getCurrentPose();
            if ((int32_t)(now - next_log_tick) >= 0)
            {
                ESP_LOGI(TAG, "[NeckCalib] Homing pose yaw=%.2f pitch=%.2f roll=%.2f",
                         pose.yaw_deg, pose.pitch_deg, pose.roll_deg);
                next_log_tick = now + log_period;
            }

            bool in_band = std::fabs(pose.pitch_deg - kHomePose.pitch_deg) <= home_tolerance &&
                           std::fabs(pose.roll_deg - kHomePose.roll_deg) <= home_tolerance &&
                           std::fabs(pose.yaw_deg - kHomePose.yaw_deg) <= (home_tolerance * 2.0f);
            if (in_band)
            {
                if (stable_since == 0)
                {
                    stable_since = now;
                }
                else if ((now - stable_since) >= home_stable)
                {
                    return true;
                }
            }
            else
            {
                stable_since = 0;
            }

            vTaskDelay(sample_period);
        }

        ESP_LOGE(TAG, "[NeckCalib] Homing timeout during %s", label);
        return false;
    };

    auto calibrate_point = [&](float pitch_target, float roll_target, NeckPoseLookupTable::Entry &slot) -> bool
    {
        NeckPoseLookupTable::Entry entry{};
        neck_control.setTargetPose({0.0f, pitch_target, roll_target});

        TickType_t start_tick = xTaskGetTickCount();
        TickType_t stable_since = 0;
        TickType_t next_log_tick = start_tick;

        while ((xTaskGetTickCount() - start_tick) < segment_timeout)
        {
            TickType_t now = xTaskGetTickCount();
            auto pose = neck_control.getCurrentPose();
            if ((int32_t)(now - next_log_tick) >= 0)
            {
                ESP_LOGI(TAG, "[NeckCalib] target p=%.1f r=%.1f -> yaw=%.2f pitch=%.2f roll=%.2f",
                         pitch_target, roll_target, pose.yaw_deg, pose.pitch_deg, pose.roll_deg);
                next_log_tick = now + log_period;
            }

            auto within = [&](float actual, float desired)
            {
                return std::fabs(actual - desired) <= tolerance_deg;
            };

            bool in_band = within(pose.pitch_deg, pitch_target) && within(pose.roll_deg, roll_target);
            if (in_band)
            {
                if (stable_since == 0)
                {
                    stable_since = now;
                }
                else if ((now - stable_since) >= stable_duration)
                {
                    int servo2 = 0;
                    int servo3 = 0;
                    if (neck_control.getServoTicksSnapshot(servo2, servo3))
                    {
                        entry.servo2_ticks = static_cast<uint16_t>(std::clamp(servo2, 0, 0xFFFF));
                        entry.servo3_ticks = static_cast<uint16_t>(std::clamp(servo3, 0, 0xFFFF));
                        entry.flags = 0x1;
                        slot = entry;
                        ESP_LOGI(TAG, "[NeckCalib] stored p=%.1f r=%.1f -> s2=%u s3=%u",
                                 pitch_target, roll_target, entry.servo2_ticks, entry.servo3_ticks);
                        return true;
                    }

                    ESP_LOGW(TAG, "[NeckCalib] Missing servo snapshot at p=%.1f r=%.1f",
                             pitch_target, roll_target);
                    break;
                }
            }
            else
            {
                stable_since = 0;
            }

            vTaskDelay(sample_period);
        }

        slot = {};
        ESP_LOGW(TAG, "[NeckCalib] failed p=%.1f r=%.1f", pitch_target, roll_target);
        return false;
    };

    if (!move_to_home("initial"))
    {
        publish_progress(0.0f, 0.0f, "home-init-fail");
        ESP_LOGW(TAG, "[NeckCalib] Unable to home before sweep, continuing anyway");
    }

    std::vector<INT_Neck_Control::Pose> failed_points;
    failed_points.reserve(8);

    ESP_LOGI(TAG, "[NeckCalib] ==== Roll/Pitch grid sweep ====");
    for (size_t roll_index = 0; roll_index < roll_targets.size(); ++roll_index)
    {
        float roll_target = roll_targets[roll_index];
        for (size_t pitch_index = 0; pitch_index < pitch_targets.size(); ++pitch_index)
        {
            float pitch_target = pitch_targets[pitch_index];
            uint32_t sweep_index = static_cast<uint32_t>(roll_index * pitch_targets.size() + pitch_index + 1);
            uint32_t sweep_total = static_cast<uint32_t>(stats.total_points);
            float sweep_percent = (static_cast<float>(sweep_index) * 100.0f) / static_cast<float>(sweep_total);
            ESP_LOGI(TAG, "[NeckCalib] 进度 %u/%u (%.1f%%) -> pitch=%.1f roll=%.1f",
                     sweep_index, sweep_total, sweep_percent, pitch_target, roll_target);
            auto *slot = lut.mutableEntry(pitch_index, roll_index);
            if (!slot)
            {
                ++stats.failed;
                failed_points.push_back({0.0f, pitch_target, roll_target});
                publish_progress(pitch_target, roll_target, "slot-missing");
                continue;
            }

            if ((slot->flags & 0x1) != 0)
            {
                ++stats.skipped;
                publish_progress(pitch_target, roll_target, "skip");
                continue;
            }

            if (!move_to_home("pre-point"))
            {
                publish_progress(pitch_target, roll_target, "home-pre-fail");
                ESP_LOGW(TAG, "[NeckCalib] Homing failed before point (p=%.1f r=%.1f), continuing", pitch_target, roll_target);
            }

            bool settled = calibrate_point(pitch_target, roll_target, *slot);
            if (settled)
            {
                ++stats.newly_valid;
                publish_progress(pitch_target, roll_target, "ok");
                esp_err_t save_err = lut.saveToFile(kLutPath);
                if (save_err != ESP_OK)
                {
                    ESP_LOGE(TAG, "[NeckCalib] Failed to persist LUT (%s)", esp_err_to_name(save_err));
                }
            }
            else
            {
                ++stats.failed;
                failed_points.push_back({0.0f, pitch_target, roll_target});
                publish_progress(pitch_target, roll_target, "fail");
            }

            if (!move_to_home("post-point"))
            {
                publish_progress(pitch_target, roll_target, "home-post-fail");
                ESP_LOGW(TAG, "[NeckCalib] Homing failed after point (p=%.1f r=%.1f), continuing", pitch_target, roll_target);
            }
        }
    }

    esp_err_t err = lut.saveToFile(kLutPath);
    size_t total_valid = stats.already_valid + stats.newly_valid;
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "[NeckCalib] LUT saved to %s (%u/%u valid, reused=%u, new=%u, failed=%u)",
                 kLutPath,
                 static_cast<unsigned>(total_valid),
                 static_cast<unsigned>(stats.total_points),
                 static_cast<unsigned>(stats.already_valid),
                 static_cast<unsigned>(stats.newly_valid),
                 static_cast<unsigned>(stats.failed));
    }
    else
    {
        ESP_LOGE(TAG, "[NeckCalib] Failed to save LUT (%s)", esp_err_to_name(err));
    }

    if (!failed_points.empty())
    {
        ESP_LOGW(TAG, "[NeckCalib] %u points missing samples:", static_cast<unsigned>(failed_points.size()));
        for (const auto &pose : failed_points)
        {
            ESP_LOGW(TAG, "  pitch=%.1f roll=%.1f", pose.pitch_deg, pose.roll_deg);
        }
    }

    publish_progress(0.0f, 0.0f, "complete");

    // Calibration task finishes after one sweep to avoid indefinite blocking.
    ESP_LOGI(TAG, "[NeckCalib] Finished sweep, exiting task");
}

/*
 * RunPitchOnlyNeckTestCuston：针对 pitch 轴的保持与日志脚本。
 * - 与 yaw 版本完全相同，只是 lambda 改为写入 pitch。
 * - 默认测试 ±15°、±20° 四个点，可根据硬件能力在列表里添加更多角度。
 */
void RunPitchOnlyNeckTestCuston(INT_Neck_Control &neck_control)
{
    neck_control.init();

    RunAxisHoldRoutine(neck_control,
                       "[PitchHold]",
                       [&](float pitch_target)
                       {
                           neck_control.setTargetPose({0.0f, pitch_target, 0.0f});
                       },
                       {15.0f, -15.0f, 20.0f, -20.0f});
}

/*
 * RunRollOnlyNeckTestCuston：针对 roll 轴的保持与日志脚本。
 * - 适合在调试 roll PID 或检查限位时使用。
 * - targets 列表里默认包含 ±12°、±15°；如需更大幅度请先确认硬件安全范围。
 */
void RunRollOnlyNeckTestCuston(INT_Neck_Control &neck_control)
{
    neck_control.init();

    RunAxisHoldRoutine(neck_control,
                       "[RollHold]",
                       [&](float roll_target)
                       {
                           neck_control.setTargetPose({0.0f, 0.0f, roll_target});
                       },
                       {18.0f, -18.0f, 0.0f, 0.0f});
}

/*
 * RunNeckMultiAxisTrajectory：多轴正弦联动脚本，用于观察三轴同时运动时的耦合情况。
 * 使用方法：
 *   1. 初始化颈部控制器后调用本函数，它会以 50 ms 周期生成目标（约 20 Hz 更新）。
 *   2. 通过 [NeckMultiAxis] 日志对比“目标 vs 实测”即可评估跟踪误差。
 * 自定义：
 *   - yaw_amp/pitch_amp/roll_amp 控制每个轴的最大振幅，保持在 clamp 限制内即可。
 *   - yaw_freq/pitch_freq/roll_freq 分别是各轴的正弦频率（Hz），可调成整数比或扫频。
 *   - 如需不同相位，可调整 0.7f、1.4f 这类偏移常量。
 */
void RunNeckMultiAxisTrajectory(INT_Neck_Control &neck_control)
{
    INT_Neck_Control::Config config;
    config.enable_pose_lut = false;
    config.ff_enable = false;
    neck_control.init(config);

    constexpr TickType_t control_period = pdMS_TO_TICKS(50);
    constexpr TickType_t log_period = pdMS_TO_TICKS(500);
    constexpr float two_pi = 6.28318530718f;
    constexpr float yaw_amp = 40.0f;   // within ±60° limit
    constexpr float pitch_amp = 22.0f; // within ±25° limit
    constexpr float roll_amp = 15.0f;  // within ±18° limit
    constexpr float yaw_freq = 0.08f;  // Hz
    constexpr float pitch_freq = 0.11f;
    constexpr float roll_freq = 0.15f;

    TickType_t start_tick = xTaskGetTickCount();
    TickType_t next_log_tick = start_tick;

    while (true)
    {
        TickType_t now = xTaskGetTickCount();
        float t_sec = static_cast<float>(now - start_tick) * portTICK_PERIOD_MS / 1000.0f;

        INT_Neck_Control::Pose target{};
        target.yaw_deg = yaw_amp * std::sinf(two_pi * yaw_freq * t_sec);
        target.pitch_deg = pitch_amp * std::sinf(two_pi * pitch_freq * t_sec + 0.7f);
        target.roll_deg = roll_amp * std::sinf(two_pi * roll_freq * t_sec + 1.4f);
        neck_control.setTargetPose(target);

        if ((int32_t)(now - next_log_tick) >= 0)
        {
            auto pose = neck_control.getCurrentPose();
            ESP_LOGI(TAG, "[NeckMultiAxis] target(y=%.1f p=%.1f r=%.1f) pose(y=%.2f p=%.2f r=%.2f)",
                     target.yaw_deg, target.pitch_deg, target.roll_deg,
                     pose.yaw_deg, pose.pitch_deg, pose.roll_deg);
            next_log_tick = now + log_period;
        }

        vTaskDelay(control_period);
    }
}
