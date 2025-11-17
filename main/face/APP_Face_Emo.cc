#include "APP_Face_Emo.h"
#include "APP_Face_Ctrl.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <random>
#include <algorithm>
#include <cmath>
#ifdef ESP_PLATFORM
#include "esp_system.h"
#include "esp_random.h"
#endif

#include "esp_log.h"
#include "application.h"

#define TAG "APP_Face_Emo"

#if __cplusplus < 201703L
// C++17 以下：在源文件里定义静态成员
std::atomic<int> FaceEmo::s_last_category_{APP_EMO_CAT_NEUTRAL};
#endif

void FaceEmo::setLastCategory(App_Face_Emo_Category_e cat)
{
    s_last_category_.store(static_cast<int>(cat), std::memory_order_release);
}

App_Face_Emo_Category_e FaceEmo::getLastCategory()
{
    return static_cast<App_Face_Emo_Category_e>(s_last_category_.load(std::memory_order_acquire));
}

// 情绪 -> 分类  (只要出现一次即可决定后续说话口型风格)
static App_Face_Emo_Category_e getEmotionCategory(App_Face_Emo_e emo)
{
    switch (emo)
    {
    // 积极组
    case APP_FACE_HAPPY_1:
    case APP_FACE_HAPPY_2:
    case APP_FACE_HAPPY_3:
    case APP_FACE_HAPPY_4:
    case APP_FACE_HAPPY_5:
    case APP_FACE_HAPPY_6:
    case APP_FACE_HAPPY_7:
    case APP_FACE_FUNNY_1:
    case APP_FACE_FUNNY_2:
    case APP_FACE_FUNNY_3:
    case APP_FACE_FUNNY_4:
    case APP_FACE_FUNNY_5:
    case APP_FACE_LAUGHING_1:
    case APP_FACE_LAUGHING_2:
    case APP_FACE_LAUGHING_3:
    case APP_FACE_LAUGHING_4:
    case APP_FACE_LAUGHING_5:
    case APP_FACE_LOVING_1:
    case APP_FACE_LOVING_2:
    case APP_FACE_LOVING_3:
    case APP_FACE_LOVING_4:
    case APP_FACE_LOVING_5:
    case APP_FACE_WINKING_1:
    case APP_FACE_WINKING_2:
    case APP_FACE_WINKING_3:
    case APP_FACE_WINKING_4:
    case APP_FACE_WINKING_5:
    case APP_FACE_COOL_1:
    case APP_FACE_COOL_2:
    case APP_FACE_COOL_3:
    case APP_FACE_COOL_4:
    case APP_FACE_COOL_5:
    case APP_FACE_RELAXED_1:
    case APP_FACE_RELAXED_2:
    case APP_FACE_RELAXED_3:
    case APP_FACE_RELAXED_4:
    case APP_FACE_RELAXED_5:
    case APP_FACE_DELICIOUS_1:
    case APP_FACE_DELICIOUS_2:
    case APP_FACE_DELICIOUS_3:
    case APP_FACE_DELICIOUS_4:
    case APP_FACE_DELICIOUS_5:
    case APP_FACE_KISSY_1:
    case APP_FACE_KISSY_2:
    case APP_FACE_KISSY_3:
    case APP_FACE_KISSY_4:
    case APP_FACE_KISSY_5:
    case APP_FACE_CONFIDENT_1:
    case APP_FACE_CONFIDENT_2:
    case APP_FACE_CONFIDENT_3:
    case APP_FACE_CONFIDENT_4:
    case APP_FACE_CONFIDENT_5:
    case APP_FACE_SILLY_1:
    case APP_FACE_SILLY_2:
    case APP_FACE_SILLY_3:
    case APP_FACE_SILLY_4:
    case APP_FACE_SILLY_5:
    case APP_FACE_HAPPY_FIRST_1:
    case APP_FACE_HAPPY_FIRST_2:
    case APP_FACE_HAPPY_FIRST_3:
    case APP_FACE_HAPPY_FIRST_4:
    case APP_FACE_HAPPY_FIRST_5:
    case APP_FACE_HAPPY_FIRST_6:
    case APP_FACE_HAPPY_FIRST_7:
    case APP_FACE_FUNNY_FIRST_1:
    case APP_FACE_FUNNY_FIRST_2:
    case APP_FACE_FUNNY_FIRST_3:
    case APP_FACE_FUNNY_FIRST_4:
    case APP_FACE_FUNNY_FIRST_5:
    case APP_FACE_LAUGHING_FIRST_1:
    case APP_FACE_LAUGHING_FIRST_2:
    case APP_FACE_LAUGHING_FIRST_3:
    case APP_FACE_LAUGHING_FIRST_4:
    case APP_FACE_LAUGHING_FIRST_5:
    case APP_FACE_LOVING_FIRST_1:
    case APP_FACE_LOVING_FIRST_2:
    case APP_FACE_LOVING_FIRST_3:
    case APP_FACE_LOVING_FIRST_4:
    case APP_FACE_LOVING_FIRST_5:
    case APP_FACE_WINKING_FIRST_1:
    case APP_FACE_WINKING_FIRST_2:
    case APP_FACE_WINKING_FIRST_3:
    case APP_FACE_WINKING_FIRST_4:
    case APP_FACE_WINKING_FIRST_5:
    case APP_FACE_COOL_FIRST_1:
    case APP_FACE_COOL_FIRST_2:
    case APP_FACE_COOL_FIRST_3:
    case APP_FACE_COOL_FIRST_4:
    case APP_FACE_COOL_FIRST_5:
    case APP_FACE_RELAXED_FIRST_1:
    case APP_FACE_RELAXED_FIRST_2:
    case APP_FACE_RELAXED_FIRST_3:
    case APP_FACE_RELAXED_FIRST_4:
    case APP_FACE_RELAXED_FIRST_5:
    case APP_FACE_DELICIOUS_FIRST_1:
    case APP_FACE_DELICIOUS_FIRST_2:
    case APP_FACE_DELICIOUS_FIRST_3:
    case APP_FACE_DELICIOUS_FIRST_4:
    case APP_FACE_DELICIOUS_FIRST_5:
    case APP_FACE_KISSY_FIRST_1:
    case APP_FACE_KISSY_FIRST_2:
    case APP_FACE_KISSY_FIRST_3:
    case APP_FACE_KISSY_FIRST_4:
    case APP_FACE_KISSY_FIRST_5:
    case APP_FACE_CONFIDENT_FIRST_1:
    case APP_FACE_CONFIDENT_FIRST_2:
    case APP_FACE_CONFIDENT_FIRST_3:
    case APP_FACE_CONFIDENT_FIRST_4:
    case APP_FACE_CONFIDENT_FIRST_5:
    case APP_FACE_SILLY_FIRST_1:
    case APP_FACE_SILLY_FIRST_2:
    case APP_FACE_SILLY_FIRST_3:
    case APP_FACE_SILLY_FIRST_4:
    case APP_FACE_SILLY_FIRST_5:
        return APP_EMO_CAT_POSITIVE;
    // 中性组
    case APP_FACE_NEUTRAL_1:
    case APP_FACE_NEUTRAL_2:
    case APP_FACE_NEUTRAL_3:
    case APP_FACE_NEUTRAL_4:
    case APP_FACE_NEUTRAL_5:
    case APP_FACE_THINKING_1:
    case APP_FACE_THINKING_2:
    case APP_FACE_THINKING_3:
    case APP_FACE_THINKING_4:
    case APP_FACE_THINKING_5:
    case APP_FACE_SURPRISE_1:
    case APP_FACE_SURPRISE_2:
    case APP_FACE_SURPRISE_3:
    case APP_FACE_SURPRISE_4:
    case APP_FACE_SURPRISE_5:
    case APP_FACE_SHOCKED_1:
    case APP_FACE_SHOCKED_2:
    case APP_FACE_SHOCKED_3:
    case APP_FACE_SHOCKED_4:
    case APP_FACE_SHOCKED_5:
    case APP_FACE_CONFUSED_1:
    case APP_FACE_CONFUSED_2:
    case APP_FACE_CONFUSED_3:
    case APP_FACE_CONFUSED_4:
    case APP_FACE_CONFUSED_5:
    case APP_FACE_SLEEPY_1:
    case APP_FACE_SLEEPY_2:
    case APP_FACE_SLEEPY_3:
    case APP_FACE_SLEEPY_4:
    case APP_FACE_SLEEPY_5:
    case APP_FACE_NEUTRAL_FIRST_1:
    case APP_FACE_NEUTRAL_FIRST_2:
    case APP_FACE_NEUTRAL_FIRST_3:
    case APP_FACE_NEUTRAL_FIRST_4:
    case APP_FACE_NEUTRAL_FIRST_5:
    case APP_FACE_THINKING_FIRST_1:
    case APP_FACE_THINKING_FIRST_2:
    case APP_FACE_THINKING_FIRST_3:
    case APP_FACE_THINKING_FIRST_4:
    case APP_FACE_THINKING_FIRST_5:
    case APP_FACE_SURPRISE_FIRST_1:
    case APP_FACE_SURPRISE_FIRST_2:
    case APP_FACE_SURPRISE_FIRST_3:
    case APP_FACE_SURPRISE_FIRST_4:
    case APP_FACE_SURPRISE_FIRST_5:
    case APP_FACE_SHOCKED_FIRST_1:
    case APP_FACE_SHOCKED_FIRST_2:
    case APP_FACE_SHOCKED_FIRST_3:
    case APP_FACE_SHOCKED_FIRST_4:
    case APP_FACE_SHOCKED_FIRST_5:
    case APP_FACE_CONFUSED_FIRST_1:
    case APP_FACE_CONFUSED_FIRST_2:
    case APP_FACE_CONFUSED_FIRST_3:
    case APP_FACE_CONFUSED_FIRST_4:
    case APP_FACE_CONFUSED_FIRST_5:
    case APP_FACE_SLEEPY_FIRST_1:
    case APP_FACE_SLEEPY_FIRST_2:
    case APP_FACE_SLEEPY_FIRST_3:
    case APP_FACE_SLEEPY_FIRST_4:
    case APP_FACE_SLEEPY_FIRST_5:
        return APP_EMO_CAT_NEUTRAL;
    // 消极组
    default:
        return APP_EMO_CAT_NEGATIVE;
    }
}

// 文件内通用校验：允许 -1 作为跳过，其余需在 [0,1]
static inline bool valid01OrSkip(float v)
{
    return (v == -1.0f) || (v >= 0.0f && v <= 1.0f);
}

void FaceEmo::displayEmo(App_Face_Emo_e emo)
{
    // 支持 25 组 * 5 = 125 个枚举。缺失数据的第 4/5 型回退到第 3 型。
    // 说明: loving 在头文件里拼写为 loveing_emo_X，与实现文件不一致，应统一；此处使用头文件拼写。

    // 每组五个指针（若只有三套数据，后两个填充为第三套）
    // 组顺序必须严格与枚举定义顺序一致
    static const App_Face_Emo_t *const kEmotionTable[] = {
        // happy 5+2
        &happy_emo_1,
        &happy_emo_2,
        &happy_emo_3,
        &happy_emo_4,
        &happy_emo_5,
        &happy_emo_6,
        &happy_emo_7,

        // angry
        &angry_emo_1,
        &angry_emo_2,
        &angry_emo_3,
        &angry_emo_4,
        &angry_emo_5,

        // sad
        &sad_emo_1,
        &sad_emo_2,
        &sad_emo_3,
        &sad_emo_4,
        &sad_emo_5,

        // funny
        &funny_emo_1,
        &funny_emo_2,
        &funny_emo_3,
        &funny_emo_4,
        &funny_emo_5,

        // neutral
        &neutral_emo_1,
        &neutral_emo_2,
        &neutral_emo_3,
        &neutral_emo_4,
        &neutral_emo_5,

        // surprise
        &surprise_emo_1,
        &surprise_emo_2,
        &surprise_emo_3,
        &surprise_emo_4,
        &surprise_emo_5,

        // fear
        &fear_emo_1,
        &fear_emo_2,
        &fear_emo_3,
        &fear_emo_4,
        &fear_emo_5,

        // despise
        &despise_emo_1,
        &despise_emo_2,
        &despise_emo_3,
        &despise_emo_4,
        &despise_emo_5,

        // shame
        &shame_emo_1,
        &shame_emo_2,
        &shame_emo_3,
        &shame_emo_4,
        &shame_emo_5,

        // anxiety
        &anxiety_emo_1,
        &anxiety_emo_2,
        &anxiety_emo_3,
        &anxiety_emo_4,
        &anxiety_emo_5,

        // laughing (3 + fallback)
        &laughing_emo_1,
        &laughing_emo_2,
        &laughing_emo_3,
        &laughing_emo_3,
        &laughing_emo_3,

        // crying
        &crying_emo_1,
        &crying_emo_2,
        &crying_emo_3,
        &crying_emo_3,
        &crying_emo_3,

        // loving (header: loving_*)
        &loving_emo_1,
        &loving_emo_2,
        &loving_emo_3,
        &loving_emo_3,
        &loving_emo_3,

        // embarrassed
        &embarrassed_emo_1,
        &embarrassed_emo_2,
        &embarrassed_emo_3,
        &embarrassed_emo_3,
        &embarrassed_emo_3,

        // shocked
        &shocked_emo_1,
        &shocked_emo_2,
        &shocked_emo_3,
        &shocked_emo_3,
        &shocked_emo_3,

        // thinking
        &thinking_emo_1,
        &thinking_emo_2,
        &thinking_emo_3,
        &thinking_emo_3,
        &thinking_emo_3,

        // winking
        &winking_emo_1,
        &winking_emo_2,
        &winking_emo_3,
        &winking_emo_4,
        &winking_emo_5,

        // cool
        &cool_emo_1,
        &cool_emo_2,
        &cool_emo_3,
        &cool_emo_3,
        &cool_emo_3,

        // relaxed
        &relaxed_emo_1,
        &relaxed_emo_2,
        &relaxed_emo_3,
        &relaxed_emo_3,
        &relaxed_emo_3,

        // delicious
        &delicious_emo_1,
        &delicious_emo_2,
        &delicious_emo_3,
        &delicious_emo_3,
        &delicious_emo_3,

        // kissy
        &kissy_emo_1,
        &kissy_emo_2,
        &kissy_emo_3,
        &kissy_emo_3,
        &kissy_emo_3,

        // confident
        &confident_emo_1,
        &confident_emo_2,
        &confident_emo_3,
        &confident_emo_3,
        &confident_emo_3,

        // sleepy
        &sleepy_emo_1,
        &sleepy_emo_2,
        &sleepy_emo_3,
        &sleepy_emo_3,
        &sleepy_emo_3,

        // silly
        &silly_emo_1,
        &silly_emo_2,
        &silly_emo_3,
        &silly_emo_3,
        &silly_emo_3,

        // confused
        &confused_emo_1,
        &confused_emo_2,
        &confused_emo_3,
        &confused_emo_3,
        &confused_emo_3,

        // 过度表情占位
        // happy_first
        &happy_first_emo_1,
        &happy_first_emo_2,
        &happy_first_emo_3,
        &happy_first_emo_4,
        &happy_first_emo_5,
        &happy_first_emo_6,
        &happy_first_emo_7,

        // angry_first
        &angry_first_emo_1,
        &angry_first_emo_2,
        &angry_first_emo_3,
        &angry_first_emo_4,
        &angry_first_emo_5,
        // sad_first
        &sad_first_emo_1,
        &sad_first_emo_2,
        &sad_first_emo_3,
        &sad_first_emo_4,
        &sad_first_emo_5,
        // funny_first
        &funny_first_emo_1,
        &funny_first_emo_2,
        &funny_first_emo_3,
        &funny_first_emo_4,
        &funny_first_emo_5,
        // neutral_first
        &neutral_first_emo_1,
        &neutral_first_emo_2,
        &neutral_first_emo_3,
        &neutral_first_emo_4,
        &neutral_first_emo_5,
        // surprise_first
        &surprise_first_emo_1,
        &surprise_first_emo_2,
        &surprise_first_emo_3,
        &surprise_first_emo_4,
        &surprise_first_emo_5,
        // fear_first
        &fear_first_emo_1,
        &fear_first_emo_2,
        &fear_first_emo_3,
        &fear_first_emo_4,
        &fear_first_emo_5,
        // despise_first
        &despise_first_emo_1,
        &despise_first_emo_2,
        &despise_first_emo_3,
        &despise_first_emo_4,
        &despise_first_emo_5,
        // shame_first
        &shame_first_emo_1,
        &shame_first_emo_2,
        &shame_first_emo_3,
        &shame_first_emo_4,
        &shame_first_emo_5,
        // anxiety_first
        &anxiety_first_emo_1,
        &anxiety_first_emo_2,
        &anxiety_first_emo_3,
        &anxiety_first_emo_4,
        &anxiety_first_emo_5,
        // laughing_first
        &laughing_first_emo_1,
        &laughing_first_emo_2,
        &laughing_first_emo_3,
        &laughing_first_emo_3,
        &laughing_first_emo_3,
        // crying_first
        &crying_first_emo_1,
        &crying_first_emo_2,
        &crying_first_emo_3,
        &crying_first_emo_3,
        &crying_first_emo_3,
        // loving _first
        &loving_first_emo_1,
        &loving_first_emo_2,
        &loving_first_emo_3,
        &loving_first_emo_3,
        &loving_first_emo_3,

        // embarrassed_first
        &embarrassed_first_emo_1,
        &embarrassed_first_emo_2,
        &embarrassed_first_emo_3,
        &embarrassed_first_emo_3,
        &embarrassed_first_emo_3,

        // shocked_first
        &shocked_first_emo_1,
        &shocked_first_emo_2,
        &shocked_first_emo_3,
        &shocked_first_emo_3,
        &shocked_first_emo_3,
        // thinking_first
        &thinking_first_emo_1,
        &thinking_first_emo_2,
        &thinking_first_emo_3,
        &thinking_first_emo_3,
        &thinking_first_emo_3,
        // winking_first
        &winking_first_emo_1,
        &winking_first_emo_2,
        &winking_first_emo_3,
        &winking_first_emo_4,
        &winking_first_emo_5,
        // cool_first
        &cool_first_emo_1,
        &cool_first_emo_2,
        &cool_first_emo_3,
        &cool_first_emo_3,
        &cool_first_emo_3,
        // relaxed_first
        &relaxed_first_emo_1,
        &relaxed_first_emo_2,
        &relaxed_first_emo_3,
        &relaxed_first_emo_3,
        &relaxed_first_emo_3,
        // delicious_first
        &delicious_first_emo_1,
        &delicious_first_emo_2,
        &delicious_first_emo_3,
        &delicious_first_emo_3,
        &delicious_first_emo_3,
        // kissy_first
        &kissy_first_emo_1,
        &kissy_first_emo_2,
        &kissy_first_emo_3,
        &kissy_first_emo_3,
        &kissy_first_emo_3,
        // confident_first
        &confident_first_emo_1,
        &confident_first_emo_2,
        &confident_first_emo_3,
        &confident_first_emo_3,
        &confident_first_emo_3,
        // sleepy_first
        &sleepy_first_emo_1,
        &sleepy_first_emo_2,
        &sleepy_first_emo_3,
        &sleepy_first_emo_3,
        &sleepy_first_emo_3,
        // silly_first
        &silly_first_emo_1,
        &silly_first_emo_2,
        &silly_first_emo_3,
        &silly_first_emo_3,
        &silly_first_emo_3,
        // confused_first
        &confused_first_emo_1,
        &confused_first_emo_2,
        &confused_first_emo_3,
        &confused_first_emo_3,
        &confused_first_emo_3,

    };

    static_assert(sizeof(kEmotionTable) / sizeof(kEmotionTable[0]) == (50 * 5 + 4), "Emotion table size mismatch (should be 125)");

    if (emo < 0 || emo >= (int)(sizeof(kEmotionTable) / sizeof(kEmotionTable[0])))
    {
        ESP_LOGE(TAG, "Emotion enum out of range: %d", emo);
        return;
    }

    const App_Face_Emo_t *emoData = kEmotionTable[emo];
    if (!emoData)
    {
        ESP_LOGE(TAG, "Null emotion data ptr: %d", emo);
        return;
    }

    static uint8_t servoid[30] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10,
                                  11, 12, 13, 14, 15, 16, 17, 18, 19, 20,
                                  21, 22, 23, 24, 25, 26, 27, 28, 29, 30};

    FaceController::getInstance().setServoPosition(servoid, emoData->positions, 30);

    // 更新最后一次的表情分类
    FaceEmo::setLastCategory(getEmotionCategory(emo));
}

// 字符串类别 -> 随机一个该类别的枚举
static void toLowerInPlace(std::string &s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c)
                   { return (char)std::tolower(c); });
}

void FaceEmo::displayEmo(const std::string &category)
{
    if (category.empty())
    {
        ESP_LOGE(TAG, "Empty emotion category");
        return;
    }

    std::string key = category;
    toLowerInPlace(key);

    struct GroupInfo
    {
        const char *name;
        int baseEnum; // 对应该组第1个枚举值
        int variants; // 真实存在的变体数量 (3 或 5)
    };

    static const GroupInfo groups[] = {
        {"happy", APP_FACE_HAPPY_1, 5},
        {"angry", APP_FACE_ANGRY_1, 5},
        {"sad", APP_FACE_SAD_1, 5},
        {"funny", APP_FACE_FUNNY_1, 5},
        {"neutral", APP_FACE_NEUTRAL_1, 5},
        {"surprised", APP_FACE_SURPRISE_1, 5},
        {"fear", APP_FACE_FEAR_1, 5},
        {"despise", APP_FACE_DESPISE_1, 5},
        {"shame", APP_FACE_SHAME_1, 5},
        {"anxiety", APP_FACE_ANXIETY_1, 5},
        {"laughing", APP_FACE_LAUGHING_1, 3},
        {"crying", APP_FACE_CRYING_1, 3},
        {"loving", APP_FACE_LOVING_1, 3},
        {"embarrassed", APP_FACE_EMBARRASSED_1, 3},
        {"shocked", APP_FACE_SHOCKED_1, 3},
        {"thinking", APP_FACE_THINKING_1, 3},
        {"winking", APP_FACE_WINKING_1, 3},
        {"cool", APP_FACE_COOL_1, 3},
        {"relaxed", APP_FACE_RELAXED_1, 3},
        {"delicious", APP_FACE_DELICIOUS_1, 3},
        {"kissy", APP_FACE_KISSY_1, 3},
        {"confident", APP_FACE_CONFIDENT_1, 3},
        {"sleepy", APP_FACE_SLEEPY_1, 3},
        {"silly", APP_FACE_SILLY_1, 3},
        {"confused", APP_FACE_CONFUSED_1, 3},
    };

    const GroupInfo *found = nullptr;
    for (auto &g : groups)
    {
        if (key == g.name)
        {
            found = &g;
            break;
        }
    }

    if (!found)
    {
        ESP_LOGE(TAG, "Unknown emotion category: %s", key.c_str());
        return;
    }

    // 简单随机: 使用 esp_random 如果可用，否则 std::random_device
#ifdef ESP_PLATFORM
    uint32_t r = esp_random();
#else
    static std::mt19937 rng{std::random_device{}()};
    uint32_t r = rng();
#endif
    int variantIndex = (int)(r % found->variants); // 0 .. variants-1
    App_Face_Emo_e emo = static_cast<App_Face_Emo_e>(found->baseEnum + variantIndex);
    displayEmo(emo); // 调用枚举重载
}

void FaceEmo::displayEmo(const char *category)
{
    if (!category)
    {
        ESP_LOGE(TAG, "Null category pointer");
        return;
    }
    displayEmo(std::string(category));
}

// MCP integer emotion mapping (0-24) -> strongest variant enum
// Strongest means the highest defined variant for that category:
// happy uses _7, categories with 5 variants use _5, categories with only 3 data sets use _3 (with internal fallback duplication for 4/5 in the table).
void FaceEmo::displayEmoMCP(const uint32_t emo)
{
    static const App_Face_Emo_e kMap[25] = {
        APP_FACE_HAPPY_7,       // 0 happy
        APP_FACE_ANGRY_5,       // 1 angry
        APP_FACE_SAD_5,         // 2 sad
        APP_FACE_FUNNY_5,       // 3 funny
        APP_FACE_NEUTRAL_5,     // 4 neutral
        APP_FACE_SURPRISE_5,    // 5 surprise
        APP_FACE_FEAR_5,        // 6 fear
        APP_FACE_DESPISE_5,     // 7 despise
        APP_FACE_SHAME_5,       // 8 shame
        APP_FACE_ANXIETY_5,     // 9 anxiety
        APP_FACE_LAUGHING_3,    // 10 laughing (only 3 real variants)
        APP_FACE_CRYING_3,      // 11 crying
        APP_FACE_LOVING_3,      // 12 loving
        APP_FACE_EMBARRASSED_3, // 13 embarrassed
        APP_FACE_SHOCKED_3,     // 14 shocked
        APP_FACE_THINKING_3,    // 15 thinking
        APP_FACE_WINKING_5,     // 16 winking (extended to 5)
        APP_FACE_COOL_3,        // 17 cool
        APP_FACE_RELAXED_3,     // 18 relaxed
        APP_FACE_DELICIOUS_3,   // 19 delicious
        APP_FACE_KISSY_3,       // 20 kissy
        APP_FACE_CONFIDENT_3,   // 21 confident
        APP_FACE_SLEEPY_3,      // 22 sleepy
        APP_FACE_SILLY_3,       // 23 silly
        APP_FACE_CONFUSED_3     // 24 confused
    };

    if (emo >= (uint32_t)(sizeof(kMap) / sizeof(kMap[0])))
    {
        ESP_LOGE(TAG, "displayEmoMCP: emotion id %u out of range (0-24)", emo);
        return;
    }
    displayEmo(kMap[emo]);
}

/**
 * @brief 设置嘴部形状（驱动 16 个嘴部相关舵机）。
 *
 * 根据传入的枚举值 @p shape 选择对应的嘴型数据并下发到 FaceController：
 * 1. 新口型三分类 MOUTH_SPEAK_NEU_/POS_/NEG_1..7：按起始枚举偏移直接索引各自静态数组。
 * 2. 旧说话口型 MOUTH_STATE_{A,O,E,I,U,V,OFF}：通过最近一次表情分类 (FaceEmo::getLastCategory) 路由到
 *    正向 / 中性 / 负向集合，使用元音索引 (0..5) 或闭合索引 (6)。
 * 3. 口哨形态 MOUTH_STATE_WHISTLE_1..4：直接映射到对应的 whistle 形状。
 *
 * 未识别的枚举值会记录错误并直接返回，不会改变当前舵机状态。成功时向 FaceController 下发 16 个舵机位置。
 *
 * @param shape 嘴型枚举值，详见 Mouth_Shape_e 定义。
 *
 * @note routeOldMouth 使用 FaceEmo::getLastCategory() 实现旧口型的情绪风格一致性；调用旧说话口型前
 *       应确保已通过 displayEmo()/setLastCategory 更新最近的表情分类。
 * @warning 若从未更新过最后一次表情分类，旧口型路由将默认进入中性集合。
 * @see FaceEmo::setLastCategory
 * @see FaceEmo::getLastCategory
 * @see FaceController::setServoPosition
 */
void FaceEmo::setMouthShape(Mouth_Shape_e shape)
{
    const App_Face_Shape_t *shapeData = nullptr;

    // 分类专用数组（索引: 0 A,1 O,2 E,3 I,4 U,5 V, 6 扩展/备用）
    static const App_Face_Shape_t *const kNeutralShapes[] = {
        &mouth_shape_neu_1, &mouth_shape_neu_2, &mouth_shape_neu_3, &mouth_shape_neu_4, &mouth_shape_neu_5, &mouth_shape_neu_6, &mouth_shape_neu_7};
    static const App_Face_Shape_t *const kPositiveShapes[] = {
        &mouth_shape_pos_1, &mouth_shape_pos_2, &mouth_shape_pos_3, &mouth_shape_pos_4, &mouth_shape_pos_5, &mouth_shape_pos_6, &mouth_shape_pos_7};
    static const App_Face_Shape_t *const kNegativeShapes[] = {
        &mouth_shape_neg_1, &mouth_shape_neg_2, &mouth_shape_neg_3, &mouth_shape_neg_4, &mouth_shape_neg_5, &mouth_shape_neg_6, &mouth_shape_neg_7};

    auto routeOldMouth = [&](int vowelIndex) -> const App_Face_Shape_t *
    {
        // 依据最近一次表情分类选择对应集合
        switch (FaceEmo::getLastCategory())
        {
        case APP_EMO_CAT_POSITIVE:
            return kPositiveShapes[(vowelIndex < 7) ? vowelIndex : 0];
        case APP_EMO_CAT_NEUTRAL:
            return kNeutralShapes[(vowelIndex < 7) ? vowelIndex : 0];
        case APP_EMO_CAT_NEGATIVE:
        default:
            return kNegativeShapes[(vowelIndex < 7) ? vowelIndex : 0];
        }
    };

    switch (shape)
    {
    // 新三分类直接映射
    case MOUTH_SPEAK_NEU_1:
    case MOUTH_SPEAK_NEU_2:
    case MOUTH_SPEAK_NEU_3:
    case MOUTH_SPEAK_NEU_4:
    case MOUTH_SPEAK_NEU_5:
    case MOUTH_SPEAK_NEU_6:
    case MOUTH_SPEAK_NEU_7:
        shapeData = kNeutralShapes[shape - MOUTH_SPEAK_NEU_1];
        break;
    case MOUTH_SPEAK_POS_1:
    case MOUTH_SPEAK_POS_2:
    case MOUTH_SPEAK_POS_3:
    case MOUTH_SPEAK_POS_4:
    case MOUTH_SPEAK_POS_5:
    case MOUTH_SPEAK_POS_6:
    case MOUTH_SPEAK_POS_7:
        shapeData = kPositiveShapes[shape - MOUTH_SPEAK_POS_1];
        break;
    case MOUTH_SPEAK_NEG_1:
    case MOUTH_SPEAK_NEG_2:
    case MOUTH_SPEAK_NEG_3:
    case MOUTH_SPEAK_NEG_4:
    case MOUTH_SPEAK_NEG_5:
    case MOUTH_SPEAK_NEG_6:
    case MOUTH_SPEAK_NEG_7:
        shapeData = kNegativeShapes[shape - MOUTH_SPEAK_NEG_1];
        break;

    // 旧说话口型，按最近情绪分类路由
    case MOUTH_STATE_A:
        shapeData = routeOldMouth(0); // A
        break;
    case MOUTH_STATE_O:
        shapeData = routeOldMouth(1); // O
        break;
    case MOUTH_STATE_E:
        shapeData = routeOldMouth(2); // E
        break;
    case MOUTH_STATE_I:
        shapeData = routeOldMouth(3); // I
        break;
    case MOUTH_STATE_U:
        shapeData = routeOldMouth(4); // U
        break;
    case MOUTH_STATE_V:
        shapeData = routeOldMouth(5); // V / F 类似唇齿音
        break;
    case MOUTH_STATE_OFF:
        // 关闭/静默状态也按情绪分类选择第7号(索引6)闭合形态，避免风格跳变
        shapeData = routeOldMouth(6);
        break;
    // 口哨保持原实现
    case MOUTH_STATE_WHISTLE_1:
        shapeData = &mouth_shape_whistle_1;
        break;
    case MOUTH_STATE_WHISTLE_2:
        shapeData = &mouth_shape_whistle_2;
        break;
    case MOUTH_STATE_WHISTLE_3:
        shapeData = &mouth_shape_whistle_3;
        break;
    case MOUTH_STATE_WHISTLE_4:
        shapeData = &mouth_shape_whistle_4;
        break;
    default:
        ESP_LOGE(TAG, "Unknown mouth shape type: %d", shape);
        return;
    }

    if (!shapeData)
    {
        ESP_LOGE(TAG, "Null mouth shape after routing");
        return;
    }

    static uint8_t servoid[16] = {15, 16, 17, 18, 19, 20, 21, 22, 23, 24,
                                  25, 26, 27, 28, 29, 30};
    FaceController::getInstance().setServoPosition(servoid, shapeData->positions, 16);
}

// Helper function for resetAll task
void FaceEmo::resetAll()
{

    // 所有舵机位置关闭力矩
    uint8_t servoid[30] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10,
                           11, 12, 13, 14, 15, 16, 17, 18, 19, 20,
                           21, 22, 23, 24, 25, 26, 27, 28, 29, 30};

    TorqueState torqueStates[30] = {TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF,
                                    TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF,
                                    TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF,
                                    TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF,
                                    TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF,
                                    TORQUE_OFF, TORQUE_OFF, TORQUE_OFF, TORQUE_OFF};
    FaceController::getInstance().setServoTorque(servoid, torqueStates, 30);
}

void FaceEmo::resetAllAsync()
{
    TaskHandle_t temp = nullptr;
    xTaskCreate([](void *parameter)
                {
                    vTaskDelay(pdMS_TO_TICKS(4000));
                    FaceEmo::resetAll(); 
                    vTaskDelete(NULL); }, "resetAll", 2048, nullptr, 5, &temp);
}

void FaceEmo::setEyeOpen(float left, float right)
{
    // -1 表示跳过；其余需在 [0,1]
    if (!valid01OrSkip(left) || !valid01OrSkip(right))
    {
        ESP_LOGE(TAG, "Invalid eye open parameters: left=%.2f, right=%.2f", left, right);
        return;
    }

    uint8_t ids[4];
    float pos[4];
    uint8_t n = 0;

    // 映射保持：7->1-right，8->1-right*0.5，11->left，12->left*0.5
    if (right != -1.0f)
    {
        ids[n] = 7;
        pos[n] = 1.0f - right;
        ++n;
        ids[n] = 8;
        pos[n] = 1.0f - right * 0.5f;
        ++n;
    }
    if (left != -1.0f)
    {
        ids[n] = 11;
        pos[n] = left;
        ++n;
        ids[n] = 12;
        pos[n] = left * 0.5f;
        ++n;
    }

    if (n > 0)
        FaceController::getInstance().setServoPosition(ids, pos, n);
}

void FaceEmo::setEyePosition(float x_left, float y_left, float x_right, float y_right)
{
    // -1 表示跳过；其余需在 [0,1]
    if (!valid01OrSkip(x_left) || !valid01OrSkip(y_left) || !valid01OrSkip(x_right) || !valid01OrSkip(y_right))
    {
        ESP_LOGE(TAG, "Invalid eyebrow position parameters");
        return;
    }

    uint8_t ids[4];
    float pos[4];
    uint8_t n = 0;

    // 映射保持：5->1-y_right，6->1-x_right，9->1-x_left，10->y_left
    if (y_right != -1.0f)
    {
        ids[n] = 5;
        pos[n] = 1.0f - y_right;
        ++n;
    }
    if (x_right != -1.0f)
    {
        ids[n] = 6;
        pos[n] = 1.0f - x_right;
        ++n;
    }

    if (x_left != -1.0f)
    {
        ids[n] = 9;
        pos[n] = 1.0f - x_left;
        ++n;
    }
    if (y_left != -1.0f)
    {
        ids[n] = 10;
        pos[n] = y_left;
        ++n;
    }

    if (n > 0)
        FaceController::getInstance().setServoPosition(ids, pos, n);
}

void FaceEmo::setEyePosition(float modulus, float angle)
{
    // 检查入参合法性
    if (modulus < 0.0f || modulus > 0.5f)
    {
        ESP_LOGE(TAG, "Invalid eye position parameters: modulus=%.2f", modulus);
        return;
    }
    // 极坐标->直角坐标
    float x_left = 0.5f + modulus * cos(angle);
    float y_left = 0.5f + modulus * sin(angle);
    float x_right = 0.5f + modulus * cos(angle);
    float y_right = 0.5f + modulus * sin(angle);

    setEyePosition(x_left, y_left, x_right, y_right);
}

void FaceEmo::setEyebrowPosition(float leftPeri, float leftCenter, float rightCenter, float rightPeri)
{
    // -1 表示跳过；其余需在 [0,1]
    if (!valid01OrSkip(leftPeri) || !valid01OrSkip(leftCenter) || !valid01OrSkip(rightCenter) || !valid01OrSkip(rightPeri))
    {
        ESP_LOGE(TAG, "Invalid eyebrow position parameters");
        return;
    }

    uint8_t ids[4];
    float pos[4];
    uint8_t n = 0;

    // 映射保持：1->1-rightPeri，2->1-rightCenter，3->leftCenter，4->leftPeri
    if (rightPeri != -1.0f)
    {
        ids[n] = 1;
        pos[n] = 1.0f - rightPeri;
        ++n;
    }
    if (rightCenter != -1.0f)
    {
        ids[n] = 2;
        pos[n] = 1.0f - rightCenter;
        ++n;
    }
    if (leftCenter != -1.0f)
    {
        ids[n] = 3;
        pos[n] = leftCenter;
        ++n;
    }
    if (leftPeri != -1.0f)
    {
        ids[n] = 4;
        pos[n] = leftPeri;
        ++n;
    }

    if (n > 0)
        FaceController::getInstance().setServoPosition(ids, pos, n);
}

void FaceEmo::setMouthCorner(float leftUpDown, float leftFrontBack, float rightUpDown, float rightFrontBack)
{
    // -1 表示跳过；其余需在 [0,1]
    const float in[4] = {rightUpDown, rightFrontBack, leftUpDown, leftFrontBack};
    const uint8_t mapIds[4] = {23, 24, 25, 26};
    uint8_t ids[4];
    float pos[4];
    uint8_t n = 0;
    for (int i = 0; i < 4; ++i)
    {
        float v = in[i];
        if (v == -1.0f)
            continue;
        if (v < 0.0f || v > 1.0f)
        {
            ESP_LOGE(TAG, "Invalid mouth corner position parameters");
            return;
        }
        ids[n] = mapIds[i];
        pos[n] = (i < 2) ? (1.0f - v) : v; // 23/24 取反，25/26 原值
        ++n;
    }
    if (n > 0)
    {
        FaceController::getInstance().setServoPosition(ids, pos, n);
    }
}

void FaceEmo::blinkEyes(uint8_t eyeID)
{
    switch (eyeID)
    {
    case 0:
        // 双眼眨眼
        setEyeOpen(0.0f, 0.0f);         // 闭眼
        vTaskDelay(pdMS_TO_TICKS(200)); // 等待200毫秒
        setEyeOpen(0.9f, 0.8f);
        break;
    case 1:
        // 左眼眨眼
        setEyeOpen(0.0f, -1);           // 左眼闭，右眼开
        vTaskDelay(pdMS_TO_TICKS(200)); // 等待200毫秒
        setEyeOpen(0.9f, -1);
        break;
    case 2:
        // 右眼眨眼
        setEyeOpen(-1, 0.0f);           // 左眼开，右眼闭
        vTaskDelay(pdMS_TO_TICKS(200)); // 等待200毫秒
        setEyeOpen(-1, 0.8f);
        break;
    default:
        break;
    }
}

// 动作--挑眉
void FaceEmo::PickEyebrow(uint8_t style) // 0-双，1-左，2-右,3-皱眉
{

    switch (style)
    {
    case 0:
        // 双眉挑起
        FaceEmo::setEyebrowPosition(1.0f, 1.0f, 1.0f, 1.0f);
        vTaskDelay(pdMS_TO_TICKS(300)); // 保持0.3s
        break;
    case 1:
        // 左眉挑起
        FaceEmo::setEyebrowPosition(1.0f, 1.0f, -1, -1);
        vTaskDelay(pdMS_TO_TICKS(300)); // 保持0.3s
        break;
    case 2:
        // 右眉挑起
        FaceEmo::setEyebrowPosition(-1, -1, 1.0f, 1.0f);
        vTaskDelay(pdMS_TO_TICKS(300)); // 保持0.3s
        break;
    case 3:
        // 皱眉
        FaceEmo::setEyebrowPosition(-1, 0.0f, 0.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(300)); // 保持0.3s
        break;
    default:
        break;
    }
}

void FaceEmo::MoveMouthCorner(uint8_t style)
{
    // 左-上下 左-前后 右-上下 右-前后
    switch (style)
    {
    case 1:
        // 双嘴角前移动
        FaceEmo::setMouthCorner(-1, 0.8f, -1, 0.8f); // 前移
        vTaskDelay(pdMS_TO_TICKS(300));              // 保持0.3s
        break;
    case 2:
        // 双嘴角后移动
        FaceEmo::setMouthCorner(-1, 0.2f, -1, 0.2f); // 前移
        vTaskDelay(pdMS_TO_TICKS(300));              // 保持0.3s                                         // 保持0.3s
        break;
    case 3:
        // 左嘴角前移动
        FaceEmo::setMouthCorner(-1, 0.8f, -1, -1); // 左前移
        vTaskDelay(pdMS_TO_TICKS(300));            // 保持0.3s                                         // 保持0.3s
        break;
    case 4:
        // 左嘴角后移动
        FaceEmo::setMouthCorner(-1, 0.2f, -1, -1); // 左后移
        vTaskDelay(pdMS_TO_TICKS(300));            // 保持0.3s
        break;
    case 5:
        // 右嘴角前移动
        FaceEmo::setMouthCorner(-1, -1, -1, 0.8f); // 右前移
        vTaskDelay(pdMS_TO_TICKS(300));            // 保持0.3s
        break;
    case 6:
        // 右嘴角后移动                                         // 保持0.3s
        FaceEmo::setMouthCorner(-1, -1, -1, 0.2f); // 右后移
        vTaskDelay(pdMS_TO_TICKS(300));            // 保持0.3s
        break;
    case 7:
        // 双嘴角上移动
        FaceEmo::setMouthCorner(0.8f, -1, 0.8f, -1); // 上移
        vTaskDelay(pdMS_TO_TICKS(300));              // 保持0.3s
        break;
    case 8:
        // 双嘴角下移动
        FaceEmo::setMouthCorner(0.1f, -1, 0.1f, -1); // 下移
        vTaskDelay(pdMS_TO_TICKS(300));              // 保持0.3s
        break;
    case 9:
        // 左嘴角上移动
        FaceEmo::setMouthCorner(0.8f, -1, -1, -1); // 左上移
        vTaskDelay(pdMS_TO_TICKS(300));            // 保持0.3s
        break;
    case 10:
        // 左嘴角下移动
        FaceEmo::setMouthCorner(0.1f, -1, -1, -1); // 左下移
        vTaskDelay(pdMS_TO_TICKS(300));            // 保持0.3s
        break;
    case 11:
        // 右嘴角上移动
        FaceEmo::setMouthCorner(-1, -1, 0.8f, -1); // 右上移
        vTaskDelay(pdMS_TO_TICKS(300));            // 保持0.3s
        break;
    case 12:
        // 右嘴角下移动
        FaceEmo::setMouthCorner(-1, -1, 0.1f, -1); // 右下移
        vTaskDelay(pdMS_TO_TICKS(300));            // 保持0.3s
        break;
    default:
        break;
    }
}