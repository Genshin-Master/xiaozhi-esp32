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

void FaceEmo::setMouthShape(Mouse_Shape_e shape)
{
    // 设置嘴型
    const App_Face_Shape_t *shapeData = nullptr;

    switch (shape)
    {
    case MOUSE_STATE_OFF:
        shapeData = &mouse_shape_off;
        break;
    case MOUSE_STATE_A:
        shapeData = &mouse_shape_a;
        break;
    case MOUSE_STATE_O:
        shapeData = &mouse_shape_o;
        break;
    case MOUSE_STATE_E:
        shapeData = &mouse_shape_e;
        break;
    case MOUSE_STATE_I:
        shapeData = &mouse_shape_i;
        break;
    case MOUSE_STATE_U:
        shapeData = &mouse_shape_u;
        break;
    case MOUSE_STATE_V:
        shapeData = &mouse_shape_v;
        break;
    case MOUSE_STATE_WHISTLE_1:
        shapeData = &mouse_shape_whistle_1;
        break;
    case MOUSE_STATE_WHISTLE_2:
        shapeData = &mouse_shape_whistle_2;
        break;
    case MOUSE_STATE_WHISTLE_3:
        shapeData = &mouse_shape_whistle_3;
        break;
    case MOUSE_STATE_WHISTLE_4:
        shapeData = &mouse_shape_whistle_4;
        break;
    default:
        ESP_LOGE(TAG, "Unknown mouth shape type: %d", shape);
        return; // 无效的嘴型类型
    }

    // 设置舵机位置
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