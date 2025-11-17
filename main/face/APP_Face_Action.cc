#include "APP_Face_Action.h"
#include "APP_Face_Emo.h"
#include "APP_Face_Ctrl.h"
#include "APP_Face_Map.h"
#include "application.h"
#include <iterator>
#include "esp_log.h"
#include "bootloader_random.h"

#define TAG "APP_Face_Action"
#define PI 3.1415926f
// 缓缓睁眼
#define FACE_EMO_SLOW_EYE_MOVE(L_OPEN, R_OPEN, DURATION_MS)            \
    do                                                                 \
    {                                                                  \
        uint8_t servoIds[4] = {7, 8, 11, 12};                          \
        uint16_t speeds[4] = {0, 0, 0, 0};                             \
        uint16_t times[4] = {DURATION_MS, DURATION_MS,                 \
                             DURATION_MS, DURATION_MS};                \
        FaceController::getInstance().setServoSpeed(servoIds,          \
                                                    speeds, 4, false); \
        FaceController::getInstance().setServoTime(servoIds,           \
                                                   times, 4, false);   \
        FaceEmo::setEyeOpen((L_OPEN), (R_OPEN));                       \
        speeds[0] = speeds[1] = speeds[2] = speeds[3] = 1000;          \
        times[0] = times[1] = times[2] = times[3] = 0;                 \
        FaceController::getInstance().setServoSpeed(servoIds,          \
                                                    speeds, 4, false); \
        FaceController::getInstance().setServoTime(servoIds,           \
                                                   times, 4, false);   \
    } while (0)

// 恢复所有伺服电机正常速度和时间的宏
#define SET_ALL_SERVO_NORMAL()                                                    \
    do                                                                            \
    {                                                                             \
        uint8_t servoIds[30] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10,                    \
                                11, 12, 13, 14, 15, 16, 17, 18, 19, 20,           \
                                21, 22, 23, 24, 25, 26, 27, 28, 29, 30};          \
        uint16_t speeds[30];                                                      \
        for (int i = 0; i < 30; ++i)                                              \
            speeds[i] = 1000;                                                     \
        uint16_t times[30];                                                       \
        for (int i = 0; i < 30; ++i)                                              \
            times[i] = 0;                                                         \
        FaceController::getInstance().setServoSpeed(servoIds, speeds, 30, false); \
        FaceController::getInstance().setServoTime(servoIds, times, 30, false);   \
    } while (0)

// 减慢所有伺服电机速度和时间的宏
#define SET_ALL_SERVO_SLOW(timeVal)                                               \
    do                                                                            \
    {                                                                             \
        uint8_t servoIds[30] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10,                    \
                                11, 12, 13, 14, 15, 16, 17, 18, 19, 20,           \
                                21, 22, 23, 24, 25, 26, 27, 28, 29, 30};          \
        uint16_t speeds[30];                                                      \
        for (int i = 0; i < 30; ++i)                                              \
            speeds[i] = 0;                                                        \
        uint16_t times[30];                                                       \
        for (int i = 0; i < 30; ++i)                                              \
            times[i] = (timeVal);                                                 \
        FaceController::getInstance().setServoSpeed(servoIds, speeds, 30, false); \
        FaceController::getInstance().setServoTime(servoIds, times, 30, false);   \
    } while (0)

// 减速5，6，9，10号舵机的宏(眼球)
#define SET_EYEBALL_SERVO_SLOW(timeVal)                                          \
    do                                                                           \
    {                                                                            \
        uint8_t servoIds[4] = {5, 6, 9, 10};                                     \
        uint16_t speeds[4];                                                      \
        for (int i = 0; i < 4; ++i)                                              \
            speeds[i] = 0;                                                       \
        uint16_t times[4];                                                       \
        for (int i = 0; i < 4; ++i)                                              \
            times[i] = (timeVal);                                                \
        FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false); \
        FaceController::getInstance().setServoTime(servoIds, times, 4, false);   \
    } while (0)

// 恢复5，6，9，10号舵机的宏
#define SET_EYEBALL_SERVO_NORMAL()                                               \
    do                                                                           \
    {                                                                            \
        uint8_t servoIds[4] = {5, 6, 9, 10};                                     \
        uint16_t speeds[4];                                                      \
        for (int i = 0; i < 4; ++i)                                              \
            speeds[i] = 1000;                                                    \
        uint16_t times[4];                                                       \
        for (int i = 0; i < 4; ++i)                                              \
            times[i] = 0;                                                        \
        FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false); \
        FaceController::getInstance().setServoTime(servoIds, times, 4, false);   \
    } while (0)

FaceAction &FaceAction::getInstance()
{
    static FaceAction instance;
    return instance;
}

FaceAction::FaceAction()
{
    // 初始化表情控制器
    FaceController::getInstance().init();
    // 创建任务
    if (!isInit)
    {
        idleTaskInit();
        listenTaskInit();
        speakTaskInit();

        xTaskCreate([](void *pvParameters)
                    {
                        // 状态机
                        FaceAction::getInstance().stateMachine();
                        // 用于测试表情
                        // FaceAction::getInstance().Mouth_test();
                    },
                    "stateMachine",
                    //"Emo_test",
                    2048, NULL, 5, &faceTaskHandle);

        isInit = true;
    }
    // idleTaskInit();
    // listenTaskInit();

    // xTaskCreate([](void *pvParameters)
    //             { FaceAction::getInstance().stateMachine(); }, "stateMachine", 2048, NULL, 5, &faceTaskHandle);
}

void FaceAction::idleTaskRegister(void (*taskFn)(), uint16_t delayMs)
{
    // 注册空闲任务
    idleTasks.push_back({taskFn, delayMs});
    if (idleCircMarkPending)
    {
        idleItCirc = std::prev(idleTasks.end()); // 将循环点设为刚插入的任务
        idleCircMarkPending = false;
    }
}

void FaceAction::listenTaskRegister(void (*taskFn)(), uint16_t delayMs)
{
    // 注册监听任务
    listenTasks.push_back({taskFn, delayMs});
}

void FaceAction::speakTaskRegister(void (*taskFn)(), uint16_t delayMs)
{
    // 注册说话任务
    speakTasks.push_back({taskFn, delayMs});
}

void FaceAction::idleTaskCircPointMake()
{
    // 标记：下一次 idleTaskRegister的任务作为循环起点
    idleCircMarkPending = true;
}

void FaceAction::stateMachine_Callback_Register(std::function<void()> cb)
{
    {
        std::lock_guard<std::mutex> lk(action_mutex_);
        action_queue_.emplace_back(std::move(cb));
    }
    xTaskNotifyGive(faceTaskHandle);
}

void FaceAction::stateMachine()
{
    auto &app = Application::GetInstance();
    auto idleIt = idleTasks.begin();     // 空闲迭代器
    auto listenIt = listenTasks.begin(); // 监听迭代器
    auto speakIt = speakTasks.begin();   // 说话迭代器
    DeviceState prevState = kDeviceStateIdle;

    while (true)
    {

        DeviceState cur = app.GetDeviceState();
        TickType_t delayTicks = pdMS_TO_TICKS(100); // 默认
        switch (cur)
        {
        case kDeviceStateIdle:
        {
            if (idleTasks.empty())
            {
                break; // 无任务直接使用默认延迟
            }
            // 状态刚切回 -> 重置
            if (prevState != kDeviceStateIdle)
            {
                idleIt = idleTasks.begin();
            }

            // 执行当前任务
            if (idleIt->fn)
            {
                idleIt->fn();
            }
            delayTicks = pdMS_TO_TICKS(idleIt->delay_ms);
            ++idleIt;
            if (idleIt == idleTasks.end())
            {
                // 回绕到循环点；若未设置有效循环点，则回到头部
                idleIt = (idleItCirc == idleTasks.end()) ? idleTasks.begin() : idleItCirc;
            }
            break;
        }
        case kDeviceStateSpeaking:
            // TODO: 说话状态逻辑（嘴型/表情同步）
            if (speakTasks.empty())
            {
                break; // 无任务直接使用默认延迟
            }
            // 状态刚切回 -> 重置
            if (prevState != kDeviceStateSpeaking)
            {
                speakIt = speakTasks.begin();
            }
            // 执行当前任务
            if (speakIt->fn)
            {
                speakIt->fn();
            }
            delayTicks = pdMS_TO_TICKS(speakIt->delay_ms);
            ++speakIt;
            if (speakIt == speakTasks.end())
            {
                speakIt = speakTasks.begin(); // 循环
            }
            break;
        case kDeviceStateListening:
            // TODO: 听取状态逻辑
            if (listenTasks.empty())
            {
                break; // 无任务直接使用默认延迟
            }
            // 状态刚切回 -> 重置
            if (prevState != kDeviceStateListening)
            {
                listenIt = listenTasks.begin();
            }
            // 执行当前任务
            if (listenIt->fn)
            {
                listenIt->fn();
            }
            delayTicks = pdMS_TO_TICKS(listenIt->delay_ms);
            ++listenIt;
            if (listenIt == listenTasks.end())
            {
                listenIt = listenTasks.begin(); // 循环
            }

            break;
        default:
            delayTicks = pdMS_TO_TICKS(100);
            break;
        }
        prevState = cur;
        // 非阻塞处理所有已注册的回调（保持状态机其它任务频率）
        while (true)
        {
            std::function<void()> job;
            {
                std::lock_guard<std::mutex> lk(action_mutex_);
                if (action_queue_.empty())
                {
                    break; // 没有更多回调
                }
                job = std::move(action_queue_.front());
                action_queue_.pop_front();
            }
            if (job)
            {
                job(); // 单个回调内部应快速执行，若可能耗时可改为分发至后台任务
            }
        }
        ulTaskNotifyTake(pdTRUE, delayTicks);
    }
}

//--------------------空闲任务--------------------------
void FaceAction::idleTaskInit()
{
    //-----------------第二代头部空闲任务代码---------------------------------------

    // 初始化空闲任务
    idleTasks.clear();
    idleTaskRegister([]()
                     { 
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK); },
                     1000);

    // //1.观众欢迎语
    // idleTaskRegister([]() { //口播1     //5s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    //     SET_ALL_SERVO_NORMAL();

    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo1.p3");
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s

    //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));

    //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));

    //     FaceEmo::blinkEyes(0);
    //     app.WaitForLastSoundFinished();
    // },
    //                     5000);

    // idleTaskRegister([]() { // 口播11  //7s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo11.p3");
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(400));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
    //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(600));// 延时0.5s
    //     FaceEmo::blinkEyes(0);// 眨眼
    //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时0.5s
    //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::blinkEyes(0);// 眨眼
    //     vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
    //     FaceEmo::blinkEyes(0);// 眨眼
    //     app.WaitForLastSoundFinished();
    // },
    //                     5000);

    // idleTaskRegister([]() { //口播14        4s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo14.p3");
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
    //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     app.WaitForLastSoundFinished();
    // },
    //                     5000);

    //----------------------动作一--------------------------------

    idleTaskRegister([]() { // 喜-04
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_LOVING_1);
        SET_ALL_SERVO_NORMAL();

    },
                     5000);

    idleTaskRegister([]() { // 喜-04
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_LOVING_2);
        SET_ALL_SERVO_NORMAL();

    },
                     5000);

    idleTaskRegister([]() { // 喜-04
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_LOVING_3);
        SET_ALL_SERVO_NORMAL();

    },
                     5000);

    idleTaskRegister([]() { // 喜-05
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_HAPPY_5);
        SET_ALL_SERVO_NORMAL();

    },
                     5000);

    // 缓缓睁眼
    idleTaskRegister([]()
                     { FACE_EMO_SLOW_EYE_MOVE(0.9, 0.8, 3000); },
                     3000);

    idleTaskRegister([]() { // 喜-04
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_HAPPY_4);
        SET_ALL_SERVO_NORMAL();

    },
                     3000);

    // 缓缓睁眼
    idleTaskRegister([]()
                     { FACE_EMO_SLOW_EYE_MOVE(0.9, 0.8, 3000); },
                     3000);

    idleTaskRegister([]()
                     {
        //播放音频
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("xiaomei_1.p3");

        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s

        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(700));
        //SET_EYEBALL_SERVO_NORMAL();

        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(300));// 延时0.5s
        FaceEmo::blinkEyes(0);// 眨眼

        app.WaitForLastSoundFinished(); },
                     100);

    idleTaskRegister([]() { //
        // 播放音频
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("xiaomei_2.p3");

        vTaskDelay(pdMS_TO_TICKS(100));  // 延时1s
        FaceEmo::blinkEyes(0);           // 眨眼
        vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
        FaceEmo::blinkEyes(0);           // 眨眼
        vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
        // SET_EYEBALL_SERVO_SLOW(600);

        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1); // 动眼球
        vTaskDelay(pdMS_TO_TICKS(600));
        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(600));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(1000));
        // SET_EYEBALL_SERVO_NORMAL();
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500)); // 延时0.5s
        FaceEmo::blinkEyes(0);          // 眨眼
        app.WaitForLastSoundFinished();
        vTaskDelay(pdMS_TO_TICKS(1000)); // 延时1s

        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
        SET_ALL_SERVO_NORMAL();

    },
                     2000);

    idleTaskRegister([]()
                     { 
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
        SET_ALL_SERVO_NORMAL(); },
                     3000);

    // delicious-02
    idleTaskRegister([]() { // delicious-02
        SET_ALL_SERVO_SLOW(1000);
        FaceEmo::displayEmo(APP_FACE_DELICIOUS_FIRST_3);
        FaceEmo::displayEmo(APP_FACE_DELICIOUS_3);
        SET_ALL_SERVO_NORMAL();
    },
                     3000);

    // 口型-off
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500); 
        FaceEmo::setMouthShape(MOUTH_STATE_OFF); 
        SET_ALL_SERVO_NORMAL(); },
                     1000);

    // 单挑眉
    idleTaskRegister([]()
                     {
        FaceEmo::PickEyebrow(1);
        FaceEmo::setEyebrowPosition(0.5f, 0.5f, -1, -1);
        vTaskDelay(pdMS_TO_TICKS(500));//延时0.5s
        FaceEmo::PickEyebrow(1);
        FaceEmo::setEyebrowPosition(0.5f, 0.5f, -1, -1);

                         vTaskDelay(pdMS_TO_TICKS(1000)); // 延时0.5s
                         SET_ALL_SERVO_SLOW(500);
                         FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
                         SET_ALL_SERVO_NORMAL(); },
                     3000);

    // 表情shocked-01                            负面情绪-1
    idleTaskRegister([]() { // shocked-01
        SET_ALL_SERVO_SLOW(1000);
        FaceEmo::displayEmo(APP_FACE_SHOCKED_FIRST_1);
        FaceEmo::displayEmo(APP_FACE_SHOCKED_1);
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
        SET_ALL_SERVO_NORMAL();
    },
                     2000);

    // 口型-off
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(600); 
        FaceEmo::setMouthShape(MOUTH_STATE_OFF); 
        SET_ALL_SERVO_NORMAL(); },
                     1000);

    // 眨眼两次
    idleTaskRegister([]() { // 眨眼
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(1000));
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);

        SET_ALL_SERVO_NORMAL();
    },
                     3000);

    // 乐-02
    idleTaskRegister([]() { // 乐-02
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_FUNNY_FIRST_2);
        FaceEmo::displayEmo(APP_FACE_FUNNY_2);
        SET_ALL_SERVO_NORMAL();
    },
                     3000);
    // 平-01
    idleTaskRegister([]()
                     { 
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
        SET_ALL_SERVO_NORMAL(); },
                     2000);

    // 眼睛右看
    idleTaskRegister([]()
                     { 
                        SET_ALL_SERVO_SLOW(200);
                        FaceEmo::setEyePosition(1.0f, 0.5f, 1.0f, 0.5f);
                        vTaskDelay(pdMS_TO_TICKS(500));//延时0.5s                        
                        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);//回中间
                        SET_ALL_SERVO_NORMAL();
                        vTaskDelay(pdMS_TO_TICKS(1000));//延时1s
                        SET_ALL_SERVO_SLOW(500);
                        FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
                        
                        SET_ALL_SERVO_NORMAL(); },
                     3000);

    // kissy-03
    idleTaskRegister([]() { // kissy-03
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_KISSY_FIRST_3);
        FaceEmo::displayEmo(APP_FACE_KISSY_3);
        SET_ALL_SERVO_NORMAL();
    },
                     3000);

    // 嘴型-off
    idleTaskRegister([]()
                     {
                         SET_ALL_SERVO_SLOW(600);
                         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
                         FaceEmo::setEyeOpen(0.9, 0.8);
                         SET_ALL_SERVO_NORMAL();
                         // 睁眼
                     },
                     1000);

    // 挑右眉2次
    idleTaskRegister([]()
                     {
                         FaceEmo::PickEyebrow(2);
                         FaceEmo::setEyebrowPosition(0.4f, 0.4f, 0.4f, 0.4f);
                         // FaceEmo::displayEmo(APP_FACE_KISSY_3);
                         // FaceEmo::setMouthShape(MOUTH_STATE_OFF);
                         vTaskDelay(pdMS_TO_TICKS(500)); // 延时0.5s
                         FaceEmo::PickEyebrow(2);
                         FaceEmo::setEyebrowPosition(0.5f, 0.5f, 0.5f, 0.5f);
                         // FaceEmo::displayEmo(APP_FACE_KISSY_3);
                         // FaceEmo::setMouthShape(MOUTH_STATE_OFF);
                         vTaskDelay(pdMS_TO_TICKS(1000)); // 延时1s
                         SET_ALL_SERVO_SLOW(500);
                         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
                         SET_ALL_SERVO_NORMAL(); },
                     3000);

    // 惊讶-03                                       负面情绪-2
    idleTaskRegister([]() { // 惊讶-03
        SET_ALL_SERVO_SLOW(200);
        FaceEmo::displayEmo(APP_FACE_SURPRISE_FIRST_4);
        FaceEmo::displayEmo(APP_FACE_SURPRISE_4);
        SET_ALL_SERVO_NORMAL();
    },
                     2000);

    // 嘴型-off
    idleTaskRegister([]()
                     { 
        SET_ALL_SERVO_SLOW(700); 
        FaceEmo::setMouthShape(MOUTH_STATE_OFF); 
        SET_ALL_SERVO_NORMAL(); },
                     1000);

    // 眨眼两次
    idleTaskRegister([]() { // 眨眼
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(400));
        FaceEmo::blinkEyes(0);
        // 延时1s
        vTaskDelay(pdMS_TO_TICKS(1000));

        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);

        SET_ALL_SERVO_NORMAL();
    },
                     3000);

    // cool-01
    idleTaskRegister([]() { // cool-01
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_COOL_FIRST_3);
        FaceEmo::displayEmo(APP_FACE_COOL_3);
        SET_ALL_SERVO_NORMAL();
    },
                     2000);

    // 左眼闭合
    idleTaskRegister([]() { // winking-两次
        SET_ALL_SERVO_SLOW(250);
        FaceEmo::setEyeOpen(0.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(1500)); // 延时0.5s
        FaceEmo::setEyeOpen(0.8f, -1);
        vTaskDelay(pdMS_TO_TICKS(1000)); // 延时0.5s

        FaceEmo::setEyeOpen(0.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(1500)); // 延时0.5s
        FaceEmo::setEyeOpen(0.8f, -1);
        SET_ALL_SERVO_NORMAL();

        vTaskDelay(pdMS_TO_TICKS(1000)); // 延时1s
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);

        SET_ALL_SERVO_NORMAL();
    },
                     3000);

    // laughing-01
    idleTaskRegister([]() { // laughING-01
        SET_ALL_SERVO_SLOW(600);
        FaceEmo::displayEmo(APP_FACE_LAUGHING_FIRST_2);
        FaceEmo::displayEmo(APP_FACE_LAUGHING_2);
        SET_ALL_SERVO_NORMAL();
    },
                     2000);

    // 嘴型-off
    idleTaskRegister([]()
                     { 
        SET_ALL_SERVO_SLOW(600); 
        FaceEmo::setMouthShape(MOUTH_STATE_OFF); 
        SET_ALL_SERVO_NORMAL(); },
                     2000);
    // 双嘴角上扬
    idleTaskRegister([]()
                     { 
        //减速所有舵机
        SET_ALL_SERVO_SLOW(600);        
        FaceEmo::MoveMouthCorner(7); // 双上移
        //延时1s
        vTaskDelay(pdMS_TO_TICKS(1000));
        //恢复嘴角
        FaceEmo::displayEmo(APP_FACE_LAUGHING_1);
        FaceEmo::setMouthShape(MOUTH_STATE_OFF); 
        SET_ALL_SERVO_NORMAL();

        vTaskDelay(pdMS_TO_TICKS(1000));//延时1s

        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
        FaceEmo::setMouthShape(MOUTH_STATE_OFF); 
        SET_ALL_SERVO_NORMAL(); },
                     3000);

    // 恐-01                             负面情绪-3
    idleTaskRegister([]() { // 恐-01
        SET_ALL_SERVO_SLOW(400);
        FaceEmo::displayEmo(APP_FACE_FEAR_FIRST_2);
        FaceEmo::displayEmo(APP_FACE_FEAR_2);
        SET_ALL_SERVO_NORMAL();
    },
                     2000);

    // 嘴型-off
    idleTaskRegister([]()
                     { 
        SET_ALL_SERVO_SLOW(600); 
        FaceEmo::setMouthShape(MOUTH_STATE_OFF); 
        SET_ALL_SERVO_NORMAL(); },
                     1000);

    // 眨眼2次
    idleTaskRegister([]() { // 眨眼
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(400));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(1000));
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
        FaceEmo::setMouthShape(MOUTH_STATE_OFF);
        SET_ALL_SERVO_NORMAL();
    },
                     3000);

    // //平-03
    // idleTaskRegister([]() { // 平-03
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
    //     SET_ALL_SERVO_NORMAL();
    // },
    //                  3000);

    // confident-01
    idleTaskRegister([]() { // confident-01
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_CONFIDENT_FIRST_1);
        FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
        SET_ALL_SERVO_NORMAL();
    },
                     2000);

    // 转眼珠
    //  ----------------转眼-开始------------------------------------
    idleTaskRegister([]() { // 减速
        uint8_t servoIds[4] = {5, 6, 9, 10};
        uint16_t speeds[4] = {0, 0, 0, 0};        // 设置速度
        uint16_t times[4] = {100, 100, 100, 100}; // 设置时间
        FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
        FaceController::getInstance().setServoTime(servoIds, times, 4, false);
    },
                     1000);

    for (uint8_t i = 0; i < 20; ++i)
    {
        // Create a copy of i that we can capture
        idleTaskRegister([]() { // 向左看 - capture by value
            static int8_t captured_i = 0;
            FaceEmo::setEyePosition(0.5f, captured_i * 0.1f * PI);
            --captured_i;
        },
                         100);
    }

    idleTaskRegister([]()
                     { 
            // 恢复舵机速度和时间
            uint8_t servoIds[4] = {5, 6, 9, 10};
            uint16_t speeds[4] = {1000, 1000, 1000, 1000}; // 设置速度
            uint16_t times[4] = {0, 0, 0, 0};              // 设置时间
            FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
            FaceController::getInstance().setServoTime(servoIds, times, 4, false);
            SET_ALL_SERVO_SLOW(500);            
            FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
            SET_ALL_SERVO_NORMAL(); },
                     2000);
    //----------------------转眼结束-------------------------------

    // 眨眼2次
    idleTaskRegister([]() { // 眨眼
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(400));
        FaceEmo::blinkEyes(0);
    },
                     1000);
    // 缓缓闭眼
    idleTaskRegister([]()
                     { FACE_EMO_SLOW_EYE_MOVE(0.0f, 0.0f, 4000); },
                     2000);
    // 所有电机休息
    idleTaskRegister([]()
                     { FaceEmo::resetAll(); }, 10000);

    // idleTaskRegister([]() { //口播13  5s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo13.p3");
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
    //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::blinkEyes(0);

    //     app.WaitForLastSoundFinished();
    // },
    //                     5000);

    // idleTaskRegister([]() { //口播15        4s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_CONFIDENT_2);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo15.p3");

    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
    //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     app.WaitForLastSoundFinished();
    // },
    //                     5000);

    // idleTaskRegister([]() { // 口播16       5.6s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_FUNNY_2);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo16.p3");
    //     // 眨眼
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(300));//延时0.3s
    //     FaceEmo::blinkEyes(0);// 眨眼
    //     vTaskDelay(pdMS_TO_TICKS(2000));//延时2s
    //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左右中看
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(300));//延时0.3s
    //     FaceEmo::blinkEyes(0);// 眨眼
    //     app.WaitForLastSoundFinished();
    // },
    //                  5000);

    //--------------------动作二--------------------------------
    //.................................动作2........................................
    // 缓缓睁眼
    idleTaskRegister([]()
                     { FACE_EMO_SLOW_EYE_MOVE(0.9, 0.8, 1000); },
                     4000);

    idleTaskRegister([]() { // 公司介绍-1
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("intro_1.p3");
        vTaskDelay(pdMS_TO_TICKS(100));
        FaceEmo::blinkEyes(0);          // 眨眼
        vTaskDelay(pdMS_TO_TICKS(300)); // 延时0.3s
        FaceEmo::blinkEyes(0);          // 眨眼
        vTaskDelay(pdMS_TO_TICKS(500)); // 延时2s

        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); // 左右中看
        // vTaskDelay(pdMS_TO_TICKS(400));
        // FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        app.WaitForLastSoundFinished();
    },
                     100);

    idleTaskRegister([]() { // 公司介绍-2           //动作设计时间过长
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("intro_2.p3");
        vTaskDelay(pdMS_TO_TICKS(100));
        FaceEmo::blinkEyes(0);          // 眨眼
        vTaskDelay(pdMS_TO_TICKS(500)); // 延时0.5s

        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1); // 右中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        // 左中看
        //  FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
        //  vTaskDelay(pdMS_TO_TICKS(500));
        //  FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        FaceEmo::blinkEyes(0); // 眨眼
        app.WaitForLastSoundFinished();
        // 延时
    },
                     100);

    idleTaskRegister([]() { // 公司介绍-3
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("intro_3.p3");
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500));              // 延时0.5s
        FaceEmo::blinkEyes(0);                       // 眨眼
        vTaskDelay(pdMS_TO_TICKS(2000));             // 延时2s
        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1); // 右左中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(1000));
        FaceEmo::blinkEyes(0); // 眨眼

        app.WaitForLastSoundFinished();
    },
                     100);

    idleTaskRegister([]() { // 公司介绍-4
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("intro_4.p3");
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
        FaceEmo::blinkEyes(0);           // 眨眼
        vTaskDelay(pdMS_TO_TICKS(2000)); // 延时2s

        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); // 左中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(1000));
        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1); // 右中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);

        FaceEmo::blinkEyes(0);          // 眨眼
        vTaskDelay(pdMS_TO_TICKS(500)); // 延时0.5s
        FaceEmo::blinkEyes(0);          // 眨眼
        app.WaitForLastSoundFinished();
    },
                     100);

    idleTaskRegister([]() { // 公司介绍-5
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("intro_5.p3");
        vTaskDelay(pdMS_TO_TICKS(100));
        // 眨眼
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(800)); // 延时1s

        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); // 左中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(700));
        // FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
        // vTaskDelay(pdMS_TO_TICKS(500));
        // FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        // vTaskDelay(pdMS_TO_TICKS(1000));
        FaceEmo::blinkEyes(0);

        app.WaitForLastSoundFinished();
    },
                     100);

    idleTaskRegister([]() { // 公司介绍-6   //3.3s
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("intro_6.p3");
        vTaskDelay(pdMS_TO_TICKS(100));

        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500)); // 延时0.5s
        FaceEmo::blinkEyes(0);          // 眨眼
        vTaskDelay(pdMS_TO_TICKS(600)); // 延时2s

        // SET_EYEBALL_SERVO_SLOW(600);
        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); // 左右中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        // SET_EYEBALL_SERVO_NORMAL();

        FaceEmo::blinkEyes(0);
        // vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
        app.WaitForLastSoundFinished();
    },
                     100);

    idleTaskRegister([]() { // 公司介绍-7       //4.2s
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("intro_7.p3");
        vTaskDelay(pdMS_TO_TICKS(100));
        // 眨眼
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500)); // 延时2s

        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); // 左中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(600));
        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1); // 右中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));

        FaceEmo::blinkEyes(0);
        // vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
        app.WaitForLastSoundFinished();
    },
                     100);

    idleTaskRegister([]() { // 公司介绍-8       //3.6s
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("intro_8.p3");
        vTaskDelay(pdMS_TO_TICKS(100));
        // 眨眼两次
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(1000)); // 延时0.5s

        SET_EYEBALL_SERVO_SLOW(500);
        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1); // 右左中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        SET_EYEBALL_SERVO_NORMAL();

        FaceEmo::blinkEyes(0); // 眨眼
        app.WaitForLastSoundFinished();
    },
                     100);

    idleTaskRegister([]() { // 公司介绍-9
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_SPEAK);
        app.PlaySound("intro_9.p3");
        vTaskDelay(pdMS_TO_TICKS(100));
        // 眨眼
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(400));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500)); // 延时2s

        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); // 左中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(1000));

        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(400)); // 延时0.5s
        FaceEmo::blinkEyes(0);          // 眨眼
        vTaskDelay(pdMS_TO_TICKS(600)); // 延时0.5s

        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1); // 右中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(600));

        FaceEmo::blinkEyes(0);          // 眨眼
        vTaskDelay(pdMS_TO_TICKS(400)); // 延时0.5s
        // FaceEmo::blinkEyes(0);// 眨眼

        app.WaitForLastSoundFinished();
    },
                     2000);
    // 平-03
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
        SET_ALL_SERVO_NORMAL(); },
                     3000);
    // 眨眼
    idleTaskRegister([]()
                     { FaceEmo::blinkEyes(0); },
                     500);
    // 眨眼
    idleTaskRegister([]()
                     { FaceEmo::blinkEyes(0); },
                     1000);
    // 乐-04
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(300);
        FaceEmo::displayEmo(APP_FACE_FUNNY_FIRST_4);
        FaceEmo::displayEmo(APP_FACE_FUNNY_4);
        SET_ALL_SERVO_NORMAL(); },
                     3000);
    // 闭嘴
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::setMouthShape(MOUTH_STATE_OFF);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // 双挑眉
    idleTaskRegister([]()
                     {
        FaceEmo::PickEyebrow(0);
        FaceEmo::setEyebrowPosition(0.5f, 0.5f, 0.5f, 0.5f);
        //FaceEmo::displayEmo(APP_FACE_FUNNY_4);
        //FaceEmo::setMouthShape(MOUTH_STATE_OFF);
        vTaskDelay(pdMS_TO_TICKS(500));//延时0.5s
        FaceEmo::PickEyebrow(0);
        FaceEmo::setEyebrowPosition(0.5f, 0.5f, 0.5f, 0.5f);
        //FaceEmo::displayEmo(APP_FACE_FUNNY_4);
        //FaceEmo::setMouthShape(MOUTH_STATE_OFF);
        vTaskDelay(pdMS_TO_TICKS(1000));//延时1s

        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // 哀-01                         负面情绪-4
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(400);
        FaceEmo::displayEmo(APP_FACE_SAD_FIRST_4);
        FaceEmo::displayEmo(APP_FACE_SAD_4);
        SET_ALL_SERVO_NORMAL(); },
                     2000);
    // 闭嘴
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(600);
        FaceEmo::setMouthShape(MOUTH_STATE_OFF);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // 嘴角下扬
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(400);
        FaceEmo::MoveMouthCorner(8);
        SET_ALL_SERVO_NORMAL();
        vTaskDelay(pdMS_TO_TICKS(1000));//延时1s
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // relaxed-01
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_RELAXED_FIRST_1);
        FaceEmo::displayEmo(APP_FACE_RELAXED_1);
        SET_ALL_SERVO_NORMAL(); },
                     3000);
    // 眨眼
    idleTaskRegister([]()
                     { FaceEmo::blinkEyes(0); },
                     500);
    // 眨眼
    idleTaskRegister([]()
                     {
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(1000));// 延时1s
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // relaxed-03
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_RELAXED_FIRST_3);
        FaceEmo::displayEmo(APP_FACE_RELAXED_3);
        SET_ALL_SERVO_NORMAL(); },
                     3000);

    // 睁眼
    idleTaskRegister([]()
                     {
        //减速所有舵机
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
        FaceEmo::setEyeOpen(0.8f, 0.8f);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // 眼睛向左看
    idleTaskRegister([]()
                     { FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); },
                     1000);
    // 眼睛向右看
    idleTaskRegister([]()
                     { FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1); },
                     1000);

    // 眼睛居中
    idleTaskRegister([]()
                     {
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
        vTaskDelay(pdMS_TO_TICKS(1000)); //延时1s
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_5);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // 恐-03                         负面情绪-5
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(300);
        FaceEmo::displayEmo(APP_FACE_FEAR_FIRST_3);
        FaceEmo::displayEmo(APP_FACE_FEAR_3);
        SET_ALL_SERVO_NORMAL(); },
                     2000);
    // 闭嘴
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(600);
        FaceEmo::setMouthShape(MOUTH_STATE_OFF);
        SET_ALL_SERVO_NORMAL(); },
                     1000);

    // 眨眼
    idleTaskRegister([]()
                     { FaceEmo::blinkEyes(0); },
                     500);
    // 眨眼
    idleTaskRegister([]()
                     {
                         FaceEmo::blinkEyes(0);
                         // SET_ALL_SERVO_SLOW(500);
                         // FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);
                         // FaceEmo::displayEmo(APP_FACE_FEAR_FIRST_3);
                         // SET_ALL_SERVO_NORMAL();
                     },
                     1000);
    // 平-04
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);
        SET_ALL_SERVO_NORMAL(); },
                     3000);
    // 挑左眉
    idleTaskRegister([]()
                     {
        FaceEmo::PickEyebrow(1);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);
        vTaskDelay(pdMS_TO_TICKS(500)); //延时0.5s
        FaceEmo::PickEyebrow(1);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);; },
                     1000);
    // delicious-03
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_DELICIOUS_FIRST_2);
        FaceEmo::displayEmo(APP_FACE_DELICIOUS_2);
        SET_ALL_SERVO_NORMAL(); },
                     3000);
    // 闭嘴
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::setMouthShape(MOUTH_STATE_OFF);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // 睁眼
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(400);
        FaceEmo::setEyeOpen(0.9f, 0.8f);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // //缓缓闭眼
    // idleTaskRegister([](){
    //     SET_ALL_SERVO_SLOW(400);
    //     FaceEmo::setEyeOpen(0.9f, 0.8f);
    //     SET_ALL_SERVO_NORMAL();
    // },
    //                  1000);

    // 双嘴后扬
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(400);
        FaceEmo::MoveMouthCorner(2);
        SET_ALL_SERVO_NORMAL();
        vTaskDelay(pdMS_TO_TICKS(1000));//延时1s
        SET_ALL_SERVO_SLOW(600);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
        SET_ALL_SERVO_NORMAL(); },
                     1000);

    // 怒-04                                         负面情绪-6
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(400);
        FaceEmo::displayEmo(APP_FACE_FEAR_FIRST_4);
        FaceEmo::displayEmo(APP_FACE_ANGRY_4);
        SET_ALL_SERVO_NORMAL(); },
                     2000);

    // 眼睛居中
    idleTaskRegister([]()
                     {
        SET_EYEBALL_SERVO_SLOW(500);
        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);                             
        SET_EYEBALL_SERVO_NORMAL();
        
        vTaskDelay(pdMS_TO_TICKS(1000)); //延时1s
        SET_ALL_SERVO_SLOW(600);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
        SET_ALL_SERVO_NORMAL(); },
                     1000);

    // 喜-02
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_HAPPY_FIRST_2);
        FaceEmo::displayEmo(APP_FACE_HAPPY_2);
        SET_ALL_SERVO_NORMAL(); },
                     3000);
    // 闭嘴
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::setMouthShape(MOUTH_STATE_OFF);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // 逆转眼睛
    //  ----------------转眼-开始------------------------------------
    idleTaskRegister([]() { // 减速
        uint8_t servoIds[4] = {5, 6, 9, 10};
        uint16_t speeds[4] = {0, 0, 0, 0};        // 设置速度
        uint16_t times[4] = {100, 100, 100, 100}; // 设置时间
        FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
        FaceController::getInstance().setServoTime(servoIds, times, 4, false);
    },
                     1000);

    for (uint8_t i = 0; i < 20; ++i)
    {
        // Create a copy of i that we can capture
        idleTaskRegister([]() { // 向左看 - capture by value
            static int8_t captured_i = 0;
            FaceEmo::setEyePosition(0.5f, captured_i * 0.1f * PI);
            --captured_i;
        },
                         100);
    }

    idleTaskRegister([]() { // 有趣
        // 恢复舵机速度和时间
        uint8_t servoIds[4] = {5, 6, 9, 10};
        uint16_t speeds[4] = {1000, 1000, 1000, 1000}; // 设置速度
        uint16_t times[4] = {0, 0, 0, 0};              // 设置时间
        FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
        FaceController::getInstance().setServoTime(servoIds, times, 4, false);
        SET_ALL_SERVO_SLOW(300);
        FaceEmo::displayEmo(APP_FACE_HAPPY_2);
        FaceEmo::setMouthShape(MOUTH_STATE_OFF);
        SET_ALL_SERVO_NORMAL();
        vTaskDelay(pdMS_TO_TICKS(1000)); // 延时1s
        SET_ALL_SERVO_SLOW(300);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);

        SET_ALL_SERVO_NORMAL();

    },
                     3000);
    // ----------------转眼-结束------------------------------------
    // SLEEPY-01
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_SLEEPY_FIRST_2);
        FaceEmo::displayEmo(APP_FACE_SLEEPY_2);
        SET_ALL_SERVO_NORMAL(); },
                     3000);
    // 眼睛居中
    idleTaskRegister([]()
                     { FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f); },
                     1000);
    // 睁眼
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::setEyeOpen(0.8f, 0.8f);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // 眨眼
    idleTaskRegister([]()
                     { FaceEmo::blinkEyes(0); },
                     500);
    // 眨眼
    idleTaskRegister([]()
                     {
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(1000));// 延时1s
        SET_ALL_SERVO_SLOW(600);
        FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
        SET_ALL_SERVO_NORMAL(); },
                     1000);
    // confused-03                       负面情绪-7
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_CONFUSED_FIRST_2);
        FaceEmo::displayEmo(APP_FACE_CONFUSED_2);
        SET_ALL_SERVO_NORMAL(); },
                     3000);
    // 眼睛居中
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
        SET_ALL_SERVO_NORMAL(); },
                     1000);

    // 平-03
    idleTaskRegister([]()
                     {
                         SET_ALL_SERVO_SLOW(500);
                         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
                         SET_ALL_SERVO_NORMAL(); },
                     1000);

    // 喜-01
    idleTaskRegister([]()
                     {
        SET_ALL_SERVO_SLOW(500);
        FaceEmo::displayEmo(APP_FACE_HAPPY_FIRST_1);
        FaceEmo::displayEmo(APP_FACE_HAPPY_1);
        SET_ALL_SERVO_NORMAL(); },
                     2000);

    idleTaskRegister([]()
                     {
        auto &app = Application::GetInstance();
        auto &map = FaceMap::getInstance();
        map.setMapMode(MAP_MODEL_WHISTLE);
        app.PlaySound("tiger01.p3");
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
        FaceEmo::blinkEyes(0);// 眨眼
        vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
        //SET_EYEBALL_SERVO_SLOW(600);
        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左右中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        //SET_EYEBALL_SERVO_NORMAL();
        vTaskDelay(pdMS_TO_TICKS(1000));
        FaceEmo::blinkEyes(0);
        vTaskDelay(pdMS_TO_TICKS(400));// 延时0.4s
        FaceEmo::blinkEyes(0);// 眨眼
        vTaskDelay(pdMS_TO_TICKS(500));// 延时1s
        FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); //左中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        vTaskDelay(pdMS_TO_TICKS(1000));
        FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
        vTaskDelay(pdMS_TO_TICKS(500));
        FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
        //眼球舵机减速
        // SET_EYEBALL_SERVO_SLOW(600);
        // FaceEmo::blinkEyes(0);
        // SET_EYEBALL_SERVO_NORMAL(); //恢复眼球舵机速度

        app.WaitForLastSoundFinished();
        map.setMapMode(MAP_MODEL_SPEAK); },
                     3000);
    // 缓缓闭眼
    idleTaskRegister([]()
                     { FACE_EMO_SLOW_EYE_MOVE(0.0, 0.0, 3000); },
                     4000);

    // 所有电机休息
    idleTaskRegister([]()
                     { FaceEmo::resetAll(); }, 10000);

    //

    // idleTaskRegister([]() { // 口播9        //4.8s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_FUNNY_2);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo9.p3");

    //     // 眨眼
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(300));//延时0.3s
    //     FaceEmo::blinkEyes(0);// 眨眼
    //     vTaskDelay(pdMS_TO_TICKS(2000));//延时2s

    //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左右中看
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     app.WaitForLastSoundFinished();
    // },
    //                  2000);

    // idleTaskRegister([]() { //口播13  5s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo13.p3");
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
    //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::blinkEyes(0);

    //     app.WaitForLastSoundFinished();
    // },
    //                     5000);

    // idleTaskRegister([]() { //口播14        4s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo14.p3");
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
    //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     app.WaitForLastSoundFinished();
    // },
    //                     5000);

    // idleTaskRegister([]() { //口播15        4s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_CONFIDENT_2);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo15.p3");
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
    //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::blinkEyes(0);
    //     // 延时0.5s
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     // 眨眼
    //     FaceEmo::blinkEyes(0);
    //     app.WaitForLastSoundFinished();
    // },
    //                     5000);

    // idleTaskRegister([]() { // 口播16       5.6s
    //     SET_ALL_SERVO_SLOW(500);
    //     FaceEmo::displayEmo(APP_FACE_FUNNY_2);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    //     SET_ALL_SERVO_NORMAL();
    //     auto &app = Application::GetInstance();
    //     auto &map = FaceMap::getInstance();
    //     map.setMapMode(MAP_MODEL_SPEAK);
    //     app.PlaySound("koubo16.p3");
    //     // 眨眼
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(300));//延时0.3s
    //     FaceEmo::blinkEyes(0);// 眨眼
    //     vTaskDelay(pdMS_TO_TICKS(2000));//延时2s
    //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左右中看
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     FaceEmo::blinkEyes(0);
    //     vTaskDelay(pdMS_TO_TICKS(300));//延时0.3s
    //     FaceEmo::blinkEyes(0);// 眨眼
    //     app.WaitForLastSoundFinished();
    // },
    //                  5000);

    //-----------------------第二代头部空闲任务代码-end--------------------------

    //-----------------------第三代头部空闲任务代码------------------------------------------------------------------------
    //-----------------------------------------------------------------------
    /*
  // //----------------------动作一--------------------------------
     idleTaskRegister([]() { // 喜-04
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_HAPPY_4);
         SET_ALL_SERVO_NORMAL();

         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(700));


     },
                      3000);


     //缓缓睁眼
     idleTaskRegister([]()
                      {
                         FACE_EMO_SLOW_EYE_MOVE(0.8, 0.8, 3000);
                     },
                      3000);

     idleTaskRegister([]() {
         //播放音频
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("xiaomei_1.p3");
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(700));
         //SET_EYEBALL_SERVO_NORMAL();

         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(300));// 延时0.5s
         FaceEmo::blinkEyes(0);// 眨眼

         app.WaitForLastSoundFinished();
     },
                      100);

     idleTaskRegister([]() { //
         //播放音频
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("xiaomei_2.p3");

         vTaskDelay(pdMS_TO_TICKS(100));// 延时1s
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
         //SET_EYEBALL_SERVO_SLOW(600);

         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);    //动眼球
         vTaskDelay(pdMS_TO_TICKS(600));
         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(600));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(1000));
         //SET_EYEBALL_SERVO_NORMAL();
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         FaceEmo::blinkEyes(0);// 眨眼
         app.WaitForLastSoundFinished();
         vTaskDelay(pdMS_TO_TICKS(1000));// 延时1s

         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
         SET_ALL_SERVO_NORMAL();

     },
                      2000);


     // idleTaskRegister([]() {
     //     SET_ALL_SERVO_SLOW(500);
     //     FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
     //     SET_ALL_SERVO_NORMAL();
     // },
     //                  3000);

     //delicious-02
     idleTaskRegister([]() { // delicious-02
         SET_ALL_SERVO_SLOW(1000);
         //FaceEmo::displayEmo(APP_FACE_HAPPY_FIRST_4);
         FaceEmo::displayEmo(APP_FACE_DELICIOUS_2);
         SET_ALL_SERVO_NORMAL();
     },
                      3000);

     //口型-off
     idleTaskRegister([]()
                      {
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      1000);

     //单挑眉
     idleTaskRegister([]() {
         FaceEmo::PickEyebrow(1);
         FaceEmo::setEyebrowPosition(0.5f, 0.5f, -1, -1);
         vTaskDelay(pdMS_TO_TICKS(500));//延时0.5s
         FaceEmo::PickEyebrow(1);
         FaceEmo::setEyebrowPosition(0.5f, 0.5f, -1, -1);

         vTaskDelay(pdMS_TO_TICKS(1000));//延时0.5s
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
         SET_ALL_SERVO_NORMAL();

     },
                      3000);

     //表情shocked-01                            负面情绪-1
     idleTaskRegister([]() { // shocked-01
         SET_ALL_SERVO_SLOW(1000);
         //FaceEmo::displayEmo(APP_FACE_DELICIOUS_FIRST_2);
         FaceEmo::displayEmo(APP_FACE_SHOCKED_1);
         FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
         SET_ALL_SERVO_NORMAL();
     },
                      2000);

     //口型-off
     idleTaskRegister([]()
                      {
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      1000);

     //眨眼两次
     idleTaskRegister([]() { // 眨眼
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(1000));
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);

         SET_ALL_SERVO_NORMAL();
     },
                      3000);


     //乐-02
     idleTaskRegister([]() { // 乐-02
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_SHOCKED_FIRST_1);
         FaceEmo::displayEmo(APP_FACE_FUNNY_2);
         SET_ALL_SERVO_NORMAL();
     },
                      3000);

     //眼睛右看
     idleTaskRegister([]()
                      {
                         SET_ALL_SERVO_SLOW(200);
                         FaceEmo::setEyePosition(1.0f, 0.5f, 1.0f, 0.5f);
                         vTaskDelay(pdMS_TO_TICKS(500));//延时0.5s
                         FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);//回中间
                         SET_ALL_SERVO_NORMAL();
                         vTaskDelay(pdMS_TO_TICKS(1000));//延时1s
                         SET_ALL_SERVO_SLOW(500);
                         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);

                         SET_ALL_SERVO_NORMAL();
                      },
                      3000);

     //kissy-03
     idleTaskRegister([]() { // kissy-03
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_FUNNY_FIRST_2);
         FaceEmo::displayEmo(APP_FACE_KISSY_3);
         SET_ALL_SERVO_NORMAL();
     },
                      3000);

     //嘴型-off
     idleTaskRegister([]()
                      {
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         FaceEmo::setEyeOpen(0.9,0.8);
         SET_ALL_SERVO_NORMAL();
         //睁眼


      },
                      1000);

     //挑右眉2次
     idleTaskRegister([]() {
         FaceEmo::PickEyebrow(2);
         FaceEmo::setEyebrowPosition(0.4f, 0.4f, 0.4f, 0.4f);
         //FaceEmo::displayEmo(APP_FACE_KISSY_3);
         //FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         vTaskDelay(pdMS_TO_TICKS(500));//延时0.5s
         FaceEmo::PickEyebrow(2);
         FaceEmo::setEyebrowPosition(0.5f, 0.5f, 0.5f, 0.5f);
         //FaceEmo::displayEmo(APP_FACE_KISSY_3);
         //FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         vTaskDelay(pdMS_TO_TICKS(1000));//延时1s
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
         SET_ALL_SERVO_NORMAL();


     },
                      3000);

     //惊讶-03                                       负面情绪-2
     idleTaskRegister([]() { // 惊讶-03
         SET_ALL_SERVO_SLOW(200);
         //FaceEmo::displayEmo(APP_FACE_KISSY_FIRST_3);
         FaceEmo::displayEmo(APP_FACE_SURPRISE_3);
         SET_ALL_SERVO_NORMAL();
     },
                      2000);

     //嘴型-off
     idleTaskRegister([]()
                      {
         SET_ALL_SERVO_SLOW(700);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      1000);

     //眨眼两次
     idleTaskRegister([]() { // 眨眼
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(400));
         FaceEmo::blinkEyes(0);
         //延时1s
         vTaskDelay(pdMS_TO_TICKS(1000));

         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);

         SET_ALL_SERVO_NORMAL();
     },
                      3000);

     //cool-01
     idleTaskRegister([]() { // cool-01
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_SURPRISE_FIRST_3);
         FaceEmo::displayEmo(APP_FACE_COOL_1);
         SET_ALL_SERVO_NORMAL();
     },
                      2000);

     //左眼闭合
     idleTaskRegister([]() { // winking-两次
         SET_ALL_SERVO_SLOW(250);
         FaceEmo::setEyeOpen(0.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(1500));//延时0.5s
         FaceEmo::setEyeOpen(0.8f, -1);
         vTaskDelay(pdMS_TO_TICKS(1000));//延时0.5s

         FaceEmo::setEyeOpen(0.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(1500));//延时0.5s
         FaceEmo::setEyeOpen(0.8f, -1);
         SET_ALL_SERVO_NORMAL();

         vTaskDelay(pdMS_TO_TICKS(1000));//延时1s
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);

         SET_ALL_SERVO_NORMAL();
     },
                      3000);

     //laughing-01
     idleTaskRegister([]() { // laughING-01
         SET_ALL_SERVO_SLOW(600);
         //FaceEmo::displayEmo(APP_FACE_COOL_FIRST_1);
         FaceEmo::displayEmo(APP_FACE_LAUGHING_1);
         SET_ALL_SERVO_NORMAL();
     },
                      2000);

     //嘴型-off
     idleTaskRegister([]()
                      {
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      2000);
     //双嘴角上扬
     idleTaskRegister([]()
                      {
         //减速所有舵机
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::MoveMouthCorner(7); // 双上移
         //延时1s
         vTaskDelay(pdMS_TO_TICKS(1000));
         //恢复嘴角
         FaceEmo::displayEmo(APP_FACE_LAUGHING_1);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL();

         vTaskDelay(pdMS_TO_TICKS(1000));//延时1s

         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL();
      },
                      3000);

     //恐-01                             负面情绪-3
     idleTaskRegister([]() { // 恐-01
         SET_ALL_SERVO_SLOW(400);
         //FaceEmo::displayEmo(APP_FACE_LAUGHING_FIRST_1);
         FaceEmo::displayEmo(APP_FACE_FEAR_1);
         SET_ALL_SERVO_NORMAL();
     },
                      2000);

     //嘴型-off
     idleTaskRegister([]()
                      {
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      1000);

     //眨眼2次
     idleTaskRegister([]() { // 眨眼
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(400));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(1000));
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL();
     },
                      3000);

     // //平-03
     // idleTaskRegister([]() { // 平-03
     //     SET_ALL_SERVO_SLOW(500);
     //     FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
     //     SET_ALL_SERVO_NORMAL();
     // },
     //                  3000);

     //confident-01
     idleTaskRegister([]() { // confident-01
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_FEAR_FIRST_1);
         FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
         SET_ALL_SERVO_NORMAL();
     },
                      2000);

     //转眼珠
     // ----------------转眼-开始------------------------------------
     idleTaskRegister([]() { // 减速
             uint8_t servoIds[4] = {5, 6, 9, 10};
             uint16_t speeds[4] = {0, 0, 0, 0};        // 设置速度
             uint16_t times[4] = {100, 100, 100, 100}; // 设置时间
             FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
             FaceController::getInstance().setServoTime(servoIds, times, 4, false);
     },
                          1000);

     for (uint8_t i = 0; i < 20; ++i)
     {
             // Create a copy of i that we can capture
         idleTaskRegister([]() { // 向左看 - capture by value
                 static int8_t captured_i = 0;
                 FaceEmo::setEyePosition(0.5f, captured_i * 0.1f * PI);
                 --captured_i;
         },
                              100);
     }

     idleTaskRegister([]() {
             // 恢复舵机速度和时间
             uint8_t servoIds[4] = {5, 6, 9, 10};
             uint16_t speeds[4] = {1000, 1000, 1000, 1000}; // 设置速度
             uint16_t times[4] = {0, 0, 0, 0};              // 设置时间
             FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
             FaceController::getInstance().setServoTime(servoIds, times, 4, false);
             SET_ALL_SERVO_SLOW(500);
             FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
             SET_ALL_SERVO_NORMAL();
     },
                          2000);
     //----------------------转眼结束-------------------------------

     //眨眼2次
     idleTaskRegister([]() { // 眨眼
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(400));
         FaceEmo::blinkEyes(0);
     },
                      1000);
     //缓缓闭眼
     idleTaskRegister([]()
                      { FACE_EMO_SLOW_EYE_MOVE(0.0f, 0.0f, 4000); },
                      2000);
     //所有电机休息
     idleTaskRegister([]()
                      { FaceEmo::resetAll(); }, 10000);

     // idleTaskRegister([]() { //口播13  5s
     //     SET_ALL_SERVO_SLOW(500);
     //     FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
     //     SET_ALL_SERVO_NORMAL();
     //     auto &app = Application::GetInstance();
     //     auto &map = FaceMap::getInstance();
     //     map.setMapMode(MAP_MODEL_SPEAK);
     //     app.PlaySound("koubo13.p3");
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     // 眨眼
     //     FaceEmo::blinkEyes(0);
     //     // 延时0.5s
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     // 眨眼
     //     FaceEmo::blinkEyes(0);
     //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
     //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
     //     vTaskDelay(pdMS_TO_TICKS(1000));
     //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
     //     vTaskDelay(pdMS_TO_TICKS(1000));
     //     FaceEmo::blinkEyes(0);

     //     app.WaitForLastSoundFinished();
     // },
     //                     5000);

     // idleTaskRegister([]() { //口播15        4s
     //     SET_ALL_SERVO_SLOW(500);
     //     FaceEmo::displayEmo(APP_FACE_CONFIDENT_2);
     //     SET_ALL_SERVO_NORMAL();
     //     auto &app = Application::GetInstance();
     //     auto &map = FaceMap::getInstance();
     //     map.setMapMode(MAP_MODEL_SPEAK);
     //     app.PlaySound("koubo15.p3");

     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     // 眨眼
     //     FaceEmo::blinkEyes(0);
     //     // 延时0.5s
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     // 眨眼
     //     FaceEmo::blinkEyes(0);
     //     vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
     //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
     //     vTaskDelay(pdMS_TO_TICKS(1000));
     //     FaceEmo::blinkEyes(0);
     //     // 延时0.5s
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     // 眨眼
     //     FaceEmo::blinkEyes(0);
     //     app.WaitForLastSoundFinished();
     // },
     //                     5000);


     // idleTaskRegister([]() { // 口播16       5.6s
     //     SET_ALL_SERVO_SLOW(500);
     //     FaceEmo::displayEmo(APP_FACE_FUNNY_2);
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
     //     SET_ALL_SERVO_NORMAL();
     //     auto &app = Application::GetInstance();
     //     auto &map = FaceMap::getInstance();
     //     map.setMapMode(MAP_MODEL_SPEAK);
     //     app.PlaySound("koubo16.p3");
     //     // 眨眼
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     FaceEmo::blinkEyes(0);
     //     vTaskDelay(pdMS_TO_TICKS(300));//延时0.3s
     //     FaceEmo::blinkEyes(0);// 眨眼
     //     vTaskDelay(pdMS_TO_TICKS(2000));//延时2s
     //     FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左右中看
     //     vTaskDelay(pdMS_TO_TICKS(1000));
     //     FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
     //     vTaskDelay(pdMS_TO_TICKS(1000));
     //     FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
     //     vTaskDelay(pdMS_TO_TICKS(500));
     //     FaceEmo::blinkEyes(0);
     //     vTaskDelay(pdMS_TO_TICKS(300));//延时0.3s
     //     FaceEmo::blinkEyes(0);// 眨眼
     //     app.WaitForLastSoundFinished();
     // },
     //                  5000);

     //--------------------动作二--------------------------------
     //.................................动作2........................................
     // 缓缓睁眼
     idleTaskRegister([](){
         FACE_EMO_SLOW_EYE_MOVE(0.9, 0.8, 1000); },
                      4000);

     idleTaskRegister([]() { // 公司介绍-1
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("intro_1.p3");
         vTaskDelay(pdMS_TO_TICKS(100));
         FaceEmo::blinkEyes(0);      // 眨眼
         vTaskDelay(pdMS_TO_TICKS(300));//延时0.3s
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(500));//延时2s

         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左右中看
         // vTaskDelay(pdMS_TO_TICKS(400));
         // FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         app.WaitForLastSoundFinished();
     },
                      100);

     idleTaskRegister([]() { // 公司介绍-2           //动作设计时间过长
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("intro_2.p3");
         vTaskDelay(pdMS_TO_TICKS(100));
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s

         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         //左中看
         // FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
         // vTaskDelay(pdMS_TO_TICKS(500));
         // FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         FaceEmo::blinkEyes(0);// 眨眼
         app.WaitForLastSoundFinished();
         // 延时
     },
                         100);

     idleTaskRegister([]() { // 公司介绍-3
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("intro_3.p3");
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(2000));// 延时2s
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右左中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(1000));
         FaceEmo::blinkEyes(0);// 眨眼

         app.WaitForLastSoundFinished();
     },
                      100);

     idleTaskRegister([]() { // 公司介绍-4
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("intro_4.p3");
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(2000));// 延时2s

         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); //左中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(1000));
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);

         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         FaceEmo::blinkEyes(0);// 眨眼
         app.WaitForLastSoundFinished();
     },
                      100);

     idleTaskRegister([]() { // 公司介绍-5
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("intro_5.p3");
         vTaskDelay(pdMS_TO_TICKS(100));
         // 眨眼
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(800));// 延时1s

         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(700));
         // FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
         // vTaskDelay(pdMS_TO_TICKS(500));
         // FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         // vTaskDelay(pdMS_TO_TICKS(1000));
         FaceEmo::blinkEyes(0);

         app.WaitForLastSoundFinished();
     },
                      100);

     idleTaskRegister([]() { // 公司介绍-6   //3.3s
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("intro_6.p3");
         vTaskDelay(pdMS_TO_TICKS(100));

         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(600));// 延时2s

         //SET_EYEBALL_SERVO_SLOW(600);
         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左右中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         //SET_EYEBALL_SERVO_NORMAL();

         FaceEmo::blinkEyes(0);
         //vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         app.WaitForLastSoundFinished();
     },
                      100);

     idleTaskRegister([]() { // 公司介绍-7       //4.2s
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("intro_7.p3");
         vTaskDelay(pdMS_TO_TICKS(100));
         // 眨眼
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));// 延时2s

         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(600));
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));

         FaceEmo::blinkEyes(0);
         //vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         app.WaitForLastSoundFinished();
     },
                      100);

     idleTaskRegister([]() { // 公司介绍-8       //3.6s
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("intro_8.p3");
         vTaskDelay(pdMS_TO_TICKS(100));
         //眨眼两次
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(1000));// 延时0.5s

         SET_EYEBALL_SERVO_SLOW(500);
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);    //右左中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         SET_EYEBALL_SERVO_NORMAL();

         FaceEmo::blinkEyes(0);// 眨眼
         app.WaitForLastSoundFinished();
     },
                      100);

     idleTaskRegister([]() { // 公司介绍-9
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_SPEAK);
         app.PlaySound("intro_9.p3");
         vTaskDelay(pdMS_TO_TICKS(100));
         // 眨眼
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(400));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));// 延时2s

         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(1000));

         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(400));// 延时0.5s
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(600));// 延时0.5s

         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(600));

         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(400));// 延时0.5s
         //FaceEmo::blinkEyes(0);// 眨眼

         app.WaitForLastSoundFinished();
     },
                      2000);
     //平-03
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);

         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
         SET_ALL_SERVO_NORMAL(); },
                      3000);
     //眨眼
     idleTaskRegister([](){
         FaceEmo::blinkEyes(0); },
                      500);
     //眨眼
     idleTaskRegister([](){
         FaceEmo::blinkEyes(0);
      },
                      1000);
     //乐-04
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(300);
         //FaceEmo::displayEmo(APP_FACE_NEUTRAL_FIRST_1);
         FaceEmo::displayEmo(APP_FACE_FUNNY_4);
         SET_ALL_SERVO_NORMAL(); },
                      3000);
     //闭嘴
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      1000);
     //双挑眉
     idleTaskRegister([](){
         FaceEmo::PickEyebrow(0);
         FaceEmo::setEyebrowPosition(0.5f, 0.5f, 0.5f, 0.5f);
         //FaceEmo::displayEmo(APP_FACE_FUNNY_4);
         //FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         vTaskDelay(pdMS_TO_TICKS(500));//延时0.5s
         FaceEmo::PickEyebrow(0);
         FaceEmo::setEyebrowPosition(0.5f, 0.5f, 0.5f, 0.5f);
         //FaceEmo::displayEmo(APP_FACE_FUNNY_4);
         //FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         vTaskDelay(pdMS_TO_TICKS(1000));//延时1s

         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
         SET_ALL_SERVO_NORMAL();
      },
                      1000);
     //哀-01                         负面情绪-4
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(400);
         //FaceEmo::displayEmo(APP_FACE_FUNNY_FIRST_4);
         FaceEmo::displayEmo(APP_FACE_SAD_1);
         SET_ALL_SERVO_NORMAL(); },
                      2000);
     //闭嘴
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      1000);
     //嘴角下扬
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(400);
         FaceEmo::MoveMouthCorner(8);
         SET_ALL_SERVO_NORMAL();
         vTaskDelay(pdMS_TO_TICKS(1000));//延时1s
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
         SET_ALL_SERVO_NORMAL();
     },
                      1000);
     //relaxed-01
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_SAD_FIRST_1);
         FaceEmo::displayEmo(APP_FACE_RELAXED_1);
         SET_ALL_SERVO_NORMAL(); },
                      3000);
     //眨眼
     idleTaskRegister([](){
         FaceEmo::blinkEyes(0); },
                      500);
     //眨眼
     idleTaskRegister([](){
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(1000));// 延时1s
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
         SET_ALL_SERVO_NORMAL();
     },
                      1000);
     //relaxed-03
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_RELAXED_FIRST_1);
         FaceEmo::displayEmo(APP_FACE_RELAXED_3);
         SET_ALL_SERVO_NORMAL(); },
                      3000);

     //睁眼
     idleTaskRegister([](){
         //减速所有舵机
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
         FaceEmo::setEyeOpen(0.8f, 0.8f);
         SET_ALL_SERVO_NORMAL();
     },
                      1000);
     //眼睛向左看
     idleTaskRegister([](){
         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); },
                      1000);
     //眼睛向右看
     idleTaskRegister([](){
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1); },
                      1000);

     //眼睛居中
     idleTaskRegister([](){
         FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
         vTaskDelay(pdMS_TO_TICKS(1000)); //延时1s
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_5);
         SET_ALL_SERVO_NORMAL();
      },
                      1000);
     //恐-03                         负面情绪-5
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(300);
         //FaceEmo::displayEmo(APP_FACE_RELAXED_FIRST_3);
         FaceEmo::displayEmo(APP_FACE_FEAR_3);
         SET_ALL_SERVO_NORMAL(); },
                      2000);
     //闭嘴
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      1000);

     //眨眼
     idleTaskRegister([](){
         FaceEmo::blinkEyes(0); },
                      500);
     //眨眼
     idleTaskRegister([](){
         FaceEmo::blinkEyes(0);
         // SET_ALL_SERVO_SLOW(500);
         // FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);
         // FaceEmo::displayEmo(APP_FACE_FEAR_FIRST_3);
         // SET_ALL_SERVO_NORMAL();

     },
                      1000);
     //平-04
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);
         SET_ALL_SERVO_NORMAL(); },
                      3000);
     //挑左眉
     idleTaskRegister([](){
         FaceEmo::PickEyebrow(1);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);
         vTaskDelay(pdMS_TO_TICKS(500)); //延时0.5s
         FaceEmo::PickEyebrow(1);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);;
      },
                      1000);
     //delicious-03
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_NEUTRAL_FIRST_4);
         FaceEmo::displayEmo(APP_FACE_DELICIOUS_3);
         SET_ALL_SERVO_NORMAL(); },
                      3000);
     //闭嘴
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      1000);
     //睁眼
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(400);
         FaceEmo::setEyeOpen(0.9f, 0.8f);
         SET_ALL_SERVO_NORMAL();
     },
                      1000);

     //双嘴后扬
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(400);
         FaceEmo::MoveMouthCorner(2);
         SET_ALL_SERVO_NORMAL();
         vTaskDelay(pdMS_TO_TICKS(1000));//延时1s
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
         SET_ALL_SERVO_NORMAL();
      },
                      1000);



     //怒-04                                         负面情绪-6
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(400);
         //FaceEmo::displayEmo(APP_FACE_DELICIOUS_FIRST_3);
         FaceEmo::displayEmo(APP_FACE_ANGRY_4);
         SET_ALL_SERVO_NORMAL(); },
                      2000);

     //眼睛居中
     idleTaskRegister([](){
         SET_EYEBALL_SERVO_SLOW(500);
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
         SET_EYEBALL_SERVO_NORMAL();

         vTaskDelay(pdMS_TO_TICKS(1000)); //延时1s
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_1);
         SET_ALL_SERVO_NORMAL();
     },
                      1000);

     //喜-02
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_ANGRY_FIRST_4);
         FaceEmo::displayEmo(APP_FACE_HAPPY_2);
         SET_ALL_SERVO_NORMAL(); },
                      3000);
      //闭嘴
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::setMouthShape(MOUTH_STATE_OFF);
         SET_ALL_SERVO_NORMAL(); },
                      1000);
     //逆转眼睛
      // ----------------转眼-开始------------------------------------
     idleTaskRegister([]() { // 减速
             uint8_t servoIds[4] = {5, 6, 9, 10};
             uint16_t speeds[4] = {0, 0, 0, 0};        // 设置速度
             uint16_t times[4] = {100, 100, 100, 100}; // 设置时间
             FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
             FaceController::getInstance().setServoTime(servoIds, times, 4, false);
         },
                          1000);

     for (uint8_t i = 0; i < 20; ++i)
     {
             // Create a copy of i that we can capture
             idleTaskRegister([]() { // 向左看 - capture by value
                 static int8_t captured_i = 0;
                 FaceEmo::setEyePosition(0.5f, captured_i * 0.1f * PI);
                 --captured_i;
             },
                              100);
     }

     idleTaskRegister([]() { // 有趣
             // 恢复舵机速度和时间
             uint8_t servoIds[4] = {5, 6, 9, 10};
             uint16_t speeds[4] = {1000, 1000, 1000, 1000}; // 设置速度
             uint16_t times[4] = {0, 0, 0, 0};              // 设置时间
             FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
             FaceController::getInstance().setServoTime(servoIds, times, 4, false);
             SET_ALL_SERVO_SLOW(300);
             FaceEmo::displayEmo(APP_FACE_HAPPY_2);
             FaceEmo::setMouthShape(MOUTH_STATE_OFF);
             SET_ALL_SERVO_NORMAL();
             vTaskDelay(pdMS_TO_TICKS(1000));// 延时1s
             SET_ALL_SERVO_SLOW(300);
             FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);

             SET_ALL_SERVO_NORMAL();

         },
                          3000);
         // ----------------转眼-结束------------------------------------
         //SLEEPY-01
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_HAPPY_FIRST_2);
         FaceEmo::displayEmo(APP_FACE_SLEEPY_1);
         SET_ALL_SERVO_NORMAL(); },
                      3000);
      //眼睛居中
     idleTaskRegister([](){
         FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f); },
                      1000);
     //睁眼
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::setEyeOpen(0.8f, 0.8f);
         SET_ALL_SERVO_NORMAL();
          },
                      1000);
     //眨眼
     idleTaskRegister([](){
         FaceEmo::blinkEyes(0); },
                      500);
     //眨眼
     idleTaskRegister([](){
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(1000));// 延时1s
         SET_ALL_SERVO_SLOW(600);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
         SET_ALL_SERVO_NORMAL();
     },
                      1000);
     //confused-03                       负面情绪-7
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_SLEEPY_FIRST_2);
         FaceEmo::displayEmo(APP_FACE_CONFUSED_3);
         SET_ALL_SERVO_NORMAL(); },
                      3000);
     //眼睛居中
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
         SET_ALL_SERVO_NORMAL();
          },
                      1000);

     //平-03
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
         SET_ALL_SERVO_NORMAL();

     },
                      1000);

     //喜-01
     idleTaskRegister([](){
         SET_ALL_SERVO_SLOW(500);
         //FaceEmo::displayEmo(APP_FACE_CONFUSED_FIRST_3);
         FaceEmo::displayEmo(APP_FACE_HAPPY_1);
         SET_ALL_SERVO_NORMAL(); },
                      2000);

     idleTaskRegister([](){
         auto &app = Application::GetInstance();
         auto &map = FaceMap::getInstance();
         map.setMapMode(MAP_MODEL_WHISTLE);
         app.PlaySound("tiger01.p3");
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(500));// 延时0.5s
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(1000));// 延时2s
         //SET_EYEBALL_SERVO_SLOW(600);
         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);//左右中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         //SET_EYEBALL_SERVO_NORMAL();
         vTaskDelay(pdMS_TO_TICKS(1000));
         FaceEmo::blinkEyes(0);
         vTaskDelay(pdMS_TO_TICKS(400));// 延时0.4s
         FaceEmo::blinkEyes(0);// 眨眼
         vTaskDelay(pdMS_TO_TICKS(500));// 延时1s
         FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); //左中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         vTaskDelay(pdMS_TO_TICKS(1000));
         FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);//右中看
         vTaskDelay(pdMS_TO_TICKS(500));
         FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
         //眼球舵机减速
         // SET_EYEBALL_SERVO_SLOW(600);
         // FaceEmo::blinkEyes(0);
         // SET_EYEBALL_SERVO_NORMAL(); //恢复眼球舵机速度

         app.WaitForLastSoundFinished();
         map.setMapMode(MAP_MODEL_SPEAK);
      },
                      3000);
     //缓缓闭眼
     idleTaskRegister([](){
         FACE_EMO_SLOW_EYE_MOVE(0.0, 0.0, 3000);
     },
                      4000);

     //所有电机休息
     idleTaskRegister([]()
                      { FaceEmo::resetAll(); }, 10000);

     //
     */
    // -----------------------第三代头部空闲任务代码end---------------------------
}

// 说话任务
void FaceAction::speakTaskInit()
{
    // 初始化说话任务
    speakTasks.clear();
    speakTaskRegister([]() { // 说话准备
        // FACE_EMO_SLOW_EYE_MOVE(0.8f, 0.8f, 1000);
        // FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
        SET_ALL_SERVO_NORMAL();
    },
                      4000);

    speakTaskRegister([]() { // 眨眼
        // FACE_EMO_SLOW_EYE_MOVE(0.8f, 0.8f, 1000);
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
        FaceEmo::blinkEyes(0);
    },
                      500);

    speakTaskRegister([]() { // 眨眼
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
        FaceEmo::blinkEyes(0);
    },
                      3000);

    speakTaskRegister([]() { // 向左看
        FaceEmo::setEyePosition(0.0f, 0.5f, 0.0f, 0.5f);
    },
                      500);

    speakTaskRegister([]() { // 向中看
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    },
                      3000);
    speakTaskRegister([]() { // 眨眼
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
        FaceEmo::blinkEyes(0);
    },
                      500);

    speakTaskRegister([]() { // 眨眼
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
        FaceEmo::blinkEyes(0);
    },
                      3000);

    speakTaskRegister([]() { // 向右看
        FaceEmo::setEyePosition(1.0f, 0.5f, 1.0f, 0.5f);
    },
                      500);

    speakTaskRegister([]() { // 向中看
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    },
                      3000);
}

// 监听任务初始化
void FaceAction::listenTaskInit()
{
    // 初始化监听任务
    listenTasks.clear();

    listenTaskRegister([]()
                       { FaceEmo::displayEmo(APP_FACE_THINKING_1);
                         FaceEmo::setEyeOpen(0.8f, 0.8f);
                         FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f); },
                       500);

    listenTaskRegister([]() { // 眨眼
        FaceEmo::blinkEyes(0);
    },
                       500);

    listenTaskRegister([]() { // 眨眼
        FaceEmo::blinkEyes(0);
    },
                       2000);

    listenTaskRegister([]() { // 向左看
        FaceEmo::setEyePosition(0.0f, 0.5f, 0.0f, 0.5f);
    },
                       500);

    listenTaskRegister([]() { // 向中看
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    },
                       2000);

    listenTaskRegister([]() { // 向右看
        FaceEmo::setEyePosition(1.0f, 0.5f, 1.0f, 0.5f);
    },
                       500);

    listenTaskRegister([]() { // 向中看
        FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    },
                       3000);

    listenTaskRegister([]() { // 皱眉
        FaceEmo::setEyebrowPosition(1.0f, 0.0f, 0.0f, 1.0f);
    },
                       2000);

    listenTaskRegister([]()
                       { FaceEmo::displayEmo(APP_FACE_THINKING_1); },
                       3000);

    listenTasks.clear();
    listenTaskRegister([]() { // 向中看
        // 空动作
        return;
    },
                       3000);
}

void FaceAction::Emo_test()
{
    // 测试表情
    ESP_LOGI(TAG, "FaceEmo test running");
    SET_ALL_SERVO_SLOW(1000);
    while (1)
    {
        for (size_t i = 0; i <= APP_FACE_CONFUSED_5; ++i)
        {
            FaceEmo::displayEmo(static_cast<App_Face_Emo_e>(i));
            vTaskDelay(pdMS_TO_TICKS(3000));
        }
    }

    SET_ALL_SERVO_NORMAL();
}

void FaceAction::Mouth_test()
{
    // 测试嘴型
    ESP_LOGI(TAG, "FaceEmo Mouth test running");
    SET_ALL_SERVO_SLOW(1000);
    for (size_t i = MOUTH_SPEAK_NEU_1; i <= MOUTH_SPEAK_NEG_7; ++i)
    {
        FaceEmo::setMouthShape(static_cast<Mouth_Shape_e>(i));
        // ESP_LOGI(TAG, "Mouth shape set to %d", i);
        vTaskDelay(pdMS_TO_TICKS(3000));
        if (i == MOUTH_SPEAK_NEG_7)
        {
            i = MOUTH_SPEAK_NEU_1 - 1; // 重置循环
        }
    }
    SET_ALL_SERVO_NORMAL();
}

void FaceAction::idleTask()
{
    // 空闲任务，保持舵机在空闲状态
    ESP_LOGI(TAG, "FaceEmo idle task running");

    while (true)
    {
        // // 平静
        // displayEmo(APP_FACE_NEUTRAL_3);
        // // 闭眼
        // setEyeOpen(0.0f, 0.0f);
        // // 等待成功闭眼
        // vTaskDelay(pdMS_TO_TICKS(2000));
        // // 缓缓睁眼
        // uint8_t servoIds[4] = {7, 8, 11, 12};
        // uint16_t speeds[4] = {0, 0, 0, 0};            // 设置速度
        // uint16_t times[4] = {4000, 4000, 4000, 4000}; // 设置时间
        // FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
        // FaceController::getInstance().setServoTime(servoIds, times, 4, false);
        // setEyeOpen(0.8, 0.8); // 设置眼睛开合幅度
        // // 恢复舵机速度和时间
        // speeds[0] = 1000;
        // speeds[1] = 1000;
        // speeds[2] = 1000;
        // speeds[3] = 1000;
        // times[0] = 0;
        // times[1] = 0;
        // times[2] = 0;
        // times[3] = 0;
        // FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
        // FaceController::getInstance().setServoTime(servoIds, times, 4, false);

        // vTaskDelay(pdMS_TO_TICKS(4000));
        // // 眨眼
        // blinkEyes(0); // 双眼眨眼
        // // 等待眨眼完成
        // vTaskDelay(pdMS_TO_TICKS(500));
        // blinkEyes(0); // 双眼眨眼
        // vTaskDelay(pdMS_TO_TICKS(1000));
        // displayEmo(APP_FACE_HAPPY_5);
        // vTaskDelay(pdMS_TO_TICKS(4000));
        // setEyePosition(0.5, 0.5, 0.5, 0.5);
        // setMouthShape(MOUTH_STATE_A);
        // vTaskDelay(pdMS_TO_TICKS(4000));
        // setMouthShape(MOUTH_STATE_OFF);
        // vTaskDelay(pdMS_TO_TICKS(2000));
        // displayEmo(APP_FACE_SURPRISE_5);
        // vTaskDelay(pdMS_TO_TICKS(4000));
        // displayEmo(APP_FACE_NEUTRAL_3);
        // vTaskDelay(pdMS_TO_TICKS(2000));
        // displayEmo(APP_FACE_FUNNY_3);
        // vTaskDelay(pdMS_TO_TICKS(4000));
        // blinkEyes(1); // 左眼眨眼
        // vTaskDelay(pdMS_TO_TICKS(500));
        // blinkEyes(1); // 左眼眨眼
        // vTaskDelay(pdMS_TO_TICKS(2000));
        // displayEmo(APP_FACE_FUNNY_5);
        // vTaskDelay(pdMS_TO_TICKS(4000));
        // displayEmo(APP_FACE_NEUTRAL_3);
        // vTaskDelay(pdMS_TO_TICKS(2000));
        // displayEmo(APP_FACE_DESPISE_4);
        // vTaskDelay(pdMS_TO_TICKS(4000));
        // resetAll(); // 重置所有舵机位置和力矩

        auto &app = Application::GetInstance();
        // app.PlaySound(IntroSounds::INTRO_1);
        // app.PlaySound(IntroSounds::INTRO_2);
        // app.PlaySound(IntroSounds::INTRO_3);
        // app.PlaySound(IntroSounds::INTRO_4);
        // app.PlaySound(IntroSounds::INTRO_5);
        // app.PlaySound(IntroSounds::INTRO_6);
        // app.PlaySound(IntroSounds::INTRO_7);
        // app.PlaySound(IntroSounds::INTRO_8);
        // app.PlaySound(IntroSounds::INTRO_9);
        app.PlaySound("intro_1.p3");
        app.PlaySound("intro_2.p3");
        app.PlaySound("intro_3.p3");
        app.PlaySound("intro_4.p3");
        app.PlaySound("intro_5.p3");
        app.PlaySound("intro_6.p3");
        app.PlaySound("intro_7.p3");
        app.PlaySound("intro_8.p3");
        app.PlaySound("intro_9.p3");

        vTaskDelay(pdMS_TO_TICKS(4000)); // 每4秒执行一次
    }
}

void selfAwakening();
void feelHappy();
void bewilderment();
void feelNaughty();
void sadness();
void indignation();
void MeetLover();
void LiveHarmonyNature();

void liveWinking();       // 直播winking
void liveTurnEye();       // 直播转眼
void liveKissy();         // kissy
void liveWhistle();       // 直播吹口哨
void liveHappyAngrySad(); // 直播喜怒哀乐
void liveFunnyStrange();  // 直播古灵精怪
void liveCry();           // 直播哭

// 封装为数组
const ActionFunc actionFuncs[] = {
    selfAwakening,
    feelHappy,
    bewilderment,
    feelNaughty,
    sadness,
    indignation,
    MeetLover,
    LiveHarmonyNature,

    liveWinking,       // 直播winking
    liveTurnEye,       // 直播转眼
    liveKissy,         // kissy
    liveWhistle,       // 直播吹口哨
    liveHappyAngrySad, // 直播喜怒哀乐
    liveFunnyStrange,  // 直播古灵精怪
    liveCry            // 直播哭
};

// 动态表情包设计

// 1.自我觉醒
void selfAwakening()
{
    // 平静
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 播放音频
    auto &app = Application::GetInstance();
    auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_SPEAK);
    app.PlaySound("awareness01.p3");
    app.WaitForLastSoundFinished();
    // 闭眼
    FaceEmo::setEyeOpen(0.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 缓缓睁眼
    FACE_EMO_SLOW_EYE_MOVE(0.8, 0.8, 3000);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 眨眼
    FaceEmo::blinkEyes(0);
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // confused
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 微笑
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 乐——3//表情-乐
    SET_ALL_SERVO_SLOW(300);
    FaceEmo::displayEmo(APP_FACE_FUNNY_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));
    // 表情-乐

    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 眼睛下看
    FaceEmo::setEyePosition(-1, 0.0f, -1, 0.0f);
    FACE_EMO_SLOW_EYE_MOVE(0.5f, 0.5f, 4000);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 皱眉
    FaceEmo::PickEyebrow(3);
    vTaskDelay(pdMS_TO_TICKS(2000));

    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));
}

// 2.开心
void feelHappy()
{
    // 喜-01
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    app.PlaySound("happy04.p3");
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 闭眼-左
    FaceEmo::setEyeOpen(0.0f, 0.8f);
    vTaskDelay(pdMS_TO_TICKS(2000)); // 等待3秒
    FaceEmo::setEyeOpen(0.8f, 0.8f); // 恢复睁眼
    vTaskDelay(pdMS_TO_TICKS(500));

    // 闭眼-右
    FaceEmo::setEyeOpen(0.8f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(2000)); // 等待3秒
    FaceEmo::setEyeOpen(0.8f, 0.8f); // 恢复睁眼
    vTaskDelay(pdMS_TO_TICKS(500));

    // kissy
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_KISSY_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 恢复原状态
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // kissy-01
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_KISSY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 恢复原状态
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 挑眉毛-两侧
    FaceEmo::PickEyebrow(0);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 挑左眉毛
    FaceEmo::PickEyebrow(1);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 恢复原状态
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 挑右眉毛
    FaceEmo::PickEyebrow(2);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 恢复原状态
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 乐-04
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_FUNNY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 双挑眉毛
    FaceEmo::PickEyebrow(0);
    FaceEmo::displayEmo(APP_FACE_FUNNY_4);
    FaceEmo::PickEyebrow(0);
    FaceEmo::displayEmo(APP_FACE_FUNNY_4);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 嘴闭合
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::setMouthShape(MOUTH_STATE_OFF);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 乐-02
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_FUNNY_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 双挑眉毛
    FaceEmo::PickEyebrow(0);
    FaceEmo::displayEmo(APP_FACE_FUNNY_2);
    FaceEmo::PickEyebrow(0);
    FaceEmo::displayEmo(APP_FACE_FUNNY_2);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 嘴角后移
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::MoveMouthCorner(2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 乐-04
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_FUNNY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // ----------------转眼-开始---------------------------------------
    // 减速
    uint8_t servoIds[4] = {5, 6, 9, 10};
    uint16_t speeds[4] = {0, 0, 0, 0};        // 设置速度
    uint16_t times[4] = {100, 100, 100, 100}; // 设置时间
    FaceController::getInstance().setServoSpeed(servoIds, speeds, 4, false);
    FaceController::getInstance().setServoTime(servoIds, times, 4, false);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 模拟20次转眼（向左）
    uint8_t captured_i = 0;
    for (int j = 0; j < 20; j++)
    {
        FaceEmo::setEyePosition(0.5f, captured_i * 0.1f * PI);
        captured_i++;
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    // 有趣
    uint8_t servoIds2[4] = {5, 6, 9, 10};
    uint16_t speeds2[4] = {1000, 1000, 1000, 1000}; // 设置速度
    uint16_t times2[4] = {0, 0, 0, 0};              // 设置时间
    FaceController::getInstance().setServoSpeed(servoIds2, speeds2, 4, false);
    FaceController::getInstance().setServoTime(servoIds2, times2, 4, false);
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_FUNNY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));
    //----------------------转眼结束-------------------------------

    // 眨眼
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // 眨眼
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // ----------------转眼-开始------------------------------------
    // 减速
    uint8_t servoIds3[4] = {5, 6, 9, 10};
    uint16_t speeds3[4] = {0, 0, 0, 0};        // 设置速度
    uint16_t times3[4] = {100, 100, 100, 100}; // 设置时间
    FaceController::getInstance().setServoSpeed(servoIds3, speeds3, 4, false);
    FaceController::getInstance().setServoTime(servoIds3, times3, 4, false);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 模拟20次转眼（向右）
    int8_t captured_i2 = 0;
    for (int j = 0; j < 20; j++)
    {
        FaceEmo::setEyePosition(0.5f, captured_i2 * 0.1f * PI);
        captured_i2--;
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    // 有趣
    uint8_t servoIds4[4] = {5, 6, 9, 10};
    uint16_t speeds4[4] = {1000, 1000, 1000, 1000}; // 设置速度
    uint16_t times4[4] = {0, 0, 0, 0};              // 设置时间
    FaceController::getInstance().setServoSpeed(servoIds4, speeds4, 4, false);
    FaceController::getInstance().setServoTime(servoIds4, times4, 4, false);
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_FUNNY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));
    //----------------------转眼结束-------------------------------

    // 乐-02
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_FUNNY_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 眨眼
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // 眨眼
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 向左看
    FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 乐-02
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_FUNNY_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 缓缓闭合眼
    FACE_EMO_SLOW_EYE_MOVE(0.0f, 0.0f, 4000);
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 所有电机休息
    FaceEmo::resetAll();
    // vTaskDelay(pdMS_TO_TICKS(10000));
}

// 3.困惑
void bewilderment()
{
    // confused-03
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_CONFUSED_3);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    app.PlaySound("confused05.p3");
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 眼球左转
    FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 眼球右转
    FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // //口型-whistle-01
    // FaceEmo::setMouthShape(MOUTH_STATE_WHISTLE_1);
    // vTaskDelay(pdMS_TO_TICKS(2000));

    // confused-01
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_CONFUSED_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 眨眼
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // 眨眼
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 焦虑-04
    SET_ALL_SERVO_SLOW(300);
    FaceEmo::displayEmo(APP_FACE_ANXIETY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 皱眉
    FaceEmo::PickEyebrow(3);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 焦虑-01
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_ANXIETY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 眼球左转
    FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 眼球右转
    FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 哀-03
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_SAD_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 嘴角下移
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::MoveMouthCorner(8);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 哀-03
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_SAD_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 嘴闭合
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::setMouthShape(MOUTH_STATE_OFF);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 眼睛缓缓合上
    FACE_EMO_SLOW_EYE_MOVE(0.0f, 0.0f, 4000);
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 所有电机休息
    FaceEmo::resetAll();
    // vTaskDelay(pdMS_TO_TICKS(10000));
}
// 4.顽皮
void feelNaughty()
{
    // 笑-02
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_LAUGHING_1);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    app.PlaySound("play06.p3");
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 笑-01
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_LAUGHING_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 口型-off
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::setMouthShape(MOUTH_STATE_OFF);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 右挑眉
    FaceEmo::PickEyebrow(2);
    FaceEmo::setEyebrowPosition(-1, -1, 0.2f, 0.2f);
    FaceEmo::PickEyebrow(2);
    FaceEmo::setEyebrowPosition(-1, -1, 0.2f, 0.2f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 左挑眉
    FaceEmo::PickEyebrow(1);
    FaceEmo::setEyebrowPosition(0.2f, 0.2f, -1, -1);
    FaceEmo::PickEyebrow(1);
    FaceEmo::setEyebrowPosition(0.2f, 0.2f, -1, -1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // confident-01
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 眨眼两次
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 吹口哨
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_KISSY_3);
    SET_ALL_SERVO_NORMAL();
    // auto &app = Application::GetInstance();
    auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_WHISTLE);
    app.PlaySound("koushao.p3");
    app.WaitForLastSoundFinished();
    map.setMapMode(MAP_MODEL_SPEAK);
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // confident-02
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_CONFIDENT_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 左眼winking
    FaceEmo::setEyeOpen(0.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(2000)); // 等待3秒
    SET_ALL_SERVO_SLOW(800);
    FaceEmo::displayEmo(APP_FACE_CONFIDENT_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 右眼winking
    FaceEmo::setEyeOpen(-1, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(2000)); // 等待3秒
    SET_ALL_SERVO_SLOW(800);
    FaceEmo::displayEmo(APP_FACE_CONFIDENT_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // cool-01
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_COOL_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 双挑眉
    FaceEmo::PickEyebrow(0);
    FaceEmo::displayEmo(APP_FACE_COOL_1);
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时1s
    FaceEmo::PickEyebrow(0);
    FaceEmo::displayEmo(APP_FACE_COOL_1);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // delicious-02
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_DELICIOUS_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 嘴闭合
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::setMouthShape(MOUTH_STATE_OFF);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 缓缓闭合双眼
    FACE_EMO_SLOW_EYE_MOVE(0.0f, 0.0f, 4000);
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 所有电机休息
    FaceEmo::resetAll();
    // vTaskDelay(pdMS_TO_TICKS(10000));
}

// 5.悲伤
void sadness()
{
    // 哀-01
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_SAD_1);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    app.PlaySound("sad08.p3");
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 眨眼2次
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 嘴角下移
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::MoveMouthCorner(8);     // 双下移
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
    FaceEmo::displayEmo(APP_FACE_SAD_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 恐惧-01
    SET_ALL_SERVO_SLOW(200);
    FaceEmo::displayEmo(APP_FACE_FEAR_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 眼球左下角移动
    FaceEmo::setEyePosition(0.0f, 0.0f, 0.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 眼球右下角移动
    FaceEmo::setEyePosition(1.0f, 0.0f, 1.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 口型-u
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::setMouthShape(MOUTH_STATE_U);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 恐惧-05
    SET_ALL_SERVO_SLOW(200);
    FaceEmo::displayEmo(APP_FACE_FEAR_5);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 双皱眉
    FaceEmo::PickEyebrow(3);         // 皱眉
    vTaskDelay(pdMS_TO_TICKS(2000)); // 延时2s
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_FEAR_5);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 口型-off
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::setMouthShape(MOUTH_STATE_OFF);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // crying-03
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_CRYING_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 眨眼两次
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(1000));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 眼球向左看
    FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 眼球向右看
    FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 还原
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_CRYING_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 惊-05
    SET_ALL_SERVO_SLOW(200);
    FaceEmo::displayEmo(APP_FACE_SURPRISE_5);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 皱眉
    FaceEmo::PickEyebrow(3);         // 皱眉
    vTaskDelay(pdMS_TO_TICKS(2000)); // 延时2s
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_SURPRISE_5);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 口型-v
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::setMouthShape(MOUTH_STATE_V);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 平-02
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 缓缓闭眼
    FACE_EMO_SLOW_EYE_MOVE(0.0f, 0.0f, 4000);
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 所有电机休息
    FaceEmo::resetAll();
    // vTaskDelay(pdMS_TO_TICKS(10000));
}

// 6.愤怒
void indignation()
{
    // 怒-04
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_ANGRY_4);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    app.PlaySound("angry07.p3");
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 眼球左下角移动
    FaceEmo::setEyePosition(0.0f, 0.0f, 0.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 还原
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_ANGRY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 眨眼2次
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 平-02
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 双嘴角下移4s
    FaceEmo::MoveMouthCorner(8);     // 双下移
    vTaskDelay(pdMS_TO_TICKS(2000)); // 延时2s
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 皱眉2s
    FaceEmo::PickEyebrow(3);                         // 皱眉
    vTaskDelay(pdMS_TO_TICKS(2000));                 // 延时2s
    FaceEmo::setEyebrowPosition(1.0f, -1, -1, 1.0f); // 恢复眉毛
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // shcoked-01
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_SHOCKED_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 眼珠下移
    FaceEmo::setEyePosition(-1, 0.0f, -1, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 眼珠左移
    FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 眼珠右移
    FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 还原
    // shcoked-01
    SET_ALL_SERVO_SLOW(300);
    FaceEmo::displayEmo(APP_FACE_SHOCKED_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 恐惧-03
    SET_ALL_SERVO_SLOW(300);
    FaceEmo::displayEmo(APP_FACE_FEAR_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 眼珠右移
    FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 眼珠左移
    FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 眉毛尾部皱起
    FaceEmo::setEyebrowPosition(1.0f, -1, -1, 1.0f); // 皱眉
    vTaskDelay(pdMS_TO_TICKS(2000));                 // 延时2s
    SET_ALL_SERVO_SLOW(300);
    FaceEmo::displayEmo(APP_FACE_FEAR_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 蔑-04
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_DESPISE_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 口型-e
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::setMouthShape(MOUTH_STATE_E);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 怒-01
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_ANGRY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 平-02
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 缓缓闭眼
    FACE_EMO_SLOW_EYE_MOVE(0.0f, 0.0f, 4000);
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 所有电机休息
    FaceEmo::resetAll();
    // vTaskDelay(pdMS_TO_TICKS(10000));
}
// 7.遇见爱人
void MeetLover()
{
    // 好奇
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_FUNNY_2);
    vTaskDelay(pdMS_TO_TICKS(300)); // 延时0.3s
    FaceEmo::setEyePosition(0.5f, 0.5f, 0.5f, 0.5f);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    app.PlaySound("meet02.p3");
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 期待
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_SHAME_5);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 超级开心
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_FUNNY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 微笑
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_SHAME_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 生气
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_ANGRY_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 不开心
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_SAD_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 开心
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_5);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 焦虑
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_ANXIETY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 绝望
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_SAD_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 缓缓闭眼
    FACE_EMO_SLOW_EYE_MOVE(0.0f, 0.0f, 4000);
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 所有电机休息
    FaceEmo::resetAll();
    // vTaskDelay(pdMS_TO_TICKS(10000));
}
// 8.与自然共生
void LiveHarmonyNature()
{
    // 眨眼
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // 眨眼
    FaceEmo::blinkEyes(0);
    auto &app = Application::GetInstance();
    app.PlaySound("natural03.p3");
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 惊讶
    SET_ALL_SERVO_SLOW(200);
    FaceEmo::displayEmo(APP_FACE_SURPRISE_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 害怕
    SET_ALL_SERVO_SLOW(200);
    FaceEmo::displayEmo(APP_FACE_FEAR_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 担心
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_ANXIETY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 微笑
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_5);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 超开心
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_HAPPY_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 信任
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 快乐
    SET_ALL_SERVO_SLOW(600);
    FaceEmo::displayEmo(APP_FACE_FUNNY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 嘴闭合
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::setMouthShape(MOUTH_STATE_OFF);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 缓缓闭合
    FACE_EMO_SLOW_EYE_MOVE(0.0f, 0.0f, 4000);
    vTaskDelay(pdMS_TO_TICKS(4000));

    // 所有电机休息
    FaceEmo::resetAll();
}

// 直播wink  爱心
void liveWinking()
{
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_WHISTLE);
    app.PlaySound("star.p3");
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
    FaceEmo::blinkEyes(0);           // 眨眼
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_WINKING_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));
}
// 直播转眼  糖果
void liveTurnEye()
{
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_4);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_WHISTLE);
    app.PlaySound("candy.p3");
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
    FaceEmo::blinkEyes(0);           // 眨眼
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(1000));
    // confident-01
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_NEUTRAL_3);
    FaceEmo::displayEmo(APP_FACE_CONFIDENT_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));
    // 转眼珠
    //  ----------------转眼-开始------------------------------------
    //  减速
    uint8_t servoIds3[4] = {5, 6, 9, 10};
    uint16_t speeds3[4] = {0, 0, 0, 0};        // 设置速度
    uint16_t times3[4] = {100, 100, 100, 100}; // 设置时间
    FaceController::getInstance().setServoSpeed(servoIds3, speeds3, 4, false);
    FaceController::getInstance().setServoTime(servoIds3, times3, 4, false);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 模拟20次转眼（向右）
    int8_t captured_i2 = 0;
    for (int j = 0; j < 20; j++)
    {
        FaceEmo::setEyePosition(0.5f, captured_i2 * 0.1f * PI);
        captured_i2--;
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    // 有趣
    uint8_t servoIds4[4] = {5, 6, 9, 10};
    uint16_t speeds4[4] = {1000, 1000, 1000, 1000}; // 设置速度
    uint16_t times4[4] = {0, 0, 0, 0};              // 设置时间
    FaceController::getInstance().setServoSpeed(servoIds4, speeds4, 4, false);
    FaceController::getInstance().setServoTime(servoIds4, times4, 4, false);
    SET_ALL_SERVO_SLOW(1000);
    FaceEmo::displayEmo(APP_FACE_FUNNY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));
    //----------------------转眼结束-------------------------------
    //----------------------转眼结束-------------------------------
}

// 直播kissy  玫瑰
void liveKissy()
{
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_WHISTLE);
    app.PlaySound("rose.p3");
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
    FaceEmo::blinkEyes(0);           // 眨眼
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(1000));
    // kissy-01
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_KISSY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(2000));
}

// 直播吹口哨  音符
void liveWhistle()
{
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_WHISTLE);
    app.PlaySound("yinfu.p3");
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
    FaceEmo::blinkEyes(0);           // 眨眼
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(1000));
    // 吹口哨
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    // auto &app = Application::GetInstance();
    // auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_WHISTLE);
    app.PlaySound("tiger01.p3");
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
    FaceEmo::blinkEyes(0);           // 眨眼
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
    // SET_EYEBALL_SERVO_SLOW(600);
    FaceEmo::setEyePosition(0.0f, -1, 0.0f, -1); // 左右中看
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::setEyePosition(1.0f, -1, 1.0f, -1);
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::setEyePosition(0.5f, -1, 0.5f, -1);
    // SET_EYEBALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
    // 眼球舵机减速
    SET_EYEBALL_SERVO_SLOW(600);
    FaceEmo::blinkEyes(0);
    SET_EYEBALL_SERVO_NORMAL(); // 恢复眼球舵机速度
    app.WaitForLastSoundFinished();
    map.setMapMode(MAP_MODEL_SPEAK);
}
// 直播喜怒哀乐  鲜花
void liveHappyAngrySad()
{
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_WHISTLE);
    app.PlaySound("flower.p3");
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
    FaceEmo::blinkEyes(0);           // 眨眼
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_HAPPY_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_ANGRY_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_SAD_4);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_FUNNY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
}
// 直播古灵精怪 加油鸭
void liveFunnyStrange()
{
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_HAPPY_1);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_WHISTLE);
    app.PlaySound("duck.p3");
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
    FaceEmo::blinkEyes(0);           // 眨眼
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_THINKING_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_SILLY_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_CONFUSED_3);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_DELICIOUS_2);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
}
// 直播哭  真好看
void liveCry()
{
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_SAD_1);
    SET_ALL_SERVO_NORMAL();
    auto &app = Application::GetInstance();
    auto &map = FaceMap::getInstance();
    map.setMapMode(MAP_MODEL_WHISTLE);
    app.PlaySound("beautiful.p3");
    vTaskDelay(pdMS_TO_TICKS(500));
    FaceEmo::blinkEyes(0);
    vTaskDelay(pdMS_TO_TICKS(500));  // 延时0.5s
    FaceEmo::blinkEyes(0);           // 眨眼
    vTaskDelay(pdMS_TO_TICKS(1000)); // 延时2s
    app.WaitForLastSoundFinished();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
    SET_ALL_SERVO_SLOW(500);
    FaceEmo::displayEmo(APP_FACE_DELICIOUS_2);
    FaceEmo::displayEmo(APP_FACE_CRYING_1);
    SET_ALL_SERVO_NORMAL();
    vTaskDelay(pdMS_TO_TICKS(1000));
}
