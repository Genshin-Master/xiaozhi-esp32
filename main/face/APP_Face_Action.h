#ifndef __APP_FACE_ACTION_H__
#define __APP_FACE_ACTION_H__

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <list>
#include <functional>
#include <deque>
#include <mutex>


// 定义函数指针类型
using ActionFunc = void(*)();

extern const ActionFunc actionFuncs[];
enum ActionTask_e
{
    SELF_AWAKENING = 0,
    FEEL_HAPPY,
    BEWILDERMENT,
    FEEL_NAUGHTY,
    SADNESS,
    INDIGNATION,
    MEET_LOVER,
    LIVE_HARMONY_NATURE,

    LIVE_WINKING,         // 直播winking
    LIVE_TURN_EYE,        // 直播转眼
    LIVE_KISSY,           // kissy
    LIVE_WHISTLE,         // 直播吹口哨
    LIVE_HAPPY_ANGRY_SAD, // 直播喜怒哀乐
    LIVE_FUNNY_STRANGE,   // 直播古灵精怪
    LIVE_CRY ,             // 直播哭

    TASK_INDEX_MAX
};

struct TaskEntry
{
    void (*fn)();
    uint16_t delay_ms; // 执行后延时
};

class FaceAction
{
public:
    // 获取单例实例
    static FaceAction &getInstance();

    TaskHandle_t faceTaskHandle = nullptr;

    void stateMachine_Callback_Register(std::function<void(void)> callback);

private:
    FaceAction();                                       // 私有构造函数
    FaceAction(const FaceAction &) = delete;            // 禁止拷贝构造
    FaceAction &operator=(const FaceAction &) = delete; // 禁止赋值运算符

    bool isInit = false;              // 是否已初始化
    std::list<TaskEntry> idleTasks;   // Idle 状态任务序列
    std::list<TaskEntry> speakTasks;  // Speaking 状态任务序列（预留）
    std::list<TaskEntry> listenTasks; // Listening 状态任务序列列
    std::function<void(void)> stateMachineCallback = nullptr;
    std::list<TaskEntry>::iterator idleItCirc = idleTasks.begin(); // 空闲任务循环迭代器
    bool idleCircMarkPending = false;                              // 标记：下一次注册为循环起点
    std::mutex action_mutex_;
    std::deque<std::function<void()>> action_queue_;

    void idleTask();
    void Emo_test();
    void Mouse_test();
    void stateMachine();
    void idleTaskInit();
    void listenTaskInit();
    void speakTaskInit();
    void idleTaskRegister(void (*taskFn)(), uint16_t delayMs);
    void listenTaskRegister(void (*taskFn)(), uint16_t delayMs);
    void speakTaskRegister(void (*taskFn)(), uint16_t delayMs);
    void idleTaskCircPointMake();
};

#endif /* __APP_FACE_ACTION_H__ */