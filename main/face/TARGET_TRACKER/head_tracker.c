#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <math.h>
#include "esp_log.h"
#include "Servo_drive.h"
/*
//目标跟踪算法已经实现，只需要向//头部“目标跟踪”子系统的入口 setter
void head_tracker_update_target(int x, int y, bool has_target)
//传入目标坐标和状态即可
*/


extern SemaphoreHandle_t mutex; // 互斥锁在应用层定义

static const char *TAG = "APP"; //应用日志标签

static volatile int g_have_target = 0;
static volatile int g_target_x = 0;
static volatile int g_target_y = 0;
static volatile int g_center_x = 960;  // 默认图像中心，可通过 setter 修改
static volatile int g_center_y = 540;
// 中心死区（像素）：在该阈值内视为居中，避免来回抖动
static volatile int g_deadzone_x = 20;
static volatile int g_deadzone_y = 10;

// 像素到角度的比例增益（度/像素），可调参
static float g_kx_deg_per_px = 0.15f;
static float g_ky_deg_per_px = 0.15f;

//---------------------------------------------------------------------------
// 自适应增益范围与滤波状态
static float g_kx_min = 0.01f, g_kx_max = 0.06f;
static float g_ky_min = 0.02f, g_ky_max = 0.16f;
// 归一化误差的指数滑动平均 (EMA)
static float g_errx_ema = 0.0f;
static float g_erry_ema = 0.0f;
// 上一周期误差符号用于检测来回振荡
static int g_prev_errx_sign = 0;
static int g_prev_erry_sign = 0;
// EMA 系数 (0,1) 越小越平滑
static float g_ema_alpha = 0.05f;
//---------------------------------------------------------------------------
// 设置图像中心点（像素坐标）
void head_tracker_set_center(int x0, int y0)
{
    g_center_x = x0;
    g_center_y = y0;
}
// 设置增益（度/像素）
void head_tracker_set_gain(float kx_deg_per_px, float ky_deg_per_px)
{
    g_kx_deg_per_px = kx_deg_per_px;
    g_ky_deg_per_px = ky_deg_per_px;
}

// 设置自适应增益范围（最小/最大），输入会被自动排序与钳制
void head_tracker_set_gain_range(float kx_min, float kx_max, float ky_min, float ky_max)
{
    if(kx_min < 0.0f) { kx_min = 0.0f; }
    if(kx_max < kx_min) { kx_max = kx_min + 0.001f; }
    if(ky_min < 0.0f) { ky_min = 0.0f; }
    if(ky_max < ky_min) { ky_max = ky_min + 0.001f; }

    g_kx_min = kx_min;
    g_kx_max = kx_max;
    g_ky_min = ky_min;
    g_ky_max = ky_max;
    ESP_LOGI(TAG, "Adaptive gain range: kx=[%.3f, %.3f], ky=[%.3f, %.3f]", g_kx_min, g_kx_max, g_ky_min, g_ky_max);
}

// 设置中心死区阈值（像素）
void head_tracker_set_deadzone(int dz_x, int dz_y)
{
    if (dz_x < 0) dz_x = 0;
    if (dz_y < 0) dz_y = 0;
    g_deadzone_x = dz_x;
    g_deadzone_y = dz_y;
    ESP_LOGI(TAG, "Head tracker deadzone set: dx=%d, dy=%d", dz_x, dz_y);
}


//头部“目标跟踪”子系统的入口 setter
void head_tracker_update_target(int x, int y, bool has_target)
{
    xSemaphoreTake(mutex, portMAX_DELAY);
    g_have_target = has_target ? 1 : 0;
    if (g_have_target) {
        g_target_x = x;
        g_target_y = y;
    }
    xSemaphoreGive(mutex);
}

static int new_updown;
static int new_leftright;

/*头部跟踪任务*/
void head_tracker_task(void *arg)
{
    (void)arg;
    const TickType_t period = pdMS_TO_TICKS(100); // 0.1s 周期
    while (1) {
        xSemaphoreTake(mutex, portMAX_DELAY);
        bool flag = g_have_target;
        g_have_target = false;
        xSemaphoreGive(mutex);
        if (flag)
        {
            // 读取快照，避免中途更新导致不一致
            int x = g_target_x;
            int y = g_target_y;
            int x0 = g_center_x;
            int y0 = g_center_y;

            int err_x = x - x0; // 右为正 -> 角度增大（向右）
            int err_y = y - y0; // 下为正；为保持屏幕上移（y<y0）对应抬头（角度增大）

            // 应用中心死区：在阈值内视为 0，避免中心附近来回晃动
            int dead_ax = (err_x >= 0) ? err_x : -err_x;
            int dead_ay = (err_y >= 0) ? err_y : -err_y;
            if (dead_ax <= g_deadzone_x) err_x = 0;
            if (dead_ay <= g_deadzone_y) err_y = 0;
            if (err_x == 0 && err_y == 0) {
                // 两轴都在死区内，跳过本次动作
                // ESP_LOGI(TAG, "Tracking deadzone hold: |ex|<=%d, |ey|<=%d", g_deadzone_x, g_deadzone_y);
                goto TRACK_DELAY;
            }
//----------------------------------------------------------------------------
            // 线性映射：
            // X: [-1920, +1920]  ->  [90, 270]
            // Y: [-1080, +1080]  ->  [90, 270]
            // 方向按当前舵机安装方向保持：代码中对 X/Y 都使用负号，使得
            //  - 目标在右侧(err_x>0)时，左右角度减小；
            //  - 目标在上方(err_y<0)时，上下角度增大。
            // 如需反向，可去掉对应的负号。
            // if (err_x > 1920) err_x = 1920; else if (err_x < -1920) err_x = -1920;
            // if (err_y > 1080) err_y = 1080; else if (err_y < -1080) err_y = -1080;

            // int mapped_lr = (int)lroundf(180.0f + (-err_x) * (90.0f / 1920.0f));
            // int mapped_ud = (int)lroundf(180.0f + (-err_y) * (90.0f / 1080.0f));

            // // 夹紧到 [90, 270]
            // if (mapped_ud < 90) mapped_ud = 90; else if (mapped_ud > 270) mapped_ud = 270;
            // if (mapped_lr < 90) mapped_lr = 90; else if (mapped_lr > 270) mapped_lr = 270;

            // new_updown = mapped_ud;
            // new_leftright = mapped_lr;
//---------------------------------------------------------------------------------------------------  
            // ---------------- 自适应增益计算 ----------------
            // 归一化误差（范围约 -1..1），避免分辨率影响增益选择
            float norm_ex = (float)err_x / 1920.0f; if (norm_ex > 1.0f) norm_ex = 1.0f; if (norm_ex < -1.0f) norm_ex = -1.0f;
            float norm_ey = (float)err_y / 1080.0f; if (norm_ey > 1.0f) norm_ey = 1.0f; if (norm_ey < -1.0f) norm_ey = -1.0f;

            // EMA 更新，滤除瞬时尖峰
            g_errx_ema = g_errx_ema + g_ema_alpha * (norm_ex - g_errx_ema); //
            g_erry_ema = g_erry_ema + g_ema_alpha * (norm_ey - g_erry_ema);

            // 振荡检测：若符号改变则放大阻尼（降低增益）
            int sign_ex = (norm_ex > 0.0005f) ? 1 : (norm_ex < -0.0005f ? -1 : 0);
            int sign_ey = (norm_ey > 0.0005f) ? 1 : (norm_ey < -0.0005f ? -1 : 0);
            bool oscillate_x = (sign_ex != 0 && g_prev_errx_sign != 0 && sign_ex != g_prev_errx_sign);//上个周期与当前周期符号不同，视为振荡
            bool oscillate_y = (sign_ey != 0 && g_prev_erry_sign != 0 && sign_ey != g_prev_erry_sign);
            g_prev_errx_sign = sign_ex;//上一周期误差符号
            g_prev_erry_sign = sign_ey;

            // 基础增益按 EMA 的绝对值从最小到最大线性插值（误差越大越快）
            float base_kx = g_kx_min + (g_kx_max - g_kx_min) * fabsf(g_errx_ema);
            float base_ky = g_ky_min + (g_ky_max - g_ky_min) * fabsf(g_erry_ema);

            // 若发生振荡，施加阻尼系数降低增益，避免来回抖动；否则保持 1.0
            float damp_x = oscillate_x ? 0.55f : 1.0f;
            float damp_y = oscillate_y ? 0.55f : 1.0f;
            
            // 计算最终有效增益
            float kx_eff = base_kx * damp_x;        //基础增益 + 阻尼系数
            float ky_eff = base_ky * damp_y;        //基础增益 + 阻尼系数

            // 增益上再加一个最小动作阈值：防止很小增益导致整数取整为 0 而无响应
            if (kx_eff < g_kx_min) kx_eff = g_kx_min;
            if (ky_eff < g_ky_min) ky_eff = g_ky_min;

            // 使用自适应增益进行增量控制（负号保持原安装方向）
            new_updown    = (int)new_updown    + (int)lroundf(-ky_eff * (float)err_y);
            new_leftright = (int)new_leftright + (int)lroundf(-kx_eff * (float)err_x);
            // -----------------------------------------------------------------------------------

            // 显式检查并夹紧到 [90, 270] 区间（head_move_both 内部也会再次夹紧）
            int orig_up = new_updown;
            int orig_lr = new_leftright;
            if (new_updown < 90) new_updown = 90; else if (new_updown > 270) new_updown = 270;
            if (new_leftright < 90) new_leftright = 90; else if (new_leftright > 270) new_leftright = 270;
            if (new_updown != orig_up || new_leftright != orig_lr)     
            {
                ESP_LOGW(TAG, "Tracker clamp: up %d->%d, lr %d->%d", orig_up, new_updown, orig_lr, new_leftright);
            }

            // 根据误差大小自适应时长（简单线性映射）：误差越大，时长稍长；并限幅
            int mag = err_x >= 0 ? err_x : -err_x;  // 绝对值
            mag = mag / 5; // 降低灵敏度
            int ay = err_y >= 0 ? err_y : -err_y;   // 绝对值
            ay = ay / 3; //         
            if (ay > mag) mag = ay; // 取较大值作为参考
            uint16_t tms = (uint16_t)(200 + (mag > 200 ? 200 : mag) * 4); // 200~1000ms
            ESP_LOGI(TAG, "Track: ex=%d ey=%d kx_eff=%.3f ky_eff=%.3f ex_ema=%.3f ey_ema=%.3f oscX=%d oscY=%d",
                     err_x, err_y, kx_eff, ky_eff, g_errx_ema, g_erry_ema, oscillate_x, oscillate_y);

            head_move_both(new_updown, new_leftright, tms);
        }
TRACK_DELAY:
        vTaskDelay(period);
    }
}
