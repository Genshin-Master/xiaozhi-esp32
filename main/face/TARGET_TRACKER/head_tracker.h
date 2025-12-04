#ifndef __HEAD_TRACKER_H
#define __HEAD_TRACKER_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <math.h>
#include "esp_log.h"
#include "Servo_drive.h"

#ifdef __cplusplus
extern "C" {
#endif

extern SemaphoreHandle_t mutex; // 互斥锁由应用层定义与初始化
void head_tracker_set_center(int x0, int y0);   // 设置图像中心点（像素坐标）
void head_tracker_set_gain(float kx_deg_per_px, float ky_deg_per_px);   // 设置增益（度/像素）
void head_tracker_set_gain_range(float kx_min, float kx_max, float ky_min, float ky_max);   // 设置自适应增益范围（最小/最大），输入会被自动排序与钳制
void head_tracker_set_deadzone(int dz_x, int dz_y);   // 设置中心死区阈值（像素）
void head_tracker_update_target(int x, int y, bool has_target);   // 更新目标点及状态
void head_tracker_task(void *arg);   // 头部跟踪任务入口

#ifdef __cplusplus
}
#endif

#endif