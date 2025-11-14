#include <esp_log.h>
#include <esp_err.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <driver/gpio.h>
#include <esp_event.h>
#include <esp_system.h>
#include <esp_chip_info.h>
#include <esp_psram.h>
#include <esp_flash.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "application.h"
#include "system_info.h"

#define TAG "main"

extern "C" void app_main(void)
{
    // Initialize the default event loop
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    uint32_t flash_size;
    esp_chip_info_t chip_info; /* 芯片相关信息 */
                               // Initialize NVS flash for WiFi configuration
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "Erasing NVS flash to fix corruption");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    /* 获取 flash 大小 */
    ESP_ERROR_CHECK(esp_flash_get_size(NULL, &flash_size));
    /* 芯片信息 */
    esp_chip_info(&chip_info);
    ESP_LOGI(TAG, "| %-12s | %-10s |", "describe", "explain");
    ESP_LOGI(TAG, "|--------------|------------|");
    if (chip_info.model == CHIP_ESP32P4)
    {
        ESP_LOGI(TAG, "| %-12s | %-10s |", "model", "ESP32P4"); /* 芯片型号 */
    }
    /* 获取芯片的内核数量 */
    ESP_LOGI(TAG, "| %-12s | %-d |", "cores", chip_info.cores);
    /* 获取芯片的内核数量 */
    ESP_LOGI(TAG, "| %-12s | %-d |", "revision", chip_info.revision);
    /* 获取 FLASH 大小(MB) */
    ESP_LOGI(TAG, "| %-12s | %-ld |", "FLASH size",
             flash_size / (1024 * 1024));
    /* 获取 PSRAM 的大小(MB) */
    ESP_LOGI(TAG, "| %-12s | %-2d |", "PSRAM size",
             esp_psram_get_size() / (1024 * 1024));
    ESP_LOGI(TAG, "|--------------|------------|");

    // Launch the application
    auto &app = Application::GetInstance();
    app.Start();
}
