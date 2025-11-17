#include "wifi_board.h"
#include "codecs/box_audio_codec.h"
#include "codecs/usb_audio_codec.h"
#include "application.h"
// #include "display/lcd_display.h"
#include "display/display.h"
#include "button.h"
#include "config.h"

// #include "esp_lcd_panel_ops.h"
// #include "esp_lcd_mipi_dsi.h"
// #include "esp_ldo_regulator.h"

// #include "esp_lcd_st7703.h"

#include <wifi_station.h>
#include <esp_log.h>
// #include <driver/i2c_master.h>
// #include <esp_lvgl_port.h>
// #include "esp_lcd_touch_gt911.h"
#include <driver/i2c_master.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_spiffs.h"
#include <iterator>
#include <dirent.h>
#include <errno.h>
#include <string.h>
#include <vector>

#include <esp_lvgl_port.h>
#include "esp_lcd_touch_gt911.h"

#include "face/APP_Face_Emo.h"

#include "FaceProtocol.h"
#include "UartByteStreamEspIdf.h"

#define TAG "XiangjiaChatWaveshareP4"

// 递归打印 base_path 下的所有文件（相对 base_path 的路径）
static void ListFilesRecursive(const char *base_path, const char *rel_path)
{
    const bool has_rel = (rel_path && rel_path[0] != '\0');
    std::string current = has_rel ? (std::string(base_path) + "/" + rel_path) : std::string(base_path);

    DIR *dir = opendir(current.c_str());
    if (!dir)
    {
        ESP_LOGW("sdmmc", "opendir failed: %s (errno=%d)", current.c_str(), errno);
        return;
    }

    struct dirent *ent;
    while ((ent = readdir(dir)) != nullptr)
    {
        const char *name = ent->d_name;
        if (strcmp(name, ".") == 0 || strcmp(name, "..") == 0)
            continue;

        std::string rel = has_rel ? (std::string(rel_path) + "/" + name) : std::string(name);
        std::string full = std::string(base_path) + "/" + rel;

        struct stat st;
        if (stat(full.c_str(), &st) == 0)
        {
            if (S_ISDIR(st.st_mode))
            {
                // 目录：递归进入
                ListFilesRecursive(base_path, rel.c_str());
            }
            else if (S_ISREG(st.st_mode))
            {
                // 常规文件：打印相对路径
                ESP_LOGI("sdmmc", "%s", rel.c_str());
            }
            else
            {
                // 其他类型，同样打印
                ESP_LOGI("sdmmc", "%s", rel.c_str());
            }
        }
        else
        {
            ESP_LOGW("sdmmc", "stat failed: %s (errno=%d)", full.c_str(), errno);
        }
    }
    closedir(dir);
}

class XiangjiaChatWaveshareP4 : public WifiBoard
{
private:
    i2c_master_bus_handle_t i2c_bus_;
    Button boot_button_;
    NoDisplay *display_;
    QueueHandle_t uart_queue_;
    TaskHandle_t uart_task_handle_;
    sdmmc_card_t *card = NULL;
    const char *mount_point = MOUNT_POINT;
    // 独占智能指针
    std::unique_ptr<UartByteStreamEspIdf> uart_stream_;
    std::unique_ptr<FaceProtocol> face_protocol_;
    // static void HandleUartData(uint8_t *data, size_t size);
    // static void UartEventTask(void *arg);

    void InitializeUartFaceProtocol()
    {
        UartByteStreamEspIdf::Config io_cfg = {};
        io_cfg.tx_io = GPIO_NUM_4;
        io_cfg.rx_io = GPIO_NUM_5;

        uart_stream_ = std::make_unique<UartByteStreamEspIdf>(io_cfg);
        face_protocol_ = std::make_unique<FaceProtocol>(*uart_stream_);
        // 注册一个示例命令处理器：打印前 32 字节为十六进制，并返回 true 以回 ACK=OK
        face_protocol_->on(0x07, [](const std::vector<uint8_t> &params) -> bool
                           {
            const size_t max_dump = 32;
            size_t n = params.size() < max_dump ? params.size() : max_dump;
            char hexbuf[3 * max_dump + 1];
            size_t pos = 0;
            for (size_t i = 0; i < n && pos + 3 <= sizeof(hexbuf); ++i) {
                int w = snprintf(&hexbuf[pos], sizeof(hexbuf) - pos, "%02X ", (unsigned)params[i]);
                if (w <= 0) {
                    break;
                }
                pos += (size_t)w;
            }
            hexbuf[pos > 0 ? pos - 1 : 0] = '\0'; // 去掉最后一个空格
            ESP_LOGW(TAG, "Received cmd 0x07, len=%d, data[0..%d]=%s%s",
                     (int)params.size(), (int)(n ? (n - 1) : 0),
                     (n ? hexbuf : "<empty>"), (params.size() > n ? "..." : ""));
            return true; });

        // 启动协议（内部会绑定回调并启动底层 ByteStream）
        face_protocol_->start();
    }

    void InitializeCodecI2c()
    {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_1,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
    }

    void InitializeUart()
    {
        ESP_LOGI(TAG, "初始化串口1...");

        uart_config_t uart_config = {
            .baud_rate = UART_BAUD_RATE,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .rx_flow_ctrl_thresh = 0,
            .source_clk = UART_SCLK_DEFAULT};

        // 配置串口参数
        ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_config));

        // 设置串口引脚
        ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

        // 安装串口驱动
        ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_BUF_SIZE, UART_BUF_SIZE, 0, nullptr, 0));
    }

    void InitializeSPISDMMC()
    {
        esp_vfs_fat_sdmmc_mount_config_t mount_config = {

            .format_if_mount_failed = false,  // 如果挂载失败，是否格式化SD卡
            .max_files = 5,                   // 最大打开文件数
            .allocation_unit_size = 16 * 1024 // 分配单位大小
        };

        sdmmc_host_t host = SDSPI_HOST_DEFAULT();
        host.slot = SPI2_HOST;
        host.max_freq_khz = 100;

        spi_bus_config_t bus_cfg = {
            .mosi_io_num = SDSPI_MOSI_GPIO,
            .miso_io_num = SDSPI_MISO_GPIO,
            .sclk_io_num = SDSPI_CLK_GPIO,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
            .max_transfer_sz = 4000,
        };

        esp_err_t ret = spi_bus_initialize(static_cast<spi_host_device_t>(host.slot), &bus_cfg, SPI_DMA_CH_AUTO);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to initialize SPI bus");
            return;
        }

        ESP_LOGI(TAG, "Mounting filesystem");

        sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
        slot_config.host_id = static_cast<spi_host_device_t>(host.slot);
        slot_config.gpio_cs = SDSPI_CS_GPIO;

        sdmmc_card_t *card;

        ret = esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &slot_config, &mount_config, &card);

        if (ret != ESP_OK)
        {
            if (ret == ESP_FAIL)
            {
                ESP_LOGE(TAG, "Failed to mount filesystem. "
                              "If you want the card to be formatted, set the EXAMPLE_FORMAT_IF_MOUNT_FAILED menuconfig option.");
            }
            else
            {
                ESP_LOGE(TAG, "Failed to initialize the card (%s). "
                              "Make sure SD card lines have pull-up resistors in place.",
                         esp_err_to_name(ret));
            }
            return;
        }
        ESP_LOGI(TAG, "Filesystem mounted");

        // Card has been initialized, print its properties
        sdmmc_card_print_info(stdout, card);

        // 使用 POSIX VFS 列出根目录文件，避免引入 <filesystem>/<fstream> 带来的体积膨胀
        DIR *dir = opendir(MOUNT_POINT);
        if (!dir)
        {
            ESP_LOGW(TAG, "opendir(%s) failed: %s", MOUNT_POINT, strerror(errno));
        }
        else
        {
            struct dirent *ent;
            while ((ent = readdir(dir)) != nullptr)
            {
                const char *name = ent->d_name;
                if (strcmp(name, ".") == 0 || strcmp(name, "..") == 0)
                    continue;
                ESP_LOGI(TAG, "Found file: %s", name);
            }
            closedir(dir);
        }
    }

    void InitializeSdmmc(void)
    {
        esp_err_t ret = ESP_OK;

        const char *sdmmc_tag = "sdmmc";

        static uint8_t sdmmc_mount_flag = 0x00;

        /* 防止多次调用这个函数初始化 */
        if (sdmmc_mount_flag == 0x01 && card != NULL)
        {
            ESP_LOGI(sdmmc_tag, "SD card already mounted.");
            return; /* 取消挂载 */
        }

        esp_vfs_fat_sdmmc_mount_config_t mount_config = {
            .format_if_mount_failed = false, /* 挂载FAT分区 */
            .max_files = 5,                  /* 打开分文件最大数量 */
            .allocation_unit_size = 2 * 1024 /* 分配单位大小 */
        };

        sdmmc_host_t sdmmc_host = SDMMC_HOST_DEFAULT(); /* SDMMC控制器默认设置,20MHz通信频率 */
                                                        /* ESP32-P4: 分配对齐缓冲以满足DMA要求（尤其是CMD53字节模式） */
#ifdef CONFIG_IDF_TARGET_ESP32P4
        sdmmc_host.flags |= SDMMC_HOST_FLAG_ALLOC_ALIGNED_BUF;
#endif
        /* 先用较稳的频率，如果需要再提升 */
        sdmmc_host.max_freq_khz = SDMMC_FREQ_HIGHSPEED; /* 设置速度最大值为40MHz（P4建议<=40MHz） */
        sdmmc_host.slot = SDMMC_HOST_SLOT_0;            /* 使用SDMMC的槽0 */

        /* 先拉高PMOS栅极，默认关断（P沟道：Gate高=关断，Gate低=导通）；与外部10K下拉并联 */
        {
            gpio_config_t io = {};
            io.pin_bit_mask = 1ULL << SD_PWR_GATE_GPIO;
            io.mode = GPIO_MODE_OUTPUT;
            io.pull_down_en = GPIO_PULLDOWN_DISABLE; /* 板上已并联10K下拉，这里关闭内部下拉，避免冲突 */
            io.pull_up_en = GPIO_PULLUP_DISABLE;
            io.intr_type = GPIO_INTR_DISABLE;
            gpio_config(&io);
            gpio_set_level(SD_PWR_GATE_GPIO, 1); /* 关断 */
        }

        /* 通过片上LDO为Slot0供电（ESP32-P4 EV常见），创建电源控制句柄 */
        {
            sd_pwr_ctrl_ldo_config_t ldo_cfg = {
                /* 对于ESP32-P4 EV，默认使用LDO通道4为SD供电 */
                .ldo_chan_id = 4,
            };
            sd_pwr_ctrl_handle_t pwr_ctrl_handle = NULL;
            esp_err_t ldo_ret = sd_pwr_ctrl_new_on_chip_ldo(&ldo_cfg, &pwr_ctrl_handle);
            if (ldo_ret == ESP_OK && pwr_ctrl_handle != NULL)
            {
                sdmmc_host.pwr_ctrl_handle = pwr_ctrl_handle;
                ESP_LOGI(sdmmc_tag, "Enabled SD power via on-chip LDO (chan=%d)", (int)ldo_cfg.ldo_chan_id);
            }
            else
            {
                ESP_LOGW(sdmmc_tag, "Failed to enable on-chip LDO for SD (err=%s), continue without it", esp_err_to_name(ldo_ret));
            }
        }

        /* LDO稳定后，拉低PMOS栅极，上电SD卡VDD；保留少许延时给电容充电 */
        vTaskDelay(pdMS_TO_TICKS(5));
        gpio_set_level(SD_PWR_GATE_GPIO, 0); /* 导通，上电 */
        vTaskDelay(pdMS_TO_TICKS(10));

        sdmmc_slot_config_t sdmmc_config = SDMMC_SLOT_CONFIG_DEFAULT(); /* SDMMC控制器硬件相关设置,总线宽度为4位 */
        sdmmc_config.width = 4;                                         /* SDMMC总线宽度为4 */
        sdmmc_config.clk = SDMMC_CLK_GPIO;                              /* SDMMC的时钟引脚 */
        sdmmc_config.cmd = SDMMC_CMD_GPIO;                              /* SDMMC的命令引脚 */
        sdmmc_config.d0 = SDMMC_D0_GPIO;                                /* SDMMC的数据0引脚 */
        sdmmc_config.d1 = SDMMC_D1_GPIO;                                /* SDMMC的数据1引脚 */
        sdmmc_config.d2 = SDMMC_D2_GPIO;                                /* SDMMC的数据2引脚 */
        sdmmc_config.d3 = SDMMC_D3_GPIO;                                /* SDMMC的数据3引脚 */
        sdmmc_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;          /* 内部弱上拉 */

        ret = esp_vfs_fat_sdmmc_mount(mount_point, &sdmmc_host, &sdmmc_config, &mount_config, &card); /* 挂载文件系统(内部会调用sdmmc_host_init_slot初始化SDMMC) */
        if (ret != ESP_OK)
        {
            if (ret == ESP_FAIL)
            {
                ESP_LOGE(sdmmc_tag, "Failed to mount filesystem. "
                                    "If you want the card to be formatted, set the EXAMPLE_FORMAT_IF_MOUNT_FAILED menuconfig option.");
            }
            else
            {
                ESP_LOGE(sdmmc_tag, "Failed to initialize the card (%s). "
                                    "Make sure SD card lines have pull-up resistors in place.",
                         esp_err_to_name(ret));
            }
            /* 失败时，关断电源以避免不确定状态；下一次重试时会再次上电 */
            gpio_set_level(SD_PWR_GATE_GPIO, 1);
            sdmmc_mount_flag = 0xFF;
            return;
        }

        /* 打印当前TF卡相关信息 */
        sdmmc_card_print_info(stdout, card);
        sdmmc_mount_flag = 0x01;
        ESP_LOGI(sdmmc_tag, "SD card mount to %s", mount_point);
        /* 打印挂载点下的所有文件（相对路径） */
        ESP_LOGI(sdmmc_tag, "Listing files under %s:", mount_point);
        ListFilesRecursive(mount_point, "");

        return;
    }

    void InitializeSPIFFS()
    {
        ESP_LOGI(TAG, "Initializing SPIFFS");

        esp_vfs_spiffs_conf_t conf = {
            .base_path = "/audio",
            .partition_label = "audio",
            .max_files = 8,
            .format_if_mount_failed = false};

        // Use settings defined above to initialize and mount SPIFFS filesystem.
        // Note: esp_vfs_spiffs_register is an all-in-one convenience function.
        esp_err_t ret = esp_vfs_spiffs_register(&conf);

        if (ret != ESP_OK)
        {
            if (ret == ESP_FAIL)
            {
                ESP_LOGE(TAG, "Failed to mount or format filesystem");
            }
            else if (ret == ESP_ERR_NOT_FOUND)
            {
                ESP_LOGE(TAG, "Failed to find SPIFFS partition");
            }
            else
            {
                ESP_LOGE(TAG, "Failed to initialize SPIFFS (%s)", esp_err_to_name(ret));
            }
            return;
        }

        size_t total = 0, used = 0;
        ret = esp_spiffs_info(conf.partition_label, &total, &used);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to get SPIFFS partition information (%s). Formatting...", esp_err_to_name(ret));
            return;
        }
        else
        {
            ESP_LOGI(TAG, "Partition size: total: %d, used: %d", total, used);
        }

        // 列出所有文件（使用 POSIX VFS 接口，兼容性更好）
        ESP_LOGI(TAG, "Listing files in /audio:");
        DIR *dir = opendir(conf.base_path);
        if (!dir)
        {
            ESP_LOGW(TAG, "opendir(%s) failed: %s", conf.base_path, strerror(errno));
        }
        else
        {
            struct dirent *ent;
            while ((ent = readdir(dir)) != nullptr)
            {
                const char *name = ent->d_name;
                if (strcmp(name, ".") == 0 || strcmp(name, "..") == 0)
                    continue;
                ESP_LOGI(TAG, "Found file: %s", name);
            }
            closedir(dir);
        }
    }

    //     static esp_err_t bsp_enable_dsi_phy_power(void)
    //     {
    // #if MIPI_DSI_PHY_PWR_LDO_CHAN > 0
    //         // Turn on the power for MIPI DSI PHY, so it can go from "No Power" state to "Shutdown" state
    //         static esp_ldo_channel_handle_t phy_pwr_chan = NULL;
    //         esp_ldo_channel_config_t ldo_cfg = {
    //             .chan_id = MIPI_DSI_PHY_PWR_LDO_CHAN,
    //             .voltage_mv = MIPI_DSI_PHY_PWR_LDO_VOLTAGE_MV,
    //         };
    //         esp_ldo_acquire_channel(&ldo_cfg, &phy_pwr_chan);
    //         ESP_LOGI(TAG, "MIPI DSI PHY Powered on");
    // #endif // BSP_MIPI_DSI_PHY_PWR_LDO_CHAN > 0

    //         return ESP_OK;
    //     }

    //     void InitializeLCD()
    //     {
    //         bsp_enable_dsi_phy_power();
    //         esp_lcd_panel_io_handle_t io = NULL;
    //         esp_lcd_panel_handle_t disp_panel = NULL;

    //         esp_lcd_dsi_bus_handle_t mipi_dsi_bus = NULL;
    //         esp_lcd_dsi_bus_config_t bus_config = ST7703_PANEL_BUS_DSI_2CH_CONFIG();
    //         esp_lcd_new_dsi_bus(&bus_config, &mipi_dsi_bus);

    //         ESP_LOGI(TAG, "Install MIPI DSI LCD control panel");
    //         // we use DBI interface to send LCD commands and parameters
    //         esp_lcd_dbi_io_config_t dbi_config = ST7703_PANEL_IO_DBI_CONFIG();
    //         esp_lcd_new_panel_io_dbi(mipi_dsi_bus, &dbi_config, &io);

    //         esp_lcd_dpi_panel_config_t dpi_config = {
    //             .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
    //             .dpi_clock_freq_mhz = 46,
    //             .pixel_format = LCD_COLOR_PIXEL_FORMAT_RGB565,
    //             .num_fbs = 1,
    //             .video_timing = {
    //                 .h_size = 720,
    //                 .v_size = 720,
    //                 .hsync_pulse_width = 20,
    //                 .hsync_back_porch = 80,
    //                 .hsync_front_porch = 80,
    //                 .vsync_pulse_width = 4,
    //                 .vsync_back_porch = 12,
    //                 .vsync_front_porch = 30,
    //             },
    //             .flags = {
    //                 .use_dma2d = true,
    //             },
    //         };
    //         st7703_vendor_config_t vendor_config = {

    //             .mipi_config = {
    //                 .dsi_bus = mipi_dsi_bus,
    //                 .dpi_config = &dpi_config,
    //             },
    //             .flags = {
    //                 .use_mipi_interface = 1,
    //             },
    //         };

    //         const esp_lcd_panel_dev_config_t lcd_dev_config = {
    //             .reset_gpio_num = PIN_NUM_LCD_RST,
    //             .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
    //             .bits_per_pixel = 16,
    //             .vendor_config = &vendor_config,
    //         };
    //         esp_lcd_new_panel_st7703(io, &lcd_dev_config, &disp_panel);
    //         esp_lcd_panel_reset(disp_panel);
    //         esp_lcd_panel_init(disp_panel);

    //         display_ = new MipiLcdDisplay(io, disp_panel, DISPLAY_WIDTH, DISPLAY_HEIGHT,
    //                                       DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY,
    //                                       {
    //                                           .text_font = &font_puhui_30_4,
    //                                           .icon_font = &font_awesome_30_4,
    //                                           .emoji_font = font_emoji_64_init(),
    //                                       });
    //     }
    //     void InitializeTouch()
    //     {
    //         esp_lcd_touch_handle_t tp;
    //         esp_lcd_touch_config_t tp_cfg = {
    //             .x_max = DISPLAY_WIDTH,
    //             .y_max = DISPLAY_HEIGHT,
    //             .rst_gpio_num = GPIO_NUM_23,
    //             .int_gpio_num = GPIO_NUM_NC,
    //             .levels = {
    //                 .reset = 0,
    //                 .interrupt = 0,
    //             },
    //             .flags = {
    //                 .swap_xy = 0,
    //                 .mirror_x = 0,
    //                 .mirror_y = 0,
    //             },
    //         };
    //         esp_lcd_panel_io_handle_t tp_io_handle = NULL;
    //         esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    //         tp_io_config.scl_speed_hz = 400 * 1000;
    //         esp_err_t err = esp_lcd_new_panel_io_i2c(i2c_bus_, &tp_io_config, &tp_io_handle);
    //         if (err != ESP_OK)
    //         {
    //             ESP_LOGE(TAG, "Create touch I2C IO failed: %s (0x%x)", esp_err_to_name(err), err);
    //             ESP_LOGW(TAG, "Touch will be disabled. Continuing without touch.");
    //             return;
    //         }
    //         ESP_LOGI(TAG, "Initialize touch controller");
    //         err = esp_lcd_touch_new_i2c_gt911(tp_io_handle, &tp_cfg, &tp);
    //         if (err != ESP_OK)
    //         {
    //             ESP_LOGE(TAG, "GT911 init failed: %s (0x%x). Disabling touch.", esp_err_to_name(err), err);
    //             // Touch not critical, continue without registering LVGL touch
    //             return;
    //         }
    //         const lvgl_port_touch_cfg_t touch_cfg = {
    //             .disp = lv_display_get_default(),
    //             .handle = tp,
    //         };
    //         lvgl_port_add_touch(&touch_cfg);
    //         ESP_LOGI(TAG, "Touch panel initialized successfully");
    //     }
    void InitializeButtons()
    {

        boot_button_.OnClick([this]()
                             {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting && !WifiStation::GetInstance().IsConnected()) {
                ResetWifiConfiguration();
            }
            app.ToggleChatState(); });
        // 暂时覆盖：按下 BOOT 按钮即发送一帧测试数据（type=0x06），方便另一台设备的 FaceProtocol 收到并打印
        // boot_button_.OnClick([this]()
        //                      {
        //     if (!face_protocol_) {
        //         ESP_LOGE(TAG, "FaceProtocol not initialized, cannot send test frame");
        //         return;
        //     }
        //     int a = 100;
        //     int b = 50;
        //     std::vector<uint8_t> params = { static_cast<uint8_t>((a >> 24) & 0xFF), static_cast<uint8_t>((a >> 16) & 0xFF),
        //                                     static_cast<uint8_t>((a >> 8) & 0xFF),  static_cast<uint8_t>(a & 0xFF),
        //                                     static_cast<uint8_t>((b >> 24) & 0xFF), static_cast<uint8_t>((b >> 16) & 0xFF),
        //                                     static_cast<uint8_t>((b >> 8) & 0xFF),  static_cast<uint8_t>(b & 0xFF) };

        //     bool ok = face_protocol_->send(0x07, params);
        //     ESP_LOGI(TAG, "BOOT pressed: send type=0x07 %s, rtt=%lld us",
        //              ok ? "OK" : "FAIL", (long long)face_protocol_->last_rtt_us()); });
    };

    void InitializeDisplay()
    {
        // Initialize display
        display_ = new NoDisplay();
    }

public:
    XiangjiaChatWaveshareP4() : boot_button_(BOOT_BUTTON_GPIO)
    {
        InitializeDisplay();
        // 启动 UART 面部协议（内部会启动底层字节流并注册接收回调）
        // InitializeUartFaceProtocol();
        InitializeCodecI2c();
        // InitializeIot();
        // InitializeLCD();
        // InitializeTouch();
        InitializeButtons();
        // GetBacklight()->RestoreBrightness();
        InitializeUart();
        // InitializeSPIFFS();
        InitializeSdmmc();
    }

    virtual AudioCodec *GetAudioCodec() override
    {
        static UsbAudioCodec audio_codec(
            std::unique_ptr<AudioCodec>(new BoxAudioCodec(
                i2c_bus_,
                AUDIO_INPUT_SAMPLE_RATE,
                AUDIO_OUTPUT_SAMPLE_RATE,
                AUDIO_I2S_GPIO_MCLK,
                AUDIO_I2S_GPIO_BCLK,
                AUDIO_I2S_GPIO_WS,
                AUDIO_I2S_GPIO_DOUT,
                AUDIO_I2S_GPIO_DIN,
                AUDIO_CODEC_PA_PIN,
                AUDIO_CODEC_ES8311_ADDR,
                AUDIO_CODEC_ES7210_ADDR,
                AUDIO_INPUT_REFERENCE)));

        return &audio_codec;
    }

    virtual Display *GetDisplay() override
    {
        return display_;
    }

    virtual int GetFaceUartNum() const override
    {
        return UART_PORT;
    }
};

// void XiangjiaChatWaveshareP4::HandleUartData(uint8_t *data, size_t size)
// {
//     // Handle UART data processing here
//     data[size] = '\0'; // 确保数据以 null 结尾
//     ESP_LOGI(TAG, "Received %d bytes from UART1:%s", size, data);
// }

DECLARE_BOARD(XiangjiaChatWaveshareP4);
