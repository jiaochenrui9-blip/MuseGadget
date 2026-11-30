/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * 立创·实战派 ESP32-S3 (LCKFB-SZPI-ESP32-S3-VA)：
 * 移植进行中：已完成主 I2C/PCA9557（第 2 步）、ST7789/LVGL 显示（第 3 步）、
 * FT6336 触摸与横屏坐标变换（第 4 步）以及 BOOT 按键轮询；音频与关机回调尚未实现。
 */
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "esp_lv_adapter.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "muse_board.h"
#include "muse_mem.h"

static const char *TAG = "board";

/* ---- I2C 总线与 PCA9557 IO 扩展 ---- */
#define I2C_SDA             GPIO_NUM_1      /* 主 I2C 数据线：共用挂载 PCA9557、触摸、ES8311、ES7210 等 */
#define I2C_SCL             GPIO_NUM_2      /* 主 I2C 时钟线（板上已有 1 kΩ 硬件上拉） */
#define I2C_FREQ_HZ         400000          /* 快速模式 400 kHz（PCA9557/FT6336/ES8311/ES7210 均支持） */

#define EXP_ADDR            0x19            /* PCA9557 7 位地址（A0 上拉，A1、A2 接地） */
#define EXP_REG_OUT         0x01            /* Register 1：8 位输出电平寄存器 */
#define EXP_REG_CONFIG      0x03            /* Register 3：8 位方向配置寄存器（0 = 输出，1 = 输入） */

/* 把 1 左移对应位数得到引脚掩码（1<<0 = 0x01, 1<<1 = 0x02, 1<<2 = 0x04） */
#define EXP_PIN_LCD_CS      (1u << 0)       /* 0000_0001 (0x01)：IO0 屏幕片选（低电平选中，10k 上拉） */
#define EXP_PIN_PA_EN       (1u << 1)       /* 0000_0010 (0x02)：IO1 NS4150B 功放使能（高电平开启，10k 下拉） */
#define EXP_PIN_CAM_PWDN    (1u << 2)       /* 0000_0100 (0x04)：IO2 摄像头 PWDN（高电平掉电休眠，10k 上拉） */
#define EXP_OUTPUT_PINS     (EXP_PIN_LCD_CS | EXP_PIN_PA_EN | EXP_PIN_CAM_PWDN)

/*
 * Register 3 方向值：PCA9557 规定 0 = 输出、1 = 输入。
 * 上面三个输出脚合起来是 0x07 (0000_0111)，按位取反后得到 0xF8 (1111_1000)：
 * 即 Bit7~Bit3 为 1（保持输入），Bit2~Bit0 为 0（设为输出）。
 */
#define EXP_DIR_CONFIG      ((uint8_t)~EXP_OUTPUT_PINS)

/* ---- 屏幕 ST7789 与背光 LEDC ---- */
#define LCD_H_RES           320             /* 横屏宽度（面板原生 240x320，硬件 swap_xy 后为 320x240） */
#define LCD_V_RES           240             /* 横屏高度 */
#define LCD_HOST            SPI3_HOST       /* 屏幕占用 SPI3，总线上仅挂屏幕一颗从设备 */
#define LCD_MOSI            GPIO_NUM_40     /* SPI 数据输出（无 MISO） */
#define LCD_SCLK            GPIO_NUM_41     /* SPI 时钟 */
#define LCD_DC              GPIO_NUM_39     /* 命令/数据切换脚 */
#define LCD_RST             GPIO_NUM_NC     /* 屏幕 RST 接整板 EN，无独立复位脚，reset() 走 SWRESET */
#define LCD_BL              GPIO_NUM_42     /* 背光经 1k 驱动 PMOS Q2，低电平点亮，有 10k 上拉 */
#define LCD_PCLK_HZ         (80 * 1000 * 1000)  /* 80 MHz SPI 时钟（整屏传输约 15.4 ms，花屏可降至 60 MHz） */
#define LCD_SPI_MODE        2               /* 实战派 ST7789 面板固定使用 SPI Mode 2 (CPOL=1, CPHA=0) */
#define DRAW_BUF_LINES      32              /* LVGL 条带双缓冲高度（每块 320*32*2 = 20 KB，放内部 SRAM） */

#define BL_LEDC_TIMER       LEDC_TIMER_0
#define BL_LEDC_CHANNEL     LEDC_CHANNEL_0
#define BL_LEDC_DUTY_RES    LEDC_TIMER_10_BIT
#define BL_LEDC_MAX_DUTY    ((1u << 10) - 1)    /* 10-bit 最大占空比 1023 */
#define BL_LEDC_FREQ_HZ     20000               /* 20 kHz PWM，避免频闪与人耳噪声 */

/* ---- 触摸芯片 FT6336 ---- */
#define TOUCH_ADDR          0x38            /* FT6336 7 位 I2C 地址（挂在主 I2C0，无独立 INT/RST 脚） */
#define TOUCH_REG_TD_STATUS 0x02            /* 触摸点数寄存器（低 4 位为当前有效点数，0~2） */
#define TOUCH_REG_P1        0x03            /* 第 1 触摸点坐标起始寄存器（XH, XL, YH, YL 共 4 字节） */

/* ---- 用户按键 ---- */
#define TALK_GPIO           GPIO_NUM_0          /* SW2 = BOOT 键，低电平有效，板上唯一用户按键 */

static i2c_master_bus_handle_t s_i2c;
static i2c_master_dev_handle_t s_exp;
static i2c_master_dev_handle_t s_touch_dev;
static SemaphoreHandle_t s_exp_lock;
/*
 * PCA9557 没有类似 STM32 BSRR 的单脚置位/复位寄存器，每次写 Register 1 都会同时覆盖全部 8 个引脚。
 * 因此在内存里保存一份当前输出字节的镜像（类似软件维护的 ODR），改单脚时先改它再整字节写入。
 */
static uint8_t s_exp_out;
static esp_lcd_panel_handle_t s_panel;
static muse_gpio_button_t s_talk;

/* 向主 I2C 总线挂载一个 7 位地址从设备 */
static esp_err_t i2c_add_device(uint8_t addr, i2c_master_dev_handle_t *dev)
{
    const i2c_device_config_t cfg =
    {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    return i2c_master_bus_add_device(s_i2c, &cfg, dev);
}

/* 写 PCA9557 指定寄存器（控制字节 + 1 字节数据） */
static esp_err_t exp_write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] =
    {
        reg,
        val,
    };
    return i2c_master_transmit(s_exp, buf, sizeof(buf), 50);
}

/*
 * 按位掩码修改 PCA9557 的输出引脚（如传入 EXP_PIN_LCD_CS / EXP_PIN_PA_EN），保持其余引脚状态不变。
 * 使用互斥锁保护缓存字节 s_exp_out 与 I2C 传输，供屏幕片选和音频功放开关跨任务安全调用。
 */
static esp_err_t exp_set(uint8_t pin_mask, bool high)
{
    xSemaphoreTake(s_exp_lock, portMAX_DELAY);
    uint8_t next_out;
    if (high)
    {
        next_out = (uint8_t)(s_exp_out | pin_mask);     /* 目标位设 1，其余位不变 */
    }
    else
    {
        next_out = (uint8_t)(s_exp_out & ~pin_mask);    /* 目标位清 0，其余位不变 */
    }

    esp_err_t err = exp_write_reg(EXP_REG_OUT, next_out);
    if (err == ESP_OK)
    {
        s_exp_out = next_out;
    }
    xSemaphoreGive(s_exp_lock);
    return err;
}

/* 板级最先执行的初始化：建立主 I2C 总线并复位 PCA9557 输出状态 */
static esp_err_t init(void)
{
    const i2c_master_bus_config_t i2c_cfg =
    {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&i2c_cfg, &s_i2c), TAG, "i2c bus init failed");

    s_exp_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_exp_lock != NULL, ESP_ERR_NO_MEM, TAG, "exp mutex alloc failed");
    ESP_RETURN_ON_ERROR(i2c_add_device(EXP_ADDR, &s_exp), TAG, "pca9557 add failed");

    /*
     * PCA9557 的 RESET# 接在整板 EN 上，esp_restart() 等软重启不会复位它。
     * 先写输出电平（Register 1 = 0x05），再切方向为输出（Register 3 = 0xF8），避免方向切换瞬间产生毛刺：
     *   - IO0 (EXP_PIN_LCD_CS)   = 1：SPI 未初始化前保持屏幕不选中
     *   - IO1 (EXP_PIN_PA_EN)    = 0：关闭功放，防止开机杂音或软重启残留开启
     *   - IO2 (EXP_PIN_CAM_PWDN) = 1：摄像头保持掉电休眠
     */
    s_exp_out = EXP_PIN_LCD_CS | EXP_PIN_CAM_PWDN;      /* 0x01 | 0x04 = 0x05 (0000_0101) */
    ESP_RETURN_ON_ERROR(exp_write_reg(EXP_REG_OUT, s_exp_out), TAG, "pca9557 out init failed");
    ESP_RETURN_ON_ERROR(exp_write_reg(EXP_REG_CONFIG, EXP_DIR_CONFIG), TAG, "pca9557 dir init failed");

    /* 挂载 FT6336 触摸芯片到主 I2C 总线（RESET 接整板 EN，无独立复位脚和中断脚） */
    ESP_RETURN_ON_ERROR(i2c_add_device(TOUCH_ADDR, &s_touch_dev), TAG, "ft6336 add failed");

    /* 初始化 BOOT 按键（低电平有效，启用内部上拉与软件消抖） */
    ESP_RETURN_ON_ERROR(muse_gpio_button_init(&s_talk, TALK_GPIO), TAG, "talk button init failed");

    ESP_LOGI(TAG, "I2C0, PCA9557 (0x%02X), FT6336 (0x%02X) and BOOT button initialized",
             EXP_ADDR, TOUCH_ADDR);
    return ESP_OK;
}

/* 从 FT6336 指定寄存器连续读取 n 字节 */
static esp_err_t touch_read_regs(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(s_touch_dev, &reg, 1, buf, n, 50);
}

/*
 * LVGL 指针输入设备轮询回调：
 * 实战派 FT6336 未接 EINT 中断脚，由 LVGL 后台任务定时轮询读取。
 * 原生面板为 240x320 竖屏，显示端通过 swap_xy + mirror_x 转为 320x240 横屏，
 * 因此触摸原始坐标 (raw_x, raw_y) 做“先镜像 X、再交换 X/Y”变换：
 *   x = raw_y                   (0 ~ 319)
 *   y = (LCD_V_RES - 1) - raw_x (0 ~ 239)
 */
static void touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    data->state = LV_INDEV_STATE_RELEASED;

    /* 一次连续读取 0x02(TD_STATUS) 与 0x03~0x06(P1 坐标)，减少 I2C 事务开销 */
    uint8_t buf[5];
    if (touch_read_regs(TOUCH_REG_TD_STATUS, buf, sizeof(buf)) != ESP_OK)
    {
        return;
    }

    uint8_t points = buf[0] & 0x0F;
    if (points == 0 || points > 2)
    {
        return;
    }

    int raw_x = ((buf[1] & 0x0F) << 8) | buf[2];
    int raw_y = ((buf[3] & 0x0F) << 8) | buf[4];

    int x = raw_y;
    int y = (LCD_V_RES - 1) - raw_x;

    /* 边界钳位，防止偶发异常坐标越界 */
    if (x < 0)
    {
        x = 0;
    }
    else if (x >= LCD_H_RES)
    {
        x = LCD_H_RES - 1;
    }

    if (y < 0)
    {
        y = 0;
    }
    else if (y >= LCD_V_RES)
    {
        y = LCD_V_RES - 1;
    }

    data->point.x = x;
    data->point.y = y;
    data->state = LV_INDEV_STATE_PRESSED;
}

/* 初始化背光 LEDC、SPI3 总线、ST7789 面板与 FT6336 触摸，并启动 LVGL 适配层 */
static lv_display_t *display_start(lv_indev_t **touch)
{
    if (touch != NULL)
    {
        *touch = NULL;
    }

    /* 1. 背光 PWM：GPIO42 接 PMOS 低电平点亮，开启硬件反相后 duty=0 即熄灭、1023 即最亮 */
    const ledc_timer_config_t bl_timer =
    {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = BL_LEDC_DUTY_RES,
        .timer_num = BL_LEDC_TIMER,
        .freq_hz = BL_LEDC_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    const ledc_channel_config_t bl_ch =
    {
        .gpio_num = LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = BL_LEDC_CHANNEL,
        .timer_sel = BL_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
        .flags.output_invert = 1,
    };
    if (ledc_timer_config(&bl_timer) != ESP_OK || ledc_channel_config(&bl_ch) != ESP_OK)
    {
        ESP_LOGE(TAG, "backlight ledc init failed");
        return NULL;
    }

    /* 2. 初始化 SPI3 总线，使用自动分配 DMA 通道 */
    const spi_bus_config_t bus =
    {
        .sclk_io_num = LCD_SCLK,
        .mosi_io_num = LCD_MOSI,
        .miso_io_num = GPIO_NUM_NC,
        .quadwp_io_num = GPIO_NUM_NC,
        .quadhd_io_num = GPIO_NUM_NC,
        .max_transfer_sz = LCD_H_RES * DRAW_BUF_LINES * 2,
    };
    if (spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK)
    {
        ESP_LOGE(TAG, "spi3 bus init failed");
        return NULL;
    }

    /* 3. 创建 SPI 面板 IO：片选接在 PCA9557 IO0 上，cs_gpio_num 填 GPIO_NUM_NC */
    esp_lcd_panel_io_handle_t io = NULL;
    const esp_lcd_panel_io_spi_config_t io_cfg =
    {
        .cs_gpio_num = GPIO_NUM_NC,
        .dc_gpio_num = LCD_DC,
        .spi_mode = LCD_SPI_MODE,
        .pclk_hz = LCD_PCLK_HZ,
        .trans_queue_depth = 10,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    if (esp_lcd_new_panel_io_spi(LCD_HOST, &io_cfg, &io) != ESP_OK)
    {
        ESP_LOGE(TAG, "lcd panel io init failed");
        return NULL;
    }

    /* 4. 创建 ST7789 面板驱动：无独立复位脚（reset_gpio_num = -1），由 reset() 发 SWRESET */
    const esp_lcd_panel_dev_config_t panel_cfg =
    {
        .reset_gpio_num = LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    if (esp_lcd_new_panel_st7789(io, &panel_cfg, &s_panel) != ESP_OK)
    {
        ESP_LOGE(TAG, "st7789 panel new failed");
        return NULL;
    }

    /*
     * 关键时序（实战派硬件特有）：
     * 必须先调用 esp_lcd_panel_reset()，再通过 PCA9557 拉低 IO0 选中屏幕，最后调用 esp_lcd_panel_init()。
     * 原因：SPI Mode 2 空闲时钟为高电平（CPOL=1），reset 时的首次 SPI 传输在 CS=1（未选中）状态下完成，
     * 恰好把 SCLK 稳定到高电平；若提前拉低 CS，SCLK 从 0 跳到 1 会被屏幕误认作 1 个时钟沿导致移位错位。
     */
    if (esp_lcd_panel_reset(s_panel) != ESP_OK)
    {
        ESP_LOGE(TAG, "st7789 panel reset failed");
        return NULL;
    }

    if (exp_set(EXP_PIN_LCD_CS, false) != ESP_OK)
    {
        ESP_LOGE(TAG, "pca9557 lcd cs assert failed");
        return NULL;
    }

    /* 面板初始化与方向配置：原生 240x320 经硬件 swap_xy + mirror_x 转为 320x240 横屏 */
    if (esp_lcd_panel_init(s_panel) != ESP_OK ||
        esp_lcd_panel_invert_color(s_panel, true) != ESP_OK ||
        esp_lcd_panel_swap_xy(s_panel, true) != ESP_OK ||
        esp_lcd_panel_mirror(s_panel, true, false) != ESP_OK ||
        esp_lcd_panel_disp_on_off(s_panel, true) != ESP_OK)
    {
        ESP_LOGE(TAG, "st7789 panel init sequence failed");
        return NULL;
    }

    /* 5. 启动 esp_lv_adapter：在内部 SRAM 开 32 行条带双缓冲，LVGL 不做软件旋转 */
    esp_lv_adapter_config_t adapter_cfg = ESP_LV_ADAPTER_DEFAULT_CONFIG();
    adapter_cfg.task_core_id = MUSE_UI_CORE;
    adapter_cfg.task_priority = MUSE_UI_PRIORITY;
    if (esp_lv_adapter_init(&adapter_cfg) != ESP_OK)
    {
        ESP_LOGE(TAG, "lvgl adapter init failed");
        return NULL;
    }

    const esp_lv_adapter_display_config_t disp_cfg =
    {
        .panel = s_panel,
        .panel_io = io,
        .profile =
        {
            .interface = ESP_LV_ADAPTER_PANEL_IF_OTHER,
            .rotation = ESP_LV_ADAPTER_ROTATE_0,
            .hor_res = LCD_H_RES,
            .ver_res = LCD_V_RES,
            .buffer_height = DRAW_BUF_LINES,
            .use_psram = false,
            .require_double_buffer = true,
        },
        .tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_NONE,
    };
    lv_display_t *disp = esp_lv_adapter_register_display(&disp_cfg);
    if (disp == NULL)
    {
        ESP_LOGE(TAG, "lvgl display register failed");
        return NULL;
    }

    /* 6. 注册 LVGL 指针输入设备，按默认周期轮询 FT6336 */
    lv_indev_t *indev = lv_indev_create();
    if (indev == NULL)
    {
        ESP_LOGE(TAG, "lvgl touch indev create failed");
        return NULL;
    }
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_display(indev, disp);
    lv_indev_set_read_cb(indev, touch_read_cb);
    if (touch != NULL)
    {
        *touch = indev;
    }

    if (esp_lv_adapter_start() != ESP_OK)
    {
        ESP_LOGE(TAG, "lvgl adapter start failed");
        return NULL;
    }

    ESP_LOGI(TAG, "ST7789 (%dx%d), FT6336 touch and LVGL started", LCD_H_RES, LCD_V_RES);
    return disp;
}

/* 跨任务访问 LVGL 对象前加锁（timeout_ms = -1 表示一直等待） */
static bool display_lock(int timeout_ms)
{
    return esp_lv_adapter_lock(timeout_ms) == ESP_OK;
}

/* 调节背光亮度（0 = 关闭，100 = 最亮） */
static void set_brightness(int pct)
{
    if (pct < 0)
    {
        pct = 0;
    }
    else if (pct > 100)
    {
        pct = 100;
    }

    uint32_t duty = (uint32_t)pct * BL_LEDC_MAX_DUTY / 100;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, BL_LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, BL_LEDC_CHANNEL);
}

/* 屏幕进出休眠（SLPIN/SLPOUT），保留面板显存，唤醒后画面立即恢复 */
static void panel_sleep(bool sleep)
{
    esp_lcd_panel_disp_sleep(s_panel, sleep);
}

/* 息屏后暂停/恢复 LVGL 渲染任务与 tick，降低空闲功耗 */
static void display_pause(bool pause)
{
    if (pause)
    {
        esp_lv_adapter_pause(-1);
    }
    else
    {
        esp_lv_adapter_resume();
    }
}

/* 轮询 BOOT 键消抖状态，返回 MUSE_BTN_TALK_* 边沿事件 */
static unsigned poll_buttons(void)
{
    return muse_gpio_button_poll(&s_talk);
}

static const muse_board_t s_board =
{
    .name = "LCKFB SZPI ESP32-S3",
    .width = LCD_H_RES,     /* 原生 240x320 面板横屏使用 */
    .height = LCD_V_RES,
    .round = false,
    .touch = true,
    .diagonal_in = 2.0f,
    .talk_button = "boot",
    .talk_hint =
    {
        LV_ALIGN_TOP_LEFT,
        8,
        8,
    },
    .frame_ms = 40,
    .init = init,
    .display_start = display_start,
    .display_lock = display_lock,
    .display_unlock = esp_lv_adapter_unlock,
    .set_brightness = set_brightness,
    .panel_sleep = panel_sleep,
    .display_pause = display_pause,
    .poll_buttons = poll_buttons,
};

/* Home Link 的 app_main 通过此入口获取当前板级描述结构体 (main/main.c) */
const muse_board_t *muse_board_get(void)
{
    return &s_board;
}
