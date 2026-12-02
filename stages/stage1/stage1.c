/* ============================================================================
 * 阶段 1 · ILI9341 屏硬件自检
 *
 * 目标：只验证"ESP32-S31 → ILI9341"这条 SPI 链路是通的。
 *       红 → 绿 → 蓝 各闪 150ms 循环，肉眼看得到颜色就说明屏驱没问题。
 *
 * 本阶段不做：USB 取流、伪彩、测温、按键。那些是后面阶段的事。
 *
 * 接线见项目根目录 `README.md` 的「接线」一节。引脚配置集中在 ili9341.c 顶部。
 * ========================================================================== */

#include "stage1.h"
#include "ili9341.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "STAGE1";

/* 每种颜色停留时间（毫秒）。想闪慢点改这里。 */
#define SELFTETST_FLASH_MS  150

void stage1_run(void)
{
    ESP_LOGI(TAG, "===== 阶段 1：ILI9341 屏自检开始 =====");
    ESP_LOGI(TAG, "预期现象：整屏 红→绿→蓝 循环，各 %d ms", SELFTETST_FLASH_MS);
    ESP_LOGI(TAG, "若全白/无变化：先查接线，再看串口 [1]~[5] 初始化日志");

    /* ili9341_init() 内部会依次打印：
     *   [1] gpio ok / [2] spi ok / [3] reset done /
     *   [4] init seq done / [5] clear done
     * 五步全有 = 固件侧没问题，剩下的就是接线或屏本身。 */
    ili9341_init();

    while (1) {
        ili9341_fill_screen(LCD_RGB(255, 0, 0));   /* 红 */
        vTaskDelay(pdMS_TO_TICKS(SELFTETST_FLASH_MS));

        ili9341_fill_screen(LCD_RGB(0, 255, 0));   /* 绿 */
        vTaskDelay(pdMS_TO_TICKS(SELFTETST_FLASH_MS));

        ili9341_fill_screen(LCD_RGB(0, 0, 255));   /* 蓝 */
        vTaskDelay(pdMS_TO_TICKS(SELFTETST_FLASH_MS));
    }
}
