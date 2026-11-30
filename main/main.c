/* ============================================================================
 * 工程总入口
 *
 * 当前激活阶段：阶段 2 —— USB Host 枚举 MAG160Core，读取 GetParameter1
 *
 * 切换阶段的唯一改动：把下面 #include 和 stageN_run() 换成对应阶段即可。
 * 各阶段的程序文件都放在 stages/stageN/ 目录下，互不干扰。
 * ========================================================================== */

#include "esp_log.h"
#include "stage2.h"

static const char *TAG = "APP";

void app_main(void)
{
    ESP_LOGI(TAG, "MAG160 热成像项目 · ESP32-S31");
    ESP_LOGI(TAG, "当前阶段：2 —— USB Host 枚举热成像摄像头");

    stage2_run();

    /* stage2_run() 创建后台任务后返回；USB 事件在后台任务中持续处理。 */
}
