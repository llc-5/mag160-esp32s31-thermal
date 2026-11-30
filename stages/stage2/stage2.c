/* ============================================================================
 * 阶段 2：USB Host 枚举 MAG160Core，读取 GetParameter1
 *
 * 目标（只做枚举，不开图像流）：
 *   1. 初始化 ESP32-S31 板载 USB Type-A Host 口；
 *   2. 等待摄像头接入，打印 VID/PID；
 *   3. 匹配 VID 0x833C / PID 0x0001 或 0x0002；
 *   4. claim interface 0，向 EP 0x03 发 GetParameter1；
 *   5. 从 EP 0x82 读 ACK，解析 W/H/fps 并打印。
 *
 * 协议来源：mag160-bundle-read/PROTOCOL.md + magcam.py（已逆向验证）。
 *
 * 注意：本阶段不启动 0x81 图像流，不接屏也能验收。
 * ========================================================================== */

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"

#include "usb/usb_host.h"
#include "usb/usb_helpers.h"

#include "stage2.h"

static const char *TAG = "STAGE2";

/* ---------------- 协议常量（来自 PROTOCOL.md / magcam.py） ---------------- */

#define MAG160_VID              0x833C
#define MAG160_PID_1            0x0001
#define MAG160_PID_2            0x0002

#define EP_CMD_OUT              0x03
#define EP_CMD_IN               0x82

#define CMD_GET_PARAM1          0x6BB6B66BU
#define CMD_GET_PARAM2          0x6BB6B66CU
#define CMD_GET_CALIINFO        0x6BB6B66FU
#define CMD_SET_SHUTTER         0x6BB6B672U
#define CMD_START_XFER          0x6BB6B673U
#define CMD_STOP_XFER           0x6BB6B674U

#define ACK_GET_PARAM1          0x5BB5B55BU
#define ACK_GET_PARAM2          0x5BB5B55CU
#define ACK_GET_CALIINFO        0x5BB5B55FU
#define ACK_SET_SHUTTER         0x5BB5B572U
#define ACK_START_XFER          0x5BB5B573U
#define ACK_STOP_XFER           0x5BB5B574U

#define PARAM1_RESPONSE_BYTES   64      /* 必须是 EP MPS(64) 的整数倍 */
#define COMMAND_PACKET_SIZE     8

#define MAG160_INTERFACE_NUM    0
#define MAG160_ALT_SETTING      0

#define PARAM1_RETRY_TIMES      6
#define PARAM1_RETRY_DELAY_MS   150

/* ---------------- 内部状态 ---------------- */

#define EV_NEW_DEV              (1U << 0)
#define EV_DEV_GONE             (1U << 1)

typedef struct {
    usb_host_client_handle_t client_hdl;
    usb_device_handle_t dev_hdl;
    uint8_t pending_addr;
    EventGroupHandle_t event_group;
    SemaphoreHandle_t xfer_done;
} stage2_ctx_t;

typedef struct {
    usb_transfer_status_t status;
    int actual_num_bytes;
    bool completed;
} stage2_xfer_result_t;

static stage2_ctx_t s_ctx;

/* ---------------- 小工具 ---------------- */

static const char *stage2_speed_name(usb_speed_t speed)
{
    switch (speed) {
    case USB_SPEED_LOW:  return "LOW";
    case USB_SPEED_FULL: return "FULL";
    case USB_SPEED_HIGH: return "HIGH";
    default:             return "UNKNOWN";
    }
}

static const char *stage2_xfer_status_name(usb_transfer_status_t status)
{
    switch (status) {
    case USB_TRANSFER_STATUS_COMPLETED: return "COMPLETED";
    case USB_TRANSFER_STATUS_ERROR:     return "ERROR";
    case USB_TRANSFER_STATUS_TIMED_OUT: return "TIMED_OUT";
    case USB_TRANSFER_STATUS_CANCELED:  return "CANCELED";
    case USB_TRANSFER_STATUS_STALL:     return "STALL";
    case USB_TRANSFER_STATUS_OVERFLOW:  return "OVERFLOW";
    case USB_TRANSFER_STATUS_SKIPPED:   return "SKIPPED";
    case USB_TRANSFER_STATUS_NO_DEVICE: return "NO_DEVICE";
    default:                            return "UNKNOWN";
    }
}

static uint32_t stage2_read_le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static uint32_t stage2_ack_for_cmd(uint32_t cmd)
{
    switch (cmd) {
    case CMD_GET_PARAM1:   return ACK_GET_PARAM1;
    case CMD_GET_PARAM2:   return ACK_GET_PARAM2;
    case CMD_GET_CALIINFO: return ACK_GET_CALIINFO;
    case CMD_SET_SHUTTER:  return ACK_SET_SHUTTER;
    case CMD_START_XFER:   return ACK_START_XFER;
    case CMD_STOP_XFER:    return ACK_STOP_XFER;
    default:               return 0;
    }
}

static void stage2_print_bytes(const char *title, const uint8_t *buf, size_t len)
{
    ESP_LOGI(TAG, "%s (%u bytes):", title, (unsigned)len);
    for (size_t i = 0; i < len; i += 8) {
        char line[64];
        int n = snprintf(line, sizeof(line), "  [%02X] ", (unsigned)i);
        for (size_t j = i; j < i + 8 && j < len; j++) {
            n += snprintf(line + n, sizeof(line) - (size_t)n, "%02X ", buf[j]);
        }
        ESP_LOGI(TAG, "%s", line);
    }
}

/* ---------------- USB Host 库事件 ---------------- */

static void stage2_host_lib_task(void *arg)
{
    uint32_t event_flags = 0;

    (void)arg;
    ESP_LOGI(TAG, "USB Host daemon 任务已启动");

    while (1) {
        esp_err_t err = usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "usb_host_lib_handle_events: %s", esp_err_to_name(err));
        }
    }
}

static void stage2_client_event_cb(const usb_host_client_event_msg_t *event_msg, void *arg)
{
    stage2_ctx_t *ctx = (stage2_ctx_t *)arg;

    switch (event_msg->event) {
    case USB_HOST_CLIENT_EVENT_NEW_DEV:
        ctx->pending_addr = event_msg->new_dev.address;
        ESP_LOGI(TAG, "发现新 USB 设备，地址 = %u", ctx->pending_addr);
        xEventGroupSetBits(ctx->event_group, EV_NEW_DEV);
        break;

    case USB_HOST_CLIENT_EVENT_DEV_GONE:
        ESP_LOGW(TAG, "设备断开：dev_hdl=%p", event_msg->dev_gone.dev_hdl);
        if (ctx->dev_hdl == event_msg->dev_gone.dev_hdl) {
            xEventGroupSetBits(ctx->event_group, EV_DEV_GONE);
        }
        break;

    case USB_HOST_CLIENT_EVENT_DEV_SUSPENDED:
        ESP_LOGI(TAG, "设备 suspend");
        break;

    case USB_HOST_CLIENT_EVENT_DEV_RESUMED:
        ESP_LOGI(TAG, "设备 resume");
        break;

    case USB_HOST_CLIENT_EVENT_DEV_REMOVED:
        ESP_LOGW(TAG, "设备 removed，addr=%u", event_msg->dev_removed.address);
        break;

    default:
        ESP_LOGW(TAG, "未处理的 client event = %d", (int)event_msg->event);
        break;
    }
}

/* ---------------- bulk 传输封装 ---------------- */

static void stage2_transfer_cb(usb_transfer_t *transfer)
{
    stage2_xfer_result_t *result = (stage2_xfer_result_t *)transfer->context;

    result->status = transfer->status;
    result->actual_num_bytes = transfer->actual_num_bytes;
    result->completed = true;
    xSemaphoreGive(s_ctx.xfer_done);
}

static esp_err_t stage2_submit_and_wait(stage2_ctx_t *ctx, usb_transfer_t *transfer)
{
    stage2_xfer_result_t result;
    esp_err_t err;

    memset(&result, 0, sizeof(result));
    result.status = USB_TRANSFER_STATUS_ERROR;

    /* 清掉可能残留的计数；本阶段同一时刻只有一个 transfer。 */
    xSemaphoreTake(ctx->xfer_done, 0);

    transfer->context = &result;
    transfer->callback = stage2_transfer_cb;

    ESP_LOGI(TAG, "submit transfer EP=0x%02X num_bytes=%d",
             transfer->bEndpointAddress, transfer->num_bytes);
    err = usb_host_transfer_submit(transfer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "提交 transfer 失败: %s", esp_err_to_name(err));
        return err;
    }

    /* IDF usb_host 不支持 transfer timeout，这里只能等回调。 */
    xSemaphoreTake(ctx->xfer_done, portMAX_DELAY);

    if (!result.completed) {
        ESP_LOGE(TAG, "transfer 回调未标记完成");
        return ESP_FAIL;
    }
    if (result.status != USB_TRANSFER_STATUS_COMPLETED) {
        ESP_LOGE(TAG, "transfer 失败: %s (%d bytes)",
                 stage2_xfer_status_name(result.status), result.actual_num_bytes);
        return ESP_FAIL;
    }

    return ESP_OK;
}

static esp_err_t stage2_bulk_out(stage2_ctx_t *ctx, uint8_t endpoint,
                                 const uint8_t *data, size_t len)
{
    usb_transfer_t *transfer = NULL;
    esp_err_t err;

    err = usb_host_transfer_alloc(COMMAND_PACKET_SIZE, 0, &transfer);
    if (err != ESP_OK || transfer == NULL) {
        ESP_LOGE(TAG, "分配 OUT transfer 失败: %s", esp_err_to_name(err));
        return err == ESP_OK ? ESP_ERR_NO_MEM : err;
    }

    memset(transfer->data_buffer, 0, COMMAND_PACKET_SIZE);
    memcpy(transfer->data_buffer, data, len);

    transfer->device_handle = ctx->dev_hdl;
    transfer->bEndpointAddress = endpoint;
    transfer->num_bytes = (int)len;
    transfer->actual_num_bytes = 0;
    transfer->timeout_ms = 0;

    err = stage2_submit_and_wait(ctx, transfer);
    if (err == ESP_OK) {
        ESP_LOGD(TAG, "EP 0x%02X OUT %u bytes 完成", endpoint, (unsigned)len);
    }

    esp_err_t free_err = usb_host_transfer_free(transfer);
    if (free_err != ESP_OK) {
        ESP_LOGW(TAG, "释放 OUT transfer 失败: %s", esp_err_to_name(free_err));
    }
    return err;
}

static esp_err_t stage2_bulk_in(stage2_ctx_t *ctx, uint8_t endpoint,
                                uint8_t *out_buf, size_t out_buf_size,
                                size_t *actual_len)
{
    usb_transfer_t *transfer = NULL;
    esp_err_t err;

    err = usb_host_transfer_alloc(out_buf_size, 0, &transfer);
    if (err != ESP_OK || transfer == NULL) {
        ESP_LOGE(TAG, "分配 IN transfer 失败: %s", esp_err_to_name(err));
        return err == ESP_OK ? ESP_ERR_NO_MEM : err;
    }

    transfer->device_handle = ctx->dev_hdl;
    transfer->bEndpointAddress = endpoint;
    transfer->num_bytes = (int)out_buf_size;
    transfer->actual_num_bytes = 0;
    transfer->timeout_ms = 0;

    err = stage2_submit_and_wait(ctx, transfer);
    if (err != ESP_OK) {
        usb_host_transfer_free(transfer);
        return err;
    }

    *actual_len = (size_t)transfer->actual_num_bytes;
    if (*actual_len > out_buf_size) {
        *actual_len = out_buf_size;
    }
    memcpy(out_buf, transfer->data_buffer, *actual_len);

    esp_err_t free_err = usb_host_transfer_free(transfer);
    if (free_err != ESP_OK) {
        ESP_LOGW(TAG, "释放 IN transfer 失败: %s", esp_err_to_name(free_err));
    }
    return ESP_OK;
}

static esp_err_t stage2_cmd(stage2_ctx_t *ctx, uint32_t cmd, uint32_t param,
                            bool cmd_only, uint8_t *resp, size_t resp_size,
                            size_t *resp_len)
{
    uint8_t tx[COMMAND_PACKET_SIZE];
    size_t tx_len = cmd_only ? 4 : COMMAND_PACKET_SIZE;

    memset(tx, 0, sizeof(tx));
    tx[0] = (uint8_t)(cmd & 0xFF);
    tx[1] = (uint8_t)((cmd >> 8) & 0xFF);
    tx[2] = (uint8_t)((cmd >> 16) & 0xFF);
    tx[3] = (uint8_t)((cmd >> 24) & 0xFF);

    if (!cmd_only) {
        tx[4] = (uint8_t)(param & 0xFF);
        tx[5] = (uint8_t)((param >> 8) & 0xFF);
        tx[6] = (uint8_t)((param >> 16) & 0xFF);
        tx[7] = (uint8_t)((param >> 24) & 0xFF);
    }

    esp_err_t err = stage2_bulk_out(ctx, EP_CMD_OUT, tx, tx_len);
    if (err != ESP_OK) {
        return err;
    }

    return stage2_bulk_in(ctx, EP_CMD_IN, resp, resp_size, resp_len);
}

static bool stage2_ack_ok(uint32_t cmd, const uint8_t *resp, size_t resp_len)
{
    uint32_t expected = stage2_ack_for_cmd(cmd);
    uint32_t got;

    if (resp_len < 4) {
        ESP_LOGW(TAG, "ACK 太短: %u bytes", (unsigned)resp_len);
        return false;
    }

    got = stage2_read_le32(resp);
    if (got != expected) {
        ESP_LOGW(TAG, "ACK 不符合预期: got=0x%08" PRIx32 ", expect=0x%08" PRIx32,
                 got, expected);
        return false;
    }
    return true;
}

/* ---------------- 摄像头识别与参数读取 ---------------- */

static bool stage2_is_mag160(const usb_device_desc_t *desc)
{
    return desc->idVendor == MAG160_VID &&
           (desc->idProduct == MAG160_PID_1 || desc->idProduct == MAG160_PID_2);
}

static bool stage2_endpoints_exist(const usb_config_desc_t *config_desc)
{
    int offset = 0;
    const usb_ep_desc_t *ep;

    ep = usb_parse_endpoint_descriptor_by_address(config_desc,
                                                  MAG160_INTERFACE_NUM,
                                                  MAG160_ALT_SETTING,
                                                  EP_CMD_OUT, &offset);
    if (ep == NULL) {
        ESP_LOGE(TAG, "配置描述符里找不到 EP 0x%02X", EP_CMD_OUT);
        return false;
    }

    offset = 0;
    ep = usb_parse_endpoint_descriptor_by_address(config_desc,
                                                  MAG160_INTERFACE_NUM,
                                                  MAG160_ALT_SETTING,
                                                  EP_CMD_IN, &offset);
    if (ep == NULL) {
        ESP_LOGE(TAG, "配置描述符里找不到 EP 0x%02X", EP_CMD_IN);
        return false;
    }

    return true;
}

static void stage2_close_device(stage2_ctx_t *ctx, usb_device_handle_t *dev_hdl,
                                bool claimed)
{
    if (claimed && *dev_hdl != NULL) {
        esp_err_t err = usb_host_interface_release(ctx->client_hdl, *dev_hdl,
                                                   MAG160_INTERFACE_NUM);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "释放 interface 失败: %s", esp_err_to_name(err));
        }
    }
    if (*dev_hdl != NULL) {
        esp_err_t err = usb_host_device_close(ctx->client_hdl, *dev_hdl);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "关闭设备失败: %s", esp_err_to_name(err));
        }
        *dev_hdl = NULL;
    }
    ctx->dev_hdl = NULL;
}

static void stage2_probe_device(stage2_ctx_t *ctx, uint8_t dev_addr)
{
    usb_device_handle_t dev_hdl = NULL;
    const usb_device_desc_t *dev_desc = NULL;
    const usb_config_desc_t *config_desc = NULL;
    usb_device_info_t dev_info;
    bool claimed = false;
    uint8_t resp[PARAM1_RESPONSE_BYTES];
    size_t resp_len = 0;
    esp_err_t err;

    err = usb_host_device_open(ctx->client_hdl, dev_addr, &dev_hdl);
    if (err != ESP_OK || dev_hdl == NULL) {
        ESP_LOGE(TAG, "打开设备 addr=%u 失败: %s", dev_addr, esp_err_to_name(err));
        return;
    }

    err = usb_host_get_device_descriptor(dev_hdl, &dev_desc);
    if (err != ESP_OK || dev_desc == NULL) {
        ESP_LOGE(TAG, "读取 device descriptor 失败: %s", esp_err_to_name(err));
        stage2_close_device(ctx, &dev_hdl, false);
        return;
    }

    ESP_LOGI(TAG, "USB 设备 addr=%u: VID=0x%04X PID=0x%04X class=0x%02X/0x%02X/0x%02X MPS0=%u",
             dev_addr,
             dev_desc->idVendor, dev_desc->idProduct,
             dev_desc->bDeviceClass, dev_desc->bDeviceSubClass,
             dev_desc->bDeviceProtocol, dev_desc->bMaxPacketSize0);

    if (!stage2_is_mag160(dev_desc)) {
        ESP_LOGW(TAG, "不是 MAG160Core（期望 VID=0x833C PID=0x0001/0x0002），忽略该设备");
        stage2_close_device(ctx, &dev_hdl, false);
        return;
    }

    ESP_LOGI(TAG, "MAG160Core 匹配成功");

    if (usb_host_device_info(dev_hdl, &dev_info) == ESP_OK) {
        ESP_LOGI(TAG, "USB speed=%s, bConfigurationValue=%u",
                 stage2_speed_name(dev_info.speed), dev_info.bConfigurationValue);
    }

    err = usb_host_get_active_config_descriptor(dev_hdl, &config_desc);
    if (err != ESP_OK || config_desc == NULL) {
        ESP_LOGE(TAG, "读取配置描述符失败: %s", esp_err_to_name(err));
        stage2_close_device(ctx, &dev_hdl, false);
        return;
    }
    ESP_LOGI(TAG, "配置描述符: interfaces=%u, total=%u bytes",
             config_desc->bNumInterfaces, config_desc->wTotalLength);

    ESP_LOGI(TAG, "检查 bulk 端点 0x%02X / 0x%02X ...", EP_CMD_OUT, EP_CMD_IN);
    if (!stage2_endpoints_exist(config_desc)) {
        stage2_close_device(ctx, &dev_hdl, false);
        return;
    }
    ESP_LOGI(TAG, "bulk 端点检查通过");

    ESP_LOGI(TAG, "claim interface %u ...", MAG160_INTERFACE_NUM);
    err = usb_host_interface_claim(ctx->client_hdl, dev_hdl,
                                   MAG160_INTERFACE_NUM, MAG160_ALT_SETTING);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "claim interface %u 失败: %s",
                 MAG160_INTERFACE_NUM, esp_err_to_name(err));
        stage2_close_device(ctx, &dev_hdl, false);
        return;
    }
    ESP_LOGI(TAG, "claim interface %u 完成", MAG160_INTERFACE_NUM);
    claimed = true;
    ctx->dev_hdl = dev_hdl;

    /* 和 PC 端 magcam.py.open() 一样：先发 StopTransferImg + 读 ACK。 */
    ESP_LOGI(TAG, "发送 StopTransferImg + 读 ACK ...");
    memset(resp, 0, sizeof(resp));
    resp_len = 0;
    err = stage2_cmd(ctx, CMD_STOP_XFER, 0, true, resp, sizeof(resp), &resp_len);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "StopTransferImg 失败，继续尝试 GetParameter1: %s",
                 esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "StopTransferImg ACK 长度=%u, 首字=0x%08" PRIx32,
                 (unsigned)resp_len,
                 resp_len >= 4 ? stage2_read_le32(resp) : 0);
    }

    /* GetParameter1 最多重试 6 次，和 PC 端一致。 */
    ESP_LOGI(TAG, "开始 GetParameter1 ...");
    bool got_param = false;
    for (int attempt = 1; attempt <= PARAM1_RETRY_TIMES; attempt++) {
        memset(resp, 0, sizeof(resp));
        resp_len = 0;

        err = stage2_cmd(ctx, CMD_GET_PARAM1, 0, false,
                         resp, sizeof(resp), &resp_len);
        if (err == ESP_OK && stage2_ack_ok(CMD_GET_PARAM1, resp, resp_len) &&
            resp_len >= 32) {
            got_param = true;
            break;
        }

        ESP_LOGW(TAG, "GetParameter1 第 %d/%d 次失败，err=%s, len=%u",
                 attempt, PARAM1_RETRY_TIMES, esp_err_to_name(err),
                 (unsigned)resp_len);
        vTaskDelay(pdMS_TO_TICKS(PARAM1_RETRY_DELAY_MS));
    }

    if (!got_param) {
        ESP_LOGE(TAG, "GetParameter1 最终失败，阶段 2 未通过");
        stage2_print_bytes("最后一次 GetParameter1 响应", resp, resp_len);
        stage2_close_device(ctx, &dev_hdl, claimed);
        return;
    }

    stage2_print_bytes("GetParameter1 响应", resp, resp_len);

    uint32_t width  = stage2_read_le32(resp + 20);
    uint32_t height = stage2_read_le32(resp + 24);
    uint32_t fps    = stage2_read_le32(resp + 28);

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "阶段 2 验收通过：MAG160Core 枚举成功");
    ESP_LOGI(TAG, "W=%" PRIu32 " H=%" PRIu32 " fps=%" PRIu32,
             width, height, fps);
    ESP_LOGI(TAG, "========================================");

    /* 参数读完后保持设备打开，后续阶段直接复用；本阶段不开 0x81 图像流。 */
}

/* ---------------- 客户端任务 ---------------- */

/**
 * @brief 专门驱动 usb_host_client_handle_events() 的任务。
 *
 * 关键：IDF USB Host Library 的 bulk transfer 完成回调是在
 * usb_host_client_handle_events() 内部派发的。如果执行 transfer 的任务自己
 * 阻塞等信号量，同时又由它负责调用 handle_events，就会死锁。
 * 因此把「事件 pumping」和「bulk 命令流程」拆成两个任务。
 */
static void stage2_client_events_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "USB Host client event 任务已启动");

    while (1) {
        esp_err_t err = usb_host_client_handle_events(s_ctx.client_hdl, portMAX_DELAY);
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "usb_host_client_handle_events: %s", esp_err_to_name(err));
        }
    }
}

static void stage2_client_task(void *arg)
{
    (void)arg;

    memset(&s_ctx, 0, sizeof(s_ctx));

    s_ctx.event_group = xEventGroupCreate();
    s_ctx.xfer_done = xSemaphoreCreateBinary();
    if (s_ctx.event_group == NULL || s_ctx.xfer_done == NULL) {
        ESP_LOGE(TAG, "创建 FreeRTOS 同步对象失败");
        vTaskDelete(NULL);
        return;
    }

    usb_host_config_t host_config;
    memset(&host_config, 0, sizeof(host_config));
    host_config.skip_phy_setup = false;
    host_config.root_port_unpowered = false;
    host_config.intr_flags = ESP_INTR_FLAG_LOWMED;
    host_config.peripheral_map = 0;   /* 默认 High-Speed OTG 口，即板载 USB Type-A */

    esp_err_t err = usb_host_install(&host_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install 失败: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "USB Host Library 已安装，等待摄像头接入 Type-A 口...");

    xTaskCreate(stage2_host_lib_task, "usb_host_daemon", 4096, NULL, 5, NULL);

    usb_host_client_config_t client_config;
    memset(&client_config, 0, sizeof(client_config));
    client_config.is_synchronous = false;
    client_config.max_num_event_msg = 4;
    client_config.async.client_event_callback = stage2_client_event_cb;
    client_config.async.callback_arg = &s_ctx;

    err = usb_host_client_register(&client_config, &s_ctx.client_hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_client_register 失败: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "USB Host client 已注册");

    xTaskCreate(stage2_client_events_task, "usb_client_events", 4096,
                NULL, 5, NULL);

    while (1) {
        /* 事件回调由 usb_client_events 任务置位，这里只处理业务动作。 */
        EventBits_t bits = xEventGroupWaitBits(
            s_ctx.event_group,
            EV_NEW_DEV | EV_DEV_GONE,
            pdTRUE,             /* 退出时清除已触发的位 */
            pdFALSE,            /* 任一事件即可唤醒 */
            portMAX_DELAY);

        if (bits & EV_DEV_GONE) {
            ESP_LOGW(TAG, "已打开的设备断开，清理句柄");
            usb_device_handle_t dead_hdl = s_ctx.dev_hdl;
            if (dead_hdl != NULL) {
                usb_host_interface_release(s_ctx.client_hdl, dead_hdl,
                                           MAG160_INTERFACE_NUM);
                usb_host_device_close(s_ctx.client_hdl, dead_hdl);
            }
            s_ctx.dev_hdl = NULL;
        }

        if (bits & EV_NEW_DEV) {
            stage2_probe_device(&s_ctx, s_ctx.pending_addr);
        }
    }
}

void stage2_run(void)
{
    ESP_LOGI(TAG, "创建 USB Host 客户端任务");
    BaseType_t ok = xTaskCreate(stage2_client_task, "stage2_client", 6144,
                                NULL, 5, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建 stage2_client 任务失败");
    }
}
