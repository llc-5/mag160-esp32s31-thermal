/* ============================================================================
 * 阶段 3：MAG160Core 图像流、帧同步、FFC，并把第一帧显示到 ILI9341
 *
 * 本阶段目标：
 *   1. 在阶段 2 已验证 USB Host / GetParameter1 的基础上启动 0x81 图像流；
 *   2. 持续排空 EP 0x81，避免摄像头 watchdog reset；
 *   3. 从字节流中按 magic + 固定帧长做帧同步；
 *   4. 做一次开机 FFC，并支持周期性 FFC；
 *   5. 读到第一帧时立即上屏；FFC 后继续刷新校正画面。
 *
 * 注意：阶段 3 的伪彩只是验证用的简易铁红映射，最终调色板在阶段 4 完成。
 * ========================================================================== */

#include <inttypes.h>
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

#include "ili9341.h"
#include "stage3.h"

static const char *TAG = "STAGE3";

/* ---------------- 协议常量 ---------------- */

#define MAG160_VID              0x833C
#define MAG160_PID_1            0x0001
#define MAG160_PID_2            0x0002

#define EP_CMD_OUT              0x03
#define EP_CMD_IN               0x82
#define EP_IMG_IN               0x81

#define CMD_GET_PARAM1          0x6BB6B66BU
#define CMD_SET_SHUTTER         0x6BB6B672U
#define CMD_START_XFER          0x6BB6B673U
#define CMD_STOP_XFER           0x6BB6B674U

#define ACK_GET_PARAM1          0x5BB5B55BU

#define IMG_W                   160
#define IMG_H                   120
#define IMG_PIXELS              (IMG_W * IMG_H)
#define HDR_LEN                 28
#define TAIL_LEN                28
#define PAYLOAD_BYTES           (IMG_W * IMG_H * 2)
#define FRAME_PERIOD            (HDR_LEN + PAYLOAD_BYTES + TAIL_LEN)

#define FRAME_MAGIC_B0          0x1B
#define FRAME_MAGIC_B1          0xB1
#define FRAME_MAGIC_B2          0xB1
#define FRAME_MAGIC_B3          0x1B

/* 0x1BB1B11C 按 little-endian 发线：1C B1 B1 1B */
#define TAIL_MAGIC_B0           0x1C
#define TAIL_MAGIC_B1           0xB1
#define TAIL_MAGIC_B2           0xB1
#define TAIL_MAGIC_B3           0x1B

#define STREAM_CHUNK            4096      /* EP MPS=64 的整数倍 */
#define COMMAND_PACKET_SIZE     8
#define PARAM1_RESPONSE_BYTES   64

#define PARAM1_RETRY_TIMES      6
#define PARAM1_RETRY_DELAY_MS   150

#define FFC_WARMUP_FRAMES       10
#define FFC_CAPTURE_FRAMES      5
#define FFC_INTERVAL_MS         30000

#define LCD_IMG_X0              ((LCD_WIDTH - IMG_W) / 2)
#define LCD_IMG_Y0              ((LCD_HEIGHT - IMG_H) / 2)
#define DISPLAY_EVERY_N_FRAMES  3

/* ---------------- 事件位 ---------------- */

#define EV_NEW_DEV              (1U << 0)
#define EV_DEV_GONE             (1U << 1)
#define EV_FFC_CLOSE            (1U << 2)
#define EV_FFC_OPEN             (1U << 3)

typedef enum {
    FFC_IDLE = 0,
    FFC_CAPTURING,
} ffc_phase_t;

typedef struct {
    SemaphoreHandle_t sem;
    usb_transfer_status_t status;
    int actual_num_bytes;
    bool completed;
} stage3_xfer_result_t;

typedef struct {
    usb_host_client_handle_t client_hdl;
    usb_device_handle_t dev_hdl;
    uint8_t pending_addr;

    EventGroupHandle_t events;

    SemaphoreHandle_t cmd_done;
    stage3_xfer_result_t cmd_result;

    SemaphoreHandle_t stream_done;
    stage3_xfer_result_t stream_result;

    volatile bool stream_stop;
    volatile ffc_phase_t ffc_phase;
    volatile uint32_t ffc_captured;
    volatile bool ffc_done;
    volatile bool ffc_initial_done;
    volatile bool first_frame_shown;
    TickType_t last_ffc_tick;

    uint32_t frame_count;
    TickType_t fps_tick;
    uint32_t fps_frames;

    /* 帧同步状态机 */
    volatile bool in_frame;
    uint32_t magic_shift;
    uint32_t frame_len;
    uint8_t frame_buf[FRAME_PERIOD];
} stage3_ctx_t;

static stage3_ctx_t s_ctx;

static uint16_t s_raw_frame[IMG_PIXELS];
static uint16_t s_corr_frame[IMG_PIXELS];
static uint32_t s_ffc_sum[IMG_PIXELS];
static uint16_t s_ffc_ref[IMG_PIXELS];
static uint8_t s_indices[IMG_PIXELS];
static uint16_t s_palette[256];

/* ---------------- 小工具 ---------------- */

static const char *stage3_speed_name(usb_speed_t speed)
{
    switch (speed) {
    case USB_SPEED_LOW:  return "LOW";
    case USB_SPEED_FULL: return "FULL";
    case USB_SPEED_HIGH: return "HIGH";
    default:             return "UNKNOWN";
    }
}

static const char *stage3_xfer_status_name(usb_transfer_status_t status)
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

static uint32_t stage3_read_le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static bool stage3_is_mag160(const usb_device_desc_t *desc)
{
    return desc->idVendor == MAG160_VID &&
           (desc->idProduct == MAG160_PID_1 || desc->idProduct == MAG160_PID_2);
}

static void stage3_init_palette(void)
{
    for (int i = 0; i < 256; i++) {
        float t = (float)i / 255.0f;
        int r, g, b;

        if (t < 0.33f) {
            r = (int)(t / 0.33f * 255.0f);
            g = 0;
            b = 0;
        } else if (t < 0.66f) {
            r = 255;
            g = (int)((t - 0.33f) / 0.33f * 255.0f);
            b = 0;
        } else {
            r = 255;
            g = 255;
            b = (int)((t - 0.66f) / 0.34f * 255.0f);
        }

        if (r > 255) r = 255;
        if (g > 255) g = 255;
        if (b > 255) b = 255;
        s_palette[i] = LCD_RGB(r, g, b);
    }
}

/* ---------------- USB transfer 封装 ---------------- */

static void stage3_transfer_cb(usb_transfer_t *transfer)
{
    stage3_xfer_result_t *result = (stage3_xfer_result_t *)transfer->context;

    result->status = transfer->status;
    result->actual_num_bytes = transfer->actual_num_bytes;
    result->completed = true;
    if (result->sem != NULL) {
        xSemaphoreGive(result->sem);
    }
}

static esp_err_t stage3_submit_and_wait(usb_transfer_t *transfer,
                                        stage3_xfer_result_t *result)
{
    esp_err_t err;
    SemaphoreHandle_t sem = result->sem;

    memset(result, 0, sizeof(*result));
    result->sem = sem;
    result->status = USB_TRANSFER_STATUS_ERROR;

    if (result->sem != NULL) {
        xSemaphoreTake(result->sem, 0);
    }

    transfer->context = result;
    transfer->callback = stage3_transfer_cb;

    err = usb_host_transfer_submit(transfer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "提交 transfer 失败: %s", esp_err_to_name(err));
        return err;
    }

    if (result->sem != NULL) {
        /* IDF usb_host 不支持 transfer timeout，这里等回调。 */
        xSemaphoreTake(result->sem, portMAX_DELAY);
    }

    if (!result->completed) {
        ESP_LOGE(TAG, "transfer 回调未标记完成");
        return ESP_FAIL;
    }
    if (result->status != USB_TRANSFER_STATUS_COMPLETED) {
        ESP_LOGE(TAG, "transfer 失败: %s (%d bytes)",
                 stage3_xfer_status_name(result->status), result->actual_num_bytes);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t stage3_bulk_out(stage3_ctx_t *ctx, uint8_t endpoint,
                                 const uint8_t *data, size_t len)
{
    usb_transfer_t *transfer = NULL;
    esp_err_t err = usb_host_transfer_alloc(COMMAND_PACKET_SIZE, 0, &transfer);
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

    err = stage3_submit_and_wait(transfer, &ctx->cmd_result);
    usb_host_transfer_free(transfer);
    return err;
}

static esp_err_t stage3_bulk_in(stage3_ctx_t *ctx, uint8_t endpoint,
                                uint8_t *out_buf, size_t out_buf_size,
                                size_t *actual_len)
{
    usb_transfer_t *transfer = NULL;
    esp_err_t err = usb_host_transfer_alloc(out_buf_size, 0, &transfer);
    if (err != ESP_OK || transfer == NULL) {
        ESP_LOGE(TAG, "分配 IN transfer 失败: %s", esp_err_to_name(err));
        return err == ESP_OK ? ESP_ERR_NO_MEM : err;
    }

    transfer->device_handle = ctx->dev_hdl;
    transfer->bEndpointAddress = endpoint;
    transfer->num_bytes = (int)out_buf_size;
    transfer->actual_num_bytes = 0;
    transfer->timeout_ms = 0;

    err = stage3_submit_and_wait(transfer, &ctx->cmd_result);
    if (err != ESP_OK) {
        usb_host_transfer_free(transfer);
        return err;
    }

    *actual_len = (size_t)ctx->cmd_result.actual_num_bytes;
    if (*actual_len > out_buf_size) {
        *actual_len = out_buf_size;
    }
    memcpy(out_buf, transfer->data_buffer, *actual_len);

    usb_host_transfer_free(transfer);
    return ESP_OK;
}

static esp_err_t stage3_cmd(stage3_ctx_t *ctx, uint32_t cmd, uint32_t param,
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

    esp_err_t err = stage3_bulk_out(ctx, EP_CMD_OUT, tx, tx_len);
    if (err != ESP_OK) {
        return err;
    }
    return stage3_bulk_in(ctx, EP_CMD_IN, resp, resp_size, resp_len);
}

/* ---------------- 帧处理与显示 ---------------- */

static void stage3_display_frame(const uint16_t *pixels)
{
    uint16_t min_v = 0xFFFF;
    uint16_t max_v = 0;
    uint32_t span;

    for (int i = 0; i < IMG_PIXELS; i++) {
        uint16_t v = pixels[i];
        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;
    }
    if (max_v <= min_v) {
        max_v = (uint16_t)(min_v + 1);
    }
    span = (uint32_t)max_v - min_v;

    for (int i = 0; i < IMG_PIXELS; i++) {
        uint32_t v = ((uint32_t)pixels[i] - min_v) * 255U / span;
        if (v > 255U) v = 255U;
        s_indices[i] = (uint8_t)v;
    }

    LCD_ShowImage256(LCD_IMG_X0, LCD_IMG_Y0, IMG_W, IMG_H,
                     s_palette, s_indices);
}

static void stage3_on_frame(stage3_ctx_t *ctx)
{
    uint32_t dev_frame_id = stage3_read_le32(ctx->frame_buf + 4);

    ctx->frame_count++;

    for (int i = 0; i < IMG_PIXELS; i++) {
        s_raw_frame[i] = (uint16_t)ctx->frame_buf[HDR_LEN + 2 * i]
                       | (uint16_t)(((uint16_t)ctx->frame_buf[HDR_LEN + 2 * i + 1]) << 8);
    }

    if (!ctx->first_frame_shown) {
        ESP_LOGI(TAG, "========================================");
        ESP_LOGI(TAG, "已读取到第一帧图像，正在上屏显示");
        ESP_LOGI(TAG, "设备帧号=%" PRIu32 ", 帧长=%u bytes", dev_frame_id, FRAME_PERIOD);
        ESP_LOGI(TAG, "========================================");
        stage3_display_frame(s_raw_frame);
        ctx->first_frame_shown = true;
    }

    if (ctx->ffc_phase == FFC_CAPTURING) {
        for (int i = 0; i < IMG_PIXELS; i++) {
            s_ffc_sum[i] += s_raw_frame[i];
        }
        ctx->ffc_captured++;

        if (ctx->ffc_captured >= FFC_CAPTURE_FRAMES) {
            xEventGroupSetBits(ctx->events, EV_FFC_OPEN);
        }
    }

    if (ctx->ffc_done) {
        uint16_t rmin = 0xFFFF, rmax = 0;
        uint16_t cmin = 0xFFFF, cmax = 0;
        for (int i = 0; i < IMG_PIXELS; i++) {
            int32_t v = (int32_t)s_raw_frame[i] - (int32_t)s_ffc_ref[i];
            if (v < 0) v = 0;
            if (v > 65535) v = 65535;
            s_corr_frame[i] = (uint16_t)v;
            if (s_raw_frame[i] < rmin) rmin = s_raw_frame[i];
            if (s_raw_frame[i] > rmax) rmax = s_raw_frame[i];
            if (s_corr_frame[i] < cmin) cmin = s_corr_frame[i];
            if (s_corr_frame[i] > cmax) cmax = s_corr_frame[i];
        }
        if ((ctx->frame_count % 60) == 0) {
            ESP_LOGI(TAG, "像素统计: raw=[%u,%u] corr=[%u,%u] ref0=%u",
                     rmin, rmax, cmin, cmax, s_ffc_ref[IMG_PIXELS / 2]);
        }
    }

    /* 持续上屏：与 FFC 是否完成无关，每 DISPLAY_EVERY_N_FRAMES 帧刷新一次。
       首帧已单独立即显示；这里保证后续画面真正动起来。
       注意：阶段 3 显示 raw 原始帧。当前 FFC 减法算法尚不成熟
       （关快门参考偏高，相减会全 0 导致黑屏），故 FFC 暂只采集数据、不参与显示。
       阶段 4 会重新推导 FFC 校正算法后再切换。 */
    if ((ctx->frame_count % DISPLAY_EVERY_N_FRAMES) == 0) {
        stage3_display_frame(s_raw_frame);
    }

    /* 开机自动 FFC：首帧上屏、预热若干帧后触发一次 */
    if (!ctx->ffc_initial_done && ctx->frame_count >= FFC_WARMUP_FRAMES &&
        ctx->ffc_phase == FFC_IDLE && ctx->dev_hdl != NULL) {
        ESP_LOGI(TAG, "开机 FFC：预热 %u 帧后触发", FFC_WARMUP_FRAMES);
        ctx->ffc_initial_done = true;
        xEventGroupSetBits(ctx->events, EV_FFC_CLOSE);
    }

    if (ctx->ffc_done && ctx->ffc_phase == FFC_IDLE) {
        TickType_t now = xTaskGetTickCount();
        if ((now - ctx->last_ffc_tick) >= pdMS_TO_TICKS(FFC_INTERVAL_MS)) {
            xEventGroupSetBits(ctx->events, EV_FFC_CLOSE);
            ctx->last_ffc_tick = now;
        }
    }

    ctx->fps_frames++;
    if (ctx->fps_frames >= 30) {
        TickType_t now = xTaskGetTickCount();
        uint32_t elapsed_ms = (uint32_t)((now - ctx->fps_tick) * portTICK_PERIOD_MS);
        uint32_t fps = elapsed_ms > 0 ? (30000U / elapsed_ms) : 0;
        ESP_LOGI(TAG, "frame=%" PRIu32 " dev_frame=%" PRIu32
                 " period=%u fps≈%" PRIu32,
                 ctx->frame_count, dev_frame_id, FRAME_PERIOD, fps);
        ctx->fps_tick = now;
        ctx->fps_frames = 0;
    }
}

static void stage3_feed_stream(stage3_ctx_t *ctx, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t b = data[i];

        if (!ctx->in_frame) {
            ctx->magic_shift = (ctx->magic_shift << 8) | b;
            if (ctx->magic_shift == 0x1BB1B11BU) {
                ctx->frame_buf[0] = FRAME_MAGIC_B0;
                ctx->frame_buf[1] = FRAME_MAGIC_B1;
                ctx->frame_buf[2] = FRAME_MAGIC_B2;
                ctx->frame_buf[3] = FRAME_MAGIC_B3;
                ctx->frame_len = 4;
                ctx->in_frame = true;
                ctx->magic_shift = 0;
            }
            continue;
        }

        ctx->frame_buf[ctx->frame_len++] = b;

        if (ctx->frame_len >= FRAME_PERIOD) {
            const uint8_t *tail = ctx->frame_buf + HDR_LEN + PAYLOAD_BYTES;
            bool tail_ok = (tail[0] == TAIL_MAGIC_B0 &&
                            tail[1] == TAIL_MAGIC_B1 &&
                            tail[2] == TAIL_MAGIC_B2 &&
                            tail[3] == TAIL_MAGIC_B3);

            if (tail_ok) {
                stage3_on_frame(ctx);
            } else {
                static uint32_t bad_frames = 0;
                bad_frames++;
                if (bad_frames <= 5 || (bad_frames % 100) == 0) {
                    ESP_LOGW(TAG, "丢弃一帧：帧尾 magic 不匹配 (0x%02X %02X %02X %02X)，累计 %" PRIu32,
                             tail[0], tail[1], tail[2], tail[3], bad_frames);
                }
            }

            ctx->in_frame = false;
            ctx->frame_len = 0;
            ctx->magic_shift = 0;
        }
    }
}

/* ---------------- 图像流任务 ---------------- */

static void stage3_stream_task(void *arg)
{
    stage3_ctx_t *ctx = (stage3_ctx_t *)arg;
    usb_transfer_t *transfer = NULL;
    esp_err_t err;

    err = usb_host_transfer_alloc(STREAM_CHUNK, 0, &transfer);
    if (err != ESP_OK || transfer == NULL) {
        ESP_LOGE(TAG, "分配 EP 0x81 transfer 失败: %s", esp_err_to_name(err));
        return;
    }

    transfer->device_handle = ctx->dev_hdl;
    transfer->bEndpointAddress = EP_IMG_IN;
    transfer->num_bytes = STREAM_CHUNK;
    transfer->actual_num_bytes = 0;
    transfer->timeout_ms = 0;

    ctx->stream_result.sem = ctx->stream_done;
    ESP_LOGI(TAG, "EP 0x81 持续排空任务已启动");

    while (!ctx->stream_stop) {
        transfer->num_bytes = STREAM_CHUNK;
        transfer->actual_num_bytes = 0;

        err = stage3_submit_and_wait(transfer, &ctx->stream_result);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "EP 0x81 传输失败，停止取流: %s", esp_err_to_name(err));
            break;
        }

        if (ctx->stream_result.actual_num_bytes > 0) {
            stage3_feed_stream(ctx, transfer->data_buffer,
                               (size_t)ctx->stream_result.actual_num_bytes);
        }
    }

    usb_host_transfer_free(transfer);
    ctx->stream_stop = true;
}

/* ---------------- USB Host 事件与命令任务 ---------------- */

static void stage3_host_lib_task(void *arg)
{
    uint32_t event_flags = 0;

    (void)arg;
    while (1) {
        esp_err_t err = usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "usb_host_lib_handle_events: %s", esp_err_to_name(err));
        }
    }
}

static void stage3_client_event_cb(const usb_host_client_event_msg_t *event_msg, void *arg)
{
    stage3_ctx_t *ctx = (stage3_ctx_t *)arg;

    switch (event_msg->event) {
    case USB_HOST_CLIENT_EVENT_NEW_DEV:
        ctx->pending_addr = event_msg->new_dev.address;
        ESP_LOGI(TAG, "发现新 USB 设备，地址 = %u", ctx->pending_addr);
        xEventGroupSetBits(ctx->events, EV_NEW_DEV);
        break;

    case USB_HOST_CLIENT_EVENT_DEV_GONE:
        ESP_LOGW(TAG, "设备断开");
        if (ctx->dev_hdl == event_msg->dev_gone.dev_hdl) {
            xEventGroupSetBits(ctx->events, EV_DEV_GONE);
        }
        break;

    default:
        break;
    }
}

static void stage3_client_events_task(void *arg)
{
    (void)arg;

    while (1) {
        esp_err_t err = usb_host_client_handle_events(s_ctx.client_hdl, portMAX_DELAY);
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "usb_host_client_handle_events: %s", esp_err_to_name(err));
        }
    }
}

/* ---------------- 设备探测与流启动 ---------------- */

static bool stage3_endpoints_exist(const usb_config_desc_t *config_desc)
{
    int offset = 0;
    const usb_ep_desc_t *ep;

    ep = usb_parse_endpoint_descriptor_by_address(config_desc, 0, 0,
                                                  EP_CMD_OUT, &offset);
    if (ep == NULL) {
        ESP_LOGE(TAG, "配置描述符里找不到 EP 0x%02X", EP_CMD_OUT);
        return false;
    }

    offset = 0;
    ep = usb_parse_endpoint_descriptor_by_address(config_desc, 0, 0,
                                                  EP_CMD_IN, &offset);
    if (ep == NULL) {
        ESP_LOGE(TAG, "配置描述符里找不到 EP 0x%02X", EP_CMD_IN);
        return false;
    }

    offset = 0;
    ep = usb_parse_endpoint_descriptor_by_address(config_desc, 0, 0,
                                                  EP_IMG_IN, &offset);
    if (ep == NULL) {
        ESP_LOGE(TAG, "配置描述符里找不到 EP 0x%02X", EP_IMG_IN);
        return false;
    }

    return true;
}

static void stage3_close_device(stage3_ctx_t *ctx, usb_device_handle_t *dev_hdl,
                                bool claimed)
{
    ctx->stream_stop = true;

    if (claimed && *dev_hdl != NULL) {
        usb_host_interface_release(ctx->client_hdl, *dev_hdl, 0);
    }
    if (*dev_hdl != NULL) {
        usb_host_device_close(ctx->client_hdl, *dev_hdl);
        *dev_hdl = NULL;
    }
    ctx->dev_hdl = NULL;
}

static void stage3_probe_device(stage3_ctx_t *ctx, uint8_t dev_addr)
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
        ESP_LOGE(TAG, "打开设备失败: %s", esp_err_to_name(err));
        return;
    }

    err = usb_host_get_device_descriptor(dev_hdl, &dev_desc);
    if (err != ESP_OK || dev_desc == NULL) {
        stage3_close_device(ctx, &dev_hdl, false);
        return;
    }

    ESP_LOGI(TAG, "USB 设备: VID=0x%04X PID=0x%04X class=0x%02X/0x%02X/0x%02X",
             dev_desc->idVendor, dev_desc->idProduct,
             dev_desc->bDeviceClass, dev_desc->bDeviceSubClass,
             dev_desc->bDeviceProtocol);

    if (!stage3_is_mag160(dev_desc)) {
        ESP_LOGW(TAG, "不是 MAG160Core，忽略");
        stage3_close_device(ctx, &dev_hdl, false);
        return;
    }

    ESP_LOGI(TAG, "MAG160Core 匹配成功");

    if (usb_host_device_info(dev_hdl, &dev_info) == ESP_OK) {
        ESP_LOGI(TAG, "USB speed=%s", stage3_speed_name(dev_info.speed));
    }

    err = usb_host_get_active_config_descriptor(dev_hdl, &config_desc);
    if (err != ESP_OK || config_desc == NULL) {
        stage3_close_device(ctx, &dev_hdl, false);
        return;
    }

    if (!stage3_endpoints_exist(config_desc)) {
        stage3_close_device(ctx, &dev_hdl, false);
        return;
    }

    err = usb_host_interface_claim(ctx->client_hdl, dev_hdl, 0, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "claim interface 0 失败: %s", esp_err_to_name(err));
        stage3_close_device(ctx, &dev_hdl, false);
        return;
    }
    claimed = true;
    ctx->dev_hdl = dev_hdl;

    /* 先停掉可能存在的旧流 */
    memset(resp, 0, sizeof(resp));
    resp_len = 0;
    err = stage3_cmd(ctx, CMD_STOP_XFER, 0, true, resp, sizeof(resp), &resp_len);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "StopTransferImg 失败: %s", esp_err_to_name(err));
    }

    /* 读参数，确认 160×120 */
    bool got_param = false;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t fps = 0;

    for (int attempt = 1; attempt <= PARAM1_RETRY_TIMES; attempt++) {
        memset(resp, 0, sizeof(resp));
        resp_len = 0;
        err = stage3_cmd(ctx, CMD_GET_PARAM1, 0, false,
                         resp, sizeof(resp), &resp_len);
        if (err == ESP_OK && resp_len >= 32 &&
            stage3_read_le32(resp) == ACK_GET_PARAM1) {
            width = stage3_read_le32(resp + 20);
            height = stage3_read_le32(resp + 24);
            fps = stage3_read_le32(resp + 28);
            got_param = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(PARAM1_RETRY_DELAY_MS));
    }

    if (!got_param || width != IMG_W || height != IMG_H) {
        ESP_LOGE(TAG, "GetParameter1 失败或分辨率不是 160×120: W=%" PRIu32
                 " H=%" PRIu32, width, height);
        stage3_close_device(ctx, &dev_hdl, claimed);
        return;
    }

    ESP_LOGI(TAG, "摄像头参数: W=%" PRIu32 " H=%" PRIu32 " fps=%" PRIu32,
             width, height, fps);

    /* 初始化屏幕，先清成黑色，后面只在 160×120 区域刷新 */
    ili9341_init();
    ili9341_fill_screen(0x0000);
    ESP_LOGI(TAG, "ILI9341 已清屏，等待第一帧上屏");

    /* 必须先启动 EP 0x81 排空任务，再发 StartTransferImg */
    ctx->stream_stop = false;
    ctx->frame_count = 0;
    ctx->fps_tick = xTaskGetTickCount();
    ctx->fps_frames = 0;
    ctx->ffc_phase = FFC_IDLE;
    ctx->ffc_captured = 0;
    ctx->ffc_done = false;
    ctx->ffc_initial_done = false;
    ctx->first_frame_shown = false;
    ctx->last_ffc_tick = xTaskGetTickCount();
    ctx->in_frame = false;
    ctx->frame_len = 0;
    ctx->magic_shift = 0;

    xTaskCreate(stage3_stream_task, "img_stream", 6144, ctx, 5, NULL);
    vTaskDelay(pdMS_TO_TICKS(20));

    memset(resp, 0, sizeof(resp));
    resp_len = 0;
    err = stage3_cmd(ctx, CMD_START_XFER, 0, true, resp, sizeof(resp), &resp_len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "StartTransferImg 失败: %s", esp_err_to_name(err));
        stage3_close_device(ctx, &dev_hdl, claimed);
        return;
    }

    ESP_LOGI(TAG, "图像流已启动，等待第一帧...");
}

/* ---------------- 主客户端任务 ---------------- */

static void stage3_client_task(void *arg)
{
    (void)arg;

    memset(&s_ctx, 0, sizeof(s_ctx));
    memset(s_ffc_sum, 0, sizeof(s_ffc_sum));

    s_ctx.events = xEventGroupCreate();
    s_ctx.cmd_done = xSemaphoreCreateBinary();
    s_ctx.stream_done = xSemaphoreCreateBinary();
    if (s_ctx.events == NULL || s_ctx.cmd_done == NULL || s_ctx.stream_done == NULL) {
        ESP_LOGE(TAG, "创建同步对象失败");
        vTaskDelete(NULL);
        return;
    }

    s_ctx.cmd_result.sem = s_ctx.cmd_done;

    stage3_init_palette();

    usb_host_config_t host_config;
    memset(&host_config, 0, sizeof(host_config));
    host_config.skip_phy_setup = false;
    host_config.root_port_unpowered = false;
    host_config.intr_flags = ESP_INTR_FLAG_LOWMED;
    host_config.peripheral_map = 0;

    esp_err_t err = usb_host_install(&host_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install 失败: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    xTaskCreate(stage3_host_lib_task, "usb_host_daemon", 4096, NULL, 5, NULL);

    usb_host_client_config_t client_config;
    memset(&client_config, 0, sizeof(client_config));
    client_config.is_synchronous = false;
    client_config.max_num_event_msg = 8;
    client_config.async.client_event_callback = stage3_client_event_cb;
    client_config.async.callback_arg = &s_ctx;

    err = usb_host_client_register(&client_config, &s_ctx.client_hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_client_register 失败: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    xTaskCreate(stage3_client_events_task, "usb_client_events", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "USB Host 已就绪，等待摄像头接入 Type-A 口...");

    while (1) {
        EventBits_t bits = xEventGroupWaitBits(
            s_ctx.events,
            EV_NEW_DEV | EV_DEV_GONE | EV_FFC_CLOSE | EV_FFC_OPEN,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY);

        if (bits & EV_DEV_GONE) {
            ESP_LOGW(TAG, "摄像头断开，停止取流");
            usb_device_handle_t dead_hdl = s_ctx.dev_hdl;
            if (dead_hdl != NULL) {
                usb_host_interface_release(s_ctx.client_hdl, dead_hdl, 0);
                usb_host_device_close(s_ctx.client_hdl, dead_hdl);
            }
            s_ctx.dev_hdl = NULL;
            s_ctx.stream_stop = true;
        }

        if (bits & EV_NEW_DEV) {
            stage3_probe_device(&s_ctx, s_ctx.pending_addr);
        }

        if ((bits & EV_FFC_CLOSE) && s_ctx.dev_hdl != NULL &&
            s_ctx.ffc_phase == FFC_IDLE) {
            uint8_t resp[PARAM1_RESPONSE_BYTES];
            size_t resp_len = 0;

            ESP_LOGI(TAG, "FFC：关闭快门，采集中...");
            err = stage3_cmd(&s_ctx, CMD_SET_SHUTTER, 0, false,
                             resp, sizeof(resp), &resp_len);
            if (err == ESP_OK) {
                memset(s_ffc_sum, 0, sizeof(s_ffc_sum));
                s_ctx.ffc_captured = 0;
                s_ctx.ffc_phase = FFC_CAPTURING;
            } else {
                ESP_LOGE(TAG, "FFC 关快门失败: %s", esp_err_to_name(err));
            }
        }

        if ((bits & EV_FFC_OPEN) && s_ctx.dev_hdl != NULL &&
            s_ctx.ffc_phase == FFC_CAPTURING) {
            uint8_t resp[PARAM1_RESPONSE_BYTES];
            size_t resp_len = 0;

            ESP_LOGI(TAG, "FFC：打开快门...");
            err = stage3_cmd(&s_ctx, CMD_SET_SHUTTER, 1, false,
                             resp, sizeof(resp), &resp_len);
            if (err == ESP_OK) {
                for (int i = 0; i < IMG_PIXELS; i++) {
                    s_ffc_ref[i] = (uint16_t)(s_ffc_sum[i] / FFC_CAPTURE_FRAMES);
                }
                s_ctx.ffc_phase = FFC_IDLE;
                s_ctx.ffc_done = true;
                s_ctx.last_ffc_tick = xTaskGetTickCount();
                ESP_LOGI(TAG, "FFC 完成，开始显示校正后画面");
            } else {
                ESP_LOGE(TAG, "FFC 开快门失败: %s", esp_err_to_name(err));
                s_ctx.ffc_phase = FFC_IDLE;
            }
        }
    }
}

void stage3_run(void)
{
    ESP_LOGI(TAG, "创建阶段 3 客户端任务");
    BaseType_t ok = xTaskCreate(stage3_client_task, "stage3_client", 8192,
                                NULL, 5, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建 stage3_client 任务失败");
    }
}
