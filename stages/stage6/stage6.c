/* ============================================================================
 * 阶段 6：最高温 / 最低温实时显示（十字标记 + 彩色数字，0.1℃）
 *
 * ⚠️ 绝对温度读数仍有误差，请勿用于计量场合。
 *    2026-12-08 实测：室温端约 20℃ 可信，40℃ 水却只显示 32℃——斜率被压缩。
 *    目前用两点标定（18.5℃→20.0℃、30.5℃→40.0℃，斜率 5/3）修正，
 *    只在 20~40℃ 区间有依据；超出这个区间仍是外推，不可当计量值。
 *    根因：原厂每机标定系数 a、b 需要解 mag_cali.bin 的外部解析器，
 *      离线拿不到真实值，靠 PC 端 raw*0.42 的经验系数拉回可用区间。
 *    详见项目根目录 README.md 的「测温方案详解」和「温度校准」两节。
 *
 * 本阶段目标：
 *   1. 包含取流 / FFC / 百分位拉伸 / 调色板 / 方向切换全部能力；
 *   2. 每帧找出画面里最热和最冷的像素位置，在该处画十字标记；
 *   3. 标记旁显示该点温度，精确到 0.1℃，数字跟着极值点移动；
 *   4. 温度叠加了探测器温度（FPA）补偿，并预留 NVS 校准偏移。
 *
 * 测温链路（与 PC 端 MagViewerPC.py 一致，详见 README.md「测温方案详解」）：
 *   raw  → 查二维表 T(raw, fpa)  → 0.01℃  →  +校准偏移  → 0.1℃ 显示
 *   表由原厂 libcoresdk.so（Unicorn 执行 ARM64）离线扫描生成，见 temp_lut.h
 *
 * 布局（1.5 倍放大）：
 *   横屏（0°/180°） 源 160×120 → 240×180 @ (0,70)
 *   竖屏（90°/270°）源 120×160 → 180×240 @ (30,40)
 *
 * 并发约定：按键任务只改标志位，SPI 全部由 img_stream 任务独占操作。
 * ========================================================================== */

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "nvs.h"
#include "nvs_flash.h"

#include "driver/gpio.h"

#include "usb/usb_host.h"
#include "usb/usb_helpers.h"

#include "ili9341.h"
#include "stage6.h"
#include "temp_lut.h"
#include "temp_glyphs.h"
#include "msg_glyphs.h"

static const char *TAG = "STAGE6";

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

/* 显示布局（1.5 倍放大，保持 4:3）
 *   源图 160×120 → 放大到 240×180，x 满宽、y 居中，起点 (0, 70)
 *   旋转 90° 后源图变 120×160，同样 1.5 倍放大到 180×240，起点 (30, 40)
 *
 * 显示方向共 4 态循环（占满 0°/90°/180°/270° 四个正交方向）：
 *   mode 0  原样      源 160×120 → 240×180 @ (0,70)   横屏
 *   mode 1  顺时针 90° 源 120×160 → 180×240 @ (30,40)  竖屏
 *   mode 2  旋转 180°  源 160×120 → 240×180 @ (0,70)   横屏
 *   mode 3  逆时针 90° 源 120×160 → 180×240 @ (30,40)  竖屏
 * 当前 mode 存 NVS，断电重启后恢复。 */
#define DISP_W                  240
#define DISP_H                  180
#define LCD_IMG_X0              ((LCD_WIDTH - DISP_W) / 2)     /* = 0 */
#define LCD_IMG_Y0              ((LCD_HEIGHT - DISP_H) / 2)    /* = 70 */

/* 旋转 90°/270° 后的显示尺寸：源 120×160 × 1.5 = 180×240 */
#define DISP_ROT_W              180
#define DISP_ROT_H              240
#define LCD_ROT_X0              ((LCD_WIDTH - DISP_ROT_W) / 2)  /* = 30 */
#define LCD_ROT_Y0              ((LCD_HEIGHT - DISP_ROT_H) / 2) /* = 40 */

#define DISPLAY_EVERY_N_FRAMES  3

/* 24px 模式文字的字模尺寸；空白区高度由图像起始 Y 决定（横屏 70，竖屏 40） */
#define GLYPH_W                 24
#define GLYPH_H                 24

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
} stage6_xfer_result_t;

typedef struct {
    usb_host_client_handle_t client_hdl;
    usb_device_handle_t dev_hdl;
    uint8_t pending_addr;

    EventGroupHandle_t events;

    SemaphoreHandle_t cmd_done;
    stage6_xfer_result_t cmd_result;

    SemaphoreHandle_t stream_done;
    stage6_xfer_result_t stream_result;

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
} stage6_ctx_t;

static stage6_ctx_t s_ctx;

static uint16_t s_raw_frame[IMG_PIXELS];
static uint16_t s_corr_frame[IMG_PIXELS];
static uint32_t s_ffc_sum[IMG_PIXELS];
static uint16_t s_ffc_ref[IMG_PIXELS];   /* 关快门参考帧（每像素固定偏差） */
static uint32_t s_ffc_ref_mean;          /* 参考帧均值，FFC 减法后要加回，保持量级 */
static uint8_t s_indices[IMG_PIXELS];
static uint8_t s_view_indices[IMG_PIXELS];  /* 按当前显示方向变换后的索引图 */
static uint16_t s_palette[256];

/* ============================================================================
 * ★★★ 温度校准（总帅手动调整区）★★★
 * ============================================================================
 *
 * 读数不准时改这里就够了，不用动别的地方。改完重新编译烧录即生效。
 *
 * ── 先搞清楚「不准」是哪一种 ────────────────────────────────────────────
 *   先用不动手：开机看串口那行 "极值 max raw=XXXXX → XX.X℃"，raw 是探测器
 *   原始计数，温度是由它查表算出来的。手靠近镜头时 raw 变、温度跟着变，说明
 *   链路是通的，只是「raw → ℃」这一段需要修正——这种情况用下面的两点标定。
 *
 *   如果手靠近时 raw 几乎不变、温度也不变，那不是标定问题，是取流或 FFC 的问题，
 *   改这里的数字没用，得回头查硬件。
 *
 * ── 方案 A：两点标定（推荐，能同时修好「偏移」和「斜率」）────────────────
 *   个位十位都不对，说明不光偏了，斜率也不对，必须用两点。
 *
 *   步骤：
 *     1. 保持 TEMP_CAL_ENABLE = 0，编译烧录，记住屏上读数是「没校准的原始值」。
 *     2. 找一个温度已知的目标放镜头前。最容易搞的两个：
 *          · 冰水混合物  =  0.0℃  （最准的免费基准）
 *          · 体温计测过的手心/温水，比如 36.5℃
 *        等数字稳定 3 秒再读。
 *     3. 记下屏上显示多少 → 填 _DISP；记下真实多少 → 填 _REAL。
 *     4. 换第二个温度差得远的目标，重复 2~3。两点温差最好 ≥ 10℃。
 *     5. 把 TEMP_CAL_ENABLE 改成 1，重新烧录。读数就按你给的两点重新映射了。
 *
 *   单位统一是「0.1℃」：屏上显示 23.5 就填 235，显示 -3.2 就填 -32。
 *   填反了不会烧坏东西，只是读数会跑偏，改回来重烧就行。
 *
 * ── 方案 B：只调偏移（只想整体平移几度时用）────────────────────────────
 *   不动 TEMP_CAL_ENABLE，只改 TEMP_CAL_OFF。单位 0.1℃，想整体加 2℃ 就填 20。
 *
 * ── 两个都不灵怎么办 ────────────────────────────────────────────────────
 *   两点标定后如果「低温准了高温不准」或反过来，说明真实曲线是弯的（非线性），
 *   线性修不了。那要重扫温度表：改 tools/gen_temp_lut.py 后重跑，
 *   具体步骤见 README.md「测温方案详解」末段。别在这几个宏上硬凑。
 * ========================================================================== */

/* 0 = 不启用两点标定，显示原厂库算出的原始值；1 = 启用 */
#define TEMP_CAL_ENABLE     1

/* 第 1 个标定点：_DISP 是「两点标定生效前、未叠加 TEMP_CAL_OFF」的原始读数，
 * _REAL 是真实温度（单位 0.1℃）。
 *
 * 2026-12-08 总帅实测：
 *   房间墙面：旧固件屏显 20.0℃ = 原始 18.5℃（旧偏移 +1.5），真实约 20.0℃
 *   40℃ 水面：旧固件屏显 32.0℃ = 原始 30.5℃，真实 40.0℃
 * 室温端本来就是准的，高温端偏低 8℃，所以用两点标定把斜率拉起来（5/3），
 * 而不是整体加 +8℃——那样会把室温从 20℃ 推到 28℃。 */
#define TEMP_CAL_P1_DISP    185
#define TEMP_CAL_P1_REAL    200

/* 第 2 个标定点：40℃ 水面 */
#define TEMP_CAL_P2_DISP    305
#define TEMP_CAL_P2_REAL    400

/* 单点偏移，单位 0.1℃。两点标定启用时也会再叠加这个值；两点标定已经把
 * 20℃ / 40℃ 两端对齐，这里必须留 0，否则会把两端整体推走。
 *
 * 历史教训（别再重复）：
 *   - 曾经填过 -25（-2.5℃），依据是"读数偏高 2~3℃"。那个判断是错的——
 *     高出来的部分是**边缘伪影**造成的（最高温标记钉在 (6,6)/(6,112)，读的是探测器
 *     边缘异常区，不是真实目标）。把 MARGIN 从 6 改到 14 排除伪影后，真实读数是偏低。
 *   - 2026-12-02 填过 +15，依据是当时 40℃ 水显示 38.5℃。但 2026-12-08 同样测 40℃ 水
 *     屏显只有 32.0℃，而室温端仍准——这是斜率问题，不再是固定偏移能修的。
 *   - 所以：读数偏了多少，必须在**标记正确落在目标上**且确认室温端后，才决定改偏移还是改斜率。 */
#define TEMP_CAL_OFF        0

/* 标定辅助：1 = 串口每约 3 秒打一条极值温度（方便一边测冰水一边看读数稳没稳）；
 * 0 = 恢复成每约 30 秒一条。
 *
 * 注意：它是编译期常量，改完要重新烧录。标定结束后记得改回 0，否则日志刷屏。 */
#define TEMP_CAL_LOG_FAST   1

/* ---------------- 测温状态 ---------------- */

/* 探测器（FPA）温度原始值，取自帧尾 +8。测温曲线依赖它：每 +1000 counts，
 * 同一 raw 算出的温度低约 0.89℃，所以必须逐帧更新。 */
static volatile uint32_t s_fpa_raw = 27000;

/* 校准偏移，单位 0.1℃。默认 0，可用 NVS 键 temp_off 覆盖（见手册 6.4）。 */
static volatile int32_t s_temp_off_tenths;

/* FFC 是否已完成过。开机头 1~2 秒快门还没采参考帧，此时画面里成片的边缘非均匀区
 * 会把极值拽到角落（实测左上角读出 raw=20900 ≈ -3℃，右下 42000 ≈ 48℃），
 * 和真实场景（20~25℃）差得离谱。所以校正完成前不显示温度标记，免得误导。 */
static volatile bool s_temp_ready;

/* 最近一次算出的极值，供日志和显示共用 */
typedef struct {
    int      x, y;          /* 帧坐标 0..159 / 0..119 */
    int32_t  mc;            /* 温度，0.01℃ */
    uint16_t raw;           /* 该点 3×3 均值后的 raw */
    bool     valid;
} temp_point_t;

static temp_point_t s_pt_max;
static temp_point_t s_pt_min;

/* 两点标定算出来的线性映射：t_cal = P1_REAL + (t - P1_DISP) * num / den
 * 编译期就把常量算好（除 gcd 防溢出），运行期只剩一次乘法和一次除法。 */
static bool    s_cal_on;
static int32_t s_cal_num;
static int32_t s_cal_den;

#if TEMP_CAL_ENABLE
/* 只有启用两点标定时才用到，放在 #if 里避免「定义了没使用」的编译警告 */
static int32_t stage6_gcd(int32_t a, int32_t b)
{
    if (a < 0) a = -a;
    if (b < 0) b = -b;
    while (b) {
        int32_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}
#endif

static void stage6_cal_init(void)
{
    s_cal_on = false;
    s_cal_num = 1;
    s_cal_den = 1;

#if TEMP_CAL_ENABLE
    {
        int32_t dd = (int32_t)TEMP_CAL_P2_DISP - (int32_t)TEMP_CAL_P1_DISP;
        int32_t dr = (int32_t)TEMP_CAL_P2_REAL - (int32_t)TEMP_CAL_P1_REAL;

        /* 两个标定点在屏上必须真的差得开，否则斜率会被读数抖动放大成天文数字。
         * 门槛定 8.0℃（80 个 0.1℃ 单位）——这是噪声水平的几十倍，够安全。 */
        if (dd >= 80 || dd <= -80) {
            int32_t g = stage6_gcd(dr, dd);

            if (g > 1) {
                dr /= g;
                dd /= g;
            }
            s_cal_num = dr;
            s_cal_den = dd;
            s_cal_on  = true;

            ESP_LOGI(TAG, "两点标定已启用：屏上 %+.1f℃ → 实际 %+.1f℃，"
                     "屏上 %+.1f℃ → 实际 %+.1f℃（斜率 %+.4f）",
                     TEMP_CAL_P1_DISP / 10.0, TEMP_CAL_P1_REAL / 10.0,
                     TEMP_CAL_P2_DISP / 10.0, TEMP_CAL_P2_REAL / 10.0,
                     (double)dr / (double)dd);
        } else {
            ESP_LOGW(TAG, "两点标定被忽略：两个标定点在屏上只差 %.1f℃，"
                     "至少要差 8.0℃ 才有意义",
                     (double)dd / 10.0);
        }
    }
#endif
}

/* ---------------- 温度换算 ---------------- */

/* 双线性查表：T(raw, fpa)，返回 0.01℃。
 *
 * 表是 121(raw) × 25(fpa) 的网格，由原厂 libcoresdk.so 离线扫描得到（temp_lut.h）。
 * 两个方向都做了边界 clamp，超范围时取端点值而不是外推——外推会把误差放大成
 * 几百度的荒谬读数（用旧的线性标定参数试过，raw 16000 会算出 2218℃）。
 *
 * 溢出校核：表值最大约 5330（53.30℃），×100(raw 权重) ×500(fpa 权重) ≈ 2.7e8，
 * 远小于 int32 上限 2.1e9，安全。 */
static int32_t stage6_temp_mc(uint16_t raw, uint32_t fpa)
{
    int32_t rx, fx;
    int32_t ri, rf, fi, ff;
    int32_t a, b, c, d, top, bot, num;
    const int32_t den = TEMP_RAW_STEP * TEMP_FPA_STEP;

    /* raw 方向 */
    rx = (int32_t)raw - TEMP_RAW_MIN;
    if (rx < 0) {
        rx = 0;
    }
    if (rx > (TEMP_RAW_N - 1) * TEMP_RAW_STEP) {
        rx = (TEMP_RAW_N - 1) * TEMP_RAW_STEP;
    }
    ri = rx / TEMP_RAW_STEP;
    rf = rx % TEMP_RAW_STEP;
    if (ri >= TEMP_RAW_N - 1) {
        ri = TEMP_RAW_N - 2;
        rf = TEMP_RAW_STEP;
    }

    /* fpa 方向 */
    fx = (int32_t)fpa - TEMP_FPA_MIN;
    if (fx < 0) {
        fx = 0;
    }
    if (fx > (TEMP_FPA_N - 1) * TEMP_FPA_STEP) {
        fx = (TEMP_FPA_N - 1) * TEMP_FPA_STEP;
    }
    fi = fx / TEMP_FPA_STEP;
    ff = fx % TEMP_FPA_STEP;
    if (fi >= TEMP_FPA_N - 1) {
        fi = TEMP_FPA_N - 2;
        ff = TEMP_FPA_STEP;
    }

    a = s_temp_lut[fi][ri];
    b = s_temp_lut[fi][ri + 1];
    c = s_temp_lut[fi + 1][ri];
    d = s_temp_lut[fi + 1][ri + 1];

    top = a * (TEMP_RAW_STEP - rf) + b * rf;
    bot = c * (TEMP_RAW_STEP - rf) + d * rf;
    num = top * (TEMP_FPA_STEP - ff) + bot * ff;

    return (num >= 0) ? ((num + den / 2) / den) : -((-num + den / 2) / den);
}

/* 0.01℃ → 0.1℃（四舍五入，负值向绝对值大的方向取整），再套校准 */
static int32_t stage6_temp_tenths(int32_t mc)
{
    int32_t t = (mc >= 0) ? ((mc + 5) / 10) : -((-mc + 5) / 10);

    /* 两点标定：把「屏上读数」重映射到「真实温度」。
     * t_cal = P1_REAL + (t - P1_DISP) * (P2_REAL-P1_REAL) / (P2_DISP-P1_DISP) */
    if (s_cal_on) {
        int32_t num = (t - (int32_t)TEMP_CAL_P1_DISP) * s_cal_num;
        int32_t den = s_cal_den;

        /* 分母永远是正数，负斜率时把符号挪到分子，省得到处判方向 */
        if (den < 0) {
            den = -den;
            num = -num;
        }
        t = (int32_t)TEMP_CAL_P1_REAL
          + ((num >= 0) ? ((num + den / 2) / den) : -((-num + den / 2) / den));
    }

    return t + TEMP_CAL_OFF + s_temp_off_tenths;
}

/* 找全帧最热/最冷点。
 *
 * 为什么用 3×3 块和而不是单像素极值：raw 里含坏点（个别像素 0 或 65535 附近），
 * 单点极值会被坏点劫持，标记跑到一个根本不热的位置上。块和等于把 9 个像素平均，
 * 坏点最多贡献 1/9 的权重，位置稳定得多；同时温度也用这 9 个点的均值去查表，
 * 读数不会因为一个坏点跳几十度。
 *
 * 温度对 raw 单调递增（temp_lut 已核对），所以 raw 的极值点就是温度的极值点，
 * 不需要整帧换算温度——只需对这两个点各查一次表，开销可忽略。 */
static void stage6_find_extremes(const uint16_t *img, uint32_t fpa)
{
    uint32_t best_max = 0;
    uint32_t best_min = 0xFFFFFFFFu;
    int maxx = IMG_W / 2, maxy = IMG_H / 2;
    int minx = IMG_W / 2, miny = IMG_H / 2;

    /* 为什么要裁边：实测画面四角存在成片的非均匀区，
     * 开机时左上角 (4,4) 会稳定读出 raw=13398（约 -3℃）、右下 (156,116) 读出 42575（约 48℃），
     * 而真实场景只有 raw 29000~30300（20~25℃）。这些是探测器边缘的无效区，
     * 不裁的话标记会永远钉在角落上，读数毫无意义。
     *
     * ⚠️ 2026-12-02 从 6 改成 14：总帅反馈「手心显示 25.4℃」，而手心实际 33~35℃。
     *    查串口日志发现 max 位置一直在 (6,112) 和 (6,6) 之间跳——那正好是 MARGIN=6
     *    裁完后的第一条线。说明边缘伪影比 6 圈更深，伪影 raw 压过了真实的热源，
     *    标记指着边缘而不是手心。加大到 14 圈把这段异常区让出去。
     *
     * 为什么同时做孤立坏点过滤：块均值能压住单个坏点，但如果周围 8 个邻居也偏低就是成片区，
     * 均值照样被拉走。这里再比一次"中心 vs 3×3 均值"，差距超过 DIFF_LIMIT 直接跳过。 */
    const int MARGIN = 14;
    const int DIFF_LIMIT = 600;

    /* x/y 步长取 2：采样点从 19200 降到约 4300，CPU 开销降四倍，位置误差 2 个源像素
     * （显示上是 3 个屏幕像素，肉眼看不出来）。这个函数每次刷新都跑，是帧率的主要瓶颈。 */
    for (int y = MARGIN; y < IMG_H - MARGIN; y += 2) {
        const uint16_t *r0 = img + (uint32_t)(y - 1) * IMG_W;
        const uint16_t *r1 = img + (uint32_t)y * IMG_W;
        const uint16_t *r2 = img + (uint32_t)(y + 1) * IMG_W;
        for (int x = MARGIN; x < IMG_W - MARGIN; x += 2) {
            uint32_t s = (uint32_t)r0[x - 1] + r0[x] + r0[x + 1]
                       + (uint32_t)r1[x - 1] + r1[x] + r1[x + 1]
                       + (uint32_t)r2[x - 1] + r2[x] + r2[x + 1];
            uint32_t avg = s / 9u;
            int32_t dif = (int32_t)r1[x] - (int32_t)avg;

            if (dif < 0) {
                dif = -dif;
            }
            if (dif > DIFF_LIMIT) {
                continue;          /* 孤立坏点/尖峰，不参与极值 */
            }

            if (s > best_max) {
                best_max = s;
                maxx = x;
                maxy = y;
            }
            if (s < best_min) {
                best_min = s;
                minx = x;
                miny = y;
            }
        }
    }

    s_pt_max.x = maxx;
    s_pt_max.y = maxy;
    s_pt_max.raw = (uint16_t)(best_max / 9u);
    s_pt_max.mc = stage6_temp_mc(s_pt_max.raw, fpa);
    s_pt_max.valid = true;

    s_pt_min.x = minx;
    s_pt_min.y = miny;
    s_pt_min.raw = (uint16_t)(best_min / 9u);
    s_pt_min.mc = stage6_temp_mc(s_pt_min.raw, fpa);
    s_pt_min.valid = true;
}

/* 把 0.1℃ 整数格式化成 "23.5" / "-3.2" / "0.0"，不含单位。
 * 返回写入的字符数。 */
static int stage6_fmt_temp(char *buf, int32_t tenths)
{
    int n = 0;
    uint32_t a;
    uint32_t ip, fp;

    if (tenths < 0) {
        buf[n++] = '-';
        a = (uint32_t)(-tenths);
    } else {
        a = (uint32_t)tenths;
    }
    ip = a / 10u;
    fp = a % 10u;

    /* 整数部分：最多 3 位（表范围 -7.4~53.3℃，留余量） */
    if (ip >= 100u) {
        buf[n++] = (char)('0' + (ip / 100u) % 10u);
    }
    if (ip >= 10u) {
        buf[n++] = (char)('0' + (ip / 10u) % 10u);
    }
    buf[n++] = (char)('0' + ip % 10u);
    buf[n++] = '.';
    buf[n++] = (char)('0' + fp);
    buf[n] = '\0';
    return n;
}

/* ---------------- 小工具 ---------------- */

static const char *stage6_speed_name(usb_speed_t speed)
{
    switch (speed) {
    case USB_SPEED_LOW:  return "LOW";
    case USB_SPEED_FULL: return "FULL";
    case USB_SPEED_HIGH: return "HIGH";
    default:             return "UNKNOWN";
    }
}

static const char *stage6_xfer_status_name(usb_transfer_status_t status)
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

static uint32_t stage6_read_le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static bool stage6_is_mag160(const usb_device_desc_t *desc)
{
    return desc->idVendor == MAG160_VID &&
           (desc->idProduct == MAG160_PID_1 || desc->idProduct == MAG160_PID_2);
}

/* 铁红（ironbow）256 级 RGB565 调色板
 * 由 PC 端 viewer.py make_lut('ironbow') 的 6 个锚点线性插值生成：
 *   (0,0,0) (40,0,90) (160,30,90) (230,90,30) (255,180,30) (255,255,220)
 * 与官方 PC 端「铁红」显示一致。 */
static const uint16_t s_ironbow_lut[256] = {
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0001, 0x0001,
    0x0001, 0x0001, 0x0001, 0x0002, 0x0802, 0x0802, 0x0802, 0x0802,
    0x0802, 0x0803, 0x0803, 0x0803, 0x0803, 0x0803, 0x0803, 0x0804,
    0x0804, 0x1004, 0x1004, 0x1004, 0x1005, 0x1005, 0x1005, 0x1005,
    0x1005, 0x1005, 0x1006, 0x1006, 0x1006, 0x1006, 0x1806, 0x1806,
    0x1807, 0x1807, 0x1807, 0x1807, 0x1807, 0x1808, 0x1808, 0x1808,
    0x1808, 0x1808, 0x1808, 0x2009, 0x2009, 0x2009, 0x2009, 0x2009,
    0x2009, 0x200A, 0x200A, 0x200A, 0x200A, 0x200A, 0x200B, 0x280B,
    0x280B, 0x280B, 0x280B, 0x280B, 0x300B, 0x300B, 0x300B, 0x300B,
    0x382B, 0x382B, 0x382B, 0x382B, 0x382B, 0x402B, 0x402B, 0x402B,
    0x404B, 0x484B, 0x484B, 0x484B, 0x484B, 0x504B, 0x504B, 0x504B,
    0x504B, 0x586B, 0x586B, 0x586B, 0x586B, 0x586B, 0x606B, 0x606B,
    0x606B, 0x608B, 0x688B, 0x688B, 0x688B, 0x688B, 0x708B, 0x708B,
    0x708B, 0x708B, 0x78AB, 0x78AB, 0x78AB, 0x78AB, 0x78AB, 0x80AB,
    0x80AB, 0x80AB, 0x80CB, 0x88CB, 0x88CB, 0x88CB, 0x88CB, 0x90CB,
    0x90CB, 0x90CB, 0x90CB, 0x98EB, 0x98EB, 0x98EB, 0x98EB, 0x98EB,
    0xA0EB, 0xA10B, 0xA10A, 0xA10A, 0xA10A, 0xA12A, 0xA92A, 0xA92A,
    0xA92A, 0xA94A, 0xA949, 0xA949, 0xB149, 0xB169, 0xB169, 0xB169,
    0xB189, 0xB188, 0xB188, 0xB988, 0xB9A8, 0xB9A8, 0xB9A8, 0xB9A8,
    0xB9C8, 0xC1C7, 0xC1C7, 0xC1C7, 0xC1E7, 0xC1E7, 0xC1E7, 0xC207,
    0xCA06, 0xCA06, 0xCA06, 0xCA26, 0xCA26, 0xCA26, 0xD226, 0xD246,
    0xD245, 0xD245, 0xD245, 0xD265, 0xDA65, 0xDA65, 0xDA85, 0xDA84,
    0xDA84, 0xDA84, 0xDAA4, 0xE2A4, 0xE2A4, 0xE2A4, 0xE2C4, 0xE2C3,
    0xE2C3, 0xE2E3, 0xE2E3, 0xEB03, 0xEB23, 0xEB23, 0xEB43, 0xEB43,
    0xEB63, 0xEB63, 0xEB83, 0xEB83, 0xEBA3, 0xEBC3, 0xEBC3, 0xEBE3,
    0xF3E3, 0xF403, 0xF403, 0xF423, 0xF423, 0xF443, 0xF443, 0xF463,
    0xF483, 0xF483, 0xF4A3, 0xF4A3, 0xF4C3, 0xFCC3, 0xFCE3, 0xFCE3,
    0xFD03, 0xFD23, 0xFD23, 0xFD43, 0xFD43, 0xFD63, 0xFD63, 0xFD83,
    0xFD83, 0xFDA4, 0xFDC5, 0xFDC5, 0xFDE6, 0xFDE7, 0xFE08, 0xFE28,
    0xFE29, 0xFE4A, 0xFE6B, 0xFE6C, 0xFE8C, 0xFE8D, 0xFEAE, 0xFECF,
    0xFECF, 0xFEF0, 0xFEF1, 0xFF12, 0xFF33, 0xFF33, 0xFF54, 0xFF55,
    0xFF76, 0xFF96, 0xFF97, 0xFFB8, 0xFFD9, 0xFFDA, 0xFFFA, 0xFFFB,
};

/* 彩虹 jet：蓝→青→黄→红（matplotlib.colormaps['jet']） */
static const uint16_t s_rainbow_lut[256] = {
    0x000F, 0x0010, 0x0011, 0x0011, 0x0012, 0x0012, 0x0013, 0x0013,
    0x0014, 0x0015, 0x0015, 0x0016, 0x0016, 0x0017, 0x0017, 0x0018,
    0x0019, 0x0019, 0x001A, 0x001A, 0x001B, 0x001B, 0x001C, 0x001D,
    0x001D, 0x001E, 0x001E, 0x001F, 0x001F, 0x001F, 0x001F, 0x001F,
    0x001F, 0x003F, 0x005F, 0x007F, 0x009F, 0x00BF, 0x00DF, 0x00FF,
    0x011F, 0x013F, 0x015F, 0x017F, 0x019F, 0x01BF, 0x01DF, 0x01FF,
    0x021F, 0x023F, 0x025F, 0x027F, 0x029F, 0x02BF, 0x02DF, 0x02FF,
    0x031F, 0x033F, 0x035F, 0x037F, 0x039F, 0x03BF, 0x03DF, 0x03FF,
    0x041F, 0x043F, 0x045F, 0x047F, 0x049F, 0x04BF, 0x04DF, 0x04FF,
    0x051F, 0x053F, 0x055F, 0x057F, 0x059F, 0x05BF, 0x05DF, 0x05FF,
    0x061F, 0x063F, 0x065F, 0x067F, 0x069F, 0x06BF, 0x06DF, 0x06FF,
    0x071F, 0x073E, 0x075E, 0x077E, 0x0F9D, 0x0FBD, 0x0FDC, 0x17FC,
    0x17FC, 0x1FFB, 0x1FFB, 0x1FFA, 0x27FA, 0x27FA, 0x2FF9, 0x2FF9,
    0x2FF8, 0x37F8, 0x37F8, 0x3FF7, 0x3FF7, 0x3FF6, 0x47F6, 0x47F6,
    0x4FF5, 0x4FF5, 0x4FF4, 0x57F4, 0x57F4, 0x5FF3, 0x5FF3, 0x5FF2,
    0x67F2, 0x67F2, 0x6FF1, 0x6FF1, 0x77F0, 0x77F0, 0x77F0, 0x7FEF,
    0x7FEF, 0x87EE, 0x87EE, 0x87EE, 0x8FED, 0x8FED, 0x97EC, 0x97EC,
    0x97EB, 0x9FEB, 0x9FEB, 0xA7EA, 0xA7EA, 0xA7E9, 0xAFE9, 0xAFE9,
    0xB7E8, 0xB7E8, 0xB7E7, 0xBFE7, 0xBFE7, 0xC7E6, 0xC7E6, 0xC7E5,
    0xCFE5, 0xCFE5, 0xD7E4, 0xD7E4, 0xD7E3, 0xDFE3, 0xDFE3, 0xE7E2,
    0xE7E2, 0xE7E1, 0xEFE1, 0xEFE1, 0xF7E0, 0xF7C0, 0xF7A0, 0xFF80,
    0xFF60, 0xFF40, 0xFF20, 0xFF00, 0xFEE0, 0xFEC0, 0xFEA0, 0xFE80,
    0xFE60, 0xFE40, 0xFE40, 0xFE20, 0xFE00, 0xFDE0, 0xFDC0, 0xFDA0,
    0xFD80, 0xFD60, 0xFD40, 0xFD20, 0xFD00, 0xFCE0, 0xFCC0, 0xFCC0,
    0xFCA0, 0xFC80, 0xFC60, 0xFC40, 0xFC20, 0xFC00, 0xFBE0, 0xFBC0,
    0xFBA0, 0xFB80, 0xFB60, 0xFB40, 0xFB20, 0xFB20, 0xFB00, 0xFAE0,
    0xFAC0, 0xFAA0, 0xFA80, 0xFA60, 0xFA40, 0xFA20, 0xFA00, 0xF9E0,
    0xF9C0, 0xF9A0, 0xF9A0, 0xF980, 0xF960, 0xF940, 0xF920, 0xF900,
    0xF8E0, 0xF8C0, 0xF8A0, 0xF880, 0xF860, 0xF040, 0xF020, 0xE800,
    0xE800, 0xE000, 0xD800, 0xD800, 0xD000, 0xD000, 0xC800, 0xC800,
    0xC000, 0xB800, 0xB800, 0xB000, 0xB000, 0xA800, 0xA800, 0xA000,
    0x9800, 0x9800, 0x9000, 0x9000, 0x8800, 0x8800, 0x8000, 0x7800,
};

/* 白热 hot：黑→红→黄→白（matplotlib.colormaps['hot']） */
static const uint16_t s_whitehot_lut[256] = {
    0x0800, 0x0800, 0x0800, 0x1000, 0x1000, 0x1000, 0x1800, 0x1800,
    0x1800, 0x2000, 0x2000, 0x2000, 0x2800, 0x2800, 0x2800, 0x3000,
    0x3000, 0x3000, 0x3800, 0x3800, 0x3800, 0x4000, 0x4000, 0x4000,
    0x4800, 0x4800, 0x4800, 0x5000, 0x5000, 0x5000, 0x5800, 0x5800,
    0x5800, 0x6000, 0x6000, 0x6000, 0x6800, 0x6800, 0x6800, 0x7000,
    0x7000, 0x7000, 0x7800, 0x7800, 0x7800, 0x8000, 0x8000, 0x8000,
    0x8800, 0x8800, 0x8800, 0x9000, 0x9000, 0x9000, 0x9800, 0x9800,
    0x9800, 0xA000, 0xA000, 0xA000, 0xA800, 0xA800, 0xA800, 0xA800,
    0xB000, 0xB000, 0xB000, 0xB800, 0xB800, 0xB800, 0xC000, 0xC000,
    0xC000, 0xC800, 0xC800, 0xC800, 0xD000, 0xD000, 0xD000, 0xD800,
    0xD800, 0xD800, 0xE000, 0xE000, 0xE000, 0xE800, 0xE800, 0xE800,
    0xF000, 0xF000, 0xF000, 0xF800, 0xF800, 0xF800, 0xF800, 0xF820,
    0xF820, 0xF840, 0xF860, 0xF860, 0xF880, 0xF8A0, 0xF8A0, 0xF8C0,
    0xF8E0, 0xF8E0, 0xF900, 0xF920, 0xF920, 0xF940, 0xF960, 0xF960,
    0xF980, 0xF9A0, 0xF9A0, 0xF9C0, 0xF9E0, 0xF9E0, 0xFA00, 0xFA20,
    0xFA20, 0xFA40, 0xFA40, 0xFA60, 0xFA80, 0xFA80, 0xFAA0, 0xFAC0,
    0xFAC0, 0xFAE0, 0xFB00, 0xFB00, 0xFB20, 0xFB40, 0xFB40, 0xFB60,
    0xFB80, 0xFB80, 0xFBA0, 0xFBC0, 0xFBC0, 0xFBE0, 0xFC00, 0xFC00,
    0xFC20, 0xFC40, 0xFC40, 0xFC60, 0xFC80, 0xFC80, 0xFCA0, 0xFCA0,
    0xFCC0, 0xFCE0, 0xFCE0, 0xFD00, 0xFD20, 0xFD20, 0xFD40, 0xFD60,
    0xFD60, 0xFD80, 0xFDA0, 0xFDA0, 0xFDC0, 0xFDE0, 0xFDE0, 0xFE00,
    0xFE20, 0xFE20, 0xFE40, 0xFE60, 0xFE60, 0xFE80, 0xFEA0, 0xFEA0,
    0xFEC0, 0xFEE0, 0xFEE0, 0xFF00, 0xFF20, 0xFF20, 0xFF40, 0xFF40,
    0xFF60, 0xFF80, 0xFF80, 0xFFA0, 0xFFC0, 0xFFC0, 0xFFE0, 0xFFE0,
    0xFFE0, 0xFFE1, 0xFFE1, 0xFFE2, 0xFFE2, 0xFFE3, 0xFFE3, 0xFFE4,
    0xFFE4, 0xFFE5, 0xFFE5, 0xFFE6, 0xFFE6, 0xFFE7, 0xFFE7, 0xFFE8,
    0xFFE8, 0xFFE9, 0xFFE9, 0xFFEA, 0xFFEA, 0xFFEB, 0xFFEB, 0xFFEC,
    0xFFEC, 0xFFED, 0xFFED, 0xFFEE, 0xFFEE, 0xFFEF, 0xFFEF, 0xFFF0,
    0xFFF0, 0xFFF1, 0xFFF1, 0xFFF2, 0xFFF2, 0xFFF3, 0xFFF3, 0xFFF4,
    0xFFF4, 0xFFF5, 0xFFF5, 0xFFF6, 0xFFF6, 0xFFF7, 0xFFF7, 0xFFF7,
    0xFFF8, 0xFFF8, 0xFFF9, 0xFFF9, 0xFFFA, 0xFFFA, 0xFFFB, 0xFFFB,
    0xFFFC, 0xFFFC, 0xFFFD, 0xFFFD, 0xFFFE, 0xFFFE, 0xFFFF, 0xFFFF,
};

/* ---------------- 模式文字（24x24 中文点阵） ---------------- */

/* 24x24 中文点阵，SimHei 渲染，1bpp 行优先，每行 3 字节 / 每字 72 字节。
 * 顺序：铁(0) 红(1) 彩(2) 虹(3) 白(4) 热(5)
 * 本阶段通过按键 1/2/3 切换铁红、彩虹、白热三套调色板。 */
static const uint8_t s_mode_glyphs[6][72] = {
    { /* 铁 */
        0x00, 0x00, 0x00, 0x0C, 0x01, 0x80, 0x0C, 0x09, 0x80, 0x1C, 0x1D, 0x80,
        0x1F, 0xD9, 0x80, 0x3F, 0xDF, 0xF8, 0x30, 0x1F, 0xF8, 0x60, 0x31, 0x80,
        0x7F, 0xB1, 0x80, 0x3F, 0xA1, 0x80, 0x0C, 0x01, 0x80, 0x0C, 0x3F, 0xFC,
        0x3F, 0xBF, 0xFC, 0x3F, 0x83, 0xC0, 0x0C, 0x03, 0xC0, 0x0C, 0x03, 0x60,
        0x0C, 0x86, 0x60, 0x0D, 0xC6, 0x30, 0x0F, 0x8C, 0x38, 0x0E, 0x38, 0x1C,
        0x0C, 0x70, 0x0E, 0x00, 0x60, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    },
    { /* 红 */
        0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x0E, 0x00, 0x00, 0x0C, 0x00, 0x00,
        0x0C, 0x1F, 0xFE, 0x18, 0x1F, 0xFE, 0x38, 0xC0, 0xC0, 0x30, 0xC0, 0xC0,
        0x61, 0x80, 0xC0, 0xFF, 0x80, 0xC0, 0xFF, 0x00, 0xC0, 0x06, 0x00, 0xC0,
        0x0E, 0x00, 0xC0, 0x0C, 0x00, 0xC0, 0x18, 0x00, 0xC0, 0x7F, 0xC0, 0xC0,
        0x7F, 0x80, 0xC0, 0x20, 0x00, 0xC0, 0x00, 0x00, 0xC0, 0x00, 0xE0, 0xC0,
        0x0F, 0xE0, 0xC0, 0x7F, 0x3F, 0xFF, 0x70, 0x3F, 0xFF, 0x00, 0x00, 0x00,
    },
    { /* 彩 */
        0x00, 0x00, 0x00, 0x00, 0x3C, 0x04, 0x3F, 0xFC, 0x0E, 0x3F, 0xC0, 0x1C,
        0x01, 0x04, 0x38, 0x11, 0x8E, 0x70, 0x31, 0x8D, 0xE0, 0x19, 0x9D, 0xC0,
        0x18, 0x98, 0x04, 0x08, 0x80, 0x0E, 0x01, 0x80, 0x1C, 0x01, 0xC0, 0x38,
        0x3F, 0xFE, 0x70, 0x3F, 0xFF, 0xE0, 0x03, 0x81, 0xC0, 0x07, 0xF0, 0x06,
        0x07, 0xF8, 0x0F, 0x0D, 0x9C, 0x1E, 0x1D, 0x8E, 0x3C, 0x39, 0x84, 0x70,
        0x71, 0x81, 0xE0, 0x61, 0x83, 0xC0, 0x01, 0x83, 0x00, 0x00, 0x00, 0x00,
    },
    { /* 虹 */
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x02, 0x00, 0x00,
        0x02, 0x0F, 0xFE, 0x02, 0x07, 0xFE, 0x3F, 0xE0, 0x60, 0x37, 0x60, 0x60,
        0x32, 0x60, 0x60, 0x32, 0x60, 0x60, 0x32, 0x60, 0x60, 0x32, 0x60, 0x60,
        0x32, 0x60, 0x60, 0x3F, 0xE0, 0x60, 0x3F, 0xE0, 0x60, 0x32, 0x20, 0x60,
        0x32, 0x00, 0x60, 0x02, 0x60, 0x60, 0x02, 0x60, 0x60, 0x03, 0x60, 0x60,
        0x7F, 0xF7, 0xFF, 0x7C, 0x3F, 0xFF, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00,
    },
    { /* 白 */
        0x00, 0x00, 0x00, 0x00, 0x70, 0x00, 0x00, 0x60, 0x00, 0x00, 0x60, 0x00,
        0x0F, 0xFF, 0xF0, 0x0F, 0xFF, 0xF8, 0x0C, 0x00, 0x18, 0x0C, 0x00, 0x18,
        0x0C, 0x00, 0x18, 0x0C, 0x00, 0x18, 0x0C, 0x00, 0x18, 0x0F, 0xFF, 0xF8,
        0x0F, 0xFF, 0xF8, 0x0C, 0x00, 0x18, 0x0C, 0x00, 0x18, 0x0C, 0x00, 0x18,
        0x0C, 0x00, 0x18, 0x0C, 0x00, 0x18, 0x0C, 0x00, 0x38, 0x0F, 0xFF, 0xF8,
        0x0C, 0x00, 0x38, 0x0C, 0x00, 0x18, 0x0C, 0x00, 0x18, 0x00, 0x00, 0x00,
    },
    { /* 热 */
        0x04, 0x00, 0x00, 0x0C, 0x06, 0x00, 0x0C, 0x06, 0x00, 0x0C, 0x06, 0x00,
        0x0C, 0x0F, 0xE0, 0x7F, 0xBF, 0xE0, 0x0E, 0x06, 0x60, 0x0C, 0x06, 0x60,
        0x0C, 0x86, 0x60, 0x0F, 0xBE, 0x60, 0x7F, 0x1C, 0x60, 0x7C, 0x0E, 0x60,
        0x0C, 0x1F, 0xE4, 0x0C, 0x19, 0xA6, 0x0C, 0x30, 0x3C, 0x3C, 0x70, 0x1C,
        0x18, 0x60, 0x08, 0x00, 0x00, 0x10, 0x30, 0x04, 0x30, 0x31, 0x86, 0x18,
        0x71, 0x86, 0x1C, 0x60, 0xC3, 0x0C, 0xC0, 0xC2, 0x0C, 0x00, 0x00, 0x00,
    },
};

/* 当前调色板模式。三按键切换，默认铁红。 */
typedef enum {
    PAL_MODE_IRONBOW = 0,
    PAL_MODE_RAINBOW,
    PAL_MODE_WHITEHOT,
} pal_mode_t;

static volatile pal_mode_t s_pal_mode = PAL_MODE_IRONBOW;
static volatile bool s_pal_dirty;     /* 切换后置位，显示任务下一帧重算调色板 */

/* ---------------- 显示方向：0°/90°/180°/270° 四态循环 ---------------- */

/* mode 与画面的对应关系见文件头的布局说明。
 * 0/2 是横屏（240×180 @ (0,70)），1/3 是竖屏（180×240 @ (30,40)）。
 * 当前值存 NVS，断电重启后恢复上次的位置。 */

#define DISP_MODE_COUNT         4
#define NVS_NAMESPACE           "mag160"
#define NVS_KEY_DISP_MODE       "disp_mode"
#define NVS_KEY_TEMP_OFF        "temp_off"   /* int16，单位 0.1℃ */

static volatile uint8_t s_disp_mode;      /* 0..3 */
static volatile bool    s_mode_dirty;     /* 变了，显示任务下一帧按新方向重排 */
static bool             s_last_portrait;  /* 上一次是不是竖屏，用于判断要不要全清 */
static bool             s_lcd_ready;      /* 屏是否已初始化：开机点屏一次，接设备后不重复初始化 */

/* 当前 mode 是否为竖屏（90° / 270°） */
static bool stage6_is_portrait_mode(uint8_t mode)
{
    return (mode == 1u) || (mode == 3u);
}

/* 当前布局上方空白带的高度，也就是图像起始 Y：横屏 70，竖屏 40 */
static uint16_t stage6_top_bar_h(void)
{
    return stage6_is_portrait_mode(s_disp_mode) ? (uint16_t)LCD_ROT_Y0
                                                : (uint16_t)LCD_IMG_Y0;
}

/* 24px 模式文字在这条空白带里垂直居中 */
static uint16_t stage6_mode_text_y(void)
{
    return (uint16_t)((stage6_top_bar_h() - GLYPH_H) / 2u);
}

/* 方向名称，只用于串口日志 */
static const char *stage6_mode_name(uint8_t mode)
{
    switch (mode) {
    case 1:  return "顺时针 90°";
    case 2:  return "旋转 180°";
    case 3:  return "逆时针 90°";
    case 0:
    default: return "原样 0°";
    }
}

/* 初始化 NVS：分区表里已有 0x9000/24KB 的 nvs 分区，直接用 */
static void stage6_nvs_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* 分区满了或版本不匹配：擦掉重建。这里只存一个字节，擦除无副作用 */
        ESP_LOGW(TAG, "NVS 需重建 (%s)，擦除中...", esp_err_to_name(err));
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS 初始化失败 (%s)，方向记忆功能不可用", esp_err_to_name(err));
    }
}

/* 上电读取上次的显示方向 */
static void stage6_load_disp_mode(void)
{
    nvs_handle_t h;
    uint8_t v = 0;

    s_disp_mode = 0;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "未找到已保存的显示方向，使用默认 0°");
        return;
    }
    if (nvs_get_u8(h, NVS_KEY_DISP_MODE, &v) == ESP_OK && v < DISP_MODE_COUNT) {
        s_disp_mode = v;
        ESP_LOGI(TAG, "已恢复上次的显示方向: %s", stage6_mode_name(v));
    } else {
        ESP_LOGI(TAG, "未找到已保存的显示方向，使用默认 0°");
    }
    nvs_close(h);
}

/* 保存当前显示方向（按键时调用，一次写入 1 字节，磨损可忽略） */
static void stage6_save_disp_mode(uint8_t mode)
{
    nvs_handle_t h;

    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "打开 NVS 失败，方向未保存");
        return;
    }
    if (nvs_set_u8(h, NVS_KEY_DISP_MODE, mode) == ESP_OK) {
        nvs_commit(h);
    } else {
        ESP_LOGW(TAG, "写入 NVS 失败，方向未保存");
    }
    nvs_close(h);
}

/* ---------------- 温度校准偏移（NVS） ---------------- */

/* 读校准偏移。键名 temp_off，类型 int16，单位 0.1℃。
 * 默认 0（即沿用 PC/APK 口径）。用冰水或体温实测后把差值写进来即可整体校正，
 * 不必重新烧固件——具体做法见 README.md 的「温度校准」一节。 */
static void stage6_load_temp_offset(void)
{
    nvs_handle_t h;
    int16_t v = 0;

    s_temp_off_tenths = 0;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    if (nvs_get_i16(h, NVS_KEY_TEMP_OFF, &v) == ESP_OK) {
        s_temp_off_tenths = (int32_t)v;
        ESP_LOGI(TAG, "温度校准偏移 = %+" PRId16 " (0.1℃)，即 %+.1f℃",
                 v, v / 10.0);
    }
    nvs_close(h);
}

/* 当前模式对应的 LUT 指针 */
static const uint16_t *stage6_lut_for(pal_mode_t mode)
{
    switch (mode) {
    case PAL_MODE_RAINBOW:  return s_rainbow_lut;
    case PAL_MODE_WHITEHOT: return s_whitehot_lut;
    case PAL_MODE_IRONBOW:
    default:                return s_ironbow_lut;
    }
}

static void stage6_init_palette(void)
{
    const uint16_t *lut = stage6_lut_for(s_pal_mode);
    for (int i = 0; i < 256; i++) {
        s_palette[i] = lut[i];
    }
}

/* 每个模式对应两个字的字模下标 */
static void stage6_mode_glyph_idx(pal_mode_t mode, int *g0, int *g1)
{
    switch (mode) {
    case PAL_MODE_RAINBOW:  *g0 = 2; *g1 = 3; break;  /* 彩虹 */
    case PAL_MODE_WHITEHOT: *g0 = 4; *g1 = 5; break;  /* 白热 */
    case PAL_MODE_IRONBOW:
    default:                *g0 = 0; *g1 = 1; break;  /* 铁红 */
    }
}

/* 在上方空白区居中画出模式名（两个字）。
 * 空白带高度随旋转状态变化（横屏 70 / 竖屏 40），这里按当前布局计算。 */
static void stage6_draw_mode_text(pal_mode_t mode)
{
    int g0 = 0, g1 = 1;
    uint16_t text_w = GLYPH_W * 2;
    uint16_t x0 = (uint16_t)((LCD_WIDTH - text_w) / 2);
    uint16_t bar_h = stage6_top_bar_h();
    uint16_t text_y = stage6_mode_text_y();

    stage6_mode_glyph_idx(mode, &g0, &g1);

    /* 先铺一条黑底，清掉上一次的文字残影（也顺手盖住旧布局的图像上沿） */
    ili9341_fill_rect(0, 0, LCD_WIDTH, bar_h, 0x0000);

    /* 白字黑底 */
    LCD_DrawBitmap1bpp(x0, text_y, GLYPH_W, GLYPH_H,
                       s_mode_glyphs[g0], 0xFFFF, 0x0000);
    LCD_DrawBitmap1bpp((uint16_t)(x0 + GLYPH_W), text_y, GLYPH_W, GLYPH_H,
                       s_mode_glyphs[g1], 0xFFFF, 0x0000);
}

/* ---------------- 温度标记绘制 ---------------- */

/* 标记颜色。
 *
 * 最高温原来用纯红 0xF800，实测在铁红调色板的紫红段几乎看不见——纯红的亮度
 * 只有 53，而那一带背景亮度约 62，两者贴在一起。换成亮橙 0xFD20（亮度约 172），
 * 在紫红、黑、深红背景上都跳得出来；最热点附近的亮黄背景由数字的黑色描边兜住。
 * 想换回纯红就把 0xFD20 改回 0xF800；想要白字改 0xFFFF（但两个数字都白就分不清
 * 哪个是最高哪个是最低，只剩十字颜色能区分）。 */
#define TEMP_MAX_COLOR  0xFD20   /* 最高温：亮橙 */
#define TEMP_MIN_COLOR  0x07FF   /* 最低温：青（本身亮度约 200，很清楚） */
#define CROSS_ARM       9        /* 十字臂长（像素） */
#define CROSS_GAP       3        /* 中心留空半径，避免挡住最热点本身 */
#define LABEL_PAD       12       /* 数字与十字的间距 */

/* 当前显示方向下，图像区在屏幕上的矩形 */
static void stage6_image_rect(uint16_t *x0, uint16_t *y0, uint16_t *w, uint16_t *h)
{
    if (stage6_is_portrait_mode(s_disp_mode)) {
        *x0 = (uint16_t)LCD_ROT_X0;
        *y0 = (uint16_t)LCD_ROT_Y0;
        *w = DISP_ROT_W;
        *h = DISP_ROT_H;
    } else {
        *x0 = (uint16_t)LCD_IMG_X0;
        *y0 = (uint16_t)LCD_IMG_Y0;
        *w = DISP_W;
        *h = DISP_H;
    }
}

/* ---------------- 无设备提示 ---------------- */

/* 没检测到摄像头时，在屏幕正中显示「无设备 / 请插入设备」。
 *
 * 画在**图像区中心**：摄像头一接上就开始整块刷图，这块区域会被图像直接覆盖，
 * 不需要再写清除逻辑——省掉一次全屏重绘。
 *
 * 分两行而不是一行 8 个字：一行要 8×24=192px，而竖屏图像区只有 180px 宽，放不下。
 * 拆成「无设备」(3 字 = 72px) 和「请插入设备」(5 字 = 120px)，横竖屏都安全。
 *
 * 白色字：黑底上最醒目，也避开铁红调色板里红/青的语义（那是最高/最低温的颜色）。 */
static void stage6_screen_no_device(void)
{
    uint16_t x0, y0, w, h;
    const int lh = MSG_GLYPH_H;
    const int gap = 8;
    int ty, tx;

    stage6_image_rect(&x0, &y0, &w, &h);

    /* 整屏清黑：运行中拔出摄像头时画面还留着最后一帧，
     * 不清掉的话文字会压在热成像上，看不清。 */
    ili9341_fill_screen(0x0000);

    ty = (int)y0 + ((int)h - (lh * 2 + gap)) / 2;

    tx = (int)x0 + ((int)w - MSG_LINE1_LEN * MSG_GLYPH_W) / 2;
    LCD_DrawGlyphRun((uint16_t)tx, (uint16_t)ty, MSG_LINE1_LEN,
                     (const uint8_t *)s_msg_glyphs, MSG_GLYPH_BYTES,
                     s_msg_line1, MSG_GLYPH_W, MSG_GLYPH_H, 0xFFFF, 0x0000);

    tx = (int)x0 + ((int)w - MSG_LINE2_LEN * MSG_GLYPH_W) / 2;
    LCD_DrawGlyphRun((uint16_t)tx, (uint16_t)(ty + lh + gap), MSG_LINE2_LEN,
                     (const uint8_t *)s_msg_glyphs, MSG_GLYPH_BYTES,
                     s_msg_line2, MSG_GLYPH_W, MSG_GLYPH_H, 0xFFFF, 0x0000);
}

/* 帧坐标 (fx, fy) → 屏幕坐标。
 * 先做 X 轴镜像（与归一化时 dst[IMG_W-1-x] 一致），再套显示方向变换，最后放大 1.5 倍。
 * 四种方向的公式必须和 stage6_display_frame() 里的 switch 严格对应，否则标记会跑偏。 */
static void stage6_frame_to_screen(int fx, int fy, int *sx, int *sy)
{
    int ix = IMG_W - 1 - fx;          /* X 轴镜像 */
    int iy = fy;
    int dx, dy;
    uint16_t x0, y0, w, h;

    switch (s_disp_mode) {
    case 1:  dx = IMG_H - 1 - iy; dy = ix;             break;  /* 顺时针 90° */
    case 2:  dx = IMG_W - 1 - ix; dy = IMG_H - 1 - iy; break;  /* 180° */
    case 3:  dx = iy;             dy = IMG_W - 1 - ix; break;  /* 逆时针 90° */
    case 0:
    default: dx = ix;             dy = iy;             break;  /* 原样 */
    }

    stage6_image_rect(&x0, &y0, &w, &h);
    *sx = (int)x0 + (dx * 3) / 2;
    *sy = (int)y0 + (dy * 3) / 2;
}

/* 温度串字符 → 字模索引 */
static int stage6_glyph_index(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    switch (c) {
    case '.':            return TGLYPH_DOT;
    case '-':            return TGLYPH_MINUS;
    case (char)0xB0:     return TGLYPH_DEG;      /* ° */
    case 'C':            return TGLYPH_C;
    default:             return -1;
    }
}

/* ============================================================================
 * 温度标记：做成「掩模」交给 blit 跟图像一起发出去，不单独画
 * ============================================================================
 *
 * 原来的做法是「先刷完整幅图，再 fill_rect 画十字，再开窗画数字」，带来两个毛病：
 *   1. 画数字时字模里 bit=0 的像素也得写成黑色（SPI 开窗后必须写满整个矩形），
 *      于是数字周围出现一整块黑方块，把热成像糊掉一大片；
 *   2. 每画一次都要重发窗口命令，spi_device_transmit 固定开销约 200µs，
 *      十字加两串数字合计 9ms，fps 从 15 压到 12。
 *
 * 现在先算好掩模（每像素 1 字节：0 透明 / 1 黑描边 / 2 前景色），刷图时在行缓冲里
 * 就地覆写，两个毛病一起没了：掩模为 0 的像素保留原图像素（真透明），
 * 也不再多花任何 SPI 事务——刷图那一次就把标记带出去了。
 *
 * 掩模静态分配，最长按 8 个字符算（"-12.3°C" 是 7 个），两处标记共约 6.6KB。 */

#define OVL_MAX_CHARS   8
#define OVL_LABEL_W     (OVL_MAX_CHARS * TGLYPH_W + 2)   /* +2 = 左右各 1px 描边 */
#define OVL_LABEL_H     (TGLYPH_H + 2)                   /* +2 = 上下各 1px 描边 */
#define OVL_CROSS_SZ    (CROSS_ARM * 2 + 1)

static uint8_t s_ovl_label_mask[2][OVL_LABEL_W * OVL_LABEL_H];
static uint8_t s_ovl_cross_mask[2][OVL_CROSS_SZ * OVL_CROSS_SZ];
static lcd_overlay_t s_ovl[4];

/* 生成十字掩模：正中一条横线 + 一条竖线。
 * 不加描边——十字本身才 1px 宽，描边后变 3px，反而遮挡更多。 */
static void stage6_mask_cross(uint8_t *mask)
{
    const int sz = OVL_CROSS_SZ;
    const int c  = CROSS_ARM;

    memset(mask, 0, (size_t)sz * sz);
    for (int i = 0; i < sz; i++) {
        mask[(uint32_t)c * sz + i] = 2;   /* 横线 */
        mask[(uint32_t)i * sz + c] = 2;   /* 竖线 */
    }
}

/* 生成温度数字掩模：字符位填 2，再给它们的外围空白补一圈 1 当作描边。
 * 没有这一圈描边，红字压在铁红调色板的亮黄背景上基本看不清。
 * 输出尺寸 = 字符数*16+2 宽，20+2 高（给描边留出 1px 边）。 */
static void stage6_mask_label(uint8_t *mask, const uint8_t *idx, int n,
                              int *out_w, int *out_h)
{
    const int w = n * TGLYPH_W + 2;
    const int h = TGLYPH_H + 2;
    const int row_bytes = TGLYPH_W / 8;

    memset(mask, 0, (size_t)w * h);

    /* 1. 把字模位填进去，整体偏移 (1,1)，给描边留位置 */
    for (int k = 0; k < n; k++) {
        const uint8_t *g = s_temp_glyphs[idx[k]];
        for (int r = 0; r < TGLYPH_H; r++) {
            const uint8_t *src = g + (uint32_t)r * row_bytes;
            uint8_t *dst = mask + (uint32_t)(r + 1) * w + 1 + (uint32_t)k * TGLYPH_W;
            for (int i = 0; i < TGLYPH_W; i++) {
                if ((src[i >> 3] >> (7 - (i & 7))) & 1u) {
                    dst[i] = 2;
                }
            }
        }
    }

    /* 2. 描边：值为 0 且 8 邻域里有 2 的位置先标 3，扫完统一改成 1。
     *    分两遍是为了不让自己刚写下的描边影响后面的邻域判断（3 不等于 2，天然无关）。 */
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            if (mask[(uint32_t)y * w + x] != 0) {
                continue;
            }
            bool near = false;
            for (int dy = -1; dy <= 1 && !near; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    int ny = y + dy, nx = x + dx;
                    if (ny < 0 || ny >= h || nx < 0 || nx >= w) {
                        continue;
                    }
                    if (mask[(uint32_t)ny * w + nx] == 2) {
                        near = true;
                        break;
                    }
                }
            }
            if (near) {
                mask[(uint32_t)y * w + x] = 3;
            }
        }
    }
    for (int i = 0; i < w * h; i++) {
        if (mask[i] == 3) {
            mask[i] = 1;
        }
    }

    *out_w = w;
    *out_h = h;
}

/* 把文字块摆在十字旁边：默认右上，越界自动翻到左边/下面，最后整体夹进图像区。
 * 必须夹在图像区内，因为图像区外不会被下一帧重画，标记留在那儿会一直残留。 */
static void stage6_place_label(int sx, int sy, int mw, int mh,
                               uint16_t x0, uint16_t y0, uint16_t w, uint16_t h,
                               int skip_x, int skip_y,
                               int *out_x, int *out_y)
{
    /* 文字本体想落在 (sx+LABEL_PAD, sy-LABEL_PAD-20)，掩模比本体大 1px 边，所以各减 1 */
    int tx = sx + LABEL_PAD - 1;
    int ty = sy - LABEL_PAD - TGLYPH_H - 1;

    /* 避开另一个标记：两者靠太近时把这串数字推到十字下方 */
    if (skip_x >= 0 && skip_y >= 0) {
        if (abs(tx - skip_x) < mw && abs(ty - skip_y) < mh) {
            ty = sy + LABEL_PAD - 1;
        }
    }

    if (tx + mw > (int)x0 + (int)w) {
        tx = sx - LABEL_PAD - mw + 1;      /* 右边放不下，翻到左边 */
    }
    if (tx < (int)x0) {
        tx = (int)x0;
    }
    if (ty < (int)y0) {
        ty = sy + LABEL_PAD - 1;           /* 上面放不下，翻到下面 */
    }
    if (ty + mh > (int)y0 + (int)h) {
        ty = (int)y0 + (int)h - mh;
    }
    if (ty < (int)y0) {
        ty = (int)y0;
    }

    *out_x = tx;
    *out_y = ty;
}


/* 已经填了几个掩模（最多 4：两处极值 × 十字+数字） */
static uint8_t s_ovl_len;

/* 把一处极值做成「十字 + 数字」两个掩模，追加进 s_ovl[]。
 * mi 是掩模数组下标（0=最高温，1=最低温），避免两处互相踩。 */
static void stage6_add_marker(int mi, int sx, int sy, int32_t tenths, uint16_t color,
                              uint16_t x0, uint16_t y0, uint16_t w, uint16_t h,
                              int skip_x, int skip_y)
{
    char txt[12];
    uint8_t idx[OVL_MAX_CHARS];
    int n, nc = 0, mw, mh, tx, ty;

    if (mi < 0 || mi > 1) {
        return;
    }

    /* ---- 十字：中心对准热点，坐标允许为负，越界部分由 blit 自然裁掉 ---- */
    if (s_ovl_len < 4) {
        stage6_mask_cross(s_ovl_cross_mask[mi]);
        s_ovl[s_ovl_len].x = (int16_t)(sx - CROSS_ARM);
        s_ovl[s_ovl_len].y = (int16_t)(sy - CROSS_ARM);
        s_ovl[s_ovl_len].w = OVL_CROSS_SZ;
        s_ovl[s_ovl_len].h = OVL_CROSS_SZ;
        s_ovl[s_ovl_len].mask = s_ovl_cross_mask[mi];
        s_ovl[s_ovl_len].fg = color;
        s_ovl_len++;
    }

    /* ---- 数字："23.5°C" ---- */
    n = stage6_fmt_temp(txt, tenths);
    txt[n++] = (char)0xB0;                 /* ° */
    txt[n++] = 'C';
    txt[n] = '\0';
    for (int i = 0; i < n && nc < OVL_MAX_CHARS; i++) {
        int gi = stage6_glyph_index(txt[i]);
        if (gi >= 0) {
            idx[nc++] = (uint8_t)gi;
        }
    }
    if (nc == 0 || s_ovl_len >= 4) {
        return;
    }

    stage6_mask_label(s_ovl_label_mask[mi], idx, nc, &mw, &mh);
    stage6_place_label(sx, sy, mw, mh, x0, y0, w, h, skip_x, skip_y, &tx, &ty);

    s_ovl[s_ovl_len].x = (int16_t)tx;
    s_ovl[s_ovl_len].y = (int16_t)ty;
    s_ovl[s_ovl_len].w = (uint16_t)mw;
    s_ovl[s_ovl_len].h = (uint16_t)mh;
    s_ovl[s_ovl_len].mask = s_ovl_label_mask[mi];
    s_ovl[s_ovl_len].fg = color;
    s_ovl_len++;
}

/* 把最高/最低温完整画一遍（十字 + 数字） */
static uint8_t stage6_build_overlay(void)
{
    uint16_t x0, y0, w, h;
    int smx, smy, snx, sny;

    s_ovl_len = 0;

    if (!s_pt_max.valid || !s_pt_min.valid) {
        return 0;
    }
    /* FFC 未完成时读数不可信，先不标（否则开机头两秒会显示 -3℃ / 48℃ 这种假数） */
    if (!s_temp_ready) {
        return 0;
    }

    stage6_image_rect(&x0, &y0, &w, &h);
    stage6_frame_to_screen(s_pt_max.x, s_pt_max.y, &smx, &smy);
    stage6_frame_to_screen(s_pt_min.x, s_pt_min.y, &snx, &sny);

    /* 两个极值几乎重合（画面均匀）时只标最高，否则两串数字会叠在一起 */
    bool apart = (abs(smx - snx) > 34) || (abs(smy - sny) > 34);

    stage6_add_marker(0, smx, smy, stage6_temp_tenths(s_pt_max.mc), TEMP_MAX_COLOR,
                      x0, y0, w, h, apart ? snx : -1, apart ? sny : -1);
    if (apart) {
        stage6_add_marker(1, snx, sny, stage6_temp_tenths(s_pt_min.mc), TEMP_MIN_COLOR,
                          x0, y0, w, h, smx, smy);
    }

    /* 极值诊断日志：方便核对读数是否跟随场景变化，也是标定时读数的唯一出口。
     * raw 是探测器原始计数，温度是由它查表算出来的——两者一起打，方便判断
     * 是「量域不对」还是「换算不对」。
     * 周期由 TEMP_CAL_LOG_FAST 控制：标定时约 3 秒一条，平时约 30 秒一条。 */
    {
        static uint32_t ovl_logged;
#if TEMP_CAL_LOG_FAST
        const uint32_t period = 15u;      /* 每次刷新 200ms，15 次 ≈ 3 秒 */
#else
        const uint32_t period = 150u;     /* ≈ 30 秒 */
#endif
        if (ovl_logged < 10u || (ovl_logged % period) == 0u) {
            char bmax[10], bmin[10];
            ovl_logged++;
            stage6_fmt_temp(bmax, stage6_temp_tenths(s_pt_max.mc));
            stage6_fmt_temp(bmin, stage6_temp_tenths(s_pt_min.mc));
            ESP_LOGI(TAG, "极值 max raw=%u → %s℃ @(%d,%d)   min raw=%u → %s℃ @(%d,%d)   fpa=%" PRIu32,
                     s_pt_max.raw, bmax, s_pt_max.x, s_pt_max.y,
                     s_pt_min.raw, bmin, s_pt_min.x, s_pt_min.y,
                     s_fpa_raw);
        }
    }

    return s_ovl_len;
}

/* ---------------- 四按键：三套调色板 + 旋转 90° ---------------- */

/* 引脚选择说明（见 docs 阶段0 第 4.3 节）：
 *   GPIO2  —— J2 针 7，原预留位，非 strapping、非 UART/Flash/LED
 *   GPIO47 —— J2 针 13，纯 I/O
 *   GPIO48 —— J2 针 14，纯 I/O，与 47 相邻便于接线
 *   GPIO49 —— J2 针 11，纯 I/O，与 2/47/48 同排，接线不跨排
 * 接法：GPIO ——按键—— GND，GPIO 内部上拉，按下读到低电平。
 * 这样不需要外部电阻，最省事。 */
#define KEY_GPIO_IRONBOW        2
#define KEY_GPIO_RAINBOW        47
#define KEY_GPIO_WHITEHOT       48
#define KEY_GPIO_ROTATE         49
#define KEY_COUNT               4
#define KEY_POLL_MS             20      /* 轮询周期 */
#define KEY_DEBOUNCE_CNT        3       /* 连续 3 次稳定 = 60ms 消抖 */

typedef enum {
    KEY_ACT_PALETTE = 0,   /* 切调色板，用 mode 字段 */
    KEY_ACT_ROTATE,        /* 循环切换显示方向 0→1→2→3→0，忽略 mode 字段 */
} key_action_t;

typedef struct {
    int          gpio;
    key_action_t action;
    pal_mode_t   mode;
    const char  *name;
} key_map_t;

static const key_map_t s_keys[KEY_COUNT] = {
    { KEY_GPIO_IRONBOW,  KEY_ACT_PALETTE, PAL_MODE_IRONBOW,  "铁红" },
    { KEY_GPIO_RAINBOW,  KEY_ACT_PALETTE, PAL_MODE_RAINBOW,  "彩虹" },
    { KEY_GPIO_WHITEHOT, KEY_ACT_PALETTE, PAL_MODE_WHITEHOT, "白热" },
    { KEY_GPIO_ROTATE,   KEY_ACT_ROTATE,  PAL_MODE_IRONBOW,  "旋转" },
};

static void stage6_keys_init(void)
{
    gpio_config_t io;
    memset(&io, 0, sizeof(io));
    io.pin_bit_mask = (1ULL << KEY_GPIO_IRONBOW) |
                      (1ULL << KEY_GPIO_RAINBOW) |
                      (1ULL << KEY_GPIO_WHITEHOT) |
                      (1ULL << KEY_GPIO_ROTATE);
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_ENABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io);

    ESP_LOGI(TAG, "按键已初始化: 铁红=GPIO%d 彩虹=GPIO%d 白热=GPIO%d 旋转=GPIO%d",
             KEY_GPIO_IRONBOW, KEY_GPIO_RAINBOW,
             KEY_GPIO_WHITEHOT, KEY_GPIO_ROTATE);
}

/* 按键任务：只改状态标志，不碰 SPI。
 * 真正重算调色板 + 重画文字由显示任务在下一帧统一做，
 * 避免按键任务和图像刷屏任务同时操作 SPI 导致画面撕裂。 */
static void stage6_key_task(void *arg)
{
    int stable[KEY_COUNT];
    int last[KEY_COUNT];
    int cnt[KEY_COUNT];

    (void)arg;

    for (int i = 0; i < KEY_COUNT; i++) {
        stable[i] = last[i] = gpio_get_level((gpio_num_t)s_keys[i].gpio);
        cnt[i] = 0;
    }

    while (1) {
        for (int i = 0; i < KEY_COUNT; i++) {
            int lv = gpio_get_level((gpio_num_t)s_keys[i].gpio);

            if (lv != last[i]) {
                last[i] = lv;
                cnt[i] = 0;
            } else if (cnt[i] < KEY_DEBOUNCE_CNT) {
                cnt[i]++;
            } else if (lv != stable[i]) {
                stable[i] = lv;
                if (lv == 0) {              /* 按下 = 低电平 */
                    if (s_keys[i].action == KEY_ACT_ROTATE) {
                        /* 四态循环：0° → 顺时针 90° → 180° → 逆时针 90° → 0° */
                        uint8_t m = (uint8_t)((s_disp_mode + 1u) % DISP_MODE_COUNT);
                        s_disp_mode = m;
                        s_mode_dirty = true;
                        stage6_save_disp_mode(m);   /* 记住，断电重启后恢复 */
                        ESP_LOGI(TAG, "按键按下 -> 显示方向: %s（已存入 NVS）",
                                 stage6_mode_name(m));
                    } else if (s_pal_mode != s_keys[i].mode) {
                        s_pal_mode = s_keys[i].mode;
                        s_pal_dirty = true;
                        ESP_LOGI(TAG, "按键按下 -> 切换调色板: %s", s_keys[i].name);
                    }
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(KEY_POLL_MS));
    }
}

/* ---------------- USB transfer 封装 ---------------- */

static void stage6_transfer_cb(usb_transfer_t *transfer)
{
    stage6_xfer_result_t *result = (stage6_xfer_result_t *)transfer->context;

    result->status = transfer->status;
    result->actual_num_bytes = transfer->actual_num_bytes;
    result->completed = true;
    if (result->sem != NULL) {
        xSemaphoreGive(result->sem);
    }
}

static esp_err_t stage6_submit_and_wait(usb_transfer_t *transfer,
                                        stage6_xfer_result_t *result)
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
    transfer->callback = stage6_transfer_cb;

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
                 stage6_xfer_status_name(result->status), result->actual_num_bytes);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t stage6_bulk_out(stage6_ctx_t *ctx, uint8_t endpoint,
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

    err = stage6_submit_and_wait(transfer, &ctx->cmd_result);
    usb_host_transfer_free(transfer);
    return err;
}

static esp_err_t stage6_bulk_in(stage6_ctx_t *ctx, uint8_t endpoint,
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

    err = stage6_submit_and_wait(transfer, &ctx->cmd_result);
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

static esp_err_t stage6_cmd(stage6_ctx_t *ctx, uint32_t cmd, uint32_t param,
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

    esp_err_t err = stage6_bulk_out(ctx, EP_CMD_OUT, tx, tx_len);
    if (err != ESP_OK) {
        return err;
    }
    return stage6_bulk_in(ctx, EP_CMD_IN, resp, resp_size, resp_len);
}

/* ---------------- 帧处理与显示 ---------------- */

/* 百分位直方图参数：
 * 原始帧含坏点(0/65535)和严重列固定图案噪声，min/max 会被极端值撑爆，
 * 导致真实温差只剩 1~2 个色阶、画面"有颜色没实物"。
 * 官方 PC 端 viewer.py 用的是 np.percentile(f, 1) / np.percentile(f, 99)，
 * 这里用 4096 桶直方图等效实现 1%~99% 裁剪。 */
#define HIST_BUCKETS   4096
#define HIST_SHIFT     4          /* 65536 / 4096 */

static uint16_t s_hist[HIST_BUCKETS];

static void stage6_display_frame(const uint16_t *pixels)
{
    uint32_t lo_count = (IMG_PIXELS * 1U) / 100U;     /* 1% 分位 */
    uint32_t hi_count = (IMG_PIXELS * 99U) / 100U;    /* 99% 分位 */
    uint32_t acc, lo_bin, hi_bin, lo, hi, span;

    /* 按键改了显示状态：在本任务内统一处理。
     * 放在这里而不是按键任务里，是因为本任务独占 SPI，不会和图像刷屏打架。
     *  - 横竖布局切换：两种布局的图像区互不覆盖，必须整屏清一次；
     *  - 同为横屏（0° ↔ 180°）：图像区相同，下一帧会完整覆盖，不用清屏；
     *  - 调色板切换：只需重建 LUT + 重画上方文字条。 */
    if (s_mode_dirty) {
        bool now_portrait = stage6_is_portrait_mode(s_disp_mode);

        s_mode_dirty = false;
        if (now_portrait != s_last_portrait) {
            /* 横屏 ↔ 竖屏：图像区不同，必须全清，否则旧布局边缘会残留 */
            s_last_portrait = now_portrait;
            stage6_init_palette();
            s_pal_dirty = false;
            ili9341_fill_screen(0x0000);
            stage6_draw_mode_text(s_pal_mode);
        }
        /* 横屏内部的 0° ↔ 180° 不需要处理：下一帧整块覆盖即可 */
    } else if (s_pal_dirty) {
        s_pal_dirty = false;
        stage6_init_palette();
        stage6_draw_mode_text(s_pal_mode);
    }

    /* 1. 建直方图 */
    memset(s_hist, 0, sizeof(s_hist));
    for (int i = 0; i < IMG_PIXELS; i++) {
        s_hist[pixels[i] >> HIST_SHIFT]++;
    }

    /* 2. 累加求 1% / 99% 所在桶 */
    acc = 0;
    lo_bin = 0;
    for (int b = 0; b < HIST_BUCKETS; b++) {
        acc += s_hist[b];
        if (acc >= lo_count) { lo_bin = (uint32_t)b; break; }
    }
    acc = 0;
    hi_bin = HIST_BUCKETS - 1;
    for (int b = 0; b < HIST_BUCKETS; b++) {
        acc += s_hist[b];
        if (acc >= hi_count) { hi_bin = (uint32_t)b; break; }
    }

    /* 3. 还原成像素值区间 */
    lo = lo_bin << HIST_SHIFT;
    hi = (hi_bin << HIST_SHIFT) | ((1U << HIST_SHIFT) - 1U);
    if (hi <= lo) {
        hi = lo + 1;
    }
    span = hi - lo;

    /* 4. 归一化到 0..255，同时做水平镜像。
       摄像头输出的像素是 X 轴反向的（左右颠倒），这里在写入索引图时
       把每行倒序存放，等价于左右翻转一次，显示出来就与实际场景同向。
       （PC 端 viewer.py 的 mirror 选项做的就是同一件事。） */
    for (int y = 0; y < IMG_H; y++) {
        const uint16_t *row = pixels + (uint32_t)y * IMG_W;
        uint8_t *dst = s_indices + (uint32_t)y * IMG_W;
        for (int x = 0; x < IMG_W; x++) {
            uint32_t v = row[x];
            uint32_t idx;
            if (v <= lo) {
                idx = 0;
            } else {
                idx = (v - lo) * 255U / span;
                if (idx > 255U) idx = 255U;
            }
            dst[IMG_W - 1 - x] = (uint8_t)idx;   /* x 反向写入 */
        }
    }

    /* 5. 先找最热/最冷点，并把十字与温度数字做成叠加掩模。
     *
     * 顺序放在刷图之前：标记现在是跟图像同一批 SPI 数据发出去的（见
     * ili9341.h 的 lcd_overlay_t 说明），所以必须先准备好掩模。
     * 这样既不会出现数字背后的黑方块，也不再额外发窗口命令。
     * 极值在"送入显示的这张图"上找——FFC 完成前是 raw，之后是校正帧，和眼睛看到的一致。 */
    uint8_t ovl_cnt = 0;
    {
        int64_t t0 = esp_timer_get_time();
        stage6_find_extremes(pixels, s_fpa_raw);
        int64_t t1 = esp_timer_get_time();
        ovl_cnt = stage6_build_overlay();
        int64_t t2 = esp_timer_get_time();

        /* 掩模数量一变就打一条——开机 FFC 未完成时是 0，校正完成后应该变成 2 或 4
         * （2 = 两个极值靠太近只标最高，4 = 各标了十字+数字）。
         * 这条日志是判断叠加有没有生效最快的入口。 */
        static uint8_t last_cnt = 0xFF;
        if (ovl_cnt != last_cnt) {
            last_cnt = ovl_cnt;
            ESP_LOGI(TAG, "叠加掩模数量 = %u（%s），耗时：找极值 %" PRId64 " ms，准备标记 %" PRId64 " ms",
                     (unsigned)ovl_cnt,
                     ovl_cnt == 0 ? "FFC 未完成或极值无效，暂不标注" : "已生效",
                     (t1 - t0) / 1000, (t2 - t1) / 1000);
        }
    }

    /* 6. 按当前显示方向变换索引图，带标记一次性上屏。
     * s_indices 是已经做过 X 轴镜像的 160×120 图（宽×高）。
     * 四种方向都是相对这张"正视图"的绝对变换，互不累积，所以循环 4 次后必然回到原样。 */
    switch (s_disp_mode) {
    case 1:
        /* 顺时针 90°：源 (x,y) → 新 (119-y, x)。新宽=原高=120，新高=原宽=160 */
        for (int y = 0; y < IMG_H; y++) {
            const uint8_t *src = s_indices + (uint32_t)y * IMG_W;
            for (int x = 0; x < IMG_W; x++) {
                s_view_indices[(uint32_t)x * IMG_H + (IMG_H - 1 - y)] = src[x];
            }
        }
        LCD_ShowImage256FitOverlay(LCD_ROT_X0, LCD_ROT_Y0,
                                   IMG_H, IMG_W,           /* 源 120x160 */
                                   DISP_ROT_W, DISP_ROT_H, /* 目标 180x240 */
                                   s_palette, s_view_indices, s_ovl, ovl_cnt);
        break;

    case 2:
        /* 旋转 180°：源 (x,y) → 新 (159-x, 119-y)。尺寸不变 160×120 */
        for (int y = 0; y < IMG_H; y++) {
            const uint8_t *src = s_indices + (uint32_t)y * IMG_W;
            uint8_t *dst = s_view_indices + (uint32_t)(IMG_H - 1 - y) * IMG_W;
            for (int x = 0; x < IMG_W; x++) {
                dst[IMG_W - 1 - x] = src[x];
            }
        }
        LCD_ShowImage256FitOverlay(LCD_IMG_X0, LCD_IMG_Y0,
                                   IMG_W, IMG_H,           /* 源 160x120 */
                                   DISP_W, DISP_H,         /* 目标 240x180 */
                                   s_palette, s_view_indices, s_ovl, ovl_cnt);
        break;

    case 3:
        /* 逆时针 90°：源 (x,y) → 新 (y, 159-x)。新宽=原高=120，新高=原宽=160 */
        for (int y = 0; y < IMG_H; y++) {
            const uint8_t *src = s_indices + (uint32_t)y * IMG_W;
            for (int x = 0; x < IMG_W; x++) {
                s_view_indices[(uint32_t)(IMG_W - 1 - x) * IMG_H + y] = src[x];
            }
        }
        LCD_ShowImage256FitOverlay(LCD_ROT_X0, LCD_ROT_Y0,
                                   IMG_H, IMG_W,           /* 源 120x160 */
                                   DISP_ROT_W, DISP_ROT_H, /* 目标 180x240 */
                                   s_palette, s_view_indices, s_ovl, ovl_cnt);
        break;

    case 0:
    default:
        /* 原样：源 160×120 → 240×180（方案 B，横向拉满，保持 4:3） */
        LCD_ShowImage256FitOverlay(LCD_IMG_X0, LCD_IMG_Y0,
                                   IMG_W, IMG_H,           /* 源 160x120 */
                                   DISP_W, DISP_H,         /* 目标 240x180 */
                                   s_palette, s_indices, s_ovl, ovl_cnt);
        break;
    }
}

static void stage6_on_frame(stage6_ctx_t *ctx)
{
    uint32_t dev_frame_id = stage6_read_le32(ctx->frame_buf + 4);

    ctx->frame_count++;

    for (int i = 0; i < IMG_PIXELS; i++) {
        s_raw_frame[i] = (uint16_t)ctx->frame_buf[HDR_LEN + 2 * i]
                       | (uint16_t)(((uint16_t)ctx->frame_buf[HDR_LEN + 2 * i + 1]) << 8);
    }

    /* 帧尾 +8 是探测器（FPA）温度原始值，测温曲线依赖它。
     * 实测 fpa 每 +1000 counts，同一 raw 算出的温度低约 0.89℃，
     * 而且开机后会随设备升温缓慢爬升（2 分钟约 +400 counts ≈ 0.36℃），
     * 所以必须逐帧刷新，不能只在启动时读一次。 */
    {
        const uint8_t *tail = ctx->frame_buf + HDR_LEN + PAYLOAD_BYTES;
        uint32_t fpa_raw = stage6_read_le32(tail + 8);

        /* 合理区间保护：异常值（比如帧尾数据损坏）不要污染测温 */
        if (fpa_raw >= 5000u && fpa_raw <= 60000u) {
            s_fpa_raw = fpa_raw;
        }
        static uint32_t fpa_logged;
        if (fpa_logged < 3u || (ctx->frame_count % 450u) == 0u) {
            fpa_logged++;
            ESP_LOGI(TAG, "FPA 温度原始值 = %" PRIu32, s_fpa_raw);
        }
    }

    if (!ctx->first_frame_shown) {
        ESP_LOGI(TAG, "========================================");
        ESP_LOGI(TAG, "已读取到第一帧图像，正在上屏显示");
        ESP_LOGI(TAG, "设备帧号=%" PRIu32 ", 帧长=%u bytes", dev_frame_id, FRAME_PERIOD);
        ESP_LOGI(TAG, "========================================");
        stage6_display_frame(s_raw_frame);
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
        /* 采参考期间不刷新屏，避免快门关闭的黑帧闪一下 */
        return;
    }

    /* FFC 完成后用「减法 + 加回均值」校正：
     *   corr = raw - ref + mean(ref)
     * 这一式子与官方 PC 端 magcam.py get_frame() 完全一致：
     *   corr = raw.astype(int32) - ref.astype(int32); return corr + int(ref.mean())
     * 减去 ref 是去掉每像素固定偏差（列固定图案噪声），
     * 加回 mean(ref) 是保持整体量级不变——少了这一步就会全 0 变黑屏。 */
    const uint16_t *disp_src = s_raw_frame;
    if (ctx->ffc_done) {
        int32_t ref_mean = (int32_t)s_ffc_ref_mean;
        for (int i = 0; i < IMG_PIXELS; i++) {
            int32_t v = (int32_t)s_raw_frame[i] - (int32_t)s_ffc_ref[i] + ref_mean;
            if (v < 0) v = 0;
            if (v > 65535) v = 65535;
            s_corr_frame[i] = (uint16_t)v;
        }
        disp_src = s_corr_frame;
    }

    /* 持续上屏：每 DISPLAY_EVERY_N_FRAMES 帧刷新一次。
       统一走 1%~99% 百分位拉伸（与 PC 端 auto_range 一致），避免坏点撑爆量程。 */
    if ((ctx->frame_count % DISPLAY_EVERY_N_FRAMES) == 0) {
        stage6_display_frame(disp_src);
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

static void stage6_feed_stream(stage6_ctx_t *ctx, const uint8_t *data, size_t len)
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
                stage6_on_frame(ctx);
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

static void stage6_stream_task(void *arg)
{
    stage6_ctx_t *ctx = (stage6_ctx_t *)arg;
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

        err = stage6_submit_and_wait(transfer, &ctx->stream_result);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "EP 0x81 传输失败，停止取流: %s", esp_err_to_name(err));
            break;
        }

        if (ctx->stream_result.actual_num_bytes > 0) {
            stage6_feed_stream(ctx, transfer->data_buffer,
                               (size_t)ctx->stream_result.actual_num_bytes);
        }
    }

    usb_host_transfer_free(transfer);
    ctx->stream_stop = true;
}

/* ---------------- USB Host 事件与命令任务 ---------------- */

static void stage6_host_lib_task(void *arg)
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

static void stage6_client_event_cb(const usb_host_client_event_msg_t *event_msg, void *arg)
{
    stage6_ctx_t *ctx = (stage6_ctx_t *)arg;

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

static void stage6_client_events_task(void *arg)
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

static bool stage6_endpoints_exist(const usb_config_desc_t *config_desc)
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

static void stage6_close_device(stage6_ctx_t *ctx, usb_device_handle_t *dev_hdl,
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

static void stage6_probe_device(stage6_ctx_t *ctx, uint8_t dev_addr)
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
        stage6_close_device(ctx, &dev_hdl, false);
        return;
    }

    ESP_LOGI(TAG, "USB 设备: VID=0x%04X PID=0x%04X class=0x%02X/0x%02X/0x%02X",
             dev_desc->idVendor, dev_desc->idProduct,
             dev_desc->bDeviceClass, dev_desc->bDeviceSubClass,
             dev_desc->bDeviceProtocol);

    if (!stage6_is_mag160(dev_desc)) {
        ESP_LOGW(TAG, "不是 MAG160Core，忽略");
        stage6_close_device(ctx, &dev_hdl, false);
        return;
    }

    ESP_LOGI(TAG, "MAG160Core 匹配成功");

    if (usb_host_device_info(dev_hdl, &dev_info) == ESP_OK) {
        ESP_LOGI(TAG, "USB speed=%s", stage6_speed_name(dev_info.speed));
    }

    err = usb_host_get_active_config_descriptor(dev_hdl, &config_desc);
    if (err != ESP_OK || config_desc == NULL) {
        stage6_close_device(ctx, &dev_hdl, false);
        return;
    }

    if (!stage6_endpoints_exist(config_desc)) {
        stage6_close_device(ctx, &dev_hdl, false);
        return;
    }

    err = usb_host_interface_claim(ctx->client_hdl, dev_hdl, 0, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "claim interface 0 失败: %s", esp_err_to_name(err));
        stage6_close_device(ctx, &dev_hdl, false);
        return;
    }
    claimed = true;
    ctx->dev_hdl = dev_hdl;

    /* 先停掉可能存在的旧流 */
    memset(resp, 0, sizeof(resp));
    resp_len = 0;
    err = stage6_cmd(ctx, CMD_STOP_XFER, 0, true, resp, sizeof(resp), &resp_len);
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
        err = stage6_cmd(ctx, CMD_GET_PARAM1, 0, false,
                         resp, sizeof(resp), &resp_len);
        if (err == ESP_OK && resp_len >= 32 &&
            stage6_read_le32(resp) == ACK_GET_PARAM1) {
            width = stage6_read_le32(resp + 20);
            height = stage6_read_le32(resp + 24);
            fps = stage6_read_le32(resp + 28);
            got_param = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(PARAM1_RETRY_DELAY_MS));
    }

    if (!got_param || width != IMG_W || height != IMG_H) {
        ESP_LOGE(TAG, "GetParameter1 失败或分辨率不是 160×120: W=%" PRIu32
                 " H=%" PRIu32, width, height);
        stage6_close_device(ctx, &dev_hdl, claimed);
        return;
    }

    ESP_LOGI(TAG, "摄像头参数: W=%" PRIu32 " H=%" PRIu32 " fps=%" PRIu32,
             width, height, fps);

    /* 清屏，后面只在图像区刷新。
     * 屏可能已经在 stage6_run() 里初始化过（为了显示「无设备」提示），
     * 这里只补初始化，不重复 init —— 重复 init 会让屏闪一下。 */
    if (!s_lcd_ready) {
        ili9341_init();
        s_lcd_ready = true;
    }
    ili9341_fill_screen(0x0000);
    s_mode_dirty = false;
    s_last_portrait = stage6_is_portrait_mode(s_disp_mode);
    stage6_draw_mode_text(s_pal_mode);
    ESP_LOGI(TAG, "ILI9341 已清屏，当前方向 %s；横屏 %dx%d @ (%d,%d)，竖屏 %dx%d @ (%d,%d)",
             stage6_mode_name(s_disp_mode),
             DISP_W, DISP_H, LCD_IMG_X0, LCD_IMG_Y0,
             DISP_ROT_W, DISP_ROT_H, LCD_ROT_X0, LCD_ROT_Y0);
    ESP_LOGI(TAG, "测温表 %dx%d 点（raw %d..%d / fpa %d..%d），校准偏移 %+.1f℃",
             TEMP_RAW_N, TEMP_FPA_N,
             TEMP_RAW_MIN, TEMP_RAW_MIN + (TEMP_RAW_N - 1) * TEMP_RAW_STEP,
             TEMP_FPA_MIN, TEMP_FPA_MIN + (TEMP_FPA_N - 1) * TEMP_FPA_STEP,
             s_temp_off_tenths / 10.0);

    /* 必须先启动 EP 0x81 排空任务，再发 StartTransferImg */
    ctx->stream_stop = false;
    ctx->frame_count = 0;
    ctx->fps_tick = xTaskGetTickCount();
    ctx->fps_frames = 0;
    ctx->ffc_phase = FFC_IDLE;
    ctx->ffc_captured = 0;
    ctx->ffc_done = false;
    ctx->ffc_initial_done = false;
    s_temp_ready = false;
    ctx->first_frame_shown = false;
    ctx->last_ffc_tick = xTaskGetTickCount();
    ctx->in_frame = false;
    ctx->frame_len = 0;
    ctx->magic_shift = 0;

    xTaskCreate(stage6_stream_task, "img_stream", 6144, ctx, 5, NULL);
    vTaskDelay(pdMS_TO_TICKS(20));

    memset(resp, 0, sizeof(resp));
    resp_len = 0;
    err = stage6_cmd(ctx, CMD_START_XFER, 0, true, resp, sizeof(resp), &resp_len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "StartTransferImg 失败: %s", esp_err_to_name(err));
        stage6_close_device(ctx, &dev_hdl, claimed);
        return;
    }

    ESP_LOGI(TAG, "图像流已启动，等待第一帧...");
}

/* ---------------- 主客户端任务 ---------------- */

static void stage6_client_task(void *arg)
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

    stage6_init_palette();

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

    xTaskCreate(stage6_host_lib_task, "usb_host_daemon", 4096, NULL, 5, NULL);

    usb_host_client_config_t client_config;
    memset(&client_config, 0, sizeof(client_config));
    client_config.is_synchronous = false;
    client_config.max_num_event_msg = 8;
    client_config.async.client_event_callback = stage6_client_event_cb;
    client_config.async.callback_arg = &s_ctx;

    err = usb_host_client_register(&client_config, &s_ctx.client_hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_client_register 失败: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    xTaskCreate(stage6_client_events_task, "usb_client_events", 4096, NULL, 5, NULL);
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

            /* 显示「无设备」提示。
             * 必须先等刷图任务退出再动 SPI —— SPI 平时由 img_stream 任务独占，
             * 两个任务同时发数据会让屏花掉。13fps 下一帧约 77ms，等 120ms 足够
             * 让它跑完手上这一帧并退出循环。 */
            vTaskDelay(pdMS_TO_TICKS(120));
            stage6_screen_no_device();
            ESP_LOGI(TAG, "已显示「无设备 / 请插入设备」提示");
        }

        if (bits & EV_NEW_DEV) {
            stage6_probe_device(&s_ctx, s_ctx.pending_addr);
        }

        if ((bits & EV_FFC_CLOSE) && s_ctx.dev_hdl != NULL &&
            s_ctx.ffc_phase == FFC_IDLE) {
            uint8_t resp[PARAM1_RESPONSE_BYTES];
            size_t resp_len = 0;

            ESP_LOGI(TAG, "FFC：关闭快门，等待稳定...");
            s_temp_ready = false;    /* 快门已关，画面全黑，温度暂时无意义 */
            err = stage6_cmd(&s_ctx, CMD_SET_SHUTTER, 0, false,
                             resp, sizeof(resp), &resp_len);
            if (err == ESP_OK) {
                /* 官方 PC 端 trigger_ffc(settle=0.4)：关快门后等 0.4 秒，
                 * 让快门机械动作到位、传感器输出稳定，再开始采参考帧。
                 * 少了这个等待会采到过渡帧，参考值虚高，校正后全黑。 */
                vTaskDelay(pdMS_TO_TICKS(400));
                memset(s_ffc_sum, 0, sizeof(s_ffc_sum));
                s_ctx.ffc_captured = 0;
                s_ctx.ffc_phase = FFC_CAPTURING;
                ESP_LOGI(TAG, "FFC：快门已关，开始采集 %d 帧参考", FFC_CAPTURE_FRAMES);
            } else {
                ESP_LOGE(TAG, "FFC 关快门失败: %s", esp_err_to_name(err));
            }
        }

        if ((bits & EV_FFC_OPEN) && s_ctx.dev_hdl != NULL &&
            s_ctx.ffc_phase == FFC_CAPTURING) {
            uint8_t resp[PARAM1_RESPONSE_BYTES];
            size_t resp_len = 0;

            /* 先算参考帧和它的均值，再开快门 */
            uint64_t sum = 0;
            for (int i = 0; i < IMG_PIXELS; i++) {
                s_ffc_ref[i] = (uint16_t)(s_ffc_sum[i] / FFC_CAPTURE_FRAMES);
                sum += s_ffc_ref[i];
            }
            s_ffc_ref_mean = (uint32_t)(sum / IMG_PIXELS);

            ESP_LOGI(TAG, "FFC：参考帧均值=%" PRIu32 "，打开快门...", s_ffc_ref_mean);
            err = stage6_cmd(&s_ctx, CMD_SET_SHUTTER, 1, false,
                             resp, sizeof(resp), &resp_len);
            if (err == ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(400));   /* 等快门完全打开再恢复正常显示 */
                s_ctx.ffc_phase = FFC_IDLE;
                s_ctx.ffc_done = true;
                s_temp_ready = true;      /* 校正完成，温度读数可信，开始显示标记 */
                s_ctx.last_ffc_tick = xTaskGetTickCount();
                ESP_LOGI(TAG, "FFC 完成，开始显示校正后画面");
            } else {
                ESP_LOGE(TAG, "FFC 开快门失败: %s", esp_err_to_name(err));
                s_ctx.ffc_phase = FFC_IDLE;
            }
        }
    }
}

void stage6_run(void)
{
    ESP_LOGI(TAG, "创建阶段 6 任务");

    /* 先把上次的显示方向读出来：后面点屏时要按它决定图像区和文字位置 */
    stage6_nvs_init();
    stage6_load_disp_mode();
    stage6_load_temp_offset();
    stage6_cal_init();          /* 两点标定参数（编译期常量），必须在任何温度换算之前 */

    /* 点屏并显示「无设备」提示。
     *
     * 为什么放在这里而不是等 USB 枚举成功：摄像头没插时屏幕不能空着——
     * 用户看到白屏或花屏会以为是板子坏了，实际只是没接设备。
     * 屏幕初始化不依赖 USB，可以安全地在建任务之前做。
     *
     * 摄像头一接上，probe 流程会清屏并开始刷图，提示被图像整块覆盖。 */
    ili9341_init();
    s_lcd_ready = true;
    stage6_screen_no_device();
    ESP_LOGI(TAG, "已点屏，显示「无设备 / 请插入设备」，等待摄像头接入");

    /* 按键先初始化：不依赖 USB，摄像头没插也能响应 */
    stage6_keys_init();
    BaseType_t kok = xTaskCreate(stage6_key_task, "stage6_keys", 3072,
                                 NULL, 4, NULL);
    if (kok != pdPASS) {
        ESP_LOGE(TAG, "创建按键任务失败");
    }

    BaseType_t ok = xTaskCreate(stage6_client_task, "stage6_client", 8192,
                                NULL, 5, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建 stage6_client 任务失败");
    }
}
