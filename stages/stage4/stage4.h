#ifndef STAGE4_H
#define STAGE4_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 阶段 4 入口：启动 MAG160Core 图像流、帧同步、FFC，
 *        并以正式铁红（ironbow）伪彩在 ILI9341 上居中 1:1 实时显示。
 *
 * 本函数只创建后台任务，随后立即返回。
 */
void stage4_run(void);

#ifdef __cplusplus
}
#endif

#endif /* STAGE4_H */
