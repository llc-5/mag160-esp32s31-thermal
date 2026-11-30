#ifndef STAGE4_1_H
#define STAGE4_1_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 阶段 4.1 入口：在阶段 4（正式铁红伪彩）基础上把画面放大到 240x180，
 *        并在上方空白区显示当前调色板模式名（阶段 4.1 固定「铁红」）。
 *
 * 本函数只创建后台任务，随后立即返回。
 */
void stage4_1_run(void);

#ifdef __cplusplus
}
#endif

#endif /* STAGE4_1_H */
