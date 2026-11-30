#ifndef STAGE2_H
#define STAGE2_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 阶段 2 入口：USB Host 枚举 MAG160Core，并读取 GetParameter1。
 *
 * 本函数只负责创建 USB Host 后台任务，随后立即返回。
 * 枚举结果和参数通过串口日志输出。
 */
void stage2_run(void);

#ifdef __cplusplus
}
#endif

#endif /* STAGE2_H */
