#ifndef STAGE3_H
#define STAGE3_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 阶段 3 入口：启动 MAG160Core 图像流、帧同步、FFC，并把首帧显示到 ILI9341。
 *
 * 本函数只创建后台任务，随后立即返回。
 */
void stage3_run(void);

#ifdef __cplusplus
}
#endif

#endif /* STAGE3_H */
