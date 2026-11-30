#ifndef STAGE5_H
#define STAGE5_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 阶段 5 入口：在阶段 4.1（240×180 铁红伪彩 + 模式标注）基础上，
 *        加三个独立按键切换调色板：
 *          GPIO2  -> 铁红 ironbow
 *          GPIO47 -> 彩虹 jet
 *          GPIO48 -> 白热 hot
 *        接法为 GPIO—按键—GND，内部上拉，无需外部电阻。
 *
 * 本函数只创建后台任务，随后立即返回。
 */
void stage5_run(void);

#ifdef __cplusplus
}
#endif

#endif /* STAGE5_H */
