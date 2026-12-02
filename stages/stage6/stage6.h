#ifndef STAGE6_H
#define STAGE6_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 阶段 6 入口：热成像实时上屏 + 最高温/最低温标注。
 *
 *        功能包含：USB 取流、FFC、三套伪彩调色板、四向显示切换、NVS 记忆、
 *        极值十字标记与 0.1℃ 数字、无设备提示。
 *        按键接法为 GPIO—按键—GND，内部上拉，无需外部电阻：
 *          GPIO2  -> 铁红 ironbow
 *          GPIO47 -> 彩虹 jet
 *          GPIO48 -> 白热 hot
 *          GPIO49 -> 方向循环
 *
 * 本函数只创建后台任务，随后立即返回。
 */
void stage6_run(void);

#ifdef __cplusplus
}
#endif

#endif /* STAGE6_H */
