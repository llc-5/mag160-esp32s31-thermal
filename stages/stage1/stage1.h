#ifndef STAGE1_H
#define STAGE1_H

/* 阶段 1：ILI9341 屏硬件自检
 * 上电后循环闪 红 → 绿 → 蓝，用来确认 SPI 接线和屏初始化是否正常。
 */
void stage1_run(void);

#endif
