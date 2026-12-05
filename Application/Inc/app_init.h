/**
  * @file    app_init.h
  * @brief   应用层统一初始化入口。
  * @note    在 main.c 的 USER CODE BEGIN 2 区块内、osKernelStart() 之前调用。
  */
#ifndef APP_INIT_H
#define APP_INIT_H

/** 调度器启动前完成：全局状态、BSP 外设、设备驱动初始化。 */
void App_Init(void);

#endif /* APP_INIT_H */
