/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ImuTask */
osThreadId_t ImuTaskHandle;
const osThreadAttr_t ImuTask_attributes = {
  .name = "ImuTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for PressureTask */
osThreadId_t PressureTaskHandle;
const osThreadAttr_t PressureTask_attributes = {
  .name = "PressureTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh6,
};
/* Definitions for MoveTask */
osThreadId_t MoveTaskHandle;
const osThreadAttr_t MoveTask_attributes = {
  .name = "MoveTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityRealtime3,
};
/* Definitions for ControlTask */
osThreadId_t ControlTaskHandle;
const osThreadAttr_t ControlTask_attributes = {
  .name = "ControlTask",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityNormal7,
};
/* Definitions for RemoteTask */
osThreadId_t RemoteTaskHandle;
const osThreadAttr_t RemoteTask_attributes = {
  .name = "RemoteTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal1,
};
/* Definitions for HostTask */
osThreadId_t HostTaskHandle;
const osThreadAttr_t HostTask_attributes = {
  .name = "HostTask",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityHigh1,
};
/* Definitions for ServoTask */
osThreadId_t ServoTaskHandle;
const osThreadAttr_t ServoTask_attributes = {
  .name = "ServoTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal4,
};
/* Definitions for LedTask */
osThreadId_t LedTaskHandle;
const osThreadAttr_t LedTask_attributes = {
  .name = "LedTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow1,
};
/* Definitions for LedOutTask */
osThreadId_t LedOutTaskHandle;
const osThreadAttr_t LedOutTask_attributes = {
  .name = "LedOutTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal3,
};
/* Definitions for AnoReceiveTask */
osThreadId_t AnoReceiveTaskHandle;
const osThreadAttr_t AnoReceiveTask_attributes = {
  .name = "AnoReceiveTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityHigh1,
};
/* Definitions for AnoWriteTask */
osThreadId_t AnoWriteTaskHandle;
const osThreadAttr_t AnoWriteTask_attributes = {
  .name = "AnoWriteTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal5,
};
/* Definitions for AnoSendTask */
osThreadId_t AnoSendTaskHandle;
const osThreadAttr_t AnoSendTask_attributes = {
  .name = "AnoSendTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for StartNetSendTask */
osThreadId_t StartNetSendTaskHandle;
const osThreadAttr_t StartNetSendTask_attributes = {
  .name = "StartNetSendTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal2,
};
/* Definitions for ImuMessageQueue */
osMessageQueueId_t ImuMessageQueueHandle;
const osMessageQueueAttr_t ImuMessageQueue_attributes = {
  .name = "ImuMessageQueue"
};
/* Definitions for PressureMessageQueue */
osMessageQueueId_t PressureMessageQueueHandle;
const osMessageQueueAttr_t PressureMessageQueue_attributes = {
  .name = "PressureMessageQueue"
};
/* Definitions for RovControlQueue */
osMessageQueueId_t RovControlQueueHandle;
const osMessageQueueAttr_t RovControlQueue_attributes = {
  .name = "RovControlQueue"
};
/* Definitions for RovStatusQueue */
osMessageQueueId_t RovStatusQueueHandle;
const osMessageQueueAttr_t RovStatusQueue_attributes = {
  .name = "RovStatusQueue"
};
/* Definitions for SbusMessageQueue */
osMessageQueueId_t SbusMessageQueueHandle;
const osMessageQueueAttr_t SbusMessageQueue_attributes = {
  .name = "SbusMessageQueue"
};
/* Definitions for HostMessageQueue */
osMessageQueueId_t HostMessageQueueHandle;
const osMessageQueueAttr_t HostMessageQueue_attributes = {
  .name = "HostMessageQueue"
};
/* Definitions for AnoRemoteRxQueue */
osMessageQueueId_t AnoRemoteRxQueueHandle;
const osMessageQueueAttr_t AnoRemoteRxQueue_attributes = {
  .name = "AnoRemoteRxQueue"
};
/* Definitions for RadarMessageQueue */
osMessageQueueId_t RadarMessageQueueHandle;
const osMessageQueueAttr_t RadarMessageQueue_attributes = {
  .name = "RadarMessageQueue"
};
/* Definitions for Usart1Queue */
osMessageQueueId_t Usart1QueueHandle;
const osMessageQueueAttr_t Usart1Queue_attributes = {
  .name = "Usart1Queue"
};
/* Definitions for Usart2Queue */
osMessageQueueId_t Usart2QueueHandle;
const osMessageQueueAttr_t Usart2Queue_attributes = {
  .name = "Usart2Queue"
};
/* Definitions for Usart3Queue */
osMessageQueueId_t Usart3QueueHandle;
const osMessageQueueAttr_t Usart3Queue_attributes = {
  .name = "Usart3Queue"
};
/* Definitions for Usart6Queue */
osMessageQueueId_t Usart6QueueHandle;
const osMessageQueueAttr_t Usart6Queue_attributes = {
  .name = "Usart6Queue"
};
/* Definitions for netSdk1TxQueue */
osMessageQueueId_t netSdk1TxQueueHandle;
const osMessageQueueAttr_t netSdk1TxQueue_attributes = {
  .name = "netSdk1TxQueue"
};
/* Definitions for netSdk2TxQueue */
osMessageQueueId_t netSdk2TxQueueHandle;
const osMessageQueueAttr_t netSdk2TxQueue_attributes = {
  .name = "netSdk2TxQueue"
};
/* Definitions for netAnoRxQueueRX */
osMessageQueueId_t netAnoRxQueueRXHandle;
const osMessageQueueAttr_t netAnoRxQueueRX_attributes = {
  .name = "netAnoRxQueueRX"
};
/* Definitions for netSdk1RxQueueRX */
osMessageQueueId_t netSdk1RxQueueRXHandle;
const osMessageQueueAttr_t netSdk1RxQueueRX_attributes = {
  .name = "netSdk1RxQueueRX"
};
/* Definitions for netRemoteRxQueueRX */
osMessageQueueId_t netRemoteRxQueueRXHandle;
const osMessageQueueAttr_t netRemoteRxQueueRX_attributes = {
  .name = "netRemoteRxQueueRX"
};
/* Definitions for netSdk2RxQueueRX */
osMessageQueueId_t netSdk2RxQueueRXHandle;
const osMessageQueueAttr_t netSdk2RxQueueRX_attributes = {
  .name = "netSdk2RxQueueRX"
};
/* Definitions for netGroundRxQueueRX */
osMessageQueueId_t netGroundRxQueueRXHandle;
const osMessageQueueAttr_t netGroundRxQueueRX_attributes = {
  .name = "netGroundRxQueueRX"
};
/* Definitions for netRemoteTxQueue */
osMessageQueueId_t netRemoteTxQueueHandle;
const osMessageQueueAttr_t netRemoteTxQueue_attributes = {
  .name = "netRemoteTxQueue"
};
/* Definitions for netAnoTxQueue */
osMessageQueueId_t netAnoTxQueueHandle;
const osMessageQueueAttr_t netAnoTxQueue_attributes = {
  .name = "netAnoTxQueue"
};
/* Definitions for netGroundTxQueue */
osMessageQueueId_t netGroundTxQueueHandle;
const osMessageQueueAttr_t netGroundTxQueue_attributes = {
  .name = "netGroundTxQueue"
};
/* Definitions for pid_mutex */
osMutexId_t pid_mutexHandle;
const osMutexAttr_t pid_mutex_attributes = {
  .name = "pid_mutex"
};
/* Definitions for wiz_mutex */
osMutexId_t wiz_mutexHandle;
const osMutexAttr_t wiz_mutex_attributes = {
  .name = "wiz_mutex"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
extern void ImuTaskFunction(void *argument);
extern void PressureTaskFunction(void *argument);
extern void MoveTaskFunction(void *argument);
extern void ControlTask_Function(void *argument);
extern void RemoteTaskFunction(void *argument);
extern void HostTaskFunction(void *argument);
extern void ServoTaskFunction(void *argument);
extern void LedTaskFunction(void *argument);
extern void LedOutTaskFunction(void *argument);
extern void AnoReceiveTaskFunction(void *argument);
extern void AnoWriteTaskFunction(void *argument);
extern void AnoSendTaskFunction(void *argument);
extern void StartNetSendTaskFunction(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 1 */
/* Functions needed when configGENERATE_RUN_TIME_STATS is on */
__weak void configureTimerForRunTimeStats(void)
{

}

__weak unsigned long getRunTimeCounterValue(void)
{
return 0;
}
/* USER CODE END 1 */

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails.
   pvPortMalloc() is called internally by the kernel whenever a task, queue,
   timer or semaphore is created. It is also called by various parts of the
   demo application. If heap_1.c or heap_2.c are used, then the size of the
   heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
   FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
   to query the size of free heap space that remains (although it does not
   provide information on how the remaining heap might be fragmented). */
}
/* USER CODE END 5 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of pid_mutex */
  pid_mutexHandle = osMutexNew(&pid_mutex_attributes);

  /* creation of wiz_mutex */
  wiz_mutexHandle = osMutexNew(&wiz_mutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of ImuMessageQueue */
  ImuMessageQueueHandle = osMessageQueueNew (1, 16, &ImuMessageQueue_attributes);

  /* creation of PressureMessageQueue */
  PressureMessageQueueHandle = osMessageQueueNew (1, 16, &PressureMessageQueue_attributes);

  /* creation of RovControlQueue */
  RovControlQueueHandle = osMessageQueueNew (1, 52, &RovControlQueue_attributes);

  /* creation of RovStatusQueue */
  RovStatusQueueHandle = osMessageQueueNew (1, 80, &RovStatusQueue_attributes);

  /* creation of SbusMessageQueue */
  SbusMessageQueueHandle = osMessageQueueNew (1, 34, &SbusMessageQueue_attributes);

  /* creation of HostMessageQueue */
  HostMessageQueueHandle = osMessageQueueNew (1, 11, &HostMessageQueue_attributes);

  /* creation of AnoRemoteRxQueue */
  AnoRemoteRxQueueHandle = osMessageQueueNew (1, 32, &AnoRemoteRxQueue_attributes);

  /* creation of RadarMessageQueue */
  RadarMessageQueueHandle = osMessageQueueNew (1, 16, &RadarMessageQueue_attributes);

  /* creation of Usart1Queue */
  Usart1QueueHandle = osMessageQueueNew (1, 201, &Usart1Queue_attributes);

  /* creation of Usart2Queue */
  Usart2QueueHandle = osMessageQueueNew (3, 201, &Usart2Queue_attributes);

  /* creation of Usart3Queue */
  Usart3QueueHandle = osMessageQueueNew (3, 201, &Usart3Queue_attributes);

  /* creation of Usart6Queue */
  Usart6QueueHandle = osMessageQueueNew (3, 201, &Usart6Queue_attributes);

  /* creation of netSdk1TxQueue */
  netSdk1TxQueueHandle = osMessageQueueNew (5, 130, &netSdk1TxQueue_attributes);

  /* creation of netSdk2TxQueue */
  netSdk2TxQueueHandle = osMessageQueueNew (5, 130, &netSdk2TxQueue_attributes);

  /* creation of netAnoRxQueueRX */
  netAnoRxQueueRXHandle = osMessageQueueNew (2, 520, &netAnoRxQueueRX_attributes);

  /* creation of netSdk1RxQueueRX */
  netSdk1RxQueueRXHandle = osMessageQueueNew (2, 520, &netSdk1RxQueueRX_attributes);

  /* creation of netRemoteRxQueueRX */
  netRemoteRxQueueRXHandle = osMessageQueueNew (2, 520, &netRemoteRxQueueRX_attributes);

  /* creation of netSdk2RxQueueRX */
  netSdk2RxQueueRXHandle = osMessageQueueNew (2, 520, &netSdk2RxQueueRX_attributes);

  /* creation of netGroundRxQueueRX */
  netGroundRxQueueRXHandle = osMessageQueueNew (2, 520, &netGroundRxQueueRX_attributes);

  /* creation of netRemoteTxQueue */
  netRemoteTxQueueHandle = osMessageQueueNew (5, 130, &netRemoteTxQueue_attributes);

  /* creation of netAnoTxQueue */
  netAnoTxQueueHandle = osMessageQueueNew (5, 130, &netAnoTxQueue_attributes);

  /* creation of netGroundTxQueue */
  netGroundTxQueueHandle = osMessageQueueNew (5, 130, &netGroundTxQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of ImuTask */
  ImuTaskHandle = osThreadNew(ImuTaskFunction, NULL, &ImuTask_attributes);

  /* creation of PressureTask */
  PressureTaskHandle = osThreadNew(PressureTaskFunction, NULL, &PressureTask_attributes);

  /* creation of MoveTask */
  MoveTaskHandle = osThreadNew(MoveTaskFunction, NULL, &MoveTask_attributes);

  /* creation of ControlTask */
  ControlTaskHandle = osThreadNew(ControlTask_Function, NULL, &ControlTask_attributes);

  /* creation of RemoteTask */
  RemoteTaskHandle = osThreadNew(RemoteTaskFunction, NULL, &RemoteTask_attributes);

  /* creation of HostTask */
  HostTaskHandle = osThreadNew(HostTaskFunction, NULL, &HostTask_attributes);

  /* creation of ServoTask */
  ServoTaskHandle = osThreadNew(ServoTaskFunction, NULL, &ServoTask_attributes);

  /* creation of LedTask */
  LedTaskHandle = osThreadNew(LedTaskFunction, NULL, &LedTask_attributes);

  /* creation of LedOutTask */
  LedOutTaskHandle = osThreadNew(LedOutTaskFunction, NULL, &LedOutTask_attributes);

  /* creation of AnoReceiveTask */
  AnoReceiveTaskHandle = osThreadNew(AnoReceiveTaskFunction, NULL, &AnoReceiveTask_attributes);

  /* creation of AnoWriteTask */
  AnoWriteTaskHandle = osThreadNew(AnoWriteTaskFunction, NULL, &AnoWriteTask_attributes);

  /* creation of AnoSendTask */
  AnoSendTaskHandle = osThreadNew(AnoSendTaskFunction, NULL, &AnoSendTask_attributes);

  /* creation of StartNetSendTask */
  StartNetSendTaskHandle = osThreadNew(StartNetSendTaskFunction, NULL, &StartNetSendTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

