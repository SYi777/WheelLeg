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
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "INS_task.h"
#include "Leg_Tasks.h"
#include "RobotState.h"
#include "slip_detect.h"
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
osThreadId_t INSTaskHandle;
const osThreadAttr_t INSTask_attributes = {
	.name = "INS_task",
	.stack_size = 2048,
	.priority = (osPriority_t) osPriorityHigh,
};

osThreadId_t LLegTaskHandle;
const osThreadAttr_t LLegTask_attributes = {
	.name = "Balance_L",
	.stack_size = 4096,
	.priority = (osPriority_t) osPriorityHigh,
};

osThreadId_t RLegTaskHandle;
const osThreadAttr_t RLegTask_attributes = {
	.name = "Balance_R",
	.stack_size = 4096,
	.priority = (osPriority_t) osPriorityHigh,
};

osThreadId_t StateTaskHandle;
const osThreadAttr_t StateTask_attributes = {
	.name = "RobotState",
	.stack_size = 1024,
	.priority = (osPriority_t) osPriorityAboveNormal,
};

osThreadId_t SlipDetectTaskHandle;
const osThreadAttr_t SlipDetectTask_attributes = {
	.name = "SlipDetect_task",
	.stack_size = 2048,
	.priority = (osPriority_t) osPriorityAboveNormal,
};

/* Both legs are controlled by LLegTaskHandle in one 1 ms frame. */
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void INS_task(void *argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* adxd semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  INSTaskHandle = osThreadNew(INS_task , NULL, &INSTask_attributes);
  LLegTaskHandle = osThreadNew(LLeg_task, NULL, &LLegTask_attributes);
  RLegTaskHandle = osThreadNew(RLeg_task, NULL, &RLegTask_attributes);
  StateTaskHandle = osThreadNew(RobotTotalState_Task, NULL, &StateTask_attributes);
  SlipDetectTaskHandle = osThreadNew(SlipDetect_task, NULL, &SlipDetectTask_attributes);
  /* The paired control task owns all leg and wheel commands. */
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
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1000);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void INS_task(void *argument)
{
	INS_Init();
    uint32_t next_wake = osKernelGetTickCount();
    uint32_t period = osKernelGetTickFreq() / 1000U;
    if (period == 0U) period = 1U;
    while (1)
    {
        INS_Task();
        next_wake += period;
        if ((int32_t)(next_wake - osKernelGetTickCount()) <= 0)
            next_wake = osKernelGetTickCount() + period;
        osDelayUntil(next_wake);
    }
}
/* USER CODE END Application */

