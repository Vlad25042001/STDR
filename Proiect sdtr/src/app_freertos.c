/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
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
#include "cmsis_os2.h"
#include "FreeRTOS.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint32_t distance_cm;
  uint32_t echo_us;
  uint32_t threshold_cm;
  uint32_t measure_us;
  uint8_t valid;
  uint8_t near;
} DistanceMessage_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DISTANCE_THRESHOLD_CM    20U
#define DISTANCE_INVALID_CM      0xFFFFFFFFU
#define ECHO_TIMEOUT_US          30000U
#define TRIG_PULSE_US            10U
#define SENSOR_PERIOD_MS         200U
#define COMM_LINE_MAX            64U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static volatile uint32_t current_distance_cm = 0U;
static volatile uint32_t current_echo_us = 0U;
static volatile uint32_t threshold_cm = DISTANCE_THRESHOLD_CM;
static volatile uint32_t last_measure_us = 0U;
static volatile uint32_t last_response_cycles = 0U;
static volatile uint32_t last_response_us = 0U;
static volatile uint32_t t_signal_cycles = 0U;
static volatile uint8_t measurement_valid = 0U;
static volatile uint8_t object_near = 0U;
static volatile uint8_t stream_enabled = 1U;
static osMessageQueueId_t distanceQueueHandle;
static const osMessageQueueAttr_t distanceQueue_attributes = {
  .name = "distanceQueue"
};

/* USER CODE END Variables */
/* Definitions for LedTask */
osThreadId_t LedTaskHandle;
const osThreadAttr_t LedTask_attributes = {
  .name = "LedTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 256 * 4
};
/* Definitions for DebugTask */
osThreadId_t DebugTaskHandle;
const osThreadAttr_t DebugTask_attributes = {
  .name = "DebugTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};
/* Definitions for distanceMutex */
osMutexId_t distanceMutexHandle;
const osMutexAttr_t distanceMutex_attributes = {
  .name = "distanceMutex"
};
/* Definitions for distanceSem */
osSemaphoreId_t distanceSemHandle;
const osSemaphoreAttr_t distanceSem_attributes = {
  .name = "distanceSem"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void DWT_Init(void);
static void delay_us(uint32_t us);
static uint32_t us_to_cycles(uint32_t us);
static uint32_t cycles_to_us(uint32_t cycles);
static uint32_t ultrasonic_read_cm(uint32_t *echo_time_us);
static void Comm_Send(const char *text);
static void Comm_SendStatus(void);
static void Comm_ProcessCommand(char *cmd);
static void Comm_PollRx(void);

/* USER CODE END FunctionPrototypes */

void StartLedTask(void *argument);
void StartSensorTask(void *argument);
void StartDebugTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  DWT_Init();

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of distanceMutex */
  distanceMutexHandle = osMutexNew(&distanceMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of distanceSem */
  distanceSemHandle = osSemaphoreNew(1, 0, &distanceSem_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  distanceQueueHandle = osMessageQueueNew(4U, sizeof(DistanceMessage_t), &distanceQueue_attributes);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of LedTask */
  LedTaskHandle = osThreadNew(StartLedTask, NULL, &LedTask_attributes);

  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);

  /* creation of DebugTask */
  DebugTaskHandle = osThreadNew(StartDebugTask, NULL, &DebugTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartLedTask */
/**
  * @brief  Function implementing the LedTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartLedTask */
void StartLedTask(void *argument)
{
  /* USER CODE BEGIN StartLedTask */
  for(;;)
  {
    if (osSemaphoreAcquire(distanceSemHandle, osWaitForever) == osOK)
    {
      uint8_t local_valid = 0U;
      uint8_t local_near = 0U;
      uint32_t local_t0 = 0U;

      if (osMutexAcquire(distanceMutexHandle, osWaitForever) == osOK)
      {
        local_valid = measurement_valid;
        local_near = object_near;
        local_t0 = t_signal_cycles;
        osMutexRelease(distanceMutexHandle);
      }

      uint32_t response_cycles = DWT->CYCCNT - local_t0;
      uint32_t response_us = cycles_to_us(response_cycles);

      if (osMutexAcquire(distanceMutexHandle, osWaitForever) == osOK)
      {
        last_response_cycles = response_cycles;
        last_response_us = response_us;
        osMutexRelease(distanceMutexHandle);
      }

      if ((local_valid != 0U) && (local_near != 0U))
      {
        BSP_LED_On(LED_RED);
        BSP_LED_Off(LED_GREEN);
      }
      else if (local_valid != 0U)
      {
        BSP_LED_Off(LED_RED);
        BSP_LED_On(LED_GREEN);
      }
      else
      {
        BSP_LED_Off(LED_RED);
        BSP_LED_Off(LED_GREEN);
      }
    }
  }
  /* USER CODE END StartLedTask */
}

/* USER CODE BEGIN Header_StartSensorTask */
/**
* @brief Function implementing the SensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
  /* USER CODE BEGIN StartSensorTask */
  osDelay(100U);

  for(;;)
  {
    uint32_t echo_us = 0U;
    uint32_t local_threshold = DISTANCE_THRESHOLD_CM;
    uint32_t t0 = DWT->CYCCNT;
    uint32_t distance_cm = ultrasonic_read_cm(&echo_us);
    uint32_t measure_us = cycles_to_us(DWT->CYCCNT - t0);
    uint8_t valid = (distance_cm != DISTANCE_INVALID_CM) ? 1U : 0U;

    if (osMutexAcquire(distanceMutexHandle, osWaitForever) == osOK)
    {
      local_threshold = threshold_cm;
      osMutexRelease(distanceMutexHandle);
    }

    uint8_t near = ((valid != 0U) && (distance_cm <= local_threshold)) ? 1U : 0U;

    if (osMutexAcquire(distanceMutexHandle, osWaitForever) == osOK)
    {
      current_distance_cm = distance_cm;
      current_echo_us = echo_us;
      last_measure_us = measure_us;
      measurement_valid = valid;
      object_near = near;
      t_signal_cycles = DWT->CYCCNT;
      osMutexRelease(distanceMutexHandle);
    }

    DistanceMessage_t msg = {
      .distance_cm = distance_cm,
      .echo_us = echo_us,
      .threshold_cm = local_threshold,
      .measure_us = measure_us,
      .valid = valid,
      .near = near
    };

    if (distanceQueueHandle != NULL)
    {
      (void)osMessageQueuePut(distanceQueueHandle, &msg, 0U, 0U);
    }

    osSemaphoreRelease(distanceSemHandle);
    BSP_LED_Toggle(LED_BLUE);
    osDelay(SENSOR_PERIOD_MS);
  }
  /* USER CODE END StartSensorTask */
}

/* USER CODE BEGIN Header_StartDebugTask */
/**
* @brief Function implementing the DebugTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDebugTask */
void StartDebugTask(void *argument)
{
  /* USER CODE BEGIN StartDebugTask */
  printf("\r\nNUCLEO-WL55JC1 ultrasonic distance RTOS project started\r\n");
  printf("Threshold: %lu cm\r\n", (unsigned long)threshold_cm);
  Comm_Send("\r\nSTM32 distance controller ready\r\n");
  Comm_Send("Commands: STATUS, GET, THR <cm>, STREAM ON, STREAM OFF, HELP\r\n");

  for(;;)
  {
    uint32_t distance_cm = 0U;
    uint32_t echo_us = 0U;
    uint32_t threshold = 0U;
    uint32_t measure_us = 0U;
    uint32_t response_cycles = 0U;
    uint32_t response_us = 0U;
    uint8_t valid = 0U;
    uint8_t near = 0U;

    if (osMutexAcquire(distanceMutexHandle, osWaitForever) == osOK)
    {
      distance_cm = current_distance_cm;
      echo_us = current_echo_us;
      threshold = threshold_cm;
      measure_us = last_measure_us;
      response_cycles = last_response_cycles;
      response_us = last_response_us;
      valid = measurement_valid;
      near = object_near;
      osMutexRelease(distanceMutexHandle);
    }

    if (valid != 0U)
    {
      printf("DIST=%lu cm, ECHO=%lu us, THR=%lu cm, NEAR=%u, MEAS=%lu us, RT=%lu cycles (%lu us)\r\n",
             (unsigned long)distance_cm,
             (unsigned long)echo_us,
             (unsigned long)threshold,
             (unsigned int)near,
             (unsigned long)measure_us,
             (unsigned long)response_cycles,
             (unsigned long)response_us);
    }
    else
    {
      printf("DIST=ERR, THR=%lu cm, MEAS=%lu us, RT=%lu cycles (%lu us)\r\n",
             (unsigned long)threshold,
             (unsigned long)measure_us,
             (unsigned long)response_cycles,
             (unsigned long)response_us);
    }

    Comm_PollRx();

    for (uint32_t i = 0U; i < 50U; i++)
    {
      DistanceMessage_t queued_msg;

      if ((distanceQueueHandle != NULL) &&
          (osMessageQueueGet(distanceQueueHandle, &queued_msg, NULL, 0U) == osOK) &&
          (stream_enabled != 0U))
      {
        Comm_SendStatus();
      }

      Comm_PollRx();
      osDelay(20U);
    }
  }
  /* USER CODE END StartDebugTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t us_to_cycles(uint32_t us)
{
  uint32_t cycles_per_us = SystemCoreClock / 1000000U;

  if (cycles_per_us == 0U)
  {
    cycles_per_us = 1U;
  }

  return us * cycles_per_us;
}

static uint32_t cycles_to_us(uint32_t cycles)
{
  if (SystemCoreClock == 0U)
  {
    return 0U;
  }

  return (uint32_t)(((uint64_t)cycles * 1000000ULL) / SystemCoreClock);
}

static void delay_us(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = us_to_cycles(us);

  while ((uint32_t)(DWT->CYCCNT - start) < ticks)
  {
  }
}

static uint32_t ultrasonic_read_cm(uint32_t *echo_time_us)
{
  uint32_t timeout_ticks = us_to_cycles(ECHO_TIMEOUT_US);
  uint32_t wait_start = 0U;
  uint32_t pulse_start = 0U;
  uint32_t pulse_cycles = 0U;
  uint32_t pulse_us = 0U;

  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
  delay_us(2U);
  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_SET);
  delay_us(TRIG_PULSE_US);
  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);

  wait_start = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) == GPIO_PIN_RESET)
  {
    if ((uint32_t)(DWT->CYCCNT - wait_start) > timeout_ticks)
    {
      *echo_time_us = 0U;
      return DISTANCE_INVALID_CM;
    }
  }

  pulse_start = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) == GPIO_PIN_SET)
  {
    if ((uint32_t)(DWT->CYCCNT - pulse_start) > timeout_ticks)
    {
      *echo_time_us = 0U;
      return DISTANCE_INVALID_CM;
    }
  }

  pulse_cycles = DWT->CYCCNT - pulse_start;
  pulse_us = cycles_to_us(pulse_cycles);
  *echo_time_us = pulse_us;

  return pulse_us / 58U;
}

static void Comm_Send(const char *text)
{
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

static void Comm_SendStatus(void)
{
  char line[96];
  uint32_t distance_cm = 0U;
  uint32_t echo_us = 0U;
  uint32_t threshold = 0U;
  uint32_t response_us = 0U;
  uint8_t valid = 0U;
  uint8_t near = 0U;

  if (osMutexAcquire(distanceMutexHandle, osWaitForever) == osOK)
  {
    distance_cm = current_distance_cm;
    echo_us = current_echo_us;
    threshold = threshold_cm;
    response_us = last_response_us;
    valid = measurement_valid;
    near = object_near;
    osMutexRelease(distanceMutexHandle);
  }

  if (valid != 0U)
  {
    (void)snprintf(line, sizeof(line),
                   "D=%lu;E=%lu;T=%lu;N=%u;RT=%lu\r\n",
                   (unsigned long)distance_cm,
                   (unsigned long)echo_us,
                   (unsigned long)threshold,
                   (unsigned int)near,
                   (unsigned long)response_us);
  }
  else
  {
    (void)snprintf(line, sizeof(line),
                   "D=ERR;T=%lu;RT=%lu\r\n",
                   (unsigned long)threshold,
                   (unsigned long)response_us);
  }

  Comm_Send(line);
}

static void Comm_ProcessCommand(char *cmd)
{
  while ((*cmd == ' ') || (*cmd == '\t'))
  {
    cmd++;
  }

  if (*cmd == '\0')
  {
    return;
  }

  if ((strcmp(cmd, "STATUS") == 0) || (strcmp(cmd, "GET") == 0))
  {
    Comm_SendStatus();
  }
  else if (strncmp(cmd, "THR ", 4) == 0)
  {
    uint32_t new_threshold = (uint32_t)atoi(&cmd[4]);

    if ((new_threshold >= 2U) && (new_threshold <= 400U))
    {
      if (osMutexAcquire(distanceMutexHandle, osWaitForever) == osOK)
      {
        threshold_cm = new_threshold;
        osMutexRelease(distanceMutexHandle);
      }

      Comm_Send("OK THR\r\n");
      Comm_SendStatus();
    }
    else
    {
      Comm_Send("ERR THR_RANGE 2..400\r\n");
    }
  }
  else if (strcmp(cmd, "STREAM ON") == 0)
  {
    stream_enabled = 1U;
    Comm_Send("OK STREAM ON\r\n");
  }
  else if (strcmp(cmd, "STREAM OFF") == 0)
  {
    stream_enabled = 0U;
    Comm_Send("OK STREAM OFF\r\n");
  }
  else if (strcmp(cmd, "HELP") == 0)
  {
    Comm_Send("Commands: STATUS, GET, THR <cm>, STREAM ON, STREAM OFF, HELP\r\n");
  }
  else
  {
    Comm_Send("ERR UNKNOWN_CMD\r\n");
  }
}

static void Comm_PollRx(void)
{
  static char line[COMM_LINE_MAX];
  static uint32_t len = 0U;
  uint8_t ch = 0U;

  while (HAL_UART_Receive(&huart1, &ch, 1U, 1U) == HAL_OK)
  {
    if ((ch == '\r') || (ch == '\n'))
    {
      if (len > 0U)
      {
        line[len] = '\0';
        Comm_ProcessCommand(line);
        len = 0U;
      }
    }
    else if (len < (COMM_LINE_MAX - 1U))
    {
      line[len] = (char)ch;
      len++;
    }
    else
    {
      len = 0U;
      Comm_Send("ERR LINE_TOO_LONG\r\n");
    }
  }
}

/* USER CODE END Application */
