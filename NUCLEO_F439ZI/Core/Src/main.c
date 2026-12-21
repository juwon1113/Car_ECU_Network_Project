/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "cmsis_os.h"
#include "lwip.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "lwip/api.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
	CAN_RxHeaderTypeDef hdr;
	uint8_t data[8];
} CanMsg_t;

typedef struct
{
	char s[64];
} TcpLine_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAN_RX_TASK_PRIO	26
#define CAN_TX_TASK_PRIO	25

#define TCP_PORT			5000
#define TCP_SRV_TASK_PRIO	24
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

UART_HandleTypeDef huart3;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
static QueueHandle_t canRxQueue;
static QueueHandle_t tcpTxQueue;
static volatile int16_t g_target_x100 = 4000;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_CAN1_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static void CAN_Config(void);
static HAL_StatusTypeDef CAN_Send(uint32_t id, uint8_t *data, uint8_t len);
static void CanRxTask(void *arg);
static void CanTxTask(void *arg);
static void TcpServerTask(void *arg);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, 10);
    return ch;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART3_UART_Init();
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */
  CAN_Config();
  printf("\r\n[F439] boot\r\n");
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  canRxQueue = xQueueCreate(8, sizeof(CanMsg_t));
  tcpTxQueue = xQueueCreate(8, sizeof(TcpLine_t));
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  xTaskCreate(CanRxTask, "CanRx", 384, NULL, CAN_RX_TASK_PRIO, NULL);
  xTaskCreate(CanTxTask, "CanTx", 256, NULL, CAN_TX_TASK_PRIO, NULL);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 5;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_15TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void CAN_Config(void)
{
	CAN_FilterTypeDef f = {0};
	f.FilterBank			= 0;
	f.FilterMode			= CAN_FILTERMODE_IDMASK;
	f.FilterScale			= CAN_FILTERSCALE_32BIT;
	f.FilterMaskIdHigh		= 0;
	f.FilterMaskIdLow		= 0;
	f.FilterFIFOAssignment 	= CAN_RX_FIFO0;
	f.FilterActivation		= ENABLE;
	f.SlaveStartFilterBank	= 14;

	if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK)
		printf("CAN filter fail\r\n");
	if (HAL_CAN_Start(&hcan1) != HAL_OK)
		printf("CAN start fail: err=0x%08lX\r\n", HAL_CAN_GetError(&hcan1));
	if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
		printf("CAN notify fail\r\n");
	printf("CAN state=%d\r\n", HAL_CAN_GetState(&hcan1));   // 2면 정상
}

static HAL_StatusTypeDef CAN_Send(uint32_t id, uint8_t *data, uint8_t len)
{
	CAN_TxHeaderTypeDef tx = {0};
	uint32_t mailbox;

	tx.StdId	= id;
	tx.IDE		= CAN_ID_STD;
	tx.RTR		= CAN_RTR_DATA;
	tx.DLC		= len;

	if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
		return HAL_BUSY;

	return HAL_CAN_AddTxMessage(&hcan1, &tx, data, &mailbox);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	CanMsg_t m;
	BaseType_t woken = pdFALSE;

	if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &m.hdr, m.data) == HAL_OK)
		xQueueSendFromISR(canRxQueue, &m, &woken);

	portYIELD_FROM_ISR(woken);
}

static void CanRxTask(void *arg)
{
	CanMsg_t m;

	while(1)
	{
		if (xQueueReceive(canRxQueue, &m, portMAX_DELAY) != pdTRUE)
			continue;

		if (m.hdr.StdId == 0x100 && m.hdr.DLC >= 4)
		{
			int16_t t = (int16_t)(m.data[0] | (m.data[1] << 8));
			TcpLine_t l;
			snprintf(l.s, sizeof(l.s), "STAT T=%d.%02dC HEATER=%s ALIVE=%u\r\n",
					t / 100, abs(t % 100), m.data[2] ? "ON" : "OFF", m.data[3]);
			xQueueSend(tcpTxQueue, &l, 0);
			printf("%s", l.s);
		}
	}
}

static void CanTxTask(void *arg)
{
	uint8_t d[2];
	TickType_t last = xTaskGetTickCount();

	while(1)
	{
		int16_t target = g_target_x100;
		d[0] = target & 0xFF;
		d[1] = target >> 8;

		if (CAN_Send(0x200, d, 2) != HAL_OK)
			printf("TX fail\r\n");

		vTaskDelayUntil(&last, pdMS_TO_TICKS(1000));
	}
}

/*====== TCP ======*/
static int parse_temp_x100(const char *s, int16_t *out)
{
	int ip = 0, fp = 0, fdig = 0;
	if (*s < '0' || *s > '9') return 0;
	while (*s >= '0' && *s <= '9') ip = ip * 10 + (*s++ - '0');
	if (*s == '.')
	{
		s++;
		while (*s >= '0' && *s <= '9' && fdig < 2)
		{
			fp = fp * 10 + (*s++ - '0');
			fdig++;
		}
	}
	if (fdig == 1) fp *= 10;
	*out = (int16_t)(ip * 100 + fp);
	return 1;
}

static void tcp_reply(struct netconn *c, const char *s)
{
	netconn_write(c, s, strlen(s), NETCONN_COPY);
}

static void handle_command(struct netconn *c, char *line)
{
	char msg[48];
	int16_t v;

	if (strncmp(line, "SET ", 4) == 0)
	{
		if (!parse_temp_x100(line + 4, &v))
		{
			tcp_reply(c, "ERR format\r\n");
			return;
		}

		if (v > 6000)
		{
			tcp_reply(c, "ERR range 0~60\r\n");
			return;
		}

		g_target_x100 = v;
		snprintf(msg, sizeof(msg), "OK target=%d.%02dC\r\n", v / 100, v % 100);
		tcp_reply(c, msg);
		printf("%s", msg);
	}
	else
	{
		tcp_reply(c, "ERR unknown (ex: SET 35.5)\r\n");
	}
}

static void TcpServerTask(void *arg)
{
	struct netconn *listener, *client;
	struct netbuf *buf;
	void *data;
	u16_t len;
	char line[32];
	uint8_t idx;
	TcpLine_t out;

	listener = netconn_new(NETCONN_TCP);
	netconn_bind(listener, IP_ADDR_ANY, TCP_PORT);
	netconn_listen(listener);
	printf("TCP server listening on %d\r\n", TCP_PORT);

	while (1)
	{
		if (netconn_accept(listener, &client) != ERR_OK) continue;
		printf("Client connected\r\n");
		xQueueReset(tcpTxQueue);
		netconn_set_recvtimeout(client, 50);
		idx = 0;

		while(1)
		{
			err_t err = netconn_recv(client, &buf);

			if (err == ERR_OK)
			{
				do
				{
					netbuf_data(buf, &data, &len);
					for (u16_t i = 0; i < len; i++)
					{
						char ch = ((char*)data)[i];
						if (ch == '\r' || ch == '\n')
						{
							if (idx)
							{
								line[idx] = 0;
								handle_command(client, line);
								idx = 0;
							}
						}
						else if (idx < sizeof(line) - 1)
						{
							line[idx++] = ch;
						}
					}
				} while (netbuf_next(buf) >= 0);
				netbuf_delete(buf);
				if (idx)
				{
					line[idx] = 0;
					handle_command(client, line);
					idx = 0;
				}
			}
			else if (err != ERR_TIMEOUT)
			{
				break;
			}

			while (xQueueReceive(tcpTxQueue, &out, 0) == pdTRUE)
				tcp_reply(client, out.s);
		}

		printf("Client disconnected\r\n");
		netconn_close(client);
		netconn_delete(client);
	}
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  extern struct netif gnetif;
  printf("IP: %s\r\n", ip4addr_ntoa(netif_ip4_addr(&gnetif)));

  xTaskCreate(TcpServerTask, "TcpSrv", 512, NULL, TCP_SRV_TASK_PRIO, NULL);

  uint8_t prev = 0xFF;
  for(;;)
  {
	  uint8_t up = netif_is_link_up(&gnetif);
	  if (up != prev)
	  {
		  printf("Link %s\r\n", up ? "UP" : "DOWN");
		  prev = up;
	  }

	  osDelay(500);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
