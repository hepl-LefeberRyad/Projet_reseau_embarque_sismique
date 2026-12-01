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
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>
#include <time.h>
#include "lwip/api.h"
#include "lwip/udp.h"
#include "lwip/dns.h"
#include "lwip/netif.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAX_MSG_LEN 128
#define NTP_SERVER "be.pool.ntp.org"
#define NTP_PORT 123
#define NTP_TIMESTAMP_DELTA 2208988800UL
#define NODE_ID "nucleo-13"     /* mets le dernier chiffre de TON IP */
#define PORT    12345

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

RTC_HandleTypeDef hrtc;

UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

osThreadId defaultTaskHandle;
osThreadId logMessageTaskHandle;
osThreadId heartBeatTaskHandle;
osThreadId broadcastTaskHandle;
osMessageQId messageQueueHandle;
osMutexId noeudsMutexHandle;
/* USER CODE BEGIN PV */
typedef struct {
    uint8_t id;
    char    text[MAX_MSG_LEN];
} Message_t;

extern struct netif gnetif;                     /* défini dans lwip.c */
static struct udp_pcb *ntp_pcb;
static bool is_synced = false;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_RTC_Init(void);
void StartdefaultTask(void const * argument);
void loMessageTaskStart(void const * argument);
void StartheartBeatTask(void const * argument);
void StartBroadcastTask(void const * argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ------------------- log_message  ------------------- */
void log_message(const char *format, ...) {
    static uint8_t msg_id = 0;
    static Message_t msg[16];          /* 16 cases (= taille de messageQueue) au lieu d'1 */
    static uint8_t idx = 0;

    taskENTER_CRITICAL();
    Message_t *m = &msg[idx];
    idx = (idx + 1) % 16;
    m->id = msg_id++;
    taskEXIT_CRITICAL();

    /* add your message processing and formatting here */
    va_list args;
    va_start(args, format);
    vsnprintf(m->text, MAX_MSG_LEN, format, args);
    va_end(args);

    osMessagePut(messageQueueHandle, (uint32_t)m, 0);
}

/* --------------------------- NTP (p.240) ------------------------------ */
void ntp_receive(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                 const ip_addr_t *addr, u16_t port) {
    if (p->len >= 48) {
        uint32_t timestamp;
        memcpy(&timestamp, (uint8_t *)p->payload + 40, 4);
        timestamp = ntohl(timestamp) - NTP_TIMESTAMP_DELTA;

        time_t rawtime = timestamp;
        struct tm *timeinfo = gmtime(&rawtime);

        RTC_TimeTypeDef sTime = {0};
        RTC_DateTypeDef sDate = {0};

        sTime.Hours   = timeinfo->tm_hour;
        sTime.Minutes = timeinfo->tm_min;
        sTime.Seconds = timeinfo->tm_sec;

        sDate.Year    = timeinfo->tm_year - 100;   /* STM32: année depuis 2000 */
        sDate.Month   = timeinfo->tm_mon + 1;
        sDate.Date    = timeinfo->tm_mday;
        sDate.WeekDay = timeinfo->tm_wday + 1;

        HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
        HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

        is_synced = true;
    }
    pbuf_free(p);
    udp_remove(pcb);
}

void sync_rtc_with_ntp(void) {
    ip_addr_t ntp_ip;
    const char *hostname = NTP_SERVER;

    if (netif_is_up(&gnetif) && !ip_addr_isany(&gnetif.ip_addr)) {
        err_t err = dns_gethostbyname(hostname, &ntp_ip, NULL, NULL);
        if (err == ERR_OK) {
            log_message("NTP server found : %s.\r\n", ipaddr_ntoa(&ntp_ip));
            ntp_pcb = udp_new();
            if (ntp_pcb != NULL) {
                udp_recv(ntp_pcb, ntp_receive, NULL);

                uint8_t ntp_request[48] = {0};
                ntp_request[0] = 0x1B;   /* LI = 0, VN = 3, Mode = 3 (client) */

                struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, sizeof(ntp_request), PBUF_RAM);
                memcpy(p->payload, ntp_request, sizeof(ntp_request));

                udp_connect(ntp_pcb, &ntp_ip, NTP_PORT);
                udp_send(ntp_pcb, p);
                pbuf_free(p);
            }
            else {
                log_message("Failed to sync. time!\r\n");
            }
        } else {
            log_message("Failed to resolve NTP_SERVER name (%d)!\r\n", err);
        }
    }
    else {
        log_message("Device is not ready!\r\n");
    }
}

/* Lit la RTC */
static void lire_timestamp(char *buf, int taille)
{
    RTC_TimeTypeDef t;
    RTC_DateTypeDef d;
    HAL_RTC_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN);
    snprintf(buf, taille, "%04d-%02d-%02dT%02d:%02d:%02dZ",
             2000 + d.Year, d.Month, d.Date, t.Hours, t.Minutes, t.Seconds);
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
  MX_USB_OTG_FS_PCD_Init();
  MX_RTC_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Create the mutex(es) */
  /* definition and creation of noeudsMutex */
  osMutexDef(noeudsMutex);
  noeudsMutexHandle = osMutexCreate(osMutex(noeudsMutex));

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
  /* definition and creation of messageQueue */
  osMessageQDef(messageQueue, 16, uint32_t);
  messageQueueHandle = osMessageCreate(osMessageQ(messageQueue), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartdefaultTask, osPriorityNormal, 0, 512);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of logMessageTask */
  osThreadDef(logMessageTask, loMessageTaskStart, osPriorityNormal, 0, 512);
  logMessageTaskHandle = osThreadCreate(osThread(logMessageTask), NULL);

  /* definition and creation of heartBeatTask */
  osThreadDef(heartBeatTask, StartheartBeatTask, osPriorityLow, 0, 256);
  heartBeatTaskHandle = osThreadCreate(osThread(heartBeatTask), NULL);

  /* definition and creation of broadcastTask */
  osThreadDef(broadcastTask, StartBroadcastTask, osPriorityLow, 0, 512);
  broadcastTaskHandle = osThreadCreate(osThread(broadcastTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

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

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Check_RTC_BKUP */

  /* USER CODE END Check_RTC_BKUP */

  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0x0;
  sTime.Minutes = 0x0;
  sTime.Seconds = 0x0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_JANUARY;
  sDate.Date = 0x1;
  sDate.Year = 0x0;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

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
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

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

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartdefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartdefaultTask */
void StartdefaultTask(void const * argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();
  /* USER CODE BEGIN 5 */
  ip_addr_t dnsserver;
  IP4_ADDR(&dnsserver, 8, 8, 8, 8);     /* ajout d'un DNS */
  dns_setserver(0, &dnsserver);
  log_message("IP de la carte : %s\r\n", ip4addr_ntoa(netif_ip4_addr(&gnetif)));
  /* Infinite loop */
  for(;;)
  {
    osDelay(1000);
    if (!is_synced) {
      sync_rtc_with_ntp();
    }
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_loMessageTaskStart */
/**
* @brief Function implementing the logMessageTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_loMessageTaskStart */
void loMessageTaskStart(void const * argument)
{
  /* USER CODE BEGIN loMessageTaskStart */
  /* Infinite loop */
  Message_t msg;
  for(;;)
  {
    osEvent evt = osMessageGet(messageQueueHandle, 200);
    if (evt.status == osEventMessage) {
      msg = *(Message_t *)evt.value.p;
      HAL_UART_Transmit(&huart3, (uint8_t *)&msg.text, strlen(msg.text), HAL_MAX_DELAY);
    }
    osDelay(200);
  }
  /* USER CODE END loMessageTaskStart */
}

/* USER CODE BEGIN Header_StartheartBeatTask */
/**
* @brief Function implementing the heartBeatTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartheartBeatTask */
void StartheartBeatTask(void const * argument)
{
  /* USER CODE BEGIN StartheartBeatTask */
  /* Infinite loop */

  for(;;)
  {
    HAL_GPIO_TogglePin(GPIOB, LD1_Pin);   /* LED verte, 1 Hz */
    osDelay(500);
  }
  /* USER CODE END StartheartBeatTask */
}

/* USER CODE BEGIN Header_StartBroadcastTask */
/**
* @brief Function implementing the broadcastTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartBroadcastTask */
void StartBroadcastTask(void const * argument)
{
  /* USER CODE BEGIN StartBroadcastTask */

  /* attend que la carte ait une IP */
  while (!netif_is_up(&gnetif) ||
         ip4_addr_isany_val(*netif_ip4_addr(&gnetif)))
    osDelay(100);

  struct netconn *conn = netconn_new(NETCONN_UDP);
  if (conn == NULL) {
    log_message("[BCAST] netconn_new a echoue\r\n");
    vTaskDelete(NULL);
  }
#if IP_SOF_BROADCAST
  ip_set_option(conn->pcb.udp, SOF_BROADCAST);
#endif

  /* adresse de broadcast = IP | ~masque */
  ip_addr_t bcast_ip;
  ip4_addr_set_u32(&bcast_ip,
      ip4_addr_get_u32(netif_ip4_addr(&gnetif)) |
      ~ip4_addr_get_u32(netif_ip4_netmask(&gnetif)));

  for(;;)
  {
    char ip[16], ts[24], json[160];
    ip4addr_ntoa_r(netif_ip4_addr(&gnetif), ip, sizeof(ip));
    lire_timestamp(ts, sizeof(ts));

    int len = snprintf(json, sizeof(json),
        "{\"type\":\"presence\",\"id\":\"%s\",\"ip\":\"%s\",\"timestamp\":\"%s\"}",
        NODE_ID, ip, ts);
    if (len < 0) len = 0;
    if (len >= (int)sizeof(json)) len = sizeof(json) - 1;

    struct netbuf *buf = netbuf_new();
    if (buf != NULL) {
      void *data = netbuf_alloc(buf, len);
      if (data != NULL) {
        memcpy(data, json, len);
        err_t e = netconn_sendto(conn, buf, &bcast_ip, PORT);
        if (e == ERR_OK)
          log_message("[BCAST] %s\r\n", json);
        else
          log_message("[BCAST] Erreur d'envoi (%d)\r\n", e);
      }
      netbuf_delete(buf);
    }

    osDelay(30000);   /* toutes les 30 secondes */
  }
  /* USER CODE END StartBroadcastTask */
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
