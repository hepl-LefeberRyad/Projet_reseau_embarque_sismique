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
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// Moving average state for one axis (circular buffer + running sum)
typedef struct
{
  uint16_t buf[100];                   // last MA_WINDOW raw samples (size = MA_WINDOW)
  uint32_t sum;                        // running sum of the samples in buf
  uint16_t idx;                        // next write position in buf
  uint16_t count;                      // number of valid samples (< MA_WINDOW during warm-up)
} MovAvg_t;

// Date and time read from / written to the BQ32000 (binary values)
typedef struct
{
  uint8_t sec, min, hour;                          // time (24 h)
  uint8_t wday, day, month;                        // weekday 1-7, day 1-31, month 1-12
  uint8_t year;                                    // 0-99 -> 2000 + year
} RtcTime_t;

// One local maximum stored in FRAM (packed: fixed byte layout)
typedef struct __attribute__((packed))
{
  uint16_t  rms_mg;                                // RMS of one axis over 1 s (mg)
  RtcTime_t t;                                     // RTC time of the measurement
} FramTop_t;

// Largest RMS norm of one network node stored in FRAM
typedef struct __attribute__((packed))
{
  uint8_t   used;                                  // 1 = slot in use
  char      id[24];                                // node id ("nucleo-xx")
  uint32_t  max_mg;                                // largest RMS norm received (mg)
  RtcTime_t t;                                     // RTC time when it was received
} FramNode_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAX_MSG_LEN 128
#define NTP_SERVER "be.pool.ntp.org"
#define NTP_PORT 123
#define NTP_TIMESTAMP_DELTA 2208988800UL
#define NODE_ID "nucleo-11"
#define PORT    12345


#define NB_CHANNELS   3                          // IN5 (X), IN3 (Y), IN6 (Z)
#define NB_SAMPLES    10                         // samples per axis
#define BUFFER_SIZE   (NB_CHANNELS * NB_SAMPLES) // 30 DMA transfers per buffer

#define SIG_ADC       0x01                       // signal: DMA buffer full (ISR -> AcqTask)
#define STOP_TIMEOUT  2000                       // max wait (ms) for tasks to stop cleanly

#define MAX_NOEUDS       14
#define TIMEOUT_NOEUD_MS 95000
#define PERIODE_SYNC_MS  60000

/* ---- Seismic processing ---- */
#define MA_WINDOW     100                        // moving average length: 100 samples = 1 s at 100 Hz
#define RMS_WINDOW    100                        // RMS computed on 100 samples = 1 s
#define LP_LEN        10                         // low-pass moving average length (noise reduction): 10 samples = 100 ms
#define COUNTS_PER_G  409                        // ADXL335 ~330 mV/g, 12-bit ADC 3.3 V -> 0.806 mV/count

/* ---- Detection, 60 s window and collective alarm ---- */
#define SEUIL_SECOUSSE_MG   100                  // single shake threshold on RMS norm N (mg): local detection + network status
#define MAX_WINDOW_S        60                   // server sends the largest norm of the last 60 s
#define DATA_FRESH_MS       (PERIODE_SYNC_MS + 10000) // node data / local detection older than this is ignored
#define NTP_BOOT_TIMEOUT_MS 10000                // max wait for NTP at system start-up

/* ---- FRAM memory map ---- */
#define FRAM_MAGIC        0x53454953UL           // "SEIS": tables already created in the FRAM
#define FRAM_MAGIC_ADDR   0x000000UL             // 4-byte signature
#define FRAM_TOP_ADDR     0x000010UL             // 3 axes x 10 records (FramTop_t)
#define FRAM_NODE_ADDR    0x000200UL             // MAX_NOEUDS records (FramNode_t)
#define TOP_N             10                     // number of maxima kept per axis

/* ---- External RTC BQ32000 (I2C1) ---- */
#define BQ32000_ADDR      (0x68 << 1)              // 7-bit address 0x68, shifted for HAL (R/W bit added by HAL)
#define BQ_REG_SECONDS    0x00                     // first time register (sec, min, hour, day, date, month, year)
#define BQ_REG_TCH2       0x08                     // trickle charge switch register
#define BQ_REG_CFG2       0x09                     // trickle charge config register
#define RTC_SET_MANUAL    0                        // 1 = write RTC_MANUAL_TIME at start-up (test without network), then set back to 0

/* ---- FRAM CY15B104Q (SPI3) ---- */
#define FRAM_WREN         0x06                     // Write Enable opcode
#define FRAM_WRITE        0x02                     // Write opcode
#define FRAM_READ         0x03                     // Read opcode
#define FRAM_SIZE         0x80000UL                // 512 KB (19-bit address)
#define FRAM_TEST_ADDR    (FRAM_SIZE - 1)          // last byte used for the start-up self test


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

osThreadId defaultTaskHandle;
osThreadId logMessageTaskHandle;
osThreadId heartBeatTaskHandle;
osThreadId broadcastTaskHandle;
osThreadId masterTaskHandle;
osThreadId acqTaskHandle;
osThreadId serverTaskHandle;
osThreadId clientTaskHandle;
osThreadId listenTaskHandle;
osThreadId rtcTaskHandle;
osMessageQId messageQueueHandle;
osMutexId noeudsMutexHandle;
osMutexId framMutexHandle;
osMutexId rtcMutexHandle;
/* USER CODE BEGIN PV */
typedef struct {
    uint8_t id;
    char    text[MAX_MSG_LEN];
} Message_t;

extern struct netif gnetif;
static struct udp_pcb *ntp_pcb;
static volatile bool is_synced = false;     // set by ntp_receive(), read by the master task


uint16_t adc_buffer[BUFFER_SIZE];      // DMA buffer, interleaved: X0 Y0 Z0 X1 Y1 Z1
volatile uint16_t avg_x = 0;           // mean of the 10 X samples (IN5 / PA5)
volatile uint16_t avg_y = 0;           // mean of the 10 Y samples (IN3 / PA3)
volatile uint16_t avg_z = 0;           // mean of the 10 Z samples (IN6 / PA6)

osSemaphoreId btnSemHandle;            // binary semaphore: button ISR -> master task

// Start / stop handshake between the master and the acquisition task
volatile uint8_t g_run = 0;            // 1 = acquisition running, 0 = acquisition stopped
volatile uint8_t g_parked_acq = 0;     // 1 = AcqTask is stopped at a safe point

typedef struct {
    bool      actif;
    char      id[24];
    ip_addr_t ip;
    uint32_t  vu_ms;
    bool      a_des_donnees;
    int32_t   norme_rms;
    bool      alerte;
    char      timestamp[24];
    uint32_t  data_ms;                   // time of the last data message from this node
} Noeud_t;

static Noeud_t noeuds[MAX_NOEUDS];
static int32_t rms_local;

// Seismic processing state (only used by AcqTask)
static MovAvg_t ma[NB_CHANNELS];       // one moving average per axis (X, Y, Z)
static uint32_t rms_sumsq[NB_CHANNELS];// sum of squared deviations over the current 1 s window
static uint16_t rms_n = 0;             // samples accumulated in the current RMS window
static uint8_t  warmup = 1;            // 1 = first window after START, moving average not settled

// Timing check counters
volatile uint32_t g_dma_count = 0;     // DMA "buffer full" interrupts (expected: 10 per second)
static uint32_t win_t0 = 0;            // tick at the start of the current 1 s window
static uint32_t win_dma0 = 0;          // DMA counter value at the start of the window

// Results shared with other tasks (e.g. network alert in a later step)
volatile uint16_t g_ma[NB_CHANNELS];     // moving average per axis (ADC counts)
volatile uint16_t g_rms_mg[NB_CHANNELS]; // RMS amplitude per axis over the last second (mg)
volatile uint8_t  g_quake = 0;           // 1 = shake currently detected
// LP_LEN-sample low-pass filter before the RMS (reduces the measurement noise)
static uint16_t lp_hist[NB_CHANNELS][LP_LEN]; // last LP_LEN raw samples per axis
static uint32_t lp_sum[NB_CHANNELS];       // running sum of these LP_LEN samples
static uint8_t  lp_idx = 0;                // circular index (shared by the 3 axes)
volatile uint32_t g_rms_norm_mg = 0;    // RMS norm sqrt(X2+Y2+Z2) of the last second (mg), sent to publier_rms()

// External RTC state (written by rtcTask, read through lire_timestamp())
static RtcTime_t g_rtc;                  // last time read from the BQ32000
static volatile uint8_t  g_rtc_ok = 0;   // 1 = g_rtc holds a valid reading
static volatile uint32_t ntp_epoch = 0;  // Unix time received by NTP, 0 = nothing to write

// FRAM tables copied in RAM (the FRAM is written only when a value changes)
static FramTop_t  top_rms[NB_CHANNELS][TOP_N];   // 10 largest RMS per axis (written only by AcqTask)
static FramNode_t fram_noeuds[MAX_NOEUDS];       // largest norm per node (protected by noeudsMutex)
static volatile uint8_t g_fram_ready = 0;        // 1 = tables loaded, updates allowed

// 60 s window of the norm and collective alarm
static uint16_t norm_hist[MAX_WINDOW_S];         // norm of each of the last 60 s (mg)
static uint8_t  norm_idx = 0;                    // next slot in norm_hist
static volatile uint32_t g_last_quake_ms = 0;    // time of the last local detection (0 = none)
static volatile uint8_t  g_alarm = 0;            // 1 = collective alarm active (LD3 on)
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI3_Init(void);
void StartdefaultTask(void const * argument);
void loMessageTaskStart(void const * argument);
void StartheartBeatTask(void const * argument);
void StartBroadcastTask(void const * argument);
void MasterTask(void const * argument);
void AcqTask(void const * argument);
void StartServerTask(void const * argument);
void StartClientTask(void const * argument);
void StartListenTask(void const * argument);
void StartRtcTask(void const * argument);

/* USER CODE BEGIN PFP */
static void park_if_stopped(volatile uint8_t *parked);
static uint32_t maintenant_ms(void);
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
        memcpy(&timestamp, (uint8_t *)p->payload + 40, 4);   // transmit timestamp (seconds since 1900)
        ntp_epoch = ntohl(timestamp) - NTP_TIMESTAMP_DELTA;  // Unix time, written to the BQ32000 by rtcTask
        is_synced = true;                                     // stop NTP requests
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
            static err_t last_err = ERR_OK;          // print the DNS status only when it changes
            if (err != last_err)
                log_message("[NTP] Failed to resolve NTP_SERVER name (%d)!\r\n", err);
            last_err = err;
        }
    }
    else {
        log_message("Device is not ready!\r\n");
    }
}

/* Lit l'heure de la RTC externe (copie mise a jour par rtcTask) */
static void lire_timestamp(char *buf, int taille)
{
    RtcTime_t t;
    osMutexWait(rtcMutexHandle, osWaitForever);      // copy the last value read by rtcTask
    t = g_rtc;
    osMutexRelease(rtcMutexHandle);

    snprintf(buf, taille, "%04d-%02d-%02dT%02d:%02d:%02dZ",
             2000 + t.year, t.month, t.day, t.hour, t.min, t.sec);
}

/* ------------------- BQ32000 driver (I2C1) ------------------- */
static uint8_t bcd2bin(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }  // BCD -> binary
static uint8_t bin2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }  // binary -> BCD

// Write one register
static HAL_StatusTypeDef bq32000_write_reg(uint8_t reg, uint8_t val)
{
  return HAL_I2C_Mem_Write(&hi2c1, BQ32000_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

// Read the 7 time registers in one frame: START, addr W, 0x00, repeated START, addr R, 7 bytes, NACK, STOP
static HAL_StatusTypeDef bq32000_read_time(RtcTime_t *t)
{
  uint8_t r[7];
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, BQ32000_ADDR, BQ_REG_SECONDS,
                                          I2C_MEMADD_SIZE_8BIT, r, 7, 100);
  if (st != HAL_OK) return st;

  t->sec   = bcd2bin(r[0] & 0x7F);                 // bit 7 = STOP, masked
  t->min   = bcd2bin(r[1] & 0x7F);                 // bit 7 = OF (oscillator fail), masked
  t->hour  = bcd2bin(r[2] & 0x3F);                 // bits 7/6 = CENT_EN / CENT, masked
  t->wday  = r[3] & 0x07;                          // day of week 1-7
  t->day   = bcd2bin(r[4] & 0x3F);
  t->month = bcd2bin(r[5] & 0x1F);
  t->year  = bcd2bin(r[6]);
  return HAL_OK;
}

// Write the 7 time registers in one frame (auto-increment from 0x00)
static HAL_StatusTypeDef bq32000_set_time(const RtcTime_t *t)
{
  uint8_t r[7];
  r[0] = bin2bcd(t->sec);                          // STOP = 0 -> oscillator running
  r[1] = bin2bcd(t->min);                          // OF = 0 -> clear oscillator fail flag
  r[2] = bin2bcd(t->hour);                         // 24 h format, century bits = 0
  r[3] = t->wday;
  r[4] = bin2bcd(t->day);
  r[5] = bin2bcd(t->month);
  r[6] = bin2bcd(t->year);
  return HAL_I2C_Mem_Write(&hi2c1, BQ32000_ADDR, BQ_REG_SECONDS,
                           I2C_MEMADD_SIZE_8BIT, r, 7, 100);
}

// Start-up: check presence, enable backup supercap charger (as in the report)
static HAL_StatusTypeDef bq32000_init(void)
{
  if (HAL_I2C_IsDeviceReady(&hi2c1, BQ32000_ADDR, 3, 100) != HAL_OK)
    return HAL_ERROR;                              // no ACK: check wiring / pull-ups / 3.3 V

  bq32000_write_reg(BQ_REG_TCH2, 0x20);            // TCH2 = 1: close trickle charge switch
  bq32000_write_reg(BQ_REG_CFG2, 0x45);            // TCHE = 0101 (charger on), TCFE = 1 (bypass diode)

  uint8_t sec = 0;
  HAL_I2C_Mem_Read(&hi2c1, BQ32000_ADDR, BQ_REG_SECONDS, I2C_MEMADD_SIZE_8BIT, &sec, 1, 100);
  if (sec & 0x80)                                  // STOP bit set: oscillator halted
    bq32000_write_reg(BQ_REG_SECONDS, sec & 0x7F); // restart it, keep seconds value
  return HAL_OK;
}

/* ------------------- CY15B104Q driver (SPI3) ------------------- */
static inline void fram_select(void)   { HAL_GPIO_WritePin(FRAM_CS_GPIO_Port, FRAM_CS_Pin, GPIO_PIN_RESET); } // CS low
static inline void fram_deselect(void) { HAL_GPIO_WritePin(FRAM_CS_GPIO_Port, FRAM_CS_Pin, GPIO_PIN_SET);   } // CS high

// Write len bytes from addr (sequential write: address auto-increments inside one CS frame)
HAL_StatusTypeDef fram_write(uint32_t addr, const uint8_t *data, uint16_t len)
{
  uint8_t wren   = FRAM_WREN;
  uint8_t cmd[4] = { FRAM_WRITE,
                     (uint8_t)((addr >> 16) & 0x07),   // address bits 18-16 (19-bit address)
                     (uint8_t)(addr >> 8),             // address bits 15-8
                     (uint8_t) addr };                 // address bits 7-0
  HAL_StatusTypeDef st;

  osMutexWait(framMutexHandle, osWaitForever);     // one task at a time on SPI3

  fram_select();                                   // frame 1: WREN (sets WEL)
  st = HAL_SPI_Transmit(&hspi3, &wren, 1, 100);
  fram_deselect();                                 // CS high latches WEL

  if (st == HAL_OK)
  {
    fram_select();                                 // frame 2: WRITE + address + data
    st = HAL_SPI_Transmit(&hspi3, cmd, 4, 100);
    if (st == HAL_OK)
      st = HAL_SPI_Transmit(&hspi3, (uint8_t *)data, len, 100);
    fram_deselect();                               // CS high commits the write, WEL cleared
  }

  osMutexRelease(framMutexHandle);
  return st;
}

// Read len bytes from addr (sequential read in one CS frame)
HAL_StatusTypeDef fram_read(uint32_t addr, uint8_t *data, uint16_t len)
{
  uint8_t cmd[4] = { FRAM_READ,
                     (uint8_t)((addr >> 16) & 0x07),
                     (uint8_t)(addr >> 8),
                     (uint8_t) addr };
  HAL_StatusTypeDef st;

  osMutexWait(framMutexHandle, osWaitForever);

  fram_select();                                   // single frame: READ + address, then clock in data
  st = HAL_SPI_Transmit(&hspi3, cmd, 4, 100);
  if (st == HAL_OK)
    st = HAL_SPI_Receive(&hspi3, data, len, 100);  // FRAM drives MISO while we clock
  fram_deselect();

  osMutexRelease(framMutexHandle);
  return st;
}

// Self test: write a byte, read it back, restore it (same idea as exercise 4.2.1 of the report)
static bool fram_selftest(void)
{
  uint8_t old = 0, tx = 0xA5, rx = 0;
  if (fram_read(FRAM_TEST_ADDR, &old, 1) != HAL_OK) return false;  // save the byte we overwrite
  fram_write(FRAM_TEST_ADDR, &tx, 1);
  fram_read(FRAM_TEST_ADDR, &rx, 1);
  fram_write(FRAM_TEST_ADDR, &old, 1);             // restore it
  return rx == tx;
}

/* ------------------- FRAM tables: top 10 per axis + max per node ------------------- */
// Copy of the current RTC time (updated by rtcTask)
static RtcTime_t rtc_now(void)
{
  RtcTime_t t;
  osMutexWait(rtcMutexHandle, osWaitForever);
  t = g_rtc;
  osMutexRelease(rtcMutexHandle);
  return t;
}

// Format a RtcTime_t like the JSON timestamps (ISO 8601, UTC)
static void format_ts(const RtcTime_t *t, char *buf, int taille)
{
  snprintf(buf, taille, "%04d-%02d-%02dT%02d:%02d:%02dZ",
           2000 + t->year, t->month, t->day, t->hour, t->min, t->sec);
}

// Print the FRAM content on the UART (proof that it survives a power-off)
static void fram_afficher(void)
{
  const char axe[NB_CHANNELS] = {'X', 'Y', 'Z'};
  char ts[24];

  for (int a = 0; a < NB_CHANNELS; a++)
  {
    uint16_t v[TOP_N];
    int best = 0;
    for (int k = 0; k < TOP_N; k++)
    {
      v[k] = top_rms[a][k].rms_mg;
      if (v[k] > v[best]) best = k;                // record holding the largest value
    }
    for (int i = 0; i < TOP_N - 1; i++)            // sort for display (largest first)
      for (int j = i + 1; j < TOP_N; j++)
        if (v[j] > v[i]) { uint16_t tmp = v[i]; v[i] = v[j]; v[j] = tmp; }

    format_ts(&top_rms[a][best].t, ts, sizeof(ts));
    log_message("[FRAM] top10 %c: %u %u %u %u %u %u %u %u %u %u mg (max %s)\r\n",
                axe[a], v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], ts);
    osDelay(250);                                  // let the UART task empty the queue
  }

  for (int i = 0; i < MAX_NOEUDS; i++)
  {
    if (!fram_noeuds[i].used) continue;
    format_ts(&fram_noeuds[i].t, ts, sizeof(ts));
    log_message("[FRAM] noeud %s : max %lu mg (%s)\r\n",
                fram_noeuds[i].id, (unsigned long)fram_noeuds[i].max_mg, ts);
    osDelay(250);
  }
}

// Start-up: reload the tables, or create them the first time the FRAM is used
static void fram_tables_init(void)
{
  uint32_t magic = 0;
  fram_read(FRAM_MAGIC_ADDR, (uint8_t *)&magic, sizeof(magic));

  if (magic != FRAM_MAGIC)                         // blank FRAM: write empty tables + signature
  {
    memset(top_rms, 0, sizeof(top_rms));
    memset(fram_noeuds, 0, sizeof(fram_noeuds));
    fram_write(FRAM_TOP_ADDR,  (const uint8_t *)top_rms,     sizeof(top_rms));
    fram_write(FRAM_NODE_ADDR, (const uint8_t *)fram_noeuds, sizeof(fram_noeuds));
    magic = FRAM_MAGIC;
    fram_write(FRAM_MAGIC_ADDR, (const uint8_t *)&magic, sizeof(magic));
    log_message("[FRAM] first use: tables created\r\n");
  }
  else                                             // tables kept across power-off: reload them
  {
    fram_read(FRAM_TOP_ADDR,  (uint8_t *)top_rms,     sizeof(top_rms));
    fram_read(FRAM_NODE_ADDR, (uint8_t *)fram_noeuds, sizeof(fram_noeuds));
    log_message("[FRAM] tables loaded:\r\n");
    fram_afficher();
  }
  g_fram_ready = 1;                                // AcqTask / client / server may update now
}

// AcqTask: keep the 10 largest RMS of axis a, write only the replaced record to FRAM
static void fram_top_maj(int a, uint16_t v, const RtcTime_t *t)
{
  int kmin = 0;
  for (int k = 1; k < TOP_N; k++)                  // smallest value of the current top 10
    if (top_rms[a][k].rms_mg < top_rms[a][kmin].rms_mg) kmin = k;

  if (v <= top_rms[a][kmin].rms_mg) return;        // not a new top-10 value

  top_rms[a][kmin].rms_mg = v;                     // replace the smallest one
  top_rms[a][kmin].t      = *t;
  uint32_t addr = FRAM_TOP_ADDR + (uint32_t)(a * TOP_N + kmin) * sizeof(FramTop_t);
  fram_write(addr, (const uint8_t *)&top_rms[a][kmin], sizeof(FramTop_t));
}

// Keep the largest norm of a node and write it to FRAM when exceeded
// (call with noeudsMutex taken: fram_noeuds is shared by AcqTask, client and server)
static void fram_noeud_maj(const char *id, int32_t norme)
{
  if (!g_fram_ready || norme <= 0 || id[0] == '\0' || strcmp(id, "?") == 0) return;

  int slot = -1, libre = -1;
  for (int i = 0; i < MAX_NOEUDS; i++)
  {
    if (fram_noeuds[i].used)
    {
      if (strncmp(fram_noeuds[i].id, id, sizeof(fram_noeuds[i].id)) == 0) { slot = i; break; }
    }
    else if (libre < 0)
    {
      libre = i;                                   // first free slot
    }
  }

  if (slot < 0)                                    // first data from this node
  {
    if (libre < 0) return;                         // table full
    slot = libre;
    memset(&fram_noeuds[slot], 0, sizeof(FramNode_t));
    fram_noeuds[slot].used = 1;
    strncpy(fram_noeuds[slot].id, id, sizeof(fram_noeuds[slot].id) - 1);
  }

  if ((uint32_t)norme <= fram_noeuds[slot].max_mg) return;   // not a new maximum

  fram_noeuds[slot].max_mg = (uint32_t)norme;
  fram_noeuds[slot].t      = rtc_now();
  fram_write(FRAM_NODE_ADDR + (uint32_t)slot * sizeof(FramNode_t),
             (const uint8_t *)&fram_noeuds[slot], sizeof(FramNode_t));

  if (norme > SEUIL_SECOUSSE_MG)                   // log only real shakes, not the noise
    log_message("[FRAM] nouveau max %s : %ld mg\r\n", id, (long)norme);
}

// DMA has filled the 30-element buffer (every 100 ms): wake up the acquisition task
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1 && acqTaskHandle != NULL)
  {
    g_dma_count++;                               // count DMA buffers for the timing check
    osSignalSet(acqTaskHandle, SIG_ADC);         // ISR-safe: short ISR, work done in the task
  }
}

// USER button (PC13, EXTI15_10): wake up the master task
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == USER_Btn_Pin && btnSemHandle != NULL)
  {
    osSemaphoreRelease(btnSemHandle);            // ISR-safe release of the binary semaphore
  }
}

// Called by the acquisition task at a safe point of its loop: waits here while stopped
static void park_if_stopped(volatile uint8_t *parked)
{
  if (!g_run)
  {
    *parked = 1;                                     // tell the master: stopped cleanly
    while (!g_run)
    {
      osDelay(20);                                   // sleep until the master restarts us
    }
    *parked = 0;                                     // running again
  }
}

static uint32_t maintenant_ms(void)
{
    return osKernelSysTick() * portTICK_PERIOD_MS;
}

static void attendre_reseau(void)
{
    while (!netif_is_up(&gnetif) || ip4_addr_isany_val(*netif_ip4_addr(&gnetif)))
        osDelay(100);
}

static bool json_texte(const char *json, const char *cle, char *out, int taille)
{
    char motif[32];
    snprintf(motif, sizeof(motif), "\"%s\"", cle);
    const char *p = strstr(json, motif);
    if (p == NULL) return false;
    p += strlen(motif);
    while (*p == ' ' || *p == ':') p++;
    if (*p != '"') return false;
    p++;
    int i = 0;
    while (*p != '\0' && *p != '"' && i < taille - 1) out[i++] = *p++;
    out[i] = '\0';
    return true;
}

static int32_t json_entier(const char *json, const char *cle)
{
    char motif[32];
    snprintf(motif, sizeof(motif), "\"%s\"", cle);
    const char *p = strstr(json, motif);
    if (p == NULL) return 0;
    p += strlen(motif);
    while (*p == ' ' || *p == ':') p++;
    return (int32_t)strtol(p, NULL, 10);
}

/* Cherche un noeud par son IP, le crée s'il n'existe pas.
 * À appeler avec noeudsMutex pris. Retourne NULL si la table est pleine. */
static Noeud_t *trouver_noeud(const ip_addr_t *ip)
{
    for (int i = 0; i < MAX_NOEUDS; i++)
        if (noeuds[i].actif && ip_addr_cmp(&noeuds[i].ip, ip)) return &noeuds[i];
    for (int i = 0; i < MAX_NOEUDS; i++) {
        if (!noeuds[i].actif) {
            memset(&noeuds[i], 0, sizeof(Noeud_t));
            noeuds[i].actif = true;
            ip_addr_copy(noeuds[i].ip, *ip);
            return &noeuds[i];
        }
    }
    return NULL;
}

/* LIEN AVEC LA PARTIE LOCALE :
 * la tâche de traitement appelle cette fonction après chaque calcul de RMS (1 s). */
void publier_rms(int32_t norme)
{
    osMutexWait(noeudsMutexHandle, osWaitForever);
    rms_local = norme;
    osMutexRelease(noeudsMutexHandle);
}

static int construire_message_data(char *json, int taille)
{
    int32_t norme;
    char ts[24];

    osMutexWait(noeudsMutexHandle, osWaitForever);
    norme = rms_local;
    osMutexRelease(noeudsMutexHandle);

    bool alerte = norme > SEUIL_SECOUSSE_MG;      // same criterion as the local detection
    lire_timestamp(ts, sizeof(ts));

    int n = snprintf(json, taille,
        "{\"type\":\"data\",\"id\":\"%s\",\"timestamp\":\"%s\","
        "\"acceleration\":{\"Norme RMS\":%ld},\"status\":\"%s\"}",
        NODE_ID, ts, (long)norme, alerte ? "alerte" : "normal");
    if (n >= taille) n = taille - 1;
    return n;
}

/* Collective validation, called by the client after each 60 s synchronisation:
 * shake validated if this node detected one recently AND every active node sent
 * fresh data in alert. Alarm = red LED LD3 + time-stamped UART message. */
static void analyser_secousse_collective(void)
{
  uint32_t now = maintenant_ms();
  int actifs = 0, en_alerte = 0;

  osMutexWait(noeudsMutexHandle, osWaitForever);
  for (int i = 0; i < MAX_NOEUDS; i++)
  {
    if (!noeuds[i].actif) continue;
    actifs++;
    bool frais = noeuds[i].a_des_donnees && (now - noeuds[i].data_ms < DATA_FRESH_MS);
    if (frais && (noeuds[i].alerte || noeuds[i].norme_rms > SEUIL_SECOUSSE_MG))
      en_alerte++;                                 // this node confirms a shake
  }
  osMutexRelease(noeudsMutexHandle);

  bool local  = (g_last_quake_ms != 0) && (now - g_last_quake_ms < DATA_FRESH_MS);
  bool valide = local && (actifs > 0) && (en_alerte == actifs);
  char ts[24];

  if (valide)
  {
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);   // red LED = alarm
    g_alarm = 1;
    lire_timestamp(ts, sizeof(ts));
    log_message("[ALERTE] Secousse collective validee (local + %d/%d noeuds) %s\r\n",
                en_alerte, actifs, ts);
  }
  else
  {
    if (g_alarm)                                   // alarm kept one sync period, then off
    {
      HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);
      g_alarm = 0;
      log_message("[ALERTE] Fin de l'alarme\r\n");
    }
    if (local)
      log_message("[ALERTE] Secousse locale non confirmee (%d/%d noeuds en alerte)\r\n",
                  en_alerte, actifs);
  }
}

/* ------------------- Seismic processing helpers ------------------- */

// Add one sample to the moving average and return the new average
static uint16_t ma_update(MovAvg_t *m, uint16_t x)
{
  if (m->count == MA_WINDOW)
    m->sum -= m->buf[m->idx];                        // window full: remove the oldest sample
  else
    m->count++;                                      // warm-up: window not full yet

  m->buf[m->idx] = x;                                // store the newest sample
  m->sum += x;                                       // update the running sum
  m->idx = (m->idx + 1) % MA_WINDOW;                 // move the circular index

  return (uint16_t)(m->sum / m->count);              // average of the samples in the window
}

// Integer square root (no math library / float needed)
static uint32_t isqrt64(uint64_t v)
{
  uint64_t res = 0;
  uint64_t bit = (uint64_t)1 << 62;                  // highest power of 4 <= 2^63
  while (bit > v) bit >>= 2;                         // start from the highest useful bit
  while (bit != 0)
  {
    if (v >= res + bit)
    {
      v  -= res + bit;
      res = (res >> 1) + bit;
    }
    else
    {
      res >>= 1;
    }
    bit >>= 2;
  }
  return (uint32_t)res;
}

// Clear all processing state (called at each START)
static void dsp_reset(void)
{
  memset(ma, 0, sizeof(ma));                         // empty moving averages
  memset(rms_sumsq, 0, sizeof(rms_sumsq));           // empty RMS accumulators
  rms_n  = 0;                                        // new RMS window
  warmup = 1;                                        // ignore detection during the first second
  g_quake = 0;                                       // no shake at start
  g_rms_norm_mg = 0;                                 // no vibration measured yet
  memset(lp_hist, 0, sizeof(lp_hist));               // empty low-pass filters
  memset(lp_sum, 0, sizeof(lp_sum));
  lp_idx = 0;
  memset(norm_hist, 0, sizeof(norm_hist));           // empty 60 s window
  norm_idx = 0;
  g_last_quake_ms = 0;                               // no local detection yet
  publier_rms(0);                                    // server sends 0 until the first valid second
  win_t0   = osKernelSysTick();                      // start time of the first window
  win_dma0 = g_dma_count;                            // DMA count at the start of the window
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
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_I2C1_Init();
  MX_SPI3_Init();
  /* USER CODE BEGIN 2 */

  // (needed for circular DMA; CubeMX currently generates DISABLE / SINGLE_CONV)
  hadc1.Init.DMAContinuousRequests = ENABLE;           // keep DMA requests after the first buffer
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;          // EOC at end of the 3-channel sequence
  if (HAL_ADC_Init(&hadc1) != HAL_OK)                  // re-apply ADC config (channels are kept)
  {
    Error_Handler();
  }

  // ADC + DMA and TIM2 are NOT started here: the master task starts/stops them
  /* USER CODE END 2 */

  /* Create the mutex(es) */
  /* definition and creation of noeudsMutex */
  osMutexDef(noeudsMutex);
  noeudsMutexHandle = osMutexCreate(osMutex(noeudsMutex));

  /* definition and creation of framMutex */
  osMutexDef(framMutex);
  framMutexHandle = osMutexCreate(osMutex(framMutex));

  /* definition and creation of rtcMutex */
  osMutexDef(rtcMutex);
  rtcMutexHandle = osMutexCreate(osMutex(rtcMutex));

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  osSemaphoreDef(btnSem);
  btnSemHandle = osSemaphoreCreate(osSemaphore(btnSem), 1);  // created available (taken once in MasterTask)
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

  /* definition and creation of masterTask */
  osThreadDef(masterTask, MasterTask, osPriorityIdle, 0, 256);
  masterTaskHandle = osThreadCreate(osThread(masterTask), NULL);

  /* definition and creation of acqTask */
  osThreadDef(acqTask, AcqTask, osPriorityNormal, 0, 256);
  acqTaskHandle = osThreadCreate(osThread(acqTask), NULL);

  /* definition and creation of serverTask */
  osThreadDef(serverTask, StartServerTask, osPriorityBelowNormal, 0, 1024);
  serverTaskHandle = osThreadCreate(osThread(serverTask), NULL);

  /* definition and creation of clientTask */
  osThreadDef(clientTask, StartClientTask, osPriorityBelowNormal, 0, 1024);
  clientTaskHandle = osThreadCreate(osThread(clientTask), NULL);

  /* definition and creation of listenTask */
  osThreadDef(listenTask, StartListenTask, osPriorityBelowNormal, 0, 1024);
  listenTaskHandle = osThreadCreate(osThread(listenTask), NULL);

  /* definition and creation of rtcTask */
  osThreadDef(rtcTask, StartRtcTask, osPriorityBelowNormal, 0, 512);
  rtcTaskHandle = osThreadCreate(osThread(rtcTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */

  osThreadSuspend(heartBeatTaskHandle);                      // heartbeat paused until START
  osThreadSuspend(broadcastTaskHandle);                      // broadcast paused until START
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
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
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x20303E5D;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 9599;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(FRAM_CS_GPIO_Port, FRAM_CS_Pin, GPIO_PIN_SET);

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

  /*Configure GPIO pin : FRAM_CS_Pin */
  GPIO_InitStruct.Pin = FRAM_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(FRAM_CS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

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

/* USER CODE BEGIN Header_MasterTask */
/**
* @brief Function implementing the masterTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_MasterTask */
void MasterTask(void const * argument)
{
  /* USER CODE BEGIN MasterTask */
  osSemaphoreWait(btnSemHandle, 0);                  // CMSIS V1 creates it "available": take it once


  while (netif_default == NULL)                      // set by MX_LWIP_Init() once gnetif is added
  {
    osDelay(10);
  }
  // NTP synchronisation at system start-up: defaultTask keeps trying until synced or timeout
  log_message("[NTP] synchronisation au demarrage...\r\n");
  uint32_t t_ntp = osKernelSysTick();
  while (!is_synced && (osKernelSysTick() - t_ntp < NTP_BOOT_TIMEOUT_MS))
  {
    osDelay(100);
  }
  if (is_synced)
    log_message("[NTP] heure synchronisee\r\n");
  else
    log_message("[NTP] pas de reponse: nouvel essai apres START\r\n");
  osThreadSuspend(defaultTaskHandle);                // no NTP / DNS attempts while stopped

  log_message("\r\n[MASTER] ready - press USER button to start\r\n");

  for (;;)
  {
    osSemaphoreWait(btnSemHandle, osWaitForever);    // blocked until the button ISR
    osDelay(50);                                     // debounce
    while (osSemaphoreWait(btnSemHandle, 0) == osOK) {} // drop the bounces

    if (!g_run)                                      // ---------- START ----------
    {
      HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buffer, BUFFER_SIZE); // circular DMA, 30 samples
      HAL_TIM_Base_Start(&htim2);                    // TRGO every 10 ms -> 100 Hz sampling
      g_run = 1;                                     // release the acquisition task
      osThreadResume(defaultTaskHandle);
      osThreadResume(heartBeatTaskHandle);
      osThreadResume(broadcastTaskHandle);
      log_message("[MASTER] START: acquisition, heartbeat, broadcast, NTP running\r\n");
    }
    else                                             // ---------- STOP ----------
    {
      osThreadSuspend(defaultTaskHandle);
      osThreadSuspend(heartBeatTaskHandle);
      osThreadSuspend(broadcastTaskHandle);
      HAL_GPIO_WritePin(LD1_GPIO_Port, LD1_Pin, GPIO_PIN_RESET); // green LED off while stopped
      HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET); // alarm off while stopped
      g_alarm = 0;

      g_run = 0;                                     // ask AcqTask to stop at a safe point
      HAL_TIM_Base_Stop(&htim2);                     // no more ADC triggers
      HAL_ADC_Stop_DMA(&hadc1);                      // stop ADC + DMA

      uint32_t t0 = osKernelSysTick();               // wait until AcqTask is parked
      while (!g_parked_acq && (osKernelSysTick() - t0 < STOP_TIMEOUT))
      {
        osDelay(10);
      }

      if (g_parked_acq)
        log_message("[MASTER] STOP: all tasks stopped cleanly\r\n");
      else
        log_message("[MASTER] STOP: timeout (acq=%u)\r\n", g_parked_acq);
    }
  }
  /* USER CODE END MasterTask */
}

/* USER CODE BEGIN Header_AcqTask */
/**
* @brief Function implementing the acqTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_AcqTask */
void AcqTask(void const * argument)
{
  /* USER CODE BEGIN AcqTask */
  osEvent evt;
  const char axis_name[NB_CHANNELS] = {'X', 'Y', 'Z'};  // labels for the log messages

  for (;;)
  {
    if (!g_run)
    {
      park_if_stopped(&g_parked_acq);                // safe point: wait here while stopped
      dsp_reset();                                   // START again: restart processing from zero
    }

    evt = osSignalWait(SIG_ADC, 200);                // DMA buffer full every 100 ms (10 samples/axis)
    if (evt.status != osEventSignal || !g_run)
      continue;                                      // timeout or stopped meanwhile

    // Process every raw sample of the buffer (100 Hz per axis)
    for (int i = 0; i < NB_SAMPLES; i++)
    {
      for (int a = 0; a < NB_CHANNELS; a++)          // a = 0:X, 1:Y, 2:Z (interleaved buffer)
      {
        uint16_t smp = adc_buffer[NB_CHANNELS * i + a];  // raw ADC sample
        // LP_LEN-sample low-pass filter: averages the raw samples to reduce the noise
        lp_sum[a] -= lp_hist[a][lp_idx];                 // remove the oldest of the LP_LEN samples
        lp_hist[a][lp_idx] = smp;                        // store the newest
        lp_sum[a] += smp;
        uint16_t raw = (ma[a].count < LP_LEN) ? smp      // first LP_LEN-1 samples: filter not full yet
                                              : (uint16_t)(lp_sum[a] / LP_LEN); // filtered sample (mean of last LP_LEN)
        uint16_t avg = ma_update(&ma[a], raw);           // 1 s moving average = static level (gravity + offset)
        int32_t  dev = (int32_t)raw - (int32_t)avg;      // dynamic part = vibration
        rms_sumsq[a] += (uint32_t)(dev * dev);           // accumulate squares for the RMS
        g_ma[a] = avg;                                   // keep last average for other tasks
      }
      lp_idx = (lp_idx + 1) % LP_LEN;                // next slot of the low-pass filters
      rms_n++;                                       // one more sample in the RMS window

      if (rms_n >= RMS_WINDOW)                       // 100 samples = 1 s -> compute RMS
      {
        uint16_t max_mg = 0;                         // largest RMS among the 3 axes
        int      max_axis = 0;                       // axis with the largest RMS

        for (int a = 0; a < NB_CHANNELS; a++)
        {
          // RMS in mg = sqrt(mean(dev^2)) * 1000 / COUNTS_PER_G, done in integers
          uint64_t ms = ((uint64_t)rms_sumsq[a] * 1000000ULL) /
                        ((uint64_t)RMS_WINDOW * COUNTS_PER_G * COUNTS_PER_G);
          g_rms_mg[a] = (uint16_t)isqrt64(ms);       // RMS amplitude of this axis (mg)
          rms_sumsq[a] = 0;                          // start a new 1 s window

          if (g_rms_mg[a] > max_mg)
          {
            max_mg   = g_rms_mg[a];
            max_axis = a;
          }
        }
        rms_n = 0;                                   // start a new 1 s window

        // RMS norm of the 3 axes = sqrt(X^2 + Y^2 + Z^2), in mg
        uint64_t n2 = (uint64_t)g_rms_mg[0] * g_rms_mg[0]
                    + (uint64_t)g_rms_mg[1] * g_rms_mg[1]
                    + (uint64_t)g_rms_mg[2] * g_rms_mg[2];
        g_rms_norm_mg = isqrt64(n2);                 // global vibration amplitude (mg)

        // 60 s window: the server sends the largest norm of the last minute
        // (first second after START: moving average not settled yet -> 0)
        norm_hist[norm_idx] = warmup ? 0 : (uint16_t)g_rms_norm_mg;
        norm_idx = (norm_idx + 1) % MAX_WINDOW_S;
        uint16_t max60 = 0;
        for (int k = 0; k < MAX_WINDOW_S; k++)
          if (norm_hist[k] > max60) max60 = norm_hist[k];
        publier_rms((int32_t)max60);

        // FRAM: 10 largest RMS per axis + largest norm of this node
        if (!warmup && g_fram_ready)
        {
          RtcTime_t t = rtc_now();
          for (int a = 0; a < NB_CHANNELS; a++)
            fram_top_maj(a, g_rms_mg[a], &t);
          osMutexWait(noeudsMutexHandle, osWaitForever);
          fram_noeud_maj(NODE_ID, (int32_t)g_rms_norm_mg);
          osMutexRelease(noeudsMutexHandle);
        }

        // One line per second: moving average (counts) + RMS amplitude (mg)
        // Timing check: time and DMA buffers needed for these 100 samples
        uint32_t now  = osKernelSysTick();           // current tick (1 tick = 1 ms)
        uint32_t dt   = now - win_t0;                // window duration, expected ~1000 ms
        uint32_t ndma = g_dma_count - win_dma0;      // DMA buffers in the window, expected 10
        win_t0   = now;                              // next window starts now
        win_dma0 = g_dma_count;

        // One line per second: moving average, RMS amplitude and timing
        log_message("[DSP] MA X=%u Y=%u Z=%u | RMS X=%u Y=%u Z=%u N=%lu mg | %lu ms %lu DMA\r\n",
                    g_ma[0], g_ma[1], g_ma[2],
                    g_rms_mg[0], g_rms_mg[1], g_rms_mg[2], (unsigned long)g_rms_norm_mg,
                    (unsigned long)dt, (unsigned long)ndma);

        if (warmup)                                  // first second: average not settled yet
        {
          warmup = 0;                                // detection enabled from now on
        }
        else if (g_rms_norm_mg > SEUIL_SECOUSSE_MG)  // ---- shake in progress (norm N) ----
        {
          if (!g_quake)                              // print only when the shake starts
            log_message("[SEISME] Secousse ! N = %lu mg, axe max %c = %u mg\r\n",
                        (unsigned long)g_rms_norm_mg, axis_name[max_axis], max_mg);
          g_quake = 1;
          g_last_quake_ms = maintenant_ms();         // used by the collective validation
        }
        else if (g_quake)                            // ---- shake just ended ----
        {
          g_quake = 0;
          log_message("[SEISME] Fin de secousse\r\n");
        }
      }
    }
  }
  /* USER CODE END AcqTask */
}

/* USER CODE BEGIN Header_StartServerTask */
/**
* @brief Function implementing the serverTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartServerTask */
void StartServerTask(void const * argument)
{
  /* USER CODE BEGIN StartServerTask */
  attendre_reseau();

  struct netconn *conn, *newconn;
  struct netbuf *buf;
  char data[256];
  u16_t len;

  conn = netconn_new(NETCONN_TCP);
  netconn_bind(conn, IP_ADDR_ANY, PORT);
  netconn_listen(conn);
  netconn_set_recvtimeout(conn, 1000);
  for(;;) {
    if (netconn_accept(conn, &newconn) == ERR_OK) {
      netconn_set_recvtimeout(newconn, 2000);
      if (netconn_recv(newconn, &buf) == ERR_OK) {
        len = netbuf_copy(buf, data, sizeof(data) - 1);
        data[len] = '\0';
        netbuf_delete(buf);

        char type[16] = "", id[24] = "?";
        json_texte(data, "type", type, sizeof(type));
        json_texte(data, "id", id, sizeof(id));

        if (strcmp(type, "data") == 0) {             // data pushed by another node: store it
          char status[16] = "normal", ts[24] = "";
          json_texte(data, "status", status, sizeof(status));
          json_texte(data, "timestamp", ts, sizeof(ts));
          const char *acc = strstr(data, "\"acceleration\"");          // spec format: nested in "acceleration"
          int32_t norme = json_entier(acc != NULL ? acc : data, "Norme RMS"); // otherwise flat format

          ip_addr_t src;
          u16_t port;
          netconn_peer(newconn, &src, &port);        // sender IP = key of the node table
          osMutexWait(noeudsMutexHandle, osWaitForever);
          Noeud_t *nd = trouver_noeud(&src);
          if (nd != NULL) {
            strcpy(nd->id, id);
            nd->vu_ms = maintenant_ms();
            nd->a_des_donnees = true;
            nd->norme_rms = norme;
            nd->alerte = (strcmp(status, "alerte") == 0);
            strcpy(nd->timestamp, ts);
            nd->data_ms = maintenant_ms();           // fresh data for the collective validation
          }
          fram_noeud_maj(id, norme);                 // largest norm of this node in FRAM
          osMutexRelease(noeudsMutexHandle);
          log_message("[SERVER] Donnees de %s : Norme RMS=%ld %s\r\n", id, (long)norme, status);
        }

        // Always answer with our own data: nodes that wait for a reply use it, the others ignore it
        char reponse[256];
        int n = construire_message_data(reponse, sizeof(reponse));
        netconn_write(newconn, reponse, n, NETCONN_COPY);
        log_message("[SERVER] Reponse envoyee a %s\r\n", id);
      }
      else {
        log_message("[SERVER] No reception.\r\n");
      }
      netconn_close(newconn);
      netconn_delete(newconn);
    }
    else {
    }
    osDelay(50);
  }
  /* USER CODE END StartServerTask */
}

/* USER CODE BEGIN Header_StartClientTask */
/**
* @brief Function implementing the clientTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartClientTask */
void StartClientTask(void const * argument)
{
  /* USER CODE BEGIN StartClientTask */
  attendre_reseau();

  for(;;)
  {
    osDelay(PERIODE_SYNC_MS);

    ip_addr_t dest[MAX_NOEUDS];
    char ids[MAX_NOEUDS][24];
    int nb = 0;
    osMutexWait(noeudsMutexHandle, osWaitForever);
    for (int i = 0; i < MAX_NOEUDS; i++) {
      if (noeuds[i].actif) {
        ip_addr_copy(dest[nb], noeuds[i].ip);
        strcpy(ids[nb], noeuds[i].id);
        nb++;
      }
    }
    osMutexRelease(noeudsMutexHandle);

    if (nb == 0) {
      log_message("[CLIENT] Aucun noeud detecte\r\n");
      analyser_secousse_collective();              // no node: alarm cannot be validated
      continue;
    }

    // Our data message (max norm of the last 60 s), pushed to every node as in the spec
    char requete[256];
    int lr = construire_message_data(requete, sizeof(requete));

    for (int i = 0; i < nb; i++)
    {
      struct netconn *conn = netconn_new(NETCONN_TCP);
      if (conn == NULL) {
        log_message("[CLIENT] No connection available.\r\n");
        continue;
      }
      netconn_set_recvtimeout(conn, 1000);           // a reply is optional: do not wait too long

      if (netconn_connect(conn, &dest[i], PORT) == ERR_OK) {
        netconn_write(conn, requete, lr, NETCONN_COPY);

        struct netbuf *buf;
        if (netconn_recv(conn, &buf) == ERR_OK) {
          char rep[256];
          u16_t len = netbuf_copy(buf, rep, sizeof(rep) - 1);
          rep[len] = '\0';
          netbuf_delete(buf);

          char status[16] = "normal", ts[24] = "";
          int32_t norme = 0;
          json_texte(rep, "status", status, sizeof(status));
          json_texte(rep, "timestamp", ts, sizeof(ts));
          const char *acc = strstr(rep, "\"acceleration\"");           // spec format: nested in "acceleration"
          norme = json_entier(acc != NULL ? acc : rep, "Norme RMS");     // otherwise flat format

          osMutexWait(noeudsMutexHandle, osWaitForever);
          Noeud_t *nd = trouver_noeud(&dest[i]);
          if (nd != NULL) {
            nd->a_des_donnees = true;
            nd->norme_rms = norme;
            nd->alerte = (strcmp(status, "alerte") == 0);
            strcpy(nd->timestamp, ts);
            nd->data_ms = maintenant_ms();           // fresh data for the collective validation
          }
          fram_noeud_maj(ids[i], norme);             // largest norm of this node in FRAM
          osMutexRelease(noeudsMutexHandle);

          log_message("[CLIENT] %s : Norme RMS=%ld %s\r\n", ids[i], (long)norme, status);
        }
        else {                                       // push-only nodes close without answering
          log_message("[CLIENT] %s : donnees envoyees (pas de reponse)\r\n", ids[i]);
        }
      }
      else {
        log_message("[CLIENT] Could not reach %s.\r\n", ids[i]);
      }
      netconn_close(conn);
      netconn_delete(conn);
    }

    analyser_secousse_collective();                // all nodes polled: validate a collective shake
  }
  /* USER CODE END StartClientTask */
}

/* USER CODE BEGIN Header_StartListenTask */
/**
* @brief Function implementing the listenTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartListenTask */
void StartListenTask(void const * argument)
{
  /* USER CODE BEGIN StartListenTask */
  attendre_reseau();

  struct netconn *conn;
  struct netbuf *buf;

  conn = netconn_new(NETCONN_UDP);
  netconn_bind(conn, IP_ADDR_ANY, PORT);
  netconn_set_recvtimeout(conn, 1000);

  for(;;)
  {
    if (netconn_recv(conn, &buf) == ERR_OK) {
      char msg[256], type[16] = "", id[24] = "?";
      ip_addr_t src;
      ip_addr_copy(src, *netbuf_fromaddr(buf));
      u16_t n = netbuf_copy(buf, msg, sizeof(msg) - 1);
      msg[n] = '\0';
      netbuf_delete(buf);

      bool moi = ip_addr_cmp(&src, &gnetif.ip_addr);
      if (!moi && json_texte(msg, "type", type, sizeof(type)) && strcmp(type, "presence") == 0) {
        json_texte(msg, "id", id, sizeof(id));
        osMutexWait(noeudsMutexHandle, osWaitForever);
        Noeud_t *nd = trouver_noeud(&src);
        bool nouveau = (nd != NULL && nd->vu_ms == 0);
        if (nd != NULL) {
          strcpy(nd->id, id);
          nd->vu_ms = maintenant_ms();
          if (nd->vu_ms == 0) nd->vu_ms = 1;
        }
        osMutexRelease(noeudsMutexHandle);
        if (nouveau) log_message("[LISTEN] Nouveau noeud : %s (%s)\r\n", id, ipaddr_ntoa(&src));
      }
    }

    uint32_t now = maintenant_ms();
    osMutexWait(noeudsMutexHandle, osWaitForever);
    for (int i = 0; i < MAX_NOEUDS; i++) {
      if (noeuds[i].actif && now - noeuds[i].vu_ms > TIMEOUT_NOEUD_MS) {
        noeuds[i].actif = false;
        log_message("[LISTEN] Noeud perdu : %s\r\n", noeuds[i].id);
      }
    }
    osMutexRelease(noeudsMutexHandle);
  }
  /* USER CODE END StartListenTask */
}

/* USER CODE BEGIN Header_StartRtcTask */
/**
* @brief Function implementing the rtcTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRtcTask */
void StartRtcTask(void const * argument)
{
  /* USER CODE BEGIN StartRtcTask */
  osDelay(1100);                                   // BQ32000 registers valid ~1 s after power-up

  if (bq32000_init() == HAL_OK)
    log_message("[RTC] BQ32000 detected\r\n");
  else
    log_message("[RTC] BQ32000 not responding (I2C)\r\n");

#if RTC_SET_MANUAL
  RtcTime_t init = { 0, 45, 19,                    // sec, min, hour (UTC)
                     7, 12, 12, 26 };              // weekday (Sat = 7), day, month, year (2026)
  bq32000_set_time(&init);                         // one-shot manual setting (test without network)
  log_message("[RTC] time set manually\r\n");
#endif

  if (fram_selftest())
  {
    log_message("[FRAM] self test OK\r\n");
    fram_tables_init();                            // reload (or create) top 10 + node maxima
  }
  else
  {
    log_message("[FRAM] self test FAILED (SPI): no FRAM storage\r\n");
  }

  for (;;)
  {
    if (ntp_epoch != 0)                            // new NTP time available
    {
      time_t raw = ntp_epoch;
      struct tm *tm = gmtime(&raw);                // UTC broken-down time
      RtcTime_t nt = { tm->tm_sec, tm->tm_min, tm->tm_hour,
                       tm->tm_wday + 1, tm->tm_mday, tm->tm_mon + 1,
                       tm->tm_year - 100 };        // tm_year counts from 1900
      ntp_epoch = 0;
      if (bq32000_set_time(&nt) == HAL_OK)
        log_message("[RTC] set from NTP\r\n");
      else
        log_message("[RTC] NTP write failed\r\n");
    }

    RtcTime_t t;
    if (bq32000_read_time(&t) == HAL_OK)
    {
      osMutexWait(rtcMutexHandle, osWaitForever);
      g_rtc = t;                                   // publish for lire_timestamp()
      osMutexRelease(rtcMutexHandle);
      g_rtc_ok = 1;
    }
    else
    {
      g_rtc_ok = 0;
      log_message("[RTC] read error\r\n");
    }

    osDelay(500);                                  // 2 reads/s: timestamp at most 0.5 s late
  }
  /* USER CODE END StartRtcTask */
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
