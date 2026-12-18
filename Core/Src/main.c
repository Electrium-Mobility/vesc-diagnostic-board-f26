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
#include "app_fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include <stdio.h>
#include "ff.h"

/* FatFs objects defined in app_fatfs.c */
extern FATFS USERFatFs;
extern FIL   USERFile;
extern char  USERPath[4];
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* one received CAN frame, as stored in the ring buffer */
typedef struct {
  uint32_t id;
  uint8_t  data[8];
} can_msg_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SD_DEBUG          1          /* 1 = print every SD init step on the serial port */
#define LOG_PERIOD_MS     100U       /* one CSV row every 100 ms */
#define SYNC_PERIOD_MS    1000U      /* flush the file to the card every 1 s */
#define PRINT_PERIOD_MS   1000U      /* serial status line every 1 s */
#define CAN_RING_SIZE     128U       /* must be a power of 2 */
#define VESC_ID_STATUS1   0x094DUL   /* CAN_PACKET_STATUS   (9),  VESC ID 77 */
#define VESC_ID_STATUS4   0x104DUL   /* CAN_PACKET_STATUS_4 (16), VESC ID 77 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;
ADC_HandleTypeDef hadc1;

FDCAN_HandleTypeDef hfdcan1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint8_t sector[512];

static can_msg_t          can_ring[CAN_RING_SIZE];
static volatile uint32_t  can_head = 0;      /* written by the CAN interrupt */
static volatile uint32_t  can_tail = 0;      /* written by the main loop */
static volatile uint32_t  can_dropped = 0;   /* frames lost because the ring was full */
static uint32_t           can_rx_count = 0;
static uint32_t           can_last_rx_tick = 0;
static int32_t            last_erpm = 0;
static int16_t            last_fet_x10 = 0;
static int16_t            last_motor_x10 = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
uint8_t sd_init(void);
uint8_t sd_is_ready(void);
uint8_t sd_read_block(uint32_t sector_num, uint8_t *dest);
uint8_t sd_write_block(uint32_t sector_num, const uint8_t *src);
uint8_t sd_sync(void);
static void can_process(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ==== SD DRIVER BEGIN (SPI mode, 512-byte blocks) ==== */
#define SD_OK          0
#define SD_ERR_SPI     1   /* could not change the SPI clock        */
#define SD_ERR_CMD0    2   /* no 0x01 reply to CMD0 (no card?)      */
#define SD_ERR_CMD8    3   /* bad CMD8 reply                        */
#define SD_ERR_ACMD41  4   /* card never left idle (1 s timeout)    */
#define SD_ERR_CMD58   5   /* OCR read failed                       */
#define SD_ERR_CMD16   6   /* block length set failed (SDSC only)   */

/* APB2 is 85 MHz: /16 = 5.3 MHz. Try SPI_BAUDRATEPRESCALER_8 later if wiring is short. */
#define SD_FAST_PRESCALER  SPI_BAUDRATEPRESCALER_16

#if SD_DEBUG
#define SD_LOG(...)  printf(__VA_ARGS__)
#else
#define SD_LOG(...)  ((void)0)
#endif

static uint8_t sd_hc = 0;      /* 1 = SDHC/SDXC (block addressing), 0 = SDSC (byte addressing) */
static uint8_t sd_ready = 0;

uint8_t spi_xfer(uint8_t tx)
{
    uint8_t rx = 0xFF;
    HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 100);
    return rx;
}

void cs_low(void){
	HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_RESET);
}

void cs_high(void){
	HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);
}

/* CS high plus 8 clocks so the card lets go of MISO */
static void sd_deselect(void)
{
    cs_high();
    spi_xfer(0xFF);
}

/* The card holds MISO low while it is busy. Returns 1 once it reads 0xFF, 0 on timeout. */
static uint8_t sd_wait_ready(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    do {
        if (spi_xfer(0xFF) == 0xFF) {
            return 1;
        }
    } while ((HAL_GetTick() - t0) < timeout_ms);
    return 0;
}

/* CS low, then wait until the card is not busy. Used before read, write and sync. */
static uint8_t sd_select(void)
{
    cs_low();
    if (!sd_wait_ready(500)) {
        sd_deselect();
        return 0;
    }
    return 1;
}

static uint8_t sd_set_speed(uint32_t prescaler)
{
    hspi1.Init.BaudRatePrescaler = prescaler;
    return (HAL_SPI_Init(&hspi1) == HAL_OK) ? 0 : 1;
}

/* 6-byte command frame, then up to 10 reads for R1 (bit 7 clear). Returns 0xFF if the
 * card never answered. Chip select is handled by the caller. */
uint8_t sd_send_cmd(uint8_t cmd, uint32_t arg){
	spi_xfer(0x40 | cmd);
	spi_xfer((uint8_t)(arg >> 24));
	spi_xfer((uint8_t)(arg >> 16));
	spi_xfer((uint8_t)(arg >> 8));
	spi_xfer((uint8_t) arg);
	uint8_t crc = 0x01;
	if(cmd == 0){
		crc = 0x95;
	}
	if(cmd == 8){
		crc = 0x87;
	}
	spi_xfer(crc);
	for(int i=0; i<10; i++){
		uint8_t ret_byte = spi_xfer(0xFF);
		if((ret_byte & 0x80) == 0){
			return ret_byte;
		}
	}
	return 0xFF;
}

uint8_t sd_is_ready(void)
{
    return sd_ready;
}

/* Returns SD_OK (0) or one of the SD_ERR_* codes. */
uint8_t sd_init(void)
{
    uint8_t r;
    uint8_t ocr[4];

    sd_ready = 0;
    sd_hc = 0;

    if (sd_set_speed(SPI_BAUDRATEPRESCALER_256)) return SD_ERR_SPI;   /* ~332 kHz, under the 400 kHz limit */

    cs_high();
    for (int i = 0; i < 10; i++) spi_xfer(0xFF);                      /* 80 clocks with CS high */

    /* CMD0: go idle. Only 0x01 counts as a pass (0x00 or 0xFF mean no card / not idle). */
    int tries = 0;
    do {
        cs_low();
        r = sd_send_cmd(0, 0);
        sd_deselect();
        SD_LOG("cmd0 = 0x%02X\r\n", r);
    } while (r != 0x01 && ++tries < 5);
    if (r != 0x01) return SD_ERR_CMD0;

    /* CMD8: v2 cards echo 0x1AA. v1 cards answer 0x05 (idle + illegal command). */
    cs_low();
    r = sd_send_cmd(8, 0x000001AA);
    for (int i = 0; i < 4; i++) ocr[i] = spi_xfer(0xFF);
    sd_deselect();
    SD_LOG("cmd8 r1 = 0x%02X, extra: %02X %02X %02X %02X\r\n", r, ocr[0], ocr[1], ocr[2], ocr[3]);

    uint8_t v2 = 0;
    if (r == 0x01) {
        if (ocr[2] != 0x01 || ocr[3] != 0xAA) return SD_ERR_CMD8;
        v2 = 1;
    } else if (r != 0x05) {
        return SD_ERR_CMD8;
    }

    /* ACMD41 (CMD55 then CMD41) until the card leaves idle. HCS bit only for v2 cards. */
    uint32_t t0 = HAL_GetTick();
    do {
        cs_low(); sd_send_cmd(55, 0); sd_deselect();
        cs_low(); r = sd_send_cmd(41, v2 ? 0x40000000UL : 0UL); sd_deselect();
    } while (r != 0x00 && (HAL_GetTick() - t0) < 1000);
    SD_LOG("acmd41 r1 = 0x%02X, took %lu ms\r\n", r, (unsigned long)(HAL_GetTick() - t0));
    if (r != 0x00) return SD_ERR_ACMD41;

    /* CMD58: read OCR. Bit 30 (CCS) set = SDHC/SDXC, block addressing. */
    if (v2) {
        cs_low();
        r = sd_send_cmd(58, 0);
        for (int i = 0; i < 4; i++) ocr[i] = spi_xfer(0xFF);
        sd_deselect();
        SD_LOG("cmd58 r1 = 0x%02X, ocr: %02X %02X %02X %02X\r\n", r, ocr[0], ocr[1], ocr[2], ocr[3]);
        if (r != 0x00) return SD_ERR_CMD58;
        sd_hc = (ocr[0] & 0x40) ? 1 : 0;
    }

    /* SDSC cards: force 512-byte blocks. */
    if (!sd_hc) {
        cs_low();
        r = sd_send_cmd(16, 512);
        sd_deselect();
        if (r != 0x00) return SD_ERR_CMD16;
    }

    if (sd_set_speed(SD_FAST_PRESCALER)) return SD_ERR_SPI;

    sd_ready = 1;
    return SD_OK;
}

/* 0 = ok, 1 = failed */
uint8_t sd_read_block(uint32_t sector_num, uint8_t *dest)
{
    uint8_t status = 1;
    uint32_t addr = sd_hc ? sector_num : (sector_num * 512UL);

    if (!sd_select()) return 1;

    if (sd_send_cmd(17, addr) == 0x00) {
        uint8_t token = 0xFF;
        uint32_t t1 = HAL_GetTick();
        while (token != 0xFE && (HAL_GetTick() - t1) < 200) {
            token = spi_xfer(0xFF);
        }
        if (token == 0xFE) {
            for (int i = 0; i < 512; i++) {
                dest[i] = spi_xfer(0xFF);
            }
            spi_xfer(0xFF);   /* CRC byte 1, thrown away */
            spi_xfer(0xFF);   /* CRC byte 2, thrown away */
            status = 0;
        }
    }

    sd_deselect();
    return status;
}

/* 0 = ok, 1 = failed */
uint8_t sd_write_block(uint32_t sector_num, const uint8_t *src)
{
    uint8_t status = 1;
    uint32_t addr = sd_hc ? sector_num : (sector_num * 512UL);

    if (!sd_select()) return 1;

    if (sd_send_cmd(24, addr) == 0x00) {
        spi_xfer(0xFF);                 /* one idle byte before the data token */
        spi_xfer(0xFE);                 /* start-of-block token for a single write */
        for (int i = 0; i < 512; i++) {
            spi_xfer(src[i]);
        }
        spi_xfer(0xFF);                 /* dummy CRC */
        spi_xfer(0xFF);

        uint8_t resp = spi_xfer(0xFF);  /* data response: xxx00101 = accepted */
        if ((resp & 0x1F) == 0x05) {
            if (sd_wait_ready(500)) {   /* card is programming flash until MISO goes high */
                status = 0;
            }
        }
    }

    sd_deselect();
    return status;
}

/* 0 = card idle, 1 = still busy after the timeout */
uint8_t sd_sync(void)
{
    if (!sd_select()) return 1;
    sd_deselect();
    return 0;
}
/* ==== SD DRIVER END ==== */

/* ---- CAN receive: interrupt -> ring buffer -> main loop ---- */

/* Called by HAL_FDCAN_IRQHandler for every new frame in RX FIFO 0. Runs in interrupt context. */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) {
        return;
    }
    FDCAN_RxHeaderTypeDef h;
    uint8_t d[8];

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U) {
        memset(d, 0, sizeof(d));
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &h, d) != HAL_OK) {
            break;
        }
        uint32_t head = can_head;
        uint32_t next = (head + 1U) & (CAN_RING_SIZE - 1U);
        if (next == can_tail) {
            can_dropped++;              /* ring full: drop the frame */
            continue;
        }
        can_ring[head].id = h.Identifier;
        memcpy(can_ring[head].data, d, sizeof(d));
        __DMB();                        /* data must be stored before the index moves */
        can_head = next;
    }
}

/* Not defined in stm32g4xx_it.c, so it lives here. */
void FDCAN1_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan1);
}

/* Main loop: empty the ring and keep the latest VESC values. */
static void can_process(void)
{
    while (can_tail != can_head) {
        __DMB();
        can_msg_t m = can_ring[can_tail];
        can_tail = (can_tail + 1U) & (CAN_RING_SIZE - 1U);

        can_rx_count++;
        can_last_rx_tick = HAL_GetTick();

        if (m.id == VESC_ID_STATUS1) {
            last_erpm = (int32_t)( ((uint32_t)m.data[0] << 24)
                                 | ((uint32_t)m.data[1] << 16)
                                 | ((uint32_t)m.data[2] << 8)
                                 |  (uint32_t)m.data[3] );
        } else if (m.id == VESC_ID_STATUS4) {
            last_fet_x10   = (int16_t)(((uint16_t)m.data[0] << 8) | m.data[1]);
            last_motor_x10 = (int16_t)(((uint16_t)m.data[2] << 8) | m.data[3]);
        }
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint32_t rst_csr = RCC->CSR;      /* reset cause, printed once the serial port is up */
  RCC->CSR |= RCC_CSR_RMVF;         /* clear the flags so the next boot reports fresh ones */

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
  MX_ADC1_Init();
  MX_FDCAN1_Init();
  MX_I2C1_Init();
  if (MX_FATFS_Init() != APP_OK) {
    Error_Handler();
  }
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  uint8_t pwr = 0;
  HAL_I2C_Mem_Write(&hi2c1, 0x68 << 1, 0x6B, I2C_MEMADD_SIZE_8BIT, &pwr, 1, 100);
  /* USER CODE END 2 */

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  printf("\r\nreset cause:%s%s%s%s%s%s\r\n",
         (rst_csr & RCC_CSR_PINRSTF)  ? " NRST-pin"  : "",
         (rst_csr & RCC_CSR_BORRSTF)  ? " BOR/POR"   : "",
         (rst_csr & RCC_CSR_SFTRSTF)  ? " software"  : "",
         (rst_csr & RCC_CSR_IWDGRSTF) ? " IWDG"      : "",
         (rst_csr & RCC_CSR_WWDGRSTF) ? " WWDG"      : "",
         (rst_csr & RCC_CSR_LPWRRSTF) ? " low-power" : "");

  /* ---- CAN: accept everything into FIFO 0, receive by interrupt ---- */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    Error_Handler();
  }
  hfdcan1.Instance->ILE |= 0x1U;                     /* ILE bit 0 = enable interrupt line 0 */
  HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  HAL_StatusTypeDef st_can = HAL_FDCAN_Start(&hfdcan1);
  printf("can start = %d\r\n", st_can);

  /* ---- IMU: one WHO_AM_I check at boot ---- */
  uint8_t who = 0;
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, 0x68 << 1, 0x75, I2C_MEMADD_SIZE_8BIT, &who, 1, 100);
  printf("imu status = %d, who_am_i = 0x%02X\r\n", st, who);

  /* ---- SD card + FatFs ---- */
  uint8_t sd_log_ok = 0;
  uint8_t sd_rc = sd_init();
  printf("sd_init = %d (0 ok, 1 spi, 2 cmd0, 3 cmd8, 4 acmd41, 5 cmd58, 6 cmd16), hc = %d\r\n", sd_rc, sd_hc);

  if (sd_rc == SD_OK)
  {
      if (sd_read_block(0, sector) == 0) {
          printf("sector 0 bytes 510/511 = %02X %02X (55 AA = formatted)\r\n", sector[510], sector[511]);
      } else {
          printf("sector 0 read failed\r\n");
      }

      FRESULT fr = f_mount(&USERFatFs, USERPath, 1);      /* 1 = mount now */
      printf("f_mount = %d\r\n", fr);
      if (fr == FR_NO_FILESYSTEM) {
          printf("card has no FAT filesystem: format it as FAT32 on a PC\r\n");
      }
      if (fr == FR_OK)
      {
          fr = f_open(&USERFile, "LOG.CSV", FA_OPEN_ALWAYS | FA_WRITE);
          printf("f_open = %d\r\n", fr);
          if (fr == FR_OK)
          {
              fr = f_lseek(&USERFile, f_size(&USERFile));   /* append */
              if (fr == FR_OK)
              {
                  UINT bw;
                  if (f_size(&USERFile) == 0) {
                      static const char hdr[] = "tick_ms,th1,th2,imu_ok,ax,ay,az,erpm,fet_x10,motor_x10,can_drop,can_age_ms\r\n";
                      f_write(&USERFile, hdr, sizeof(hdr) - 1, &bw);
                  }
                  fr = f_sync(&USERFile);
                  printf("header/sync = %d\r\n", fr);
                  if (fr == FR_OK) {
                      sd_log_ok = 1;
                  }
              }
          }
      }
  }
  printf("sd logging = %s\r\n", sd_log_ok ? "ON" : "OFF");

  uint32_t t_log   = HAL_GetTick();
  uint32_t t_sync  = t_log;
  uint32_t t_print = t_log;
  static char line[160];

  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  can_process();                       /* empty the CAN ring every pass */

	  uint32_t now = HAL_GetTick();
	  if ((now - t_log) >= LOG_PERIOD_MS)
	  {
		  t_log = now;

		  /* ADC: two thermistor channels, same sequence as before */
		  uint32_t th1 = 0, th2 = 0;
		  HAL_ADC_Start(&hadc1);
		  if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK) th1 = HAL_ADC_GetValue(&hadc1);
		  if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK) th2 = HAL_ADC_GetValue(&hadc1);

		  /* IMU accel registers 0x3B..0x40 */
		  uint8_t imu[6] = {0};
		  uint8_t imu_ok = (HAL_I2C_Mem_Read(&hi2c1, 0x68 << 1, 0x3B, I2C_MEMADD_SIZE_8BIT, imu, 6, 20) == HAL_OK);
		  int16_t ax = (int16_t)(((uint16_t)imu[0] << 8) | imu[1]);
		  int16_t ay = (int16_t)(((uint16_t)imu[2] << 8) | imu[3]);
		  int16_t az = (int16_t)(((uint16_t)imu[4] << 8) | imu[5]);

		  uint32_t can_age = now - can_last_rx_tick;

		  /* one CSV row */
		  if (sd_log_ok)
		  {
			  int n = snprintf(line, sizeof(line), "%lu,%lu,%lu,%u,%d,%d,%d,%ld,%d,%d,%lu,%lu\r\n",
			                   (unsigned long)now, (unsigned long)th1, (unsigned long)th2, (unsigned)imu_ok,
			                   ax, ay, az, (long)last_erpm, last_fet_x10, last_motor_x10,
			                   (unsigned long)can_dropped, (unsigned long)can_age);
			  UINT bw = 0;
			  FRESULT fw = f_write(&USERFile, line, (UINT)n, &bw);
			  if (fw != FR_OK || bw != (UINT)n) {
				  sd_log_ok = 0;
				  printf("SD write failed (fr = %d, wrote %u of %d), logging OFF\r\n", fw, (unsigned)bw, n);
			  }
		  }

		  /* flush to the card once a second so a power cut loses little */
		  if (sd_log_ok && (now - t_sync) >= SYNC_PERIOD_MS)
		  {
			  t_sync = now;
			  FRESULT fs = f_sync(&USERFile);
			  if (fs != FR_OK) {
				  sd_log_ok = 0;
				  printf("SD sync failed (fr = %d), logging OFF\r\n", fs);
			  }
		  }

		  /* serial status line once a second */
		  if ((now - t_print) >= PRINT_PERIOD_MS)
		  {
			  t_print = now;
			  printf("th1=%lu th2=%lu imu_ok=%u acc=%d,%d,%d erpm=%ld fet_x10=%d motor_x10=%d can_rx=%lu drop=%lu sd=%s\r\n",
			         (unsigned long)th1, (unsigned long)th2, (unsigned)imu_ok, ax, ay, az,
			         (long)last_erpm, last_fet_x10, last_motor_x10,
			         (unsigned long)can_rx_count, (unsigned long)can_dropped, sd_log_ok ? "ON" : "OFF");
		  }
	  }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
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

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 17;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 15;
  hfdcan1.Init.NominalTimeSeg2 = 4;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 0;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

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
  hi2c1.Init.Timing = 0x40621236;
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
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : SD_CS_Pin */
  GPIO_InitStruct.Pin = SD_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SD_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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
