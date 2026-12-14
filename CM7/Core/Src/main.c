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
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* Definição dos IDs dos TLVs (Ajuste os valores se o ID no Radar for diferente) */
#define MMWDEMO_OUTPUT_MSG_DETECTED_POINTS           1
#define MMWDEMO_OUTPUT_MSG_RANGE_PROFILE             2
#define MMWDEMO_OUTPUT_MSG_STATS                     6
#define MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO 7
#define MMWDEMO_OUTPUT_MSG_RTC                       14 /* ID do RTC/Timestamp customizado */
#define MMWDEMO_OUTPUT_MSG_RCS                       15   /* ID do RCS customizado */
//volatile bool frameReady = false;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif

volatile uint32_t t_start;
volatile uint32_t cc_spi = 0;
volatile uint32_t cc_dbscan = 0;
volatile uint32_t cc_rf = 0;
volatile uint32_t cc_can = 0;
volatile uint32_t cc_all = 0;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

#define RADAR_BUF_SIZE 800U
#define MMWDEMO_OUTPUT_MSG_RCS 15

typedef struct __attribute__((packed))
{
    uint16_t magicWord[4];   // 0x0102, 0x0304, 0x0506, 0x0708
    uint32_t version;
    uint32_t totalPacketLen;
    uint32_t platform;
    uint32_t frameNumber;
    uint32_t timeCpuCycles;
    uint32_t numDetectedObj;
    uint32_t numTLVs;
    uint32_t subFrameNumber;
} MmwDemo_output_message_header;

typedef struct __attribute__((packed))
{
    uint32_t type;
    uint32_t length;
} MmwDemo_output_message_tl;

typedef struct __attribute__((packed))
{
    float x;
    float y;
    float z;
    float doppler;
} DPIF_PointCloudCartesian;

extern SPI_HandleTypeDef hspi1;
static uint8_t rawBuffer[RADAR_BUF_SIZE];
static uint8_t swappedBuffer[RADAR_BUF_SIZE];
static volatile bool frameReady = false;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

extern FDCAN_HandleTypeDef hfdcan2;

uint8_t datareceived;

FDCAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[8];
FDCAN_TxHeaderTypeDef TxHeader;
uint8_t TxData[8];

void FDCAN_Config(void)
{
  FDCAN_FilterTypeDef sFilterConfig;

  /* Configure Rx filter */
  sFilterConfig.IdType = FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x000;
  sFilterConfig.FilterID2 = 0x7FF;

  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /* Start the FDCAN module */
  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
	  //debug2 =1;
    Error_Handler();
  }

  if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    Error_Handler();
  }

  /* Prepare Tx Header */
  TxHeader.Identifier = 0x58;
  TxHeader.IdType = FDCAN_STANDARD_ID;
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;
  TxHeader.DataLength = FDCAN_DLC_BYTES_8;
  TxHeader.ErrorStateIndicator = FDCAN_ESI_PASSIVE;
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
  TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  TxHeader.MessageMarker = 0;
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
    /* Retrieve Rx messages from RX FIFO0 */
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK)
    {
    Error_Handler();
    }

    datareceived = RxData[0];
  }
}

void sendCAN(void){

	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData) != HAL_OK)
	{
		uart_printf("Error to Send CAN...\r\n");
	}

}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void swap_bytes_16(const uint8_t *src, uint8_t *dst, uint32_t len)
{
    for (uint32_t i = 0; i < len - 1; i += 2)
    {
        dst[i]     = src[i + 1];
        dst[i + 1] = src[i];
    }
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI1)
    {
        frameReady = true;
    }
}


static inline bool is_valid_tlv_type(uint32_t type)
{
    return (type >= 1 && type <= 20) || (type >= 301 && type <= 318) || (type == 1000);
}
void print_hex_dump(const char *label, const uint8_t *buf, uint32_t startOffset, uint32_t len)
{
    uart_printf("\r\n--- HEX DUMP [%s] (Offset: %lu, Tam: %lu B) ---", label, startOffset, len);
    for (uint32_t i = 0; i < len; i++)
    {
        if (i % 16 == 0)
        {
            uart_printf("\r\n%04X: ", startOffset + i);
        }
        uart_printf("%02X ", buf[startOffset + i]);
    }
    uart_printf("\r\n------------------------------------------------\r\n");
}
void process_radar_buffer(uint8_t *buf, uint32_t bufLen)
{
    // 1. Corrige a inversão de 16 bits da SPI
    swap_bytes_16(buf, swappedBuffer, bufLen);

    // 2. Localiza a Magic Word no buffer
    uint32_t headerOffset = 0xFFFFFFFF;
    for (uint32_t i = 0; i <= bufLen - sizeof(MmwDemo_output_message_header); i += 2)
    {
        MmwDemo_output_message_header *hdr = (MmwDemo_output_message_header *)&swappedBuffer[i];
        if (hdr->magicWord[0] == 0x0102 && hdr->magicWord[1] == 0x0304 &&
            hdr->magicWord[2] == 0x0506 && hdr->magicWord[3] == 0x0708)
        {
            headerOffset = i;
            break;
        }
    }

    if (headerOffset == 0xFFFFFFFF)
    {
        uart_printf("[ERRO] Magic Word nao encontrada.\r\n");
        return;
    }

    MmwDemo_output_message_header *hdr = (MmwDemo_output_message_header *)&swappedBuffer[headerOffset];

    uart_printf("\r\n========== FRAME HEADER ==========\r\n");
    uart_printf("Frame: %lu | Objetos: %lu | TLVs: %lu | Total Pacote: %lu bytes\r\n",
                hdr->frameNumber, hdr->numDetectedObj, hdr->numTLVs, hdr->totalPacketLen);

    TxHeader.Identifier = 0x50;
	TxData[0] = (uint8_t) (0xFF & hdr->numDetectedObj);
	sendCAN();


    uint32_t packetEnd = headerOffset + hdr->totalPacketLen;
    if (packetEnd > bufLen) packetEnd = bufLen;

    uint32_t offset = headerOffset + sizeof(MmwDemo_output_message_header);

    // 3. Processa estritamente a quantidade de TLVs declarada no Header
    for (uint32_t i = 0; i < hdr->numTLVs; i++)
    {
        // Garante o alinhamento de 4 bytes para o início do TLV
        offset = (offset + 3) & ~3;

        if (offset + sizeof(MmwDemo_output_message_tl) > packetEnd)
        {
            uart_printf("[AVISO] Pacote encerrado antes do TLV %lu de %lu.\r\n", i + 1, hdr->numTLVs);
            break;
        }

        MmwDemo_output_message_tl *tlv = (MmwDemo_output_message_tl *)&swappedBuffer[offset];
        uint32_t payloadOffset = offset + sizeof(MmwDemo_output_message_tl);

        if (payloadOffset + tlv->length > packetEnd)
        {
            uart_printf("[ALERTA] TLV %lu (Tipo %lu, Tam: %lu B) ultrapassa o limite do pacote!\r\n",
                        i + 1, tlv->type, tlv->length);
            break;
        }

        uart_printf("\r\n--- [TLV %lu de %lu] Tipo: %lu | Tamanho: %lu bytes ---",
                    i + 1, hdr->numTLVs, tlv->type, tlv->length);

        switch (tlv->type)
        {
            case MMWDEMO_OUTPUT_MSG_DETECTED_POINTS: // Tipo 1
            {
                uart_printf(" (Detected Points)\r\n");
                DPIF_PointCloudCartesian *pts = (DPIF_PointCloudCartesian *)&swappedBuffer[payloadOffset];
                int16_t x_fixed, y_fixed, z_fixed, doppler_fixed;

                for (uint32_t j = 0; j < hdr->numDetectedObj && (j * sizeof(DPIF_PointCloudCartesian) < tlv->length); j++)
                {
                    uart_printf("  Obj %2lu -> X: %5d mm | Y: %5d mm | Z: %5d mm | Vel: %5d mm/s\r\n",
                                j, (int32_t)(pts[j].x * 1000.0f), (int32_t)(pts[j].y * 1000.0f),
                                (int32_t)(pts[j].z * 1000.0f), (int32_t)(pts[j].doppler * 1000.0f));

                    TxHeader.Identifier = 0x52;
                    x_fixed = (int16_t)(pts[j].x * 100);
                    y_fixed = (int16_t)(pts[j].y * 100);
                    z_fixed = (int16_t)(pts[j].z * 100);
                    doppler_fixed = (int16_t)(pts[j].doppler * 100);
					// Big-Endian (Motorola) - MSB primeiro
					TxData[0] = (uint8_t)((x_fixed >> 8) & 0xFF);
					TxData[1] = (uint8_t)(x_fixed & 0xFF);
					TxData[2] = (uint8_t)((y_fixed >> 8) & 0xFF);
					TxData[3] = (uint8_t)(y_fixed & 0xFF);
					TxData[4] = (uint8_t)((z_fixed >> 8) & 0xFF);
					TxData[5] = (uint8_t)(z_fixed & 0xFF);
					TxData[6] = (uint8_t)((doppler_fixed >> 8) & 0xFF);
					TxData[7] = (uint8_t)(doppler_fixed & 0xFF);
					sendCAN();
                }
                for(int h=0; h<32; h++){
                	sendCAN();
				}
                break;
            }

            case MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO: // Tipo 7
            {
                uart_printf(" (Side Info / SNR & Noise)\r\n");
                uint16_t *info = (uint16_t *)&swappedBuffer[payloadOffset];
                for (uint32_t j = 0; j < hdr->numDetectedObj && (j * 4 < tlv->length); j++)
                {
                    //uart_printf("  Obj %2lu -> SNR: %u | Noise: %u\r\n", j, info[j * 2], info[j * 2 + 1]);
                }

                break;
            }

            case MMWDEMO_OUTPUT_MSG_RTC: // RTC Timestamp (uint64_t)
            {
                uart_printf(" (RTC Timestamp / Frame Epoch)\r\n");
                if (tlv->length >= sizeof(uint64_t))
                {
                    uint64_t timestampUsec;
                    memcpy(&timestampUsec, &swappedBuffer[payloadOffset], sizeof(uint64_t));

                    uint32_t sec = (uint32_t)(timestampUsec / 1000000ULL);
                    uint32_t msec = (uint32_t)((timestampUsec % 1000000ULL) / 1000ULL);

                    // Usa %llu para uint64_t e %lu.%03lu para segundos e milissegundos (evita travar por falta de suporte a %f na UART do STM32)
                    uart_printf("  Epoch Timestamp: %lu us (%lu.%03lu s)\r\n", timestampUsec, sec, msec);
                }

                break;
            }

            case MMWDEMO_OUTPUT_MSG_RCS: // RCS (int16_t Q0.1)
            {
                uart_printf(" (RCS - Radar Cross Section)\r\n");
                int16_t *rcsValues = (int16_t *)&swappedBuffer[payloadOffset];
                uint32_t rcsCount = tlv->length / sizeof(int16_t);
                int16_t rcs_fixed;

                for (uint32_t j = 0; j < hdr->numDetectedObj && j < rcsCount; j++)
                {
                    if (rcsValues[j] == -32768) // INT16_MIN = Inválido
                    {
                        uart_printf("  Obj %2lu -> RCS: Invalido\r\n", j);
                    }
                    else
                    {
                        int32_t rcs_int = rcsValues[j] / 10;
                        int32_t rcs_dec = rcsValues[j] % 10;
                        if (rcs_dec < 0) rcs_dec = -rcs_dec;

                        uart_printf("  Obj %2lu -> RCS: %ld.%ld dBsm\r\n", j, rcs_int, rcs_dec);

                        TxHeader.Identifier = 0x54;
						rcs_fixed = (int16_t)(rcsValues[j]);
						// Big-Endian (Motorola) - MSB primeiro
						TxData[0] = (uint8_t)((rcs_fixed >> 8) & 0xFF);
						TxData[1] = (uint8_t)(rcs_fixed & 0xFF);
						TxData[2] = 0;
						TxData[3] = 0;
						TxData[4] = 0;
						TxData[5] = 0;
						TxData[6] = 0;
						TxData[7] = 0;
						sendCAN();
                    }
                }
                break;
            }

            default:
                uart_printf(" (Tipo Customizado %lu)\r\n", tlv->type);
                break;
        }

        // 4. Calcula o alinhamento de 4 bytes obrigatório do payload
        uint32_t alignedLength = (tlv->length + 3) & ~3;
        offset = payloadOffset + alignedLength;
    }

    // Apos processar exatamente 'numTLVs', os 'padding bytes' do final do pacote sao ignorados silenciosamente.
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
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();
/* USER CODE BEGIN Boot_Mode_Sequence_2 */


/* USER CODE END Boot_Mode_Sequence_2 */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_USART3_UART_Init();
  MX_FDCAN2_Init();
  /* USER CODE BEGIN 2 */
  //RadarFrame_Init(&radarFrame);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  uart_printf("SegCom Init\r\n");
  uart_printf("SPI and AI Init\r\n");
  FDCAN_Config();
  uart_printf("CAN Init\r\n");
  //HAL_SPI_Receive_IT(&hspi1, buffer, sizeof(buffer));
  HAL_SPI_Receive_IT(&hspi1, rawBuffer, RADAR_BUF_SIZE);
  uart_printf("waiting IT!\r\n");


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	if(frameReady)
	{
	  frameReady = false;

	  uart_printf("Received:\r\n");
	  //log_pointCloud();
	  //HAL_SPI_Receive_IT(&hspi1, buffer, sizeof(buffer));
	  process_radar_buffer(rawBuffer, RADAR_BUF_SIZE);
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_SMPS_2V5_SUPPLIES_LDO);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SPI1|RCC_PERIPHCLK_FDCAN
                              |RCC_PERIPHCLK_USART3;
  PeriphClkInitStruct.PLL2.PLL2M = 8;
  PeriphClkInitStruct.PLL2.PLL2N = 20;
  PeriphClkInitStruct.PLL2.PLL2P = 10;
  PeriphClkInitStruct.PLL2.PLL2Q = 20;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL2;
  PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
  PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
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

#ifdef  USE_FULL_ASSERT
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
