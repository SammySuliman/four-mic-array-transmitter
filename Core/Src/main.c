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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "audio_frame.h"
#include <stdint.h>
#include <string.h>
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
DFSDM_Filter_HandleTypeDef hdfsdm1_filter0;
DFSDM_Filter_HandleTypeDef hdfsdm1_filter1;
DFSDM_Channel_HandleTypeDef hdfsdm1_channel1;
DFSDM_Channel_HandleTypeDef hdfsdm1_channel2;
DMA_HandleTypeDef hdma_dfsdm1_flt0;
DMA_HandleTypeDef hdma_dfsdm1_flt1;

SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
#define MIC_DMA_SAMPLES 512
#define MIC_HALF_SAMPLES (MIC_DMA_SAMPLES / 2)
#define MIC_GAIN 4
#define SPI_TRANSACTION_TIMEOUT_MS 100U

static int32_t dfsdm_dma_buffer0[MIC_DMA_SAMPLES];
static int32_t dfsdm_dma_buffer1[MIC_DMA_SAMPLES];
static int16_t audio_frame_samples[AUDIO_FRAME_SAMPLES * AUDIO_CHANNELS];
static volatile uint8_t mic0_half_ready[2] = {0, 0};
static volatile uint8_t mic1_half_ready[2] = {0, 0};
static uint16_t tx_frame_id = 0;
static volatile uint8_t tx_frame_ready = 0;
static uint32_t tx_success_count = 0;
volatile uint32_t tx_spi_recoveries = 0;
static AudioFrame_t spi_tx_frame;
static uint8_t spi_rx_discard[AUDIO_FRAME_TOTAL_BYTES];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_DFSDM1_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
static void PrepareAudioFrame_SPI(const int16_t *interleaved_stereo_samples);
static int16_t ClampAudio(int32_t value);
static void ProcessMicHalf(uint32_t offset);
static void RecoverSPI1(void);
static void UpdateReadySignal(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*
 * Prepare one complete audio frame for Board A to clock over SPI1.
 *
 * Wiring:
 * Board B PA4 / SPI1_NSS <--- Board A PA4 / SPI1_NSS
 * Board B PA5/PA6/PA7     <--> Board A PA5/PA6/PA7
 * Board B GND             --->  Board A GND
 */
static void UpdateReadySignal(void)
{
    HAL_GPIO_WritePin(
        LINK_READY_GPIO_Port,
        LINK_READY_Pin,
        tx_frame_ready ? GPIO_PIN_SET : GPIO_PIN_RESET
    );
}

static void PrepareAudioFrame_SPI(const int16_t *interleaved_stereo_samples)
{
    /* Do not overwrite a frame that is still waiting to be consumed. */
    if (tx_frame_ready)
    {
        return;
    }

    spi_tx_frame.magic0 = AUDIO_FRAME_MAGIC_0;
    spi_tx_frame.magic1 = AUDIO_FRAME_MAGIC_1;
    spi_tx_frame.frame_id = tx_frame_id++;
    spi_tx_frame.payload_size = AUDIO_PAYLOAD_BYTES;

    for (uint32_t i = 0; i < AUDIO_FRAME_SAMPLES * AUDIO_CHANNELS; i++)
    {
        spi_tx_frame.samples[i] = interleaved_stereo_samples[i];
    }

    spi_tx_frame.checksum = audio_checksum_u8(
        (uint8_t *)&spi_tx_frame,
        AUDIO_FRAME_TOTAL_BYTES - AUDIO_FRAME_CRC_BYTES
    );

    tx_frame_ready = 1U;
    UpdateReadySignal();
}

static int16_t ClampAudio(int32_t value)
{
    if (value < -32768) return -32768;
    if (value > 32767) return 32767;
    return (int16_t)value;
}

static void ProcessMicHalf(uint32_t offset)
{
    /* Each DMA half contains 256 samples from each microphone.
       Send it as one 256-sample stereo frame. */
    for (uint32_t chunk = 0; chunk < MIC_HALF_SAMPLES; chunk += AUDIO_FRAME_SAMPLES)
    {
        for (uint32_t i = 0; i < AUDIO_FRAME_SAMPLES; i++)
        {
            int32_t mic0 = (dfsdm_dma_buffer0[offset + chunk + i] >> 8) * MIC_GAIN;
            int32_t mic1 = (dfsdm_dma_buffer1[offset + chunk + i] >> 8) * MIC_GAIN;
            audio_frame_samples[2 * i] = ClampAudio(mic0);
            audio_frame_samples[2 * i + 1] = ClampAudio(mic1);
        }
        PrepareAudioFrame_SPI(audio_frame_samples);
    }
}

/* Recover the slave peripheral if the master disappears mid-transaction. */
static void RecoverSPI1(void)
{
    /* Keep READY low throughout SPI recovery. The unconsumed frame remains
       available and may be retried after the peripheral is reinitialized. */
    HAL_GPIO_WritePin(LINK_READY_GPIO_Port, LINK_READY_Pin, GPIO_PIN_RESET);
    HAL_SPI_DeInit(&hspi1);
    HAL_Delay(1);
    MX_SPI1_Init();
    UpdateReadySignal();
    tx_spi_recoveries++;
}

void HAL_DFSDM_FilterRegConvHalfCpltCallback(
    DFSDM_Filter_HandleTypeDef *hdfsdm_filter)
{
    if (hdfsdm_filter == &hdfsdm1_filter0)
        mic0_half_ready[0] = 1;

    if (hdfsdm_filter == &hdfsdm1_filter1)
        mic1_half_ready[0] = 1;
}

void HAL_DFSDM_FilterRegConvCpltCallback(
    DFSDM_Filter_HandleTypeDef *hdfsdm_filter)
{
    if (hdfsdm_filter == &hdfsdm1_filter0)
        mic0_half_ready[1] = 1;

    if (hdfsdm_filter == &hdfsdm1_filter1)
        mic1_half_ready[1] = 1;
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
  MX_DFSDM1_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  if (HAL_DFSDM_FilterRegularStart_DMA(&hdfsdm1_filter1,
                                       dfsdm_dma_buffer1,
                                       MIC_DMA_SAMPLES) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DFSDM_FilterRegularStart_DMA(&hdfsdm1_filter0,
                                       dfsdm_dma_buffer0,
                                       MIC_DMA_SAMPLES) != HAL_OK)
  {
    Error_Handler();
  }
  /* READY stays low until the first complete real microphone frame is ready. */
  tx_frame_ready = 0U;
  UpdateReadySignal();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* If no frame is pending, service microphone DMA completions first. */
    if (!tx_frame_ready)
    {
      if (mic0_half_ready[0] && mic1_half_ready[0])
      {
        mic0_half_ready[0] = 0;
        mic1_half_ready[0] = 0;
        ProcessMicHalf(0);
      }

      if (mic0_half_ready[1] && mic1_half_ready[1])
      {
        mic0_half_ready[1] = 0;
        mic1_half_ready[1] = 0;
        ProcessMicHalf(MIC_HALF_SAMPLES);
      }
    }

    if (!tx_frame_ready)
    {
      UpdateReadySignal();
      continue;
    }

    /* Receiver A is the SPI master and may clock only this fresh frame. */
    HAL_StatusTypeDef spi_status = HAL_SPI_TransmitReceive(
        &hspi1,
        (uint8_t *)&spi_tx_frame,
        spi_rx_discard,
        AUDIO_FRAME_TOTAL_BYTES,
        SPI_TRANSACTION_TIMEOUT_MS);

    if (spi_status == HAL_OK)
    {
      /* This frame was consumed successfully; do not send it again. */
      tx_frame_ready = 0U;
      UpdateReadySignal();

      tx_success_count++;
      if ((tx_success_count % 16U) == 0U)
      {
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14);
      }
    }
    else
    {
      /* A disconnected/restarted master can strand the slave in BUSY state.
         Recovery keeps the unconsumed frame available for a retry. */
      RecoverSPI1();
    }

    /* Capture any DMA completion that occurred during the SPI transaction. */
    if (mic0_half_ready[0] && mic1_half_ready[0])
    {
      mic0_half_ready[0] = 0;
      mic1_half_ready[0] = 0;
      ProcessMicHalf(0);
    }
    if (mic0_half_ready[1] && mic1_half_ready[1])
    {
      mic0_half_ready[1] = 0;
      mic1_half_ready[1] = 0;
      ProcessMicHalf(MIC_HALF_SAMPLES);
    }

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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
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
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief DFSDM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DFSDM1_Init(void)
{

  /* USER CODE BEGIN DFSDM1_Init 0 */

  /* USER CODE END DFSDM1_Init 0 */

  /* USER CODE BEGIN DFSDM1_Init 1 */

  /* USER CODE END DFSDM1_Init 1 */
  hdfsdm1_filter0.Instance = DFSDM1_Filter0;
  hdfsdm1_filter0.Init.RegularParam.Trigger = DFSDM_FILTER_SW_TRIGGER;
  hdfsdm1_filter0.Init.RegularParam.FastMode = ENABLE;
  hdfsdm1_filter0.Init.RegularParam.DmaMode = ENABLE;
  hdfsdm1_filter0.Init.FilterParam.SincOrder = DFSDM_FILTER_FASTSINC_ORDER;
  hdfsdm1_filter0.Init.FilterParam.Oversampling = 200;
  hdfsdm1_filter0.Init.FilterParam.IntOversampling = 1;
  if (HAL_DFSDM_FilterInit(&hdfsdm1_filter0) != HAL_OK)
  {
    Error_Handler();
  }
  hdfsdm1_filter1.Instance = DFSDM1_Filter1;
  hdfsdm1_filter1.Init.RegularParam.Trigger = DFSDM_FILTER_SYNC_TRIGGER;
  hdfsdm1_filter1.Init.RegularParam.FastMode = ENABLE;
  hdfsdm1_filter1.Init.RegularParam.DmaMode = ENABLE;
  hdfsdm1_filter1.Init.FilterParam.SincOrder = DFSDM_FILTER_FASTSINC_ORDER;
  hdfsdm1_filter1.Init.FilterParam.Oversampling = 200;
  hdfsdm1_filter1.Init.FilterParam.IntOversampling = 1;
  if (HAL_DFSDM_FilterInit(&hdfsdm1_filter1) != HAL_OK)
  {
    Error_Handler();
  }
  hdfsdm1_channel1.Instance = DFSDM1_Channel1;
  hdfsdm1_channel1.Init.OutputClock.Activation = ENABLE;
  hdfsdm1_channel1.Init.OutputClock.Selection = DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
  hdfsdm1_channel1.Init.OutputClock.Divider = 25;
  hdfsdm1_channel1.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
  hdfsdm1_channel1.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
  hdfsdm1_channel1.Init.Input.Pins = DFSDM_CHANNEL_FOLLOWING_CHANNEL_PINS;
  hdfsdm1_channel1.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_FALLING;
  hdfsdm1_channel1.Init.SerialInterface.SpiClock = DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
  hdfsdm1_channel1.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
  hdfsdm1_channel1.Init.Awd.Oversampling = 1;
  hdfsdm1_channel1.Init.Offset = 0;
  hdfsdm1_channel1.Init.RightBitShift = 0x00;
  if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel1) != HAL_OK)
  {
    Error_Handler();
  }
  hdfsdm1_channel2.Instance = DFSDM1_Channel2;
  hdfsdm1_channel2.Init.OutputClock.Activation = ENABLE;
  hdfsdm1_channel2.Init.OutputClock.Selection = DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
  hdfsdm1_channel2.Init.OutputClock.Divider = 25;
  hdfsdm1_channel2.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
  hdfsdm1_channel2.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
  hdfsdm1_channel2.Init.Input.Pins = DFSDM_CHANNEL_SAME_CHANNEL_PINS;
  hdfsdm1_channel2.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_RISING;
  hdfsdm1_channel2.Init.SerialInterface.SpiClock = DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
  hdfsdm1_channel2.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
  hdfsdm1_channel2.Init.Awd.Oversampling = 1;
  hdfsdm1_channel2.Init.Offset = 0;
  hdfsdm1_channel2.Init.RightBitShift = 0x03;
  if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DFSDM_FilterConfigRegChannel(&hdfsdm1_filter0, DFSDM_CHANNEL_2, DFSDM_CONTINUOUS_CONV_ON) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DFSDM_FilterConfigRegChannel(&hdfsdm1_filter1, DFSDM_CHANNEL_1, DFSDM_CONTINUOUS_CONV_ON) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DFSDM1_Init 2 */

  /* USER CODE END DFSDM1_Init 2 */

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
  hspi1.Init.Mode = SPI_MODE_SLAVE;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_HARD_INPUT;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LINK_READY_GPIO_Port, LINK_READY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pin : LINK_READY_Pin */
  GPIO_InitStruct.Pin = LINK_READY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LINK_READY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PB14 */
  GPIO_InitStruct.Pin = GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
