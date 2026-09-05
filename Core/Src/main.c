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
#include "adc.h"
#include "gpdma.h"
#include "icache.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include "nilm_acq.h"
#include "nilm_dsp.h"
#include "nilm_link.h"
#include "nilm_raw.h"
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

COM_InitTypeDef BspCOMInit;
__IO uint32_t BspButtonState = BUTTON_RELEASED;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_GPDMA1_Init();
  MX_ICACHE_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  NILM_DSP_Init();                /* DFT 사인 테이블 등 준비 (Start보다 먼저) */

  /* ESP-01S 링크 시작. 논블로킹이라 즉시 반환하고, 실제 WiFi/TCP 접속은
   * 메인 루프의 NILM_Link_Poll()이 백그라운드로 진행한다.
   * 접속이 안 되거나 도중에 끊겨도 측정은 멈추지 않고 계속된다 */
  if (NILM_Link_Init() != HAL_OK)
  {
    printf("wifi link init FAILED (measuring anyway, no transmission)\r\n");
  }

  if (NILM_Start() != HAL_OK)     /* ADC 캘리브레이션 + 듀얼 DMA + TIM3 시작  */
  {
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);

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

  /* USER CODE BEGIN BSP */

  /* 유선(ST-Link VCP) 원시 파형 링크. USART1(WiFi)과 완전히 별개다.
   *
   * ** 반드시 BSP_COM_Init 뒤에 와야 한다 ** 둘 다 USART2 를 잡는데,
   * BSP 는 115200 으로 세우고 이쪽은 2Mbaud + TX DMA 로 다시 세운다.
   * 순서가 뒤집히면 BSP 가 나중에 115200 으로 되돌려 원시 링크가 죽는다.
   *
   * printf 경로는 건드리지 않았다. syscalls.c 의 _write 가 그대로 BSP
   * 핸들로 내보내는데, 포트를 2Mbaud 로 다시 세웠으므로 같은 줄이 더 빨리
   * 빠져나간다(같은 2ms 타임아웃 안에서). 원시 버스트가 도는 동안에는
   * _write 가 스스로 건너뛴다 - 같은 USART2 라 끼어들면 프레임이 깨진다. */
  if (NILM_Raw_Init() != HAL_OK)
  {
    /* 원시 링크가 없어도 측정과 WiFi 전송은 그대로 돈다 */
  }

  /* -- Sample board code to send message over COM1 port ---- */
  printf("Welcome to STM32 world !\n\r");

  /* -- Sample board code to switch on leds ---- */
  BSP_LED_On(LED_GREEN);

  /* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER 버튼은 더 이상 위상 교정을 걸지 않는다 (2026-09-05).
     * 예전에는 누르면 그 자리에서 재교정해 nilm_dsp.h 의 상수를 덮었다.
     * 순저항이 아닌 부하가 걸린 채 잘못 눌리면 교정값이 조용히 망가지고
     * 리셋 전까지 Q1/pf 가 틀어지는데, 결과를 찍어 주지도 않아서 틀어진
     * 것을 알아챌 방법조차 없었다. 어차피 실제 교정은 늘 CSV 의 phase_deg
     * 잔차로 해 왔으므로(nilm_dsp.h 의 NILM_CAL_DEFAULT_* 주석 참조) 잃는
     * 것도 없다. 이제 교정값을 바꾸는 유일한 경로는 그 상수다.
     * 되살리려면 여기서 NILM_DSP_StartPhaseCal() 을 부르면 된다.        */

    /* 완성된 계통 1주기 블록을 DSP 파이프라인(DFT/PLL/전력계산)에 공급 */
    const NILM_Block *blk = NILM_GetBlock();
    if (blk != NULL)
    {
      NILM_DSP_ProcessBlock(blk);
    }

    /* ESP 링크 상태머신 진행 (접속 절차 + 끊김 감지 + 자동 재접속).
     * 논블로킹이라 매 회 호출해도 루프를 붙잡지 않는다 */
    NILM_Link_Poll();

    /* 유선 명령 처리 + 원시 파형 프레임 송출. 캡처 중이 아니면 거의
     * 아무 일도 하지 않는다. */
    NILM_Raw_Poll();

    /* 링크가 올라오거나 끊긴 순간에만 한 줄 알린다.
     * esp_reset(보레이트 재탐색 횟수)이 재접속마다 같이 오르면 ESP가
     * 리셋되고 있다는 뜻 = 전원 문제. 그대로면 WiFi/TCP 쪽 문제다.       */
    static bool link_prev = false;
    bool link_now = NILM_Link_IsUp();
    if (link_now != link_prev)
    {
      if (link_now)
      {
        printf("wifi link up (baud=%lu, reconnect=%lu, esp_reset=%lu)\r\n",
               (unsigned long)NILM_Link_GetBaud(),
               (unsigned long)NILM_Link_GetReconnectCount(),
               (unsigned long)NILM_Link_GetBaudReprobeCount());
      }
      else
      {
        printf("wifi link DOWN, reconnecting...\r\n");
      }
      link_prev = link_now;
    }

    /* 링크가 안 올라오면 프레임으로 진단을 못 받으므로, 그동안만 2초마다
     * 상태를 한 줄 찍는다. 읽는 법:
     *   tx=0             -> STM32가 못 내보냄 (UART 문제)
     *   rx=0             -> 선이 조용함 (배선 / 전원 / ESP의 CH_PD)
     *   lost>0           -> 수신 링이 넘침. 메인 루프가 너무 오래 붙잡힘
     *   tx,rx 둘 다 증가 -> 통신은 됨. 멈춰 있는 단계(맨 앞)를 볼 것       */
    {
      static uint32_t dbg_t0;
      if (!NILM_Link_IsUp() && ((HAL_GetTick() - dbg_t0) >= 2000u))
      {
        dbg_t0 = HAL_GetTick();
        printf("[link] %-10s baud=%6lu tx=%lu rx=%lu lost=%lu recon=%lu\r\n",
               NILM_Link_GetStateName(),
               (unsigned long)NILM_Link_GetBaud(),
               (unsigned long)NILM_Link_GetTxTotal(),
               (unsigned long)NILM_Link_GetRxTotal(),
               (unsigned long)NILM_Link_GetRxLost(),
               (unsigned long)NILM_Link_GetReconnectCount());
      }
    }

    /* 링크가 올라온 뒤에는 10초에 한 줄만. 수신기가 세는 유실이 어디서
     * 생기는지 여기서 갈린다:
     *   drop 이 오른다        -> STM32가 못 보냈다. 이전 프레임 전송이
     *                            0.5초 안에 안 끝난 것 (baud 확인)
     *   drop=0 인데 수신 유실 -> ESP가 흘렸다. WiFi 멈칫 동안 ESP 버퍼가
     *                            넘친 것 (TX_GAP_MS / 전파환경)
     * baud 는 460800 이어야 한다. 115200 이면 프레임 하나에 400ms가 들어
     * 0.5초 주기의 80%를 먹으므로 ESP가 비울 틈이 거의 없다.              */
    {
      static uint32_t up_t0;
      if (NILM_Link_IsUp() && ((HAL_GetTick() - up_t0) >= 10000u))
      {
        up_t0 = HAL_GetTick();
        /* rx = ESP에서 STM32로 들어온 누적 바이트. 여기 오는 것은 ACK뿐이므로
         * 프레임 한 장당 5바이트씩 늘어야 정상이다. 이 값이 답을 준다:
         *   전달된 프레임 수 x 5 만큼 는다 -> ACK는 도착하고 있다.
         *                                     못 알아보는 쪽(매칭)이 문제다
         *   그보다 훨씬 적게 는다          -> ACK가 애초에 안 온다.
         *                                     ESP / WiFi 되돌아오는 길이 문제다
         * lost = 수신 링버퍼 넘침. 0이 아니면 메인 루프가 너무 오래 붙잡혀
         *        도착한 ACK를 우리가 흘린 것이다.                          */
        /* q=<대기>+<미확인>/<최대>.
         * 윈도우를 쓰면서 보낼 때 큐에서 빼지 않으므로 둘을 나눠 찍는다:
         *   대기가 크다   -> 링크가 생산 속도를 못 따라감
         *   미확인이 크다 -> 보내긴 했는데 ACK가 안 돌아옴
         * 정상 정상상태는 대기 0, 미확인 1이다(항상 한 장은 떠 있으므로). */
        unsigned long q_all = (unsigned long)NILM_Link_GetQueueDepth();
        unsigned long q_fly = (unsigned long)NILM_Link_GetInflight();
        printf("[link] up  baud=%6lu q=%lu+%lu/%lu resent=%lu drop=%lu"
               " recon=%lu rx=%lu lost=%lu\r\n",
               (unsigned long)NILM_Link_GetBaud(),
               q_all - q_fly,
               q_fly,
               (unsigned long)NILM_Link_GetQueuePeak(),
               (unsigned long)NILM_Link_GetResentCount(),
               (unsigned long)NILM_Link_GetDropCount(),
               (unsigned long)NILM_Link_GetReconnectCount(),
               (unsigned long)NILM_Link_GetRxTotal(),
               (unsigned long)NILM_Link_GetRxLost());
      }
    }


    /* 교정 상태가 바뀌는 순간에만 한 번 결과를 알린다 */
    static NILM_CalState cal_prev = NILM_CAL_IDLE;
    NILM_CalState cal_now = NILM_DSP_GetCalState();
    if (cal_now != cal_prev)
    {
      if (cal_now == NILM_CAL_DONE)
      {

        BSP_LED_On(LED_GREEN);
      }
      else if (cal_now == NILM_CAL_FAILED)
      {
        printf("phase cal FAILED (no lock / clipping / range not steady)\r\n");
      }
      cal_prev = cal_now;
    }

    /* 평균 결과(초당 2회): WiFi로 전송하고 VCP로도 디버그 출력.
     * f 뒤의 L/u = PLL 잠금/미잠금, rng 뒤의 * = 위상 교정 적용됨 표시.
     * (%f 출력에는 프로젝트 설정에서 "Use float with printf" 필요)          */
    const NILM_Result *res = NILM_DSP_GetResult();
    if (res != NULL)
    {
      NILM_Link_SendResult(res);        /* ESP-01S -> 노트북 (2Hz, 논블로킹) */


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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  /* 이 보드(NUCLEO-H533RE)의 HSE는 크리스탈 발진자다. BYPASS(외부 클럭 입력)로
   * 두면 HSERDY가 서지 않아 여기서 Error_Handler()로 빠진다.
   * (SWD로 확인: HSEON+BYPASS=0 -> HSERDY=1, 아날로그/디지털 바이패스 -> 0)
   * CubeMX 재생성 시 되돌아가므로 .ioc의 RCC-HSE도 "Crystal/Ceramic Resonator"
   * 로 바꿔 둘 것.                                                          */
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the programming delay
  */
  __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_2);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  MPU_Attributes_InitTypeDef MPU_AttributesInit = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region 0 and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x08FFF000;
  MPU_InitStruct.LimitAddress = 0x08FFFFFF;
  MPU_InitStruct.AttributesIndex = MPU_ATTRIBUTES_NUMBER0;
  MPU_InitStruct.AccessPermission = MPU_REGION_ALL_RO;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Attribute 0 and the memory to be protected
  */
  MPU_AttributesInit.Number = MPU_ATTRIBUTES_NUMBER0;
  MPU_AttributesInit.Attributes = INNER_OUTER(MPU_NOT_CACHEABLE);

  HAL_MPU_ConfigMemoryAttributes(&MPU_AttributesInit);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  BSP Push Button callback
  * @param  Button Specifies the pressed button
  * @retval None
  */
void BSP_PB_Callback(Button_TypeDef Button)
{
  if (Button == BUTTON_USER)
  {
    BspButtonState = BUTTON_PRESSED;
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @param None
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
