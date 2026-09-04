/**
  ******************************************************************************
  * @file    nilm_raw.c
  * @brief   요청 시 원시 ADC 파형 40주기를 ST-Link VCP(USART2)로 내보낸다
  *
  *  프레임/명령 형식과 설계 근거는 전부 nilm_raw.h 주석에 있다.
  *
  *  [이 모듈이 USART2 를 직접 세우는 이유]
  *  .ioc 에는 보드 VCP 설정 때문에 PA2/PA3 가 USART2_TX/RX 로 잠겨 있지만
  *  USART2 페리페럴 자체는 활성화돼 있지 않다(Mcu.IP 목록에 없다). 그래서
  *  CubeMX 는 huart2 도, MSP 도, IRQ 핸들러도 만들어 주지 않는다.
  *  여기서 클럭/GPIO/DMA/NVIC 를 직접 세우고 USART2_IRQHandler 와
  *  GPDMA1_Channel6_IRQHandler 도 이 파일이 정의한다. 덕분에 CubeMX 로
  *  코드를 재생성해도 이 기능은 그대로 살아남는다.
  *
  *  [기존 코드와 겹치지 않게 한 것]
  *  - HAL_UART_TxCpltCallback / HAL_UART_ErrorCallback 은 nilm_link.c 가
  *    이미 정의하고 있다(중복 정의는 링크 에러다). 그래서 전송 완료를
  *    콜백이 아니라 NILM_Raw_Poll() 에서 huart2.gState 로 확인한다.
  *    버스트 덤프라 폴링으로 충분하고, nilm_link.c 를 한 줄도 안 건드린다.
  *  - GPDMA 채널 4/5(USART1), 7(ADC)은 이미 쓰이므로 6번을 쓴다.
  *  - NVIC 우선순위를 2 로 둔다. ADC/USART1 이 0 이라 원시 전송이 측정
  *    경로를 절대 밀어내지 못한다.
  ******************************************************************************
  */
#include "nilm_raw.h"
#include "nilm_acq.h"   /* 추적 DC 오프셋을 프레임에 같이 싣는다 */
#include "tim.h"

#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------------- */
/* 내부 상태                                                                  */
/* ------------------------------------------------------------------------- */

static UART_HandleTypeDef s_uart;      /* USART2                             */
static DMA_HandleTypeDef  s_dma_tx;    /* GPDMA1 Channel 6                   */

/* 링: ISR 이 s_head 쪽에 채우고, Poll 이 s_tail 쪽에서 꺼내 보낸다.
 * 프레임을 통째로 담으므로 헤더만 Poll 이 채우면 그대로 DMA 로 나간다
 * (ISR 은 memcpy 만 하고 CRC 는 메인 루프가 계산한다 - ISR 을 짧게).      */
static uint8_t  s_ring[NILM_RAW_RING][NILM_RAW_FRAME_SIZE];
static uint32_t s_ring_seq[NILM_RAW_RING];
static uint16_t s_ring_arr[NILM_RAW_RING];
static uint8_t  s_ring_idx[NILM_RAW_RING];
static int16_t  s_ring_oh[NILM_RAW_RING];    /* ADC_high 추적 오프셋 (q4) */
static int16_t  s_ring_ol[NILM_RAW_RING];    /* ADC_low                   */
static int16_t  s_ring_ov[NILM_RAW_RING];    /* ADC_V                     */
static uint8_t  s_ring_flg[NILM_RAW_RING];

static volatile uint8_t s_head, s_tail, s_count;

typedef enum
{
  ST_IDLE = 0,      /* 대기 - 명령을 기다린다                               */
  ST_CAPTURE,       /* 주기를 담는 중 (동시에 내보내는 중)                  */
  ST_DRAIN          /* 40주기를 다 담았고 링에 남은 것만 마저 내보내는 중   */
} raw_state_t;

static volatile raw_state_t s_state = ST_IDLE;
static volatile uint16_t    s_cap_idx;     /* 이번 버스트에서 지나간 주기 수 */
static volatile uint16_t    s_missed;      /* 링이 꽉 차 못 담은 주기 수     */
static volatile bool        s_gap_pending; /* 직전에 주기를 빠뜨렸다         */
static uint32_t             s_bursts;      /* 완료한 버스트 수               */
static bool                 s_tx_busy;

/* 명령 수신 링 (ISR -> Poll) */
#define CMD_BUF_SIZE   16u
static volatile uint8_t s_cmd[CMD_BUF_SIZE];
static volatile uint8_t s_cmd_head, s_cmd_tail;

static bool s_ready;                       /* Init 성공 여부                 */

/* ------------------------------------------------------------------------- */
/* CRC16-CCITT (0x1021, init 0xFFFF) - WiFi 프레임과 같은 규칙               */
/* ------------------------------------------------------------------------- */
static uint16_t crc16_ccitt(const uint8_t *p, uint32_t n)
{
  uint16_t crc = 0xFFFFu;
  for (uint32_t i = 0u; i < n; i++)
  {
    crc ^= (uint16_t)((uint16_t)p[i] << 8);
    for (uint32_t b = 0u; b < 8u; b++)
    {
      crc = (uint16_t)((crc & 0x8000u) ? ((crc << 1) ^ 0x1021u) : (crc << 1));
    }
  }
  return crc;
}

/* ------------------------------------------------------------------------- */
/* 하드웨어 셋업                                                              */
/* ------------------------------------------------------------------------- */
static HAL_StatusTypeDef raw_hw_init(void)
{
  GPIO_InitTypeDef gpio = {0};
  RCC_PeriphCLKInitTypeDef pclk = {0};

  /* --- 클럭: USART2 는 PCLK1(240MHz). 2Mbaud 면 USARTDIV=120 이라 여유. --- */
  pclk.PeriphClockSelection = RCC_PERIPHCLK_USART2;
  pclk.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK)
  {
    return HAL_ERROR;
  }
  __HAL_RCC_USART2_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPDMA1_CLK_ENABLE();     /* MX_GPDMA1_Init 이 이미 켰지만 무해 */

  /* --- GPIO: PA2 = USART2_TX, PA3 = USART2_RX (AF7) --- */
  gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
  gpio.Mode      = GPIO_MODE_AF_PP;
  gpio.Pull      = GPIO_NOPULL;
  gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;   /* 2Mbaud 라 슬루 여유 필요 */
  gpio.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &gpio);

  /* --- TX용 GPDMA (채널 6) ---
   * ** 방향을 직접 쓴다 ** CubeMX 가 USART TX 채널을 PERIPH_TO_MEMORY +
   * SrcInc/DestInc FIXED 로 내놓는 알려진 오설정이 있어(usart.c 의 USART1
   * TX 설정이 실제로 그렇다), 그걸 본뜨면 한 바이트도 안 나간다.
   * 메모리를 훑어 TDR 한 곳에 부어야 하므로 아래가 맞다.                  */
  s_dma_tx.Instance                 = GPDMA1_Channel6;
  s_dma_tx.Init.Request             = GPDMA1_REQUEST_USART2_TX;
  s_dma_tx.Init.BlkHWRequest        = DMA_BREQ_SINGLE_BURST;
  s_dma_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
  s_dma_tx.Init.SrcInc              = DMA_SINC_INCREMENTED;  /* 프레임을 훑음 */
  s_dma_tx.Init.DestInc             = DMA_DINC_FIXED;        /* TDR 고정      */
  s_dma_tx.Init.SrcDataWidth        = DMA_SRC_DATAWIDTH_BYTE;
  s_dma_tx.Init.DestDataWidth       = DMA_DEST_DATAWIDTH_BYTE;
  s_dma_tx.Init.Priority            = DMA_LOW_PRIORITY_LOW_WEIGHT;
  s_dma_tx.Init.SrcBurstLength      = 1;
  s_dma_tx.Init.DestBurstLength     = 1;
  s_dma_tx.Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 |
                                        DMA_DEST_ALLOCATED_PORT1;
  s_dma_tx.Init.TransferEventMode   = DMA_TCEM_BLOCK_TRANSFER;
  s_dma_tx.Init.Mode                = DMA_NORMAL;
  if (HAL_DMA_Init(&s_dma_tx) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (HAL_DMA_ConfigChannelAttributes(&s_dma_tx, DMA_CHANNEL_NPRIV) != HAL_OK)
  {
    return HAL_ERROR;
  }
  __HAL_LINKDMA(&s_uart, hdmatx, s_dma_tx);

  /* --- UART ---
   * HAL_UART_Init 이 부르는 HAL_UART_MspInit(usart.c)은 USART1 만 다루므로
   * USART2 에 대해서는 아무것도 하지 않는다. 위에서 손으로 다 세운 이유다. */
  s_uart.Instance                    = USART2;
  s_uart.Init.BaudRate               = NILM_RAW_BAUD;
  s_uart.Init.WordLength             = UART_WORDLENGTH_8B;
  s_uart.Init.StopBits               = UART_STOPBITS_1;
  s_uart.Init.Parity                 = UART_PARITY_NONE;
  s_uart.Init.Mode                   = UART_MODE_TX_RX;
  s_uart.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
  s_uart.Init.OverSampling           = UART_OVERSAMPLING_16;
  s_uart.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
  s_uart.Init.ClockPrescaler         = UART_PRESCALER_DIV1;
  s_uart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&s_uart) != HAL_OK)
  {
    return HAL_ERROR;
  }
  /* FIFO 를 켜서 2Mbaud 에서 인터럽트 부담을 낮춘다 */
  (void)HAL_UARTEx_SetTxFifoThreshold(&s_uart, UART_TXFIFO_THRESHOLD_1_8);
  (void)HAL_UARTEx_SetRxFifoThreshold(&s_uart, UART_RXFIFO_THRESHOLD_1_8);
  (void)HAL_UARTEx_EnableFifoMode(&s_uart);

  /* --- NVIC: 측정 경로(우선순위 0)보다 낮게 둔다 --- */
  HAL_NVIC_SetPriority(GPDMA1_Channel6_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(GPDMA1_Channel6_IRQn);
  HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);

  /* 명령 수신: HAL 의 Receive_IT 상태머신을 쓰지 않고 RXNE 를 직접 받는다
   * (nilm_link.c 와 같은 방식. HAL 수신 상태가 송신과 얽히지 않는다).
   * FIFO 설정이 CR1 을 다시 쓰므로 반드시 그 뒤에 켤 것.                  */
  ATOMIC_SET_BIT(s_uart.Instance->CR1, USART_CR1_RXNEIE_RXFNEIE);

  return HAL_OK;
}

/* ------------------------------------------------------------------------- */
/* 콘솔 출력 (버스트 전송 중에는 조용히 버린다)                               */
/* ------------------------------------------------------------------------- */
static void raw_puts(const char *s)
{
  if (!s_ready || s_tx_busy)
  {
    return;              /* 프레임 사이에 텍스트를 끼워 넣지 않는다 */
  }
  (void)HAL_UART_Transmit(&s_uart, (const uint8_t *)s,
                          (uint16_t)strlen(s), 50u);
}

/* printf 는 여기서 건드리지 않는다.
 *
 * syscalls.c 의 _write() 가 이미 BSP 핸들(hcom_uart[COM1])로 한 줄을 통째로
 * 2ms 타임아웃 안에 내보내도록 손봐 둔 상태다. BSP 의 __io_putchar 는 그
 * 경로에서 아예 호출되지 않는다(USE_BSP_COM_FEATURE > 0 분기). 여기서
 * __io_putchar 를 또 정의하면 쓰이지도 않으면서 BSP 와 중복 정의로 링크만
 * 깨진다 - 실제로 그렇게 한 번 깨뜨렸다.
 *
 * 다만 그 _write 는 이 모듈과 같은 USART2 를 쓴다. 원시 프레임이 DMA 로
 * 나가는 중에 텍스트가 끼어들면 그 프레임이 깨지므로, syscalls.c 쪽에서
 * NILM_Raw_IsBusy() 로 막아 둔다(버스트가 도는 0.7초 동안만).             */

/* ------------------------------------------------------------------------- */
/* 명령 링                                                                    */
/* ------------------------------------------------------------------------- */
static int cmd_get(void)
{
  if (s_cmd_tail == s_cmd_head)
  {
    return -1;
  }
  int c = (int)s_cmd[s_cmd_tail];
  s_cmd_tail = (uint8_t)((s_cmd_tail + 1u) % CMD_BUF_SIZE);
  return c;
}

static void ring_reset(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  s_head = s_tail = s_count = 0u;
  s_cap_idx = 0u;
  s_missed  = 0u;
  s_gap_pending = false;
  __set_PRIMASK(primask);
}

static void cmd_start(void)
{
  if (s_state != ST_IDLE)
  {
    raw_puts("[raw] busy\r\n");
    return;
  }
  ring_reset();
  s_state = ST_CAPTURE;     /* 다음 ADC 블록부터 담기 시작한다 */
  raw_puts("[raw] capture start\r\n");
}

static void cmd_stop(void)
{
  if (s_state == ST_IDLE)
  {
    raw_puts("[raw] idle\r\n");
    return;
  }
  s_state = ST_IDLE;
  /* 나가고 있는 프레임은 끊지 않는다 - 반쪽 프레임을 선로에 남기면 수신측
   * 이 CRC 로 버려야 하고, 어차피 한 프레임 10ms 다. 링만 비운다.        */
  ring_reset();
  raw_puts("[raw] aborted\r\n");
}

static void cmd_status(void)
{
  char buf[128];
  const char *st = (s_state == ST_IDLE)    ? "idle"
                 : (s_state == ST_CAPTURE) ? "capture" : "drain";
  (void)snprintf(buf, sizeof(buf),
                 "[raw] %s  cyc=%u/%u  ring=%u/%u  missed=%u  bursts=%lu"
                 "  baud=%lu  frame=%uB\r\n",
                 st, (unsigned)s_cap_idx, (unsigned)NILM_RAW_CYCLES,
                 (unsigned)s_count, (unsigned)NILM_RAW_RING,
                 (unsigned)s_missed, (unsigned long)s_bursts,
                 (unsigned long)NILM_RAW_BAUD,
                 (unsigned)NILM_RAW_FRAME_SIZE);
  raw_puts(buf);
}

/* ------------------------------------------------------------------------- */
/* 공개 API                                                                   */
/* ------------------------------------------------------------------------- */
HAL_StatusTypeDef NILM_Raw_Init(void)
{
  s_head = s_tail = s_count = 0u;
  s_cmd_head = s_cmd_tail = 0u;
  s_state    = ST_IDLE;
  s_cap_idx  = 0u;
  s_missed   = 0u;
  s_bursts   = 0u;
  s_tx_busy  = false;
  s_ready    = false;

  if (raw_hw_init() != HAL_OK)
  {
    return HAL_ERROR;
  }
  s_ready = true;
  raw_puts("\r\n[raw] ready. R=capture 40 cycles, S=abort, ?=status\r\n");
  return HAL_OK;
}

void NILM_Raw_OnBlock(const uint32_t *src, uint32_t seq)
{
  if (s_state != ST_CAPTURE)
  {
    return;                       /* 평소에는 여기서 바로 빠진다 */
  }

  if (s_count < NILM_RAW_RING)
  {
    uint8_t h = s_head;
    /* 샘플을 프레임 안 제자리에 바로 넣는다 (나중에 다시 복사하지 않게).
     * DMA 반버퍼의 워드 배치가 곧 와이어 배치다 - 가공이 전혀 없다.     */
    memcpy(&s_ring[h][NILM_RAW_HDR], src, NILM_RAW_SAMPLE_BYTES);
    s_ring_seq[h] = seq;
    s_ring_arr[h] = (uint16_t)__HAL_TIM_GET_AUTORELOAD(&htim3);
    s_ring_idx[h] = (uint8_t)s_cap_idx;
    /* 그 순간 펌웨어가 쓰고 있던 오프셋. 샘플에는 반영하지 않는다 -
     * 원본을 그대로 두고 재현에 필요한 정보만 옆에 붙이는 것이다.       */
    s_ring_oh[h]  = NILM_GetOffsetHighQ4();
    s_ring_ol[h]  = NILM_GetOffsetLowQ4();
    s_ring_ov[h]  = NILM_GetOffsetVoltQ4();
    s_ring_flg[h] = s_gap_pending ? 0x01u : 0x00u;
    s_gap_pending = false;
    s_head  = (uint8_t)((h + 1u) % NILM_RAW_RING);
    s_count++;
  }
  else
  {
    /* 호스트가 133ms 넘게 멎었다. 이 주기는 버리지만 idx 는 계속 가므로
     * 수신기가 "몇 번째가 빠졌는지"를 정확히 안다.                       */
    s_missed++;
    s_gap_pending = true;
  }

  if (++s_cap_idx >= NILM_RAW_CYCLES)
  {
    s_state = ST_DRAIN;           /* 링에 남은 것만 마저 내보낸다 */
  }
}

void NILM_Raw_Poll(void)
{
  int c;

  if (!s_ready)
  {
    return;
  }

  /* 1) 명령 처리 */
  while ((c = cmd_get()) >= 0)
  {
    switch (c)
    {
      case 'R': case 'r': cmd_start();  break;
      case 'S': case 's': cmd_stop();   break;
      case '?':           cmd_status(); break;
      default:            break;        /* 개행 등은 조용히 무시 */
    }
  }

  /* 2) 전송 중이면 끝났는지만 본다.
   *    콜백 대신 gState 를 보는 이유는 파일 앞부분 주석 참조.           */
  if (s_tx_busy)
  {
    if (s_uart.gState != HAL_UART_STATE_READY)
    {
      return;                     /* 아직 나가는 중 */
    }
    s_tx_busy = false;
    {
      uint32_t primask = __get_PRIMASK();
      __disable_irq();
      /* s_count 를 먼저 본다: 전송 중에 'S' 로 중단되면 ring_reset() 이
       * 이미 큐를 비웠고, 그때 그냥 빼면 0 - 1 = 255 로 언더플로우해
       * 링을 통째로 다시 내보내게 된다. 비어 있으면 아무것도 안 한다.   */
      if (s_count > 0u)
      {
        s_tail = (uint8_t)((s_tail + 1u) % NILM_RAW_RING);
        s_count--;
      }
      __set_PRIMASK(primask);
    }
  }

  /* 3) 보낼 게 있으면 헤더 + CRC 를 채우고 DMA 시작 */
  if (s_count > 0u)
  {
    uint8_t  t = s_tail;
    uint8_t *p = s_ring[t];

    p[0] = 0xA5u;
    p[1] = 0x5Bu;
    p[2] = (uint8_t)NILM_RAW_PROTO_VER;
    p[3] = (uint8_t)(NILM_RAW_PAYLOAD & 0xFFu);
    p[4] = (uint8_t)((NILM_RAW_PAYLOAD >> 8) & 0xFFu);
    p[5] = (uint8_t)(s_ring_seq[t]         & 0xFFu);
    p[6] = (uint8_t)((s_ring_seq[t] >>  8) & 0xFFu);
    p[7] = (uint8_t)((s_ring_seq[t] >> 16) & 0xFFu);
    p[8] = (uint8_t)((s_ring_seq[t] >> 24) & 0xFFu);
    p[9]  = (uint8_t)(s_ring_arr[t]        & 0xFFu);
    p[10] = (uint8_t)((s_ring_arr[t] >> 8) & 0xFFu);
    p[11] = s_ring_idx[t];
    p[12] = (uint8_t)NILM_RAW_CYCLES;
    p[13] = (uint8_t)((uint16_t)s_ring_oh[t]       & 0xFFu);
    p[14] = (uint8_t)(((uint16_t)s_ring_oh[t] >> 8) & 0xFFu);
    p[15] = (uint8_t)((uint16_t)s_ring_ol[t]       & 0xFFu);
    p[16] = (uint8_t)(((uint16_t)s_ring_ol[t] >> 8) & 0xFFu);
    p[17] = (uint8_t)((uint16_t)s_ring_ov[t]       & 0xFFu);
    p[18] = (uint8_t)(((uint16_t)s_ring_ov[t] >> 8) & 0xFFu);
    p[19] = s_ring_flg[t];
    p[20] = 0u;

    /* CRC: ver 바이트부터 페이로드 끝까지 (WiFi 프레임과 같은 규칙) */
    uint16_t crc = crc16_ccitt(&p[2], 3u + NILM_RAW_PAYLOAD);
    p[NILM_RAW_FRAME_SIZE - 2u] = (uint8_t)(crc & 0xFFu);
    p[NILM_RAW_FRAME_SIZE - 1u] = (uint8_t)((crc >> 8) & 0xFFu);

    if (HAL_UART_Transmit_DMA(&s_uart, p, NILM_RAW_FRAME_SIZE) == HAL_OK)
    {
      s_tx_busy = true;
    }
    /* 실패하면 다음 Poll 에서 같은 프레임을 다시 시도한다 */
    return;
  }

  /* 4) 다 비웠고 캡처도 끝났으면 버스트 종료 */
  if (s_state == ST_DRAIN)
  {
    char buf[96];
    s_state = ST_IDLE;
    s_bursts++;
    (void)snprintf(buf, sizeof(buf),
                   "[raw] burst done: %u/%u cycles sent, %u missed\r\n",
                   (unsigned)(NILM_RAW_CYCLES - s_missed),
                   (unsigned)NILM_RAW_CYCLES, (unsigned)s_missed);
    raw_puts(buf);
  }
}

bool NILM_Raw_IsBusy(void)
{
  return (s_state != ST_IDLE) || s_tx_busy;
}

uint32_t NILM_Raw_GetBurstCount(void)
{
  return s_bursts;
}

/* ------------------------------------------------------------------------- */
/* 인터럽트 핸들러                                                            */
/*                                                                            */
/* CubeMX 는 USART2 도 GPDMA 채널 6 도 모르므로 이 두 벡터를 만들지 않는다.   */
/* 여기서 정의하면 스타트업의 weak 기본 핸들러를 그냥 덮어쓴다 -              */
/* stm32h5xx_it.c 를 한 줄도 고칠 필요가 없다.                                */
/* ------------------------------------------------------------------------- */
void USART2_IRQHandler(void)
{
  /* 명령 바이트 수거 (HAL 보다 먼저 - HAL 이 RDR 을 가져가면 못 읽는다) */
  while ((s_uart.Instance->ISR & USART_ISR_RXNE_RXFNE) != 0u)
  {
    uint8_t b   = (uint8_t)(s_uart.Instance->RDR & 0xFFu);
    uint8_t nxt = (uint8_t)((s_cmd_head + 1u) % CMD_BUF_SIZE);
    if (nxt != s_cmd_tail)
    {
      s_cmd[s_cmd_head] = b;
      s_cmd_head = nxt;
    }
    /* 링이 차면 버린다 - 명령은 한 글자라 쌓일 일이 없다 */
  }
  /* 포트를 여닫을 때 나는 프레이밍/오버런 에러를 지운다. 안 지우면 플래그가
   * 선 채로 남아 수신이 멎는다.                                           */
  s_uart.Instance->ICR = USART_ICR_ORECF | USART_ICR_FECF |
                         USART_ICR_NECF  | USART_ICR_PECF;

  /* 나머지(송신 완료 처리 등)는 HAL 에 맡긴다 */
  HAL_UART_IRQHandler(&s_uart);
}

void GPDMA1_Channel6_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&s_dma_tx);
}
