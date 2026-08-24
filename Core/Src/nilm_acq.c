/**
  ******************************************************************************
  * @file    nilm_acq.c
  * @brief   NILM 아날로그 프론트엔드 수집 + 보정 + 레인지 선택
  *
  *  신호 체인 (LTspice CTandVolt.asc 기준):
  *
  *  전류: SCT-013-100 (2000:1 CT) -> 부담저항 R8=27R
  *        -> U1 비반전 x(1 + 6.8k/2.7k) = x3.5185   -> ADC_high (PA1/PA0)
  *        -> U3 반전   x(-75k/5.1k)     = x-14.706  -> ADC_low  (PA6/PA7)
  *        (ADC_low는 ADC_high를 한 번 더 증폭한 신호이므로 작은 전류에서
  *         분해능이 14.7배 좋고, 대신 약 +/-2.36A 피크에서 먼저 클리핑된다)
  *
  *  전압: ZMPT-101B -> 부담저항 R12=220R
  *        -> U4 비반전 x(1 + 27k/2.2k) = x13.273    -> ADC_V    (PC4/PC5)
  *
  *  모든 신호는 버퍼된 1.65V 중간 레일 위에 실려 있고, 이 1.65V가 ADC의
  *  INN 핀에도 연결되므로 ADC는 0V를 중심으로 한 차동 측정이 된다.
  *
  *  ADC 값 해석:
  *   12비트 + 16배 오버샘플링(>>2) => 14비트 오프셋 바이너리.
  *   코드 8192 = 차동 0V,  1 LSB = VREF/8192 = 402.8uV.
  *
  *  타이밍:
  *   TIM3 TRGO(15,360Hz)마다 ADC1/ADC2가 듀얼 레귤러 동시 모드로 변환.
  *   결과는 공통 데이터 레지스터(CDR) 1워드에 [ADC2<<16 | ADC1]로 패킹되고
  *   GPDMA1 CH7이 순환(더블 버퍼) 모드로 RAM에 복사한다.
  *   버퍼 절반 = 정확히 60Hz 한 주기(256샘플)가 되도록 크기를 잡았다.
  ******************************************************************************
  */
#include "nilm_acq.h"
#include "adc.h"
#include "tim.h"

/* ------------------------------------------------------------------------- */
/* 보정 상수                                                                  */
/* ------------------------------------------------------------------------- */
#define NILM_VREF            3.3f       /* ADC 기준전압 [V]                   */
#define NILM_ADC_MID         8192       /* 14비트 오프셋 바이너리의 0V 코드   */
#define NILM_ADC_LSB         (NILM_VREF / 8192.0f)   /* 1카운트 = 402.8uV     */

/* --- 전류 경로 --- */
#define NILM_CT_RATIO        2000.0f    /* SCT-013-100: 100A -> 50mA          */
#define NILM_R_BURDEN        27.0f      /* 부담저항 R8 [ohm]                  */
#define NILM_GAIN_HIGH       (1.0f + 6800.0f / 2700.0f)   /* U1 이득: 3.5185  */
#define NILM_GAIN_LOW_EXTRA  (75000.0f / 5100.0f)         /* U3 이득: 14.706
                                                             (반전 증폭기)    */

/* 1차측 전류 1A당 ADC에 나타나는 전압 [V/A] */
#define NILM_SENS_HIGH       (NILM_R_BURDEN * NILM_GAIN_HIGH / NILM_CT_RATIO)
                             /* = 0.0475 V/A -> 측정 한계 약 +/-34.7A 피크    */
#define NILM_SENS_LOW        (NILM_SENS_HIGH * NILM_GAIN_LOW_EXTRA)
                             /* = 0.6985 V/A -> 약 +/-2.36A 피크에서 클리핑   */
#define NILM_I_SAT_A         (1.65f / NILM_SENS_HIGH)  /* 범위초과 시 포화값  */

/* --- 전압 경로 ---
 * ADC 1V당 계통 전압 [V]. 부담저항 200옴 기준.
 *
 * 이전 값 437.3은 유도식에서 실효값과 피크를 섞은 결과였다:
 *   0.268mA(ZMPT 2차 규격, 실효값) x 200R x 13.273 = 0.7114V  <- 실효값
 *   그런데 이것을 계통 "피크" 311.1V(=220Vrms의 피크)와 나눴다
 *   => sqrt(2)배 큰 값이 되어 Vrms가 1.41배로 읽혔다
 * 같은 쪽끼리 맞추면 220 / 0.7114 = 309.2 가 나온다.
 *
 * 실측 트리밍(2026-08-05): 기준 계측기 216V일 때 보드가 306.75V로 읽었다.
 *   437.3 x 216 / 306.75 = 307.9
 * 위 이론값 309.2와 0.4% 차이 - 원인이 sqrt(2) 혼동이었음을 확인해 준다.
 *
 * ZMPT-101B는 개체 편차가 크므로 보드/센서를 바꾸면 다시 트리밍할 것:
 *   새 값 = 현재값 x (기준 계측기 전압 / 보드가 읽은 Vrms)
 * 부담저항을 바꿔도 비례해서 다시 잡아야 한다(220옴이면 200/220을 곱함). */
#define NILM_VOLT_SCALE      307.9f

/* --- 클리핑 판정 ---
 * 클리핑은 ADC 포화가 아니라 op-amp(MCP6001) 출력 포화로 먼저 발생한다.
 * (레일-투-레일이지만 레일에서 약 25mV 안쪽까지만 출력 가능
 *   => 유효 차동 스윙 약 +/-1.62V)
 * 오프셋/부품 편차 여유를 두고 +/-1.55V부터 클리핑으로 간주한다.             */
#define NILM_CLIP_LIMIT_CNT  ((int32_t)(1.55f / NILM_VREF * 8192.0f)) /* 3847 */

/* ------------------------------------------------------------------------- */
/* DMA 버퍼 배치                                                              */
/*                                                                            */
/* 듀얼 모드 CDR 1워드 = [15:0] ADC1(마스터), [31:16] ADC2(슬레이브)          */
/* TIM3 트리거 1회마다 2랭크 시퀀스가 돌아 워드 2개가 쌓인다:                 */
/*   워드0 (랭크1): ADC1 CH1 = ADC_high | ADC2 CH4 = ADC_V (1번째 샘플)       */
/*   워드1 (랭크2): ADC1 CH3 = ADC_low  | ADC2 CH4 = ADC_V (2번째 샘플)       */
/* ------------------------------------------------------------------------- */
#define NILM_WORDS_PER_SAMPLE  2u
#define NILM_HALF_WORDS        (NILM_BLOCK_SAMPLES * NILM_WORDS_PER_SAMPLE)

static uint32_t s_dma_buf[2u * NILM_HALF_WORDS];   /* 4KiB, 절반씩 교대 사용 */

/* 독립적인 채널 오프셋 추적 (약 1.6초 시상수의 IIR 필터) */
static float s_offset_high = (float)NILM_ADC_MID;
static float s_offset_low  = (float)NILM_ADC_MID;
static float s_offset_volt = (float)NILM_ADC_MID;
#define OFFSET_IIR_ALPHA   0.01f

/* 결과 더블 버퍼: ISR이 한쪽을 채우는 동안 메인 루프가 다른 쪽을 읽는다 */
static NILM_Block          s_block[2];
static volatile NILM_Block *s_ready;     /* 완성된 최신 블록 (NULL=없음)      */
static uint8_t             s_widx;       /* 다음에 쓸 블록 인덱스 (0/1)       */
static uint32_t            s_seq;        /* 블록 순번 카운터                  */
static volatile uint32_t   s_dropped;    /* 메인 루프가 놓친 블록 수          */

/* ------------------------------------------------------------------------- */
/* 반 버퍼(= 계통 1주기) 처리: DMA 콜백에서 호출됨                            */
/* ------------------------------------------------------------------------- */
static void NILM_ProcessHalf(const uint32_t *src)
{
  NILM_Block *blk = &s_block[s_widx];

  blk->clip_low_count  = 0u;
  blk->clip_high_count = 0u;
  blk->clip_volt_count = 0u;

  uint32_t sum_high = 0u, sum_low = 0u, sum_volt = 0u;

  for (uint32_t i = 0u; i < NILM_BLOCK_SAMPLES; i++)
  {
    uint32_t w0 = src[NILM_WORDS_PER_SAMPLE * i];        /* high | V(랭크1)  */
    uint32_t w1 = src[NILM_WORDS_PER_SAMPLE * i + 1u];   /* low  | V(랭크2)  */

    uint16_t raw_high = w0 & 0xFFFFu;
    uint16_t raw_low  = w1 & 0xFFFFu;
    uint16_t raw_v_r1 = (uint16_t)(w0 >> 16);
    uint16_t raw_v_r2 = (uint16_t)(w1 >> 16);

    sum_high += raw_high;
    sum_low  += raw_low;
    sum_volt += raw_v_r1;  /* 전압은 랭크1 기준으로 누적 */

    /* 클리핑 판정은 기존과 동일하게 하드웨어 고정 기준점(8192) 사용 */
    int32_t d_high = (int32_t)raw_high - NILM_ADC_MID;
    int32_t d_low  = (int32_t)raw_low  - NILM_ADC_MID;
    int32_t v_r1   = (int32_t)raw_v_r1 - NILM_ADC_MID;
    int32_t v_r2   = (int32_t)raw_v_r2 - NILM_ADC_MID;
    int32_t d_volt;

    /* 실제 전류 변환에는 각 채널별로 추적된 정밀 오프셋(float)을 적용 */
    float f_high = (float)raw_high - s_offset_high;
    float f_low  = (float)raw_low  - s_offset_low;

    /* --- 전류 채널: 클리핑 감지 + 자동 레인지 선택 ----------------------
     * 판정 순서가 안전한 이유: ADC_low는 ADC_high를 14.7배 더 증폭한
     * 신호라서, ADC_low가 클리핑이 아니면 ADC_high는 절대 클리핑일 수
     * 없다. 따라서 low -> high -> 범위초과 순으로만 검사하면 된다.
     *
     * 전압 샘플은 "실제로 채택된 전류 샘플과 같은 랭크"에서 가져온다.
     * 듀얼 동시 모드에서는 같은 랭크의 ADC1/ADC2 변환이 같은 순간에
     * 일어나므로, 이렇게 하면 어떤 레인지를 쓰든 (V,I) 쌍의 시간차가
     * 0이 되어 V-I 위상 측정에 스큐가 생기지 않는다.                       */
    if ((d_low < NILM_CLIP_LIMIT_CNT) && (d_low > -NILM_CLIP_LIMIT_CNT))
    {
      /* 작은 전류: 고이득 경로 사용. */
      blk->current[i] = f_low * NILM_ADC_LSB / NILM_SENS_LOW;
      blk->range[i]   = NILM_RANGE_LOW;
      d_volt          = v_r2;                    /* 같은 랭크(2)의 전압 사용 */
      blk->voltage[i] = ((float)raw_v_r2 - s_offset_volt) * NILM_ADC_LSB * NILM_VOLT_SCALE;
    }
    else
    {
      blk->clip_low_count++;
      if ((d_high < NILM_CLIP_LIMIT_CNT) && (d_high > -NILM_CLIP_LIMIT_CNT))
      {
        /* 큰 전류: 저이득 경로로 폴백 */
        blk->current[i] = f_high * NILM_ADC_LSB / NILM_SENS_HIGH;
        blk->range[i]   = NILM_RANGE_HIGH;
      }
      else
      {
        /* 두 경로 모두 클리핑: 부호만 살려 측정 한계값으로 포화 처리 */
        blk->clip_high_count++;
        blk->current[i] = (d_high >= 0) ? NILM_I_SAT_A : -NILM_I_SAT_A;
        blk->range[i]   = NILM_RANGE_OVER;
      }
      d_volt = v_r1;                             /* 같은 랭크(1)의 전압 사용 */
      blk->voltage[i] = ((float)raw_v_r1 - s_offset_volt) * NILM_ADC_LSB * NILM_VOLT_SCALE;
    }

    /* --- 전압 채널: 클리핑 카운트 -------------------------------- */
    if ((d_volt >= NILM_CLIP_LIMIT_CNT) || (d_volt <= -NILM_CLIP_LIMIT_CNT))
    {
      blk->clip_volt_count++;
    }
  }

  /* --- 블록 주기 평균을 이용한 DC 오프셋 IIR 필터 갱신 --- */
  float avg_high = (float)sum_high / (float)NILM_BLOCK_SAMPLES;
  float avg_low  = (float)sum_low  / (float)NILM_BLOCK_SAMPLES;
  float avg_volt = (float)sum_volt / (float)NILM_BLOCK_SAMPLES;

  s_offset_high = s_offset_high * (1.0f - OFFSET_IIR_ALPHA) + avg_high * OFFSET_IIR_ALPHA;
  s_offset_low  = s_offset_low  * (1.0f - OFFSET_IIR_ALPHA) + avg_low  * OFFSET_IIR_ALPHA;
  s_offset_volt = s_offset_volt * (1.0f - OFFSET_IIR_ALPHA) + avg_volt * OFFSET_IIR_ALPHA;

  blk->seq = s_seq++;

  /* 이전 블록을 메인 루프가 아직 안 가져갔으면 덮어쓰고 카운트만 남긴다 */
  if (s_ready != NULL)
  {
    s_dropped++;
  }
  s_ready = blk;
  s_widx ^= 1u;          /* 다음 블록은 반대쪽 버퍼에 쓴다 */
}

/* ------------------------------------------------------------------------- */
/* 공개 API                                                                   */
/* ------------------------------------------------------------------------- */
HAL_StatusTypeDef NILM_Start(void)
{
  ADC_MultiModeTypeDef mm = {0};

  /* 차동 모드 오프셋 캘리브레이션 (ADC가 아직 꺼져 있는 상태에서만 가능) */
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_DIFFERENTIAL_ENDED) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_DIFFERENTIAL_ENDED) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* CubeMX 생성 코드는 DMAAccessMode = DISABLED라서 슬레이브(ADC2) 데이터를
   * 가져올 방법이 없다. 두 ADC 결과가 32비트 CDR에 패킹되어 ADC1의 DMA
   * 채널 하나로 함께 전송되도록 듀얼 DMA 모드를 다시 설정한다.             */
  mm.Mode             = ADC_DUALMODE_REGSIMULT;
  mm.DMAAccessMode    = ADC_DMAACCESSMODE_12_10_BITS;  /* 16비트 하프워드 x2 */
  mm.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_1CYCLE;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &mm) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 마스터+슬레이브 ADC를 켜고 CDR에 대한 순환 DMA 시작 (길이 단위: 워드) */
  if (HAL_ADCEx_MultiModeStart_DMA(&hadc1, s_dma_buf,
                                   2u * NILM_HALF_WORDS) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 실제 변환은 TIM3의 첫 업데이트 이벤트(TRGO)부터 시작된다 */
  return HAL_TIM_Base_Start(&htim3);
}

const NILM_Block *NILM_GetBlock(void)
{
  const NILM_Block *blk;
  uint32_t primask = __get_PRIMASK();

  /* s_ready 읽기와 NULL 클리어 사이에 ISR이 끼어들면 새 블록을 잃을 수
   * 있으므로 아주 짧게 인터럽트를 막아 원자적으로 처리한다 */
  __disable_irq();
  blk = (const NILM_Block *)s_ready;
  s_ready = NULL;
  __set_PRIMASK(primask);

  return blk;
}

uint32_t NILM_GetOverrunCount(void)
{
  return s_dropped;
}

/* ------------------------------------------------------------------------- */
/* HAL 콜백: GPDMA 반/전체 전송 완료, ADC 에러                                */
/* (순환 DMA라서 반 완료 = 앞쪽 절반 완성, 전체 완료 = 뒤쪽 절반 완성)        */
/* ------------------------------------------------------------------------- */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    NILM_ProcessHalf(&s_dma_buf[0]);                 /* 앞쪽 절반 처리 */
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    NILM_ProcessHalf(&s_dma_buf[NILM_HALF_WORDS]);   /* 뒤쪽 절반 처리 */
  }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    /* DMA/오버런 에러: 블록 하나 잃은 것으로 집계하고 동작은 계속한다 */
    s_dropped++;
  }
}
