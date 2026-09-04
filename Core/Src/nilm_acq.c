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
#include "nilm_raw.h"   /* 요청 시 원시 파형을 유선으로 뽑는 기능 */

#include <stdbool.h>

/* ------------------------------------------------------------------------- */
/* 보정 상수                                                                  */
/* ------------------------------------------------------------------------- */
#define NILM_VREF            3.3f       /* ADC 기준전압 [V]                   */
#define NILM_ADC_MID         8192       /* 14비트 오프셋 바이너리의 0V 코드   */
#define NILM_ADC_LSB         (NILM_VREF / 8192.0f)   /* 1카운트 = 402.8uV     */

/* --- 전류 경로 ---
 * 여기 있는 값은 저항 명목값이다. 의도적인 선택이므로 실측값으로 바꾸기
 * 전에 아래를 읽을 것.
 *
 * 2026-08-26 에 DMM 으로 실측한 값 (LTspice CTandVolt.asc 넷리스트와 일치):
 *   R8  부담저항   27.0   -> 27.1        (+0.37%)
 *   R9/R10 (U1)    6.8k/2.7k -> 6.69k/2.67k
 *   R5/R4  (U3)    75k/5.1k  -> 74.8k/5.04k
 * 이 값을 넣으면:
 *   SENS_HIGH 0.047500 -> 0.047501  (+0.002%. 부담저항 상승과 U1 이득
 *                                    하락이 거의 정확히 상쇄된다)
 *   SENS_LOW  0.698529 -> 0.704977  (+0.92%. 어긋난 건 U3 이득 한쪽뿐)
 * 즉 LOW 레인지 전류/전력이 명목값 기준으로 0.92% 높게 나온다.
 *
 * 그런데도 명목값을 유지하는 이유: 지금까지 모은 학습 데이터셋이 전부
 * 명목값으로 수집됐다. 여기만 바꾸면 그 이후 데이터가 예전 데이터와 0.92%
 * 어긋난 눈금을 갖게 되고, 그 불연속이 NILM 특징에는 절대 정확도보다 더
 * 해롭다. 어차피 이 오차는 LOW 레인지 전체에 걸린 상수배라 분류에는 영향이
 * 없다.
 *
 * 절대 정확도가 필요해지면(예: 기준 계측기와 맞춰야 할 때) 위 실측값으로
 * 바꾸고, 기존 데이터의 순수 LOW 구간에 0.99085 를 곱해 맞추면 된다.       */
#define NILM_CT_RATIO        2000.0f    /* SCT-013-100: 100A -> 50mA          */
#define NILM_R_BURDEN        27.0f      /* 부담저항 R8 [ohm] (명목)           */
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
 *
 * !! 저항값으로는 건드리지 말 것 !!
 * 위 "200옴 기준"은 옛 유도식의 흔적일 뿐이고, 실제 회로는 R12=220옴이다
 * (CTandVolt.asc). 307.9는 기준 계측기와 맞춘 실측 트리밍 값이라 실제
 * 부담저항도 U4 이득도 ZMPT 개체 편차도 이미 전부 흡수하고 있다. 넷리스트
 * 값을 보고 200/220 같은 보정을 곱하면 오히려 틀어진다.
 * 전류 경로와 달리 여기는 저항 실측이 필요 없다 - 기준 계측기가 답이다.
 * (참고: 넷리스트의 R12=220, R14=27k, R15=2.2k 는 전부 명목값 그대로라
 *  전압 쪽은 이번에 실측하지 않은 것으로 보인다. 어차피 불필요하다)      */
#define NILM_VOLT_SCALE      307.9f

/* --- 클리핑 판정 ---
 * 클리핑은 ADC 포화가 아니라 op-amp(MCP6001) 출력 포화로 먼저 발생한다.
 * (레일-투-레일이지만 레일에서 약 25mV 안쪽까지만 출력 가능
 *   => 유효 차동 스윙 약 +/-1.62V = +/-4022카운트)
 * 오프셋/부품 편차 여유를 두고 +/-1.55V부터 클리핑으로 간주한다.
 *
 * !! 이 판정은 반드시 하드웨어 고정 기준점(NILM_ADC_MID)으로 할 것 !!
 *
 * op-amp 출력 포화는 0.025V / 3.275V 라는 절대 전압에서 일어난다. 채널의
 * DC 오프셋이 얼마든 레일은 늘 같은 자리, 즉 ADC 코드로 8192 +/- 4022 에
 * 고정돼 있다. 그러므로 "이 샘플이 레일에 닿았나"의 기준도 8192 여야 한다.
 *
 * 추적 오프셋(s_offset_*)을 기준으로 삼으면 판정 창이 통째로 밀려 폭주한다.
 * LOW 경로는 x14.7 증폭단이라 채널 DC 오프셋 B가 수백 카운트는 우습게 나오는데
 * (op-amp 입력 오프셋 7mV -> 출력 100mV = 250카운트), 레일까지의 여유는
 * 4022 - 3847 = 175카운트뿐이다. 즉 B > 175 이면:
 *   1. 작은 부하에서 추적 오프셋이 8192+B 로 정상 수렴한다
 *   2. 전류가 커져 위쪽 레일(8192+4022)에 닿는 순간, 그 샘플의 편차는
 *      4022-B < 3847 이라 "클리핑 아님"으로 통과한다
 *   3. 통과한 레일 샘플이 오프셋 평균에 들어가 오프셋을 레일 쪽으로 더 민다
 *   4. 되돌아오는 힘이 없어 수십 초 만에 오프셋이 레일에 눌러앉고,
 *      반주기 전체가 전류 0A의 LOW 레인지로 오분류된다
 * 결과: 전류가 아무리 커져도 HIGH 로 전환되지 않는다.
 * (실측 재현: B=250 에서 오프셋 8442 -> 12070, LOW 오분류 50.4%)            */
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

/* 독립적인 채널 오프셋 추적 (약 1.6초 시상수의 IIR 필터).
 *
 * 용도는 "값 변환" 하나뿐이다 - LOW/HIGH를 오갈 때 DC 불연속이 생기지
 * 않게 하려고 채널마다 실제 0점을 따로 잡는다.
 * 클리핑 판정에는 절대 쓰지 않는다(NILM_CLIP_LIMIT_CNT 주석 참조).        */
static float s_offset_high = (float)NILM_ADC_MID;
static float s_offset_low  = (float)NILM_ADC_MID;
static float s_offset_volt = (float)NILM_ADC_MID;
#define OFFSET_IIR_ALPHA   0.01f

/* 추적 오프셋이 벗어날 수 있는 최대 범위 [카운트]. 8192 +/- 768 = +/-0.31V.
 *
 * MCP6001 입력 오프셋 최대 +/-4.5mV 가 U1(x3.5) -> U3(x14.7) 을 거치면
 * 출력에서 최대 약 750카운트가 되므로, 정상 개체는 이 안에 들어온다.
 * 이보다 크면 따라갈 대상이 아니라 하드웨어 고장이다. 클램프를 걸어 두면
 * 어떤 경로로 되먹임이 생기더라도 값이 무한정 밀려나지 않는다.
 * (클리핑 판정은 고정 기준으로 하므로 이 클램프와 무관하게 늘 정확하다)   */
#define OFFSET_MAX_DEV     768.0f

static float offset_iir(float prev, float avg)
{
  float v = prev * (1.0f - OFFSET_IIR_ALPHA) + avg * OFFSET_IIR_ALPHA;

  if (v > ((float)NILM_ADC_MID + OFFSET_MAX_DEV))
  {
    v = (float)NILM_ADC_MID + OFFSET_MAX_DEV;
  }
  else if (v < ((float)NILM_ADC_MID - OFFSET_MAX_DEV))
  {
    v = (float)NILM_ADC_MID - OFFSET_MAX_DEV;
  }
  return v;
}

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

  /* 오프셋 갱신 게이트용 카운터. blk->clip_*_count 와 세는 대상이 다르다:
   *   n_clip_high : HIGH 채널 자체의 클리핑 (blk->clip_high_count 는 "두
   *                 경로 모두" 클리핑한 샘플만 센다)
   *   n_clip_v_r1 : 랭크1 전압의 클리핑 (blk->clip_volt_count 는 그 샘플에서
   *                 실제로 채택된 랭크만 센다. sum_volt 는 랭크1만 쌓으므로
   *                 게이트도 랭크1로 봐야 구멍이 안 생긴다)                */
  uint32_t n_clip_high = 0u, n_clip_v_r1 = 0u;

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
    sum_volt += raw_v_r1;  /* 전압 오프셋은 랭크1 기준으로 누적 */

    /* --- 판정용: 하드웨어 고정 기준점(8192) ----------------------------
     * op-amp 레일 위치는 하드웨어 상수이므로 문턱도 고정이어야 한다.
     * 추적 오프셋을 쓰면 검출기가 자기 출력으로 자기 문턱을 만드는
     * 닫힌 루프가 되어 폭주한다(NILM_CLIP_LIMIT_CNT 주석 참조).          */
    int32_t d_high = (int32_t)raw_high - NILM_ADC_MID;
    int32_t d_low  = (int32_t)raw_low  - NILM_ADC_MID;
    int32_t d_v_r1 = (int32_t)raw_v_r1 - NILM_ADC_MID;
    int32_t d_v_r2 = (int32_t)raw_v_r2 - NILM_ADC_MID;
    int32_t d_volt;

    bool clip_low  = (d_low  >= NILM_CLIP_LIMIT_CNT) ||
                     (d_low  <= -NILM_CLIP_LIMIT_CNT);
    bool clip_high = (d_high >= NILM_CLIP_LIMIT_CNT) ||
                     (d_high <= -NILM_CLIP_LIMIT_CNT);

    if (clip_high) { n_clip_high++; }
    if ((d_v_r1 >= NILM_CLIP_LIMIT_CNT) || (d_v_r1 <= -NILM_CLIP_LIMIT_CNT))
    {
      n_clip_v_r1++;
    }

    /* --- 변환용: 채널별로 추적한 정밀 오프셋 --------------------------- */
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
     * 0이 되어 V-I 위상 측정에 스큐가 생기지 않는다.                     */
    if (!clip_low)
    {
      /* 작은 전류: 고이득 경로 사용. */
      blk->current[i] = f_low * NILM_ADC_LSB / NILM_SENS_LOW;
      blk->range[i]   = NILM_RANGE_LOW;
      d_volt          = d_v_r2;                    /* 같은 랭크(2)의 전압 사용 */
      blk->voltage[i] = ((float)raw_v_r2 - s_offset_volt) *
                        NILM_ADC_LSB * NILM_VOLT_SCALE;
    }
    else
    {
      blk->clip_low_count++;
      if (!clip_high)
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
      d_volt          = d_v_r1;                    /* 같은 랭크(1)의 전압 사용 */
      blk->voltage[i] = ((float)raw_v_r1 - s_offset_volt) *
                        NILM_ADC_LSB * NILM_VOLT_SCALE;
    }

    /* --- 전압 채널: 클리핑 카운트 -------------------------------- */
    if ((d_volt >= NILM_CLIP_LIMIT_CNT) || (d_volt <= -NILM_CLIP_LIMIT_CNT))
    {
      blk->clip_volt_count++;
    }
  }

  /* --- DC 오프셋 IIR 갱신: "클리핑이 하나도 없던 블록"에서만 -------------
   *
   * 클리핑된 블록의 평균은 참 중심이 아니다. op-amp 레일은 절대 코드
   * 8192 +/- 4022 에 고정인데 신호는 8192+B 를 중심으로 흔들리므로, 큰
   * 신호는 위쪽 레일에 더 일찍 눌린다. 그 파형의 평균은 8192+B 가 아니라
   * 8192 쪽으로 당겨진 값이다. 그걸 되먹이면 오프셋이 참값에서 밀려나고,
   * LOW 값 전체에 DC 오차가 생겨 레인지 전환점에 계단이 남는다(= 짝수 고조파).
   *
   * 실측 A/B (같은 핫플레이트 477W, 혼재율 49%, 같은 날):
   *          켜진 뒤     항상 갱신    이 코드(동결)
   *          0.25초        0.63%        0.64%      <- 둘 다 오프셋이 정확
   *          1초           2.23%        0.71%
   *          4초           4.67%        0.78%
   *          10초          5.56%        0.78%      <- 항상 갱신은 밀려난다
   * 상승 시상수가 1.67초로 OFFSET_IIR_ALPHA(0.01 x 60블록/s) 와 정확히
   * 같았다 - 오프셋 필터가 범인이라는 직접 증거다.
   *
   * 동결이 길어져도 안전하다: 이 값은 시상수 1.6초짜리 DC 드리프트 추적일
   * 뿐이고, 열 드리프트는 약 0.38카운트/degC (20degC 변해도 7.6카운트,
   * 전류로 4.4mA) 라 부하가 몇 시간 걸려 있어도 무시할 수 있다.
   *
   * 주의: 이 동결은 폭주 방지용이 아니다. 폭주는 판정 기준을 고정 8192 로
   * 두는 것(NILM_CLIP_LIMIT_CNT 주석)만으로 이미 완전히 막힌다. 이건
   * 순수하게 "클리핑 중 오프셋을 오염시키지 않기" 위한 것이다.            */
  if (n_clip_high == 0u)
  {
    s_offset_high = offset_iir(s_offset_high,
                               (float)sum_high / (float)NILM_BLOCK_SAMPLES);
  }
  if (blk->clip_low_count == 0u)
  {
    s_offset_low = offset_iir(s_offset_low,
                              (float)sum_low / (float)NILM_BLOCK_SAMPLES);
  }
  if (n_clip_v_r1 == 0u)
  {
    s_offset_volt = offset_iir(s_offset_volt,
                               (float)sum_volt / (float)NILM_BLOCK_SAMPLES);
  }

  blk->seq = s_seq++;

  /* 원시 파형 캡처가 걸려 있으면 이 주기의 ADC 원본을 그대로 넘긴다.
   * 캡처 중이 아니면 함수 첫 줄에서 바로 빠지므로 평소 부담은 없고,
   * 캡처 중에도 하는 일은 2048바이트 memcpy(약 4us) 하나뿐이다.        */
  NILM_Raw_OnBlock(src, blk->seq);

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

/* 추적 오프셋을 "8192 기준 편차 x 16" int16 으로.
 * OFFSET_MAX_DEV(768) 로 클램프돼 있으므로 x16 해도 +/-12288 - int16 안. */
static int16_t off_q4(float v)
{
  float d = (v - (float)NILM_ADC_MID) * 16.0f;
  return (int16_t)((d >= 0.0f) ? (d + 0.5f) : (d - 0.5f));
}

int16_t NILM_GetOffsetLowQ4(void)  { return off_q4(s_offset_low);  }
int16_t NILM_GetOffsetHighQ4(void) { return off_q4(s_offset_high); }
int16_t NILM_GetOffsetVoltQ4(void) { return off_q4(s_offset_volt); }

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
