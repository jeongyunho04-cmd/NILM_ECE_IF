/**
  ******************************************************************************
  * @file    nilm_dsp.c
  * @brief   PLL 동기 고조파 분석 + 전력 계산 + 위상 교정
  *
  *  [타임베이스 / PLL]
  *  TIM3는 명목상 240MHz/15625 = 15,360Hz로 트리거하므로 256샘플 블록이
  *  정확히 60.000Hz 한 주기가 된다. 실제 계통 주파수는 흔들리므로, 매 블록
  *  전압 기본파(DFT 빈 1)의 위상을 측정해 PI 제어기로 TIM3->ARR을 미세
  *  조정하여 그 위상을 0으로 몰아간다. 잠금이 되면:
  *   - 창이 코히어런트해진다: 빈 h = 정확히 h차 고조파, 누설 없음
  *   - 블록 간 스펙트럼 위상이 고정된다 -> 복소수 그대로 평균 가능(잡음 감소)
  *   - 계통 주파수 = SYSCLK / ((ARR+1) x 256) 로 바로 읽힌다
  *
  *  [스펙트럼]
  *  필요한 빈이 1..NILM_HARMONICS뿐이므로 테이블 기반 DFT를 쓴다.
  *  코히어런트 창에서는 FFT의 해당 빈과 결과가 완전히 같고, H<=32이면
  *  연산량도 전체 256포인트 FFT보다 적으며 비트리버스 같은 코드가 없다.
  *  스케일: X_h = (2/N) x sum(...) 이므로 |X_h| = 그 고조파의 피크 진폭,
  *  |X_h|/sqrt(2) = 실효값.
  *
  *  [위상 교정]
  *  CT/ZMPT와 두 op-amp 체인이 만드는 위상 오차는 전류 레인지마다 다르다.
  *  순저항 부하에서는 참 위상차가 0이므로 "측정된 위상차 = 오차"다.
  *  이를 NILM_CAL_BLOCKS 블록 동안 평균해 레인지별로 저장하고, 이후 전류
  *  스펙트럼을 h차마다 h x 오프셋만큼 역회전시켜 보정한다(시간지연 모델:
  *  지연성 오차는 주파수에 비례하므로 고조파에도 올바르게 적용된다).
  *  오프셋이 180도 근처면 CT 극성이 뒤집힌 것으로 보고 부호 반전 +
  *  잔여 지연으로 분해해 처리한다.
  ******************************************************************************
  */
#include "nilm_dsp.h"
#include "tim.h"
#include <math.h>
#include <string.h>

#define N_PTS            NILM_BLOCK_SAMPLES          /* 256                  */
#define N_HARM           NILM_HARMONICS
#define PI_F             3.14159265358979f

/* ---- PLL 튜닝 -----------------------------------------------------------
 * 플랜트 이득: ARR 1카운트는 블록 길이를 256 x 4ns 바꾸므로, 다음 창
 * 시작점에서 보이는 계통 위상을 2*pi*60*256*4e-9 = 3.86e-4 rad/블록만큼
 * 바꾼다. Kp=650이면 루프 이득 0.25, 극점 약 {0.82, 0.93} -> 60Hz 블록
 * 속도 기준 약 1초에 정착. Ki는 주파수 오프셋을 흡수하는 적분항.            */
#define PLL_KP           650.0f      /* [ARR카운트/rad]                      */
#define PLL_KI           30.0f       /* [ARR카운트/rad/블록]                 */
/* SYSCLK 240MHz 기준: ARR+1 = 240e6/(f_mains x 256)
 *   65Hz -> 14423,  60Hz -> 15625(명목),  55Hz -> 17045                    */
#define PLL_ARR_MIN      14400.0f    /* 계통 ~65Hz에 해당하는 하한           */
#define PLL_ARR_MAX      17100.0f    /* 계통 ~55Hz에 해당하는 상한           */
#define PLL_MIN_V1RMS    50.0f       /* [V] 기본파가 이보다 작으면(정전 등)
                                        PLL 동결 + 잠금 해제                 */
#define PLL_LOCK_RAD     0.02f       /* |위상오차|가 이보다 작으면 잠금 후보 */
#define PLL_UNLOCK_RAD   0.10f       /* 이보다 커지면 잠금 해제              */
#define PLL_LOCK_BLOCKS  30u         /* 잠금 판정에 필요한 연속 블록 수      */

/* ---- 위상 교정 ----------------------------------------------------------*/
#define NILM_CAL_BLOCKS      120u    /* 약 2초 평균                          */
#define NILM_CAL_TIMEOUT     600u    /* 약 10초 안에 조건 미달이면 포기      */

/* ---- 안티앨리어싱 RC 크기 보상 ------------------------------------------
 * 세 ADC 입력 모두 동일한 1k/100n 저역통과(fc=1.59kHz)를 지난다.
 * 동일하기 때문에 V-I "위상"에서는 자동으로 상쇄되지만, 고조파 "크기"는
 * 감쇠된다: |H(f)| = 1/sqrt(1+(f/fc)^2). 스펙트럼에 그 역수를 곱해
 * 되돌린다 (15차/900Hz에서 약 13% 보정).                                    */
#define NILM_RC_FC_HZ    1591.55f    /* = 1/(2*pi*1k*100n)                   */

typedef struct { float re; float im; } cplx_t;   /* 복소수 (Re, Im)          */

/* --- 내부 테이블 --- */
static float  s_sin[N_PTS];                 /* sin(2*pi*n/256) 룩업          */
static float  s_rc_gain[N_HARM + 1u];       /* h차에서의 1/|H(f)| 보정 계수  */

/* --- PLL 상태 --- */
static float  s_arr_nom;                    /* CubeMX가 넣은 명목 ARR(15624) */
static float  s_pll_integ;                  /* PI 적분항                     */
static bool   s_pll_locked;
static uint32_t s_lock_cnt;                 /* 잠금 판정용 연속 블록 카운터  */
static float  s_freq_hz = 60.0f;            /* ARR에서 역산한 계통 주파수    */

/* --- 레인지별 위상 교정값 (기본파 기준, 시간지연 모델) --- */
typedef struct
{
  bool  valid;       /* 교정값 존재 여부                                     */
  float sign;        /* +1, CT가 반대로 감겨 있으면 -1                       */
  float delay_rad;   /* 부호 분리 후 남은 기본파 위상 오프셋 [rad]           */
  float total_deg;   /* 원본 측정값 [도] (Get/Set API로 저장/복원하는 값)    */
} phase_cal_t;

static phase_cal_t s_cal[2];                /* [LOW], [HIGH] 두 레인지       */
static NILM_CalState s_cal_state = NILM_CAL_IDLE;
static cplx_t   s_cal_acc;                  /* I1 x conj(V1) 복소 누적       */
static uint32_t s_cal_cnt, s_cal_tries;
static NILM_Range s_cal_range;              /* 지금 누적 중인 레인지         */

/* --- 평균(0.5초 창) 누적기: 메인 루프에서만 접근, ISR 접근 없음 --- */
static cplx_t   s_vh_acc[N_HARM + 1u];      /* 전압 스펙트럼 복소 누적       */
static cplx_t   s_ih_acc[N_HARM + 1u];      /* 전류 스펙트럼 복소 누적       */
static float    s_acc_v2, s_acc_i2;         /* 시간영역 제곱합 (rms용)       */
static uint32_t s_acc_blocks;               /* 누적된 블록 수                */
static uint32_t s_range_cnt[2];             /* 창 안의 LOW/HIGH 주기 수      */

/* --- 짧은 창 전압 누적기 (창의 마지막 NILM_DSP_VWIN_BLOCKS 주기) ---------
 * 보고용 전압 고조파(vh_rms / vh_deg / thd_v) 전용이다. 전력량과 위상차는
 * 위의 30주기 누적기(s_vh_acc)를 그대로 쓴다 - 이유는 nilm_dsp.h 의
 * NILM_DSP_VWIN_BLOCKS 주석 참조.                                          */
static cplx_t   s_vhs_acc[N_HARM + 1u];
static uint32_t s_vhs_blocks;

/* 고차 전압 고조파(17,19,...,31): 60초 창 복소 누적.
 * 만드는 방식은 위의 1~15차와 같고 창 길이만 다르다(nilm_dsp.h 주석 참조).
 * 위상 기준이 될 기본파도 반드시 같은 창에서 모은다 - 다른 창의 기본파를
 * 쓰면 두 창의 시점 차이가 그대로 위상에 실린다(vh_deg 주석과 같은 이유). */
static float    s_rc_gain_hi[NILM_HARM_HI_N];
static cplx_t   s_vhh_acc[NILM_HARM_HI_N];
static cplx_t   s_vhh_v1;
static uint32_t s_vhh_blocks;
static float    s_vhh_rms[NILM_HARM_HI_N];   /* 마지막으로 완성된 창의 결과 */
static float    s_vhh_deg[NILM_HARM_HI_N];
static uint16_t s_vhh_seq;

_Static_assert(NILM_DSP_VWIN_BLOCKS >= 1u &&
               NILM_DSP_VWIN_BLOCKS <= NILM_DSP_AVG_BLOCKS,
               "NILM_DSP_VWIN_BLOCKS must be within 1..NILM_DSP_AVG_BLOCKS");

/* 주기별 레인지 라벨의 래치 상태 (히스테리시스). nilm_dsp.h 의
 * NILM_RANGE_UP_A / NILM_RANGE_DOWN_A 주석에 배경이 있다.
 * 샘플별 신호경로 선택(nilm_acq.c)과는 무관하다 - 그쪽은 손대지 않는다.    */
static NILM_Range s_range_state = NILM_RANGE_LOW;
static uint32_t s_acc_over, s_acc_vclip;    /* 클리핑 카운트 합              */
static uint32_t s_over_map_work;            /* 범위초과 발생 주기 비트맵     */

static NILM_CycleData s_cycles_work[NILM_DSP_AVG_BLOCKS]; /* 주기별 작업 버퍼
                                               (발행 시 s_result로 복사되어
                                                다음 창이 채워지는 동안에도
                                                GetResult 포인터가 안전)     */

static NILM_Result s_result;                /* 발행용 결과 버퍼              */
static bool        s_result_new;            /* 새 결과 플래그                */
static uint32_t    s_result_seq;

/* ------------------------------------------------------------------------- */
/* 각도를 (-pi, +pi] 범위로 정규화                                            */
static float wrap_pi(float a)
{
  while (a >  PI_F) { a -= 2.0f * PI_F; }
  while (a < -PI_F) { a += 2.0f * PI_F; }
  return a;
}

void NILM_DSP_Init(void)
{
  /* 사인 룩업 테이블: cos은 sin 테이블의 +90도(=64칸) 오프셋으로 얻는다 */
  for (uint32_t n = 0u; n < N_PTS; n++)
  {
    s_sin[n] = sinf(2.0f * PI_F * (float)n / (float)N_PTS);
  }
  /* h차 고조파(h x 60Hz)에서의 RC 감쇠 역보정 계수 */
  s_rc_gain[0] = 1.0f;
  for (uint32_t h = 1u; h <= N_HARM; h++)
  {
    float r = (float)h * 60.0f / NILM_RC_FC_HZ;
    s_rc_gain[h] = sqrtf(1.0f + r * r);
  }
  /* 고차 전압 고조파용 RC 보상 계수 (h31에서 x1.538까지 커진다) */
  for (uint32_t k = 0u; k < NILM_HARM_HI_N; k++)
  {
    float rr = (float)NILM_HARM_HI_ORDER(k) * 60.0f / NILM_RC_FC_HZ;
    s_rc_gain_hi[k] = sqrtf(1.0f + rr * rr);
  }

  /* PLL의 기준점: CubeMX가 설정한 명목 ARR을 기억해 둔다 */
  s_arr_nom = (float)__HAL_TIM_GET_AUTORELOAD(&htim3);

  /* 실측해 둔 레인지별 위상 교정값을 넣는다(nilm_dsp.h 주석에 출처 있음).
   * 0은 "미교정"이라 건너뛴다 - 그래야 cal_applied가 교정된 레인지만
   * 표시한다. 런타임에 이 값을 덮는 경로는 이제 없다(버튼 교정 삭제).   */
  if (NILM_CAL_DEFAULT_LOW_DEG != 0.0f)
  {
    NILM_DSP_SetPhaseCalDeg(NILM_RANGE_LOW, NILM_CAL_DEFAULT_LOW_DEG);
  }
  if (NILM_CAL_DEFAULT_HIGH_DEG != 0.0f)
  {
    NILM_DSP_SetPhaseCalDeg(NILM_RANGE_HIGH, NILM_CAL_DEFAULT_HIGH_DEG);
  }
}

/* 한 블록의 빈 1..N_HARM DFT: out[h] = (2/N) x sum x[n]*e^(-j*2pi*h*n/N).
 * 코히어런트 창에서 DC 오프셋(1.65V 기준 오차 등)은 빈 0에만 실리고
 * h>=1 빈과는 직교하므로 미리 빼줄 필요가 없다.                             */
static void dft_harmonics(const float *x, cplx_t *out)
{
  for (uint32_t h = 1u; h <= N_HARM; h++)
  {
    float re = 0.0f, im = 0.0f;
    uint32_t idx = 0u;                 /* 각도 인덱스 = (h*n) mod 256 */
    for (uint32_t n = 0u; n < N_PTS; n++)
    {
      float xn = x[n];
      re += xn * s_sin[(idx + (N_PTS / 4u)) & (N_PTS - 1u)];   /* cos항  */
      im -= xn * s_sin[idx];                                   /* -sin항 */
      idx = (idx + h) & (N_PTS - 1u);  /* 곱셈 없이 h씩 누적 (mod 256)  */
    }
    out[h].re = re * (2.0f / (float)N_PTS);
    out[h].im = im * (2.0f / (float)N_PTS);
  }
}

/* 빈 h 하나만 DFT. 위 dft_harmonics 의 안쪽 루프와 같은 규약(피크 스케일).
 * 고차 전압 고조파는 차수가 띄엄띄엄해서(17,19,..) 범위 루프가 안 맞는다.  */
static cplx_t dft_bin(const float *x, uint32_t h)
{
  float re = 0.0f, im = 0.0f;
  uint32_t idx = 0u;
  for (uint32_t n = 0u; n < N_PTS; n++)
  {
    float xn = x[n];
    re += xn * s_sin[(idx + (N_PTS / 4u)) & (N_PTS - 1u)];
    im -= xn * s_sin[idx];
    idx = (idx + h) & (N_PTS - 1u);
  }
  cplx_t out = { re * (2.0f / (float)N_PTS), im * (2.0f / (float)N_PTS) };
  return out;
}

/* ------------------------------------------------------------------------- */
/* PLL 갱신: 전압 기본파 빈(v1)의 위상을 0으로 모는 PI 제어                   */
/* ------------------------------------------------------------------------- */
static void pll_update(const cplx_t *v1)
{
  /* |V1|은 피크 진폭이므로 0.70711을 곱해 실효값으로 환산 */
  float v1rms = sqrtf(v1->re * v1->re + v1->im * v1->im) * 0.70711f;

  if (v1rms < PLL_MIN_V1RMS)
  {
    s_pll_locked = false;              /* 계통 없음: ARR 유지, 잠금 해제 */
    s_lock_cnt = 0u;
    return;
  }

  /* 위상 오차: 잠기면 창이 항상 코사인 피크에서 시작하므로 0이 된다.
   * 계통이 창보다 빠르면(f_mains 높음) 위상이 +로 흐른다 -> ARR을 줄여
   * 샘플링을 빠르게 해서 따라잡는다 (아래 부호 관계).                       */
  float err = wrap_pi(atan2f(v1->im, v1->re));

  s_pll_integ += PLL_KI * err;
  float arr = s_arr_nom - (PLL_KP * err + s_pll_integ);

  /* ARR 클램프 + 적분 와인드업 방지(클램프된 만큼 적분항을 되돌림) */
  if (arr < PLL_ARR_MIN) { arr = PLL_ARR_MIN; s_pll_integ = s_arr_nom - PLL_KP * err - arr; }
  if (arr > PLL_ARR_MAX) { arr = PLL_ARR_MAX; s_pll_integ = s_arr_nom - PLL_KP * err - arr; }

  uint32_t arr_u = (uint32_t)(arr + 0.5f);
  /* ARR 프리로드가 켜져 있으므로 다음 타이머 주기부터 글리치 없이 적용됨 */
  __HAL_TIM_SET_AUTORELOAD(&htim3, arr_u);

  /* 잠긴 상태에서는 트리거 주파수/256 = 계통 주파수 */
  s_freq_hz = (float)SystemCoreClock / ((float)(arr_u + 1u) * (float)N_PTS);

  /* 잠금/해제 판정 (히스테리시스) */
  float aerr = fabsf(err);
  if (aerr < PLL_LOCK_RAD)
  {
    if (s_lock_cnt < PLL_LOCK_BLOCKS) { s_lock_cnt++; }
    else                              { s_pll_locked = true; }
  }
  else if (aerr > PLL_UNLOCK_RAD)
  {
    s_pll_locked = false;
    s_lock_cnt = 0u;
  }
}

/* ------------------------------------------------------------------------- */
/* 위상 교정 진행: 순저항 부하 상태에서 V-I 기본파 위상차를 평균             */
/* ------------------------------------------------------------------------- */
static void cal_update(const NILM_Block *blk, const cplx_t *v1, const cplx_t *i1)
{
  if (s_cal_state != NILM_CAL_RUNNING)
  {
    return;
  }
  if (++s_cal_tries > NILM_CAL_TIMEOUT)
  {
    s_cal_state = NILM_CAL_FAILED;     /* 유효 블록이 계속 안 모이면 포기 */
    return;
  }

  /* 깨끗한 블록만 채택: PLL 잠금 + 클리핑 없음 + 단일 레인지 */
  if (!s_pll_locked || (blk->clip_high_count != 0u) || (blk->clip_volt_count != 0u))
  {
    return;
  }
  NILM_Range r = (NILM_Range)blk->range[0];
  if (r == NILM_RANGE_OVER)
  {
    return;
  }
  for (uint32_t i = 1u; i < N_PTS; i++)
  {
    if (blk->range[i] != (uint8_t)r) { return; }    /* 레인지 혼재 블록 */
  }

  /* 도중에 레인지가 바뀌면 그동안의 누적을 버리고 새로 시작 */
  if (s_cal_cnt == 0u) { s_cal_range = r; }
  else if (r != s_cal_range) { s_cal_cnt = 0u; s_cal_acc.re = s_cal_acc.im = 0.0f; s_cal_range = r; }

  /* I1 x conj(V1) 누적: 그 각도 = angle(I1) - angle(V1) = 위상 오차.
   * 복소수로 누적하면 각도 평균을 안전하게(랩어라운드 없이) 구할 수 있다  */
  s_cal_acc.re += i1->re * v1->re + i1->im * v1->im;
  s_cal_acc.im += i1->im * v1->re - i1->re * v1->im;

  if (++s_cal_cnt >= NILM_CAL_BLOCKS)
  {
    float off = atan2f(s_cal_acc.im, s_cal_acc.re);  /* 평균 위상 오차 */
    phase_cal_t *c = &s_cal[s_cal_range];

    c->total_deg = off * 180.0f / PI_F;
    if (fabsf(off) > 0.5f * PI_F)
    {
      /* 오차가 90도를 넘으면 CT가 반대로 물린 것: 극성 반전은 주파수와
       * 무관한 -1 곱이므로 지연 모델과 분리해서 처리해야 한다            */
      c->sign      = -1.0f;
      c->delay_rad = wrap_pi(off - PI_F);
    }
    else
    {
      c->sign      = 1.0f;
      c->delay_rad = off;
    }
    c->valid    = true;
    s_cal_state = NILM_CAL_DONE;
  }
}

/* ------------------------------------------------------------------------- */
/* 고차 전압 고조파 60초 창이 다 차면 호출: 누적치 -> 스냅샷                  */
/* ------------------------------------------------------------------------- */
static void vh_high_publish(void)
{
  float inv  = 1.0f / (float)s_vhh_blocks;
  float ang1 = atan2f(s_vhh_v1.im, s_vhh_v1.re);   /* 같은 창의 기본파 위상 */

  for (uint32_t k = 0u; k < NILM_HARM_HI_N; k++)
  {
    float re = s_vhh_acc[k].re * inv;
    float im = s_vhh_acc[k].im * inv;
    /* |X|^2 -> rms = |X|/sqrt(2) (X는 피크 스케일). vh_rms 와 같은 규약 */
    s_vhh_rms[k] = sqrtf(re * re + im * im) * 0.70711f;
    s_vhh_deg[k] = wrap_pi(atan2f(im, re) -
                           (float)NILM_HARM_HI_ORDER(k) * ang1) * 180.0f / PI_F;
    s_vhh_acc[k].re = s_vhh_acc[k].im = 0.0f;
  }
  s_vhh_v1.re  = s_vhh_v1.im = 0.0f;
  s_vhh_blocks = 0u;
  s_vhh_seq++;
}

/* ------------------------------------------------------------------------- */
/* 평균 창이 다 차면 호출: 누적치 -> 최종 NILM_Result 계산                    */
/* ------------------------------------------------------------------------- */
static void publish_result(void)
{
  NILM_Result *r = &s_result;
  float inv_n = 1.0f / (float)s_acc_blocks;   /* 30주기 복소 평균용     */
  /* 전압 고조파 보고용 짧은 창(창의 마지막 VWIN 주기)의 복소 평균 계수 */
  float inv_vs = 1.0f / (float)((s_vhs_blocks > 0u) ? s_vhs_blocks : 1u);

  /* 창에서 지배적이었던 전류 레인지 = 30주기의 래치 라벨 다수결.
   * 주기별 range 와 같은 판정을 쓰므로 win_range 와 range 가 서로 어긋나지
   * 않는다. 실제 위상 교정은 이미 주기 단위로 적용돼 있고, 여기서는
   * phase_cal_applied 표시에만 쓴다.                                       */
  NILM_Range dom = (s_range_cnt[NILM_RANGE_HIGH] > s_range_cnt[NILM_RANGE_LOW])
                   ? NILM_RANGE_HIGH : NILM_RANGE_LOW;
  const phase_cal_t *cal = &s_cal[dom];

  r->range             = (uint8_t)dom;
  r->phase_cal_applied = cal->valid;
  r->freq_hz           = s_freq_hz;
  r->pll_locked        = s_pll_locked;
  r->over_range_count  = (uint16_t)s_acc_over;
  r->clip_volt_count   = (uint16_t)s_acc_vclip;
  r->over_cycle_map    = s_over_map_work;

  float p_total = 0.0f, sum_v2 = 0.0f, sum_i2 = 0.0f;

  r->vh_rms[0] = r->vh_deg[0] = r->ih_rms[0] = r->ih_deg[0] = 0.0f;

  cplx_t v1 = {0}, i1 = {0};       /* 30주기 창의 평균 기본파 (아래서 채움) */
  float ang_v1  = 0.0f;            /* 그 전압 기본파의 위상 - 전류 위상 기준 */
  float ang_vs1 = 0.0f;            /* 짧은 창 전압 기본파 위상 - vh_deg 기준 */

  for (uint32_t h = 1u; h <= N_HARM; h++)
  {
    /* 복소 평균 (RC 보상과 위상 교정은 ProcessBlock에서 블록 단위로
     * 이미 적용된 상태로 누적되어 있다)                                    */
    cplx_t vh = { s_vh_acc[h].re  * inv_n,  s_vh_acc[h].im  * inv_n  };
    cplx_t ih = { s_ih_acc[h].re  * inv_n,  s_ih_acc[h].im  * inv_n  };
    /* 보고용 전압 스펙트럼은 짧은 창에서 따로 뽑는다 (기기 on/off 계단이
     * 30주기 평균에 뭉개지지 않게. NILM_DSP_VWIN_BLOCKS 주석 참조)         */
    cplx_t vs = { s_vhs_acc[h].re * inv_vs, s_vhs_acc[h].im * inv_vs };

    if (h == 1u)
    {
      v1 = vh;
      i1 = ih;
      ang_v1  = atan2f(vh.im, vh.re);
      ang_vs1 = atan2f(vs.im, vs.re);
    }

    /* |X|^2 -> rms = |X|/sqrt(2)  (X는 피크 스케일) */
    float vmag2 = vs.re * vs.re + vs.im * vs.im;   /* 보고용 = 짧은 창 */
    float imag2 = ih.re * ih.re + ih.im * ih.im;
    r->vh_rms[h] = sqrtf(vmag2) * 0.70711f;
    r->ih_rms[h] = sqrtf(imag2) * 0.70711f;
    sum_v2 += vmag2;
    sum_i2 += imag2;

    /* h차 전압 위상: 전류와 똑같은 관례로 arg(V_h) - h x arg(V_1).
     * 단 기준이 되는 V_1 은 반드시 같은 창(짧은 창)의 것이어야 한다 -
     * 다른 창의 기본파를 기준으로 쓰면 두 창의 시점 차이가 위상에 그대로
     * 실린다. 정의상 h=1 에서는 0 이 나온다.                              */
    r->vh_deg[h] = wrap_pi(atan2f(vs.im, vs.re) - (float)h * ang_vs1)
                   * 180.0f / PI_F;

    /* h차 전류 위상: 기준을 h x (전압 기본파 위상)으로 잡으면 창 시작
     * 위치가 소거되어 부하 고유의 값(NILM 시그니처)이 된다                 */
    r->ih_deg[h] = wrap_pi(atan2f(ih.im, ih.re) - (float)h * ang_v1)
                   * 180.0f / PI_F;

    /* 유효전력 기여분: P_h = Re{Vh x conj(Ih)}/2 (피크 스케일이라 /2).
     * V와 I가 같은 30주기 창이어야 하므로 여기서는 vs 가 아니라 vh 다.     */
    p_total += 0.5f * (vh.re * ih.re + vh.im * ih.im);
  }

  /* 고차 전압 고조파는 60초 창이라 발행 주기와 무관하게 마지막 스냅샷을
   * 그대로 싣는다. 언제 갱신됐는지는 vh_hi_seq 로 알 수 있다.             */
  for (uint32_t k = 0u; k < NILM_HARM_HI_N; k++)
  {
    r->vh_hi_rms[k] = s_vhh_rms[k];
    r->vh_hi_deg[k] = s_vhh_deg[k];
  }
  r->vh_hi_seq = s_vhh_seq;

  r->p_w    = p_total;
  /* Q1 = Im{V1 x conj(I1)}/2, 전류 지상(유도성)일 때 양수가 되는 부호 */
  r->q1_var = 0.5f * (v1.im * i1.re - v1.re * i1.im);

  /* 실효값은 시간영역 제곱합에서 (H차 밖 성분까지 포함).
   * 블록 평균을 빼고 누적했으므로 DC 오프셋 오차는 제거되어 있다.
   *
   * s_rc_gain[1] 을 곱하는 이유: 시간영역 샘플은 안티앨리어싱 RC를 지난
   * 뒤의 값이라 60Hz에서 이미 0.071% 감쇠해 있다. P 는 RC 보상이 끝난
   * 스펙트럼으로 계산하는데 여기만 보상하지 않으면 S = vrms x irms 가
   * g1^2 = 0.142% 작게 나와 순저항 부하에서 pf > 1 이 된다.
   * (2026-08-07 주전자 실측: pf 평균 1.00082, 주기의 94.9%가 1 초과.
   *  나머지 0.06% 차이는 15차 위 잡음이 실효값에만 들어가는 몫이라 정상.)
   * 에너지의 99% 이상이 기본파이므로 기본파 계수 하나로 보정하면
   * 고조파 몫의 잔차는 0.001% 미만이다.                                   */
  r->vrms = sqrtf(s_acc_v2 * inv_n / (float)N_PTS) * s_rc_gain[1];
  r->irms = sqrtf(s_acc_i2 * inv_n / (float)N_PTS) * s_rc_gain[1];
  r->s_va = r->vrms * r->irms;
  r->pf   = (r->s_va > 1e-6f) ? (r->p_w / r->s_va) : 0.0f;

  /* 기본파 위상차 [도]: 양수 = 전류가 늦음(유도성) */
  r->phase_deg = wrap_pi(ang_v1 - atan2f(i1.im, i1.re)) * 180.0f / PI_F;

  /* THD = (기본파 제외 고조파 rms 합) / 기본파 rms.
   * 부동소수점 반올림으로 차가 살짝 음수가 될 수 있어 가드를 둔다.
   * thd_v 는 vh_rms 와 같은 짧은 창에서 나온다(비율이라 창이 달라도
   * 자기 자신끼리는 일관적이다). thd_i 는 30주기 창 그대로.               */
  float v1r = r->vh_rms[1], i1r = r->ih_rms[1];
  float vd2 = sum_v2 * 0.5f - v1r * v1r;      /* 고조파만의 rms^2 */
  float id2 = sum_i2 * 0.5f - i1r * i1r;
  r->thd_v = ((v1r > 1e-6f) && (vd2 > 0.0f)) ? sqrtf(vd2) / v1r : 0.0f;
  r->thd_i = ((i1r > 1e-6f) && (id2 > 0.0f)) ? sqrtf(id2) / i1r : 0.0f;

  /* 주기별 데이터 30개를 결과로 복사 (작업 버퍼는 다음 창에서 재사용) */
  memcpy(r->cycles, s_cycles_work, sizeof(r->cycles));

  r->seq = s_result_seq++;
  s_result_new = true;
}

/* ------------------------------------------------------------------------- */
/* 블록 1개 처리 (메인 루프에서 호출)                                         */
/* ------------------------------------------------------------------------- */
void NILM_DSP_ProcessBlock(const NILM_Block *blk)
{
  static cplx_t vh[N_HARM + 1u];     /* 이번 블록의 전압 스펙트럼 */
  static cplx_t ih[N_HARM + 1u];     /* 이번 블록의 전류 스펙트럼 */

  /* 1) 스펙트럼 계산 + 안티앨리어싱 RC 크기 역보정
   *    (RC 보상은 실수 배율이라 위상은 건드리지 않는다 -> 이후의 PLL,
   *     위상 교정 측정에 영향 없음)                                         */
  dft_harmonics(blk->voltage, vh);
  dft_harmonics(blk->current, ih);
  for (uint32_t h = 1u; h <= N_HARM; h++)
  {
    vh[h].re *= s_rc_gain[h];  vh[h].im *= s_rc_gain[h];
    ih[h].re *= s_rc_gain[h];  ih[h].im *= s_rc_gain[h];
  }

  /* 1b) 고차 전압 고조파(17,19,...,31)를 60초 창으로 따로 누적한다.
   *     차수가 띄엄띄엄해 범위 루프가 안 맞으므로 빈마다 따로 돌린다.
   *     PLL 이 풀리면 위상이 흔들려 복소평균의 진폭이 깎이는데, 이는 위의
   *     1~15차 누적과 같은 성질이라 따로 게이트하지 않는다.                */
  for (uint32_t k = 0u; k < NILM_HARM_HI_N; k++)
  {
    cplx_t z = dft_bin(blk->voltage, NILM_HARM_HI_ORDER(k));
    s_vhh_acc[k].re += z.re * s_rc_gain_hi[k];
    s_vhh_acc[k].im += z.im * s_rc_gain_hi[k];
  }
  s_vhh_v1.re += vh[1].re;
  s_vhh_v1.im += vh[1].im;
  if (++s_vhh_blocks >= NILM_VH_HIGH_BLOCKS)
  {
    vh_high_publish();
  }

  /* 2) PLL 갱신 (전압 기본파 위상 사용) */
  pll_update(&vh[1]);

  /* 3) 위상 교정 측정이 진행 중이면 누적
   *    (교정이 아직 적용되지 않은 원시 위상을 써야 하므로 4)보다 먼저)      */
  cal_update(blk, &vh[1], &ih[1]);

  /* 4) 시간영역 제곱합 (블록 평균 = DC 오프셋 오차를 뺀 뒤) */
  float mv = 0.0f, mi = 0.0f;
  for (uint32_t n = 0u; n < N_PTS; n++) { mv += blk->voltage[n]; mi += blk->current[n]; }
  mv /= (float)N_PTS;
  mi /= (float)N_PTS;
  float v2 = 0.0f, i2 = 0.0f;
  for (uint32_t n = 0u; n < N_PTS; n++)
  {
    float dv = blk->voltage[n] - mv;
    float di = blk->current[n] - mi;
    v2 += dv * dv;
    i2 += di * di;
  }

  /* 이 주기의 전류 실효값. 레인지 판정과 주기별 레코드가 같은 값을 봐야
   * 하므로 여기서 한 번만 구한다.
   * (RC 기본파 감쇠를 되돌리는 이유는 publish_result 의 vrms 주석 참조)   */
  float irms_blk = sqrtf(i2 / (float)N_PTS) * s_rc_gain[1];

  /* 5) 레인지 라벨을 히스테리시스로 갱신하고, 그 레인지의 위상 교정을 이
   *    주기의 전류 스펙트럼에 적용한다.
   *
   *    ** 이 판정이 바꾸는 것은 라벨과 위상 교정 선택뿐이다 **
   *    샘플별로 어느 ADC를 쓸지는 nilm_acq.c 가 이미 정해서 blk 에 담아
   *    보냈고 여기서는 건드리지 않는다. 그래서 문턱을 어떻게 두든 클리핑이
   *    늘어날 수 없다 - 큰 전류 샘플은 언제나 ADC_high 로 잡힌다.
   *    (자세한 배경은 nilm_dsp.h 의 NILM_RANGE_UP_A 주석)
   *
   *    범위초과 샘플(두 경로 모두 포화)이 하나라도 있으면 문턱과 무관하게
   *    HIGH 로 본다. HIGH 경로마저 넘긴 주기에 LOW 교정을 적용할 이유가 없고,
   *    그런 주기는 irms 가 포화값으로 뭉개져 문턱 판정 자체를 믿을 수 없다. */
  if ((irms_blk >= NILM_RANGE_UP_A) || (blk->clip_high_count > 0u))
  {
    s_range_state = NILM_RANGE_HIGH;
  }
  else if (irms_blk <= NILM_RANGE_DOWN_A)
  {
    s_range_state = NILM_RANGE_LOW;
  }
  NILM_Range dom_blk = s_range_state;      /* 불감대 안이면 직전 값 유지 */
  s_range_cnt[dom_blk]++;
  const phase_cal_t *cal = &s_cal[dom_blk];
  if (cal->valid)
  {
    for (uint32_t h = 1u; h <= N_HARM; h++)
    {
      /* h차 빈을 -h x delay 만큼 역회전 + 극성 부호
       * (시간지연의 위상은 차수 h에 비례하므로 이렇게 확장한다)             */
      float a = -(float)h * cal->delay_rad;
      float c = cosf(a), s = sinf(a);
      float re = ih[h].re * c - ih[h].im * s;
      float im = ih[h].re * s + ih[h].im * c;
      ih[h].re = cal->sign * re;
      ih[h].im = cal->sign * im;
    }
  }

  /* 6) 주기별 레코드 작성 (평균 없이 그대로 보존되는 데이터) */
  {
    NILM_CycleData *cyc = &s_cycles_work[s_acc_blocks];
    float ang_v1 = atan2f(vh[1].im, vh[1].re);
    float p_blk  = 0.0f;

    cyc->ih_rms[0] = cyc->ih_deg[0] = 0.0f;
    for (uint32_t h = 1u; h <= N_HARM; h++)
    {
      /* |X|는 피크 진폭이므로 /sqrt(2) 해서 rms로 저장 */
      cyc->ih_rms[h] = sqrtf(ih[h].re * ih[h].re + ih[h].im * ih[h].im) * 0.70711f;
      /* 위상 기준 = h x (전압 기본파 위상): 창 시작 위치와 무관한 값 */
      cyc->ih_deg[h] = wrap_pi(atan2f(ih[h].im, ih[h].re) - (float)h * ang_v1)
                       * 180.0f / PI_F;
      /* 이 주기의 유효전력: P = sum Re{Vh x conj(Ih)}/2 */
      p_blk += 0.5f * (vh[h].re * ih[h].re + vh[h].im * ih[h].im);
    }
    cyc->irms       = irms_blk;          /* 5)의 레인지 판정과 같은 값 */
    cyc->p_w        = p_blk;
    cyc->phase_deg  = wrap_pi(ang_v1 - atan2f(ih[1].im, ih[1].re)) * 180.0f / PI_F;
    cyc->range      = (uint8_t)dom_blk;
    cyc->over_count = (uint8_t)((blk->clip_high_count > 255u) ? 255u
                                                              : blk->clip_high_count);

    /* 이 주기에 범위초과(ADC_high까지 클리핑) 샘플이 있으면 비트맵 표시 */
    if (blk->clip_high_count > 0u)
    {
      s_over_map_work |= (1uL << s_acc_blocks);
    }
  }

  /* 7) 창 평균용 복소 누적 (PLL 잠금 상태에서는 위상이 고정되어 있어
   *    복소수 그대로 더해도 되고, 잡음이 1/sqrt(블록수)로 줄어든다)         */
  for (uint32_t h = 1u; h <= N_HARM; h++)
  {
    s_vh_acc[h].re += vh[h].re;  s_vh_acc[h].im += vh[h].im;
    s_ih_acc[h].re += ih[h].re;  s_ih_acc[h].im += ih[h].im;
  }

  /* 7b) 보고용 전압 고조파는 창의 "마지막" VWIN 주기만 따로 누적한다.
   *     s_acc_blocks 는 아직 증가 전이므로 이 블록의 0-기준 인덱스와 같다:
   *     30주기 창에 VWIN=6 이면 인덱스 24..29 의 6개가 들어온다.           */
  if (s_acc_blocks >= (NILM_DSP_AVG_BLOCKS - NILM_DSP_VWIN_BLOCKS))
  {
    for (uint32_t h = 1u; h <= N_HARM; h++)
    {
      s_vhs_acc[h].re += vh[h].re;  s_vhs_acc[h].im += vh[h].im;
    }
    s_vhs_blocks++;
  }

  s_acc_v2    += v2;
  s_acc_i2    += i2;
  s_acc_over  += blk->clip_high_count;
  s_acc_vclip += blk->clip_volt_count;

  /* 8) 발행 창(30주기 = 0.5초)이 다 차면 결과 발행 후 누적기 리셋 */
  if (++s_acc_blocks >= NILM_DSP_AVG_BLOCKS)
  {
    publish_result();

    for (uint32_t h = 0u; h <= N_HARM; h++)
    {
      s_vh_acc[h].re  = s_vh_acc[h].im  = 0.0f;
      s_ih_acc[h].re  = s_ih_acc[h].im  = 0.0f;
      s_vhs_acc[h].re = s_vhs_acc[h].im = 0.0f;
    }
    s_acc_v2 = s_acc_i2 = 0.0f;
    s_acc_blocks = 0u;
    s_vhs_blocks = 0u;
    s_acc_over = s_acc_vclip = 0u;
    s_over_map_work = 0u;
    s_range_cnt[0] = s_range_cnt[1] = 0u;
  }
}

const NILM_Result *NILM_DSP_GetResult(void)
{
  if (!s_result_new)
  {
    return NULL;
  }
  s_result_new = false;     /* 한 번 읽으면 소진 */
  return &s_result;
}

/* ------------------------------------------------------------------------- */
/* 위상 교정 API                                                              */
/* ------------------------------------------------------------------------- */
void NILM_DSP_StartPhaseCal(void)
{
  s_cal_acc.re = s_cal_acc.im = 0.0f;
  s_cal_cnt   = 0u;
  s_cal_tries = 0u;
  s_cal_state = NILM_CAL_RUNNING;
}

NILM_CalState NILM_DSP_GetCalState(void)
{
  return s_cal_state;
}

float NILM_DSP_GetPhaseCalDeg(NILM_Range range)
{
  if (range > NILM_RANGE_HIGH) { return 0.0f; }
  return s_cal[range].valid ? s_cal[range].total_deg : 0.0f;
}

void NILM_DSP_SetPhaseCalDeg(NILM_Range range, float offset_deg)
{
  if (range > NILM_RANGE_HIGH) { return; }
  float off = offset_deg * PI_F / 180.0f;
  phase_cal_t *c = &s_cal[range];

  /* StartPhaseCal 완료 시와 동일한 규칙으로 극성/지연 분해 */
  c->total_deg = offset_deg;
  if (fabsf(off) > 0.5f * PI_F)
  {
    c->sign      = -1.0f;
    c->delay_rad = wrap_pi(off - PI_F);
  }
  else
  {
    c->sign      = 1.0f;
    c->delay_rad = off;
  }
  c->valid = true;
}
