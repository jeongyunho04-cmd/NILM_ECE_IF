/**
  ******************************************************************************
  * @file    nilm_dsp.h
  * @brief   NILM 신호처리 모듈 (공개 API)
  *
  *  nilm_acq가 만든 블록(계통 1주기 = 256샘플)을 받아서:
  *   - 소프트웨어 PLL: TIM3 ARR을 미세 조정해 샘플링 창을 계통 주기에
  *     동기시킨다 (코히어런트 샘플링 -> FFT 누설 없음, 주파수 측정 겸용)
  *   - 고조파 DFT: 전압/전류의 1~NILM_HARMONICS차 복소 스펙트럼
  *   - 전력 계산: P, Q1, S, PF, V-I 위상차, THD
  *   - 위상 교정: 순저항 부하에서 위상차가 0이 되도록 레인지별 오프셋
  *     측정/저장/적용
  ******************************************************************************
  */
#ifndef __NILM_DSP_H
#define __NILM_DSP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "nilm_acq.h"
#include <stdbool.h>

/* 보고할 최고 고조파 차수.
 * 15 x 60Hz = 900Hz: 안티앨리어싱 RC(1.59kHz)와 나이퀴스트(7.68kHz)
 * 안쪽에 충분히 들어온다. 늘리려면 RC 감쇠 보상 한계를 함께 고려할 것.     */
#define NILM_HARMONICS        15u

/* 결과 1개당 평균할 블록(주기) 수: 30주기 = 0.5초 -> 초당 2회 발행
 * (ESP-01S -> WiFi 전송 주기 2Hz에 맞춤)                                    */
#define NILM_DSP_AVG_BLOCKS   30u

/* --- 위상 교정 기본값 [도] ----------------------------------------------
 * NILM_DSP_Init()이 부팅 때 넣어 준다. USER 버튼 교정(StartPhaseCal)은
 * 플래시에 저장되지 않아 리셋하면 날아가므로, 한 번 실측한 값은 여기에
 * 적어 두는 편이 안전하다. 버튼 교정을 다시 하면 그 결과가 이 값을 덮는다.
 *
 * 0.0f 는 "아직 교정 안 함"으로 취급해 적용하지 않는다. 그래야 프레임의
 * cal_applied 플래그가 "교정된 레인지"만 정직하게 표시한다.
 *
 * ** 부호 주의 **: 여기 적는 값은 cal_update()가 저장하는 것과 같은
 * angle(I1) - angle(V1) 이다. 프레임/CSV의 phase_deg 는 그 반대 부호인
 * angle(V1) - angle(I1) 이므로, 측정한 phase_deg 를 그대로 옮기면 안 되고
 * 부호를 뒤집어야 한다. 잘못 넣으면 보정이 오차를 두 배로 키운다.
 *
 * HIGH: 2026-08-06 전기주전자(순저항 기준) 실측.
 *   irms 5.87A / P 1225W / 역률 0.991 / ih2:ih1 1.2% -> 순저항으로 확인.
 *   유효 7598주기의 phase_deg 복소평균 -2.219도,
 *   집중도 R=1.0000 (원형표준편차 0.11도).
 *   부호를 뒤집어 +2.22 를 넣는다.
 * LOW : 2026-08-06 납땜인두 2~3개 병렬(순저항 기준) 실측.
 *   0.25~1.5A 구간, 유효 4532주기의 크기가중 복소평균 -0.44도.
 *   ih2:ih1 0.8% / 전류THD 4.7% vs 전압THD 5.4% -> 순저항 확인.
 *
 *   주의: 인두 1개(0.3A)로 잰 앞선 측정은 같은 전류 구간에서도 +4.2도가
 *   나와 이 값과 4도 이상 어긋났다. 전환 구간을 걸러내도 재현되므로
 *   통계 잡음은 아니고, 그 사이에 부하 배선을 바꾼 것 말고는 설명이
 *   없다(CT 안의 전선 위치 등). 2개/3개 측정끼리는 -0.35 / -0.53 으로
 *   잘 맞으므로 그쪽을 채택했다. 배선을 다시 만지면 재교정할 것.
 *
 * 참고: LOW 가 HIGH 보다 지연이 클 것이라 예상했지만(증폭단 U3 하나 더)
 * 실측은 반대다(+0.44 vs +2.22). 이유는 확인하지 못했다.
 *
 * 다시 잴 때 확인할 것: 전류 THD가 전압 THD와 비슷할 것(순저항은 i=v/R
 * 이므로 둘이 같아야 한다), 역률 0.98 이상, ih2/ih1 3% 미만.
 * 적용 후 검증: 같은 순저항 부하에서 phase_deg 가 0 근처로 오고
 * cal_applied 가 1 로 찍히면 성공이다.                                   */
#define NILM_CAL_DEFAULT_LOW_DEG    (0.44f)
#define NILM_CAL_DEFAULT_HIGH_DEG   (2.22f)

/* 위상 교정 진행 상태 */
typedef enum
{
  NILM_CAL_IDLE = 0,      /* 교정 실행 전                                    */
  NILM_CAL_RUNNING,       /* 측정 중: 순저항 부하를 유지할 것                */
  NILM_CAL_DONE,          /* 완료: 측정 당시 활성 레인지에 오프셋 저장됨     */
  NILM_CAL_FAILED         /* 실패: PLL 미잠금/클리핑/레인지 혼재가 계속됨    */
} NILM_CalState;

/* 계통 1주기(1/60초)마다 하나씩 생성되는 주기별 데이터.
 * 평균 없이 그대로 보존되어 0.5초마다 30개 묶음으로 전송된다.
 * (과도 이벤트/기기 시그니처 분석용 - 평균하면 뭉개지는 정보)               */
typedef struct
{
  float    irms;                          /* 이 주기의 전류 실효값 [A]       */
  float    p_w;                           /* 이 주기의 유효전력 [W]          */
  float    phase_deg;                     /* 이 주기의 기본파 V-I 위상차 [도]*/
  float    ih_rms[NILM_HARMONICS + 1u];   /* 1..15차 전류 고조파 rms [A]     */
  float    ih_deg[NILM_HARMONICS + 1u];   /* 1..15차 전류 고조파 위상 [도]   */
  uint8_t  range;                         /* 이 주기의 지배 레인지           */
  uint8_t  over_count;                    /* 이 주기의 범위초과 샘플 수      */
} NILM_CycleData;

/* 발행 창(NILM_DSP_AVG_BLOCKS 주기 = 0.5초)마다 발행되는 최종 결과.
 * - 천천히 변하는 값(주파수, 전압 쪽, 종합 전력량)은 창 평균으로,
 * - 전류 고조파는 cycles[]에 주기별 데이터 30개를 평균 없이 그대로 담는다.
 * 이 구조체가 곧 외부로 전송할 데이터 묶음이다.                             */
typedef struct
{
  /* --- 타임베이스 / PLL --- */
  float    freq_hz;                       /* 측정된 계통 주파수 [Hz]         */
  bool     pll_locked;                    /* true면 창이 계통에 동기된 상태  */

  /* --- 종합 전력량 (평균 창 기준) --- */
  float    vrms;                          /* [V]  시간영역 실효값, DC 제거   */
  float    irms;                          /* [A]                             */
  float    p_w;                           /* [W]  유효전력 (1~H차 합)        */
  float    q1_var;                        /* [var] 기본파 무효전력           */
  float    s_va;                          /* [VA] 피상전력 = vrms x irms     */
  float    pf;                            /* 역률 = p_w / s_va (부호 있음)   */
  float    phase_deg;                     /* 기본파 위상차 angle(V)-angle(I)
                                             [도], >0 = 전류 지상(유도성)    */
  float    thd_v;                         /* 전압 THD (비율, %아님)          */
  float    thd_i;                         /* 전류 THD                        */

  /* --- 고조파 데이터: 인덱스 h = 1..NILM_HARMONICS ([0]은 미사용=0) --- */
  float    vh_rms[NILM_HARMONICS + 1u];   /* h차 전압 고조파 실효값 [V]      */
  float    ih_rms[NILM_HARMONICS + 1u];   /* h차 전류 고조파 실효값 [A]      */
  float    ih_deg[NILM_HARMONICS + 1u];   /* h차 전류 위상 [도], 기준은
                                             h x (전압 기본파 위상)이라서
                                             창 위치와 무관 -> NILM 부하
                                             시그니처로 바로 사용 가능       */

  /* --- 품질 플래그 --- */
  uint8_t  range;                         /* 창에서 지배적인 전류 레인지     */
  bool     phase_cal_applied;             /* 그 레인지의 교정값 적용 여부    */
  uint16_t over_range_count;              /* 두 경로 다 클리핑된 샘플 수     */
  uint16_t clip_volt_count;               /* 전압 클리핑 샘플 수             */
  uint32_t over_cycle_map;                /* 비트 i=1이면 cycles[i]에
                                             ADC_high까지 클리핑된(범위초과)
                                             샘플이 있음 (30주기 -> 30비트)  */
  uint32_t seq;                           /* 결과 순번                       */

  /* --- 주기별 데이터 (평균 없음): [0]이 창에서 가장 오래된 주기 --- */
  NILM_CycleData cycles[NILM_DSP_AVG_BLOCKS];
} NILM_Result;

/* 사인 테이블 등 내부 테이블 생성. NILM_Start() 전에 1회 호출.              */
void NILM_DSP_Init(void);

/* NILM_GetBlock()으로 받은 블록을 전부 여기에 넣는다 (메인 루프 컨텍스트).
 * 내부에서 DFT -> PLL 갱신 -> (교정 중이면) 위상 누적 -> 평균 누적을 수행.  */
void NILM_DSP_ProcessBlock(const NILM_Block *blk);

/* 새로 완성된 평균 결과를 반환. 없으면 NULL. (한 번 읽으면 소진됨)          */
const NILM_Result *NILM_DSP_GetResult(void);

/* --- 위상 교정 -----------------------------------------------------------
 * 사용법: 순저항 부하(백열등, 히터 등)를 연결하고 PLL 잠금을 기다린 뒤
 * StartPhaseCal() 호출. 약 2초간 V-I 기본파 위상을 평균해서 "측정 중
 * 활성이던 레인지"의 오프셋으로 저장한다.
 * 작은 부하로 1회(LOW 레인지), 큰 부하로 1회(HIGH 레인지) 실행하면 된다.   */
void          NILM_DSP_StartPhaseCal(void);
NILM_CalState NILM_DSP_GetCalState(void);

/* 교정값 직접 접근: 플래시에 저장해 두었다가 부팅 시 복원하는 용도.
 * range: NILM_RANGE_LOW 또는 NILM_RANGE_HIGH. Set 하면 해당 레인지 유효화.  */
float NILM_DSP_GetPhaseCalDeg(NILM_Range range);
void  NILM_DSP_SetPhaseCalDeg(NILM_Range range, float offset_deg);

#ifdef __cplusplus
}
#endif

#endif /* __NILM_DSP_H */
