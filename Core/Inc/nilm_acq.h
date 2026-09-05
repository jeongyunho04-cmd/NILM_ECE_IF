/**
  ******************************************************************************
  * @file    nilm_acq.h
  * @brief   NILM 아날로그 프론트엔드 수집 모듈 (공개 API)
  *
  *  하는 일:
  *   - TIM3 트리거로 ADC1+ADC2 듀얼 동시 샘플링 (GPDMA 순환 전송)
  *   - 1.65V 바이어스 노드를 4번째 채널로 같이 읽어 소프트웨어로 감산
  *   - ADC 원시값 -> 실제 전압[V] / 전류[A] 보정
  *   - 클리핑 감지 + 전류 2단 레인지(ADC_low/ADC_high) 자동 선택
  *   - 60Hz 한 주기(256샘플) 단위의 블록으로 묶어 메인 루프에 전달
  ******************************************************************************
  */
#ifndef __NILM_ACQ_H
#define __NILM_ACQ_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 샘플링 주파수: TIM3 = 240MHz / 15625 = 15,360Hz = 60Hz x 256
 * 즉 계통 한 주기당 정확히 256샘플이 나오도록 설계된 값.
 * (실제로는 nilm_dsp의 PLL이 계통 주파수를 따라가며 ARR을 미세 조정한다) */
#define NILM_FS_HZ           15360.0f
#define NILM_BLOCK_SAMPLES   256u     /* 블록 1개 = 계통 1주기 분량 */

/* 각 샘플의 전류값이 어느 경로에서 왔는지 표시 */
typedef enum
{
  NILM_RANGE_LOW  = 0u,   /* ADC_low  사용: 고이득 경로 (작은 전류, 고분해능) */
  NILM_RANGE_HIGH = 1u,   /* ADC_high 사용: 저이득 경로 (큰 전류)             */
  NILM_RANGE_OVER = 2u    /* 두 경로 모두 클리핑: 측정 범위 초과(포화값 저장) */
} NILM_Range;

/* 계통 1주기 분량의 보정 완료 데이터.
 * ISR(DMA 완료 콜백)이 채우고, 메인 루프가 NILM_GetBlock()으로 가져간다. */
typedef struct
{
  float    voltage[NILM_BLOCK_SAMPLES]; /* 계통 전압 [V] (부호 있음)          */
  float    current[NILM_BLOCK_SAMPLES]; /* 1차측(부하) 전류 [A] (부호 있음)   */
  uint8_t  range[NILM_BLOCK_SAMPLES];   /* 샘플별 사용 경로 (NILM_Range 값)   */
  uint16_t clip_low_count;              /* ADC_low  가 클리핑된 샘플 수       */
  uint16_t clip_high_count;             /* ADC_high 까지 클리핑된 샘플 수     */
  uint16_t clip_volt_count;             /* ADC_V(전압)가 클리핑된 샘플 수     */
  uint32_t seq;                         /* 블록 순번 (누락 확인용)            */
} NILM_Block;

/* ADC 캘리브레이션 -> 듀얼 DMA 모드 설정 -> ADC+DMA 시작 -> TIM3 시작.
 * 모든 MX_..._Init() 이후에 호출할 것. */
HAL_StatusTypeDef NILM_Start(void);

/* 가장 최근에 완성된 블록을 반환. 새 블록이 없으면 NULL.
 * 반환된 버퍼는 "다음다음" 블록이 완성될 때까지 유효하다(더블 버퍼). */
const NILM_Block *NILM_GetBlock(void);

/* 메인 루프가 못 따라가서 버려진 블록의 누적 개수 (0이어야 정상) */
uint32_t NILM_GetOverrunCount(void);

/* ADC_low 경로의 추적 DC 오프셋을 "8192 기준 편차 x 16" 으로 반환 (진단용).
 *
 * LOW 경로는 x14.7 증폭단이라 채널 DC 오프셋이 수백 카운트씩 나오고, 그
 * 값이 LOW/HIGH 전환점의 계단(= 짝수 고조파)을 좌우한다. 그런데 펌웨어
 * 안에서만 보이면 실측으로 확인할 방법이 없어서, 프레임의 예비 2바이트에
 * 실어 CSV 까지 내보낸다.
 *
 * 1/16 카운트 단위인 이유: 1카운트(=201.4uV, LOW 로 288uA)로는 느린 드리프트가
 * 계단으로만 보인다. x16 이면 분해능 12.6uV, 표현 범위 +/-2048 카운트로
 * OFFSET_MAX_DEV(1536) 를 덮는다.
 * 수신기에서 16으로 나누면 카운트 단위가 된다.                             */
int16_t NILM_GetOffsetLowQ4(void);

/* 나머지 두 채널의 추적 오프셋도 같은 단위(8192 기준 편차 x 16)로.
 * 원시 파형 프레임(nilm_raw.c)이 세 값을 함께 실어 보내, 수신측이 펌웨어의
 * 변환과 레인지 판정을 그대로 재현해 대조할 수 있게 한다.                  */
int16_t NILM_GetOffsetHighQ4(void);
int16_t NILM_GetOffsetVoltQ4(void);

#ifdef __cplusplus
}
#endif

#endif /* __NILM_ACQ_H */
