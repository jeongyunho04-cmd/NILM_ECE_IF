/**
  ******************************************************************************
  * @file    nilm_raw.h
  * @brief   요청 시 원시 ADC 파형 40주기를 유선(ST-Link VCP)으로 내보내는 모듈
  *
  *  경로:  STM32 USART2 (PA2 TX / PA3 RX, 8N1)
  *          <-> NUCLEO-H533RE 보드 위의 ST-LINK/V3EC
  *          <-> USB 가상 COM 포트
  *          <-> 노트북 (NILM_AI/raw_receiver.py)
  *
  *  USART1(ESP-01S/WiFi)과 완전히 별개의 포트다. 원시 파형을 뽑는 동안에도
  *  2Hz 요약 프레임은 평소대로 WiFi 로 계속 나간다.
  *
  *  [왜 상시 스트리밍이 아니라 요청 버스트인가]
  *  원시 파형은 1주기당 2048바이트(256샘플 x 4채널 x 2바이트)다. 상시로
  *  흘리면 123kB/s 라 VCP 를 늘 포화시키고 얻는 것도 없다. 그래서 요청이
  *  올 때만 40주기(0.67초)를 뽑는다.
  *
  *  [왜 40주기를 다 담아두지 않는가 - 링 버퍼]
  *  40주기를 통째로 RAM 에 담으면 82,520바이트가 필요하다. H533 의 남은
  *  SRAM 이 112.9kB 뿐이라 한 기능이 여유의 73%를 가져가는 셈이다.
  *
  *  그럴 필요가 없다. 2Mbaud 에서 프레임 하나(2063B) 전송이 10.3ms 인데
  *  계통 주기는 16.67ms 다. 즉 매 주기 6.4ms 씩 앞서므로, 캡처하면서 그때
  *  그때 내보내면 따라잡힌다. 작은 링 하나면 충분하고 RAM 은 8 x 2063 =
  *  16,504바이트로 64kB 를 아낀다.
  *
  *  링이 있는 이유는 호스트(USB/OS 스케줄링)가 잠깐 멎을 때를 위해서다.
  *  8칸이면 8 x 16.67 = 133ms 짜리 정지까지 삼키고, 정지가 풀리면 주기당
  *  6.4ms 씩 앞서며 저절로 비워진다. 그보다 긴 정지에서는 그 주기를 담지
  *  못하고 버리는데, 조용히 사라지지 않는다 - 프레임의 idx 가 건너뛰므로
  *  수신기가 "몇 번째 주기가 빠졌다"를 정확히 짚어 준다.
  *
  *  ** 그래서 NILM_RAW_BAUD 를 낮추면 안 된다 ** 1.24Mbaud 아래로 내리면
  *  전송이 생산을 못 따라가 링이 매번 차고 절반 넘게 빠진다. 느린 포트를
  *  써야 한다면 링 방식을 버리고 40주기를 통째로 담는 쪽으로 바꿔야 한다.
  *
  *  [명령] 호스트 -> 보드, 한 글자면 된다 (개행 불필요, 터미널로도 가능)
  *    'R' 또는 'r'  캡처 시작. 40주기를 담은 뒤 자동으로 전송한다
  *    'S' 또는 's'  진행 중인 캡처/전송을 중단
  *    '?'           현재 상태를 사람이 읽는 한 줄로 출력
  *
  *  [프레임] 보드 -> 호스트. 주기 1개 = 프레임 1개, 총 40개. 전부 리틀엔디언.
  *
  *    [A5 5B] [ver=02] [len=2064]   페이로드 2064B   [CRC16]
  *    └─ 헤더 5B ────────────────┘                   2B      = 2071B
  *
  *    [0]      0xA5            매직 1
  *    [1]      0x5B            매직 2 (WiFi 프레임의 0x5A 와 다르다 - 두 스트림이
  *                             섞여도 서로를 오인하지 않는다)
  *    [2]      ver             프로토콜 버전 (2)
  *    [3..4]   len             페이로드 길이 u16 = 2064
  *    [5..8]   seq   u32       그 주기의 블록 순번. 40개가 연속이어야 정상
  *    [9..10]  arr   u16       캡처 시점의 TIM3 ARR.
  *                             샘플링 주파수 fs = SystemCoreClock / (arr+1)
  *                             계통 주파수 = fs / 256. PLL 이 잠겨 있으면
  *                             이 값으로 시간축을 정확히 복원할 수 있다
  *    [11]     idx   u8        버스트 안 인덱스 (0..n-1)
  *    [12]     n     u8        버스트 총 주기 수 (NILM_RAW_CYCLES = 40)
  *    [13..14] off_high i16    아래 세 값은 그 순간 펌웨어가 쓰고 있던
  *    [15..16] off_low  i16    채널별 추적 DC 오프셋이다. 8192 기준 편차를
  *    [17..18] off_volt i16    1/16 카운트 단위로 담는다(16으로 나누면 카운트).
  *                             ** 샘플에는 반영돼 있지 않다 ** - 샘플은 순수
  *                             ADC 원본이고, 이 값이 있어야 수신측에서
  *                             펌웨어의 변환과 레인지 판정을 한 카운트까지
  *                             똑같이 재현해 비교할 수 있다. 원시 파형을
  *                             뽑는 목적이 대개 그 검증이라 같이 싣는다.
  *    [19]     flags u8        bit0 = 이 프레임 직전에 빠진 주기가 있다
  *                             (링이 꽉 찼던 경우. idx 건너뜀으로도 보인다)
  *    [20]     rsv   u8        0
  *    [21..]   samples         256샘플 x 8바이트, 아래 배치 그대로
  *    [끝2B]   CRC16-CCITT     다항식 0x1021, init 0xFFFF,
  *                             ver 바이트부터 페이로드 끝까지, LE 로 저장
  *                             (WiFi 프레임과 같은 규칙)
  *
  *  [샘플 배치] 샘플 1개 = 8바이트, u16 4개. ADC 듀얼 동시 모드가 CDR 에
  *  실어 보낸 워드를 그대로 옮긴 것이라 가공이 전혀 없다:
  *
  *    off 0  low    ADC_low  (고이득 x51.7 경로, 랭크1)
  *    off 2  v      ADC_V             (low 와 같은 순간에 변환됨)
  *    off 4  high   ADC_high (저이득 x3.5 경로, 랭크2)
  *    off 6  bias   1.65V 바이어스 탭 (high 와 같은 순간에 변환됨)
  *
  *  ** ver 2 (2026-09-05) 부터 단일 종단(single-ended) 이다 ** ver 1 과는
  *  배치도 눈금도 다르다. 전부 14비트 오프셋 바이너리(0..16383)이고,
  *  이제 코드가 곧 그 핀의 절대 전압이다: 8192 = 1.65V, 1카운트 =
  *  VREF/16384 = 201.4uV (ver 1 의 402.8uV 에서 절반).
  *
  *  물리량 환산은 nilm_acq.c 와 같다. 바이어스를 빼는 것과 high 의 부호를
  *  뒤집는 것이 핵심이다(high 만 신호가 INN 핀에 물려 있던 보드라, 예전
  *  부호 규약을 유지하려면 뒤집어야 한다. nilm_acq.c 머리 주석 참조).
  *  (LOW 감도 0.702581 = 명목 0.698529 x 실측 트림 1.0058. 2026-09-05 부터.
  *   그 전 데이터는 0.698529 로 읽을 것 - nilm_acq.c 의 NILM_LOW_TRIM 주석)
  *  ** bias 는 그 주기 256샘플의 평균을 쓴다 ** 샘플별로 빼면 바이어스
  *  채널의 읽기 잡음이 그대로 실린다(nilm_acq.c 의 bias_sum 주석에 실측):
  *    bias_avg   = mean(bias[0..255])
  *    전류(LOW)  =  ((low  - bias_avg) - off_low ) * 201.4u / 0.702581 [A]
  *    전류(HIGH) = -((high - bias_avg) + off_high) * 201.4u / 0.047500 [A]
  *    전압       =  ((v    - bias_avg) - off_volt) * 201.4u * 309.34   [V]
  *  (off_* 는 아래 헤더의 1/16 카운트 값을 카운트로 되돌린 것. 부호 규약이
  *   헷갈리면 nilm_acq.c 의 c_low/c_high/c_volt 계산을 그대로 옮길 것)
  *
  *  레인지 판정은 바이어스를 빼기 전의 raw 코드로 한다:
  *    clip = |raw - 8192| >= 7695   (op-amp 레일 +/-1.55V)
  *  HIGH 샘플의 전압은 랭크2 시각으로 보간해야 펌웨어와 같아진다:
  *    v_b = v[i] + 0.14549 * (v[i+1] - v[i])   (마지막 샘플은 직전 기울기로 외삽)
  *
  *  펌웨어가 쓰는 추적 DC 오프셋은 샘플에 반영돼 있지 않다 - 원시값 그대로다.
  *  덕분에 수신측에서 레인지 선택이든 오프셋 보정이든 바이어스 감산 방식이든
  *  (샘플별로 뺄지, 블록 평균만 뺄지) 다시 해 볼 수 있다.
  ******************************************************************************
  */
#ifndef __NILM_RAW_H
#define __NILM_RAW_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ==== 사용자 설정 ========================================================= */

/* 한 번 요청에 뽑을 주기 수. 40주기 = 0.667초.
 * 링 방식이라 이 값을 키워도 RAM 은 늘지 않는다 (전송 시간만 늘어난다).    */
#define NILM_RAW_CYCLES      40u

/* 링 칸 수. 이만큼의 호스트 정지를 삼킨다 (8칸 = 133ms).
 * RAM = NILM_RAW_RING x 2063 바이트 = 16,504.                             */
#define NILM_RAW_RING        8u

/* USART2 보레이트.
 *
 * 2,000,000 이 하한이 아니라 설계 전제다 - 위 "링 버퍼" 설명 참조.
 * 필요 대역이 123.8kB/s = 1.24Mbaud 이므로 2Mbaud 면 62% 듀티로 여유가
 * 있고, ST-LINK/V3EC 의 VCP 는 이보다 훨씬 높은 속도까지 받는다.
 * 바꾸면 raw_receiver.py 의 --baud 도 같이 바꿀 것.                        */
#define NILM_RAW_BAUD        2000000u

/* 프로토콜 버전. 프레임 배치를 바꾸면 올리고 수신 스크립트도 같이 바꿀 것. */
#define NILM_RAW_PROTO_VER   2u

/* ==== 프레임 크기 (수신측과 맞춰야 하는 상수) ============================= */

#define NILM_RAW_SAMPLES     256u                  /* 주기당 샘플 수         */
#define NILM_RAW_BYTES_PER_SAMPLE  8u              /* u16 4개                */
#define NILM_RAW_SAMPLE_BYTES  (NILM_RAW_SAMPLES * NILM_RAW_BYTES_PER_SAMPLE)
                                                   /* = 2048                 */
#define NILM_RAW_META        16u                   /* seq..rsv               */
#define NILM_RAW_HDR         (5u + NILM_RAW_META)  /* 샘플 시작 오프셋 = 21  */
#define NILM_RAW_PAYLOAD     (NILM_RAW_META + NILM_RAW_SAMPLE_BYTES) /* 2064 */
#define NILM_RAW_FRAME_SIZE  (5u + NILM_RAW_PAYLOAD + 2u)            /* 2071 */

/* 위 표가 실제 값과 어긋나면 여기서 빌드가 멈춘다 (수신측과 조용히
 * 어긋난 채로 나가는 것을 막는다. nilm_link.h 와 같은 장치).              */
_Static_assert(NILM_RAW_HDR        ==   21, "samples must start at offset 21");
_Static_assert(NILM_RAW_PAYLOAD    == 2064, "payload must be 2064 bytes");
_Static_assert(NILM_RAW_FRAME_SIZE == 2071, "frame must be 2071 bytes");

/* ==== API ================================================================= */

/* USART2 + GPIO + TX용 GPDMA + RX 인터럽트를 세우고 명령 수신을 시작한다.
 * 즉시 반환. main() 의 다른 MX_..._Init() 뒤에 1회 호출할 것.
 * CubeMX 는 USART2 를 모른다(.ioc 에 핀만 잡혀 있고 페리페럴은 없다).
 * 그래서 이 모듈이 클럭/GPIO/DMA/NVIC 를 직접 세운다 - CubeMX 로 코드를
 * 재생성해도 이 파일은 건드려지지 않는다.                                  */
HAL_StatusTypeDef NILM_Raw_Init(void);

/* USART2 수신 인터럽트 처리. USART2_IRQHandler 는 이 모듈이 직접 정의하므로
 * stm32h5xx_it.c 를 고칠 필요가 없다(CubeMX 가 USART2 핸들러를 만들지 않아
 * 벡터가 비어 있다). 이 함수를 따로 부를 일은 없다.                        */

/* 명령을 처리하고 버스트 전송을 한 프레임씩 진행시킨다.
 * 메인 루프에서 매 회 호출할 것. 한 번에 수십 us 를 넘지 않는다.           */
void NILM_Raw_Poll(void);

/* ADC ISR 이 완성된 반버퍼를 넘겨준다 (nilm_acq.c 에서 호출).
 *   src : DMA 반버퍼 시작 주소 (워드 512개 = 주기 1개)
 *   seq : 그 블록의 순번
 * 캡처 중이 아니면 즉시 반환하므로 평소 부담이 사실상 없다.               */
void NILM_Raw_OnBlock(const uint32_t *src, uint32_t seq);

/* 지금 캡처 중이거나 전송 중인가 (진단용) */
bool NILM_Raw_IsBusy(void);

/* 여태 완료한 버스트 수 (진단용) */
uint32_t NILM_Raw_GetBurstCount(void);

#ifdef __cplusplus
}
#endif

#endif /* __NILM_RAW_H */
