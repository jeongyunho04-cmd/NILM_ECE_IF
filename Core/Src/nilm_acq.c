/**
  ******************************************************************************
  * @file    nilm_acq.c
  * @brief   NILM 아날로그 프론트엔드 수집 + 보정 + 레인지 선택
  *
  *  신호 체인 (LTspice CTandVolt.asc 기준):
  *
  *  전류: SCT-013-100 (2000:1 CT) -> 부담저항 R8=27R
  *        -> U1 비반전 x(1 + 6.8k/2.7k) = x3.5185   -> ADC_high (PA0)
  *        -> U3 반전   x(-75k/5.1k)     = x-14.706  -> ADC_low  (PA6)
  *        (ADC_low는 ADC_high를 한 번 더 증폭한 신호이므로 작은 전류에서
  *         분해능이 14.7배 좋고, 대신 약 +/-2.2A 피크에서 먼저 클리핑된다)
  *
  *  전압: ZMPT-101B -> 부담저항 R12=220R
  *        -> U4 비반전 x(1 + 27k/2.2k) = x13.273    -> ADC_V    (PC4)
  *
  *  모든 신호는 버퍼된 1.65V 중간 레일 위에 실려 있다. 이 레일은 입력단마다
  *  따로 RC로 걸러져 각 op-amp 기준점과 ADC 핀(PA1/PA7/PC5)으로 간다.
  *
  *  ==========================================================================
  *  2026-09-05: 차동 -> 단일 종단(single-ended) + 소프트웨어 바이어스 감산
  *  ==========================================================================
  *
  *  [왜 바꿨나]
  *  차동 모드에서는 1.65V 레일이 ADC의 INN 핀에 물려 매 변환마다 샘플링
  *  커패시터에 얻어맞는다(트리거 1회당 PA1/PA7/PC5 합쳐 4번). 그 킥백은
  *  직전 변환이 홀드하고 있던 전압만큼의 전하를 RC 탭에서 뽑아가므로
  *  "신호에 따라 크기가 달라지는" 교란이고, 탭마다 직렬 R이 있어 회복이
  *  느리다. 즉 INN이 신호를 따라 흔들리고 그게 그대로 차동값에 들어간다.
  *  단일 종단으로 바꾸면 두 전류 채널은 INN을 아예 안 쓰고(내부 VSSA 기준),
  *  1.65V 탭은 새로 추가한 바이어스 랭크가 트리거당 한 번만 건드린다.
  *
  *  [덤으로 얻는 1비트]
  *  HAL 매크로 __LL_ADC_CALC_DIFF_DATA_TO_VOLTAGE 가 말해 주듯 이 계열의
  *  차동 풀스케일은 +/-VREF(+/-3.3V)다. 그런데 이 회로는 INN이 1.65V 고정
  *  이라 차동값이 +/-1.65V 밖으로 못 나가고, 결국 코드 범위의 절반만 썼다.
  *  단일 종단은 0~3.3V를 다 쓰므로 같은 스윙에 카운트가 정확히 2배다.
  *    1 LSB : 402.8uV -> 201.4uV  (VREF/8192 -> VREF/16384)
  *  물리 보정 상수(SENS_*, VOLT_SCALE)는 LSB가 절반이 되고 카운트가 2배가
  *  되어 정확히 상쇄되므로 그대로 유효하다. 기존 데이터셋 눈금도 유지된다.
  *
  *  [!! ADC_high 는 부호를 뒤집어야 한다 !!]
  *  이 보드는 HIGH만 신호가 INN 쪽(PA0)에 물려 있다. 그래서 차동 시절엔
  *    HIGH = INP(PA1=bias) - INN(PA0=신호) = -3.52*v
  *    LOW  = INP(PA6=신호) - INN(PA7=bias) = -51.75*v   (U3가 반전이라)
  *  처럼 U3의 반전과 배선이 상쇄되어 두 경로의 부호가 우연히 맞았다.
  *  단일 종단은 노드 전압을 그대로 읽으므로 HIGH만 +3.52*v로 뒤집힌다.
  *  아래 c_high 계산에서 빼는 순서를 반대로 해 예전 부호 규약을 유지한다.
  *  안 하면 레인지가 섞인 주기의 반쪽이 뒤집혀 짝수 고조파가 폭발한다.
  *
  *  [바이어스 감산이 지우는 것과 못 지우는 것]
  *  각 노드 전압은 (bias + 이득*신호)이고 bias 항의 이득은 정확히 1이다
  *  (U1/U3/U4 모두 되먹임 하단이 바이어스 기준). 그래서 바이어스 코드를
  *  빼면 차동으로 재던 양이 그대로 복원된다. 단 샘플별이 아니라 주기
  *  평균으로 뺀다 - 이유는 NILM_ProcessHalf() 의 bias_sum 주석에 실측과
  *  함께 적어 두었다.
  *  다만 1.65V 레일은 입력단마다 RC가 따로 달려 있다:
  *   - 지울 수 있는 것: 레일(소스) 자체가 흔들리는 성분. 모든 탭이 같은
  *     RC로 같게 필터링하므로 어느 탭 하나를 재도 공통분이 잡힌다.
  *   - 못 지우는 것: 탭마다 따로 생기는 성분(각 R의 열잡음, 그 탭에만
  *     들어온 킥백). 특히 U3 기준탭의 잡음은 V_low = 15.706*bias_U3 -
  *     14.706*V_high 라 15.7배로 증폭된다. C=100nF이면 kT/C = 6.4uVrms
  *     -> LOW 노드에서 100uV(약 0.5카운트, 전류로 0.14mA). 바이어스를
  *     어떻게 재도 이건 안 없어진다. C를 키우는 것 말고 방법이 없다.
  *
  *  ADC 값 해석:
  *   12비트 + 16배 오버샘플링(>>2) => 14비트 오프셋 바이너리(0..16383).
  *   raw 코드는 곧 그 핀의 절대 전압이다: 8192 = 1.65V, 1카운트 = 201.4uV.
  *   덕분에 클리핑 판정(op-amp 레일 = 절대 전압)이 바이어스가 실제로
  *   1.65V인지와 무관하게 정확해졌다. 차동 시절엔 그 가정이 암묵적이었다.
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
#define NILM_ADC_MID         8192       /* 14비트에서 1.65V(=바이어스) 코드   */
#define NILM_ADC_LSB         (NILM_VREF / 16384.0f)  /* 1카운트 = 201.4uV     */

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
 * 2026-09-05: LOW 를 HIGH 에 맞춰 트림하기로 했다 (NILM_LOW_TRIM).
 *
 * [왜 이제 와서 바꾸나]
 * 오래도록 명목값을 유지한 이유는 데이터셋 눈금의 연속성이었다. 그 연속성이
 * 이미 깨진 이상 유지할 이유가 없어졌고, 남는 것은 두 레인지가 서로 0.55%
 * 어긋난 채로 있다는 사실뿐이다. 한 기기가 레인지 경계를 오가며 측정되면
 * 그 0.55%가 진폭에 그대로 실린다.
 *
 * ** 짝수 고조파 때문이 아니다 ** 트림 전후를 같은 캡처로 재봤다:
 *     전환 계단     +15.79 / +14.21 mA  ->  +3.02 / +1.44 mA   (5배 감소)
 *     짝수 고조파     0.216 /  0.186 %  ->   0.217 /  0.184 %  (변화 없음)
 * 이 수준에서 짝수 고조파는 계단이 아니라 다른 것에 지배된다 - 전환이 아예
 * 없는 HIGH 전용 재구성도 0.147 / 0.152% 다. 트림의 근거는 "두 레인지의
 * 눈금이 같아진다" 하나뿐이고, 짝수 고조파 개선을 기대하면 안 된다.
 *
 * [왜 저항 실측값(+0.92%)이 아니라 +0.578% 인가]
 * 저항 실측은 R5/R4 두 번의 DMM 측정을 거치는데, 우리가 실제로 필요한 것은
 * 그 둘의 비 하나뿐이다. 그 비는 원시 캡처에서 직접 잴 수 있다 - 같은
 * 순간의 같은 전류를 두 경로가 각각 재고 있으니까.
 *
 *   2026-09-05 핫플레이트 40주기 x 2회, 두 경로 모두 유효한 17,470샘플.
 *   두 채널은 랭크가 달라 9.47us 어긋나므로 HIGH 를 랭크1 시각으로 되돌린
 *   뒤 회귀했다(안 하면 di/dt 가 섞여 13.2mA 가 더 얹힌다):
 *       i_low = a * i_high + b
 *       전체        a = 1.00561    |i|>1.0A  a = 1.00573
 *       |i|>1.5A    a = 1.00580    원점통과  a = 1.00578
 *       두 캡처가 서로 0.02% 안에서 일치.
 *   전환점은 2.2A 근처이므로 고전류 구간이 수렴한 1.0058 을 쓴다.
 *
 * 저항 실측이 예측한 +0.923% 와는 0.34% 어긋난다. 그 차이는 전부 R4(5.04k)
 * 한 값에 있고(비가 R5/R4 뿐이므로), 수 kohm 대에서 리드 저항까지 포함한
 * 핸드헬드 DMM 오차로 충분히 설명된다. 반면 위 회귀는 같은 ADC, 같은 신호,
 * 17,470샘플이다. 저항값 쪽을 믿고 +0.92% 를 넣으면 0.34% 과보정이 되어
 * 계단이 반대 방향으로 남는다.
 *
 * [기존 데이터를 맞추려면]
 * 이 트림 이전에 수집한 데이터의 "순수 LOW 구간" 전류/전력에 0.99423 을
 * 곱하면 새 눈금이 된다. HIGH 구간과 전압은 건드리지 말 것 - 안 바뀌었다.
 *
 * [남는 것]
 * 회귀의 절편 b 는 +1.7 ~ +3.8mA 로 캡처마다 다르다. 이건 상수가 아니라
 * 두 채널의 추적 오프셋(s_offset_*)이 클리핑 중 동결된 상태 차이라, 여기
 * 상수로 넣을 대상이 아니다. 트림 후 전환 계단은 이 b 만 남는다(약 3mA).
 *
 * 단일 종단 전환 자체는 이 값들을 건드리지 않았다 - LSB가 절반, 카운트가
 * 2배라 물리량이 그대로다. 그게 전환이 제대로 됐는지 보는 검산이었다:
 * 같은 부하의 Irms/Vrms 가 전환 전후로 같아야 한다.                        */
#define NILM_CT_RATIO        2000.0f    /* SCT-013-100: 100A -> 50mA          */
#define NILM_R_BURDEN        27.0f      /* 부담저항 R8 [ohm] (명목)           */
#define NILM_GAIN_HIGH       (1.0f + 6800.0f / 2700.0f)   /* U1 이득: 3.5185  */
#define NILM_GAIN_LOW_EXTRA  (75000.0f / 5100.0f)         /* U3 이득: 14.706
                                                             (반전 증폭기)    */

/* 1차측 전류 1A당 ADC에 나타나는 전압 [V/A] */
#define NILM_SENS_HIGH       (NILM_R_BURDEN * NILM_GAIN_HIGH / NILM_CT_RATIO)
                             /* = 0.0475 V/A -> 측정 한계 약 +/-34.7A 피크    */
/* LOW 경로만 실측으로 트림한다. HIGH 는 저항 오차가 0.002% 로 상쇄되므로
 * 절대 기준으로 두고, LOW 를 거기에 맞춘다 (근거는 위 주석).              */
#define NILM_LOW_TRIM        1.00580f
#define NILM_SENS_LOW        (NILM_SENS_HIGH * NILM_GAIN_LOW_EXTRA * NILM_LOW_TRIM)
                             /* = 0.7026 V/A -> 약 +/-2.2A 피크에서 클리핑    */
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
 * 실측 트리밍(2026-09-05): 무부하에서 기준 계측기 215V, 보드 214V.
 *   307.9 x 215 / 214 = 309.34
 * 공교롭게도 위 이론값 309.2 와 0.05% 안에서 만난다(예전 307.9 는 0.4%
 * 벗어나 있었다). 유도식과 실측이 따로 걸어와 같은 자리에서 만난 셈이라,
 * 이 0.47% 가 읽기 오차가 아니라는 방증이다.
 *
 * 다만 기준기의 한계는 알고 있을 것: 핸드헬드 DMM 의 AC 전압 정확도는 보통
 * +/-(0.5% + 몇 digit) 이라 215V 에서 +/-1V 다. 이번 보정폭이 딱 그 크기이니
 * 더 좋은 기준기가 생기면 다시 잴 값이다. 그리고 두 계측기는 반드시 같은
 * 순간에 읽을 것 - 계통 전압은 10초 평균으로도 2V 움직인다(2026-09-05 로그).
 *
 * 이전 데이터를 새 눈금에 맞추려면 vrms 와 전력(P/Q1/S)에 1.004673 을 곱한다.
 * 전류와 위상은 안 바뀐다.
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
#define NILM_VOLT_SCALE      309.34f

/* --- 클리핑 판정 ---
 * 클리핑은 ADC 포화가 아니라 op-amp(MCP6001) 출력 포화로 먼저 발생한다.
 * (레일-투-레일이지만 레일에서 약 25mV 안쪽까지만 출력 가능
 *   => 유효 스윙 약 +/-1.62V = +/-8046카운트)
 * 오프셋/부품 편차 여유를 두고 +/-1.55V(+/-7695카운트)부터 클리핑으로 본다.
 *
 * !! 이 판정은 반드시 "바이어스를 빼기 전의 raw 코드" 로 할 것 !!
 *
 * op-amp 출력 포화는 0.025V / 3.275V 라는 절대 전압에서 일어난다. 단일
 * 종단에서는 raw 코드가 곧 그 핀의 절대 전압이므로, 고정 기준점 8192에서
 * +/-7695 를 보는 것이 바로 "이 샘플이 레일에 닿았나"의 정확한 판정이다.
 * (차동 시절엔 이 판정이 "바이어스가 정확히 1.65V"라는 가정 위에 있었다.
 *  지금은 그 가정도 필요 없다.)
 *
 * 추적 오프셋(s_offset_*)을 기준으로 삼으면 판정 창이 통째로 밀려 폭주한다.
 * LOW 경로는 x14.7 증폭단이라 채널 DC 오프셋 B가 수백 카운트는 우습게 나오는데
 * (op-amp 입력 오프셋 7mV -> 출력 100mV = 500카운트), 레일까지의 여유는
 * 8046 - 7695 = 351카운트뿐이다. 즉 B > 351 이면:
 *   1. 작은 부하에서 추적 오프셋이 8192+B 로 정상 수렴한다
 *   2. 전류가 커져 위쪽 레일(8192+8046)에 닿는 순간, 그 샘플의 편차는
 *      8046-B < 7695 이라 "클리핑 아님"으로 통과한다
 *   3. 통과한 레일 샘플이 오프셋 평균에 들어가 오프셋을 레일 쪽으로 더 민다
 *   4. 되돌아오는 힘이 없어 수십 초 만에 오프셋이 레일에 눌러앉고,
 *      반주기 전체가 전류 0A의 LOW 레인지로 오분류된다
 * 결과: 전류가 아무리 커져도 HIGH 로 전환되지 않는다.
 * (실측 재현: 차동 시절 카운트로 B=250 에서 오프셋 8442 -> 12070,
 *  LOW 오분류 50.4%. 지금 스케일로는 카운트가 전부 2배다)                  */
#define NILM_CLIP_LIMIT_CNT  ((int32_t)(1.55f / NILM_VREF * 16384.0f)) /* 7695 */

/* --- 전압 시간 정렬 ---
 * 랭크1과 랭크2는 같은 트리거에서 나오지만 순차 변환이라 시간차가 있다:
 *   (샘플링 24.5 + 변환 12.5) x 오버샘플링 16 / 62.5MHz = 9.472us
 *   (62.5MHz = ADC 커널 클럭 = HCLK 250MHz / ASYNC_DIV4)
 * 랭크1에 (ADC_low, ADC_V)를, 랭크2에 (ADC_high, BIAS)를 두었으므로
 * LOW 샘플은 전압과 시간차가 0이고, HIGH 샘플만 9.472us 어긋난다.
 * 60Hz에서 0.2도라 작지만, 예전에는 전압을 두 랭크에서 두 번 재서 이걸
 * 0으로 만들고 있었다. 그 두 번째 랭크를 바이어스에 내줬으니 이제
 * 소프트웨어 선형 보간으로 같은 자리를 맞춘다.
 *
 * 샘플 주기 대비 비율 f = 9.472us / 65.104us = 0.14549.
 * !! 샘플링 시간/오버샘플링비/프리스케일러를 바꾸면 여기도 고칠 것 !!    */
#define NILM_RANK_GAP_US     9.472f
#define NILM_V_INTERP_F      (NILM_RANK_GAP_US * NILM_FS_HZ * 1.0e-6f)

/* ------------------------------------------------------------------------- */
/* DMA 버퍼 배치                                                              */
/*                                                                            */
/* 듀얼 모드 CDR 1워드 = [15:0] ADC1(마스터), [31:16] ADC2(슬레이브)          */
/* TIM3 트리거 1회마다 2랭크 시퀀스가 돌아 워드 2개가 쌓인다:                 */
/*   워드0 (랭크1): ADC1 CH3 = ADC_low  | ADC2 CH4 = ADC_V                    */
/*   워드1 (랭크2): ADC1 CH0 = ADC_high | ADC2 CH8 = BIAS(1.65V 탭)           */
/*                                                                            */
/* 랭크 순서를 이렇게 잡은 이유:                                              */
/*   - 랭크1에서 (LOW, V)가 동시에 잡힌다. 대부분의 부하는 LOW 레인지라       */
/*     흔한 경우의 V-I 시간차가 정확히 0이다 (예전과 동일한 성질).            */
/*   - 랭크2에서 (HIGH, BIAS)가 동시에 잡힌다. 원래는 바이어스 잡음이 신호   */
/*     이득이 14.7배 작은 HIGH 경로에서 가장 아프니 동시 샘플을 그쪽에 주려는 */
/*     의도였는데, 실측해 보니 바이어스는 주기 평균으로 빼는 쪽이 나아서      */
/*     (bias_sum 주석 참조) 이 동시성 자체는 지금 쓰이지 않는다. 랭크 순서를  */
/*     유지하는 이유는 위의 (LOW, V) 동시성 하나다.                          */
/* ------------------------------------------------------------------------- */
#define NILM_WORDS_PER_SAMPLE  2u
#define NILM_HALF_WORDS        (NILM_BLOCK_SAMPLES * NILM_WORDS_PER_SAMPLE)

static uint32_t s_dma_buf[2u * NILM_HALF_WORDS];   /* 4KiB, 절반씩 교대 사용 */

/* 독립적인 채널 오프셋 추적 (약 1.6초 시상수의 IIR 필터).
 *
 * 용도는 "값 변환" 하나뿐이다 - LOW/HIGH를 오갈 때 DC 불연속이 생기지
 * 않게 하려고 채널마다 실제 0점을 따로 잡는다.
 * 클리핑 판정에는 절대 쓰지 않는다(NILM_CLIP_LIMIT_CNT 주석 참조).
 *
 * 단일 종단 전환 뒤로 이 값의 의미가 좁아졌다: 바이어스를 이미 뺀 코드의
 * 평균이므로, 8192에서 벗어난 만큼이 곧 "증폭단 자체의 DC 오프셋"이다.
 * 1.65V 레일이 실제로 어디에 앉아 있는지는 더 이상 섞여 들어오지 않는다. */
static float s_offset_high = (float)NILM_ADC_MID;
static float s_offset_low  = (float)NILM_ADC_MID;
static float s_offset_volt = (float)NILM_ADC_MID;
#define OFFSET_IIR_ALPHA   0.01f

/* 추적 오프셋이 벗어날 수 있는 최대 범위 [카운트]. 8192 +/- 1536 = +/-0.31V.
 *
 * MCP6001 입력 오프셋 최대 +/-4.5mV 가 U1(x3.5) -> U3(x14.7) 을 거치면
 * 출력에서 최대 약 1490카운트가 되므로, 정상 개체는 이 안에 들어온다.
 * 이보다 크면 따라갈 대상이 아니라 하드웨어 고장이다. 클램프를 걸어 두면
 * 어떤 경로로 되먹임이 생기더라도 값이 무한정 밀려나지 않는다.
 * (클리핑 판정은 고정 기준으로 하므로 이 클램프와 무관하게 늘 정확하다)
 *
 * 단일 종단으로 카운트가 2배가 되면서 768 -> 1536 이 됐다. 물리량으로는
 * 예전과 같은 +/-0.31V다. off_q4()의 x16 표현도 1536x16 = 24576 으로
 * int16 안에 들어간다.                                                    */
#define OFFSET_MAX_DEV     1536.0f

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

  /* 바이어스를 뺀 뒤의 코드를 누적한다 (오프셋 IIR 입력) */
  float sum_high = 0.0f, sum_low = 0.0f, sum_volt = 0.0f;

  /* 오프셋 갱신 게이트용 카운터. blk->clip_high_count 와 세는 대상이 다르다:
   *   n_clip_high         : HIGH 채널 자체의 클리핑
   *   blk->clip_high_count: "두 경로 모두" 클리핑한 샘플만 센다
   * (전압은 랭크가 하나뿐이라 게이트와 blk->clip_volt_count 가 같아졌다.
   *  예전에는 채택한 랭크와 누적한 랭크가 달라 따로 세야 했다)             */
  uint32_t n_clip_high = 0u;

  uint16_t raw_v_prev = 0u;   /* 직전 샘플의 전압 원본 (마지막 샘플 외삽용) */

  /* --- 이 주기의 바이어스 평균 -----------------------------------------
   * 바이어스는 샘플별로 빼지 않고 주기 평균으로 뺀다. 실측으로 결정했다
   * (2026-09-05, 핫플레이트 40주기 x 2회, 부하 OFF 주기를 잡음자로 사용):
   *
   *   바이어스 채널의 주기내 AC 1.8카운트 중 1.74카운트가 16차 이상이었다.
   *   즉 87%가 계통과 무관한 우리 자신의 ADC 읽기 잡음이고, 진짜 리플은
   *   h1 0.51 / h2 0.27 / h3 0.24 카운트뿐이다 - 입력단마다 달린 RC가
   *   제 일을 하고 있다는 뜻이다.
   *
   *   그 읽기 잡음을 샘플별로 빼면 HIGH 경로에 4.24mA/카운트로 실려 들어간다:
   *     LOW/HIGH 두 경로 재구성값의 불일치 rms
   *       샘플별 감산  15.7 mA     <- 예측 sqrt(13.4^2 + 8.2^2) = 15.7 과 일치
   *       주기평균     13.4 mA
   *   지울 게 있어서 빼는 게 아니라 없는 걸 빼느라 잡음을 넣고 있었다.
   *
   * 주기평균이어도 잃는 것은 없다. 실제로 상쇄해야 할 것은 레일이 통째로
   * 움직이는 DC/드리프트(이 캡처에서 8192 대비 +14카운트 = 4mA)이고 그건
   * 평균에 그대로 담긴다. 게다가 이 평균은 클리핑 중에도 매 주기 갱신되므로,
   * 오프셋 IIR이 동결된 동안에도 드리프트 추적이 살아 있다.
   *
   * 주기내 바이어스 리플까지 잡아야 할 만큼 레일이 나빠지면(RC를 빼거나
   * 버퍼를 바꾸면) 샘플별로 되돌리면 된다. 판단 근거는 위 두 숫자다.     */
  uint32_t bias_sum = 0u;
  for (uint32_t i = 0u; i < NILM_BLOCK_SAMPLES; i++)
  {
    bias_sum += (src[NILM_WORDS_PER_SAMPLE * i + 1u] >> 16);
  }
  const float fb = (float)bias_sum / (float)NILM_BLOCK_SAMPLES;

  for (uint32_t i = 0u; i < NILM_BLOCK_SAMPLES; i++)
  {
    uint32_t w0 = src[NILM_WORDS_PER_SAMPLE * i];        /* low  | V      */
    uint32_t w1 = src[NILM_WORDS_PER_SAMPLE * i + 1u];   /* high | BIAS   */

    uint16_t raw_low  = (uint16_t)(w0 & 0xFFFFu);
    uint16_t raw_v    = (uint16_t)(w0 >> 16);
    uint16_t raw_high = (uint16_t)(w1 & 0xFFFFu);
    /* w1 상위 16비트 = 바이어스. 위에서 주기 평균(fb)으로 이미 모았다 */

    /* --- 판정용: 바이어스를 빼기 전의 raw 코드 (= 핀의 절대 전압) -------
     * op-amp 레일 위치는 하드웨어 상수이므로 문턱도 고정이어야 한다.
     * 추적 오프셋을 쓰면 검출기가 자기 출력으로 자기 문턱을 만드는
     * 닫힌 루프가 되어 폭주한다(NILM_CLIP_LIMIT_CNT 주석 참조).          */
    int32_t d_low  = (int32_t)raw_low  - NILM_ADC_MID;
    int32_t d_high = (int32_t)raw_high - NILM_ADC_MID;
    int32_t d_volt = (int32_t)raw_v    - NILM_ADC_MID;

    bool clip_low  = (d_low  >= NILM_CLIP_LIMIT_CNT) ||
                     (d_low  <= -NILM_CLIP_LIMIT_CNT);
    bool clip_high = (d_high >= NILM_CLIP_LIMIT_CNT) ||
                     (d_high <= -NILM_CLIP_LIMIT_CNT);

    if (clip_high) { n_clip_high++; }
    if ((d_volt >= NILM_CLIP_LIMIT_CNT) || (d_volt <= -NILM_CLIP_LIMIT_CNT))
    {
      blk->clip_volt_count++;
    }

    /* --- 변환용: 같은 순간의 바이어스를 빼고 8192 기준으로 되돌린 코드 ---
     * c_high 만 빼는 순서가 반대다. 이 보드는 HIGH 신호가 INN 핀(PA0)에
     * 물려 있어 차동 시절 부호가 뒤집힌 채로 LOW 와 맞아떨어졌기 때문에,
     * 단일 종단에서도 같은 부호 규약을 유지하려면 여기서 뒤집어야 한다.
     * (파일 머리 주석의 "ADC_high 는 부호를 뒤집어야 한다" 참조)         */
    float c_low  = (float)NILM_ADC_MID + ((float)raw_low  - fb);
    float c_high = (float)NILM_ADC_MID - ((float)raw_high - fb);
    float c_volt = (float)NILM_ADC_MID + ((float)raw_v    - fb);

    sum_low  += c_low;
    sum_high += c_high;
    sum_volt += c_volt;

    /* --- 전류 채널: 클리핑 감지 + 자동 레인지 선택 ----------------------
     * 판정 순서가 안전한 이유: ADC_low는 ADC_high를 14.7배 더 증폭한
     * 신호라서, ADC_low가 클리핑이 아니면 ADC_high는 절대 클리핑일 수
     * 없다. 따라서 low -> high -> 범위초과 순으로만 검사하면 된다.       */
    if (!clip_low)
    {
      /* 작은 전류: 고이득 경로 사용.
       * 전압도 같은 랭크(1)에서 동시에 변환됐으므로 시간차가 0 이다.     */
      blk->current[i] = (c_low - s_offset_low) * NILM_ADC_LSB / NILM_SENS_LOW;
      blk->range[i]   = NILM_RANGE_LOW;
      blk->voltage[i] = (c_volt - s_offset_volt) *
                        NILM_ADC_LSB * NILM_VOLT_SCALE;
    }
    else
    {
      blk->clip_low_count++;
      if (!clip_high)
      {
        /* 큰 전류: 저이득 경로로 폴백 */
        blk->current[i] = (c_high - s_offset_high) *
                          NILM_ADC_LSB / NILM_SENS_HIGH;
        blk->range[i]   = NILM_RANGE_HIGH;
      }
      else
      {
        /* 두 경로 모두 클리핑: 부호만 살려 측정 한계값으로 포화 처리.
         * c_high 가 raw_high 의 부호를 뒤집은 값이므로, 위쪽 레일에
         * 닿았다는 것(d_high > 0)이 곧 전류의 음의 최대다.               */
        blk->clip_high_count++;
        blk->current[i] = (d_high <= 0) ? NILM_I_SAT_A : -NILM_I_SAT_A;
        blk->range[i]   = NILM_RANGE_OVER;
      }

      /* HIGH/OVER 샘플은 랭크2 시각이라 전압을 그쪽으로 선형 보간한다.
       * 다음 샘플의 랭크1 전압은 이미 이 반버퍼 안에 다 쓰여 있으므로
       * 그냥 앞을 읽으면 된다(콜백 시점에 반버퍼는 완성 상태).
       * 마지막 샘플만 다음 반버퍼가 아직 채워지는 중이라 직전 기울기로
       * 외삽한다 - 오차는 진폭의 약 5e-5, 256개 중 1개라 무시할 수 있다. */
      float v_next = (i + 1u < NILM_BLOCK_SAMPLES)
                   ? (float)(uint16_t)(src[NILM_WORDS_PER_SAMPLE * (i + 1u)] >> 16)
                   : (2.0f * (float)raw_v - (float)raw_v_prev);
      float v_b    = (float)raw_v + NILM_V_INTERP_F * (v_next - (float)raw_v);

      blk->voltage[i] = (((float)NILM_ADC_MID + (v_b - fb)) - s_offset_volt) *
                        NILM_ADC_LSB * NILM_VOLT_SCALE;
    }

    raw_v_prev = raw_v;
  }

  /* --- DC 오프셋 IIR 갱신: "클리핑이 하나도 없던 블록"에서만 -------------
   *
   * 클리핑된 블록의 평균은 참 중심이 아니다. op-amp 레일은 절대 코드
   * 8192 +/- 8046 에 고정인데 신호는 8192+B 를 중심으로 흔들리므로, 큰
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
   * 뿐이고, 열 드리프트는 약 0.76카운트/degC (20degC 변해도 15카운트,
   * 전류로 4.4mA) 라 부하가 몇 시간 걸려 있어도 무시할 수 있다.
   *
   * 주의: 이 동결은 폭주 방지용이 아니다. 폭주는 판정 기준을 raw 코드의
   * 고정 8192 로 두는 것(NILM_CLIP_LIMIT_CNT 주석)만으로 이미 완전히
   * 막힌다. 이건 순수하게 "클리핑 중 오프셋을 오염시키지 않기" 위한 것이다. */
  if (n_clip_high == 0u)
  {
    s_offset_high = offset_iir(s_offset_high,
                               sum_high / (float)NILM_BLOCK_SAMPLES);
  }
  if (blk->clip_low_count == 0u)
  {
    s_offset_low = offset_iir(s_offset_low,
                              sum_low / (float)NILM_BLOCK_SAMPLES);
  }
  if (blk->clip_volt_count == 0u)
  {
    s_offset_volt = offset_iir(s_offset_volt,
                               sum_volt / (float)NILM_BLOCK_SAMPLES);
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

  /* 단일 종단 오프셋 캘리브레이션 (ADC가 아직 꺼져 있는 상태에서만 가능).
   * H5는 단일 종단과 차동의 캘리브레이션 팩터가 별개 필드라, 모드를
   * 바꿨으면 반드시 그 모드로 다시 캘리브레이션해야 한다.                 */
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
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
 * OFFSET_MAX_DEV(1536) 로 클램프돼 있으므로 x16 해도 +/-24576 - int16 안. */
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
