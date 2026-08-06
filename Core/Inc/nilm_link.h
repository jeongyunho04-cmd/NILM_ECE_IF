/**
  ******************************************************************************
  * @file    nilm_link.h
  * @brief   측정 결과(NILM_Result)를 USART1 -> ESP-01S -> WiFi(TCP) -> 노트북
  *          으로 내보내는 전송 모듈 (공개 API)
  *
  *  경로:   STM32 USART1 (PB14 TX / PB15 RX, 8N1)
  *           <-> ESP-01S (AT 펌웨어. 부팅 시 AT 명령으로 접속을 설정한다)
  *           <-> 노트북 모바일 핫스팟
  *           <-> 노트북의 TCP 서버 (NILM_AI/nilm_receiver.py, 포트 5000)
  *
  *  노트북 준비 (Windows 설정 -> 네트워크 및 인터넷 -> 모바일 핫스팟):
  *   1. 편집: 이름/암호를 아래 NILM_WIFI_SSID / NILM_WIFI_PASS 와 똑같이
  *   2. 네트워크 대역: 반드시 2.4GHz (ESP8266은 5GHz를 못 잡는다)
  *   3. "전원 절약" 끄기 (미접속 상태에서 핫스팟이 저절로 꺼지는 것 방지)
  *   4. 측정 중 노트북 절전 금지 (절전에 들어가면 핫스팟이 죽어 링크가 끊긴다)
  *  실행 순서: 핫스팟 ON -> 수신기 실행 -> 보드 리셋
  *
  *  잘 되던 링크가 재플래싱 후 갑자기 안 붙으면 ESP 전원부터 껐다 켤 것.
  *  STM32의 NRST와 재플래싱은 3V3 레일을 끊지 않아서, ESP는 직전 세션의
  *  보레이트(460800)와 투명 모드를 그대로 들고 있다. 투명 모드 ESP는 AT에
  *  응답하지 않고 TCP만 혼자 재접속하므로 "수신기에는 접속이 오는데
  *  데이터는 0바이트, 펌웨어는 rx=0" 이라는 그럴듯한 고장처럼 보인다.
  *  AT+UART_CUR은 휘발성이라 전원을 껐다 켜면 115200 명령모드로 돌아간다.
  *
  *  동작:  AT 접속 절차는 전부 논블로킹 상태머신이다. NILM_Link_Init()은 즉시
  *         반환하고, 메인 루프가 매 회 부르는 NILM_Link_Poll()이 한 단계씩
  *         진행시킨다(측정 루프를 절대 오래 붙잡지 않는다). 접속이 끝나면 ESP가
  *         투명(transparent) 모드가 되어, NILM_Link_SendResult()가 밀어 넣은
  *         바이트를 그대로 TCP 소켓으로 흘려보낸다. 전송 주기는 결과 발행
  *         주기(2Hz)를 따른다.
  *
  *  자동 재접속:
  *         수신기는 프레임을 정상 수신할 때마다 ACK 5바이트(0x06 + seq u32 LE)를
  *         되돌려 준다. NILM_LINK_DEAD_MS 동안 ACK가 없으면(핫스팟 꺼짐 /
  *         노트북 절전 / 수신기 종료 등) 링크가 죽은 것으로 보고 "+++"로 투명
  *         모드를 빠져나와 접속 절차를 처음부터 다시 밟는다. 그동안에도
  *         측정/DSP는 멈추지 않는다(전송만 건너뛴다).
  *
  *  프레임 형식 v4 (전부 리틀엔디언):
  *
  *    [A5 5A] [ver=04] [len=3206]   공통부 86B   주기별 104B x 30 = 3120B  [CRC16]
  *    └─ 헤더 5B ─────────────────┘              └─ cycles[0] .. cycles[29] ┘  2B
  *
  *    [0]    0xA5              매직 1
  *    [1]    0x5A              매직 2
  *    [2]    ver               프로토콜 버전 (4)
  *    [3..4] len               페이로드 길이 (u16 LE) = 3206
  *    [5..8] seq               페이로드 첫 필드. ACK가 이 값을 되돌려 준다
  *    [5..]  payload           NILM_WireSlow x1 + NILM_WireCycle x30
  *    [끝2B] CRC16-CCITT       다항식 0x1021, init 0xFFFF,
  *                             ver 바이트부터 페이로드 끝까지 계산, LE로 저장
  *
  *  ACK 형식 v4 (수신기 -> 보드, 5바이트):
  *
  *    [06] [seq u32 LE]        그 seq 프레임을 받았다는 뜻
  *
  *    v3에서는 ACK가 0x06 한 바이트뿐이라 어느 프레임에 대한 응답인지 알 수
  *    없었다. 그래서 수신기가 중복 프레임에 ACK를 주면 보드가 그것을 "다음
  *    프레임의 ACK"로 오해했고, 이를 피하려고 수신기는 중복에 아무 응답도 하지
  *    않았다. 그 결과 ACK 한 장이 유실되면 보드는 영영 오지 않을 응답을
  *    기다리며 재전송 한도(12.5초)를 통째로 태웠고, 그동안 큐가 넘쳐 프레임이
  *    사라졌다. 실측 74분에서 중복 74건 = 헛된 대기 185초, 그로 인한 큐 축출로
  *    한 번에 8프레임까지 유실됐다.
  *    seq를 실으면 중복에도 안전하게 ACK할 수 있고, 잃어버린 ACK는 다음
  *    재전송에서 곧바로 복구된다.
  *
  *  총 3213바이트/프레임 x 2Hz = 6.4kB/s.
  *  460800bps로 올리면 전송에 70ms가 걸려 0.5초 주기의 14%만 쓴다.
  ******************************************************************************
  */
#ifndef __NILM_LINK_H
#define __NILM_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "nilm_dsp.h"

/* ==== 사용자 설정 ========================================================= */

/* 프로토콜 버전. 페이로드 배치를 바꿀 때마다 올리고, 수신 스크립트
 * (NILM_AI/nilm_receiver.py 의 PROTO_VER)도 같이 바꿀 것.                   */
#define NILM_LINK_PROTO_VER      4u

/* 1이면 STM32가 AT 명령으로 ESP-01S를 직접 설정(핫스팟 접속 + TCP 연결 +
 * 투명 모드)하고, 끊기면 자동 재접속한다. ESP에 투명 브리지 펌웨어
 * (esp-link 등)를 올려 이미 붙어 있다면 0으로 두면 스트리밍만 한다.         */
#define NILM_LINK_ESP_AT_SETUP   1

/* 노트북 모바일 핫스팟 접속 정보.
 * SSID/암호는 Windows 핫스팟 설정과 글자 하나까지 일치해야 한다.
 * 영문/숫자만 쓸 것 - 한글/특수문자는 AT 명령에서 깨질 수 있다.             */
#define NILM_WIFI_SSID           "YOUKNOW5405"
#define NILM_WIFI_PASS           "Fg832912"

/* Windows 모바일 핫스팟의 호스트 IP는 사실상 192.168.137.1로 고정이다.
 * 공유기를 쓰는 구성으로 되돌릴 때만 노트북의 실제 IP로 바꾸면 된다.        */
#define NILM_HOST_IP             "192.168.137.1"
#define NILM_HOST_PORT           5000     /* nilm_receiver.py 가 여는 포트   */

/* --- 링크 감시 / 흐름 제어 ------------------------------------------------ */
#define NILM_LINK_ACK_BYTE       0x06u    /* ACK 첫 바이트 (뒤에 seq u32 LE)  */
#define NILM_LINK_ACK_SIZE       5u       /* 0x06 + seq u32 = 5바이트         */
#define NILM_LINK_RETRY_MS       5000u    /* 접속 실패 후 재시도 대기 [ms]    */

/* ESP-01S는 하드웨어 흐름제어 핀이 없고 내부 버퍼가 2kB 남짓인데, 이 링크는
 * 6.4kB/s를 흘린다. 노트북 핫스팟은 물리 무선칩 하나를 인터넷 연결과 나눠
 * 쓰는 가상 어댑터라 초 단위로 멎는 일이 흔한데(실측 0.9~2.6초), 그동안
 * 계속 밀어 넣으면 ESP 버퍼가 넘쳐 프레임이 통째로 깨진다. 실측 유실률이
 * 5~23%까지 나왔고, 유실 크기가 정확히 "멈춘 시간 / 0.5초"였다.
 *
 * 그래서 수신기가 프레임마다 돌려주는 ACK를 흐름제어로 쓴다:
 *   - ACK를 못 받은 동안에는 새 프레임을 밀어 넣지 않고 큐에 쌓는다
 *   - 링크가 회복되면 ACK가 오는 대로 밀린 것을 연달아 내보낸다
 *   - ACK가 제때 안 오면 같은 프레임을 다시 보낸다(깨진 프레임 복구)
 * 수신기의 시간축은 seq 기반이라 늦게 도착해도 데이터셋은 그대로다.
 *
 * ACK에는 seq가 실려 있어(v4) 지금 떠 있는 프레임에 대한 응답일 때만 큐를
 * 전진시킨다. 늦게 도착한 ACK나 중복 프레임에 대한 ACK는 큐를 건드리지 않고
 * 생존 신호로만 쓴다.                                                      */

/* 큐 깊이. 0.5초에 1프레임이므로 40개면 20초 멈춤까지 버틴다.
 * 메모리는 40 x 3213B = 126kB (H533 SRAM 272kB 중 약 115kB가 남는다).
 *
 * 24개(12초)에서 올렸다. 실측에서 링크가 20초 넘게 죽는 일이 반복됐고,
 * 그때마다 "무음 시간 - 큐 용량" 만큼이 정확히 사라졌다(23초 무음에서
 * 23프레임). 12초로는 이 구간을 못 넘긴다.                                 */
#define NILM_LINK_QUEUE_N        40u

/* 송신 윈도우: ACK를 못 받은 채로 몇 장까지 내보낼 수 있나.
 *
 * 1이면 stop-and-wait 이고, 그 구조가 ESP와 맞물려 데드락을 만들었다:
 *   보드: ACK 올 때까지 안 보냄
 *   ESP : UART 데이터가 와야 깨어나 쌓인 TCP 수신분을 UART로 내보냄
 * 서로 기다리다가 보드의 ACK 타임아웃만이 깨뜨렸다. 그래서 정지 길이가 늘
 * 타임아웃과 같았다 - ACK_TIMEOUT 2500일 때 정지 2.67초, 4000으로 올리자
 * 4.19초. 수신기는 그동안 250ms마다 하트비트를 정상 발사했고(건너뜀 0,
 * 지연 0) 그중 하나도 도착하지 않았다.
 *
 * 창을 2 이상으로 열면 보드가 다음 장을 내보내며 ESP를 깨우므로 데드락이
 * 성립하지 않는다. 시뮬레이션에서 W=2 만으로 정지가 9회 -> 0회가 됐다.
 * 16으로 잡은 것은 진짜 하향 정전을 견디기 위해서다 - 정전 20초 동안의
 * 유실이 W=1에서 39장, W=2에서 9장, W=8에서 3장, W=16에서 0장이었다.
 *
 * 프레임은 큐에 그대로 두고 ACK를 받으면 빼므로 추가 메모리는 창 관리용
 * 배열(약 100바이트)뿐이다.                                                */
#define NILM_LINK_WINDOW_N       16u

/* 창이 열려 있어도 이 간격보다 빨리는 새 프레임을 내보내지 않는다.
 *
 * 창만 두면 밀린 ACK가 한꺼번에 도착했을 때 청크 페이싱 한계인 5.3장/초
 * (17kB/s)로 몰아 보내 ESP 버퍼(2kB)가 넘친다 - 흐름제어를 ACK에서 떼어낸
 * 대가로 로컬 페이싱이 필요해진다.
 * 300ms = 3.3장/초. 생산 2장/초 대비 순 배출 1.3장/초라 꽉 찬 큐를 30초에
 * 비운다. 이 속도는 실측으로 확인됐다 - 큐가 40에서 0으로 빠지던 구간의
 * 실제 배출이 3.5장/초였고 그동안 CRC 오류가 0이었다.                      */
#define NILM_LINK_MIN_SEND_GAP_MS 300u

/* 이 시간 안에 ACK가 안 오면 같은 프레임을 다시 보낸다.
 * 아래 세 값은 서로 맞물려 있다. 재전송 중에는 실제로 바이트가 나가므로
 * 수신기가 "무수신"으로 오해하지 않지만, 시도와 시도 사이의 침묵이
 * 수신기의 STALE_TIMEOUT 보다 길면 멀쩡한 연결이 끊긴다.
 *   최대 침묵 = ACK_TIMEOUT
 *   한 프레임에 쓰는 총 시간 = ACK_TIMEOUT x (TX_RETRIES + 1)
 * 지금 값: 침묵 2.5초, 한 프레임 12.5초.
 * nilm_receiver.py 의 STALE_TIMEOUT(20초)이 이보다 커야 한다.              */
#define NILM_LINK_ACK_TIMEOUT_MS 2500u

/* 같은 프레임 재전송 한도. 넘으면 그 프레임은 포기하고 다음으로 넘어간다
 * (한 장 때문에 뒤가 전부 밀리는 것을 막는다).
 * 5회 시도 x 2.5초 = 12.5초까지 한 장을 붙들고 되살리려 한다.               */
#define NILM_LINK_TX_RETRIES     4u

/* 이 시간 동안 ACK가 한 번도 없으면 링크가 죽은 것으로 보고 재접속한다.
 * 재전송을 다 쓰고도 남을 만큼 길어야 한다(그 전에 끊으면 되살릴 수 있는
 * 프레임을 재접속으로 날린다).                                             */
#define NILM_LINK_DEAD_MS        20000u

/* 1이면 위 ACK 기반 감시를 쓴다. ACK를 돌려주지 않는 수신기(netcat 등)를
 * 쓸 때만 0으로 - 0이면 링크가 끊겨도 모른 채 계속 송신만 한다.             */
#define NILM_LINK_REQUIRE_ACK    1

/* --- UART 보레이트 자동 상향 --------------------------------------------- */
/* 115200에서는 3213바이트 프레임에 280ms가 걸려 0.5초 주기의 56%를 먹는다.
 * ESP-01S는 흐름제어(RTS/CTS) 핀이 없고 내부 버퍼가 프레임보다 작아서,
 * WiFi가 잠깐만 밀려도 바이트를 버린다(CRC 오류 / 프레임 유실).
 * 460800으로 올리면 70ms(듀티 14%)로 줄어 이 문제가 크게 준다.
 *
 * 접속 절차에서 ESP에 AT+UART_CUR로 상향을 지시한 뒤 STM32도 따라 올린다.
 * CUR(휘발성)이라 ESP 전원이 흔들려 리셋되면 기본값으로 돌아가는데,
 * 상태머신이 두 보레이트를 번갈아 탐지하므로 어느 쪽이든 알아서 붙는다
 * (STM32만 리셋되어 ESP가 460800에 남아 있는 경우도 포함).                  */
#define NILM_LINK_BAUD_BOOT      115200u  /* ESP 공장 기본값                  */
#define NILM_LINK_BAUD_TARGET    460800u  /* 상향 목표. 0이면 상향하지 않음   */

/* --- 전송 페이싱 --------------------------------------------------------- */
/* 보레이트를 올려도 UART(46kB/s)가 ESP의 WiFi 실효 처리량보다 빠를 수 있어,
 * 프레임을 한 번에 쏟아부으면 ESP 버퍼가 넘쳐 바이트가 사라진다. 그래서
 * 청크로 잘라 보내고 사이에 짧은 틈을 준다.
 * 3213B = 512x6 + 141 -> 청크 7개, 전송 70ms + 간격 120ms = 약 190ms        */
#define NILM_LINK_TX_CHUNK       512u     /* 한 번에 보낼 최대 바이트         */

/* 청크 사이 간격 [ms]. ESP가 받은 것을 WiFi로 밀어낼 틈이다.
 *
 * 20 -> 40 으로 올렸다. 링크가 안정된 뒤에도 수신 프레임의 11.6%가 CRC 오류로
 * 도착했고(실측 619장 중 72장), 재동기가 574바이트/초로 꾸준했다. 이 손상은
 * ESP RX 버퍼가 넘쳐 바이트가 사라지는 것이라 - 흐름제어 핀이 없어 막을
 * 방법이 없다 - 청크 사이를 벌려 ESP에 시간을 주는 것이 유일한 조절 수단이다.
 *
 * 한 프레임에 드는 시간:
 *   20ms: 70ms(바이트 전송) + 120ms(6회 x 20) = 190ms
 *   40ms: 70ms              + 240ms(6회 x 40) = 310ms
 * 생산 주기 500ms 안에 들어가고, 최대 송신 속도도 3.2장/초라 밀린 큐를 뺄
 * 여유가 남는다(생산 2장/초).                                              */
#define NILM_LINK_TX_GAP_MS      40u

/* 청크 송신 시작(HAL_UART_Transmit_DMA)이 실패했을 때의 재시도.
 * 실패한 청크를 그냥 버리면 프레임이 잘려 수신측 CRC 오류 + 프레임 손실이
 * 된다. 몇 ms 뒤 같은 청크를 다시 밀어 넣으면 지연만 생기고 데이터는 온전. */
#define NILM_LINK_TX_RETRY_MAX   10u

/* ========================================================================= */

/* --- 페이로드 구조 -------------------------------------------------------
 * 필드 순서/크기를 바꾸면 수신 스크립트(NILM_AI/nilm_receiver.py)의 struct
 * 포맷도 같이 바꿔야 한다. 모든 float은 4바이트 IEEE754 LE.
 *
 * 천천히 변하는 값(주파수 / 전압 쪽)은 0.5초 평균 1개만(NILM_WireSlow),
 * 전류 고조파는 주기별(1/60초) 데이터 30개를 평균 없이 그대로
 * (NILM_WireCycle x 30) 담는다. 위상은 0.01도 단위 int16으로 압축해 대역폭을
 * 아낀다(±180도 -> ±18000, int16 범위 안).                                 */

/* 공통부 - 0.5초에 1개, 86바이트.
 *   off  size  field
 *     0    4   seq                결과 순번 (프레임 유실 감지용)
 *     4    4   freq_hz            PLL이 측정한 계통 주파수 [Hz]
 *     8    4   vrms               전압 실효값 [V]
 *    12    4   thd_v              전압 THD (비율, %가 아님)
 *    16   60   vh_rms[15]         1~15차 전압 고조파 rms [V]
 *    76    2   over_range_count   0.5초 동안 측정범위를 넘은 샘플 총수
 *    78    2   clip_volt_count    전압 클리핑 샘플 수
 *    80    1   range              창의 지배 레인지 (0=LOW, 1=HIGH)
 *    81    1   flags              bit0=PLL 잠금, bit1=위상교정 적용됨
 *    82    4   over_cycle_map     30비트 비트맵. 비트 i=1이면 i번째 주기에
 *                                 ADC_high까지 클리핑(측정범위 초과) 발생   */
typedef struct __attribute__((packed))
{
  uint32_t seq;
  float    freq_hz;
  float    vrms;
  float    thd_v;
  float    vh_rms[NILM_HARMONICS];
  uint16_t over_range_count;
  uint16_t clip_volt_count;
  uint8_t  range;
  uint8_t  flags;
  uint32_t over_cycle_map;
} NILM_WireSlow;

/* 주기별 - 0.5초에 30개, 각 104바이트.
 * 평균하지 않고 1/60초 해상도 그대로 보내는, 이 시스템의 핵심 데이터.
 *   off  size  field
 *     0    4   irms               그 주기의 전류 실효값 [A]
 *     4    4   p_w                그 주기의 유효전력 [W]
 *     8    2   phase_cdeg         그 주기의 기본파 V-I 위상차 [0.01도]
 *                                 (순저항 부하 교정 후 0 기준)
 *    10    1   range              그 주기에 쓰인 전류 경로 (0=LOW, 1=HIGH)
 *    11    1   over_count         그 주기 256샘플 중 범위초과된 개수
 *    12   60   ih_rms[15]         1~15차 전류 고조파 rms [A]
 *    72   30   ih_cdeg[15]        1~15차 전류 고조파 위상 [0.01도]
 *                                 (기준은 전압 기본파)
 *   102    2   reserved           0. 104바이트/4바이트 정렬 유지용
 *
 * 필드를 이 순서로 둔 이유: 모든 float이 4바이트 경계에 떨어져 있어 packed
 * 구조체인데도 바이트 단위 접근이 생기지 않는다(주기별 30개 x 2Hz라서
 * 쌓이면 무시 못 한다).                                                     */
typedef struct __attribute__((packed))
{
  float    irms;
  float    p_w;
  int16_t  phase_cdeg;
  uint8_t  range;
  uint8_t  over_count;
  float    ih_rms[NILM_HARMONICS];
  int16_t  ih_cdeg[NILM_HARMONICS];
  uint16_t reserved;
} NILM_WireCycle;

/* 위 표가 실제 컴파일 결과와 어긋나면 여기서 빌드가 멈춘다.
 * (틀어진 채로 나가면 수신측에서 조용히 쓰레기 값이 되므로)                 */
_Static_assert(sizeof(NILM_WireSlow)  ==  86, "NILM_WireSlow must be 86 bytes");
_Static_assert(sizeof(NILM_WireCycle) == 104, "NILM_WireCycle must be 104 bytes");

/* 페이로드 / 프레임 전체 크기 (수신측과 맞춰야 하는 상수) */
#define NILM_LINK_PAYLOAD_SIZE  (sizeof(NILM_WireSlow) + \
                                 (NILM_DSP_AVG_BLOCKS * sizeof(NILM_WireCycle)))
#define NILM_LINK_FRAME_SIZE    (5u + NILM_LINK_PAYLOAD_SIZE + 2u)

/* --- API ----------------------------------------------------------------- */

/* UART RX 수신을 걸고 접속 상태머신을 시작한다. 즉시 반환(논블로킹).
 * MX_USART1_UART_Init() 이후에 1회 호출할 것.
 * 반환값은 하드웨어 준비 성공 여부일 뿐, WiFi 접속 결과가 아니다
 * (접속 완료 여부는 NILM_Link_IsUp()으로 확인).                             */
HAL_StatusTypeDef NILM_Link_Init(void);

/* USART1 수신 인터럽트 처리. stm32h5xx_it.c의 USART1_IRQHandler 맨 앞
 * (USER CODE BEGIN USART1_IRQn 0)에서 호출할 것.
 * 수신은 DMA가 아니라 바이트 인터럽트로 받는다 - CubeMX가 만든 RX용 GPDMA
 * 설정이 바이트를 정확히 절반만 버퍼에 넣는 것이 실측으로 확인됐다.        */
void NILM_Link_RxIrq(void);

/* 접속 절차를 한 단계 진행시키고 링크 상태를 감시한다.
 * 메인 루프에서 매 회 호출할 것. 한 번 호출에 수 ms를 넘기지 않는다.        */
void NILM_Link_Poll(void);

/* 결과 1개를 프레임으로 만들어 DMA 송신 시작 (논블로킹).
 * 링크가 안 올라왔거나 이전 프레임이 아직 나가는 중이면 그냥 버린다.        */
void NILM_Link_SendResult(const NILM_Result *res);

/* 투명 모드까지 완료되어 전송 가능한 상태인지 */
bool NILM_Link_IsUp(void);

/* 전송 못 하고 버린 프레임 수 (디버그용) */
uint32_t NILM_Link_GetDropCount(void);

/* 링크가 끊겨 재접속을 시도한 횟수 (디버그용) */
uint32_t NILM_Link_GetReconnectCount(void);

/* 보레이트 재탐색 횟수 = ESP가 리셋된 횟수의 지표.
 * AT+UART_CUR은 휘발성이라 ESP 전원이 흔들려 리셋되면 기본값으로 돌아가고,
 * 그때만 재탐색이 일어난다. 따라서 끊길 때 이 값이 같이 오르면 "전원 문제",
 * 그대로면 ESP는 살아 있고 "WiFi/TCP 문제"로 원인을 가를 수 있다.           */
uint32_t NILM_Link_GetBaudReprobeCount(void);

/* 현재 USART1 보레이트 (상향 성공 여부 확인용) */
uint32_t NILM_Link_GetBaud(void);

/* --- 링크가 안 올라올 때를 위한 최소 진단 -------------------------------
 * 링크 자체가 안 되면 프레임으로 진단을 받을 수 없다. 그때는 VCP로 찍히는
 * 아래 값들로 원인을 가른다:
 *   tx == 0        -> STM32가 한 바이트도 못 내보냈다 (UART/DMA 문제)
 *   rx == 0        -> 선이 조용하다 (배선 / 전원 / ESP의 CH_PD)
 *   lost > 0       -> 수신 링이 넘쳤다. 메인 루프가 너무 오래 붙잡힌다
 *   tx,rx 둘 다 증가 -> 통신은 되고 있다. 멈춰 있는 단계(state)를 볼 것    */
const char *NILM_Link_GetStateName(void);   /* 접속 상태머신 현재 단계       */
uint32_t    NILM_Link_GetRxTotal(void);     /* 받은 누적 바이트 수           */
uint32_t    NILM_Link_GetTxTotal(void);     /* 내보낸 누적 바이트 수         */

/* 수신 링이 꽉 차서 버린 바이트 수. 0이어야 정상이다.
 * 이 값이 오르면 프로토콜 응답이 중간에 뜯겨 매칭이 실패할 수 있다 -
 * 예전에 RX용 GPDMA가 바이트를 절반씩 흘려 "OK"가 "O"/"K"로 쪼개졌던
 * 사고를 다시 겪지 않으려고 남겨 둔 계측이다.                             */
uint32_t    NILM_Link_GetRxLost(void);

/* --- 송신 큐 상태 ---------------------------------------------------------
 *   q     : 지금 큐에 쌓여 있는 프레임 수. 평소 0~1, WiFi가 멎는 동안만 오름
 *   qpeak : 여태 최대 적재량. NILM_LINK_QUEUE_N 에 닿았다면 큐를 늘릴 것
 *   resent: ACK가 제때 안 와서 같은 프레임을 다시 보낸 횟수.
 *           오르는데 수신기 유실률이 0이면 재전송이 제 일을 하고 있는 것   */
uint32_t    NILM_Link_GetQueueDepth(void);
uint32_t    NILM_Link_GetQueuePeak(void);
uint32_t    NILM_Link_GetResentCount(void);

#ifdef __cplusplus
}
#endif

#endif /* __NILM_LINK_H */
