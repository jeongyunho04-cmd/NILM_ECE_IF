/**
  ******************************************************************************
  * @file    nilm_link.c
  * @brief   NILM 결과를 USART1 -> ESP-01S -> WiFi(TCP) -> 노트북으로 보내는
  *          전송 모듈 (구현)
  *
  *  프로토콜/배선/핫스팟 설정 설명은 nilm_link.h 참조.
  *
  *  이 파일의 구조 (위에서 아래로):
  *    1) RX 링버퍼   - 수신 인터럽트가 채우고 메인 루프가 꺼내 쓴다
  *    2) 응답 매처   - "OK" / "ERROR" 같은 짧은 토큰을 스트림에서 찾는다
  *    3) TX 펌프     - 프레임을 512B 청크로 쪼개 DMA로, 사이에 20ms 틈을 둔다
  *    4) 접속 상태머신 - AT 명령을 한 단계씩. 절대 블로킹하지 않는다
  *    5) 프레임 조립 - NILM_Result -> 와이어 포맷 + CRC16
  *
  *  송신은 DMA, 수신은 바이트 인터럽트로 비대칭이다. 이유는 아래 1)의
  *  주석 참조 - CubeMX가 만든 RX용 GPDMA가 바이트를 절반씩 흘렸다.
  *
  *  설계 원칙: 이 모듈은 측정 루프를 붙잡지 않는다. 모든 대기는 "지금
  *  몇 ms 지났나"를 보고 다음 Poll로 넘기는 방식이라, WiFi가 안 붙어도
  *  측정/DSP는 그대로 돌아간다.
  ******************************************************************************
  */
#include "nilm_link.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

/* ========================================================================= */
/* 1) RX 링버퍼 - 바이트 인터럽트                                             */
/* ========================================================================= */
/* 수신은 DMA가 아니라 바이트 단위 인터럽트로 받는다.
 * CubeMX가 만든 USART1_RX용 GPDMA 설정은 실측 결과 바이트를 정확히 절반만
 * 버퍼에 넣었다: "AT\r\r\n\r\nOK\r\n"(41 54 0D 0D 0A 0D 0A 4F 4B 0D 0A)을
 * 보내면 41 0D 0A 0A 4B 0A, 즉 짝수 번째만 도착했다(구간에 따라 홀수 번째만
 * 오기도 했다). 바이트 값 자체는 정확했으니 보레이트도 UART 디코딩도
 * 문제가 없었고, 오직 DMA 단계에서 절반이 사라졌다. 그 결과 "OK"가 "O"나
 * "K"로 쪼개져 도착해 접속 절차가 영영 성립하지 못했다.
 *
 * 921600에서도 초당 9.2만 인터럽트 = 240MHz M33에서 1.6% 부하라, 바이트
 * 인터럽트가 훨씬 확실하고 충분히 싸다.
 *
 * 링 크기는 "메인 루프가 한 번 못 비우는 최악 시간"을 덮어야 한다.
 * 메인 루프가 VCP로 한 줄 찍는 동안만 해도 수 ms가 지나가므로 넉넉히
 * 잡는다. 1024바이트면 115200baud에서 89ms 분량이다.                     */
#define RX_BUF_SIZE   1024u

static uint8_t           s_rx_buf[RX_BUF_SIZE];
static volatile uint16_t s_rx_head;          /* ISR이 쓰는 위치             */
static uint16_t          s_rx_tail;          /* 메인 루프가 읽는 위치       */
static volatile uint32_t s_rx_lost;          /* 링이 꽉 차 버린 바이트 수   */
static uint32_t          s_rx_total;         /* 누적 수신 바이트            */

/* 마지막으로 한 바이트라도 도착한 시각. "되돌아오는 길이 살아 있나"의 유일한
 * 직접 증거라서, 링에 넣지 못하고 버린 바이트까지 포함해 갱신한다(도착했다는
 * 사실 자체가 신호이므로). 재전송을 걸어도 되는지 판단하는 데 쓴다.        */
static volatile uint32_t s_rx_t0;

/* 수신을 바이트 인터럽트로 세운다.
 * DMA 수신은 완전히 내리고(CR3.DMAR), 에러 인터럽트도 끈다(CR3.EIE):
 * HAL은 "DMA 수신 중 발생한 모든 에러"를 차단성으로 보고 채널을 통째로
 * 내려 버리는데, 보레이트 탐색 중에는 프레이밍 에러가 정상적으로 쏟아진다.
 * 깨진 바이트는 그냥 링에 들어오게 두고 내용으로 걸러내는 편이 낫다.      */
static HAL_StatusTypeDef rx_start(void)
{
  (void)HAL_UART_AbortReceive(&huart1);
  ATOMIC_CLEAR_BIT(huart1.Instance->CR3, USART_CR3_DMAR | USART_CR3_EIE);

  s_rx_head = 0u;
  s_rx_tail = 0u;

  /* 남아 있던 에러/데이터 플래그를 털어내고 시작 */
  __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                 UART_CLEAR_NEF  | UART_CLEAR_PEF);
  (void)huart1.Instance->RDR;

  ATOMIC_SET_BIT(huart1.Instance->CR1, USART_CR1_RXNEIE_RXFNEIE);
  return HAL_OK;
}

/* USART1 인터럽트에서 호출된다 (stm32h5xx_it.c의 USART1_IRQHandler).
 * FIFO에 쌓인 것을 전부 링으로 옮긴다. RDR을 읽으면 RXNE는 스스로 내려간다. */
void NILM_Link_RxIrq(void)
{
  while ((huart1.Instance->ISR & USART_ISR_RXNE_RXFNE) != 0u)
  {
    uint8_t  b   = (uint8_t)(huart1.Instance->RDR & 0xFFu);
    uint16_t nxt = (uint16_t)((s_rx_head + 1u) % RX_BUF_SIZE);

    s_rx_t0 = HAL_GetTick();   /* 경로 생존 신호. 링에 못 넣어도 갱신한다 */

    if (nxt != s_rx_tail)
    {
      s_rx_buf[s_rx_head] = b;
      s_rx_head = nxt;
    }
    else
    {
      s_rx_lost++;          /* 링이 꽉 찼다 - 새 바이트를 버린다 */
    }
  }
  /* 보레이트가 안 맞는 동안의 프레이밍/노이즈 에러는 정상이다. 조용히
   * 지우지 않으면 플래그가 선 채로 남아 수신이 멎는다.                     */
  huart1.Instance->ICR = USART_ICR_ORECF | USART_ICR_FECF |
                         USART_ICR_NECF  | USART_ICR_PECF;
}

/* 다음 바이트를 꺼낸다. 없으면 -1 */
static int rx_get(void)
{
  if (s_rx_tail == s_rx_head)     /* head는 ISR이 갱신한다 */
  {
    return -1;
  }
  uint8_t b = s_rx_buf[s_rx_tail];
  s_rx_tail = (uint16_t)((s_rx_tail + 1u) % RX_BUF_SIZE);
  s_rx_total++;
  return (int)b;
}

/* 지금까지 쌓인 것을 전부 버린다(새 AT 명령을 보내기 직전에 호출).
 * 이전 명령의 잔여 "OK"가 다음 명령의 응답으로 오인되는 것을 막는다.
 * 버리더라도 rx_get()을 통과시켜 카운터/스눕에는 남긴다 - 조용히 사라지면
 * "받은 게 없다"와 "받았는데 버렸다"를 구별할 수 없다.                      */
static void rx_flush(void)
{
  while (rx_get() >= 0)
  {
  }
}

/* 수신 인터럽트가 어떤 이유로든 꺼져 있으면 다시 켠다.
 * (HAL_UART_Init 등이 CR1을 다시 쓰면 RXNEIE가 지워진다)                    */
static void rx_rearm_if_needed(void)
{
  if ((huart1.Instance->CR1 & USART_CR1_RXNEIE_RXFNEIE) == 0u)
  {
    ATOMIC_SET_BIT(huart1.Instance->CR1, USART_CR1_RXNEIE_RXFNEIE);
  }
}

/* ========================================================================= */
/* 2) 응답 매처 - 스트림에서 짧은 토큰 찾기                                   */
/* ========================================================================= */
/* 찾는 토큰이 "OK", "ERROR", ">" 처럼 짧고 자기 자신과 겹치는 접두사가 없어서
 * KMP 없이 "틀리면 0(또는 1)으로 되감기"만으로 충분하다.                    */

typedef enum { MATCH_NONE = 0, MATCH_OK, MATCH_ERR } match_t;

static const char *s_pat_ok;
static const char *s_pat_err;
static uint8_t     s_idx_ok;
static uint8_t     s_idx_err;
static match_t     s_match;

static void set_expect(const char *ok, const char *err)
{
  s_pat_ok  = ok;
  s_pat_err = err;
  s_idx_ok  = 0u;
  s_idx_err = 0u;
  s_match   = MATCH_NONE;
}

static uint8_t adv(const char *pat, uint8_t idx, uint8_t b)
{
  if ((uint8_t)pat[idx] == b)
  {
    return (uint8_t)(idx + 1u);
  }
  /* 어긋남: 방금 바이트가 패턴의 첫 글자면 거기서 다시 시작 */
  return ((uint8_t)pat[0] == b) ? 1u : 0u;
}

static void match_byte(uint8_t b)
{
  if (s_match != MATCH_NONE)
  {
    return;                        /* 이미 판정 났으면 나머지는 무시 */
  }
  if (s_pat_ok != NULL)
  {
    s_idx_ok = adv(s_pat_ok, s_idx_ok, b);
    if (s_pat_ok[s_idx_ok] == '\0')
    {
      s_match = MATCH_OK;
      return;
    }
  }
  if (s_pat_err != NULL)
  {
    s_idx_err = adv(s_pat_err, s_idx_err, b);
    if (s_pat_err[s_idx_err] == '\0')
    {
      s_match = MATCH_ERR;
    }
  }
}

/* ========================================================================= */
/* 3) TX 펌프 - 청크 DMA 송신                                                 */
/* ========================================================================= */

/* s_tx_pos / s_tx_chunk / s_tx_busy / s_tx_gap_t0 는 완료 인터럽트와
 * 메인 루프가 함께 만지므로 volatile 이어야 한다(안 그러면 최적화가
 * 레지스터에 캐시해 두고 펌프가 영영 안 도는 일이 생긴다).                  */
static const uint8_t     *s_tx_src;
static uint16_t           s_tx_len;
static volatile uint16_t  s_tx_pos;     /* 이미 다 나간 바이트 수         */
static volatile uint16_t  s_tx_chunk;   /* 지금 나가는 청크의 크기        */
static uint8_t            s_tx_retry;
static bool               s_tx_active;  /* 보낼 것이 남아 있다            */
static volatile bool      s_tx_busy;    /* DMA가 청크 하나를 밀고 있다    */
static volatile uint32_t  s_tx_gap_t0;  /* 마지막 청크가 끝난 시각        */
static volatile uint32_t  s_tx_total;   /* 실제로 나간 누적 바이트        */

static void tx_abort(void)
{
  if (s_tx_busy)
  {
    (void)HAL_UART_AbortTransmit(&huart1);
    s_tx_busy = false;
  }
  s_tx_active = false;
  s_tx_pos    = 0u;
  s_tx_len    = 0u;
  s_tx_chunk  = 0u;
  s_tx_retry  = 0u;
}

static void tx_pump(void)
{
  if (!s_tx_active || s_tx_busy)
  {
    return;
  }
  if (s_tx_pos >= s_tx_len)          /* 다 보냈다 */
  {
    s_tx_active = false;
    return;
  }
  /* ESP 내부 버퍼가 비워질 틈을 준다 (첫 청크는 gap_t0가 과거로 맞춰져 있어
   * 즉시 통과한다. 부호없는 뺄셈이라 틱 wrap도 그대로 성립)                 */
  if ((HAL_GetTick() - s_tx_gap_t0) < NILM_LINK_TX_GAP_MS)
  {
    return;
  }

  uint16_t n = (uint16_t)(s_tx_len - s_tx_pos);
  if (n > NILM_LINK_TX_CHUNK)
  {
    n = (uint16_t)NILM_LINK_TX_CHUNK;
  }

  /* 완료 콜백이 s_tx_chunk를 보고 s_tx_pos를 밀기 때문에, 전송을 시작하기
   * 전에 먼저 채워 둔다 (콜백이 먼저 도는 경우를 원천 차단).                */
  s_tx_chunk = n;
  s_tx_busy  = true;
  if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&s_tx_src[s_tx_pos], n) != HAL_OK)
  {
    /* 실패한 청크를 그냥 건너뛰면 프레임이 잘려 수신측 CRC 오류가 된다.
     * 몇 ms 뒤 같은 청크를 다시 밀면 지연만 생기고 데이터는 온전하다.       */
    s_tx_busy   = false;
    s_tx_chunk  = 0u;
    s_tx_gap_t0 = HAL_GetTick();
    if (++s_tx_retry > NILM_LINK_TX_RETRY_MAX)
    {
      s_tx_active = false;           /* 포기: 이 프레임은 버린다 */
    }
    return;
  }
  s_tx_retry = 0u;
}

static void tx_start(const uint8_t *p, uint16_t len)
{
  s_tx_src    = p;
  s_tx_len    = len;
  s_tx_pos    = 0u;
  s_tx_chunk  = 0u;
  s_tx_retry  = 0u;
  s_tx_active = true;
  s_tx_gap_t0 = HAL_GetTick() - NILM_LINK_TX_GAP_MS;   /* 첫 청크는 즉시 */
  tx_pump();
}

/* ========================================================================= */
/* 4) 접속 상태머신                                                           */
/* ========================================================================= */

typedef enum
{
  ST_ESC_QUIET = 0,  /* "+++" 앞의 침묵 구간 (투명모드 탈출 규약)        */
  ST_ESC_SEND,       /* "+++" 송신 후 대기                               */
  ST_PROBE,          /* "AT"  -> "OK"  (보레이트 탐색을 겸한다)          */
  ST_ECHO_OFF,       /* "ATE0" 에코 끄기                                 */
  ST_BAUD_REQ,       /* ESP 보레이트 상향 지시                           */
  ST_BAUD_APPLY,     /* STM32도 올린 뒤 "AT"로 확인                      */
  ST_CWMODE,         /* AT+CWMODE=1  (스테이션 모드)                     */
  ST_SLEEP,          /* AT+SLEEP=0   (슬립 금지 - 지연/유실 방지)        */
  ST_CIPCLOSE,       /* 남아 있을지 모르는 옛 소켓 정리                  */
  ST_JOIN,           /* AT+CWJAP  (핫스팟 접속)                          */
  ST_CIPMUX,         /* AT+CIPMUX=0  (단일 연결)                         */
  ST_CIPMODE,        /* AT+CIPMODE=1 (투명 전송 모드)                    */
  ST_CIPSTART,       /* AT+CIPSTART  (TCP 연결)                          */
  ST_CIPSEND,        /* AT+CIPSEND -> ">" 이후부터 투명                  */
  ST_UP,             /* 전송 중                                          */
  ST_WAIT_RETRY      /* 실패 후 재시도 대기                              */
} link_state_t;

static const char *const k_state_name[] =
{
  "ESC_QUIET", "ESC_SEND", "PROBE", "ECHO_OFF", "BAUD_REQ", "BAUD_APPLY",
  "CWMODE", "SLEEP", "CIPCLOSE", "JOIN", "CIPMUX", "CIPMODE",
  "CIPSTART", "CIPSEND", "UP", "WAIT_RETRY"
};

static link_state_t s_state;
static uint32_t     s_state_t0;      /* 현재 상태에 들어온 시각          */
static uint32_t     s_state_to;      /* 현재 상태의 타임아웃 [ms]        */
static char         s_cmd[96];       /* AT 명령 버퍼 (DMA가 읽어 간다)   */

static uint8_t      s_probe_n;       /* PROBE 재시도 횟수                */
static uint32_t     s_probe_baud0;   /* 이번 탐색을 시작한 보레이트      */
static bool         s_escape_sweep;  /* 보레이트마다 "+++"를 넣는 2차 스윕*/


static uint32_t     s_drop;          /* 못 보내고 버린 프레임 수         */
static uint32_t     s_reconnects;    /* 재접속 시도 횟수                 */
static uint32_t     s_baud_reprobe;  /* 다른 보레이트에서 찾은 횟수      */
static bool         s_wifi_joined;   /* Wi-Fi(AT+CWJAP) 접속 완료 여부   */
static uint8_t      s_idx_closed;    /* CLOSED 문자열 매처 위치          */
static uint8_t      s_idx_wifi_disc; /* WIFI DISCONNECT 문자열 매처 위치 */
static uint8_t      s_probe_curr_try;/* 현재 보레이트에서 AT 탐색 시도 수*/
static uint8_t      s_cipstart_fails;/* 연속 CIPSTART 실패 횟수          */

static volatile bool s_ack_seen;     /* 떠 있는 프레임의 ACK가 왔나      */
static volatile bool s_ack_alive;    /* 늦은/중복 ACK - 생존 신호만      */

/* ACK(0x06 + seq u32 LE) 조립용 슬라이딩 창.
 *
 * 상태머신 대신 마지막 5바이트를 늘 들고 다니며 맞춰 본다. ACK 방향으로
 * 바이트가 하나 유실돼도 다음 ACK에서 정렬이 저절로 돌아온다 - 고정 길이
 * 상태머신이었다면 한 번 어긋난 뒤 계속 어긋난다.
 * 오탐은 창 5바이트가 "0x06 + 지금 기다리는 seq"와 정확히 일치해야 하므로
 * 사실상 불가능하다(우연히 맞을 확률 2^-32).
 * ISR이 아니라 Poll(메인 컨텍스트)에서만 만지므로 volatile이 아니다.      */
static uint8_t s_ack_win[NILM_LINK_ACK_SIZE];

/* 송신 윈도우. 큐 본체는 아래 5)에 있지만 enter_state(ST_UP)가 여기를 먼저
 * 되돌려야 해서 앞에 선언한다.
 *
 * i번째 미확인 프레임은 큐의 s_q[(s_q_head + i) % QUEUE_N] 이다. 프레임을
 * 큐에서 빼지 않고 ACK를 받을 때까지 두므로 재전송용 별도 버퍼가 필요 없다.
 * head 는 "아직 확인 못 받은 가장 오래된 장"을 가리키고, 앞에서부터 연속으로
 * 확인된 만큼만 전진한다.                                                */
static uint8_t       s_win_n;        /* 전송했지만 확인 못 받은 장 수     */
static uint32_t      s_win_t0[NILM_LINK_WINDOW_N];    /* 각각 보낸 시각   */
static uint8_t       s_win_retry[NILM_LINK_WINDOW_N]; /* 각각 재전송 횟수 */
static bool          s_win_acked[NILM_LINK_WINDOW_N]; /* 확인 받았나      */
static uint32_t      s_last_start;   /* 마지막으로 새 장을 밀기 시작한 시각 */
static uint32_t      s_ack_t0;       /* 마지막으로 ACK를 받은 시각       */

static void enter_state(link_state_t st);
static void link_tx_pump(void);   /* 정의는 아래 5) 뒤 - Poll이 먼저 온다 */

/* 창 조작 함수들. 큐가 아래에 있어서 앞당겨 선언한다.                    */
static bool win_mark_acked(uint32_t seq); /* seq를 창에서 찾아 표시       */
static void win_drop_front(void);         /* 맨 앞을 들어내고 당긴다      */
static void win_reset(void);              /* 창을 비운다(재접속 시)       */

/* CubeMX가 USART1_TX용 GPDMA 채널을 PERIPH_TO_MEMORY + 주소증가 없음으로
 * 만들어 둔다(요청 방향과 소스 증가가 둘 다 틀렸다). 그대로 두면 같은
 * 바이트만 반복 송신된다. .ioc를 다시 생성해도 되돌아오므로 여기서 고친다.
 * (CxTR1/CxTR2는 HAL_DMA_Init 시점에만 쓰이므로 재초기화가 유일한 방법)     */
static HAL_StatusTypeDef fix_tx_dma_config(void)
{
  DMA_HandleTypeDef *h = huart1.hdmatx;
  if (h == NULL)
  {
    return HAL_ERROR;
  }
  if ((h->Init.Direction == DMA_MEMORY_TO_PERIPH) &&
      (h->Init.SrcInc    == DMA_SINC_INCREMENTED) &&
      (h->Init.DestInc   == DMA_DINC_FIXED))
  {
    return HAL_OK;                    /* 이미 올바르면 손대지 않는다 */
  }

  (void)HAL_DMA_Abort(h);
  (void)HAL_DMA_DeInit(h);

  h->Init.Request              = GPDMA1_REQUEST_USART1_TX;
  h->Init.BlkHWRequest         = DMA_BREQ_SINGLE_BURST;
  h->Init.Direction            = DMA_MEMORY_TO_PERIPH;
  h->Init.SrcInc               = DMA_SINC_INCREMENTED;   /* 메모리를 훑는다 */
  h->Init.DestInc              = DMA_DINC_FIXED;         /* TDR 고정        */
  h->Init.SrcDataWidth         = DMA_SRC_DATAWIDTH_BYTE;
  h->Init.DestDataWidth        = DMA_DEST_DATAWIDTH_BYTE;
  h->Init.Priority             = DMA_LOW_PRIORITY_LOW_WEIGHT;
  h->Init.SrcBurstLength       = 1;
  h->Init.DestBurstLength      = 1;
  h->Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT1;
  h->Init.TransferEventMode    = DMA_TCEM_BLOCK_TRANSFER;
  h->Init.Mode                 = DMA_NORMAL;

  if (HAL_DMA_Init(h) != HAL_OK)
  {
    return HAL_ERROR;
  }
  /* HAL_DMA_DeInit()이 Parent를 끊어 놓는다. 다시 이어 주지 않으면 전송
   * 완료 인터럽트가 UART 핸들을 못 찾아 TxCplt 콜백이 아예 안 온다
   * (= 첫 청크에서 펌프가 영원히 멈춘다).                                   */
  h->Parent = &huart1;

  return HAL_DMA_ConfigChannelAttributes(h, DMA_CHANNEL_NPRIV);
}

/* RX 핀(PB15)에 풀업을 건다.
 * CubeMX는 GPIO_NOPULL로 만든다. UART의 유휴 상태는 High라서, 상대가 안
 * 물려 있거나 전원이 없으면 이 핀은 그냥 떠 버린다. PB14(TX)가 바로 옆
 * 핀이라 뜬 입력은 우리 송신의 누화를 그대로 주워서, 실제로는 아무도
 * 없는데 "뭔가 받고 있다"는 착시를 만든다.
 * 풀업을 걸면 미연결 시 유휴 High로 고정되어 한 바이트도 안 들어온다
 * - 즉 rx가 0이면 "상대 없음"이 확실해진다.                              */
static void rx_pin_pullup(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  g.Pin       = GPIO_PIN_15;
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_PULLUP;
  g.Speed     = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF4_USART1;
  HAL_GPIO_Init(GPIOB, &g);
}

/* 수신이 끊기지 않도록 UART를 굳힌다.
 *  OverrunDisable      : CR3.OVRDIS=1. 넘쳐도 ORE 플래그를 안 세운다.
 *                        순환 DMA에서는 옛 바이트를 조용히 잃는 편이
 *                        옳다 - ORE가 서면 그 순간부터 수신이 아예
 *                        멈추고(RDR 갱신 중단) HAL이 채널을 내린다.
 *  DMADisableonRxError : CR3.DDRE=0. 수신 에러로 하드웨어가 DMA를
 *                        끄지 않게 한다.
 * 이 설정은 huart1.AdvancedInit에 남으므로, 이후 보레이트를 바꾸며
 * HAL_UART_Init을 다시 불러도 계속 적용된다.                              */
static HAL_StatusTypeDef uart_harden(void)
{
  huart1.AdvancedInit.AdvFeatureInit      = UART_ADVFEATURE_RXOVERRUNDISABLE_INIT |
                                            UART_ADVFEATURE_DMADISABLEONERROR_INIT;
  huart1.AdvancedInit.OverrunDisable      = UART_ADVFEATURE_OVERRUN_DISABLE;
  huart1.AdvancedInit.DMADisableonRxError = UART_ADVFEATURE_DMA_ENABLEONRXERROR;

  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    return HAL_ERROR;
  }
  /* HAL_UART_Init이 CR1의 FIFOEN을 지우므로 다시 넣는다 */
  (void)HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8);
  (void)HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8);
  (void)HAL_UARTEx_EnableFifoMode(&huart1);
  return HAL_OK;
}

/* USART1 보레이트 변경. 전송/수신을 정리하고 다시 세운다.
 * HAL_UART_Init()이 CR1의 FIFOEN을 지우므로 FIFO 설정을 다시 넣어야 한다.   */
static HAL_StatusTypeDef set_uart_baud(uint32_t baud)
{
  if (huart1.Init.BaudRate == baud)
  {
    return HAL_OK;
  }

  tx_abort();
  (void)HAL_UART_AbortReceive(&huart1);

  huart1.Init.BaudRate = baud;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    return HAL_ERROR;
  }
  (void)HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8);
  (void)HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8);
  (void)HAL_UARTEx_EnableFifoMode(&huart1);

  return rx_start();
}

/* 상태 진입: RX를 비우고 기대 응답을 세운 뒤 명령을 쏜다.                    */
static void enter_state(link_state_t st)
{
  s_state    = st;
  s_state_t0 = HAL_GetTick();
  s_state_to = 1000u;
  set_expect(NULL, NULL);

  tx_abort();            /* 이전 단계의 잔여 송신을 끊고 시작 */
  rx_flush();
  s_cmd[0] = '\0';

  switch (st)
  {
    case ST_ESC_QUIET:
      /* AT 펌웨어의 "+++" 규약은 앞뒤로 1초 이상의 침묵을 요구한다.
       * 짧게 잡으면 투명 모드에서 못 빠져나와 재접속이 통째로 실패한다.
       * 투명 모드가 아니었다면 아무 일도 안 일어나므로, 부팅 직후에도
       * 그냥 밟고 지나가는 편이 분기를 없애서 안전하다.                     */
      s_state_to = 1100u;
      break;

    case ST_ESC_SEND:
      /* CRLF를 붙이면 안 된다 (+++ 는 그 자체가 이스케이프 시퀀스) */
      (void)snprintf(s_cmd, sizeof(s_cmd), "+++");
      /* 상태 전이는 타임아웃으로만 한다 */
      s_state_to = 1200u;
      break;

    case ST_PROBE:
      /* 앞에 \r\n을 붙여 버퍼에 남아 있을 수 있는 "+++"나 쓰레기를 개행으로 끊어 낸다 */
      (void)snprintf(s_cmd, sizeof(s_cmd), "\r\nAT\r\n");
      set_expect("OK", NULL);
      s_state_to = 400u;
      break;

    case ST_ECHO_OFF:
      /* 에코를 끄면 응답 파싱이 단순해지고 UART 트래픽도 준다 */
      (void)snprintf(s_cmd, sizeof(s_cmd), "ATE0\r\n");
      set_expect("OK", NULL);
      s_state_to = 500u;
      break;

    case ST_BAUD_REQ:
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT+UART_CUR=%lu,8,1,0,0\r\n",
                     (unsigned long)NILM_LINK_BAUD_TARGET);
      set_expect("OK", "ERROR");
      s_state_to = 500u;
      break;

    case ST_BAUD_APPLY:
      /* 여기 오기 직전에 STM32 보레이트를 이미 바꿨다. 확인만 한다. */
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT\r\n");
      set_expect("OK", NULL);
      s_state_to = 500u;
      break;

    case ST_CWMODE:
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT+CWMODE=1\r\n");
      set_expect("OK", "ERROR");
      s_state_to = 1000u;
      break;

    case ST_SLEEP:
      /* 슬립이 켜져 있으면 응답 지연이 튀어 프레임이 유실된다 */
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT+SLEEP=0\r\n");
      set_expect("OK", "ERROR");
      s_state_to = 1000u;
      break;

    case ST_CIPCLOSE:
      /* 재접속 상황에서 ESP에 남아 있는 옛 소켓을 정리한다.
       * 연결이 없으면 ERROR가 오는데, 그건 정상이라 무시한다.               */
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT+CIPCLOSE\r\n");
      set_expect("OK", "ERROR");
      s_state_to = 1000u;
      break;

    case ST_JOIN:
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT+CWJAP=\"%s\",\"%s\"\r\n",
                     NILM_WIFI_SSID, NILM_WIFI_PASS);
      set_expect("OK", "FAIL");
      s_state_to = 20000u;            /* 핫스팟 스캔+DHCP까지 넉넉히 */
      break;

    case ST_CIPMUX:
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT+CIPMUX=0\r\n");
      set_expect("OK", "ERROR");
      s_state_to = 1000u;
      break;

    case ST_CIPMODE:
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT+CIPMODE=1\r\n");
      set_expect("OK", "ERROR");
      s_state_to = 1000u;
      break;

    case ST_CIPSTART:
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT+CIPSTART=\"TCP\",\"%s\",%d\r\n",
                     NILM_HOST_IP, (int)NILM_HOST_PORT);
      set_expect("OK", "ERROR");
      s_state_to = 10000u;            /* 수신기가 아직 안 떠 있을 수도 */
      break;

    case ST_CIPSEND:
      /* CIPMODE=1 상태의 AT+CIPSEND는 ">" 를 주고 투명 모드로 들어간다 */
      (void)snprintf(s_cmd, sizeof(s_cmd), "AT+CIPSEND\r\n");
      set_expect(">", "ERROR");
      s_state_to = 2000u;
      break;

    case ST_UP:
      /* 큐는 비우지 않는다 - 재접속 동안 쌓인 프레임을 그대로 이어서
       * 내보내야 데이터가 안 끊긴다. 전송 진행 상태만 되돌린다.          */
      s_ack_seen    = false;
      s_ack_alive   = false;
      /* 창만 비운다. 큐는 그대로 두므로 미확인이던 장들은 재접속 뒤 처음부터
       * 다시 나간다 - 프레임을 큐에서 빼지 않고 창으로만 관리하는 덕분에
       * 재접속으로 잃는 장이 없다.                                       */
      win_reset();
      /* 새 연결 진입 직후 ESP-01S가 투명 모드로 완전 전환될 수 있도록
       * 첫 프레임 송신 전 50ms 가드 딜레이를 부여한다. (재접속 첫 프레임 헤더 손상 방지) */
      s_last_start  = HAL_GetTick() - NILM_LINK_MIN_SEND_GAP_MS + 50u;
      s_ack_t0      = HAL_GetTick();
      /* 새 연결이므로 "경로가 막혀 있다"는 판정도 백지에서 시작한다.
       * 접속 절차 동안 조용했던 것을 정체로 오해해 첫 재전송을 막으면
       * 안 된다.                                                        */
      s_rx_t0       = HAL_GetTick();
      /* 새 연결이므로 ACK 조립 창은 버린다. 이전 연결의 꼬리 바이트가 남아
       * 엉뚱한 seq로 맞춰지는 것을 막는다.                               */
      memset(s_ack_win, 0, sizeof(s_ack_win));
      break;

    case ST_WAIT_RETRY:
      s_state_to = NILM_LINK_RETRY_MS;
      break;

    default:
      break;
  }

  if (s_cmd[0] != '\0')
  {
    tx_start((const uint8_t *)s_cmd, (uint16_t)strlen(s_cmd));
  }
}

#if (NILM_LINK_REQUIRE_ACK != 0)
/* 링크가 죽었다고 판단했을 때: 투명 모드를 빠져나와 처음부터 다시 */
static void link_lost(void)
{
  s_reconnects++;
  tx_abort();
  rx_flush();
  s_idx_closed = 0u;

  /* ESP-01S의 AT 명령어 버퍼 잔류물(\r\n 없는 텍스트 등)을 털기 위해 개행 송신 */
  static const uint8_t crlf[] = "\r\n";
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)crlf, 2u, 100u);

#if (NILM_LINK_ESP_AT_SETUP == 0)
  /* AT 절차를 우리가 안 하는 구성(투명 브리지 펌웨어)에서는 다시 밟을
   * 절차가 없다. 카운터만 세고 계속 송신한다.                              */
  enter_state(ST_UP);
#else
  enter_state(ST_ESC_QUIET);
#endif
}
#endif /* NILM_LINK_REQUIRE_ACK */

/* 하나씩 "AT"를 던져 응답하는 쪽을 찾는다.
 *   115200 : ESP-01S AT 펌웨어의 공장 기본값
 *   460800 : 우리가 AT+UART_CUR로 올려 둔 값이 ESP에 남아 있는 경우
 * 찾고 나면 어차피 목표 보레이트로 올리므로 어느 쪽에서 찾든 상관없다.
 *
 * ESP를 AT+UART_DEF(비휘발성)로 다른 속도에 고정해 둔 적이 있다면 그 값을
 * 여기 추가하면 된다 - 그 설정은 ESP 플래시에 남아 전원을 껐다 켜도,
 * STM32를 다시 구워도 안 지워진다. 흔한 후보: 9600, 57600, 38400.        */
static const uint32_t k_probe_bauds[] =
{
  115200u, 460800u
};
#define PROBE_BAUD_N  (sizeof(k_probe_bauds) / sizeof(k_probe_bauds[0]))

/* PROBE 실패 -> 다음 후보 보레이트로. 첫 시도는 "지금 보레이트"라서
 * (직전에 붙어 있던 값) 재접속이 빠르고, 그다음부터 목록을 훑는다.
 *
 * 목록을 한 바퀴 다 돌아도 못 찾으면 2차 스윕으로 넘어간다. 1차는
 * "AT"만 던지는 빠른 스윕(보레이트당 0.4초)이고, 2차는 보레이트마다
 * 침묵 -> "+++" -> 대기까지 온전히 밟는 느린 스윕(보레이트당 2.7초)이다.
 *
 * 2차가 필요한 이유: ESP가 AT+SAVETRANSLINK 등으로 부팅부터 투명모드에
 * 들어가 있으면 "AT"에 절대 응답하지 않는다. 빠져나오려면 "+++"를 보내야
 * 하는데 그 "+++"도 보레이트가 맞아야 먹힌다. 즉 탈출 시도 자체를 모든
 * 후보 속도에서 해 봐야 한다 - 한 속도에서 한 번 보내는 것으로는 절대
 * 못 빠져나온다.                                                          */
static void probe_retry(void)
{
  s_probe_curr_try++;
  if (s_probe_curr_try < 3u)
  {
    /* 현재 보레이트에서 \r\nAT\r\n 3회 시도 (버퍼 오염 시 보레이트 성급한 변경 방지) */
    enter_state(ST_PROBE);
    return;
  }
  s_probe_curr_try = 0u;

  s_probe_n++;
  if (s_probe_n > PROBE_BAUD_N)
  {
    if (!s_escape_sweep)
    {
      s_escape_sweep = true;         /* 1차 실패 -> 2차(탈출 포함)로 */
      s_probe_n      = 1u;
      (void)set_uart_baud(k_probe_bauds[0]);
      enter_state(ST_ESC_QUIET);
      return;
    }
    s_escape_sweep = false;          /* 2차까지 실패 -> 처음부터 다시 */
    enter_state(ST_WAIT_RETRY);
    return;
  }
  (void)set_uart_baud(k_probe_bauds[(s_probe_n - 1u) % PROBE_BAUD_N]);
  enter_state(s_escape_sweep ? ST_ESC_QUIET : ST_PROBE);
}

/* PROBE 성공 후 다음 단계 결정 */
static void after_probe(void)
{
  s_probe_curr_try = 0u;
  s_escape_sweep   = false;          /* 찾았으니 2차 스윕은 종료 */

  /* 시작할 때와 다른 보레이트에서 찾았다 = 그 사이 ESP가 리셋됐다는 뜻 */
  if (huart1.Init.BaudRate != s_probe_baud0)
  {
    s_baud_reprobe++;
  }
  enter_state(ST_ECHO_OFF);
}

static void after_echo_off(void)
{
#if (NILM_LINK_BAUD_TARGET != 0u)
  if (huart1.Init.BaudRate != NILM_LINK_BAUD_TARGET)
  {
    enter_state(ST_BAUD_REQ);
    return;
  }
#endif
  enter_state(ST_CWMODE);
}

/* ========================================================================= */
/* 5) 프레임 조립                                                             */
/* ========================================================================= */

/* --- 송신 큐 -------------------------------------------------------------
 * 조립이 끝난 프레임을 그대로 담는다. NILM_Result(약 4.6kB)가 아니라 와이어
 * 프레임(3213B)을 쌓는 편이 메모리가 덜 들고, 재전송할 때 다시 만들 필요도
 * 없다(같은 바이트를 그대로 다시 밀면 된다).
 * head = 다음에 보낼 것, tail = 다음에 채울 자리.                          */
static uint8_t  s_q[NILM_LINK_QUEUE_N][NILM_LINK_FRAME_SIZE];
static uint8_t  s_q_head;
static uint8_t  s_q_tail;
static uint8_t  s_q_count;
static uint8_t  s_q_peak;            /* 최대 적재량 (여유 확인용)          */

/* 지금 나가고 있는 프레임의 전용 사본.
 *
 * 예전에는 DMA가 큐 슬롯에서 직접 읽었다. 그래서 큐가 꽉 찼을 때 오래된 것을
 * 밀어내려면 그 슬롯이 DMA 발밑에서 바뀌지 않도록 tx_abort()로 전송을 끊어야
 * 했고, 그 결과 선로에 반쪽 프레임이 남아 수신기가 CRC 오류로 버렸다. 큐가
 * 차 있는 동안에는 0.5초마다 이 경로를 타므로 한 번 차면 스스로 유지되는
 * 고장이 됐다(실측: q=40/40 고정, drop 이 생산 속도 전부인 2개/초로 증가).
 *
 * 보낼 때 여기로 복사하면 DMA가 읽는 메모리가 큐와 분리되어, 전송 중에도
 * 축출이 안전하다. 비용은 3213바이트와 프레임당 memcpy 한 번이다.        */
static uint8_t  s_tx_frame[NILM_LINK_FRAME_SIZE];

static uint32_t s_resent;            /* 누적 재전송 수                     */

/* 프레임 안의 seq 위치: 헤더 5B 다음이 페이로드이고, 그 첫 필드가 seq다
 * (build_frame 의 NILM_WireSlow.seq). 수신기도 같은 자리를 읽는다.        */
#define NILM_LINK_SEQ_OFF        5u

/* 큐 슬롯 i(head 기준 상대 위치)의 seq */
static uint32_t q_seq_at(uint8_t i)
{
  const uint8_t *f = s_q[(s_q_head + i) % NILM_LINK_QUEUE_N];
  return ((uint32_t)f[NILM_LINK_SEQ_OFF])
       | ((uint32_t)f[NILM_LINK_SEQ_OFF + 1u] << 8)
       | ((uint32_t)f[NILM_LINK_SEQ_OFF + 2u] << 16)
       | ((uint32_t)f[NILM_LINK_SEQ_OFF + 3u] << 24);
}

static bool win_mark_acked(uint32_t seq)
{
  /* 창 안의 미확인분 중 이 seq 를 찾아 표시한다. 프레임마다 자기 seq 를
   * 실은 선택적 ACK 라서, 중간 것이 먼저 확인돼도 그것만 정확히 지운다
   * (누적 ACK 였다면 Go-Back-N 증폭을 걱정해야 했다).                     */
  for (uint8_t i = 0u; i < s_win_n; i++)
  {
    if (!s_win_acked[i] && (q_seq_at(i) == seq))
    {
      s_win_acked[i] = true;
      return true;
    }
  }
  return false;
}

/* 창의 맨 앞을 들어내고 뒤를 한 칸씩 당긴다(확인됐거나, 포기했거나, 큐에서
 * 축출됐을 때). 창 관리 배열과 큐 head 가 어긋나지 않게 하는 유일한 통로다. */
static void win_drop_front(void)
{
  if (s_win_n == 0u)
  {
    return;
  }
  for (uint8_t i = 1u; i < s_win_n; i++)
  {
    s_win_t0[i - 1u]    = s_win_t0[i];
    s_win_retry[i - 1u] = s_win_retry[i];
    s_win_acked[i - 1u] = s_win_acked[i];
  }
  s_win_n--;
}

static void win_reset(void)
{
  s_win_n = 0u;
  for (uint8_t i = 0u; i < NILM_LINK_WINDOW_N; i++)
  {
    s_win_t0[i]    = 0u;
    s_win_retry[i] = 0u;
    s_win_acked[i] = false;
  }
}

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

/* 도 -> 0.01도 int16. 값은 항상 ±180도로 wrap되어 오지만, NaN이나 상한
 * 초과가 들어와도 조용히 이상한 정수가 되지 않도록 막아 둔다.               */
static int16_t deg_to_cdeg(float deg)
{
  if (!(deg > -1.0e6f) || !(deg < 1.0e6f))      /* NaN도 여기서 걸린다 */
  {
    return 0;
  }
  float v = deg * 100.0f;
  if (v >  32767.0f) { v =  32767.0f; }
  if (v < -32768.0f) { v = -32768.0f; }
  return (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static void build_frame(const NILM_Result *r, uint8_t *dst)
{
  uint8_t *p = dst;

  /* --- 헤더 5B --- */
  p[0] = 0xA5u;
  p[1] = 0x5Au;
  p[2] = (uint8_t)NILM_LINK_PROTO_VER;
  p[3] = (uint8_t)(NILM_LINK_PAYLOAD_SIZE & 0xFFu);
  p[4] = (uint8_t)((NILM_LINK_PAYLOAD_SIZE >> 8) & 0xFFu);

  /* --- 공통부 86B --- */
  NILM_WireSlow s;
  s.seq     = r->seq;
  s.freq_hz = r->freq_hz;
  s.vrms    = r->vrms;
  s.thd_v   = r->thd_v;
  for (uint32_t h = 0u; h < NILM_HARMONICS; h++)
  {
    s.vh_rms[h]  = r->vh_rms[h + 1u];           /* DSP는 1..15로 색인 */
    s.vh_cdeg[h] = deg_to_cdeg(r->vh_deg[h + 1u]);
  }
  s.over_range_count = r->over_range_count;
  s.clip_volt_count  = r->clip_volt_count;
  s.range            = r->range;
  s.flags            = (uint8_t)((r->pll_locked        ? 0x01u : 0x00u) |
                                 (r->phase_cal_applied ? 0x02u : 0x00u));
  s.over_cycle_map   = r->over_cycle_map;
  /* 고차 전압 고조파(60초 창). DSP는 k=0..7 -> 17,19,...,31 로 색인한다 */
  for (uint32_t k = 0u; k < NILM_HARM_HI_N; k++)
  {
    s.vh_hi_rms[k]  = r->vh_hi_rms[k];
    s.vh_hi_cdeg[k] = deg_to_cdeg(r->vh_hi_deg[k]);
  }
  s.vh_hi_seq = r->vh_hi_seq;
  memcpy(&p[5], &s, sizeof(s));

  /* --- 주기별 104B x 30 --- */
  uint8_t *c = &p[5 + sizeof(NILM_WireSlow)];
  for (uint32_t k = 0u; k < NILM_DSP_AVG_BLOCKS; k++)
  {
    const NILM_CycleData *src = &r->cycles[k];
    NILM_WireCycle w;

    w.irms       = src->irms;
    w.p_w        = src->p_w;
    w.phase_cdeg = deg_to_cdeg(src->phase_deg);
    w.range      = src->range;
    w.over_count = src->over_count;
    for (uint32_t h = 0u; h < NILM_HARMONICS; h++)
    {
      w.ih_rms[h]  = src->ih_rms[h + 1u];
      w.ih_cdeg[h] = deg_to_cdeg(src->ih_deg[h + 1u]);
    }
    /* 예비 2바이트를 진단에 쓴다. 주기별 값이 아니라 "지금" 값이라 한 프레임
     * 안 30개가 모두 같다 - 시상수 1.6초짜리 오프셋을 보는 데는 프레임 주기
     * (0.5초) 해상도로 충분하다.                                           */
    w.off_low_q4 = NILM_GetOffsetLowQ4();

    memcpy(c, &w, sizeof(w));
    c += sizeof(w);
  }

  /* --- CRC16: ver 바이트부터 페이로드 끝까지 --- */
  uint16_t crc = crc16_ccitt(&p[2], 3u + NILM_LINK_PAYLOAD_SIZE);
  p[5u + NILM_LINK_PAYLOAD_SIZE]      = (uint8_t)(crc & 0xFFu);
  p[5u + NILM_LINK_PAYLOAD_SIZE + 1u] = (uint8_t)((crc >> 8) & 0xFFu);
}

/* ========================================================================= */
/* 공개 API                                                                   */
/* ========================================================================= */

HAL_StatusTypeDef NILM_Link_Init(void)
{
  s_drop           = 0u;
  s_reconnects     = 0u;
  s_baud_reprobe   = 0u;
  s_wifi_joined    = false;
  s_idx_closed     = 0u;
  s_idx_wifi_disc  = 0u;
  s_probe_curr_try = 0u;
  s_cipstart_fails = 0u;
  s_rx_total       = 0u;
  s_rx_t0          = HAL_GetTick();
  s_tx_total       = 0u;
  s_probe_n        = 0u;
  s_escape_sweep = false;
  s_probe_baud0  = huart1.Init.BaudRate;

  s_q_head       = 0u;
  s_q_tail       = 0u;
  s_q_count      = 0u;
  s_q_peak       = 0u;
  s_resent       = 0u;
  s_ack_t0       = HAL_GetTick();
  s_ack_seen     = false;
  s_ack_alive    = false;
  win_reset();
  s_last_start   = HAL_GetTick() - NILM_LINK_MIN_SEND_GAP_MS;
  memset(s_ack_win, 0, sizeof(s_ack_win));

  if (fix_tx_dma_config() != HAL_OK)
  {
    return HAL_ERROR;
  }
  rx_pin_pullup();
  if (uart_harden() != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (rx_start() != HAL_OK)
  {
    return HAL_ERROR;
  }

#if (NILM_LINK_ESP_AT_SETUP == 0)
  /* ESP에 투명 브리지 펌웨어가 올라가 있는 구성: 절차 없이 바로 송신 */
  enter_state(ST_UP);
#else
  enter_state(ST_ESC_QUIET);
#endif
  return HAL_OK;
}

void NILM_Link_Poll(void)
{
  rx_rearm_if_needed();

  /* 받은 바이트 소비: 투명 모드에서는 ACK만, 그 외에는 응답 매칭 */
  int b;
  while ((b = rx_get()) >= 0)
  {
    /* ESP-01S가 Wi-Fi 끊김 시 보낸 WIFI DISCONNECT 매칭 */
    static const char s_pat_wifi_disc[] = "WIFI DISCONNECT";
    s_idx_wifi_disc = adv(s_pat_wifi_disc, s_idx_wifi_disc, (uint8_t)b);
    if (s_pat_wifi_disc[s_idx_wifi_disc] == '\0')
    {
      s_idx_wifi_disc = 0u;
      s_wifi_joined   = false;
    }

    if (s_state == ST_UP)
    {
      /* ESP-01S가 TCP 끊김 시 보낸 CLOSED 문자열 매칭 (0ms 즉시 재연결) */
      static const char s_pat_closed[] = "CLOSED";
      s_idx_closed = adv(s_pat_closed, s_idx_closed, (uint8_t)b);
      if (s_pat_closed[s_idx_closed] == '\0')
      {
        s_idx_closed = 0u;
        link_lost();
        break;
      }

      /* 창을 한 칸 밀고 새 바이트를 끝에 넣는다 -> 늘 "마지막 5바이트" */
      for (uint32_t i = 0u; i < (NILM_LINK_ACK_SIZE - 1u); i++)
      {
        s_ack_win[i] = s_ack_win[i + 1u];
      }
      s_ack_win[NILM_LINK_ACK_SIZE - 1u] = (uint8_t)b;

      if (s_ack_win[0] == (uint8_t)NILM_LINK_ACK_BYTE)
      {
        uint32_t seq = ((uint32_t)s_ack_win[1])
                     | ((uint32_t)s_ack_win[2] << 8)
                     | ((uint32_t)s_ack_win[3] << 16)
                     | ((uint32_t)s_ack_win[4] << 24);

        /* 창 안의 미확인분 중 이 seq 를 찾아 표시한다. 못 찾으면(이미 뺀
         * 장에 대한 늦은 ACK, 또는 하트비트) 위의 생존 신호로만 쓰인다.  */
        if (win_mark_acked(seq))
        {
          s_ack_seen = true;
        }
        else
        {
          s_ack_alive = true;
        }
      }
    }
    else
    {
      match_byte((uint8_t)b);
    }
  }

  tx_pump();

  uint32_t elapsed = HAL_GetTick() - s_state_t0;
  bool     timeout = (elapsed >= s_state_to);

  switch (s_state)
  {
    case ST_ESC_QUIET:
      if (timeout) { enter_state(ST_ESC_SEND); }
      break;

    case ST_ESC_SEND:
      if (timeout)
      {
        /* 2차 스윕 중에는 probe_retry()가 후보 색인을 관리하므로 건드리면
         * 안 된다. 1회성 탈출(부팅/재접속 직후)일 때만 1차 스윕을 연다.   */
        if (!s_escape_sweep)
        {
          s_probe_n        = 0u;
          s_probe_baud0    = huart1.Init.BaudRate;
          s_probe_curr_try = 0u;
        }
        enter_state(ST_PROBE);
      }
      break;

    case ST_PROBE:
      if      (s_match == MATCH_OK) { after_probe(); }
      else if (timeout)             { probe_retry(); }
      break;

    case ST_ECHO_OFF:
      /* 에코 끄기는 실패해도 치명적이지 않다 - 그냥 진행한다 */
      if ((s_match == MATCH_OK) || timeout) { after_echo_off(); }
      break;

    case ST_BAUD_REQ:
      if (s_match == MATCH_OK)
      {
        /* ESP는 응답을 보낸 직후 새 보레이트로 갈아탄다. 잔여 바이트가
         * 다 나갈 시간을 조금 준 뒤 STM32도 따라 올린다.                    */
        if (elapsed < 30u) { break; }
        if (set_uart_baud(NILM_LINK_BAUD_TARGET) == HAL_OK)
        {
          enter_state(ST_BAUD_APPLY);
        }
        else
        {
          enter_state(ST_WAIT_RETRY);
        }
      }
      else if ((s_match == MATCH_ERR) || timeout)
      {
        /* 상향 실패: 115200 그대로 간다. 느리지만 동작은 한다.              */
        enter_state(ST_CWMODE);
      }
      break;

    case ST_BAUD_APPLY:
      if (s_match == MATCH_OK)
      {
        enter_state(ST_CWMODE);
      }
      else if (timeout)
      {
        /* 새 보레이트에서 응답이 없다 = 상향이 어긋났다. 원래대로 되돌리고
         * 처음부터 다시 (보레이트 탐색이 알아서 맞춰 준다).                 */
        (void)set_uart_baud(NILM_LINK_BAUD_BOOT);
        enter_state(ST_WAIT_RETRY);
      }
      break;

    case ST_CWMODE:
      if      (s_match == MATCH_OK)                 { enter_state(ST_SLEEP); }
      else if ((s_match == MATCH_ERR) || timeout)   { enter_state(ST_WAIT_RETRY); }
      break;

    case ST_SLEEP:
      /* 지원하지 않는 펌웨어도 있다 - 실패해도 진행 */
      if ((s_match != MATCH_NONE) || timeout) { enter_state(ST_CIPCLOSE); }
      break;

    case ST_CIPCLOSE:
      /* 열린 연결이 없으면 ERROR가 정상이다 - 어느 쪽이든 진행 */
      if ((s_match != MATCH_NONE) || timeout)
      {
        if (s_wifi_joined)
        {
          enter_state(ST_CIPMUX);   /* Wi-Fi가 유지되어 있으면 JOIN 생략 */
        }
        else
        {
          enter_state(ST_JOIN);
        }
      }
      break;

    case ST_JOIN:
      if (s_match == MATCH_OK)
      {
        s_wifi_joined    = true;
        s_cipstart_fails = 0u;
        enter_state(ST_CIPMUX);
      }
      else if ((s_match == MATCH_ERR) || timeout)
      {
        s_wifi_joined = false;
        enter_state(ST_WAIT_RETRY);
      }
      break;

    case ST_CIPMUX:
      if      (s_match == MATCH_OK)               { enter_state(ST_CIPMODE); }
      else if ((s_match == MATCH_ERR) || timeout) { enter_state(ST_WAIT_RETRY); }
      break;

    case ST_CIPMODE:
      if      (s_match == MATCH_OK)               { enter_state(ST_CIPSTART); }
      else if ((s_match == MATCH_ERR) || timeout) { enter_state(ST_WAIT_RETRY); }
      break;

    case ST_CIPSTART:
      if (s_match == MATCH_OK)
      {
        s_cipstart_fails = 0u;
        enter_state(ST_CIPSEND);
      }
      else if ((s_match == MATCH_ERR) || timeout)
      {
        /* 수신기가 아직 실행 안 되어 CIPSTART 실패 시, 연속 5회 이상(약 30초)
         * 반복 실패할 때만 Wi-Fi 스팸 방지를 위해 JOIN부터 다시 시도 */
        s_cipstart_fails++;
        if (s_cipstart_fails >= 5u)
        {
          s_wifi_joined = false;
        }
        enter_state(ST_WAIT_RETRY);
      }
      break;

    case ST_CIPSEND:
      if (s_match == MATCH_OK)
      {
        if (elapsed < 30u) { break; }  /* ESP 투명모드 진입 30ms 대기 */
        enter_state(ST_UP);
      }
      else if ((s_match == MATCH_ERR) || timeout)
      {
        enter_state(ST_WAIT_RETRY);
      }
      break;

    case ST_UP:
      /* 큐를 ACK 속도에 맞춰 내보낸다(끊김 판정도 그 안에서 한다).          */
      link_tx_pump();
      break;

    case ST_WAIT_RETRY:
      if (timeout)
      {
        s_reconnects++;
        enter_state(ST_ESC_QUIET);
      }
      break;

    default:
      enter_state(ST_WAIT_RETRY);
      break;
  }
}

void NILM_Link_SendResult(const NILM_Result *res)
{
  if (res == NULL)
  {
    return;
  }

  /* 링크가 내려가 있어도 큐에는 쌓아 둔다. 재접속에 몇 초가 걸리는데 그동안
   * 버리면 딱 그만큼 데이터에 구멍이 난다 - 큐가 그 구멍을 메운다.         */
  if (s_q_count >= NILM_LINK_QUEUE_N)
  {
    /* 큐 깊이(6초)를 넘는 장애다. 이때는 가장 오래된 것을 밀어내고 새 것을
     * 넣는다 = 항상 "최근 6초"를 들고 있는다.
     *
     * 반대로 새 것을 버리면 큐에 낡은 12장이 굳어 버린다. 실제로 그렇게
     * 만들었다가, 접속에 72초가 걸린 부팅에서 큐에는 72초 전 데이터만 남고
     * 그 사이 133장이 통째로 사라졌다. 게다가 링크가 붙자마자 그 낡은
     * 12장을 먼저 내보내느라 현재 데이터를 3초 더 잃었다.
     *
     * 나가고 있는 장은 s_tx_frame 에 복사돼 있으므로, 여기서 큐를 밀어내도
     * DMA가 읽는 메모리는 안전하다 - 예전처럼 tx_abort() 로 전송을 끊을
     * 필요가 없다. 그 tx_abort() 가 선로에 반쪽 프레임을 남겨 수신기가 CRC
     * 오류로 버리게 만들었고, 큐가 차 있는 동안 0.5초마다 반복되어 한 번
     * 차면 못 빠져나오는 고장이 됐었다.
     *
     * 밀어내는 것이 창 안의 미확인분이면 창도 같이 줄여야 한다. 버린 장의
     * ACK 는 영영 안 오므로, 창 베이스가 거기 붙어 있으면 다시는 안 열린다. */
    s_q_head = (uint8_t)((s_q_head + 1u) % NILM_LINK_QUEUE_N);
    s_q_count--;
    s_drop++;
    win_drop_front();
  }

  build_frame(res, s_q[s_q_tail]);
  s_q_tail = (uint8_t)((s_q_tail + 1u) % NILM_LINK_QUEUE_N);
  s_q_count++;
  if (s_q_count > s_q_peak)
  {
    s_q_peak = s_q_count;
  }
}

/* 큐를 ACK 속도에 맞춰 내보낸다. ST_UP인 동안 Poll이 매 회 호출한다.
 *
 * ESP 버퍼(2kB)가 프레임(3.2kB)보다 작아서, 이 함수의 유일한 목표는
 * "선로에 얹는 총량을 절대 늘리지 않는 것"이다. 세 겹으로 막는다:
 *   1) 창(W=2)      - ACK 없이 떠 있을 수 있는 장수 상한
 *   2) 페이싱(350ms) - 새 장이든 재전송이든 이 간격 안에 두 번 못 나간다
 *   3) 생존 확인     - 되돌아오는 길이 막힌 동안에는 재전송하지 않는다
 *
 * 2)와 3)이 없던 때가 이번 고장이었다. 재전송이 페이싱 밖에 있어서 정체
 * 구간의 부하가 6.4kB/s -> 13~19kB/s로 뛰었고, 이미 넘치던 ESP가 그만큼 더
 * 흘렸다. 한 장짜리 딸꾹질이 6장짜리 구멍(seq 194~199)이 된 경로다.       */
static void link_tx_pump(void)
{
  uint32_t now = HAL_GetTick();

  /* 늦게 온 ACK / 중복에 대한 ACK: 큐는 그대로 두고 생존 감시만 되돌린다.
   * 이것이 있어야 수신기가 중복에 응답해도 큐가 앞질러 나가지 않는다.     */
  if (s_ack_alive)
  {
    s_ack_alive = false;
    s_ack_t0    = now;
  }

  /* ACK 도착: 창에서 이미 표시했으므로 여기서는 생존 시각만 갱신한다.
   * 큐 전진은 아래 "연속 확인" 루프가 맡는다.                             */
  if (s_ack_seen)
  {
    s_ack_seen = false;
    s_ack_t0   = now;
  }

  /* 앞에서부터 연속으로 확인된 만큼 큐를 전진시킨다. 중간 것만 확인된 경우는
   * 그대로 두고, 앞의 것이 확인되거나 포기될 때 한꺼번에 빠진다.           */
  while ((s_win_n > 0u) && s_win_acked[0])
  {
    s_q_head = (uint8_t)((s_q_head + 1u) % NILM_LINK_QUEUE_N);
    s_q_count--;
    win_drop_front();
  }

#if (NILM_LINK_REQUIRE_ACK != 0)
  /* ACK가 아주 오래 없으면 링크 자체가 죽은 것이다(핫스팟 꺼짐/수신기 종료).
   * 큐는 그대로 두고 접속만 다시 밟는다 - 복구되면 이어서 나간다.          */
  if ((now - s_ack_t0) > NILM_LINK_DEAD_MS)
  {
    link_lost();
    return;
  }
#endif

  if (s_tx_active)
  {
    return;                       /* 아직 바이트가 나가는 중 */
  }

#if (NILM_LINK_REQUIRE_ACK != 0)
  /* 가장 오래된 미확인분이 타임아웃을 넘겼으면 그것부터 다시 민다.
   * 창을 열어도 재전송은 오래된 것 우선이라 순서가 유지된다.              */
  if ((s_win_n > 0u) && !s_win_acked[0] &&
      ((now - s_win_t0[0]) >= NILM_LINK_ACK_TIMEOUT_MS))
  {
    /* 아직 포기하지 않는 조건: 재전송 한도가 남았거나, 큐에 자리가 넉넉하다.
     * 시간이 아니라 자리로 판단한다 - 예전에는 한도(3초)를 넘기면 큐가 텅
     * 비어 있어도 그 자리에서 버려서, 20초를 버티라고 만든 큐가 쓰이지도
     * 못한 채 연속된 seq 뭉텅이가 사라졌다.                               */
    bool keep = (s_win_retry[0] < NILM_LINK_TX_RETRIES) ||
                (s_q_count < NILM_LINK_QUEUE_DROP_LEVEL);

    if (keep)
    {
      /* 재전송을 실제로 내보내도 되는가.
       *  - 되돌아오는 길이 살아 있어야 한다. 막힌 동안 3.2kB를 밀어 넣으면
       *    도착도 못 하면서 ESP 버퍼만 채워 뒤따르는 멀쩡한 프레임까지
       *    죽인다(이번 고장의 실제 증폭 경로다).
       *  - 재전송도 새 장과 같은 페이싱 예산을 쓴다. 예전에는 여기서
       *    s_last_start 를 갱신하지 않아, "재전송 3.2kB 직후 곧바로 새 장
       *    3.2kB"가 간격 없이 나갈 수 있었다.
       *  - 둘 다 아니어도 아주 오래 조용했으면 탐침 한 장은 내보낸다
       *    (안 보내면 ACK도 안 오는 데드락 방지).                        */
      uint32_t quiet   = now - s_rx_t0;
      uint32_t idle_tx = now - s_last_start;

      if (((quiet < NILM_LINK_RX_QUIET_MS) &&
           (idle_tx >= NILM_LINK_MIN_SEND_GAP_MS)) ||
          (idle_tx >= NILM_LINK_TX_PROBE_MS))
      {
        if (s_win_retry[0] < 0xFFu)
        {
          s_win_retry[0]++;
        }
        s_win_t0[0]  = now;
        s_last_start = now;          /* 재전송도 페이싱 예산에 포함 */
        s_resent++;
        memcpy(s_tx_frame, s_q[s_q_head], NILM_LINK_FRAME_SIZE);
        tx_start(s_tx_frame, (uint16_t)NILM_LINK_FRAME_SIZE);
      }
      /* 내보냈든 미뤘든, 맨 앞이 밀려 있는 동안에는 새 장을 얹지 않는다. */
      return;
    }

    /* 포기: 이 장은 버리고 창과 큐를 함께 전진시킨다. 창 베이스를 같이
     * 옮기지 않으면 영영 안 올 ACK를 기다리며 창이 다시 안 열린다.        */
    s_q_head = (uint8_t)((s_q_head + 1u) % NILM_LINK_QUEUE_N);
    s_q_count--;
    s_drop++;
    win_drop_front();
  }
#else
  /* ACK를 안 쓰는 구성: 나간 것은 그대로 확인된 것으로 본다. */
  while (s_win_n > 0u)
  {
    s_q_head = (uint8_t)((s_q_head + 1u) % NILM_LINK_QUEUE_N);
    s_q_count--;
    win_drop_front();
  }
#endif

  /* --- 새 장 내보내기 --------------------------------------------------
   * 창이 열려 있고, 큐에 아직 안 보낸 것이 있고, 송신 간격을 지켰을 때만.
   * 간격 제한이 없으면 밀린 ACK가 한꺼번에 도착했을 때 청크 페이싱 한계인
   * 5.3장/초로 몰아 보내 ESP 버퍼가 넘친다.                              */
  if (s_win_n >= NILM_LINK_WINDOW_N)
  {
    return;                       /* 창이 닫혔다 */
  }
  if (s_q_count <= s_win_n)
  {
    return;                       /* 안 보낸 것이 없다 */
  }
  if ((now - s_last_start) < NILM_LINK_MIN_SEND_GAP_MS)
  {
    return;                       /* 너무 빠르다 */
  }

  /* 큐에서 빼지 않고 사본만 만들어 보낸다. 원본은 ACK를 받을 때까지 남겨
   * 재전송에 쓰고, DMA는 사본을 읽으므로 축출이 전송을 건드리지 않는다.  */
  memcpy(s_tx_frame, s_q[(s_q_head + s_win_n) % NILM_LINK_QUEUE_N],
         NILM_LINK_FRAME_SIZE);
  s_win_t0[s_win_n]    = now;
  s_win_retry[s_win_n] = 0u;
  s_win_acked[s_win_n] = false;
  s_win_n++;
  s_last_start = now;

  tx_start(s_tx_frame, (uint16_t)NILM_LINK_FRAME_SIZE);
}

bool NILM_Link_IsUp(void)
{
  return (s_state == ST_UP);
}

uint32_t NILM_Link_GetDropCount(void)
{
  return s_drop;
}

uint32_t NILM_Link_GetReconnectCount(void)
{
  return s_reconnects;
}

uint32_t NILM_Link_GetBaudReprobeCount(void)
{
  return s_baud_reprobe;
}

uint32_t NILM_Link_GetBaud(void)
{
  return huart1.Init.BaudRate;
}

const char *NILM_Link_GetStateName(void)
{
  if ((uint32_t)s_state >= (sizeof(k_state_name) / sizeof(k_state_name[0])))
  {
    return "?";
  }
  return k_state_name[s_state];
}

uint32_t NILM_Link_GetRxTotal(void)
{
  return s_rx_total;
}


uint32_t NILM_Link_GetRxLost(void)
{
  return s_rx_lost;
}

uint32_t NILM_Link_GetQueueDepth(void)
{
  return s_q_count;
}

/* 큐에 있는 것 중 "이미 보냈고 ACK를 기다리는" 장 수.
 * 윈도우를 쓰면서 프레임을 보낼 때 큐에서 빼지 않게 됐으므로,
 * GetQueueDepth() 는 "대기 + 미확인"의 합이다. 둘을 나눠 봐야
 * 링크가 밀린 것인지(대기가 큼) ACK가 늦은 것인지(미확인이 큼) 갈린다.  */
uint32_t NILM_Link_GetInflight(void)
{
  return s_win_n;
}

uint32_t NILM_Link_GetQueuePeak(void)
{
  return s_q_peak;
}

uint32_t NILM_Link_GetResentCount(void)
{
  return s_resent;
}

uint32_t NILM_Link_GetTxTotal(void)
{
  return s_tx_total;
}

/* ========================================================================= */
/* HAL 콜백                                                                   */
/* ========================================================================= */

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    return;
  }
  s_tx_pos    = (uint16_t)(s_tx_pos + s_tx_chunk);
  s_tx_total += s_tx_chunk;
  s_tx_chunk  = 0u;
  s_tx_gap_t0 = HAL_GetTick();
  s_tx_busy   = false;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    return;
  }
  /* 수신은 이제 DMA를 안 쓰므로 여기 오는 건 사실상 송신 쪽 에러다.        */
  if (huart->gState != HAL_UART_STATE_BUSY_TX)
  {
    s_tx_busy = false;      /* 송신이 죽었으면 펌프를 풀어 준다 */
  }
}
