#!/usr/bin/env python3
"""
NILM WiFi 수신기 (노트북 쪽) - 프로토콜 v3
==========================================
STM32 -> ESP-01S 가 TCP 클라이언트로 접속해 오는 것을 받아주는 서버.
펌웨어의 nilm_link.c 프레임 형식(v3)과 1:1로 맞춰져 있다.

v3 페이로드 = 공통/평균부(SLOW, 86B) + 주기별 데이터(CYCLE, 104B) x 30
  - SLOW : 0.5초 평균 (주파수, Vrms, 전압 THD/고조파, 플래그)
           + over_cycle_map: 측정범위 초과(두 전류 경로 모두 클리핑)가
             발생한 주기를 표시하는 30비트 비트맵
  - CYCLE: 계통 1주기(1/60초)마다의 전류 고조파 15차 rms/위상, P, Irms,
           위상차, 범위초과 샘플 수 - 평균 없이 그대로 전송된 데이터

사용법:
    python nilm_receiver.py                  # 콘솔 요약 출력만
    python nilm_receiver.py --csv log.csv    # 주기별 데이터 전부 CSV 저장
    python nilm_receiver.py --port 5000      # 포트 변경 (기본 5000)

주의: 노트북 방화벽에서 해당 포트의 인바운드 TCP를 허용해야 하고,
      펌웨어 nilm_link.h의 NILM_HOST_IP가 이 노트북의 IP여야 한다.

프레임: [A5 5A] [ver=03] [len u16 LE] [payload] [CRC16 LE]
        CRC16-CCITT(0x1021, init 0xFFFF), ver부터 payload 끝까지.
"""
import argparse
import csv
import socket
import struct
import sys
import time

MAGIC = b"\xa5\x5a"
ACK = b"\x06"            # 프레임 정상 수신 시 보드로 되돌리는 생존 신호
PROTO_VER = 3
HARMONICS = 15
CYCLES = 30
STALE_TIMEOUT = 5.0      # 이 시간 동안 무수신이면 죽은 연결로 보고 끊는다

# nilm_link.h 의 NILM_WireSlow / NILM_WireCycle 과 동일 배치 (LE, packed)
SLOW_FMT = "<I3f15fHHBBI"         # seq, freq, vrms, thd_v, vh[15], ovr, clip,
SLOW_SIZE = struct.calcsize(SLOW_FMT)      # range, flags, over_map  ( = 86 )
CYC_FMT = "<ffhBB15f15hH"         # irms, p_w, phase_cdeg, range, over, ih[15], ihdeg[15], rsvd
CYC_SIZE = struct.calcsize(CYC_FMT)        # = 104
PAYLOAD_SIZE = SLOW_SIZE + CYCLES * CYC_SIZE


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def parse_payload(payload: bytes) -> dict:
    s = struct.unpack(SLOW_FMT, payload[:SLOW_SIZE])
    d = {
        "seq": s[0], "freq_hz": s[1], "vrms": s[2], "thd_v": s[3],
        "vh_rms": s[4:4 + HARMONICS],
        "over_range": s[4 + HARMONICS],
        "clip_volt": s[5 + HARMONICS],
        "range": s[6 + HARMONICS],
        "flags": s[7 + HARMONICS],
        "over_map": s[8 + HARMONICS],
    }
    d["pll_locked"] = bool(d["flags"] & 0x01)
    d["cal_applied"] = bool(d["flags"] & 0x02)
    # 비트맵 -> 클리핑(측정범위 초과)이 발생한 주기 인덱스 목록
    d["over_cycles"] = [i for i in range(CYCLES) if d["over_map"] & (1 << i)]

    cycles = []
    off = SLOW_SIZE
    for _ in range(CYCLES):
        c = struct.unpack(CYC_FMT, payload[off:off + CYC_SIZE])
        cycles.append({
            "irms": c[0], "p_w": c[1],
            "phase_deg": c[2] / 100.0,          # 0.01도 -> 도
            "range": c[3], "over": c[4],
            "ih_rms": c[5:5 + HARMONICS],
            "ih_deg": [x / 100.0 for x in c[5 + HARMONICS:5 + 2 * HARMONICS]],
        })
        off += CYC_SIZE
    d["cycles"] = cycles
    return d


def frame_stream(conn: socket.socket):
    """소켓 바이트 스트림에서 유효한 프레임의 payload만 뽑아 yield."""
    buf = b""
    conn.settimeout(1.0)
    t_last = time.time()
    while True:
        try:
            chunk = conn.recv(8192)
        except socket.timeout:
            # 핫스팟이 끊기면 이쪽 소켓은 FIN/RST를 못 받아 살아있는 것처럼
            # 남는다. 그동안 보드는 이미 새 연결을 걸어 두므로, 낡은 소켓을
            # 제때 버려야 재접속을 받아들일 수 있다.
            if time.time() - t_last > STALE_TIMEOUT:
                print(f"[-] {STALE_TIMEOUT:.0f}초간 수신 없음 - 연결을 끊습니다.")
                return
            continue
        if not chunk:
            return                      # 연결 종료
        t_last = time.time()
        buf += chunk
        while True:
            idx = buf.find(MAGIC)
            if idx < 0:                 # 매직 없음: 꼬리 1바이트만 남기고 버림
                buf = buf[-1:]
                break
            buf = buf[idx:]             # 매직 앞 쓰레기 제거
            if len(buf) < 5:
                break                   # 헤더가 아직 다 안 옴
            ver = buf[2]
            length = buf[3] | (buf[4] << 8)
            total = 5 + length + 2
            if ver != PROTO_VER or length != PAYLOAD_SIZE:
                buf = buf[2:]           # 형식 불일치: 다음 매직부터 재탐색
                continue
            if len(buf) < total:
                break                   # 본문이 아직 다 안 옴
            frame, buf = buf[:total], buf[total:]
            crc_rx = frame[-2] | (frame[-1] << 8)
            if crc16_ccitt(frame[2:-2]) == crc_rx:
                # ACK 회신: 펌웨어가 링크 생존 확인에 사용한다.
                # 연속 4회(2초) 못 받으면 보드가 자동으로 재접속을 시작하므로
                # 이 응답을 빼면 안 된다.
                try:
                    conn.sendall(ACK)
                except OSError:
                    return          # 소켓이 죽음 -> 재접속 대기로
                yield frame[5:-2]
            # CRC 불일치면 조용히 버리고 다음 매직부터 재동기


def main():
    ap = argparse.ArgumentParser(description="NILM WiFi receiver (proto v2)")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--csv", metavar="FILE", help="CSV 로그 파일 경로 (주기별 1행)")
    args = ap.parse_args()

    writer = None
    if args.csv:
        fcsv = open(args.csv, "a", newline="")
        writer = csv.writer(fcsv)
        if fcsv.tell() == 0:            # 새 파일이면 헤더 기록
            writer.writerow(
                ["time", "seq", "cycle", "freq_hz", "vrms",
                 "irms", "p_w", "phase_deg", "range", "over",
                 "locked", "cal", "thd_v"]
                + [f"ih{h}" for h in range(1, HARMONICS + 1)]
                + [f"ihdeg{h}" for h in range(1, HARMONICS + 1)]
                + [f"vh{h}" for h in range(1, HARMONICS + 1)])

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", args.port))
    srv.listen(1)
    print(f"listening on 0.0.0.0:{args.port} ... (Ctrl+C to quit)")

    while True:
        conn, addr = srv.accept()
        print(f"connected from {addr[0]}:{addr[1]}")
        try:
            for payload in frame_stream(conn):
                d = parse_payload(payload)
                cyc = d["cycles"]
                p_list = [c["p_w"] for c in cyc]
                # 측정범위 초과가 발생한 주기가 있으면 경고 표시를 붙인다
                clip_msg = ""
                if d["over_cycles"]:
                    idx = ",".join(str(i) for i in d["over_cycles"])
                    clip_msg = f"  !! OVER-RANGE @cycle[{idx}]"
                # 콘솔에는 0.5초 요약 한 줄 (주기별 상세는 CSV에)
                print(f"#{d['seq']:06d} f={d['freq_hz']:7.3f}Hz"
                      f"{'L' if d['pll_locked'] else 'u'} "
                      f"V={d['vrms']:6.1f} "
                      f"P={sum(p_list) / len(p_list):8.2f}W "
                      f"(min {min(p_list):.1f} / max {max(p_list):.1f}) "
                      f"I1={cyc[-1]['ih_rms'][0]:8.4f}A "
                      f"ph={cyc[-1]['phase_deg']:7.2f}deg "
                      f"rng={'HIGH' if d['range'] else 'LOW'}"
                      f"{'*' if d['cal_applied'] else ''}"
                      f"{clip_msg}")
                if writer:
                    now = time.strftime("%Y-%m-%d %H:%M:%S")
                    for i, c in enumerate(cyc):
                        writer.writerow(
                            [now, d["seq"], i, f"{d['freq_hz']:.4f}",
                             f"{d['vrms']:.2f}", f"{c['irms']:.5f}",
                             f"{c['p_w']:.3f}", f"{c['phase_deg']:.2f}",
                             c["range"], c["over"],
                             int(d["pll_locked"]), int(d["cal_applied"]),
                             f"{d['thd_v']:.4f}"]
                            + [f"{x:.5f}" for x in c["ih_rms"]]
                            + [f"{x:.2f}" for x in c["ih_deg"]]
                            + [f"{x:.4f}" for x in d["vh_rms"]])
        except (ConnectionResetError, BrokenPipeError):
            pass
        finally:
            conn.close()
            print("disconnected, waiting for reconnect...")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
