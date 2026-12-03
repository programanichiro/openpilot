#!/usr/bin/env python3
# トヨタのボディ ECU（0x750 サブアドレス 0x40）に KWP 0x30（InputOutputControlByLocalIdentifier）を送って、
# ドアロック以外のアクティブテスト（窓など）を探すためのスクリプト。
#
# 既知：ドアロック 40 05 30 11 00 80 00 00 / アンロック 40 05 30 11 00 40 00 00
#
# 使い方（openpilot を止め、P・イグニッション ON・窓の周りに人がいない状態で）：
#   verify      … 既知のアンロックを1回送って、ECU の応答の形を確かめる
#   probe       … 値をすべて 0 にして ID を 0x01〜0xFF まで送り、どの ID が受け付けられるかだけ見る
#   sweep       … 指定した ID で 1 ビットずつ送る。1 回ごとに Enter 待ちで、何が動いたかを入力して記録する
#   send        … 指定したバイト列を 1 回だけ送る
import argparse
import csv
import sys
import time
from subprocess import CalledProcessError, check_output

from opendbc.car.structs import CarParams
from panda import Panda

TX_ADDR = 0x750
RX_ADDR = 0x758
SUB_ADDR = 0x40
BUS = 0
KNOWN = {(0x11, 1, 0x80): "ドアロック", (0x11, 1, 0x40): "ドアアンロック"}  # (ID, 値の何バイト目, ビット)


def check_pandad_stopped():
  try:
    check_output(["pidof", "pandad"])
    print("pandad が動いています。openpilot を止めてから実行してください（中止）")
    sys.exit(1)
  except CalledProcessError as e:
    if e.returncode != 1:
      raise


def build(local_id: int, payload: list[int]) -> bytes:
  # payload は 0x30・ID の後ろに続く値（例：ドアロックは [0x00, 0x80, 0x00]）
  body = [0x30, local_id, *payload]
  dat = bytes([SUB_ADDR, len(body), *body])
  return dat.ljust(8, b"\x00")


def send_and_listen(p: Panda, dat: bytes, wait: float = 0.5) -> list[bytes]:
  p.can_clear(0xFFFF)
  p.can_send(TX_ADDR, dat, BUS)
  resp = []
  end = time.monotonic() + wait
  while time.monotonic() < end:
    for addr, data, bus in p.can_recv():
      if addr == RX_ADDR and bus == BUS:
        resp.append(bytes(data))
    time.sleep(0.01)
  return resp


def describe(resp: list[bytes]) -> str:
  if not resp:
    return "応答なし"
  out = []
  for r in resp:
    s = r.hex(" ")
    # 応答の 3 バイト目以降が SID。0x70 = 肯定、0x7F = 否定（最後のコードが理由）
    if 0x70 in r[1:4]:
      s += "  [肯定]"
    elif 0x7F in r[1:4]:
      s += "  [否定]"
    out.append(s)
  return " / ".join(out)


def main():
  ap = argparse.ArgumentParser()
  sub = ap.add_subparsers(dest="cmd", required=True)
  sub.add_parser("verify")
  sub.add_parser("probe")
  sw = sub.add_parser("sweep")
  sw.add_argument("id", type=lambda x: int(x, 0))
  sw.add_argument("--len", type=int, default=3, help="ID の後ろの値のバイト数（ドアロックは 3）")
  sw.add_argument("--log", default="/data/ichiro_body_sweep.csv")
  sd = sub.add_parser("send")
  sd.add_argument("id", type=lambda x: int(x, 0))
  sd.add_argument("payload", nargs="+", type=lambda x: int(x, 0))
  args = ap.parse_args()

  check_pandad_stopped()
  p = Panda()
  p.set_safety_mode(CarParams.SafetyModel.elm327)

  if args.cmd == "verify":
    dat = build(0x11, [0x00, 0x40, 0x00])
    print("送信", dat.hex(" "), "（アンロック）")
    print("応答", describe(send_and_listen(p, dat)))

  elif args.cmd == "probe":
    # 値がすべて 0 なら何も動かさない想定。それでも念のため 1 つずつ間を空ける
    for i in range(0x01, 0x100):
      resp = send_and_listen(p, build(i, [0x00, 0x00, 0x00]), wait=0.3)
      if resp:
        print(f"ID 0x{i:02X}: {describe(resp)}")
    print("probe 終了")

  elif args.cmd == "sweep":
    with open(args.log, "a", newline="") as f:
      w = csv.writer(f)
      for byte_idx in range(1, args.len):  # 先頭（制御オプション）は 0 のまま
        for bit in range(8):
          val = 1 << bit
          if (args.id, byte_idx, val) in KNOWN:
            continue
          payload = [0x00] * args.len
          payload[byte_idx] = val
          dat = build(args.id, payload)
          input(f"\nEnter で送信 → {dat.hex(' ')}（Ctrl+C で中止）")
          resp = describe(send_and_listen(p, dat, wait=1.0))
          print("応答", resp)
          note = input("何が動いた？（なければ Enter）> ")
          w.writerow([time.strftime("%F %T"), dat.hex(" "), resp, note])
          f.flush()

  elif args.cmd == "send":
    dat = build(args.id, args.payload)
    print("送信", dat.hex(" "))
    print("応答", describe(send_and_listen(p, dat, wait=1.0)))


if __name__ == "__main__":
  main()
