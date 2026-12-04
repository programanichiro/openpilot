#!/usr/bin/env python3
# トヨタのボディ ECU（0x750 サブアドレス 0x40）に KWP 0x30（InputOutputControlByLocalIdentifier）を送って、
# ドアロック以外のアクティブテスト（窓など）を探すためのスクリプト。
#
# 既知：ドアロック 40 05 30 11 00 80 00 00 / アンロック 40 05 30 11 00 40 00 00 / バックドアを開ける 40 05 30 11 00 00 80 00
# ID 0x11 の値は 3 バイト固定（4 バイトは 7F 30 12 で否定）。サブアドレス 0x40 が受け付ける ID は 0x11 だけ
#
# 窓（2026-12-04 にプリウス TSS2 で確認）：サブアドレス 0x90 運転席 / 0x91 助手席 / 0x92 右後ろ / 0x93 左後ろ、ID 0x01、値は 2 バイト
#   NN 04 30 01 00 40 00 00 … 全開
#   NN 04 30 01 00 80 00 00 … 全閉（挟み込むと反転して下がる。P で窓閉めはこれを使う）
#   NN 04 30 01 00 20 00 00 … これも閉まる。0x80 との違いは分かっていない
#   0x01〜0x10 のビットは否定。3 バイトの値では全 ID が 7F 30 12（長さ違い）
# 0x750 は処理中の 1 件と待ちの 1 件しか持てず、待ちは次の命令で上書きされる。窓 1 枚の処理は 77〜107 ms なので、
# 続けて送るときは 0.13 秒以上空ける（10 ms 間隔では最後の 1 枚、30 ms 間隔では助手席が消えた）
#
# scan で返事をしたサブアドレス：0x0C 0x40 0x41 0x42 0x67 0x69 0x70 0x7B 0x90〜0x93 0xB0 0xB5 0xC7 0xD3 0xE9 0xEB 0xEC（肯定）、
#   0x0F 0x6D 0x79 0x7A 0x7C（7F 3E 13）。窓とドアロック以外は未調査
#
# ロックを送って試すときは、最後にアンロックで戻すこと。エンジンをかけたまま締め出されかけた
#
# 使い方（openpilot を止め、P・イグニッション ON・窓の周りに人がいない状態で）：
#   verify      … 既知のアンロックを1回送って、ECU の応答の形を確かめる
#   probe       … 値をすべて 0 にして ID を 0x01〜0xFF まで送り、どの ID が受け付けられるかだけ見る（--lens で値の長さを変える。0x12 以外だけ表示）
#   sweep       … 指定した ID で 1 ビットずつ送る。1 回ごとに Enter 待ちで、何が動いたかを入力して記録する
#   send        … 指定したバイト列を 1 回だけ送る
#   scan        … サブアドレス 0x00〜0xFF に TesterPresent（何も動かさない問い合わせ）を送り、返事をする ECU を一覧にする
#   listen      … 何も送らずに全バスを聞く。最初の数秒で平常時の ID と中身を覚え、その後は新しい ID か中身が変わったものだけ出す
#                 （電源 OFF でキーリモコンを押したとき、C4 から見えるバスに何が流れるかを探す）
#   --sub 0xNN  … 送り先のサブアドレス（既定 0x40）。scan で見つけた ECU に probe・sweep・send するときに使う
import argparse
import csv
import select
import sys
import time
from subprocess import CalledProcessError, check_output

from opendbc.car.structs import CarParams
from panda import Panda

TX_ADDR = 0x750
RX_ADDR = 0x758
SUB_ADDR = 0x40
BUS = 0
KNOWN = {(0x11, 1, 0x80): "ドアロック", (0x11, 1, 0x40): "ドアアンロック", (0x11, 2, 0x80): "バックドアを開ける"}  # (ID, 値の何バイト目, ビット)


def check_pandad_stopped():
  try:
    check_output(["pidof", "pandad"])
    print("pandad が動いています。openpilot を止めてから実行してください（中止）")
    sys.exit(1)
  except CalledProcessError as e:
    if e.returncode != 1:
      raise


def build(local_id: int, payload: list[int], sub: int = SUB_ADDR) -> bytes:
  # payload は 0x30・ID の後ろに続く値（例：ドアロックは [0x00, 0x80, 0x00]）
  return build_raw([0x30, local_id, *payload], sub)


def build_raw(body: list[int], sub: int = SUB_ADDR) -> bytes:
  dat = bytes([sub, len(body), *body])
  return dat.ljust(8, b"\x00")


def send_and_listen(p: Panda, dat: bytes, wait: float = 0.5) -> list[bytes]:
  p.can_clear(0xFFFF)
  p.can_send(TX_ADDR, dat, BUS)
  resp = []
  end = time.monotonic() + wait
  while time.monotonic() < end:
    for addr, data, bus in p.can_recv():
      # 応答の先頭はサブアドレス。送った相手からの返事だけを拾う
      if addr == RX_ADDR and bus == BUS and len(data) > 0 and data[0] == dat[0]:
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
    if 0x70 in r[1:4] or 0x7E in r[1:4]:  # 0x7E は TesterPresent の肯定
      s += "  [肯定]"
    elif 0x7F in r[1:4]:
      s += "  [否定]"
    out.append(s)
  return " / ".join(out)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--sub", type=lambda x: int(x, 0), default=SUB_ADDR, help="送り先のサブアドレス（既定 0x40）")
  sub = ap.add_subparsers(dest="cmd", required=True)
  sub.add_parser("verify")
  sub.add_parser("scan")
  pr = sub.add_parser("probe")
  pr.add_argument("--lens", default="3", help="ID の後ろの値のバイト数。カンマ区切りで複数（例 0,1,2,4）。0x12 は長さ違いでも返るため")
  sw = sub.add_parser("sweep")
  sw.add_argument("id", type=lambda x: int(x, 0))
  sw.add_argument("--len", type=int, default=3, help="ID の後ろの値のバイト数（ドアロックは 3）")
  sw.add_argument("--log", default="/data/ichiro_body_sweep.csv")
  ls = sub.add_parser("listen")
  ls.add_argument("--base", type=float, default=5.0, help="平常時として覚える秒数")
  ls.add_argument("--log", default="/data/ichiro_body_listen.csv")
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

  elif args.cmd == "scan":
    # KWP の TesterPresent（0x3E）。何も動かさず、ECU がいれば 7E（肯定）か 7F 3E（否定）を返す
    for s in range(0x100):
      resp = send_and_listen(p, build_raw([0x3E], s), wait=0.2)
      if resp:
        print(f"サブアドレス 0x{s:02X}: {describe(resp)}")
    print("scan 終了")

  elif args.cmd == "probe":
    # 値がすべて 0 なら何も動かさない想定。それでも念のため 1 つずつ間を空ける
    lens = [int(x) for x in args.lens.split(",")]
    for i in range(0x01, 0x100):
      for n in lens:
        resp = send_and_listen(p, build(i, [0x00] * n, args.sub), wait=0.3)
        # 長さ違いの 0x12 は並ぶだけなので、0x12 以外（肯定や別の理由の否定）だけを出す
        if resp and not all(r[1:5] == bytes([0x03, 0x7F, 0x30, 0x12]) for r in resp):
          print(f"ID 0x{i:02X} 長さ{n}: {describe(resp)}")
    print("probe 終了")

  elif args.cmd == "sweep":
    with open(args.log, "a", newline="") as f:
      w = csv.writer(f)
      for byte_idx in range(1, args.len):  # 先頭（制御オプション）は 0 のまま
        for bit in range(8):
          val = 1 << bit
          if args.sub == SUB_ADDR and (args.id, byte_idx, val) in KNOWN:
            continue
          payload = [0x00] * args.len
          payload[byte_idx] = val
          dat = build(args.id, payload, args.sub)
          input(f"\nEnter で送信 → {dat.hex(' ')}（Ctrl+C で中止）")
          resp = describe(send_and_listen(p, dat, wait=1.0))
          print("応答", resp)
          note = input("何が動いた？（なければ Enter）> ")
          w.writerow([time.strftime("%F %T"), dat.hex(" "), resp, note])
          f.flush()

  elif args.cmd == "listen":
    # 電源 OFF だと panda が省電力で CAN を止めていることがあるので解除する
    p.set_power_save(False)
    p.can_clear(0xFFFF)
    seen: dict[tuple[int, int], set[bytes]] = {}
    print(f"{args.base} 秒、平常時を記録します。リモコンには触らないでください")
    end = time.monotonic() + args.base
    while time.monotonic() < end:
      for addr, data, bus in p.can_recv():
        seen.setdefault((bus, addr), set()).add(bytes(data))
      time.sleep(0.005)
    print(f"平常時に流れていた ID：{len(seen)} 個" + ("（何も流れていない）" if not seen else ""))
    print("リモコンを操作してください。操作の前に Enter を押すと区切り線が入ります（Ctrl+C で終了）")
    t0 = time.monotonic()
    with open(args.log, "a", newline="") as f:
      w = csv.writer(f)
      try:
        while True:
          for addr, data, bus in p.can_recv():
            d = bytes(data)
            if d in seen.get((bus, addr), ()):
              continue
            seen.setdefault((bus, addr), set()).add(d)
            line = f"{time.monotonic() - t0:8.2f}  bus{bus}  0x{addr:03X}  {d.hex(' ')}"
            print(line)
            w.writerow([time.strftime("%F %T"), bus, f"0x{addr:03X}", d.hex(" ")])
            f.flush()
          if select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            print("-" * 40)
          time.sleep(0.005)
      except KeyboardInterrupt:
        print("listen 終了")

  elif args.cmd == "send":
    dat = build(args.id, args.payload, args.sub)
    print("送信", dat.hex(" "))
    print("応答", describe(send_and_listen(p, dat, wait=1.0)))


if __name__ == "__main__":
  main()
