#!/usr/bin/env python3
# AGNOS 20.7 以降用。モデムの電源・接続（USB Ethernet）・経路・状態の書き出しは AGNOS の modem.service（純正の modem.py）に任せ、
# ここでは APN の認証（PAP/CHAP）だけをモデムに書き込む。モデムは書き込んだ認証を覚えていて、自分で接続するとき（qcautoconnect）に使う。
# 純正の modem.py には認証の設定が無いので、認証付きの SIM はこれが無いとつながらない。
#
# 20.6 までは純正の modem.service を止めて PPP を自前で動かしていたが、20.7 で PPP（ppp パッケージ）と lte.service が消え、
# 純正を止めるとモデムの電源も切れるようになったので、この形にした。
import csv
import fcntl
import hashlib
import json
import logging
import os
import select
import signal
import subprocess
import termios
import time

from contextlib import contextmanager

from openpilot.common.params import Params

logging.basicConfig(
  level=logging.INFO,
  format="%(asctime)s.%(msecs)03d %(levelname)-7s ichiro_modem: %(message)s",
  datefmt="%H:%M:%S",
)
logger = logging.getLogger("ichiro_modem")

AGNOS_MODEM_SERVICE = "modem"
AT_PORT = "/dev/modem_at0"  # 純正の modem.py が AT に答えるポートへ張るリンク
AT_LOCK = "/dev/shm/modem.lock"  # 純正の modem.py・LPA と共有。持っている間は純正は AT を送らない
STATE_PATH = "/dev/shm/modem"  # 純正の modem.py が書く状態
# 書き込んだ認証の控え。パスワードが読み返せないモデムでも、同じ値を書くたびにリセットしないため
APPLIED_PATH = "/data/ichiro_modem_auth_applied"

DIAL_CID = 1
AUTH_PROTOCOLS = {0: "none", 1: "pap", 2: "chap"}
LOOP_INTERVAL = 5.0
# つながっていないときに、モデムの認証が合っているかを読み返す間隔。AT のやりとりはモデムの USB を起こすので、つながっている間はしない
RECHECK_INTERVAL = 60.0


def _resolve_auth(auth: str, user: str, password: str) -> tuple[int, str, str] | None:
  if not auth:
    return None
  if auth == "none":
    return 0, "", ""
  if auth not in ("chap", "pap"):
    raise ValueError("GsmAuth not understood")
  for field, value in (("GsmUsername", user), ("GsmPassword", password)):
    if any(not 0x21 <= ord(c) <= 0x7e or c in '"\\,' for c in value):
      raise ValueError(f"{field} rejected (unsupported character)")
    if len(value) > 64:  # validated ASCII, so bytes equal characters
      raise ValueError(f"{field} rejected (more than 64 bytes)")
  return (1 if auth == "pap" else 2), user, password


# _serial_port と _read_line は純正の modem.py（AGNOS 20.7）からそのまま
@contextmanager
def _serial_port(port: str, baudrate: int, flags: int = 0):
  fd = os.open(port, os.O_RDWR | os.O_NOCTTY | flags)
  try:
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
    attrs[3] = 0
    attrs[4] = attrs[5] = getattr(termios, f"B{baudrate}")
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    yield fd
  finally:
    os.close(fd)


def _read_line(fd: int, timeout: float) -> bytes:
  data = bytearray()
  deadline = time.monotonic() + timeout
  while True:
    readable, _, _ = select.select([fd], [], [], max(0.0, deadline - time.monotonic()))
    if not readable:
      return bytes(data)
    byte = os.read(fd, 1)
    if not byte:
      return bytes(data)
    data.extend(byte)
    if byte == b"\n":
      return bytes(data)


class AtPort:
  """AT_LOCK を持っている間だけ使う AT のやりとり。取れなければ（純正や LPA が使用中）None"""

  def __init__(self):
    self._lock_fd = -1

  def __enter__(self):
    fd = os.open(AT_LOCK, os.O_CREAT | os.O_RDWR, 0o666)
    try:
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
      os.close(fd)
      return None
    self._lock_fd = fd
    return self

  def __exit__(self, *_):
    if self._lock_fd < 0:
      return
    fcntl.flock(self._lock_fd, fcntl.LOCK_UN)
    os.close(self._lock_fd)
    self._lock_fd = -1

  @staticmethod
  def at(cmd: str, shown: str | None = None) -> list[str]:
    """AT を送って応答の行を返す。エラーやタイムアウトは []。shown はログに出す代わりの文字列（パスワードを隠す）"""
    try:
      with _serial_port(AT_PORT, 9600) as fd:
        termios.tcflush(fd, termios.TCIFLUSH)
        command = (cmd + "\r").encode()
        while command:
          command = command[os.write(fd, command):]
        lines = []
        while True:
          raw = _read_line(fd, 5)
          if not raw:
            raise TimeoutError("AT timeout")
          line = raw.decode(errors="ignore").strip()
          if not line:
            continue
          if line == "OK":
            return lines
          if line == "ERROR" or line.startswith("+CME ERROR"):
            raise RuntimeError(line)
          lines.append(line)
    except (RuntimeError, TimeoutError, OSError) as e:
      logger.info(f"AT {shown if shown is not None else cmd} failed: {type(e).__name__ if shown is not None else e}")
      return []


def _select_auth_command(port: AtPort, modem_version: str) -> str | None:
  commands = ("QICSGP", "CGAUTH") if modem_version.startswith("EG25") else ("CGAUTH", "QICSGP")
  for command in commands:
    if any(line.startswith(f"+{command}:") for line in port.at(f"AT+{command}=?")):
      return command
  return None


def _read_auth_profile(port: AtPort, command: str) -> tuple[int, str, str | None] | None:
  """モデムに入っている (方式, ユーザー名, パスワード)。パスワードを見せないモデムでは None"""
  cmd = "AT+CGAUTH?" if command == "CGAUTH" else f"AT+QICSGP={DIAL_CID}"
  prefix = f"+CGAUTH: {DIAL_CID}," if command == "CGAUTH" else "+QICSGP:"
  for line in port.at(cmd, shown=cmd):
    if not line.startswith(prefix):
      continue
    try:
      fields = next(csv.reader([line.split(":", 1)[1].strip()], skipinitialspace=True, strict=True))
      if command == "CGAUTH":
        protocol, user = int(fields[1]), fields[2] if len(fields) > 2 else ""
        password = fields[3] if len(fields) > 3 else None
      else:
        protocol, user, password = int(fields[4]), fields[2], fields[3]
      return protocol, user, password if protocol == 0 else password or None
    except (ValueError, IndexError, csv.Error):
      return None
  return None


def _write_auth(port: AtPort, command: str, apn: str, auth: tuple[int, str, str]):
  protocol, user, password = auth
  if command == "CGAUTH":
    cmd = f'AT+CGAUTH={DIAL_CID},0,"",""' if protocol == 0 else f'AT+CGAUTH={DIAL_CID},{protocol},"{user}","{password}"'
  else:
    # QICSGP は APN も一緒に書く。純正の modem.py が書く CGDCONT（IP、GsmApn）と同じ値にして、純正に書き直させない
    cmd = f'AT+QICSGP={DIAL_CID},1,"{apn}","{user}","{password}",{protocol}'
  port.at(cmd, shown=f"AT+{command}={DIAL_CID},<redacted>")


def _profile_matches(profile: tuple[int, str, str | None] | None, auth: tuple[int, str, str]) -> bool | None:
  """True: 一致、False: 不一致、None: パスワードが読めないので方式とユーザー名しか分からない（それは一致）"""
  if profile is None or profile[0] != auth[0] or (auth[0] != 0 and profile[1] != auth[1]):
    return False
  if auth[0] == 0 or profile[2] == auth[2]:
    return True
  return None if profile[2] is None else False


def _fingerprint(iccid: str, apn: str, auth: tuple[int, str, str]) -> str:
  return hashlib.sha256(json.dumps([iccid, apn, *auth]).encode()).hexdigest()


def _read_applied() -> str:
  try:
    with open(APPLIED_PATH) as f:
      return f.read().strip()
  except OSError:
    return ""


def _write_applied(value: str):
  try:
    fd = os.open(APPLIED_PATH, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
      f.write(value)
  except OSError as e:
    logger.warning(f"failed to save applied auth: {e}")


def _read_modem_state() -> dict:
  try:
    with open(STATE_PATH) as f:
      return json.load(f)
  except (OSError, ValueError):
    return {}


def _ensure_agnos_modem_running():
  # 以前の ichiro_modem は純正の modem.service を mask --runtime して止めていた。再起動せずに入れ替えたときのために戻す
  r = subprocess.run(["systemctl", "show", "-p", "LoadState", "--value", AGNOS_MODEM_SERVICE], capture_output=True, text=True)
  if r.stdout.strip() == "masked":
    logger.warning("AGNOS modem.service was masked, unmasking and starting it")
    subprocess.run(["sudo", "systemctl", "unmask", "--runtime", AGNOS_MODEM_SERVICE], capture_output=True)
    subprocess.run(["sudo", "systemctl", "start", AGNOS_MODEM_SERVICE], capture_output=True)


class AuthWriter:
  def __init__(self):
    self._params = Params()
    self.running = True
    self._warning = ""
    self._done = ""  # この起動で確かめ終わった設定の fingerprint。変わるか、つながらなくなるまでは AT を送らない
    self._reset_for = ""  # リセットまでしてつなぎ直させた設定。同じ設定では二度リセットしない
    self._next_check = 0.0

  def _read_auth(self) -> tuple[int, str, str] | None:
    try:
      auth_param, user, password = (self._params.get(key) or "" for key in ("GsmAuth", "GsmUsername", "GsmPassword"))
      if not auth_param and (user or password):
        raise ValueError("GsmUsername/GsmPassword set but GsmAuth is empty")
      auth = _resolve_auth(auth_param, user, password)
    except ValueError as e:
      if str(e) != self._warning:
        logger.warning(str(e))
      self._warning = str(e)
      return None
    self._warning = ""
    return auth

  def step(self):
    if (auth := self._read_auth()) is None:
      return  # 認証を設定していなければ、モデムには何もしない
    state = _read_modem_state()
    iccid, version = state.get("iccid", ""), state.get("modem_version", "")
    if not iccid or not version or not os.path.exists(AT_PORT):
      return  # 純正の modem.py がモデムを初期化し終わるまで待つ
    apn = self._params.get("GsmApn") or ""
    fp = _fingerprint(iccid, apn, auth)
    if fp == self._done and (state.get("connected") or time.monotonic() < self._next_check):
      return
    self._next_check = time.monotonic() + RECHECK_INTERVAL

    with AtPort() as port:
      if port is None:
        return  # 純正か LPA が使っている。次の回に
      if (command := _select_auth_command(port, version)) is None:
        logger.warning(f"no APN auth command on {version}")
        return
      match = _profile_matches(_read_auth_profile(port, command), auth)
      if match or (match is None and _read_applied() == fp):
        self._done = fp
        return
      _write_auth(port, command, apn, auth)
      readback = _read_auth_profile(port, command)
      if _profile_matches(readback, auth) is False:
        logger.warning(f"APN auth via {command} did not take (readback differs)")
        return
      _write_applied(fp)
      self._done = fp
      logger.info(f"APN auth written via {command}: protocol={AUTH_PROTOCOLS[auth[0]]}")
      if fp != self._reset_for:
        # 書き換えた認証で登録・接続し直させる。純正の modem.py はモデムが消えたのを見て初期化からやり直す
        self._reset_for = fp
        logger.info("resetting the modem to attach with the new APN auth")
        port.at("AT+CFUN=1,1")

  def run(self):
    logger.info("starting")
    _ensure_agnos_modem_running()
    while self.running:
      try:
        self.step()
      except Exception:
        logger.exception("error")
      time.sleep(LOOP_INTERVAL)


def main():
  w = AuthWriter()

  def _sig(*_):
    w.running = False

  signal.signal(signal.SIGINT, _sig)
  signal.signal(signal.SIGTERM, _sig)
  w.run()


if __name__ == "__main__":
  main()
