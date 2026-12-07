# C4 の UI（mici）にしかなかったイチロウパイロットの設定を、C3X の UI で使えるようにする部品。
# 中身の処理（車種の一覧・/data/fixed_fingerprint.txt・ModelSwapSelector）は mici と同じものを使い、ここでは画面だけを作る。
import os
from collections.abc import Callable
import time

import raylib_nb as rl

from opendbc.car.fingerprints import MIGRATION, getCarBrandStrs
from openpilot.common.params import Params
from openpilot.common.qrcode import make_texture
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.model_swap.selector import STOCK_LABEL, ModelSwapSelector
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.athena.registration import UNREGISTERED_DONGLE_ID
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.button import IconButton
from openpilot.system.ui.widgets.list_view import ButtonAction, ListItem
from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog

FIXED_FINGERPRINT_PATH = "/data/fixed_fingerprint.txt"
GPSLOG_PASS_PATH = "/data/gpslog_pass.txt"


def filter_branches(branches: list[str]) -> list[str]:
  # mici の BranchSelectPage と同じ絞り込み。イチロウパイロットの配布ブランチだけを出す
  return [b for b in branches if ("r3-debug-011" in b) or ("release3X4" in b) or ("release-pi" in b) or ("__nightly" in b)]


# ---------------------------------------------------------------- 車両選択

def _read_fixed_fingerprint() -> str:
  try:
    with open(FIXED_FINGERPRINT_PATH) as f:
      return f.read().strip()
  except OSError:
    return ""


class VehicleSelectItem(ListItem):
  """メーカー → 車名 → 年式 の順に選んで /data/fixed_fingerprint.txt に書く。「auto select」でファイルを消して自動判定に戻す"""

  def __init__(self):
    super().__init__(title=lambda: tr("Vehicle Select"), action_item=ButtonAction(lambda: tr("SELECT")), callback=self._on_click)
    self._current = _read_fixed_fingerprint()
    self.action_item.set_value(lambda: self._current or "auto")
    self._dialog: MultiOptionDialog | None = None

  def show_event(self):
    super().show_event()
    self._current = _read_fixed_fingerprint()

  def _push(self, title: str, options: list[str], on_select):
    def handle(result: DialogResult):
      dialog, self._dialog = self._dialog, None
      if result == DialogResult.CONFIRM and dialog is not None and dialog.selection:
        on_select(dialog.selection)

    self._dialog = MultiOptionDialog(title, options, callback=handle)
    gui_app.push_widget(self._dialog)

  def _on_click(self):
    auto = tr("auto select")
    makers = [m for m in getCarBrandStrs(MIGRATION, 0) if getCarBrandStrs(MIGRATION, 1, m)]

    def on_maker(maker: str):
      if maker == auto:
        try:
          os.remove(FIXED_FINGERPRINT_PATH)
        except FileNotFoundError:
          pass
        self._current = ""
        return
      self._push(maker, getCarBrandStrs(MIGRATION, 1, maker), lambda car: on_car(maker, car))

    def on_car(maker: str, car: str):
      years = getCarBrandStrs(MIGRATION, 2, maker, car)
      if years:
        self._push(f"{maker} {car}", years, lambda year: self._save(f"{maker} {car} {year}"))
      else:
        self._save(f"{maker} {car}")

    self._push(tr("Select a vehicle"), [auto, *makers], on_maker)

  def _save(self, name: str):
    with open(FIXED_FINGERPRINT_PATH, "w") as f:
      f.write(name)
    self._current = name


# ---------------------------------------------------------------- モデル選択

class ModelSelectItem(ListItem):
  """ModelSwapSelector でモデルを選ぶ。一覧はネットから取るので、取り終わってからダイアログを出す"""

  def __init__(self):
    super().__init__(title=lambda: tr("Driving Model"), action_item=ButtonAction(lambda: tr("SELECT")), callback=self._on_click)
    self._selector = ModelSwapSelector()
    self._waiting_list = False
    self._value = self._selector.current_label()
    self._last_refresh = 0.0
    self._dialog: MultiOptionDialog | None = None
    self.action_item.set_value(lambda: self._value)
    self.action_item.set_enabled(lambda: ui_state.is_offroad() and not self._selector.busy and not self._waiting_list)
    # mici と同じく、表示名が保存されていない古い選択のときだけ一覧を取りに行く
    if self._selector.has_selection() and not self._selector.has_saved_label():
      self._selector.reload()

  def _update_state(self):
    super()._update_state()
    if self._waiting_list:
      if self._selector.bundles is not None or self._selector.list_error:
        self._waiting_list = False
        self._open_dialog()
      else:
        self._value = tr("loading models...")
        return

    # 毎フレーム Params を読まないよう、表示の更新は 1 秒ごと
    now = time.monotonic()
    if now - self._last_refresh < 1.0:
      return
    self._last_refresh = now
    if self._selector.busy:
      self._value = tr("downloading...")
    elif self._selector.error:
      self._value = tr("failed")
    else:
      self._value = self._selector.current_label()

  def _on_click(self):
    if self._selector.bundles is None:
      self._selector.reload()
      self._waiting_list = True
      self._value = tr("loading models...")
      return
    self._open_dialog()

  def _open_dialog(self):
    # 選択肢の名前 → 選んだときの処理
    actions: dict[str, Callable[[], object]] = {STOCK_LABEL: lambda: self._selector.select(None)}
    bundles = self._selector.bundles
    if bundles is not None:
      # C3X は画面に余裕があるので一覧は長い名前で出す(短い名前は同じものがあり、古い方が隠れてしまう)
      for bundle in reversed(bundles):
        actions.setdefault(bundle.display_name or bundle.short_name, lambda b=bundle: self._selector.select(b))
    elif saved := self._selector.saved_model():
      # 一覧が取れないとき（通信できないとき）でも、前に選んだモデルには戻せる
      actions.setdefault(saved[1], self._selector.select_saved)

    current = self._selector.current_label()
    if bundles is not None and (bundle := self._selector.current_bundle()) is not None:
      current = bundle.display_name or bundle.short_name

    def handle(result: DialogResult):
      dialog, self._dialog = self._dialog, None
      if result == DialogResult.CONFIRM and dialog is not None and dialog.selection in actions:
        actions[dialog.selection]()
        self._last_refresh = 0.0

    title = tr("Select a model") if bundles is not None else tr("Select a model (failed to load list)")
    self._dialog = MultiOptionDialog(title, list(actions), current if current in actions else "", callback=handle)
    gui_app.push_widget(self._dialog)


# ---------------------------------------------------------------- GPS ログ閲覧の QR

def gpslog_url() -> str | None:
  """mici の device_layout と同じ URL。パスのファイルか GitHub のユーザー名が無ければ None"""
  try:
    with open(GPSLOG_PASS_PATH) as f:
      key = f.read().strip()[:-8]  # 後ろ 8 文字を削る
  except OSError:
    return None
  params = Params()
  username = params.get("GithubUsername")
  if not username:
    return None
  dongle_id = params.get("DongleId")
  device_dir = dongle_id[:4] if dongle_id and dongle_id != UNREGISTERED_DONGLE_ID else "0000"
  return f"https://{username}.github.io/gpslog/viewer.html?pass={key}&dgl={device_dir}&date=latest"


class GpsLogQRDialog(Widget):
  def __init__(self, url: str):
    super().__init__()
    self._close_btn = IconButton(gui_app.texture("icons/close.png", 80, 80))
    self._close_btn.set_click_callback(gui_app.pop_widget)
    try:
      self._qr: rl.Texture | None = make_texture(url)
    except Exception:
      cloudlog.exception("gpslog QR generation failed")
      self._qr = None

  def _render(self, rect: rl.Rectangle):
    rl.clear_background(rl.Color(224, 224, 224, 255))
    margin, close_size, pad = 70, 80, 20
    self._close_btn.render(rl.Rectangle(rect.x + margin - pad, rect.y + margin - pad, close_size + pad * 2, close_size + pad * 2))

    font = gui_app.font(FontWeight.NORMAL)
    rl.draw_text_ex(font, tr("Scan to view GPS log"), rl.Vector2(rect.x + margin, rect.y + margin + close_size + 40), 75, 0.0, rl.BLACK)

    size = rect.height - 2 * margin
    qr_rect = rl.Rectangle(rect.x + rect.width - margin - size, rect.y + margin, size, size)
    if self._qr is not None:
      rl.draw_texture_pro(self._qr, rl.Rectangle(0, 0, self._qr.width, self._qr.height), qr_rect, rl.Vector2(0, 0), 0, rl.WHITE)
    else:
      rl.draw_text_ex(gui_app.font(FontWeight.BOLD), tr("QR Code Error"), rl.Vector2(qr_rect.x + 20, qr_rect.y + size / 2), 30, 0.0, rl.RED)
    return -1

  def __del__(self):
    if self._qr is not None and self._qr.id != 0:
      rl.unload_texture(self._qr)


def gpslog_item() -> ListItem | None:
  if (url := gpslog_url()) is None:
    return None
  return ListItem(title=lambda: tr("GPS Log Viewer"), action_item=ButtonAction(lambda: tr("VIEW")),
                  callback=lambda: gui_app.push_widget(GpsLogQRDialog(url)))


def ichiro_device_items() -> list[ListItem]:
  items: list[ListItem] = [VehicleSelectItem()]
  if (gps := gpslog_item()) is not None:
    items.append(gps)
  return items
