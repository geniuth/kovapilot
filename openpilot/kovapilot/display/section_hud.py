"""KOVA kova_sectionavgimpl_1213 (janpoo 12/13 10:05:12 '7.B' the comma screen and KovaLink): one line while in a section zone, from
kovaNavigation.sectionAverage (kovapilot/navigation/section_average.py), by the rule of the KovaLink app (CONTRACT): unknown fields
left out, "CAN'T MEET" in the target's place, no target without a seen start, the limit only without an average; the target dim while
the car does not follow it (stage 1: always, the car keeps the limit cap).
kova_sectionfix_1214 (janpoo 12/14 00:42:17 '원래 설정 속도 옆에 표시되던 제한 속도 표시가 있고 그 옆에 표시해주자', 00:50:43 'A'): the
pieces stacked one per line right of the limit display's place, whether the limit display shows or not (its place left empty), the
same on the driving and the clock page (00:05:17 'c.A', 00:19:27 'd.A': the clock hides only while it overlaps them):
- comma 3/3X (selfdrive/ui/onroad/hud_renderer.py): 24 px right of the limit display's box (limit_hud.LimitHud.draw_big), top aligned;
- comma four (selfdrive/ui/mici/onroad/hud_renderer.py): 8 px right of the limit display's 136 x 112 (limit_hud.LimitHud.draw_mici:
  right of the set speed number, under it when that does not fit), top aligned, within 112 px and RIGHT_MARGIN of the right edge; the
  widest piece breaks at its last space when it would be under MIN_SIZE; still under it, the line under the set speed as before.
English like the limit display (limit_hud.py): the UI fonts have no 평·균·남·목·못·맞·춤 (selfdrive/ui/translations), and no '·'.
The UI's SubMaster has no kovaNavigation, so this keeps its own (selfdrive/ui/ui_state.py untouched).
KOVA: 구간 안일 때 한 줄(평균·남은 거리·목표, 목표는 흐리게 = 보기만) — 영어(화면 글꼴에 '평·균·남·목·못·맞·춤' 없음), 받개는 이 파일 안.
kova_sectionfix_1214: 제한 표시 자리 오른쪽에 조각마다 한 줄로 쌓음(제한 표시가 없어도 같은 자리 — ⓔ A), 운전·시계 화면 같음 · 콤마 four 는
112 px·오른쪽 끝 8 px 안에 맞게 줄이고, 18 px 밑이면 가장 긴 조각을 마지막 빈칸에서 나눔, 그래도 밑이면 예전처럼 설정 속도 밑 한 줄.
kova_sectionfix_1214_p2 (janpoo 12/14 05:27:32 'f. 그냥 목표속도 제한 속도가 보일 때 같이 보여주면되 / 그리고 까만색 카드배경은 다른 것과
마찬가지로 없애줘'): the clock page draws it only in a frame that draws the set speed number or the limit display (draw_mici shown);
the comma four without the black box, the set speed's drop shadow behind the stacked pieces as the limit display has, the line under
the set speed its text only; the comma 3/3X keeps its box as its set speed and limit boxes. KOVA: 시계 화면은 설정 속도 숫자·제한 표시가
그려지는 장에만(ⓕ) · 콤마 four 는 까만 상자 없이 제한 표시처럼 설정 속도 그림자(물러선 한 줄은 글만) · 콤마 3/3X 는 상자 그대로.
"""
import raylib_nb as rl

from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

SERVICE = "kovaNavigation"
TEXT_COLOR, DIM_COLOR, BOX_COLOR = rl.Color(255, 255, 255, 235), rl.Color(255, 255, 255, 110), rl.Color(0, 0, 0, 150)
# KOVA kova_sectionfix_1214: the stacked pieces no smaller than MIN_SIZE px, RIGHT_MARGIN px clear of the comma four's right edge.
# KOVA: 쌓은 조각 글씨 최소 18 px, 콤마 four 오른쪽 끝 8 px 안.
MIN_SIZE, RIGHT_MARGIN = 18, 8
# KOVA kova_sectionfix_1214_p2: the comma four's drop shadow, the set speed's (mici hud_renderer._draw_set_speed, limit_hud.LimitHud.draw_mici).
# KOVA: 콤마 four 그림자 = 설정 속도·제한 표시와 같은 162 px 동그라미(검정 반투명 → 투명).
SHADOW_RADIUS, SHADOW_COLOR = 162 // 2, rl.Color(0, 0, 0, int(255 / 2))


def section_pieces(section, short: bool = False) -> list[tuple[str, bool]]:
  """(text, dim) pieces of the line from a kovaNavigation.sectionAverage, [] outside a zone; short: 'AVG' for 'SECTION AVG'."""
  try:
    state = str(section.state)
    if not section.active or state == "none":
      return []
    if state == "unknown":
      return [(f"SECTION {section.limitKph}", False)]
    head = f"{'AVG' if short else 'SECTION AVG'} {section.averageKph:.0f}" if section.averageKph >= 0 else f"SECTION {section.limitKph}"
    pieces = [(head, False)]
    if section.remainingM >= 0:
      pieces.append((f" • {section.remainingM / 1000:.1f} km", False))
    if state == "cannotMeet":
      pieces.append((" • CAN'T MEET", not section.applied))
    elif state == "ok" and section.targetKph > 0:
      pieces.append((f" • TARGET {section.targetKph}", not section.applied))
    return pieces
  except (AttributeError, TypeError, ValueError):
    return []


def _split_widest(font, lines: list[tuple[str, bool]]) -> list[tuple[str, bool]]:
  """KOVA kova_sectionfix_1214: the widest line broken at its last space (the lines as they are when it has none)."""
  index = max(range(len(lines)), key=lambda i: measure_text_cached(font, lines[i][0], MIN_SIZE).x)
  text, dim = lines[index]
  if " " not in text:
    return lines
  head, tail = text.rsplit(" ", 1)
  return lines[:index] + [(head, dim), (tail, dim)] + lines[index + 1:]


class SectionHud:
  def __init__(self):
    self.sm = None  # its own SubMaster, made at the first draw

  def section(self, ui_state):
    """The last fresh kovaNavigation.sectionAverage while onroad, else None."""
    if not ui_state.started:
      return None
    try:
      if self.sm is None:
        import openpilot.cereal.messaging as messaging
        self.sm = messaging.SubMaster([SERVICE])
      self.sm.update(0)
      return self.sm[SERVICE].sectionAverage if self.sm.alive[SERVICE] and self.sm.valid[SERVICE] else None
    except Exception:
      return None

  def _draw(self, x: float, y: float, size: float, max_width: float, pieces: list[tuple[str, bool]], boxed: bool = True) -> rl.Rectangle:
    """The line in its box at (x, y), its text only when not boxed (kova_sectionfix_1214_p2); returns the box (kova_sectionfix_1214)."""
    font = gui_app.font(FontWeight.SEMI_BOLD)
    width = sum(measure_text_cached(font, text, int(size)).x for text, _ in pieces)
    if width > max_width:  # smaller rather than cut
      size *= max_width / width
    size = int(size)
    widths = [measure_text_cached(font, text, size).x for text, _ in pieces]
    height = measure_text_cached(font, pieces[0][0], size).y
    pad = size * 0.3
    box = rl.Rectangle(x, y, sum(widths) + 2 * pad, height + pad)
    if boxed:
      rl.draw_rectangle_rounded(box, 0.4, 8, BOX_COLOR)
    left = x + pad
    for (text, dim), text_width in zip(pieces, widths, strict=True):
      rl.draw_text_ex(font, text, rl.Vector2(left, y + pad / 2), size, 0, DIM_COLOR if dim else TEXT_COLOR)
      left += text_width
    return box

  def _stack(self, x: float, y: float, width: float, height: float, top_size: int, pieces: list[tuple[str, bool]],
             shadow: bool = False) -> rl.Rectangle | None:
    """KOVA kova_sectionfix_1214: the pieces one per line (without their ' • ') in a box at (x, y) within width x height at the largest
    size up to top_size, or the widest piece broken at its last space when that fits larger; under MIN_SIZE both: nothing drawn (None).
    shadow: no box, the set speed's drop shadow centered behind them (kova_sectionfix_1214_p2)."""
    font = gui_app.font(FontWeight.SEMI_BOLD)
    lines = [(text.removeprefix(" • "), dim) for text, dim in pieces]
    best = None  # (size, lines, box, pad, line height): the larger size of the two, the pieces as they are first
    for stack in (lines, _split_widest(font, lines)):
      for size in range(top_size, MIN_SIZE - 1, -1):
        pad, line_height = size * 0.3, measure_text_cached(font, stack[0][0], size).y
        box = rl.Rectangle(x, y, max(measure_text_cached(font, text, size).x for text, _ in stack) + 2 * pad, len(stack) * line_height + pad)
        if box.width <= width and box.height <= height:
          best = best if best is not None and best[0] >= size else (size, stack, box, pad, line_height)
          break
    if best is None:
      return None
    size, stack, box, pad, line_height = best
    if shadow:
      rl.draw_circle_gradient(rl.Vector2(box.x + box.width / 2, box.y + box.height / 2), SHADOW_RADIUS, SHADOW_COLOR, rl.BLANK)
    else:
      rl.draw_rectangle_rounded(box, 0.4 / len(stack), 8, BOX_COLOR)
    for index, (text, dim) in enumerate(stack):
      rl.draw_text_ex(font, text, rl.Vector2(x + pad, y + pad / 2 + index * line_height), size, 0, DIM_COLOR if dim else TEXT_COLOR)
    return box

  def draw_big(self, rect: rl.Rectangle, ui_state) -> None:
    """comma 3/3X: 24 px right of the limit display's box (limit_hud.LimitHud.draw_big: 220 x 204, 24 px right of the set speed box —
    hud_renderer._draw_set_speed: x 60 for 172 wide, y 45, 204 tall), top aligned, 24 px clear of the current speed in the middle
    (hud_renderer._draw_current_speed: Inter Bold 176 centered, '888' the widest) (kova_sectionfix_1214); 20 px under the set speed box
    as before when that does not fit."""
    if pieces := section_pieces(self.section(ui_state)):
      set_width = 200 if ui_state.is_metric else 172
      x = rect.x + 60 + (172 - set_width) // 2
      right = x + set_width + 24 + 220 + 24
      speed_left = rect.x + rect.width / 2 - measure_text_cached(gui_app.font(FontWeight.BOLD), "888", 176).x / 2 - 24
      if self._stack(right, rect.y + 45, speed_left - right, 204, 44, pieces) is None:
        self._draw(x, rect.y + 45 + 204 + 20, 44, rect.width - x - 40, pieces)

  def draw_mici(self, rect: rl.Rectangle, ui_state, limit, shown: bool = True) -> list[rl.Rectangle]:
    """comma four: 8 px right of the limit display's place (limit_hud.LimitHud.draw_mici: 136 x 112, 8 px right of the set speed number
    in Inter Bold 112 at x 17, at x 9 y 156 when that does not fit), top aligned, on screen (kova_sectionfix_1214); when that does not
    fit, the line under the set speed (MAX at y 109) as before, under the limit display (limit: its LimitHud) when that went under the
    set speed. Returns its box, [] outside a zone: the clock page (render_clock_top) hides the clock only while it overlaps it and puts
    route guidance below it. No box: the set speed's drop shadow behind, the line under the set speed its text only; not shown: read,
    not drawn — the clock page without the set speed number or the limit display (kova_sectionfix_1214_p2)."""
    if (pieces := section_pieces(self.section(ui_state), short=True)) and shown:
      set_kph = ui_state.sm['carState'].vCruiseCluster
      set_text = str(round(set_kph * (1.0 if ui_state.is_metric else 0.621371))) if 0 < set_kph < 255 else "–"
      x, y = rect.x + 17 + measure_text_cached(gui_app.font(FontWeight.DISPLAY), set_text, 112).x + 8, rect.y + 6
      under = x + 136 > rect.x + rect.width
      if under:
        x, y = rect.x + 9, rect.y + 156
      left = x + 136 + 8
      # kova_sectionfix_1214_p2: shadow True, boxed False (no box). KOVA: 까만 상자 없이 — 쌓으면 그림자, 물러선 한 줄은 글만.
      box = self._stack(left, y, rect.x + rect.width - RIGHT_MARGIN - left, min(112, rect.y + rect.height - y), 28, pieces, True)
      if box is None:
        box = self._draw(rect.x + 9, rect.y + (156 + 112 if under and limit.shown(ui_state) is not None else 150), 28, rect.width - 18, pieces, False)
      return [box]
    return []
