from collections import OrderedDict
import raylib_nb as rl
from openpilot.system.ui.lib.application import FONT_SCALE, font_fallback

_MAX_ENTRIES = 2048
_MAX_TEXT_LENGTH = 512
_cache: OrderedDict[tuple, rl.Vector2] = OrderedDict()


def clear_text_measure_cache() -> None:
  _cache.clear()


def measure_text_cached(font: rl.Font, text: str, font_size: int, spacing: float = 0) -> rl.Vector2:
  """Caches text measurements in a bounded LRU to avoid unbounded growth or hash collisions."""
  font = font_fallback(font, text)
  spacing = round(spacing, 4)
  key = (
    font.texture.id,
    getattr(font, "baseSize", 0),
    getattr(font, "glyphCount", 0),
    getattr(font, "glyphPadding", 0),
    text,
    font_size,
    spacing,
  )
  if key in _cache:
    _cache.move_to_end(key)
    return _cache[key]

  result = rl.measure_text_ex(font, text, font_size * FONT_SCALE, spacing)  # noqa: TID251

  if len(text) <= _MAX_TEXT_LENGTH:
    _cache[key] = result
    if len(_cache) > _MAX_ENTRIES:
      _cache.popitem(last=False)
  return result
