"""Logika LED biru berbasis status deteksi kamera (murni Python, waktu diinjeksikan agar mudah diuji).

State:
  OFF       : tidak ada objek biru valid, LED mati.
  ON        : objek biru valid terdeteksi, LED menyala.
  HOLD      : objek biru baru saja hilang; LED tetap menyala selama toleransi ``off_delay``.
  FAILSAFE  : tidak ada citra / deteksi gagal / data deteksi basi -> LED dipaksa mati.
Objek hijau TIDAK pernah menyalakan LED (hanya `blue_confirmed` yang dipakai).
"""
from dataclasses import dataclass
from typing import Optional

OFF, ON, HOLD, FAILSAFE = "OFF", "ON", "HOLD", "FAILSAFE"


@dataclass
class LedParams:
    off_delay: float = 1.0        # toleransi setelah objek biru hilang [s]
    input_timeout: float = 1.0    # batas usia data deteksi sebelum dianggap gagal [s]


class LedLogic:
    def __init__(self, params: Optional[LedParams] = None):
        self.p = params or LedParams()
        self.reset()

    def reset(self) -> None:
        self.state = FAILSAFE
        self.led_on = False
        self._last_msg: Optional[float] = None
        self._last_blue: Optional[float] = None
        self._blue_now = False
        self._image_ok = False

    def on_detection(self, now: float, blue_confirmed: bool, image_ok: bool) -> None:
        self._last_msg = now
        self._blue_now = bool(blue_confirmed)
        self._image_ok = bool(image_ok)
        if self._blue_now and self._image_ok:
            self._last_blue = now

    def evaluate(self, now: float):
        """Hitung state/LED pada waktu ``now``. Panggil periodik (timer) dan setelah on_detection."""
        stale = self._last_msg is None or (now - self._last_msg) > self.p.input_timeout
        if stale or not self._image_ok:
            self.state, self.led_on = FAILSAFE, False
        elif self._blue_now:
            self.state, self.led_on = ON, True
        elif self._last_blue is not None and (now - self._last_blue) <= self.p.off_delay:
            self.state, self.led_on = HOLD, True
        else:
            self.state, self.led_on = OFF, False
        return self.led_on, self.state
