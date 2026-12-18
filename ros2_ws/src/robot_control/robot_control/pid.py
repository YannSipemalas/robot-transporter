"""Pengendali PID sederhana untuk motor robot transporter."""

from typing import Optional


class PID:
    """Pengendali PID diskrit.

    u(t) = Kp*e(t) + Ki*integral(e) - Kd*d(measurement)/dt

    Suku derivatif dihitung dari *measurement* (bukan error) untuk
    menghindari derivative kick saat setpoint berubah mendadak.

    Anti-windup (conditional integration) hanya aktif bila batas keluaran
    ``out_min`` dan/atau ``out_max`` diatur.
    """

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        out_min: Optional[float] = None,
        out_max: Optional[float] = None,
        anti_windup: bool = True,
    ) -> None:
        if min(kp, ki, kd) < 0:
            raise ValueError("gain Kp, Ki, Kd tidak boleh negatif")
        if out_min is not None and out_max is not None and out_min >= out_max:
            raise ValueError("out_min harus lebih kecil dari out_max")
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.anti_windup = anti_windup
        self.reset()

    @property
    def integral(self) -> float:
        """Nilai akumulasi integral error saat ini (hanya baca)."""
        return self._integral

    def reset(self) -> None:
        """Mengosongkan state integral dan measurement sebelumnya."""
        self._integral = 0.0
        self._prev_measurement: Optional[float] = None

    def _clamp(self, value: float) -> float:
        if self.out_max is not None and value > self.out_max:
            return self.out_max
        if self.out_min is not None and value < self.out_min:
            return self.out_min
        return value

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        """Menghitung keluaran kendali untuk satu langkah waktu dt (detik)."""
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")

        error = setpoint - measurement

        derivative = 0.0
        if self._prev_measurement is not None:
            derivative = -(measurement - self._prev_measurement) / dt
        self._prev_measurement = measurement

        new_integral = self._integral + error * dt
        raw = self.kp * error + self.ki * new_integral + self.kd * derivative
        output = self._clamp(raw)

        # Anti-windup (conditional integration): integral tidak ditambah
        # saat keluaran saturasi dan error mendorong saturasi semakin dalam.
        saturated = output != raw
        if not (self.anti_windup and saturated and error * raw > 0):
            self._integral = new_integral

        return output
