"""Pengendali PID sederhana untuk motor robot transporter."""


class PID:
    """Pengendali PID diskrit.

    u(t) = Kp*e(t) + Ki*integral(e) + Kd*de/dt
    """

    def __init__(self, kp, ki, kd, out_min=None, out_max=None, anti_windup=True):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.anti_windup = anti_windup
        self.reset()

    def reset(self):
        """Mengosongkan state integral dan error sebelumnya."""
        self._integral = 0.0
        self._prev_error = None

    def _clamp(self, value):
        if self.out_max is not None and value > self.out_max:
            return self.out_max
        if self.out_min is not None and value < self.out_min:
            return self.out_min
        return value

    def update(self, setpoint, measurement, dt):
        """Menghitung keluaran kendali untuk satu langkah waktu dt (detik)."""
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")

        error = setpoint - measurement

        derivative = 0.0
        if self._prev_error is not None:
            derivative = (error - self._prev_error) / dt
        self._prev_error = error

        new_integral = self._integral + error * dt
        raw = self.kp * error + self.ki * new_integral + self.kd * derivative
        output = self._clamp(raw)

        # Anti-windup (conditional integration): integral tidak ditambah
        # saat keluaran saturasi dan error mendorong saturasi semakin dalam.
        saturated = output != raw
        if not (self.anti_windup and saturated and error * raw > 0):
            self._integral = new_integral

        return output
