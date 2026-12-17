"""双轴 PID 的通用实现（不含相机和串口，留给后续脚本调用）。"""
from __future__ import annotations


class PID:
    def __init__(self, kp: float, ki: float, kd: float, dt: float,
                 out_max: float, rate_max: float, i_max: float,
                 alpha: float = 0.3) -> None:
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.dt = float(dt)
        self.out_max = float(out_max)
        self.rate_max = float(rate_max)
        self.i_max = float(i_max)
        self.alpha = float(alpha)
        self.integ = 0.0
        self.prev_meas: float | None = None
        self.d_f = 0.0
        self.prev_out = 0.0

    def reset(self) -> None:
        self.integ = 0.0
        self.prev_meas = None
        self.d_f = 0.0
        self.prev_out = 0.0

    def step(self, target: float, meas: float) -> float:
        e = target - meas
        if self.prev_meas is None:
            d_raw = 0.0
        else:
            d_raw = -(meas - self.prev_meas) / self.dt
        self.prev_meas = meas
        self.d_f = self.alpha * d_raw + (1.0 - self.alpha) * self.d_f

        i_next = max(-self.i_max, min(self.i_max, self.integ + e * self.dt))
        u = self.kp * e + self.ki * i_next + self.kd * self.d_f

        # 输出饱和且误差同号时停止积分，避免积分饱和
        if not ((u > self.out_max and e > 0) or (u < -self.out_max and e < 0)):
            self.integ = i_next

        u = max(-self.out_max, min(self.out_max, u))
        max_du = self.rate_max * self.dt
        if u > self.prev_out + max_du:
            u = self.prev_out + max_du
        elif u < self.prev_out - max_du:
            u = self.prev_out - max_du
        self.prev_out = u
        return u
