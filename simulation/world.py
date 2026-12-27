"""Plan-independent planar motion; all mock sensors observe this same state.

The chassis response can optionally include the command-chain delay, chassis
dead time and first-order yaw response fitted from the field.  With no response
settings the old immediate/rate-limited behaviour is preserved for tests.
"""

import math
from collections import deque


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def radii(latitude):
    denominator = math.sqrt(1 - 6.69437999014e-3 * math.sin(math.radians(latitude)) ** 2)
    return (6378137 / denominator * math.cos(math.radians(latitude)),
            6378137 * (1 - 6.69437999014e-3) / denominator ** 3)


def coordinates(x, y, origin):
    east, north = radii(origin["latitude"])
    return (origin["latitude"] + math.degrees(y / north),
            origin["longitude"] + math.degrees(x / east))


class World:
    def __init__(self, start, max_speed=0.4, response=None):
        self.start = dict(start)
        self.max_speed = max_speed
        response = response or {}
        self.command_delay = max(0.0, float(response.get("command_delay_s", 0.0)))
        self.chassis_delay = max(0.0, float(response.get("chassis_delay_s", 0.0)))
        self.response_tau = max(0.0, float(response.get("first_order_tau_s", 0.0)))
        self.response_gain = max(0.0, float(response.get("gain", 1.0)))
        self.command_timeout = max(0.01, float(response.get("command_timeout_s", 0.35)))
        self.reset()

    def reset(self):
        self.x, self.y = float(self.start["x"]), float(self.start["y"])
        self.yaw = math.radians(self.start["yaw_deg"])
        self.v = self.w = self.acceleration = 0.0
        self.target = (0.0, 0.0)
        self.pending = deque()
        self.command_at = -math.inf
        self.state, self.gait, self.usage_mode = 17, 0x3002, 1
        self.distance = 0.0
        self.command_count = 0
        self.motion_ticks = 0
        self.gait_history = [self.gait]

    def command(self, v, w, now):
        if not all(math.isfinite(a) for a in (v, w)):
            self.target = (0.0, 0.0)
            self.pending.clear()
            self.command_at = now
            return
        target = (max(0.0, min(self.max_speed, v)), max(-0.4, min(0.4, w)))
        delay = self.command_delay + self.chassis_delay
        if delay > 0.0:
            # Keep only the newest unexecuted command when the queue is full.
            if len(self.pending) >= 500:
                self.pending.clear()
            self.pending.append((now + delay, target))
        else:
            self.target = target
        self.command_at = now
        self.command_count += 1

    def tick(self, dt, now):
        # A stale command stream stops the actuator even if old scheduled
        # commands are still waiting in the delay queue.
        if now - self.command_at > self.command_timeout:
            self.pending.clear()
            self.target = (0.0, 0.0)
        while self.pending and self.pending[0][0] <= now:
            self.target = self.pending.popleft()[1]
        target = self.target
        if self.state != 17 or self.usage_mode != 1:
            target = (0.0, 0.0)
        old_v = self.v
        self.v += max(-0.6 * dt, min(0.6 * dt, target[0] - self.v))
        if self.response_tau > 0.0:
            desired = max(-0.4, min(0.4, self.response_gain * target[1]))
            self.w += (desired - self.w) * min(1.0, dt / self.response_tau)
        else:
            self.w += max(-0.8 * dt, min(0.8 * dt, target[1] - self.w))
        mid_yaw = self.yaw + self.w * dt / 2
        speed = (self.v + old_v) / 2
        self.x += speed * math.cos(mid_yaw) * dt
        self.y += speed * math.sin(mid_yaw) * dt
        self.yaw = wrap(self.yaw + self.w * dt)
        self.acceleration = (self.v - old_v) / dt
        self.distance += abs(speed) * dt
        # Count motion between HTTP observations, including turns in place.
        if not self.stopped():
            self.motion_ticks += 1

    def stopped(self):
        return abs(self.v) < .01 and abs(self.w) < .01

    def imu(self, heading_bias_deg=0.0):
        # body_from_imu = Rz(+90°): sensor -Y is the robot's forward axis.
        sensor_yaw = wrap(self.yaw + math.pi / 2 + math.radians(heading_bias_deg))
        acceleration = (self.v * self.w, -self.acceleration, 9.80665)
        return sensor_yaw, acceleration, (0.0, 0.0, self.w)

    def snapshot(self):
        return {"x": self.x, "y": self.y, "yaw_deg": math.degrees(self.yaw),
                "linear_mps": self.v, "angular_rps": self.w,
                "stopped": self.stopped(), "motion_ticks": self.motion_ticks,
                "state": self.state, "gait": self.gait, "usage_mode": self.usage_mode,
                "distance_m": self.distance, "command_count": self.command_count,
                "gait_history": list(self.gait_history)}
