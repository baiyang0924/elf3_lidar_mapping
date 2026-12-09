"""控制输出依赖独立信号租约，全部时限使用本机单调时钟。"""

import math
import time
import numpy as np


class Interlock:
    def __init__(
        self,
        enable,
        allow,
        min_soc=0.25,
        low_temp=0.0,
        high_temp=45.0,
        clock=time.monotonic,
    ):
        self.armed = enable is True and allow == "1"
        self.clock = clock
        self.min_soc, self.low_temp, self.high_temp = min_soc, low_temp, high_temp
        self.data = {}
        self.stop = False
        self.manual = True
        self.reason = "启动时人工接管"
        self.battery_fault = False

    def update(self, key, value):
        self.data[key] = (self.clock(), bool(value))

    def battery(self, soc, temp):
        good = (
            math.isfinite(soc)
            and self.min_soc <= soc <= 1
            and math.isfinite(temp)
            and self.low_temp <= temp <= self.high_temp
        )
        self.update("电池", good)
        if not good:
            self.battery_fault = True

    def command(self, action):
        if action == "estop":
            self.stop = self.manual = True
        elif action == "manual":
            self.manual = True
        elif action == "reset":
            self.stop = False
            self.manual = True
            if self.valid("电池", 3):
                self.battery_fault = False
        elif action == "resume" and not self.stop and not self.battery_fault:
            self.manual = False

    def valid(self, key, ttl):
        stamp, okay = self.data.get(key, (-math.inf, False))
        return okay and 0 <= self.clock() - stamp <= ttl

    def check(self):
        for blocked, text in [
            (self.stop, "软件急停已锁存"),
            (self.manual, "人工接管"),
            (self.battery_fault, "电池保护已锁存，请检查或换电"),
        ]:
            if blocked:
                return text
        for name, ttl in [
            ("电池", 3.0),
            ("官方运行", 0.6),
            ("自动控制权", 0.5),
            ("机身稳定", 0.5),
            ("落脚支撑", 0.5),
            ("有效路径", 0.7),
            ("定位", 0.5),
        ]:
            if not self.valid(name, ttl):
                return name + "无效或超时"
        return ""


def imu_state(acc, gyro):
    acc = np.asarray(acc)
    gyro = np.asarray(gyro)
    delta = abs(np.linalg.norm(acc) - 9.80665)
    stable = bool(
        np.isfinite(acc).all()
        and np.isfinite(gyro).all()
        and delta < 2.0
        and np.linalg.norm(gyro) < 1.5
    )
    return stable, bool(stable and delta < 0.25 and np.linalg.norm(gyro) < 0.045)
