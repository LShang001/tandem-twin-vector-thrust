"""民用温控台架的软件闭环示例。仅使用本地合成数据。"""

import argparse
from bisect import bisect_right
import csv
from dataclasses import asdict, dataclass, fields
import json
import math
from pathlib import Path
import random


class TemperatureProgram:
    """按整数步号切换设定温度，并保持到下一条指令。"""

    def __init__(self, entries):
        entries = tuple(entries)
        self.ticks = tuple(tick for tick, _ in entries)
        self.targets = tuple(target for _, target in entries)
        if not self.ticks or self.ticks[0] != 0 or any(
            b <= a for a, b in zip(self.ticks, self.ticks[1:])
        ):
            raise ValueError("指令步号必须从 0 开始且严格递增")
        if any(not math.isfinite(t) or not 20 <= t <= 70 for t in self.targets):
            raise ValueError("设定温度须在 20–70°C")

    @classmethod
    def from_csv(cls, path):
        with path.open(encoding="utf-8-sig", newline="") as stream:
            reader = csv.DictReader(stream)
            if reader.fieldnames != ["tick", "target_c"]:
                raise ValueError("指令 CSV 表头须为 tick,target_c")
            return cls((int(row["tick"]), float(row["target_c"])) for row in reader)

    def __call__(self, tick):
        return self.targets[bisect_right(self.ticks, tick) - 1]


class Thermometer:
    """生成带白噪声的温度测量，缺测以 None 表示。"""

    def __init__(self, seed, noise_c=0.0, outage=None):
        if not math.isfinite(noise_c) or noise_c < 0:
            raise ValueError("测温噪声须为非负有限数")
        self.rng = random.Random(seed)
        self.noise_c = noise_c
        self.outage = outage

    def __call__(self, tick, temperature_c):
        # 每拍取样，使配置缺测前后与同种子的基线使用同一噪声序列。
        noise = self.rng.gauss(0, self.noise_c)
        if self.outage and self.outage[0] <= tick < self.outage[1]:
            return None
        return temperature_c + noise


class ThermostatSoftware:
    """运行示例温控软件。缺测或输入非有限时请求断电。"""

    def __call__(self, target_c, measured_c):
        if measured_c is None or not math.isfinite(measured_c):
            return 0.0
        return min(1.0, max(0.0, 0.15 * (target_c - measured_c)))


@dataclass
class Heater:
    """把开度请求转换为热功率，保留一阶热惯性。"""

    power_w: float = 0.0
    capacity_w: float = 400.0
    response_s: float = 2.0

    def __call__(self, demand, dt_s):
        requested_w = demand * self.capacity_w
        self.power_w += (requested_w - self.power_w) * -math.expm1(-dt_s / self.response_s)
        return self.power_w


@dataclass
class ThermalMass:
    """单个等温热容与环境换热，用解析解推进状态。"""

    temperature_c: float = 20.0
    ambient_c: float = 20.0
    loss_w_per_c: float = 3.0
    heat_capacity_j_per_c: float = 100.0

    def __call__(self, power_w, dt_s):
        equilibrium_c = self.ambient_c + power_w / self.loss_w_per_c
        decay = -math.expm1(-dt_s * self.loss_w_per_c / self.heat_capacity_j_per_c)
        self.temperature_c += (equilibrium_c - self.temperature_c) * decay


@dataclass(frozen=True)
class Sample:
    tick: int
    time_s: float
    target_c: float
    temperature_c: float
    measured_c: float | None
    heater_demand: float
    heater_w: float
    next_temperature_c: float


def run(program, controller, sensor, actuator, plant, *, steps, dt_s):
    """逐次传递当前真值、测量值和控制请求，每个对象只管理自己的状态。"""
    if steps < 1 or not math.isfinite(dt_s) or dt_s <= 0:
        raise ValueError("仿真须有至少一步且步长须为正有限数")
    for tick in range(steps):
        truth = plant.temperature_c
        target = program(tick)
        measured = sensor(tick, truth)
        demand = controller(target, measured)
        power = actuator(demand, dt_s)
        plant(power, dt_s)
        yield Sample(tick, tick * dt_s, target, truth, measured, demand, power, plant.temperature_c)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--commands", type=Path, help="自定义指令 CSV")
    parser.add_argument("--steps", type=int, default=600)
    parser.add_argument("--dt", type=float, default=0.2, help="仿真步长，单位秒")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--noise-c", type=float, default=0.1)
    parser.add_argument("--outage", type=int, nargs=2, metavar=("START", "STOP"), help="缺测的步号区间 [START, STOP)")
    parser.add_argument("--trace", type=Path, help="新建轨迹 CSV")
    args = parser.parse_args()
    try:
        if not 1 <= args.steps <= 100_000 or not 0 < args.dt <= 1:
            raise ValueError("步数须在 1–100000，步长须在 (0,1] 秒")
        if args.outage and not 0 <= args.outage[0] < args.outage[1] <= args.steps:
            raise ValueError("缺测区间须在仿真范围内且至少持续一步")
        program = TemperatureProgram.from_csv(args.commands) if args.commands else TemperatureProgram(((0, 45.0),))
        if program.ticks[-1] >= args.steps:
            raise ValueError("指令步号超出仿真范围")
        samples = list(run(program, ThermostatSoftware(), Thermometer(args.seed, args.noise_c, args.outage),
                           Heater(), ThermalMass(), steps=args.steps, dt_s=args.dt))
        if args.trace:
            with args.trace.open("x", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, [f.name for f in fields(Sample)])
                writer.writeheader()
                writer.writerows(asdict(sample) for sample in samples)
    except (ValueError, TypeError, OSError, csv.Error) as exc:
        parser.error(str(exc))
    print(json.dumps({"steps": len(samples), "missing_samples": sum(s.measured_c is None for s in samples),
                      "final_c": samples[-1].next_temperature_c, "target_c": samples[-1].target_c}, allow_nan=False))


if __name__ == "__main__":
    main()
