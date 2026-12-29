"""
@file    effects.py
@module  UniGNC 宣传片 / 离线声音设计
@brief   合成独立的 48 秒航空工业拟音轨，供混音。
@details 从镜头的绝对采样时标、随机气流与金属振动生成 effects.wav。
         无输入音频、无音乐声部、无网络依赖。默认拒绝覆盖。
         调整节奏时应逐项复核 cues、收声包络和尾声长度。
@theory  N/A。混响使用随机衰减脉冲响应，机件以阻尼模态近似。
@frame   N/A，双声道顺序 L、R。
@units   s、Hz、rad、dBFS，采样率 48 kHz。
@note    py -3.12 -B effects.py [--check | --out 新目录]，依赖 numpy、scipy。
"""

import argparse
import io
import wave
from pathlib import Path

import numpy as np
from scipy import signal as sg

SR, T, SEED = 48_000, 48, 936204
N, TAU = SR * T, np.pi * 2
BASE = Path("tmp") / "core48-sound"
rng = np.random.default_rng(SEED)
U = rng.uniform
FX, ROOM, HALL = [np.zeros((N, 2), np.float32) for _ in range(3)]


def clock(seconds):
    return np.arange(round(seconds * SR)) / SR


def phase(freq):
    return TAU / SR * np.cumsum(freq)


def db(x):
    return 20 * np.log10(np.maximum(x, 1e-12))


def shape(t, attack, release):
    """半余弦包络。"""
    edge = np.minimum(t / attack, (t[-1] - t) / release)
    return .5 - .5 * np.cos(np.pi * np.minimum(edge, 1))


def filt(x, freq, mode="bandpass", order=2):
    sos = sg.butter(order, freq, btype=mode, fs=SR, output="sos")
    return sg.sosfilt(sos, x, axis=0)


def noise(t, low, high, order=2):
    x = filt(rng.normal(size=t.size), [low, high], order=order)
    return x / (np.std(x) + 1e-12)


def play(at, x, volume, pan=0, room=0., hall=0.):
    """声像范围 -1 到 1，双声道等功率。跨过片尾仅截取有效采样。"""
    start = round(at * SR)
    assert start >= 0
    count = min(N - start, len(x))
    if count <= 0:
        return
    region = slice(start, start + count)
    angle = (pan + 1) * (np.pi / 4)
    for side, fraction in enumerate((np.cos(angle), np.sin(angle))):
        v = (x[:count] * (volume * fraction)).astype(np.float32)
        FX[region, side] += v
        if room:
            ROOM[region, side] += v * room
        if hall:
            HALL[region, side] += v * hall


def contact(at, gain, pan=0., scale=1., dry=False):
    """金属卡榫。转轴、止挡、弹片三者分别衰减，避免等音程的铃声。"""
    t = clock(.23 if dry else .52)
    v = .75 * noise(t, 800, 7500) * np.exp(-t * 172)
    v += noise(t, 210, 1050) * np.exp(-t * 77)
    for f, weight, rate in ((311, .7, 31), (748, .44, 42), (1324, .25, 21),
                            (2293, .16, 45), (4334, .12, 87), (5525, .066, 63)):
        v += weight * np.sin(t * TAU * f * scale * U(.992, 1.008)) * np.exp(-t * rate * (2 if dry else 1))
    play(at, np.tanh(v) * shape(t, .00035, .043), gain, pan, .38, .06 if dry else .19)


def impact(at, gain, scale=1., tail=1.):
    """低频撞击由冲击波、箱体变形、短促裂响和漫反射组成。"""
    t = clock(2.14 * tail)
    p = phase(scale * (37 + 13 * np.exp(-4 * t) + 84 * np.exp(-47 * t)))
    x = (np.sin(p) + .28 * np.sin(2.021 * p)) * np.exp(-t * 3.55 / tail)
    x += .46 * np.sin(phase(scale * (71 + 147 * np.exp(-t * 31)))) * np.exp(-13 * t)
    x += .28 * noise(t, 46, 136) * np.exp(-t * 4.1 / tail)
    x += .43 * noise(t, 121, 458) * np.exp(-t * 14)
    x += .29 * noise(t, 890, 6400) * np.exp(-t * 52)
    play(at, np.tanh(1.22 * x) * shape(t, .0012, .21), gain, 0., .37, .57)
    for pan in (-.78, .78):
        blast = .72 * noise(t, 218, 1050) * np.exp(-t * 5.8 / tail)
        blast += .48 * noise(t, 1260, 7800) * np.exp(-t * 12 / tail)
        play(at + U(.002, .009), blast * shape(t, .004, .19), gain * .27, pan, .24, .63)


def sweep(start, end, gain, direction=1, rise=True, grit=.36):
    """风压从低到高跨频段交接，叠加宽带噪声的移动共振。"""
    t = clock(end - start)
    u = t / t[-1] if rise else 1 - t / t[-1]
    env = u**2.05 * shape(t, .011, .011)
    for pan in (-.8, .55):
        x = noise(t, 96, 485) * (1.22 - .95 * u)
        x += noise(t, 460, 1800) * (.25 + .29 * u)
        x += noise(t, 1900, 8950) * u**2.1 * grit
        p = phase((134 + 1620 * u**3) * U(.94, 1.06))
        x += .55 * noise(t, 16, 218) * np.sin(p)
        play(start, env * x, gain, pan * direction, .23, .22)
    # 中间的近场气团掠过摄影机。
    close = env * noise(t, 67, 308) * .84
    play(start, close * (1 - u), gain, -.8 * direction)
    play(start, close * u, gain, .8 * direction)


def mesh(at, length, gain, pan, fast=False):
    """减速箱启动、咬合、惯性停车。细齿与主轴的角速度同步。"""
    t = clock(length)
    speed = (1 - np.exp(-t / .13)) * np.minimum(1, (length - t) / .23)**.7
    speed *= 1 + .025 * np.sin(TAU * 3.9 * t) + .019 * noise(t, 4, 18)
    p = phase((20 if fast else 13) * speed + 3)
    tooth = (.5 + .5 * np.cos(p))**16
    body = (.55 * noise(t, 180, 515) + .4 * noise(t, 640, 2450)) * (.21 + tooth)
    body += (.135 * np.sin(11 * p) + .044 * np.sin(31 * p)) * (.55 + tooth)
    play(at, body * shape(t, .037, .077), gain, pan, .38, .17)
    for ix in np.flatnonzero(np.diff(np.floor(p / TAU)) > 0):
        contact(at + t[ix], gain * U(.22, .51), pan + U(-.08, .08), U(.75, .94), True)


def rotor(at, end, gain, coax=False):
    """两副旋翼的桨叶通过频率有轻微差异，气流随机涨落造成拍振。"""
    t = clock(end - at)
    span = t[-1]
    for index, pan in enumerate((-.61, .61)):
        delay = .03 + index * .076
        u = np.maximum(t - delay, 0)
        rpm = 1 - np.exp(-u / (.47 if coax else .72))
        blade = (60 if coax else 42) * (1 + .043 * index)
        hz = (6 + blade * rpm) * (1 + .014 * noise(t, 1, 6) + .024 * np.sin(5.1 * u))
        p = phase(hz) + index * 1.9
        pulse = (.5 + .5 * np.cos(p))**4
        turbulence = .86 + .17 * noise(t, 3, 23)
        air = (.68 * noise(t, 92, 517) + .25 * noise(t, 680, 3430)) * (.3 + pulse)
        air += noise(t, 2900, 6700) * .066 * rpm
        air += .085 * np.sin(p * 5.5) + .023 * np.sin(p * 12)
        env = shape(t, .15, min(.74, span * .35)) * (.22 + .78 * rpm)
        play(at, air * turbulence * env, gain, pan, .19, .15)
        play(at, (.38 * np.sin(p) + .21 * np.sin(p * 2)) * env * turbulence, gain, .12 * pan)


def exhaust(at, gain, preview=False):
    """燃烧室建压、湍流、激波爆裂和喷口远去，低频居中，侧面分别扩散。"""
    t = clock(.925 if preview else 12.73)
    if preview:
        level = np.interp(t, [0, .072, .39, .59, .84], [.7, 1, .84, .68, 0])
    else:
        level = np.interp(t, [0, .11, .43, 1.32, 2.55, 3.15, 3.33, 4.1, 5.7, 6.52, 7.6, 9.1, 9.7, 10.6, 12.2, 12.73],
                          [.86, 1.1, 1., .72, .53, .41, .55, .42, .23, .34, .23, .14, .22, .17, .08, 0])
    close = .26 + .74 * np.exp(-t / 2.13)
    env = level * shape(t, .002, .19)
    piston = np.maximum(.31, 1 + .17 * noise(t, 4, 21) + .08 * noise(t, 25, 96))
    low = noise(t, 29, 101, 3) + .62 * noise(t, 91, 294)
    low += .63 * noise(t, 201, 940) * close
    play(at, np.tanh(low * .94) * piston * env, gain * .85, 0, .16, .12)
    for pan in (-.88, .88):
        rumble = .46 * noise(t, 145, 630) + .37 * noise(t, 544, 1670) * close
        rumble += .16 * noise(t, 1570, 5400) * (close + .25)
        crack = noise(t, 690, 8400) * np.maximum(0, noise(t, 16, 116) - 1.09)**2
        wavefront = np.tanh(rumble * 1.6 + .52 * crack * close)
        play(at, wavefront * env * piston, gain * .63, pan, .15, .12)


def cues():
    # 短促的预点火预告，随后硬切至标题吸气。
    impact(0, .55, 1.13, .55)
    exhaust(0, .37, True)
    sweep(1.64, 3.194, .137, -1)
    impact(3.2, .74, .93, 1.2)
    sweep(3.2, 3.83, .084, 1, False)
    # 实物齿轮、扫描、装桨的三种分量不同的机械触感。
    contact(4.8, .43, -.23, .69)
    contact(4.844, .18, .15, 1.19, True)
    mesh(4.895, 1.03, .129, -.17)
    sweep(5.982, 6.396, .095, 1)
    impact(6.4, .325, 1.6, .5)
    contact(6.4, .275, .32, .83)
    sweep(6.403, 7.06, .072, -1, False, .8)
    mesh(6.48, 1.234, .115, .32, True)
    sweep(7.74, 7.996, .082, -1)
    contact(8, .36, -.14, .67)
    contact(8.058, .216, .24, 1.4, True)
    contact(8.335, .14, .4, .93, True)
    rotor(8.81, 12.835, .164)
    sweep(9.025, 9.597, .084, 1)
    impact(9.6, .54, 1.04, .91)
    # 板卡微距，只留下几处开关接触和焦点切换。
    sweep(12.55, 12.793, .063, 1)
    contact(12.8, .218, -.34, 1.05, True)
    contact(12.841, .1, .34, 1.18, True)
    contact(14.4, .125, .28, 1.35, True)
    sweep(15.279, 15.995, .108, -1)
    impact(16, .50, 1.13, .97)
    sweep(16, 16.62, .081, 1, False)
    mesh(17.355, .663, .077, -.42)
    contact(18.043, .134, -.3, .78)
    sweep(18.81, 19.196, .075)
    contact(19.2, .185, .13, .6)
    rotor(19.2, 22.426, .216, True)
    # SIL 界面为短的宽带电磁触点，不做连续鼓机节奏。
    sweep(22.245, 22.399, .063, -1)
    for at, pan, gain in ((22.4, -.31, .147), (22.445, .1, .052), (24.04, .3, .06),
                          (25.6, .21, .095), (27.23, -.17, .06), (27.262, .17, .037)):
        contact(at, gain, pan, U(1.05, 1.43), True)
    sweep(28.8, 31.594, .189, 1, True, .49)
    sweep(30.84, 31.571, .077, -1, True, .44)
    # 喷流远去时让出中频；换机位时只补短风压，不加节奏层。
    impact(32, .95, .99, 1.28)
    exhaust(32, .602)
    sweep(34.845, 35.201, .089, -1)
    sweep(35.2, 35.757, .096, 1, False)
    sweep(37.96, 38.4, .083, 1)
    sweep(38.4, 39.27, .113, -1, False)
    sweep(41.27, 41.6, .072, -1)
    sweep(41.6, 42.11, .088, 1, False)
    sweep(43.892, 44.722, .126, 1)
    impact(44.8, .797, .9, 1.36)
    contact(44.803, .196, .09, .64)
    sweep(44.804, 45.67, .077, -1, False)


def space(bus, rt, delay, volume):
    """生成两组早期反射和频率相关的扩散尾声。"""
    t = clock(rt * 1.21)
    for ch in (0, 1):
        ir = noise(t, 155, 2150) * np.exp(-6.908 * t / rt)
        ir += .64 * noise(t, 2100, 6800) * np.exp(-11.5 * t / rt)
        ir *= shape(t, .021, .09)
        ir /= np.linalg.norm(ir)
        for dt, level in ((.004, .51), (.017, -.27), (.021, .18), (.032, -.15)):
            ir[round(SR * (dt + U(0, .005)))] += level
        lag = round(delay * SR)
        source = bus[:, ch] + .33 * bus[:, 1 - ch]
        FX[lag:, ch] += sg.oaconvolve(source, ir.astype(np.float32))[:N - lag] * volume


def render():
    """每次重置随机序列和混响总线，确保重复渲染得到相同的拟音。"""
    rng.bit_generator.state = np.random.default_rng(SEED).bit_generator.state
    for bus in (FX, ROOM, HALL):
        bus.fill(0)
    cues()
    space(ROOM, .44, .012, .35)
    space(HALL, 1.94, .037, .34)
    x = filt(FX, 27, "highpass", 3)
    x = filt(x, 14400, "lowpass", 2)
    # 给低频以中置的重心；软饱和控制喷流叠加峰，留出独立混音余量。
    side = filt((x[:, 0] - x[:, 1]) * .5, 125., "highpass")
    mid = x.mean(axis=1)
    x = np.column_stack((mid + side, mid - side))
    x = np.tanh(1.19 * x)
    # 预告骤静、倒数抽空与片尾收干均施加在混响之后。
    t = clock(T)
    amp = np.interp(t, [0, .743, .827, 1.64, 1.665, 31.555, 31.6, 32 - 1 / SR, 32, 46.76, 47.91, T],
                    [1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0])
    x *= (.5 - .5 * np.cos(np.pi * amp[:, None]))
    peak = max(np.max(np.abs(sg.resample_poly(c, 4, 1))) for c in x.T)
    x *= 10**(-4.2 / 20) / peak
    assert np.isfinite(x).all() and len(x) == N
    assert not x[round(31.6 * SR):32 * SR].any() and not x[-2400:].any()
    return x


def encode(x):
    """原始波形加入三角分布抖动，静音段保持全零，输出 24 位 PCM。"""
    dither = rng.random(x.shape) - rng.random(x.shape)
    q = np.rint(x * 8388607 + dither * (x != 0)).astype("<i4")
    assert np.max(np.abs(q)) < 8388607
    buffer = io.BytesIO()
    with wave.open(buffer, "wb") as wav:
        wav.setparams((2, 3, SR, N, "NONE", "not compressed"))
        wav.writeframes(q.view(np.uint8).reshape(-1, 4)[:, :3].tobytes())
    return buffer.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--out", type=Path, default=BASE)
    args = parser.parse_args()
    if not args.check and (args.out / "effects.wav").exists():
        parser.error("已有 effects.wav，请换新目录")
    x = render()
    data = encode(x)
    print("frame count", N, "bytes", len(data), "peak dBFS", round(db(abs(x).max()), 3))
    starts = [0, .84, 1.64, 3.2, 4.8, 6.4, 8, 9.6, 12.8, 16, 19.2, 22.4, 28.8, 31.6, 32, 35.2, 38.4, 41.6, 44.8, 47.91, T]
    for a, b in zip(starts, starts[1:]):
        y = x[round(a * SR):round(b * SR)]
        print(f"{a:5.2f} - {b:5.2f}   peak {db(abs(y).max()):6.1f}   rms {db(np.sqrt(np.mean(y*y))):6.1f} dBFS")
    if not args.check:
        args.out.mkdir(parents=True, exist_ok=True)
        with (args.out / "effects.wav").open("xb") as f:
            f.write(data)


if __name__ == "__main__":
    main()
