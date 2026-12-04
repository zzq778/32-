#!/usr/bin/env python3
"""Nano -> STM32 硬件在环探针（配合 BUILD_HW_TEST 固件）。

用法：
  python test/nano_hil.py status --elf build/HwTest/v1.0.elf
  python test/nano_hil.py comm   --elf build/HwTest/v1.0.elf
  python test/nano_hil.py zone   --elf build/HwTest/v1.0.elf
  python test/nano_hil.py enable --elf build/HwTest/v1.0.elf

依赖：pyserial、STM32CubeProgrammer CLI、arm-none-eabi-nm。
默认 COM3/230400，ST-Link SN 按本机填写；可用参数覆盖。
"""
import argparse
import os
import struct
import subprocess
import sys
import tempfile
import time

import serial

DEFAULT_CLI = r"C:\Users\ASUS\cubecli\STM32CubeCLT_1.22.0\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
DEFAULT_NM = r"C:\Users\ASUS\cubecli\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe"
DEFAULT_SN = "190019000E0000474735544E"

# TestNewHwTelemetry 字段偏移（4 字节对齐，见 test/test_new_hw.h）。
T = {
    "magic": 0, "loops": 4, "now": 8, "gen": 12, "count": 16,
    "target_type": 20, "target_x": 24, "target_y": 28, "target_yaw": 32,
    "rx_ms": 36, "cal": 40, "pose_x": 44, "pose_y": 48, "pose_theta": 52,
    "wheel_ok": 56, "wheel_deg0": 60, "wheel_deg1": 64,
    "wheel_ms0": 68, "wheel_ms1": 72, "wheel_enabled": 76,
    "wheel_failed": 80, "imu_cal": 84, "oled": 88, "error": 92,
    "enable_phase": 120, "enable_ack_seen": 124,
    "enable_on_ms": 128, "enable_off_ms": 132,
}
T_SIZE = 136


class Probe:
    def __init__(self, args):
        self.args = args
        self.addr = {}
        self.size = {}
        self._load_symbols()

    def _load_symbols(self):
        out = subprocess.check_output(
            [self.args.nm, "-S", self.args.elf], text=True, errors="replace")
        wanted = {"g_test_new_hw", "s_frame", "latest"}
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 4 and parts[3] in wanted:
                self.addr[parts[3]] = int(parts[0], 16)
                self.size[parts[3]] = int(parts[1], 16)
        for name in wanted:
            if name not in self.addr:
                raise SystemExit(f"ELF 中找不到符号 {name}，是否不是 BUILD_HW_TEST 固件？")

    def read(self, addr, size):
        path = os.path.join(tempfile.gettempdir(), "nano_hil_read.bin")
        cmd = [self.args.cli, "-c", "port=SWD", f"sn={self.args.sn}",
               "freq=200", "mode=HOTPLUG", "-u", hex(addr), str(size), path]
        p = subprocess.run(cmd, capture_output=True, text=True, errors="replace")
        if not os.path.exists(path) or os.path.getsize(path) != size:
            raise RuntimeError("ST-Link 读取失败：" + p.stdout[-300:])
        data = open(path, "rb").read()
        os.unlink(path)
        return data

    @staticmethod
    def u32(d, off):
        return struct.unpack_from("<I", d, off)[0]

    @staticmethod
    def i32(d, off):
        return struct.unpack_from("<i", d, off)[0]

    @staticmethod
    def f32(d, off):
        return struct.unpack_from("<f", d, off)[0]

    def telemetry(self):
        d = self.read(self.addr["g_test_new_hw"], T_SIZE)
        if self.u32(d, T["magic"]) != 0x48575431:
            raise RuntimeError("telemetry magic 不对，固件可能不是 HwTest")
        floats = ("pose_x", "pose_y", "pose_theta", "wheel_deg0", "wheel_deg1")
        signed = ("target_type", "target_x", "target_y", "target_yaw")
        return {k: (self.i32(d, v) if k in signed else self.u32(d, v))
                for k, v in T.items() if k not in floats}

    def pose(self):
        d = self.read(self.addr["g_test_new_hw"], T_SIZE)
        return (self.f32(d, T["pose_x"]), self.f32(d, T["pose_y"]),
                self.f32(d, T["pose_theta"]))

    def wheels(self):
        d = self.read(self.addr["g_test_new_hw"], T_SIZE)
        return (self.f32(d, T["wheel_deg0"]), self.f32(d, T["wheel_deg1"]))

    def frame(self):
        d = self.read(self.addr["s_frame"], self.size["s_frame"])
        count = d[256]
        gen = self.u32(d, 260)
        targets = []
        if 0 < count <= 32:
            for i in range(count):
                off = i * 8
                targets.append((d[off], struct.unpack_from("<hhh", d, off + 2)))
        return gen, count, targets

    def imu(self):
        d = self.read(self.addr["latest"], self.size["latest"])
        return struct.unpack_from("<hhhhhhI", d, 0)


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(targets, count=None, bad_crc=False):
    if count == 0xFF or len(targets) > 32:
        count, targets = 0xFF, ()
    elif count is not None and count != len(targets):
        raise ValueError("目标数量字段与记录数不一致")
    else:
        count = len(targets)
    b = bytearray([0xAA, 0x55, count])
    for target_type, x_mm, y_mm in targets:
        if not 0 <= target_type <= 5:
            raise ValueError("目标类别应在 0～5")
        b += struct.pack("<Bhhh", target_type, x_mm, y_mm, 0)
    c = crc16(b[2:])
    if bad_crc:
        c ^= 1
    b += struct.pack("<H", c)
    return bytes(b)


def send(args, data, wait=0.5):
    s = serial.Serial(args.port, args.baud, timeout=0.2)
    s.write(data)
    s.flush()
    time.sleep(wait)
    s.close()


def mode_status(p, args):
    t = p.telemetry()
    acc = p.imu()
    print(f"now={t['now']} ms  cal={t['cal']}  gen={t['gen']} count={t['count']}")
    print(f"pose={p.pose()}  wheel_ok={t['wheel_ok']} enabled={t['wheel_enabled']} "
          f"failed={t['wheel_failed']}")
    print(f"imu accel={acc[0:3]} gyro={acc[3:6]} ms={acc[6]}")
    print(f"enable_phase={t['enable_phase']} ack_seen={t['enable_ack_seen']} "
          f"on={t['enable_on_ms']} off={t['enable_off_ms']}")


def mode_comm(p, args):
    base = p.telemetry()
    base_gen = base["gen"]
    print(f"base gen={base_gen}")
    send(args, build_frame([(2, 1, 2)], bad_crc=True))
    t = p.telemetry()
    print("bad CRC:", "PASS" if t["gen"] == base_gen else "FAIL")
    send(args, build_frame([], count=0))
    t = p.telemetry()
    print("N=0:", "PASS" if t["gen"] == base_gen + 1 and t["count"] == 0 else "FAIL")
    targets = [(i % 4, i * 10, -i * 10) for i in range(32)]
    send(args, build_frame(targets), wait=0.6)
    t = p.telemetry()
    gen, count, target = p.frame()
    ok = t["gen"] == base_gen + 2 and t["count"] == 32 and len(target) == 32
    print("N=32:", "PASS" if ok else "FAIL", "last target", target[-1] if target else None)
    send(args, b"\x11" * 700)
    send(args, build_frame([(1, 7, 8)]))
    t = p.telemetry()
    ok = t["gen"] == base_gen + 3 and (t["target_type"], t["target_x"],
                                      t["target_y"], t["target_yaw"]) == (1, 7, 8, 0)
    print("noise->valid:", "PASS" if ok else "FAIL")


def mode_zone(p, args):
    before = p.pose()
    gen0 = p.telemetry()["gen"]
    send(args, build_frame([(4, 0, 0)]), wait=0.6)
    after = p.pose()
    gen1 = p.telemetry()["gen"]
    dx, dy, dt = (after[i] - before[i] for i in range(3))
    ok = gen1 == gen0 + 1 and abs(dx + 30) < 3 and abs(dy - 30) < 3 and abs(dt - 0.05) < 0.01
    print(f"zone delta x={dx:.3f} y={dy:.3f} theta={dt:.4f} "
          f"gen {gen0}->{gen1}: {'PASS' if ok else 'FAIL'}")


def mode_enable(p, args):
    last = None
    deadline = time.time() + args.timeout
    while time.time() < deadline:
        t = p.telemetry()
        key = (t["enable_phase"], t["wheel_enabled"], t["wheel_failed"],
               t["enable_ack_seen"])
        if key != last:
            deg = p.wheels()
            print(f"t={t['now']} phase={t['enable_phase']} enabled={t['wheel_enabled']} "
                  f"failed={t['wheel_failed']} ack_seen={t['enable_ack_seen']} "
                  f"on={t['enable_on_ms']} off={t['enable_off_ms']} "
                  f"deg={deg[0]:.3f}/{deg[1]:.3f}")
            last = key
        if t["enable_phase"] >= 2:
            break
        time.sleep(0.25)
    t = p.telemetry()
    ok = t["enable_phase"] >= 2 and t["enable_ack_seen"] == 1 and t["wheel_failed"] == 0
    print("enable/zero-speed handshake:", "PASS" if ok else "FAIL")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["status", "comm", "zone", "enable"])
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--baud", type=int, default=230400)
    ap.add_argument("--elf", default="build/HwTest/v1.0.elf")
    ap.add_argument("--cli", default=DEFAULT_CLI)
    ap.add_argument("--nm", default=DEFAULT_NM)
    ap.add_argument("--sn", default=DEFAULT_SN)
    ap.add_argument("--timeout", type=float, default=15.0)
    args = ap.parse_args()
    p = Probe(args)
    {"status": mode_status, "comm": mode_comm, "zone": mode_zone,
     "enable": mode_enable}[args.mode](p, args)


if __name__ == "__main__":
    main()
