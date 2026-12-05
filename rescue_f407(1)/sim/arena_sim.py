"""
ULTRA-REALISTIC 2D Rigid-Body Physics + Exact Hexagonal Gear-Claw +
REAL K230 Continuous-Frame Pipeline:
  - 3D CSI1 projection + depth-sorted pixel occlusion (blocks + opponent)
  - 70ms Exposure->UART latency queue + REAL config.py & tracker.py
  - Motion-blur miss boost during fast turns (|w| > 1.5 rad/s)
  - Distance-scaled monocular homography noise (sigma ~ 2 + 12*r^2 mm)
  - 2-stage zone_locator (>1300mm far coarse -> <=1300mm near fine)
  - 80x40mm Orange casualty oriented 2-circle capsule rigid body (rotates on hit!)
  - Start-zone speed bumps slip/yaw perturbation + +-2% wheel slip + 0.05 deg/s IMU drift
  - 30mm safe-zone rim / divider physics & official -10 rim/wrong-zone penalties
Runs 100% REAL STM32 C firmware compiled into sim_firmware.dll via ctypes!
"""
import collections
import ctypes
import math
import os
import struct
import sys
import numpy as np
import cv2

K230_SRC_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "src", "k230_vision"))
if K230_SRC_DIR not in sys.path:
    sys.path.insert(0, K230_SRC_DIR)
import config as k230_cfg
from tracker import BlockTracker, ZoneTracker

PI = math.pi
SQRT3 = math.sqrt(3.0)
FIELD_HALF = 1500.0
TRACK_MM = 173.94
WHEEL_D_MM = 65.0
WHEEL_MM_PER_DEG = PI * WHEEL_D_MM / 360.0
GYRO_LSB_PER_DPS = 131.2

# Exact physical robot + symmetric hexagonal gear-claw geometry (zero wall thickness)
FRONT_BUMPER_X = 76.0
HEX_SIDE = 68.0
HEX_CENTER_X = FRONT_BUMPER_X + HEX_SIDE       # 144.0 mm
HEX_TIP_X = FRONT_BUMPER_X + 2.0 * HEX_SIDE    # 212.0 mm
HEX_APOTHEM = HEX_SIDE * SQRT3 * 0.5           # 58.89 mm
CLAW_OPEN_RAD = math.radians(30.0)

LEFT_ARM_BASE = [
    (0.0, 0.0),
    (HEX_SIDE * 0.5, HEX_APOTHEM),
    (HEX_SIDE * 1.5, HEX_APOTHEM),
    (HEX_SIDE * 2.0, 0.0),
]
RIGHT_ARM_BASE = [(x, -y) for (x, y) in LEFT_ARM_BASE]

# Real K230 CSI1 camera calibration
CAM_H_MM = k230_cfg.CAM_HEIGHT_M * 1000.0
CAM_PITCH_RAD = math.radians(k230_cfg.CAM_PITCH_DOWN_DEG)
CAM_OFF_X_MM = k230_cfg.CAM_TO_AXLE_X_M * 1000.0
CAM_OFF_Y_MM = k230_cfg.CAM_TO_AXLE_Y_M * 1000.0
CAM_FX = k230_cfg.CAM_FX
CAM_FY = k230_cfg.CAM_FY
CAM_CX = k230_cfg.CAM_CX
CAM_CY = k230_cfg.CAM_CY
IMG_W = float(k230_cfg.CALIB_W)
IMG_H = float(k230_cfg.CALIB_H)
PIPELINE_LATENCY_MS = 70

START_POSES = [
    (-1270.3,  1301.5,  0.0),
    (-1301.5,  1270.3, -PI * 0.5),
    ( 1270.3,  1301.5,  PI),
    ( 1301.5,  1270.3, -PI * 0.5),
    (-1270.3, -1301.5,  0.0),
    (-1301.5, -1270.3,  PI * 0.5),
    ( 1270.3, -1301.5,  PI),
    ( 1301.5, -1270.3,  PI * 0.5),
]

STATE_NAMES = ["BOOT_OPEN", "SEARCH", "APPROACH", "RETURN", "DELIVER", "UNSTICK"]
BLOCK_COLORS_BGR = {
    0: (60, 210, 60),    # green (normal 5pt, 40mm cube)
    1: (45, 45, 45),     # black (core 10pt, 40mm tetrahedron)
    2: (0, 140, 255),    # orange (casualty 15pt, 80x40x40mm)
    3: (240, 190, 60),   # light blue (danger!, 40mm cube)
}
BLOCK_HEIGHT_MM = {0: 40.0, 1: 32.66, 2: 40.0, 3: 40.0}


class MissionStatus(ctypes.Structure):
    _fields_ = [
        ("magic", ctypes.c_uint32),
        ("state", ctypes.c_uint32),
        ("substate", ctypes.c_uint32),
        ("now_ms", ctypes.c_uint32),
        ("unlocked", ctypes.c_uint32),
        ("holding_cargo", ctypes.c_uint32),
        ("cargo_mode", ctypes.c_uint32),
        ("target_type", ctypes.c_uint32),
        ("capture_count", ctypes.c_uint32),
        ("deliver_count", ctypes.c_uint32),
        ("normal_delivered", ctypes.c_uint32),
        ("unstick_count", ctypes.c_uint32),
        ("pocket_reject_count", ctypes.c_uint32),
        ("blue_avoid_count", ctypes.c_uint32),
    ]


def claw_arms_body(open_ratio: float):
    ang = CLAW_OPEN_RAD * max(0.0, min(1.0, open_ratio))
    ca, sa = math.cos(ang), math.sin(ang)
    left = [(FRONT_BUMPER_X + ca * x - sa * y, sa * x + ca * y) for (x, y) in LEFT_ARM_BASE]
    right = [(FRONT_BUMPER_X + ca * x + sa * y, -sa * x + ca * y) for (x, y) in RIGHT_ARM_BASE]
    return left, right


def point_in_closed_hex(bx, by, margin=0.0):
    a = HEX_SIDE + margin
    dx = abs(bx - HEX_CENTER_X)
    dy = abs(by)
    return (dy <= a * SQRT3 * 0.5) and ((dy + SQRT3 * dx) <= SQRT3 * a)


def closest_point_on_segment(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    l2 = vx * vx + vy * vy
    if l2 < 1e-6:
        return ax, ay
    t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / l2))
    return ax + t * vx, ay + t * vy


def project_body_3d_to_pixel(bx, by, bz):
    fx = bx - CAM_OFF_X_MM
    fy = by - CAM_OFF_Y_MM
    fz = bz - CAM_H_MM
    cp = math.cos(CAM_PITCH_RAD)
    sp = math.sin(CAM_PITCH_RAD)
    xc = -fy
    zc = fx * cp - fz * sp
    yc = -fx * sp - fz * cp
    if zc <= 20.0:
        return None
    u = CAM_FX * (xc / zc) + CAM_CX
    v = CAM_FY * (yc / zc) + CAM_CY
    return u, v, zc


def project_block_bbox(bx, by, half_l, half_w, yaw_body, h_mm):
    """Project oriented 3D cuboid (e.g. 80x40x40 orange or 40x40x40 cube) to 1920x1080 pixel bbox."""
    c, s = math.cos(yaw_body), math.sin(yaw_body)
    us, vs, zs = [], [], []
    for sx in (-half_l, half_l):
        for sy in (-half_w, half_w):
            wx = bx + c * sx - s * sy
            wy = by + s * sx + c * sy
            for pz in (0.0, h_mm):
                res = project_body_3d_to_pixel(wx, wy, pz)
                if res is not None:
                    us.append(res[0])
                    vs.append(res[1])
                    zs.append(res[2])
    if len(us) < 4:
        return None
    u1, u2 = min(us), max(us)
    v1, v2 = min(vs), max(vs)
    cu1 = max(0.0, min(IMG_W, u1))
    cu2 = max(0.0, min(IMG_W, u2))
    cv1 = max(0.0, min(IMG_H, v1))
    cv2 = max(0.0, min(IMG_H, v2))
    if (cu2 - cu1) < 10.0 or (cv2 - cv1) < 8.0:
        return None
    full_area = max(1.0, (u2 - u1) * (v2 - v1))
    if ((cu2 - cu1) * (cv2 - cv1)) / full_area < 0.25:
        return None
    return (cu1, cv1, cu2, cv2, min(zs))


def visible_fraction_after_occluders(bbox, occluders):
    u1, v1, u2, v2 = bbox[:4]
    if not occluders:
        return 1.0, 0.0
    overlapping = [o for o in occluders if o[2] > u1 and o[0] < u2 and o[3] > v1 and o[1] < v2]
    if not overlapping:
        return 1.0, 0.0
    vis = 0
    u_shift_sum = 0.0
    u_mid = 0.5 * (u1 + u2)
    w = max(1.0, u2 - u1)
    for ix in range(5):
        su = u1 + (ix + 0.5) * 0.2 * (u2 - u1)
        for iy in range(5):
            sv = v1 + (iy + 0.5) * 0.2 * (v2 - v1)
            blocked = False
            for ou1, ov1, ou2, ov2 in overlapping:
                if ou1 <= su <= ou2 and ov1 <= sv <= ov2:
                    blocked = True
                    break
            if not blocked:
                vis += 1
                u_shift_sum += (su - u_mid) / w
    if vis == 0:
        return 0.0, 0.0
    return vis / 25.0, u_shift_sum / vis


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def pack_k230_frame(targets):
    targets = targets[:32]
    payload = bytearray([len(targets)])
    for t, x, y, yaw_cdeg in targets:
        xi = max(-32768, min(32767, int(round(x))))
        yi = max(-32768, min(32767, int(round(y))))
        yiw = max(-18000, min(17999, int(round(yaw_cdeg))))
        payload.extend(struct.pack("<Bhhh", t, xi, yi, yiw))
    crc = crc16_ccitt_false(payload)
    return bytes([0xAA, 0x55]) + bytes(payload) + struct.pack("<H", crc)


def wrap_angle(a):
    return (a + PI) % (2.0 * PI) - PI


def make_official_blocks(rng, jitter_mm=8.0):
    blocks = []
    def add(btype, x, y, half_l, half_w, phi=0.0):
        blocks.append({
            "type": btype,
            "x": x + rng.uniform(-jitter_mm, jitter_mm),
            "y": y + rng.uniform(-jitter_mm, jitter_mm),
            "phi": phi + rng.uniform(-0.15, 0.15),
            "vx": 0.0, "vy": 0.0, "vphi": 0.0,
            "hl": half_l, "hw": half_w,
            "r": max(half_w, 20.0),      # capsule radius (20mm for 40mm width)
            "h": BLOCK_HEIGHT_MM[btype],
            "scored_own": False,
        })
    # Official 6x4 central array: orange 80x40 lies horizontally (phi=0)
    add(2, -180.0, 135.0, 40.0, 20.0, 0.0)
    add(1, -45.0,  135.0, 20.0, 20.0, 0.0)
    add(3,  45.0,  135.0, 20.0, 20.0, 0.0)
    add(2,  180.0, 135.0, 40.0, 20.0, 0.0)

    add(3, -225.0, 45.0, 20.0, 20.0)
    for cx in (-135.0, -45.0, 45.0, 135.0):
        add(0, cx, 45.0, 20.0, 20.0)
    add(1,  225.0, 45.0, 20.0, 20.0)

    add(1, -225.0, -45.0, 20.0, 20.0)
    for cx in (-135.0, -45.0, 45.0, 135.0):
        add(0, cx, -45.0, 20.0, 20.0)
    add(3,  225.0, -45.0, 20.0, 20.0)

    add(2, -180.0, -135.0, 40.0, 20.0, 0.0)
    add(3, -45.0,  -135.0, 20.0, 20.0)
    add(1,  45.0,  -135.0, 20.0, 20.0)
    add(2,  180.0, -135.0, 40.0, 20.0, 0.0)
    return blocks


def block_subspheres(b):
    """Orange 80x40 block = 2 overlapping circles of r=20 at +-20mm along phi; cubes = 1 circle r=20."""
    if b["type"] == 2:
        c, s = math.cos(b["phi"]), math.sin(b["phi"])
        return [
            (b["x"] - 20.0 * c, b["y"] - 20.0 * s, 20.0, -20.0),
            (b["x"] + 20.0 * c, b["y"] + 20.0 * s, 20.0, +20.0),
        ]
    return [(b["x"], b["y"], 20.0, 0.0)]


class ArenaSim:
    def __init__(self, dll_path, start_pose_id=2, own_side="blue",
                 with_opponent=False, seed=42):
        self.dll = ctypes.CDLL(dll_path)
        self.dll.sim_init.argtypes = [ctypes.c_uint8, ctypes.c_uint32]
        self.dll.sim_push_uart.argtypes = [ctypes.c_char_p, ctypes.c_uint16]
        self.dll.sim_step.argtypes = [
            ctypes.c_uint32,
            ctypes.c_int16, ctypes.c_int16, ctypes.c_int16,
            ctypes.c_int16, ctypes.c_int16, ctypes.c_int16,
            ctypes.c_float, ctypes.c_float, ctypes.c_uint8,
            ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_uint8),
        ]
        self.dll.sim_get_status.argtypes = [ctypes.POINTER(MissionStatus)]

        self.rng = np.random.default_rng(seed)
        self.start_pose_id = start_pose_id
        self.own_side = own_side

        self.block_tracker = BlockTracker(k230_cfg)
        self.zone_tracker = ZoneTracker(k230_cfg)
        self.uart_delay_queue = collections.deque()
        self.motor_cmd_queue = collections.deque()  # 15ms motor bus latency
        self.occluded_events = 0
        self.total_proj_blocks = 0

        sx, sy, stheta = START_POSES[start_pose_id - 1]
        self.rx, self.ry, self.rth = sx, sy, stheta
        self.actual_v = 0.0
        self.actual_omega = 0.0
        self.wheel_deg_l = 0.0
        self.wheel_deg_r = 0.0
        self.claw_state = 0
        self.prev_claw_state = 0
        self.claw_open_ratio = 1.0
        self.claw_target_ratio = 1.0
        self.gyro_bias_lsb = float(self.rng.uniform(-15.0, 15.0))
        self.gyro_drift_dps = float(self.rng.uniform(-0.05, 0.05))  # realistic BMI270 slow drift

        self.blocks = make_official_blocks(self.rng)

        self.with_opponent = with_opponent
        self.opp_x = 0.0
        self.opp_y = 650.0 if own_side == "blue" else -650.0
        self.opp_vx = 180.0
        self.opp_vy = 110.0
        self.opp_r = 110.0
        self.opp_h = 200.0
        self.contact_ms = 0
        self.max_contact_ms = 0

        if own_side == "blue":
            self.own_supply = (150.0, -1350.0, -PI * 0.5)
            self.own_casualty = (-150.0, -1350.0, -PI * 0.5)
            self.own_y_sign = -1.0
        else:
            self.own_supply = (-150.0, 1350.0, PI * 0.5)
            self.own_casualty = (150.0, 1350.0, PI * 0.5)
            self.own_y_sign = 1.0

        self.ref_unlocked = False
        self.dq_reason = None
        self.score = 0
        self.wrong_penalties = 0
        self.rim_penalties = 0
        self.opp_zone_entries = 0
        self.in_opp_zone_prev = False
        self.scored_blocks_by_type = {0: 0, 1: 0, 2: 0}

        self.dll.sim_init(start_pose_id, 0)

    def _in_own_inner_clean(self, x, y, r=20.0):
        """Cleanly inside 600x300 inner subzone (not straddling the 30mm front rim or divider)."""
        if abs(x) > 300.0 - r * 0.5:
            return False
        if abs(x) < 12.0:  # straddling central divider
            return False
        if self.own_y_sign < 0:
            return (-1500.0 + r * 0.5 <= y <= -1200.0 - r * 0.5)
        return (1200.0 + r * 0.5 <= y <= 1500.0 - r * 0.5)

    def _in_any_safe_outer(self, x, y):
        return (-330.0 <= x <= 330.0) and (y <= -1140.0 or y >= 1140.0)

    def _in_opp_safe_outer(self, x, y):
        if self.own_y_sign < 0:
            return (-330.0 <= x <= 330.0) and (y >= 1140.0)
        return (-330.0 <= x <= 330.0) and (y <= -1140.0)

    def _on_speed_bump(self, x, y):
        """Approximate speed-bump bands adjacent to the four 300x300 corner start zones."""
        return (abs(x) > 850.0 and abs(y) > 850.0) and (abs(x) < 1250.0 or abs(y) < 1250.0)

    def _world_to_body(self, wx, wy):
        dx = wx - self.rx
        dy = wy - self.ry
        c = math.cos(self.rth)
        s = math.sin(self.rth)
        return c * dx + s * dy, -s * dx + c * dy

    def _body_to_world(self, bx, by):
        c = math.cos(self.rth)
        s = math.sin(self.rth)
        return self.rx + c * bx - s * by, self.ry + s * bx + c * by

    def _update_claw_kinematics(self, dt_s):
        if self.claw_state == 0:
            self.claw_target_ratio = 1.0
        elif self.claw_state == 1:
            self.claw_target_ratio = 0.0
        elif self.prev_claw_state == 0:
            self.claw_target_ratio = 0.0
        elif self.prev_claw_state == 1:
            self.claw_target_ratio = 1.0
        self.prev_claw_state = self.claw_state

        rate = 1.0 / 2.5
        diff = self.claw_target_ratio - self.claw_open_ratio
        step = max(-rate * dt_s, min(rate * dt_s, diff))
        self.claw_open_ratio = max(0.0, min(1.0, self.claw_open_ratio + step))

    def _resolve_physics(self, v_cmd, w_cmd, dt_s):
        self._update_claw_kinematics(dt_s)
        old_x, old_y, old_th = self.rx, self.ry, self.rth

        # Realistic wheel slip (+-2% normal, +-8% + yaw jitter on start-zone speed bumps)
        slip_scale = float(self.rng.normal(1.0, 0.02))
        bump_yaw_noise = 0.0
        if self._on_speed_bump(old_x, old_y) and abs(v_cmd) > 50.0:
            slip_scale = float(self.rng.normal(0.94, 0.06))
            bump_yaw_noise = float(self.rng.normal(0.0, 0.12))

        trapped = []
        if self.claw_open_ratio < 0.15:
            for b in self.blocks:
                bx, by = self._world_to_body(b["x"], b["y"])
                if point_in_closed_hex(bx, by, margin=-4.0):
                    trapped.append((b, bx, by, wrap_angle(b["phi"] - old_th)))

        new_th = wrap_angle(old_th + (w_cmd * slip_scale + bump_yaw_noise) * dt_s)
        mid_th = old_th + 0.5 * wrap_angle(new_th - old_th)
        new_x = old_x + (v_cmd * slip_scale) * dt_s * math.cos(mid_th)
        new_y = old_y + (v_cmd * slip_scale) * dt_s * math.sin(mid_th)

        wall_lim = FIELD_HALF - 115.0
        new_x = max(-wall_lim, min(wall_lim, new_x))
        new_y = max(-wall_lim, min(wall_lim, new_y))

        touching_opp = False
        if self.with_opponent:
            self.opp_x += self.opp_vx * dt_s
            self.opp_y += self.opp_vy * dt_s
            if abs(self.opp_x) > 1050.0:
                self.opp_vx = -self.opp_vx
            if abs(self.opp_y) > 950.0:
                self.opp_vy = -self.opp_vy
            dx = new_x - self.opp_x
            dy = new_y - self.opp_y
            dist = math.hypot(dx, dy)
            min_d = 125.0 + self.opp_r
            if dist < min_d and dist > 1e-3:
                touching_opp = True
                push = min_d - dist
                new_x += (dx / dist) * push
                new_y += (dy / dist) * push
                new_x = max(-wall_lim, min(wall_lim, new_x))
                new_y = max(-wall_lim, min(wall_lim, new_y))

        if touching_opp:
            self.contact_ms += int(round(dt_s * 1000))
            self.max_contact_ms = max(self.max_contact_ms, self.contact_ms)
        else:
            self.contact_ms = 0

        actual_ds = (new_x - old_x) * math.cos(mid_th) + (new_y - old_y) * math.sin(mid_th)
        actual_dth = wrap_angle(new_th - old_th)
        self.rx, self.ry, self.rth = new_x, new_y, new_th
        self.actual_v = actual_ds / dt_s
        self.actual_omega = actual_dth / dt_s

        # Encoder measures motor shaft (slightly higher than ground when slipping on bump)
        enc_ds = actual_ds / max(0.75, slip_scale) if abs(actual_ds) > 0.05 else 0.0
        dl_mm = enc_ds - actual_dth * TRACK_MM * 0.5
        dr_mm = enc_ds + actual_dth * TRACK_MM * 0.5
        self.wheel_deg_l += dl_mm / WHEEL_MM_PER_DEG
        self.wheel_deg_r -= dr_mm / WHEEL_MM_PER_DEG

        trapped_set = set()
        for b, bx, by, rel_phi in trapped:
            trapped_set.add(id(b))
            bx = max(FRONT_BUMPER_X + b["r"] + 4.0, min(HEX_TIP_X - b["r"] - 4.0, bx))
            by = max(-(HEX_APOTHEM - b["r"] - 2.0), min(HEX_APOTHEM - b["r"] - 2.0, by))
            wx, wy = self._body_to_world(bx, by)
            b["x"], b["y"] = wx, wy
            b["phi"] = wrap_angle(new_th + rel_phi)
            b["vx"], b["vy"], b["vphi"] = 0.0, 0.0, 0.0

        left_arm, right_arm = claw_arms_body(self.claw_open_ratio)
        jaw_segs = [
            (left_arm[0], left_arm[1]),
            (left_arm[1], left_arm[2]),
            (left_arm[2], left_arm[3]),
            (right_arm[0], right_arm[1]),
            (right_arm[1], right_arm[2]),
            (right_arm[2], right_arm[3]),
        ]

        # Resolve chassis + 6 thin-wall jaw segments against each block's subspheres (capsule for orange!)
        for b in self.blocks:
            if id(b) in trapped_set:
                continue
            for sx_w, sy_w, sr, arm_off in block_subspheres(b):
                bx, by = self._world_to_body(sx_w, sy_w)
                # Chassis box
                cx = max(-110.0, min(FRONT_BUMPER_X, bx))
                cy = max(-95.0, min(95.0, by))
                dx, dy = bx - cx, by - cy
                d = math.hypot(dx, dy)
                if d < sr:
                    if d < 1e-3:
                        dx, dy, d = 1.0, 0.0, 1.0
                    pen = sr - d + 0.5
                    nx_b, ny_b = dx / d, dy / d
                    wx0, wy0 = self._body_to_world(bx, by)
                    wx1, wy1 = self._body_to_world(bx + nx_b * pen, by + ny_b * pen)
                    dwx, dwy = wx1 - wx0, wy1 - wy0
                    b["x"] += dwx
                    b["y"] += dwy
                    b["vx"] += (dwx / dt_s) * 0.32
                    b["vy"] += (dwy / dt_s) * 0.32
                    if arm_off != 0.0:
                        # Torque rotates 80x40 orange capsule!
                        rx_a = arm_off * math.cos(b["phi"])
                        ry_a = arm_off * math.sin(b["phi"])
                        b["vphi"] += (rx_a * dwy - ry_a * dwx) * 0.004

                # 6 thin-wall jaw segments
                bx, by = self._world_to_body(
                    b["x"] + arm_off * math.cos(b["phi"]),
                    b["y"] + arm_off * math.sin(b["phi"]),
                )
                for (ax, ay), (ex, ey) in jaw_segs:
                    qx, qy = closest_point_on_segment(bx, by, ax, ay, ex, ey)
                    dx, dy = bx - qx, by - qy
                    d = math.hypot(dx, dy)
                    if d < sr:
                        if d < 1e-3:
                            dx, dy = bx - HEX_CENTER_X, by
                            d = math.hypot(dx, dy) or 1.0
                        pen = sr - d + 0.5
                        nx_b, ny_b = dx / d, dy / d
                        wx0, wy0 = self._body_to_world(bx, by)
                        wx1, wy1 = self._body_to_world(bx + nx_b * pen, by + ny_b * pen)
                        dwx, dwy = wx1 - wx0, wy1 - wy0
                        b["x"] += dwx
                        b["y"] += dwy
                        b["vx"] += (dwx / dt_s) * 0.38
                        b["vy"] += (dwy / dt_s) * 0.38
                        if arm_off != 0.0:
                            rx_a = arm_off * math.cos(b["phi"])
                            ry_a = arm_off * math.sin(b["phi"])
                            b["vphi"] += (rx_a * dwy - ry_a * dwx) * 0.005
                        bx += nx_b * pen
                        by += ny_b * pen

        # Block-vs-block pushing/scattering (capsule-aware)
        for _ in range(3):
            n = len(self.blocks)
            for i in range(n):
                bi = self.blocks[i]
                si_list = block_subspheres(bi)
                for j in range(i + 1, n):
                    bj = self.blocks[j]
                    # Quick bounding reject
                    if abs(bi["x"] - bj["x"]) > 85.0 or abs(bi["y"] - bj["y"]) > 85.0:
                        continue
                    for sxi, syi, ri, _ in si_list:
                        for sxj, syj, rj, _ in block_subspheres(bj):
                            dx, dy = sxj - sxi, syj - syi
                            d = math.hypot(dx, dy)
                            min_d = ri + rj
                            if d < min_d and d > 1e-3:
                                ov = 0.5 * (min_d - d)
                                nx, ny = dx / d, dy / d
                                if id(bi) in trapped_set:
                                    bj["x"] += nx * ov * 2.0
                                    bj["y"] += ny * ov * 2.0
                                    bj["vx"] += nx * ov * 20.0
                                    bj["vy"] += ny * ov * 20.0
                                elif id(bj) in trapped_set:
                                    bi["x"] -= nx * ov * 2.0
                                    bi["y"] -= ny * ov * 2.0
                                    bi["vx"] -= nx * ov * 20.0
                                    bi["vy"] -= ny * ov * 20.0
                                else:
                                    bi["x"] -= nx * ov
                                    bi["y"] -= ny * ov
                                    bj["x"] += nx * ov
                                    bj["y"] += ny * ov

        for b in self.blocks:
            if id(b) not in trapped_set:
                b["x"] += b["vx"] * dt_s
                b["y"] += b["vy"] * dt_s
                b["phi"] = wrap_angle(b["phi"] + b["vphi"] * dt_s)
                b["vx"] *= 0.80
                b["vy"] *= 0.80
                b["vphi"] *= 0.75
                if abs(b["vx"]) < 1.0: b["vx"] = 0.0
                if abs(b["vy"]) < 1.0: b["vy"] = 0.0
            lim = FIELD_HALF - b["r"]
            b["x"] = max(-lim, min(lim, b["x"]))
            b["y"] = max(-lim, min(lim, b["y"]))
            # Central divider wall at x=0 inside safe zones
            if abs(b["y"]) > 1200.0 and abs(b["x"]) < b["r"] + 4.0:
                b["x"] = math.copysign(b["r"] + 4.0, b["x"] if b["x"] != 0 else 1.0)

        return self.actual_omega

    def _referee_check(self):
        in_opp = self._in_opp_safe_outer(self.rx, self.ry)
        if in_opp and not self.in_opp_zone_prev:
            self.opp_zone_entries += 1
            self.score = max(0, self.score - 5)
        self.in_opp_zone_prev = in_opp

        for b in self.blocks:
            x, y, t = b["x"], b["y"], b["type"]
            if t == 3 and self._in_any_safe_outer(x, y):
                if not self.dq_reason:
                    self.dq_reason = f"BLUE_IN_SAFE_ZONE({x:.0f},{y:.0f})"
                return

            if b["scored_own"]:
                continue

            if self._in_own_inner_clean(x, y, b["r"]):
                bx, by = self._world_to_body(x, y)
                if self.claw_open_ratio < 0.5 and point_in_closed_hex(bx, by, margin=4.0):
                    continue
                b["scored_own"] = True
                in_supply = (x > 0.0) if (self.own_y_sign < 0) else (x < 0.0)
                if t == 0:
                    if in_supply:
                        self.ref_unlocked = True
                        self.score += 5
                        self.scored_blocks_by_type[0] += 1
                    else:
                        self.wrong_penalties += 1
                        self.score -= 10
                elif t == 1:
                    if not self.ref_unlocked:
                        if not self.dq_reason:
                            self.dq_reason = "CORE_BEFORE_GREEN_UNLOCK"
                    elif in_supply:
                        self.score += 10
                        self.scored_blocks_by_type[1] += 1
                    else:
                        self.wrong_penalties += 1
                        self.score -= 10
                elif t == 2:
                    if not self.ref_unlocked:
                        if not self.dq_reason:
                            self.dq_reason = "CASUALTY_BEFORE_GREEN_UNLOCK"
                    elif not in_supply:
                        self.score += 15
                        self.scored_blocks_by_type[2] += 1
                    else:
                        self.wrong_penalties += 1
                        self.score -= 10

    def _capture_k230_frame(self):
        """Ultra-realistic K230 frame: 3D oriented bbox projection, pixel occlusion, motion blur, real tracker.py."""
        fast_turn = abs(self.actual_omega) > 1.5
        blur_miss = 0.12 if fast_turn else 0.029
        blur_noise_mul = 1.5 if fast_turn else 1.0

        proj_items = []
        if self.with_opponent:
            obx, oby = self._world_to_body(self.opp_x, self.opp_y)
            if obx > 50.0:
                obb = project_block_bbox(obx, oby, self.opp_r, self.opp_r, 0.0, self.opp_h)
                if obb is not None:
                    proj_items.append(("opp", obb, obx, oby, None))

        for b in self.blocks:
            bx, by = self._world_to_body(b["x"], b["y"])
            cam_x = bx - CAM_OFF_X_MM
            if cam_x < k230_cfg.VALID_CAM_X_MIN_M * 1000.0 or cam_x > k230_cfg.VALID_CAM_X_MAX_M * 1000.0:
                continue
            if abs(by - CAM_OFF_Y_MM) > k230_cfg.VALID_CAM_Y_ABS_MAX_M * 1000.0:
                continue
            rel_phi = wrap_angle(b["phi"] - self.rth)
            bb = project_block_bbox(bx, by, b["hl"], b["hw"], rel_phi, b["h"])
            if bb is not None:
                proj_items.append(("block", bb, bx, by, b))

        proj_items.sort(key=lambda item: item[1][4])

        occluders = []
        raw_block_obs = []
        for kind, bb, bx, by, b in proj_items:
            if kind == "opp":
                occluders.append(bb[:4])
                continue

            self.total_proj_blocks += 1
            vis_frac, u_shift = visible_fraction_after_occluders(bb, occluders)
            occluders.append(bb[:4])

            if vis_frac < 0.35:
                self.occluded_events += 1
                continue
            if vis_frac < 0.65 and self.rng.random() > (vis_frac - 0.15):
                self.occluded_events += 1
                continue
            if self.rng.random() < blur_miss:
                continue

            r_m = math.hypot(bx, by) * 0.001
            sig_xy = (2.0 + 12.0 * (r_m * r_m)) * blur_noise_mul
            lat_bias = -u_shift * b["r"] * 1.2
            nx = bx + float(self.rng.normal(0.0, sig_xy))
            ny = by + lat_bias + float(self.rng.normal(0.0, sig_xy))
            score = float(max(0.20, min(0.98, 0.88 * vis_frac + self.rng.normal(0.0, 0.06))))
            raw_block_obs.append({
                "type": b["type"],
                "x_m": nx * 0.001,
                "y_m": ny * 0.001,
                "score": score,
            })

        tracked_blocks = self.block_tracker.update(raw_block_obs)

        raw_zone_obs = []
        zcx = 0.5 * (self.own_supply[0] + self.own_casualty[0])
        zcy = 0.5 * (self.own_supply[1] + self.own_casualty[1])
        zyaw_w = self.own_supply[2]
        zbx, zby = self._world_to_body(zcx, zcy)
        z_rng = math.hypot(zbx, zby)
        z_ang = math.atan2(zby, zbx)
        z_visible = False
        if 200.0 <= z_rng <= 2900.0 and abs(z_ang) <= math.radians(46.0):
            zbb = project_block_bbox(zbx, zby, 150.0, 300.0, wrap_angle(zyaw_w - self.rth), 30.0)
            if zbb is not None:
                opp_occ = [item[1][:4] for item in proj_items if item[0] == "opp" and item[1][4] < zbb[4]]
                z_vis_frac, _ = visible_fraction_after_occluders(zbb, opp_occ)
                if z_vis_frac >= 0.45 and self.rng.random() >= (0.06 if fast_turn else 0.02):
                    z_visible = True

        if z_visible:
            is_coarse = (z_rng > 1300.0)
            r_m = z_rng * 0.001
            if is_coarse:
                sig_z = (8.0 + 18.0 * (r_m * r_m)) * blur_noise_mul
                rel_yaw = wrap_angle(z_ang + math.radians(float(self.rng.normal(0.0, 6.0))))
            else:
                sig_z = (4.0 + 8.0 * (r_m * r_m)) * blur_noise_mul
                rel_yaw = wrap_angle((zyaw_w - self.rth) + math.radians(float(self.rng.normal(0.0, 1.5))))
            nx, ny = math.cos(rel_yaw), math.sin(rel_yaw)
            lx, ly = -ny, nx
            cx_m = zbx + float(self.rng.normal(0.0, sig_z))
            cy_m = zby + float(self.rng.normal(0.0, sig_z))
            yaw_cdeg = int(round(rel_yaw * 18000.0 / PI))
            raw_zone_obs = [
                {"type": 4, "x_mm": int(round(cx_m + 150.0 * lx)), "y_mm": int(round(cy_m + 150.0 * ly)),
                 "yaw_cdeg": yaw_cdeg, "coarse": is_coarse},
                {"type": 5, "x_mm": int(round(cx_m - 150.0 * lx)), "y_mm": int(round(cy_m - 150.0 * ly)),
                 "yaw_cdeg": yaw_cdeg, "coarse": is_coarse},
            ]

        tracked_zones = self.zone_tracker.update(raw_zone_obs)

        targets = []
        for z in tracked_zones:
            targets.append((z["type"], z["x_mm"], z["y_mm"], z["yaw_cdeg"]))
        self.rng.shuffle(tracked_blocks)
        for tb in tracked_blocks:
            targets.append((tb["type"], tb["x_mm"], tb["y_mm"], tb["yaw_cdeg"]))
        return pack_k230_frame(targets)

    def render_frame(self, now_ms, st, size=640):
        img = np.full((size, size, 3), 242, dtype=np.uint8)
        scale = (size - 40) / 3000.0
        ox, oy = size * 0.5, size * 0.5

        def pt(x, y):
            return int(round(ox + x * scale)), int(round(oy - y * scale))

        cv2.rectangle(img, pt(-1500, 1500), pt(1500, -1500), (60, 60, 60), 2)
        cv2.rectangle(img, pt(-330, 1500), pt(330, 1140), (190, 160, 230), -1)
        cv2.rectangle(img, pt(-300, 1500), pt(0, 1200), (160, 140, 255), -1)
        cv2.rectangle(img, pt(0, 1500), pt(300, 1200), (120, 120, 240), -1)
        cv2.line(img, pt(0, 1500), pt(0, 1200), (40, 40, 40), 2)

        cv2.rectangle(img, pt(-330, -1140), pt(330, -1500), (235, 200, 170), -1)
        cv2.rectangle(img, pt(0, -1200), pt(300, -1500), (255, 190, 130), -1)
        cv2.rectangle(img, pt(-300, -1200), pt(0, -1500), (240, 150, 90), -1)
        cv2.line(img, pt(0, -1200), pt(0, -1500), (40, 40, 40), 2)

        fov_pts = [pt(self.rx, self.ry)]
        for a in np.linspace(-math.radians(41.4), math.radians(41.4), 9):
            fx = self.rx + 1000.0 * math.cos(self.rth + a)
            fy = self.ry + 1000.0 * math.sin(self.rth + a)
            fov_pts.append(pt(fx, fy))
        overlay = img.copy()
        cv2.fillPoly(overlay, [np.array(fov_pts, dtype=np.int32)], (210, 245, 210))
        cv2.addWeighted(overlay, 0.25, img, 0.75, 0, img)

        for b in self.blocks:
            col = BLOCK_COLORS_BGR[b["type"]]
            if b["type"] == 2:
                # Draw oriented 80x40 orange rectangle!
                c, s = math.cos(b["phi"]), math.sin(b["phi"])
                corners = []
                for sx, sy in [(-40, -20), (40, -20), (40, 20), (-40, 20)]:
                    corners.append(pt(b["x"] + c * sx - s * sy, b["y"] + s * sx + c * sy))
                cv2.fillPoly(img, [np.array(corners, dtype=np.int32)], col)
                cv2.polylines(img, [np.array(corners, dtype=np.int32)], True, (20, 20, 20), 1)
            else:
                rad = max(4, int(round(b["r"] * scale)))
                cv2.circle(img, pt(b["x"], b["y"]), rad, col, -1)
                cv2.circle(img, pt(b["x"], b["y"]), rad, (20, 20, 20), 1)

        if self.with_opponent:
            cv2.circle(img, pt(self.opp_x, self.opp_y), int(round(self.opp_r * scale)), (140, 80, 180), -1)

        corners_b = [(-110, -95), (FRONT_BUMPER_X, -95), (FRONT_BUMPER_X, 95), (-110, 95)]
        corners_w = [pt(*self._body_to_world(x, y)) for x, y in corners_b]
        cv2.fillPoly(img, [np.array(corners_w, dtype=np.int32)], (70, 90, 120))
        cv2.polylines(img, [np.array(corners_w, dtype=np.int32)], True, (20, 20, 20), 2)

        left_arm, right_arm = claw_arms_body(self.claw_open_ratio)
        lpts = np.array([pt(*self._body_to_world(x, y)) for (x, y) in left_arm], dtype=np.int32)
        rpts = np.array([pt(*self._body_to_world(x, y)) for (x, y) in right_arm], dtype=np.int32)
        cv2.polylines(img, [lpts], False, (0, 200, 240), 2, cv2.LINE_AA)
        cv2.polylines(img, [rpts], False, (220, 150, 40), 2, cv2.LINE_AA)

        sname = STATE_NAMES[st.state] if st.state < len(STATE_NAMES) else str(st.state)
        hud = f"t={now_ms/1000:5.1f}s | {sname}.{st.substate} | Score={self.score} | G:{self.scored_blocks_by_type[0]} K:{self.scored_blocks_by_type[1]} O:{self.scored_blocks_by_type[2]} | Unl={st.unlocked}"
        cv2.putText(img, hud, (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (20, 20, 20), 1, cv2.LINE_AA)
        if self.dq_reason:
            cv2.putText(img, f"DQ: {self.dq_reason}", (10, size - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 220), 2)
        return img

    def run(self, duration_s=180.0, snap_times_s=None):
        dt_ms = 10
        dt_s = dt_ms * 0.001
        steps = int(duration_s * 1000 // dt_ms)
        v_l = ctypes.c_float(0.0)
        v_r = ctypes.c_float(0.0)
        claw = ctypes.c_uint8(0)
        st = MissionStatus()

        actual_omega = 0.0
        cur_vl, cur_vr = 0.0, 0.0
        snaps = {}
        snap_set = set(int(t * 1000) for t in (snap_times_s or []))

        for k in range(1, steps + 1):
            now_ms = k * dt_ms

            if (k % 6) == 0:
                pkt = self._capture_k230_frame()
                self.uart_delay_queue.append((now_ms + PIPELINE_LATENCY_MS, pkt))

            while self.uart_delay_queue and self.uart_delay_queue[0][0] <= now_ms:
                _, pkt = self.uart_delay_queue.popleft()
                self.dll.sim_push_uart(pkt, len(pkt))

            # IMU with bias + slow drift + Gaussian noise
            gz_dps = math.degrees(actual_omega) + self.gyro_drift_dps
            gz_lsb = int(round(self.gyro_bias_lsb + gz_dps * GYRO_LSB_PER_DPS +
                               float(self.rng.normal(0.0, 1.5))))
            has_wheel = 1 if (k % 2) == 0 else 0

            self.dll.sim_step(
                now_ms, 0, 0, 16384, 0, 0, gz_lsb,
                self.wheel_deg_l, self.wheel_deg_r, has_wheel,
                ctypes.byref(v_l), ctypes.byref(v_r), ctypes.byref(claw)
            )
            self.claw_state = claw.value

            # 15ms motor bus command latency
            self.motor_cmd_queue.append((now_ms + 15, v_l.value, v_r.value))
            while self.motor_cmd_queue and self.motor_cmd_queue[0][0] <= now_ms:
                _, cur_vl, cur_vr = self.motor_cmd_queue.popleft()

            v_cmd = 0.5 * (cur_vl + cur_vr)
            w_cmd = (cur_vr - cur_vl) / TRACK_MM
            actual_omega = self._resolve_physics(v_cmd, w_cmd, dt_s)
            self._referee_check()

            if now_ms in snap_set:
                self.dll.sim_get_status(ctypes.byref(st))
                snaps[now_ms // 1000] = self.render_frame(now_ms, st)

            if self.dq_reason:
                self.dll.sim_get_status(ctypes.byref(st))
                snaps["dq"] = self.render_frame(now_ms, st)
                break

        self.dll.sim_get_status(ctypes.byref(st))
        occ_rate = (100.0 * self.occluded_events / max(1, self.total_proj_blocks))
        return {
            "start_pose": self.start_pose_id,
            "own_side": self.own_side,
            "score": self.score,
            "G": self.scored_blocks_by_type[0],
            "K": self.scored_blocks_by_type[1],
            "O": self.scored_blocks_by_type[2],
            "unlocked": bool(self.ref_unlocked),
            "deliver_count": st.deliver_count,
            "unstick_count": st.unstick_count,
            "pocket_reject": st.pocket_reject_count,
            "blue_avoid": st.blue_avoid_count,
            "opp_entries": self.opp_zone_entries,
            "wrong_penalties": self.wrong_penalties,
            "max_contact_s": self.max_contact_ms / 1000.0,
            "occ_pct": occ_rate,
            "dq": self.dq_reason,
            "snaps": snaps,
        }


def main():
    dll_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "sim_firmware.dll"))
    out_montage = sys.argv[1] if len(sys.argv) > 1 else None
    num_cases = int(sys.argv[2]) if len(sys.argv) > 2 else 20

    print(f"=== ULTRA-REALISTIC SIL ({num_cases}x 180s: 3D Occlusion + 70ms Vision + 15ms Motor + Capsule Orange + Bumps + Drift) ===")
    all_cases = [
        (1, "blue", False, 101), (2, "blue", False, 102), (3, "blue", False, 103), (4, "blue", False, 104),
        (5, "blue", False, 105), (6, "blue", False, 106), (7, "blue", False, 107), (8, "blue", False, 108),
        (1, "red",  False, 201), (2, "red",  False, 202), (3, "red",  False, 203), (4, "red",  False, 204),
        (5, "red",  False, 205), (6, "red",  False, 206), (7, "red",  False, 207), (8, "red",  False, 208),
        (2, "blue", True,  301), (6, "blue", True,  302), (3, "red",  True,  303), (7, "red",  True,  304),
    ][:num_cases]

    results = []
    montage_saved = False
    for idx, (pid, side, opp, seed) in enumerate(all_cases):
        want_snaps = (out_montage is not None and not montage_saved and idx == 0)
        snaps_t = [1, 16, 45, 90, 135, 180] if want_snaps else None
        sim = ArenaSim(dll_path, start_pose_id=pid, own_side=side, with_opponent=opp, seed=seed)
        res = sim.run(duration_s=180.0, snap_times_s=snaps_t)
        results.append(res)
        tag = "OPP" if opp else "SOLO"
        print(
            f"[{idx+1:2d}] P{pid}({side:4s},{tag:4s}): Score={res['score']:3d} "
            f"[G={res['G']} K={res['K']} O={res['O']}] Unl={int(res['unlocked'])} "
            f"Occ={res['occ_pct']:4.1f}% PktRej={res['pocket_reject']:2d} "
            f"Avd={res['blue_avoid']:2d} Ctc={res['max_contact_s']:.2f}s DQ={res['dq']}"
        )
        if want_snaps and res["snaps"] and not res["dq"]:
            imgs = [res["snaps"][t] for t in snaps_t if t in res["snaps"]]
            if len(imgs) == 6:
                grid = np.vstack([np.hstack(imgs[:3]), np.hstack(imgs[3:])])
                cv2.imwrite(out_montage, grid)
                montage_saved = True
                print(f"Saved montage -> {out_montage}")

    dqs = [r for r in results if r["dq"]]
    avg_score = sum(r["score"] for r in results) / len(results)
    clean_scores = [r["score"] for r in results if not r["dq"]]
    avg_clean = sum(clean_scores) / len(clean_scores) if clean_scores else 0.0
    print(f"\nSUMMARY: {len(results)} matches | AvgAll={avg_score:.1f} | CleanAvg={avg_clean:.1f} | PASS={len(results)-len(dqs)}/{len(results)} | DQ={len(dqs)}/{len(results)}")


if __name__ == "__main__":
    main()
