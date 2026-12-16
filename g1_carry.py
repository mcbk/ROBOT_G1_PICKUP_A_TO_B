#!/usr/bin/env python3
"""Unitree G1 EDU (29 DoF): mang hộp từ điểm A đến điểm B.

Bộ điều khiển có sẵn của Unitree lo thăng bằng và đi (LocoClient),
chương trình chỉ ra lệnh di chuyển và điều khiển hai tay qua rt/arm_sdk.

Dùng: python3 g1_carry.py <cổng mạng> <chế độ>
  state      chỉ đọc rt/lowstate để kiểm tra mạng (không gửi lệnh)
  arms       chỉ thử tay (robot treo trên khung), không gửi lệnh đi
  joint      điều khiển từng khớp tay bằng phím, hiện và ghi góc khớp ra CSV
  keyboard   lái bằng bàn phím, g gắp, h đặt
  remote     lái bằng tay cầm, Y gắp, B đặt, SELECT thoát
  auto       tự hành bằng SLAM từ START -> A -> B
  map-start | map-save | where   công cụ lập bản đồ SLAM

Mã chưa được chạy trên robot thật. Các góc khớp là giá trị khởi đầu,
cần tinh chỉnh khi robot đang treo trên khung bảo hộ.
"""
import csv
import json
import math
import os
import select
import struct
import sys
import termios
import threading
import time
import tty

from unitree_sdk2py.core.channel import (ChannelFactoryInitialize,
                                         ChannelPublisher, ChannelSubscriber)
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.rpc.client import Client
from unitree_sdk2py.utils.crc import CRC

# ====================== CẤU HÌNH (chỉnh ở đây) ======================

# Thứ tự mỗi tay: vai pitch, vai roll, vai yaw, khuỷu, cổ tay roll, pitch, yaw
WAIST = (12, 13, 14)
L_SHOULDER_YAW, R_SHOULDER_YAW = 17, 24
WRISTS = (19, 20, 21, 26, 27, 28)
JOINTS = list(range(12, 29))     # 3 khớp eo + 2 tay (29 DoF)
WEIGHT_IDX = 29                  # motor_cmd[29].q: trọng số trộn arm_sdk 0..1

# Nếu khi thử trên khung thấy cẳng tay mở ra thay vì khép vào, đổi thành -1
YAW_SIGN = 1.0


def pose(pitch, roll, yaw, elbow):
    """Tư thế đối xứng hai tay. pitch < 0: đưa tay ra trước/lên,
    roll > 0: dang tay ra ngoài, yaw > 0: khép cẳng tay vào trong."""
    y = YAW_SIGN * yaw
    left = [pitch, roll, -y, elbow, 0.0, 0.0, 0.0]
    right = [pitch, -roll, y, elbow, 0.0, 0.0, 0.0]
    return dict(zip(range(15, 29), left + right))


# Cho hộp 18 cm. Tính từ kích thước khớp gần đúng, CẦN TINH CHỈNH
OPEN = pose(-0.30, 0.25, 0.00, 0.20)    # hở khoảng 6 cm mỗi bên
CLAMP = pose(-0.30, 0.00, 0.28, 0.20)   # ép vào hộp (thử 0.20 đến 0.40)
LIFT = pose(-0.45, 0.00, 0.28, 0.20)    # nâng khoảng 4 cm

# Nếu vai yaw tới sát đích (sai lệch nhỏ hơn ngưỡng) nghĩa là không chạm hộp
CLAMP_MIN_ERR = 0.04            # rad

ARM_SPEED = 0.5                 # rad/s, tốc độ nội suy khớp
WEIGHT_RAMP_S = 2.0             # thời gian tăng/giảm trọng số arm_sdk
CTRL_DT = 0.02                  # 50 Hz

# ============================ TAY ============================


class Arms:
    """Gửi lệnh tay ở 50 Hz, tăng giảm từ từ để không giật."""

    def __init__(self):
        self.state = None
        self.sub = ChannelSubscriber("rt/lowstate", LowState_)
        self.sub.Init(self._on_state, 10)
        self.pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
        self.pub.Init()
        self.cmd, self.crc = unitree_hg_msg_dds__LowCmd_(), CRC()
        self.q, self.goal, self.home = {}, {}, {}
        self.weight, self.target_weight = 0.0, 0.0
        self.running = False
        self.thread = None

    def _on_state(self, msg):
        self.state = msg

    def wait_state(self, timeout=5.0):
        t0 = time.time()
        while self.state is None:
            if time.time() - t0 > timeout:
                raise RuntimeError("Không nhận được rt/lowstate, kiểm tra mạng")
            time.sleep(0.05)

    def start(self):
        self.wait_state()
        self.q = {j: self.state.motor_state[j].q for j in JOINTS}
        self.home = dict(self.q)              # tư thế lúc bắt đầu
        self.goal = dict(self.q)              # giữ đúng tư thế hiện tại
        self.target_weight, self.running = 1.0, True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        time.sleep(WEIGHT_RAMP_S + 0.2)       # chờ arm_sdk nắm quyền hẳn

    def _loop(self):
        dt = CTRL_DT
        w_step = dt / WEIGHT_RAMP_S
        q_step = ARM_SPEED * dt
        while self.running:
            self.weight += max(-w_step, min(w_step,
                                             self.target_weight - self.weight))
            for j in JOINTS:
                d = self.goal[j] - self.q[j]
                self.q[j] += max(-q_step, min(q_step, d))
                m = self.cmd.motor_cmd[j]
                m.q, m.dq, m.tau = self.q[j], 0.0, 0.0
                if j in WAIST:
                    m.kp, m.kd = 120.0, 3.0
                elif j in WRISTS:
                    m.kp, m.kd = 40.0, 1.5
                else:                             # vai, khuỷu
                    m.kp, m.kd = 60.0, 1.5
            self.cmd.motor_cmd[WEIGHT_IDX].q = self.weight
            self.cmd.crc = self.crc.Crc(self.cmd)
            self.pub.Write(self.cmd)
            time.sleep(dt)

    def go(self, target, wait=2.0):
        self.goal.update(target)
        time.sleep(wait)

    def pick(self):
        self.go(OPEN, 3.0)
        print("Đặt hộp giữa hai cổ tay, đỡ dưới đến khi nâng xong")
        time.sleep(3)
        self.go(CLAMP)
        # khớp vai yaw đi hết tầm nghĩa là không chạm hộp
        err = [abs(self.goal[j] - self.state.motor_state[j].q)
               for j in (L_SHOULDER_YAW, R_SHOULDER_YAW)]
        if min(err) < CLAMP_MIN_ERR:
            print("Chưa kẹp được hộp, mở tay. Sai lệch vai yaw:",
                  [round(e, 3) for e in err])
            self.go(OPEN)
            return False
        print("Đã kẹp, sai lệch vai yaw:", [round(e, 3) for e in err])
        self.go(LIFT)
        return True

    def place(self):
        print("Cần bàn bên dưới hoặc người đỡ, mở tay sau 3 giây")
        time.sleep(3)
        self.go(CLAMP)
        self.go(OPEN)

    def release(self):
        """Đưa tay về tư thế ban đầu rồi trả quyền cho bộ điều khiển có sẵn."""
        if not self.running:
            return
        self.go(self.home, 3.0)
        self.target_weight = 0.0
        # chờ trọng số thật sự về 0 rồi mới ngừng gửi (tối đa 3 lần thời gian giảm)
        t0 = time.time()
        while self.weight > 0.0 and time.time() - t0 < 3 * WEIGHT_RAMP_S:
            time.sleep(CTRL_DT)
        time.sleep(0.2)                       # gửi thêm vài gói weight = 0
        self.running = False
        self.thread.join(timeout=1.0)

# ============================ ĐI ============================


class Walker:
    def __init__(self):
        self.c = LocoClient()
        self.c.SetTimeout(5.0)
        self.c.Init()

    def vel(self, vx=0.0, vy=0.0, wz=0.0, duration=0.6):
        # duration ngắn: máy tính mất kết nối thì robot tự ngừng đi
        code = self.c.SetVelocity(vx, vy, wz, duration)
        if code != 0:
            print("SetVelocity lỗi, code =", code,
                  "(robot có ở FSM 500/501 không?)")
        return code

    def stop(self):
        self.vel()


class NoWalker:
    """Dùng ở chế độ 'arms': không gửi lệnh đi nào."""

    def stop(self):
        pass

# ---------- Đọc phím không chặn (Linux) ----------


class RawKeys:
    def __enter__(self):
        self.old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, *exc):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old)

    ARROWS = {"\x1b[A": "up", "\x1b[B": "down",
              "\x1b[C": "right", "\x1b[D": "left"}

    def get(self, timeout=0.1):
        """Trả về một ký tự thường, hoặc 'up'/'down'/'left'/'right'."""
        fd = sys.stdin.fileno()
        if not select.select([fd], [], [], timeout)[0]:
            return None
        data = os.read(fd, 8).decode(errors="ignore")
        if data.startswith("\x1b"):
            return self.ARROWS.get(data[:3])
        return data[:1].lower() or None

    def flush(self):
        termios.tcflush(sys.stdin, termios.TCIFLUSH)

# ---------- Chế độ 0: chỉ đọc trạng thái ----------


def run_state():
    sub_state = {}
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(lambda m: sub_state.__setitem__("s", m), 10)
    print("Đọc rt/lowstate, Ctrl+C để thoát")
    t0 = time.time()
    while True:
        s = sub_state.get("s")
        if s is None:
            if time.time() - t0 > 5:
                sys.exit("Không nhận được rt/lowstate: kiểm tra tên cổng mạng, "
                         "IP 192.168.123.x, tường lửa")
        else:
            q = [round(s.motor_state[j].q, 3) for j in JOINTS]
            keys = struct.unpack_from("<H", bytes(s.wireless_remote), 2)[0]
            print(f"eo+tay q={q} | nút=0x{keys:04x}")
        time.sleep(0.5)

# ---------- Chế độ thử tay (robot treo) ----------


def run_arms(arms, walk):
    print("o: OPEN | c: CLAMP | l: LIFT | g: gắp | h: đặt | x: thoát")
    with RawKeys() as kb:
        while True:
            k = kb.get()
            if k == "o":
                arms.go(OPEN)
            elif k == "c":
                arms.go(CLAMP)
            elif k == "l":
                arms.go(LIFT)
            elif k == "g":
                arms.pick()
            elif k == "h":
                arms.place()
            elif k == "x":
                break
            else:
                continue
            q = {j: round(arms.state.motor_state[j].q, 3) for j in range(15, 29)}
            print("q thực tế:", q)
            kb.flush()

# ---------- Chế độ điều khiển từng khớp ----------

# Tên và giới hạn khớp (rad) theo URDF g1_29dof. Chương trình còn chừa thêm
# LIMIT_MARGIN ở mỗi đầu để không chạm cữ cơ khí.
ARM_JOINTS = {
    15: ("L_shoulder_pitch", -3.0892, 2.6704),
    16: ("L_shoulder_roll", -1.5882, 2.2515),
    17: ("L_shoulder_yaw", -2.6180, 2.6180),
    18: ("L_elbow", -1.0472, 2.0944),
    19: ("L_wrist_roll", -1.9722, 1.9722),
    20: ("L_wrist_pitch", -1.6144, 1.6144),
    21: ("L_wrist_yaw", -1.6144, 1.6144),
    22: ("R_shoulder_pitch", -3.0892, 2.6704),
    23: ("R_shoulder_roll", -2.2515, 1.5882),
    24: ("R_shoulder_yaw", -2.6180, 2.6180),
    25: ("R_elbow", -1.0472, 2.0944),
    26: ("R_wrist_roll", -1.9722, 1.9722),
    27: ("R_wrist_pitch", -1.6144, 1.6144),
    28: ("R_wrist_yaw", -1.6144, 1.6144),
}
LIMIT_MARGIN = 0.10      # rad
MAX_LEAD = 0.35          # rad: đích không được vượt xa vị trí thực quá mức này
JOINT_STEPS = {"1": math.radians(1), "2": math.radians(5),
               "3": math.radians(10)}

JOINT_HELP = """\
Điều khiển từng khớp tay
  ←/→ hoặc b/n : chọn khớp trước/sau      ↑/↓ hoặc +/- : tăng/giảm góc
  1/2/3        : bước 1°/5°/10°           r : đưa khớp đang chọn về góc ban đầu
  z            : đưa mọi khớp tay về góc ban đầu
  p            : in góc mọi khớp tay      x : thoát"""


def nudge_joint(arms, j, delta):
    """Đổi góc đích của khớp j thêm delta (rad). Trả về cảnh báo, nếu có."""
    name, lo, hi = ARM_JOINTS[j]
    lo, hi = lo + LIMIT_MARGIN, hi - LIMIT_MARGIN
    actual = arms.state.motor_state[j].q
    old = arms.goal[j]
    new = min(hi, max(lo, old + delta))
    # Khớp không theo kịp (bị cản, chạm vật, quá tải): không đẩy đích ra xa thêm
    if abs(new - actual) > MAX_LEAD and abs(new - actual) > abs(old - actual):
        return (f"{name}: góc thực cách đích quá {math.degrees(MAX_LEAD):.0f}°, "
                "khớp có thể bị cản, không tăng thêm")
    arms.goal[j] = new
    if new in (lo, hi):
        return f"{name}: đã tới giới hạn {math.degrees(new):.1f}°"
    return None


def joint_reading(arms, j):
    """Góc đích, góc đang lệnh, góc thực (rad), vận tốc, mô-men, nhiệt độ."""
    s = arms.state.motor_state[j]
    temp = getattr(s, "temperature", None)
    if isinstance(temp, (list, tuple)):
        temp = temp[0] if temp else None
    return (arms.goal[j], arms.q[j], s.q, s.dq,
            getattr(s, "tau_est", float("nan")), temp)


def print_all_joints(arms):
    print()
    for j, (name, _, _) in ARM_JOINTS.items():
        goal, _, q, dq, tau, _ = joint_reading(arms, j)
        print(f"  [{j}] {name:<17} thực {math.degrees(q):8.2f}°  "
              f"đích {math.degrees(goal):8.2f}°  dq {dq:+.2f} rad/s  "
              f"tau {tau:+.2f} Nm")


def run_joint(arms, walk):
    ids = sorted(ARM_JOINTS)
    sel, step = 0, JOINT_STEPS["2"]
    log_path = time.strftime("joint_log_%Y%m%d_%H%M%S.csv")
    print(JOINT_HELP)
    print("Ghi dữ liệu vào", os.path.abspath(log_path))
    with RawKeys() as kb, open(log_path, "w", newline="") as f:
        log = csv.writer(f)
        log.writerow(["t_s", "joint", "name", "goal_rad", "cmd_rad",
                      "q_rad", "q_deg", "dq_rad_s", "tau_nm", "temp_c"])
        t0 = time.time()
        while True:
            k = kb.get(0.1)              # vừa đọc phím vừa làm mới ~10 Hz
            j = ids[sel]
            msg = None
            if k in ("right", "n"):
                sel = (sel + 1) % len(ids)
            elif k in ("left", "b"):
                sel = (sel - 1) % len(ids)
            elif k in ("up", "+", "=", "w"):
                msg = nudge_joint(arms, j, +step)
            elif k in ("down", "-", "_", "s"):
                msg = nudge_joint(arms, j, -step)
            elif k in JOINT_STEPS:
                step = JOINT_STEPS[k]
            elif k == "r":
                arms.goal[j] = arms.home[j]
            elif k == "z":
                arms.goal.update({i: arms.home[i] for i in ids})
            elif k == "p":
                print_all_joints(arms)
            elif k == "x":
                print()
                break
            if msg:
                print("\n" + msg)

            j = ids[sel]
            name = ARM_JOINTS[j][0]
            goal, cmd, q, dq, tau, temp = joint_reading(arms, j)
            log.writerow([f"{time.time() - t0:.2f}", j, name,
                          f"{goal:.4f}", f"{cmd:.4f}", f"{q:.4f}",
                          f"{math.degrees(q):.2f}", f"{dq:.3f}",
                          f"{tau:.2f}", temp])
            t_txt = f" {temp}°C" if temp is not None else ""
            sys.stdout.write(
                f"\r[{j}] {name:<17} thực {math.degrees(q):7.1f}° "
                f"({q:+.3f} rad) | đích {math.degrees(goal):7.1f}° | "
                f"dq {dq:+.2f} | tau {tau:+.1f}Nm{t_txt} | "
                f"bước {math.degrees(step):.0f}°   ")
            sys.stdout.flush()

# ---------- Chế độ 1: bàn phím ----------


def run_keyboard(arms, walk):
    moves = {"w": (0.2, 0, 0), "s": (-0.15, 0, 0), "a": (0, 0.15, 0),
             "d": (0, -0.15, 0), "q": (0, 0, 0.3), "e": (0, 0, -0.3)}
    print("w/s a/d q/e: đi | space: dừng | g: gắp | h: đặt | x: thoát")
    with RawKeys() as kb:
        while True:
            k = kb.get()
            if k is None:
                continue
            if k in moves:
                code = walk.vel(*moves[k])
                print(f"phím {k}: vx={moves[k][0]} vy={moves[k][1]} "
                      f"wz={moves[k][2]} -> code {code}")
            elif k == " ":
                walk.stop()
            elif k in ("g", "h"):
                walk.stop()
                arms.pick() if k == "g" else arms.place()
                kb.flush()          # bỏ các phím bấm trong lúc gắp/đặt
            elif k == "x":
                break

# ---------- Chế độ 2: tay điều khiển ----------


B_BTN, Y_BTN, SELECT = 1 << 9, 1 << 11, 1 << 3


def run_remote(arms, walk):
    # Đi bằng cần gạt đã có sẵn trên robot, code chỉ thêm nút cho tay.
    # Chỉ xử lý khi thả hết nút và cả lần bấm chỉ có đúng một nút,
    # để tổ hợp như L2+B (Damping) không vô tình kích hoạt "đặt".
    print("Y: gắp | B: đặt | SELECT: thoát")
    pressed = 0
    while True:
        raw = bytes(arms.state.wireless_remote)
        keys = struct.unpack_from("<H", raw, 2)[0]
        if keys:
            pressed |= keys
        elif pressed:
            if pressed == Y_BTN:
                arms.pick()
            elif pressed == B_BTN:
                arms.place()
            elif pressed == SELECT:
                break
            pressed = 0
        time.sleep(0.02)

# ---------- Chế độ 3: tự hành bằng SLAM ----------


class Slam(Client):
    # 1801 bắt đầu lập bản đồ, 1802 lưu bản đồ, 1804 định vị lại,
    # 1102 đi tới điểm, 1201 tạm dừng, 1202 tiếp tục, 1901 đóng SLAM
    IDS = (1801, 1802, 1804, 1102, 1201, 1202, 1901)

    def __init__(self):
        super().__init__("slam_operate", False)
        self.SetTimeout(10.0)
        self._SetApiVerson("1.0.0.1")     # SDK viết đúng là 'Verson'
        for i in self.IDS:
            self._RegistApi(i, 0)
        self.result = None
        self.sub = ChannelSubscriber("rt/slam_key_info", String_)
        self.sub.Init(self._on_key, 10)

    def _on_key(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if d.get("type") == "task_result":
            self.result = d

    def call(self, api, data):
        code, resp = self._Call(api, json.dumps({"data": data}))
        print(api, code, resp)
        ok = False
        if code == 0:
            try:
                ok = bool(json.loads(resp).get("succeed"))
            except (ValueError, AttributeError):
                ok = False
        if not ok:
            raise RuntimeError(f"SLAM API {api} thất bại (code={code})")

    def goto(self, p, timeout=90):
        self.result = None
        self.call(1102, {"targetPose": p, "mode": 1})
        t0 = time.time()
        while self.result is None:
            if time.time() - t0 > timeout:
                raise RuntimeError("Quá thời gian đi tới điểm")
            time.sleep(0.1)
        if not self.result.get("data", {}).get("is_arrived"):
            raise RuntimeError(f"Không tới được đích: {self.result}")

    def pause(self):
        try:
            self.call(1201, {})
        except Exception as e:          # không để lỗi này che lỗi gốc
            print("Không tạm dừng được điều hướng:", e)


def P(x, y, qz=0.0, qw=1.0):
    return {"x": x, "y": y, "z": 0.0,
            "q_x": 0.0, "q_y": 0.0, "q_z": qz, "q_w": qw}


MAP = "/home/unitree/carry_map.pcd"
START = P(0.0, 0.0)          # nơi bắt đầu quét bản đồ
# THAY bằng tọa độ thật. Mỗi điểm cách điểm trước dưới 10 m, đường thẳng trống
TO_A = [P(1.0, 0.0)]
TO_B = [P(3.0, 0.0), P(3.0, 2.0, 0.707, 0.707)]


def run_auto(arms, walk):
    nav = Slam()
    nav.call(1804, dict(START, address=MAP))
    input("Robot đúng điểm START, đường trống. Nhấn Enter để chạy")
    try:
        for p in TO_A:
            nav.goto(p)
        if not arms.pick():
            raise RuntimeError("Không kẹp được hộp")
        for p in TO_B:
            nav.goto(p)
        arms.place()
    except (KeyboardInterrupt, RuntimeError):
        nav.pause()
        raise


def slam_tools(cmd):
    nav = Slam()
    if cmd == "map-start":
        nav.call(1801, {"slam_type": "indoor"})
    elif cmd == "map-save":
        nav.call(1802, {"address": MAP})
    elif cmd == "where":         # in thông tin vị trí, Ctrl+C để thoát
        sub = ChannelSubscriber("rt/slam_info", String_)
        sub.Init(lambda m: print(m.data), 10)
        nav.call(1804, dict(START, address=MAP))
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass

# ============================ MAIN ============================


MODES = ("state", "arms", "joint", "keyboard", "remote", "auto",
         "map-start", "map-save", "where")


def main():
    if len(sys.argv) != 3 or sys.argv[2] not in MODES:
        sys.exit("Dùng: g1_carry.py <cổng mạng> " + "|".join(MODES))
    iface, mode = sys.argv[1], sys.argv[2]
    ChannelFactoryInitialize(0, iface)

    if mode == "state":
        try:
            run_state()
        except KeyboardInterrupt:
            pass
        return
    if mode in ("map-start", "map-save", "where"):
        return slam_tools(mode)

    run = {"arms": run_arms, "joint": run_joint, "keyboard": run_keyboard,
           "remote": run_remote, "auto": run_auto}[mode]
    walk = NoWalker() if mode in ("arms", "joint") else Walker()
    arms = Arms()
    arms.start()
    try:
        run(arms, walk)
    except KeyboardInterrupt:
        print("\nDừng theo Ctrl+C")
    finally:
        walk.stop()
        try:
            input("Đỡ hộp ra, rồi nhấn Enter để nhả tay")
        except (KeyboardInterrupt, EOFError):
            print()
        # Luôn nhả tay, kể cả khi bị Ctrl+C lần nữa
        arms.release()


if __name__ == "__main__":
    main()
