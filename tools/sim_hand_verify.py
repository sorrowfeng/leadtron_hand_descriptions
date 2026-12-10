#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# /// script
# requires-python = ">=3.10"
# dependencies = [
#     "mujoco>=3.1",
#     "numpy",
#     "pyusb>=1.2.1",
#     "gsusb-canfd>=0.1.2",
# ]
# ///
"""DH116S 右手(CANFD) 仿真 ↔ 实机 对比验证

数据流（与 sim_hand.py 相反的一半）：
  * MuJoCo 只负责显示：每帧用 SDK 的 get_now_angle() 把实机角度写进 qpos，
    被动关节按 MJCF 里的 equality 公式推算，然后 mj_forward() 刷新画面。
  * 右侧 Actuators 面板不再驱动仿真，而是通过 set_target_angle() 下发给实机。

也就是说：拖滑块 → 实机动；实机怎么动 → 模型怎么显示。两边摆在一起就能
直接看出模型与实机的差异（零位、行程、被动关节跟随比例）。

运行（macOS 必须用 mjpython 启动交互窗口）：

    # 无硬件，先验证数据链路（内置模拟设备）
    uv run sim_hand_verify.py --mock

    # CANFD 实机（默认节点 1，自动回零）
    uv run sim_hand_verify.py

    # 实机，不自动回零 / 指定节点号
    uv run sim_hand_verify.py --no-home --node-id 2

    # 如果实机转向与模型相反，按电机号取反（例如 1,3）
    uv run sim_hand_verify.py --flip 1,3

注意：本脚本不会调用 mj_step()，仿真是纯运动学显示，重力/接触不参与，
避免模型自己漂走而掩盖“实机与模型不一致”的问题。
"""

import argparse
import glob
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

DEG2RAD = math.pi / 180.0
RAD2DEG = 180.0 / math.pi

# 6 自由度手：SDK 电机 ID 与 MJCF 关节名的对应关系
# （见 SDK 手册：1 拇指侧摆 / 2 拇指弯曲 / 3 食指 / 4 中指 / 5 无名指 / 6 小指）
MOTOR_JOINTS = [
    "finger11",  # 大拇指侧摆
    "finger12",  # 大拇指弯曲
    "finger21",  # 食指
    "finger31",  # 中指
    "finger41",  # 无名指
    "finger51",  # 小拇指
]

DEFAULT_SDK_PATH = "/Users/plf/Project/HandProject/LHandProLib"

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))


# --------------------------------------------------------------------------- #
# macOS: MuJoCo 的交互窗口必须由 mjpython 启动
# --------------------------------------------------------------------------- #
def ensure_mjpython() -> None:
    if sys.platform != "darwin" or os.environ.get("_DH116S_MJPYTHON"):
        return
    try:
        from mujoco import viewer as _viewer
    except ImportError:
        return
    if getattr(_viewer, "_MJPYTHON", None) is not None:
        return
    launcher = os.path.join(os.path.dirname(sys.executable), "mjpython")
    if not os.path.exists(launcher):
        return
    os.environ["_DH116S_MJPYTHON"] = "1"
    print("  [macOS] 交互窗口需要用 mjpython 启动，正在自动切换 ...")
    try:
        os.execv(launcher, [launcher, os.path.abspath(__file__), *sys.argv[1:]])
    except OSError as exc:  # pragma: no cover
        sys.exit(f"[ERROR] 无法启动 mjpython: {exc}\n请手动运行: mjpython {__file__}")


def resolve_model_path(explicit: str | None) -> str:
    if explicit:
        return os.path.abspath(explicit)
    xmls = sorted(glob.glob(os.path.join(SCRIPT_DIR, "*.xml")))
    if len(xmls) == 1:
        return xmls[0]
    raise SystemExit("[ERROR] 找不到唯一的 MJCF，请用 --model 指定\n"
                     + ("        候选: " + ", ".join(os.path.basename(x) for x in xmls)
                        if xmls else "        目录内没有 .xml"))


# --------------------------------------------------------------------------- #
# 状态发布：给 robot_viewer 之类的页面轮询
# --------------------------------------------------------------------------- #
class StateServer:
    """把一个 JSON 状态挂到 http://127.0.0.1:<port>/state 上，供页面轮询。"""

    def __init__(self, port: int):
        self.port = port
        self._lock = threading.Lock()
        self._payload = b'{"joints":{}}'
        self._httpd = None

    def start(self) -> bool:
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.split("?")[0] not in ("/state", "/"):
                    self.send_error(404)
                    return
                with outer._lock:
                    body = outer._payload
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *_args):
                pass

        try:
            self._httpd = ThreadingHTTPServer(("127.0.0.1", self.port), Handler)
        except OSError as exc:
            print(f"  [WARN] 状态服务启动失败（{self.port}）: {exc}")
            return False
        threading.Thread(target=self._httpd.serve_forever, daemon=True).start()
        return True

    def publish(self, joints_rad: dict, joints_deg: dict, t: float) -> None:
        payload = json.dumps({
            "t": round(t, 4),
            "unit": "rad",
            "joints": {k: round(v, 6) for k, v in joints_rad.items()},
            "deg": {k: round(v, 3) for k, v in joints_deg.items()},
        }, ensure_ascii=False).encode("utf-8")
        with self._lock:
            self._payload = payload

    def stop(self) -> None:
        if self._httpd is not None:
            self._httpd.shutdown()


# --------------------------------------------------------------------------- #
# 设备抽象：实机 / 模拟
# --------------------------------------------------------------------------- #
class MockDevice:
    """没有硬件时使用：6 个关节以有限角速度跟随目标，用于验证数据链路。"""

    def __init__(self, limits_deg, speed_dps: float = 200.0):
        self.limits = limits_deg          # [(lo, hi)] * 6
        self.speed = speed_dps
        self.target = [0.0] * 6
        self.now = [0.0] * 6
        self._t = time.monotonic()

    def _advance(self) -> None:
        t = time.monotonic()
        dt = max(0.0, t - self._t)
        self._t = t
        step = self.speed * dt
        for i in range(6):
            err = self.target[i] - self.now[i]
            if abs(err) <= step:
                self.now[i] = self.target[i]
            else:
                self.now[i] += math.copysign(step, err)

    def get_now_angle(self, motor_id: int) -> float:
        self._advance()
        return self.now[motor_id - 1]

    def set_target_angle(self, motor_id: int, angle: float) -> None:
        lo, hi = self.limits[motor_id - 1]
        self.target[motor_id - 1] = min(hi, max(lo, float(angle)))

    def move_motors(self, _motor_id: int = 0) -> None:
        pass

    def stop_motors(self, _motor_id: int = 0) -> None:
        self.target = list(self.now)

    def get_limit_target_angle(self, motor_id: int):
        return self.limits[motor_id - 1]

    def describe(self) -> str:
        return "MockDevice（模拟实机，无硬件）"


def connect_real(sdk_path: str, args):
    """通过 LHandProController 以 CANFD 方式连接实机。"""
    for candidate in (
        sdk_path,
        os.path.join(sdk_path, "LHandProLib_CANFD_Test_python"),   # canfd_lib.py
        os.path.join(sdk_path, "LHandProLib_EtherCAT_Test_python"),
    ):
        if os.path.isdir(candidate) and candidate not in sys.path:
            sys.path.insert(0, candidate)
    try:
        from lhandprolib_python_sdk.controller import LHandProController
    except Exception as exc:
        raise SystemExit(
            "[ERROR] 无法导入 LHandPro SDK: %s\n"
            "        请确认 --sdk-path 指向 LHandProLib 目录" % exc
        )

    print(f"  CANFD 节点号 {args.node_id}，仲裁域 {args.nom_baud} / 数据域 {args.data_baud}")
    if not args.no_home:
        print("  [注意] 连接后会执行回零，手指会动，2 秒后开始 ...")
        time.sleep(2.0)

    controller = LHandProController(communication_mode="CANFD", canfd_node_id=args.node_id)
    controller.__enter__()
    print("  正在连接 CANFD 设备 ...")
    ok = controller.connect(
        enable_motors=True,
        home_motors=not args.no_home,
        home_wait_time=args.home_wait,
        canfd_nom_baudrate=args.nom_baud,
        canfd_dat_baudrate=args.data_baud,
    )
    if not ok:
        controller.__exit__(None, None, None)
        raise SystemExit("[ERROR] 设备连接失败，请检查 USB-CAN 适配器与节点号")
    total, active = controller.get_dof()
    print(f"  设备已连接：总自由度 {total}，主动自由度 {active}")
    try:
        print(f"  固件版本: {controller.sdk_handle.get_firmware_version()}")
    except Exception:
        pass
    if active != 6:
        controller.__exit__(None, None, None)
        raise SystemExit(f"[ERROR] 本脚本对应 6 自由度手指模型，检测到 {active} 个主动关节")
    return controller.sdk_handle, controller, active


# --------------------------------------------------------------------------- #
# 模型映射
# --------------------------------------------------------------------------- #
def build_mapping(model, eq_joint_type: int):
    """建立 关节名 → (qpos 地址, 执行器号) 映射，并从 equality 读出被动关节公式。"""
    jnt = {}
    for j in range(model.njnt):
        name = model.joint(j).name
        jnt[name] = model.jnt_qposadr[j]

    act = {}
    for a in range(model.nu):
        jid = model.actuator_trnid[a, 0]
        act[model.joint(jid).name] = a

    passive = {}
    for e in range(model.neq):
        if model.eq_type[e] != eq_joint_type:
            continue
        j1 = model.joint(model.eq_obj1id[e]).name
        j2 = model.joint(model.eq_obj2id[e]).name
        c = model.eq_data[e][:5]             # c0 c1 c2 c3 c4
        passive[j1] = (j2, float(c[0]), float(c[1]), float(c[2]))

    return jnt, act, passive


def joint_limits_deg(model, name, jnt_qposadr):
    j = model.joint(name)
    lo, hi = model.jnt_range[j.id]
    if hi <= lo:                              # 未设限位
        return -180.0, 180.0
    return lo * RAD2DEG, hi * RAD2DEG


# --------------------------------------------------------------------------- #
# 主循环
# --------------------------------------------------------------------------- #
def main() -> None:
    ap = argparse.ArgumentParser(description="DH116S 仿真 ↔ 实机 对比验证")
    ap.add_argument("--model", help="MJCF 路径（默认取同目录下唯一的 .xml）")
    ap.add_argument("--sdk-path", default=DEFAULT_SDK_PATH, help="LHandProLib 目录")
    ap.add_argument("--mock", action="store_true", help="无硬件：用内置模拟设备验证链路")
    ap.add_argument("--no-home", action="store_true", help="连接时不自动回零")
    ap.add_argument("--node-id", type=int, default=1, help="CANFD 节点号（默认 1）")
    ap.add_argument("--nom-baud", type=int, default=1000000, help="CANFD 仲裁域波特率")
    ap.add_argument("--data-baud", type=int, default=5000000, help="CANFD 数据域波特率")
    ap.add_argument("--flip", default="", help="转向与模型相反的电机号，逗号分隔（如 1,3）")
    ap.add_argument("--home-wait", type=float, default=5.0, help="回零等待秒数")
    ap.add_argument("--auto-select", action="store_true",
                    help="自动选择网口/从站（默认关闭，和 SDK 示例一致：有多个网口时手动选）")
    ap.add_argument("--speed", type=float, default=200.0, help="目标角速度 °/s（mock 也用）")
    ap.add_argument("--current", type=int, default=1000, help="最大电流（‰）")
    ap.add_argument("--rate", type=float, default=60.0, help="显示/刷新频率 Hz")
    ap.add_argument("--print-every", type=float, default=1.0, help="终端打印间隔秒（0=不打印）")
    ap.add_argument("--http-port", type=int, default=8766,
                    help="把关节角发布到 http://127.0.0.1:<port>/state，供页面预览")
    ap.add_argument("--no-http", action="store_true", help="不启动状态服务")
    args = ap.parse_args()
    flip = {int(x) for x in args.flip.replace("，", ",").split(",") if x.strip().isdigit()}
    if flip:
        print(f"  [配置] 电机 {sorted(flip)} 的方向取反")

    ensure_mjpython()

    import mujoco

    model_path = resolve_model_path(args.model)
    model = mujoco.MjModel.from_xml_path(model_path)
    data = mujoco.MjData(model)
    print(f"  模型: {model_path}")
    print(f"  MuJoCo {mujoco.__version__}  关节 {model.njnt}  执行器 {model.nu}  equality {model.neq}")

    jnt_q, act_idx, passive = build_mapping(model, int(mujoco.mjtEq.mjEQ_JOINT))
    missing = [j for j in MOTOR_JOINTS if j not in act_idx]
    if missing:
        raise SystemExit(f"[ERROR] 模型里找不到执行器: {missing}")

    limits = [(0.0, 0.0)] * 6
    for i, name in enumerate(MOTOR_JOINTS):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        lo, hi = model.jnt_range[jid]
        limits[i] = (lo * RAD2DEG, hi * RAD2DEG)

    # ---- 连接设备 ----
    controller = None
    if args.mock:
        device = MockDevice(limits, speed_dps=args.speed)
        print(f"  设备: {device.describe()}")
    else:
        sdk, controller, active = connect_real(args.sdk_path, args)
        device = _RealDevice(sdk, active, args)
        print("  设备: LHandPro 实机（CANFD）")

    # 用实机当前角度初始化 ctrl，避免一启动就把手拽到 0°
    for i, name in enumerate(MOTOR_JOINTS):
        try:
            deg = device.get_now_angle(i + 1)
            if (i + 1) in flip:
                deg = -deg
            data.ctrl[act_idx[name]] = deg * DEG2RAD
        except Exception:
            data.ctrl[act_idx[name]] = 0.0
    last_sent = data.ctrl.copy()
    last_print = time.monotonic()
    frames = 0

    publisher = None
    if not args.no_http:
        publisher = StateServer(args.http_port)
        if publisher.start():
            print(f"  状态服务: http://127.0.0.1:{args.http_port}/state "
                  f"（页面加 ?live={args.http_port} 即可实时同步）")

    print("\n  [说明] 右侧 Actuators 滑块 → 下发目标角给实机；模型角度来自实机反馈")
    print("  [说明] 关闭窗口退出\n")

    T0 = time.monotonic()
    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer.cam.azimuth = 140
            viewer.cam.elevation = -25
            viewer.cam.distance = 0.35
            viewer.cam.lookat[:] = [0.0, 0.0, 0.07]
            period = 1.0 / max(1.0, args.rate)

            while viewer.is_running():
                t0 = time.monotonic()
                frames += 1

                # 1) 实机角度 → 模型 qpos
                for i, name in enumerate(MOTOR_JOINTS):
                    try:
                        deg = device.get_now_angle(i + 1)
                    except Exception as exc:
                        print(f"  [WARN] get_now_angle({i + 1}) 失败: {exc}")
                        continue
                    if (i + 1) in flip:
                        deg = -deg
                    data.qpos[jnt_q[name]] = deg * DEG2RAD

                # 2) 被动关节按 MJCF 的 equality 公式推算
                for fol, (drv, c0, c1, c2) in passive.items():
                    q = data.qpos[jnt_q[drv]]
                    data.qpos[jnt_q[fol]] = c0 + c1 * q + c2 * q * q

                # 3) 纯运动学刷新（不调用 mj_step，避免重力/接触干扰）
                data.qvel[:] = 0.0
                mujoco.mj_forward(model, data)

                # 4) 控制面板 → 实机目标角
                if np.max(np.abs(data.ctrl - last_sent)) > 2e-3:      # ≈0.11°
                    for i, name in enumerate(MOTOR_JOINTS):
                        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
                        a = act_idx[name]
                        lo, hi = model.actuator_ctrlrange[a]
                        val = float(np.clip(data.ctrl[a], lo, hi)) * RAD2DEG
                        if (i + 1) in flip:
                            val = -val
                        try:
                            device.set_target_angle(i + 1, val)
                        except Exception as exc:
                            print(f"  [WARN] set_target_angle({i + 1}) 失败: {exc}")
                    try:
                        device.move_motors(0)
                    except Exception:
                        pass
                    last_sent = data.ctrl.copy()

                # 5) 发布给页面（全部 11 个关节，和画面完全一致）
                if publisher is not None:
                    jr = {n: float(data.qpos[jnt_q[n]]) for n in jnt_q}
                    jd = {n: v * RAD2DEG for n, v in jr.items()}
                    publisher.publish(jr, jd, time.monotonic() - T0)

                # 6) 终端状态
                now = time.monotonic()
                dt_print = now - last_print
                if args.print_every > 0 and dt_print >= args.print_every:
                    last_print = now
                    real = [(-1 if (i + 1) in flip else 1) * device.get_now_angle(i + 1)
                            for i in range(6)]
                    passive_deg = [data.qpos[jnt_q[k]] * RAD2DEG for k in passive]
                    fps = frames / max(1e-6, dt_print)
                    frames = 0
                    print("  实机主动 " + " ".join(f"{v:6.1f}" for v in real)
                          + "   | 模型被动 " + " ".join(f"{v:6.1f}" for v in passive_deg)
                          + f"   | {fps:4.0f} fps")

                viewer.sync()
                dt = time.monotonic() - t0
                if dt < period:
                    time.sleep(period - dt)
    except KeyboardInterrupt:
        print("\n  用户中断")
    finally:
        try:
            device.stop_motors(0)
            print("  已停止电机")
        except Exception:
            pass
        if publisher is not None:
            publisher.stop()
        if controller is not None:
            try:
                controller.__exit__(None, None, None)
            except Exception:
                pass
        print("  退出")


class _RealDevice:
    """把 SDK 的 PyLHandProLib 包装成本脚本需要的 6 个方法。"""

    def __init__(self, sdk, dof_active: int, args):
        self.sdk = sdk
        self.dof = min(6, dof_active)
        self.speed = args.speed
        self.current = args.current
        self._configured = False

    def _configure_once(self) -> None:
        if self._configured:
            return
        for i in range(1, self.dof + 1):
            try:
                self.sdk.set_angular_velocity(i, self.speed)
                self.sdk.set_max_current(i, self.current)
            except Exception:
                pass
        self._configured = True

    def get_now_angle(self, motor_id: int) -> float:
        return float(self.sdk.get_now_angle(motor_id))

    def set_target_angle(self, motor_id: int, angle: float) -> None:
        self._configure_once()
        self.sdk.set_target_angle(motor_id, float(angle))

    def move_motors(self, _motor_id: int = 0) -> None:
        self.sdk.move_motors(0)

    def stop_motors(self, _motor_id: int = 0) -> None:
        try:
            self.sdk.stop_motors(0)
        except Exception:
            pass

    def describe(self) -> str:
        return "LHandPro 实机"


if __name__ == "__main__":
    main()
