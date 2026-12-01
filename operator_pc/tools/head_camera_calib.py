#!/usr/bin/env python3
"""Head ZED Mini extrinsic calibration (HEAD_P_LINK -> camera) from a tape mark on the right wrist.

Idea: a piece of tape on the right wrist is seen by the head camera at N robot poses. For each pose the
ZED depth gives the tape position in the camera optical frame, and forward kinematics (URDF + joint
angles) gives the wrist pose in HEAD_P_LINK. Solve the rigid transform HEAD_P_LINK -> camera together
with the (unknown) tape offset in the wrist frame by least squares. Head joints may differ between
poses (FK accounts for them). Use 10-15 poses spread in depth / height / sideways, with some wrist
rotation, and hold each pose still (VIVE pause) while capturing.

Run through ../run_head_camera_calib (it sets the right ROS environment for each step):
  joints   records /control/rhps1/joint_states (domain 200, Zenoh) to joints.jsonl with local wall time
  capture  Enter = save RGB + depth (median of the last frames) + camera intrinsics (domain 201)
  solve    click the tape in every capture, then solve and write result.txt + check images
  measure  Enter = detect objects with YOLO (segmentation) and print their position relative to the
           robot's feet (forward / left / height above the floor), with the calibrated and the old frame

All files go to one session directory (default ~/rhps1_calib/head_camera_<date>).
"""
import argparse
import glob
import json
import math
import os
import sys
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque

import numpy as np

CHAIN_JOINTS = ["CHEST_Y", "CHEST_P", "HEAD_Y", "HEAD_P", "R_SHOULDER_P", "R_SHOULDER_R", "R_SHOULDER_Y",
                "R_ELBOW_P", "R_ELBOW_Y", "R_WRIST_R", "R_WRIST_Y"]
DEFAULT_URDF = ("/home/li/workspace/workspace/devel/catkin_data_ws/src/rhps1_description/urdf/"
                "RHPS1main_leap_leap.urdf")
HEAD_LINK = "HEAD_P_LINK"
WRIST_JOINT = "R_WRIST_Y"
# Current controller guess (rhps1.yaml ZMiniCenter, copied from HRP4CR): body axes (x fwd, z up).
CURRENT_GUESS = {"translation": [0.11, 0.0, 0.078], "rpy": [0.0, 0.436, 0.0]}
# optical (x right, y down, z forward) -> camera body (x forward, y left, z up); same as IntentRecognitionBridge
OPT_TO_BODY = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


# ----------------------------------------------------------------------------------------------- joints
def cmd_joints(args):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState

    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "joints.jsonl")
    f = open(path, "a")

    class Rec(Node):
        def __init__(self):
            super().__init__("rhps1_head_calib_joints")
            self.create_subscription(JointState, args.topic, self.cb, 10)
            self.last = 0.0
            self.count = 0
            self.create_timer(5.0, lambda: self.get_logger().info(f"{self.count} joint samples -> {path}"))

        def cb(self, msg):
            now = time.time()
            if now - self.last < 1.0 / args.rate:
                return
            pos = dict(zip(msg.name, msg.position))
            missing = [j for j in CHAIN_JOINTS if j not in pos]
            if missing:
                self.get_logger().warn(f"joint_states lacks {missing}", throttle_duration_sec=5.0)
                return
            self.last = now
            self.count += 1
            # all joints (the measure command also needs the legs to find the floor)
            f.write(json.dumps({"t": now, "q": {j: float(v) for j, v in pos.items()}}) + "\n")
            f.flush()

    rclpy.init()
    node = Rec()
    node.get_logger().info(f"Recording {args.topic} -> {path} (Ctrl+C to stop)")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        f.close()
        node.destroy_node()
        rclpy.try_shutdown()


# ---------------------------------------------------------------------------------------------- capture
def cmd_capture(args):
    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image

    os.makedirs(args.out, exist_ok=True)
    bridge = CvBridge()

    class Cap(Node):
        def __init__(self):
            super().__init__("rhps1_head_calib_capture")
            qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Image, args.rgb_topic, self.on_rgb, qos)
            self.create_subscription(Image, args.depth_topic, self.on_depth, qos)
            self.create_subscription(CameraInfo, args.info_topic, self.on_info, qos)
            self.lock = threading.Lock()
            self.rgb = None
            self.depths = deque(maxlen=args.depth_frames)
            self.info = None

        def on_rgb(self, msg):
            img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            with self.lock:
                self.rgb = img

        def on_depth(self, msg):
            d = np.array(bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1"), dtype=np.float32)
            with self.lock:
                self.depths.append(d)

        def on_info(self, msg):
            with self.lock:
                self.info = {"K": list(msg.k), "width": msg.width, "height": msg.height}

    rclpy.init()
    node = Cap()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    existing = sorted(glob.glob(os.path.join(args.out, "cap_*")))
    n = len(existing)
    print(f"Session {args.out}: {n} capture(s) so far.\n"
          "Hold the robot still (VIVE pause), check the tape is visible, then press Enter to capture. "
          "q + Enter quits.", flush=True)
    try:
        while True:
            line = sys.stdin.readline()
            if not line or line.strip().lower() == "q":
                break
            with node.lock:
                rgb = None if node.rgb is None else node.rgb.copy()
                depths = list(node.depths)
                info = None if node.info is None else dict(node.info)
            if rgb is None or not depths or info is None:
                print(f"not ready: rgb={rgb is not None} depth={len(depths)} camera_info={info is not None}",
                      flush=True)
                continue
            t = time.time()
            stack = np.stack(depths)
            stack[~np.isfinite(stack)] = np.nan
            depth = np.nanmedian(stack, axis=0).astype(np.float32)
            n += 1
            d = os.path.join(args.out, f"cap_{n:02d}")
            os.makedirs(d, exist_ok=True)
            cv2.imwrite(os.path.join(d, "rgb.png"), rgb)
            np.save(os.path.join(d, "depth.npy"), depth)
            with open(os.path.join(d, "info.json"), "w") as f:
                json.dump({"t": t, "depth_frames": len(depths), **info}, f)
            valid = np.isfinite(depth).mean() * 100
            print(f"saved {d}  ({rgb.shape[1]}x{rgb.shape[0]}, depth valid {valid:.0f}%)", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


# ------------------------------------------------------------------------------------------------ model
def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def axis_angle(axis, angle):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


class Urdf:
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.by_child = {}
        self.child_of = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in ((o.get("xyz") if o is not None else None) or "0 0 0").split()]
            rpy = [float(v) for v in ((o.get("rpy") if o is not None else None) or "0 0 0").split()]
            ax = j.find("axis")
            axis = [float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()]
            entry = {"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
                     "child": j.find("child").get("link"), "xyz": np.array(xyz), "R": rpy_matrix(rpy),
                     "axis": axis}
            self.by_child[entry["child"]] = entry
            self.child_of[entry["name"]] = entry["child"]

    def chain(self, link):
        out = []
        while link in self.by_child:
            j = self.by_child[link]
            out.append(j)
            link = j["parent"]
        return list(reversed(out)), link

    def pose(self, link, q):
        """(R, p) of link in the root frame for joint values q (dict)."""
        R, p = np.eye(3), np.zeros(3)
        chain, _ = self.chain(link)
        for j in chain:
            p = p + R @ j["xyz"]
            R = R @ j["R"]
            if j["type"] in ("revolute", "continuous"):
                R = R @ axis_angle(j["axis"], q.get(j["name"], 0.0))
        return R, p


def head_from_wrist(urdf, q):
    Rh, ph = urdf.pose(HEAD_LINK, q)
    Rw, pw = urdf.pose(urdf.child_of[WRIST_JOINT], q)
    return Rh.T @ Rw, Rh.T @ (pw - ph)


# ------------------------------------------------------------------------------------------------ solve
def load_joints(path):
    t, q = [], []
    with open(path) as f:
        for line in f:
            s = json.loads(line)
            t.append(s["t"])
            q.append([s["q"][j] for j in CHAIN_JOINTS])
    return np.array(t), np.array(q)


def joints_at(jt, jq, t, window):
    sel = np.abs(jt - t) <= window
    if not sel.any():
        i = int(np.argmin(np.abs(jt - t)))
        return None, abs(jt[i] - t), None
    i = int(np.argmin(np.abs(jt - t)))
    spread = np.degrees(jq[sel].max(0) - jq[sel].min(0)).max()
    return dict(zip(CHAIN_JOINTS, np.median(jq[sel], axis=0))), abs(jt[i] - t), spread


def click_points(caps, clicks_path, scale):
    import cv2

    clicks = {}
    if os.path.exists(clicks_path):
        with open(clicks_path) as f:
            clicks = json.load(f)
    win = "click the tape (Enter/Space: accept, s: skip, r: redo, q: stop)"
    for d in caps:
        key = os.path.basename(d)
        if key in clicks:
            continue
        img = cv2.imread(os.path.join(d, "rgb.png"))
        big = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_LINEAR)
        state = {"pt": None}

        def on_mouse(event, x, y, flags, _):
            if event == cv2.EVENT_LBUTTONDOWN:
                state["pt"] = (x / scale, y / scale)

        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(win, on_mouse)
        while True:
            show = big.copy()
            cv2.putText(show, key, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            if state["pt"] is not None:
                c = (int(state["pt"][0] * scale), int(state["pt"][1] * scale))
                cv2.drawMarker(show, c, (0, 0, 255), cv2.MARKER_CROSS, 30, 2)
            cv2.imshow(win, show)
            k = cv2.waitKey(30) & 0xFF
            if k in (13, 32) and state["pt"] is not None:
                clicks[key] = list(state["pt"])
                break
            if k == ord("s"):
                clicks[key] = None
                break
            if k == ord("r"):
                state["pt"] = None
            if k == ord("q"):
                cv2.destroyAllWindows()
                with open(clicks_path, "w") as f:
                    json.dump(clicks, f, indent=1)
                return clicks
        with open(clicks_path, "w") as f:
            json.dump(clicks, f, indent=1)
    cv2.destroyAllWindows()
    return clicks


def pixel_to_optical(depth, K, u, v, half=3):
    h, w = depth.shape
    ui, vi = int(round(u)), int(round(v))
    patch = depth[max(vi - half, 0):min(vi + half + 1, h), max(ui - half, 0):min(ui + half + 1, w)]
    patch = patch[np.isfinite(patch) & (patch > 0.1)]
    if patch.size < 5:
        return None
    z = float(np.median(patch))
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])


def rotvec_to_matrix(v):
    a = np.linalg.norm(v)
    return np.eye(3) if a < 1e-12 else axis_angle(v / a, a)


def matrix_to_rotvec(R):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(R).as_rotvec()


def solve_extrinsics(p_opt, R_hw, t_hw, init_R, init_t):
    from scipy.optimize import least_squares

    def residual(x):
        R = rotvec_to_matrix(x[:3])
        t, o = x[3:6], x[6:9]
        pred_cam = (R @ p_opt.T).T + t                    # tape in head frame seen by camera
        pred_fk = np.einsum("nij,j->ni", R_hw, o) + t_hw  # tape in head frame from FK
        return (pred_cam - pred_fk).ravel()

    best = None
    for dz in (0.0, 0.3, -0.3):  # a few starting rotations around the guess
        R0 = init_R @ axis_angle([0, 1, 0], dz)
        x0 = np.r_[matrix_to_rotvec(R0), init_t, 0.0, 0.0, 0.0]
        r = least_squares(residual, x0, loss="soft_l1", f_scale=0.01)
        if best is None or r.cost < best.cost:
            best = r
    x = best.x
    res = residual(x).reshape(-1, 3)
    return rotvec_to_matrix(x[:3]), x[3:6], x[6:9], np.linalg.norm(res, axis=1)


def rpy_from_matrix(R):
    from scipy.spatial.transform import Rotation
    y, p, r = Rotation.from_matrix(R).as_euler("ZYX")
    return [r, p, y]


def project(K, p):
    return K[0] * p[0] / p[2] + K[2], K[4] * p[1] / p[2] + K[5]


def cmd_solve(args):
    import cv2

    caps = sorted(glob.glob(os.path.join(args.dir, "cap_*")))
    if not caps:
        sys.exit(f"no captures in {args.dir}")
    jt, jq = load_joints(os.path.join(args.dir, "joints.jsonl"))
    urdf = Urdf(args.urdf)
    clicks = click_points(caps, os.path.join(args.dir, "clicks.json"), args.scale)

    rows = []
    for d in caps:
        key = os.path.basename(d)
        if clicks.get(key) is None:
            print(f"{key}: skipped (no click)")
            continue
        info = json.load(open(os.path.join(d, "info.json")))
        depth = np.load(os.path.join(d, "depth.npy"))
        p = pixel_to_optical(depth, info["K"], *clicks[key])
        q, gap, spread = joints_at(jt, jq, info["t"], args.window)
        if p is None:
            print(f"{key}: no valid depth at the click -> skipped")
            continue
        if q is None:
            print(f"{key}: no joint sample within {args.window}s (nearest {gap:.2f}s) -> skipped")
            continue
        flag = "  <-- robot moving?" if spread > args.max_spread_deg else ""
        print(f"{key}: depth {p[2]:.3f} m, joints spread {spread:.2f} deg{flag}")
        R_hw, t_hw = head_from_wrist(urdf, q)
        rows.append({"key": key, "p": p, "R_hw": R_hw, "t_hw": t_hw, "K": info["K"], "uv": clicks[key], "dir": d})
    if len(rows) < 4:
        sys.exit(f"only {len(rows)} usable captures; need at least 4 (10-15 recommended)")

    init_R = rpy_matrix(CURRENT_GUESS["rpy"]) @ OPT_TO_BODY
    init_t = np.array(CURRENT_GUESS["translation"])
    P = np.array([r["p"] for r in rows])
    RHW = np.array([r["R_hw"] for r in rows])
    THW = np.array([r["t_hw"] for r in rows])
    R, t, o, err = solve_extrinsics(P, RHW, THW, init_R, init_t)

    # drop gross outliers once (wrong click / depth on the background)
    med = np.median(err)
    keep = err < max(3 * med, 0.03)
    if (~keep).any() and keep.sum() >= 4:
        print("outliers dropped:", [rows[i]["key"] for i in np.flatnonzero(~keep)])
        rows = [r for r, k in zip(rows, keep) if k]
        R, t, o, err = solve_extrinsics(P[keep], RHW[keep], THW[keep], init_R, init_t)

    R_body = R @ OPT_TO_BODY.T
    rpy = rpy_from_matrix(R_body)
    g_R = rpy_matrix(CURRENT_GUESS["rpy"])
    dang = math.degrees(np.linalg.norm(matrix_to_rotvec(g_R.T @ R_body)))
    dpos = np.linalg.norm(t - init_t) * 1000

    lines = [
        f"captures used: {len(rows)}",
        f"residual (tape position, camera vs FK): RMS {np.sqrt(np.mean(err**2))*1000:.1f} mm, "
        f"max {err.max()*1000:.1f} mm",
        "per capture [mm]: " + ", ".join(f"{r['key']}={e*1000:.1f}" for r, e in zip(rows, err)),
        f"tape offset in {urdf.child_of[WRIST_JOINT]} frame [m]: {np.round(o, 4).tolist()}",
        "",
        "ZMiniCenter (left camera centre, body axes x fwd / y left / z up) in HEAD_P_LINK:",
        f"  translation: [{t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f}]",
        f"  rotation: [{rpy[0]:.4f}, {rpy[1]:.4f}, {rpy[2]:.4f}]   # rpy rad "
        f"= roll {math.degrees(rpy[0]):.1f}, pitch {math.degrees(rpy[1]):.1f}, yaw {math.degrees(rpy[2]):.1f} deg",
        f"difference from the current guess: position {dpos:.0f} mm, rotation {dang:.1f} deg",
    ]
    report = "\n".join(lines)
    print("\n" + report)
    with open(os.path.join(args.dir, "result.txt"), "w") as f:
        f.write(report + "\n")

    # check images: clicked point (green), FK prediction with the new (red) and current (blue) extrinsics
    out = os.path.join(args.dir, "check")
    os.makedirs(out, exist_ok=True)
    for r in rows:
        img = cv2.imread(os.path.join(r["dir"], "rgb.png"))
        tape_head = r["R_hw"] @ o + r["t_hw"]
        for (Rc, tc, col) in ((R, t, (0, 0, 255)), (init_R, init_t, (255, 0, 0))):
            pc = Rc.T @ (tape_head - tc)
            if pc[2] > 0.05:
                u, v = project(r["K"], pc)
                if -1e4 < u < 1e4 and -1e4 < v < 1e4:
                    cv2.drawMarker(img, (int(u), int(v)), col, cv2.MARKER_TILTED_CROSS, 18, 2)
        cv2.circle(img, (int(r["uv"][0]), int(r["uv"][1])), 6, (0, 255, 0), 2)
        cv2.imwrite(os.path.join(out, r["key"] + ".png"), img)
    print(f"\ncheck images: {out}  (green = clicked, red = new calibration, blue = current guess)")


# controller ZMiniCenter (ArUco calibration 2026-11-06) and the 2026-12-01 tape calibration
CALIBRATED = {"translation": [0.0915, 0.0291, 0.1213], "rpy": [0.0038, 0.1759, 0.0009]}
OURS_20261201 = {"translation": [0.1062, 0.0284, 0.1147], "rpy": [0.0267, 0.1917, -0.0445]}
# green tape on the right wrist flange, solved together with the extrinsics (R_WRIST_Y_LINK frame)
TAPE_OFFSET = [0.0282, 0.0246, -0.0663]
SOLE_OFFSET = {"R_ANKLE_P_LINK": [0.015, -0.01, -0.097], "L_ANKLE_P_LINK": [0.015, 0.01, -0.097]}


def feet_frame(urdf, q):
    """Frame on the floor between the two foot centres: x forward, y left, z up (in the root frame)."""
    centres, Rs = [], []
    for link, off in SOLE_OFFSET.items():
        R, p = urdf.pose(link, q)
        centres.append(p + R @ np.array(off))
        Rs.append(R)
    origin = 0.5 * (centres[0] + centres[1])
    z = Rs[0][:, 2] + Rs[1][:, 2]
    z /= np.linalg.norm(z)
    x = Rs[0][:, 0] + Rs[1][:, 0]
    x -= z * (x @ z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z]), origin


def image_to_numpy(msg):
    """sensor_msgs/Image (bgr8 / rgb8 / bgra8 / 32FC1) -> numpy, without cv_bridge (numpy 2 venv)."""
    if msg.encoding == "32FC1":
        a = np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        return a.copy()
    ch = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4}[msg.encoding]
    a = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)
    if msg.encoding.startswith("rgb"):
        a = a[:, :, [2, 1, 0]]
    return np.ascontiguousarray(a[:, :, :3])


def cmd_measure(args):
    import cv2
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image
    from ultralytics import YOLO

    model = YOLO(args.model)
    urdf = Urdf(args.urdf)
    os.makedirs(args.out, exist_ok=True)
    joints_path = os.path.join(args.out, "joints.jsonl")

    class Cam(Node):
        def __init__(self):
            super().__init__("rhps1_head_camera_measure")
            qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Image, args.rgb_topic, self.on_rgb, qos)
            self.create_subscription(Image, args.depth_topic, self.on_depth, qos)
            self.create_subscription(CameraInfo, args.info_topic, self.on_info, qos)
            self.lock = threading.Lock()
            self.rgb, self.depths, self.K = None, deque(maxlen=5), None

        def on_rgb(self, m):
            img = image_to_numpy(m)
            with self.lock:
                self.rgb = img

        def on_depth(self, m):
            d = image_to_numpy(m).astype(np.float32)
            with self.lock:
                self.depths.append(d)

        def on_info(self, m):
            with self.lock:
                self.K = list(m.k)

    def latest_joints():
        with open(joints_path, "rb") as f:
            f.seek(0, 2)
            f.seek(max(f.tell() - 20000, 0))
            last = f.read().decode(errors="ignore").strip().splitlines()[-1]
        s = json.loads(last)
        return s["q"], time.time() - s["t"]

    rclpy.init()
    node = Cam()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    frames = {"controller": CALIBRATED, "ours 12-01": OURS_20261201, "old guess": CURRENT_GUESS}
    print(f"Needs '{os.path.basename(__file__)} joints' running into {args.out}. Enter = measure, q + Enter = quit.",
          flush=True)
    n = 0
    while True:
        line = sys.stdin.readline()
        if not line or line.strip().lower() == "q":
            break
        with node.lock:
            rgb = None if node.rgb is None else node.rgb.copy()
            depths = list(node.depths)
            K = node.K
        if rgb is None or not depths or K is None:
            print("camera not ready", flush=True)
            continue
        try:
            q, age = latest_joints()
        except (OSError, IndexError, ValueError):
            print(f"no joint samples in {joints_path}", flush=True)
            continue
        if age > 1.0:
            print(f"joint samples are {age:.1f} s old - is the joints recorder running?", flush=True)
            continue
        missing = [j for j in CHAIN_JOINTS + ["R_ANKLE_P", "L_ANKLE_P"] if j not in q]
        if missing:
            print(f"joint sample lacks {missing} (restart the joints recorder with the new version)", flush=True)
            continue
        stack = np.stack(depths)
        depth = np.nanmedian(np.where(np.isfinite(stack), stack, np.nan), axis=0)
        Rh, ph = urdf.pose(HEAD_LINK, q)
        Rf, pf = feet_frame(urdf, q)
        Rw, pw = urdf.pose(urdf.child_of[WRIST_JOINT], q)
        tape_root = Rw @ np.array(TAPE_OFFSET) + pw
        res = model.predict(rgb, conf=args.conf, verbose=False)[0]
        names = res.names
        n += 1
        vis = rgb.copy()
        print(f"--- measurement {n}: {0 if res.masks is None else len(res.masks)} object(s); "
              f"head yaw {math.degrees(q['HEAD_Y']):.1f}, pitch {math.degrees(q['HEAD_P']):.1f} deg", flush=True)
        if res.masks is None:
            continue
        h, w = depth.shape
        fx, fy, cx, cy = K[0], K[4], K[2], K[5]
        for i, m in enumerate(res.masks.data.cpu().numpy()):
            label = names[int(res.boxes.cls[i])]
            if args.classes and label not in args.classes:
                continue
            mask = cv2.resize(m.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
            mask = cv2.erode(mask.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
            vs, us = np.nonzero(mask)
            z = depth[vs, us]
            ok = np.isfinite(z) & (z > 0.1) & (z < 4.0)
            if ok.sum() < 20:
                print(f"  {label}: not enough depth", flush=True)
                continue
            zs, us_, vs_ = z[ok], us[ok], vs[ok]
            # keep the front surface (drop background pixels that leak into the mask)
            keep = zs <= np.percentile(zs, 60) + 0.03
            pts = np.column_stack([(us_[keep] - cx) * zs[keep] / fx, (vs_[keep] - cy) * zs[keep] / fy, zs[keep]])
            p_opt = np.median(pts, axis=0)
            out = [f"  {label} ({float(res.boxes.conf[i]):.2f}): {p_opt[2]*100:.0f} cm from the camera"]
            for tag, fr in frames.items():
                Rc = rpy_matrix(fr["rpy"]) @ OPT_TO_BODY
                p_head = Rc @ p_opt + np.array(fr["translation"])
                p_root = Rh @ p_head + ph
                p_feet = Rf.T @ (p_root - pf)
                out.append(f"    [{tag:10s}] to the wrist tape {np.linalg.norm(p_root - tape_root)*100:6.1f} cm | "
                           f"forward {p_feet[0]*100:6.1f} cm, left {p_feet[1]*100:6.1f} cm, "
                           f"height above floor {p_feet[2]*100:6.1f} cm")
            print("\n".join(out), flush=True)
            x0, y0 = int(np.median(us_)), int(np.median(vs_))
            vis[mask] = (0.5 * vis[mask] + 0.5 * np.array([0, 255, 0])).astype(np.uint8)
            cv2.putText(vis, label, (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        path = os.path.join(args.out, f"measure_{n:02d}.png")
        cv2.imwrite(path, vis)
        print(f"  image: {path}", flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("joints")
    a.add_argument("--out", required=True)
    a.add_argument("--topic", default="/control/rhps1/joint_states")
    a.add_argument("--rate", type=float, default=30.0)
    b = sub.add_parser("capture")
    b.add_argument("--out", required=True)
    b.add_argument("--rgb-topic", default="/rtgr/robot/head_camera/rgb/image_raw")
    b.add_argument("--depth-topic", default="/rtgr/robot/head_camera/depth/image_raw")
    b.add_argument("--info-topic", default="/rtgr/robot/head_camera/camera_info")
    b.add_argument("--depth-frames", type=int, default=5)
    c = sub.add_parser("solve")
    c.add_argument("--dir", required=True)
    c.add_argument("--urdf", default=DEFAULT_URDF)
    c.add_argument("--window", type=float, default=0.3, help="joint samples within +-window s of a capture")
    c.add_argument("--max-spread-deg", type=float, default=0.3)
    c.add_argument("--scale", type=float, default=2.0, help="click window zoom")
    m = sub.add_parser("measure")
    m.add_argument("--out", required=True)
    m.add_argument("--urdf", default=DEFAULT_URDF)
    m.add_argument("--model", default=os.path.expanduser(
        "~/luyisi/cornel_rtrg/real-time-goal-recognition/models/yolo26s-seg.pt"))
    m.add_argument("--conf", type=float, default=0.35)
    m.add_argument("--classes", nargs="*", default=["bottle", "cup", "wine glass", "vase"],
                   help="COCO class names to report (empty = all)")
    m.add_argument("--rgb-topic", default="/rtgr/robot/head_camera/rgb/image_raw")
    m.add_argument("--depth-topic", default="/rtgr/robot/head_camera/depth/image_raw")
    m.add_argument("--info-topic", default="/rtgr/robot/head_camera/camera_info")
    args = ap.parse_args()
    {"joints": cmd_joints, "capture": cmd_capture, "solve": cmd_solve, "measure": cmd_measure}[args.cmd](args)


if __name__ == "__main__":
    main()
