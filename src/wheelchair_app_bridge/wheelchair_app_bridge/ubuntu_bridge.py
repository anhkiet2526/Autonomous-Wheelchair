#!/usr/bin/env python3
"""
Cau noi dien thoai <-> ROS 2 Humble qua Wi-Fi (TCP). Chay tren MAY TINH CUA XE.

Dien thoai -> xe (moi lenh 1 dong chu, ket thuc bang \\n):
    v,w              dieu khien tay, vi du "0.30,-0.80"  -> /cmd_vel
    G,x,y,yaw        di toi diem (toa do trong he "map") -> Nav2 (action navigate_to_pose)
    C                dung het: huy diem den, tat tu kham pha, dung xe
    E1 / E0          bat / tat tu kham pha (chay explore_lite)
    M                luu ban do vao thu muc ~/maps   (ban cu, van giu)

  Quan ly map va diem (ban moi; moi map la 1 thu muc trong ~/wheelchair_maps):
    LM               xin danh sach map            -> khung 5
    NM,ten           tao map moi (va mo no)
    OM,ten           mo map (chon map dang dung)  -> khung 6 (cac diem da luu)
    LP               xin danh sach diem cua map dang mo -> khung 6
    SP,ten,x,y,yaw   luu diem vao map dang mo (trung ten thi ghi de)
    DP,ten           xoa diem
    SM               luu ban do hien tai (map_saver_cli) vao thu muc cua map dang mo
    RS               tao lai ban do (reset RTAB-Map)
    CAM1 / CAM0      bat / tat gui anh camera ve dien thoai
    PING             giu ket noi (bo qua)
    PP,x,y,yaw       tinh duong di toi diem (Nav2 compute_path_to_pose) -> khung 8, chua di
    RN,cu,moi        doi ten map (doi ca file .pgm/.yaml ben trong)

Xe -> dien thoai (khung nhi phan: 1 byte loai + 4 byte do dai + noi dung, big-endian):
    1 = ban do   (int32 w, int32 h, float32 res, float32 origin_x, float32 origin_y, du lieu zlib)
    2 = vi tri   (float32 x, y, yaw trong he "map")
    3 = thong bao chu (UTF-8)
    4 = trang thai (1 byte: bit0 = dang tu kham pha, bit1 = dang di toi diem den)
    5 = danh sach map  (UTF-8, moi dong 1 ten)
    6 = cac diem cua map dang mo (UTF-8, moi dong "ten|x|y|yaw", yaw tinh bang rad)
    7 = anh camera (JPEG)
    8 = duong di (n cap float32 x, y trong he "map"; rong = xoa duong)
    9 = hinh xem truoc cua map (ten map, "\n", roi anh PNG)
   10 = ket qua diem den (1 byte: 1 = da toi, 2 = da huy, 3 = khong di duoc)

Chay (khong can sudo):
    source /opt/ros/humble/setup.bash
    python3 ubuntu_bridge.py

Can co san tren xe: RTAB-Map (topic /map, TF map->base_link), python3-numpy.
Muon xem camera: dat CAMERA_TOPIC ben duoi (nen dung topic "/compressed"; topic anh tho can python3-opencv).
Muon chon diem den: Nav2 dang chay.  Muon tu kham phan: sudo apt install ros-humble-explore-lite
"""

import json
import math
import os
import queue
import re
import signal
import socket
import struct
import subprocess
import threading
import time
import zlib

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

try:
    import cv2  # chi can neu CAMERA_TOPIC la anh tho (khong phai /compressed)
except ImportError:
    cv2 = None

try:
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from rclpy.action import ActionClient

    HAVE_NAV2 = True
except ImportError:
    HAVE_NAV2 = False

# ---------------- Cau hinh ----------------
HOST = "0.0.0.0"
PORT = 5005

CMD_VEL_TOPIC = "/cmd_vel"
MAP_TOPIC = "/map"
MAP_FRAME = "map"
BASE_FRAME = "base_link"          # doi thanh base_footprint neu xe cua ban dung ten do
NAV_ACTION = "navigate_to_pose"
PATH_ACTION = "compute_path_to_pose"
PLAN_TOPIC = "/plan"              # duong Nav2 dang di, chuyen tiep ve app khi dang tu hanh
PLAN_MIN_INTERVAL = 0.5
PATH_MAX_POINTS = 400
THUMB_MAX_SIDE = 240              # canh dai nhat cua hinh xem truoc map (pixel)

MAX_V = 1.0                       # m/s   - gioi han an toan
MAX_W = 2.0                       # rad/s
TIMEOUT_S = 0.5                   # khong co lenh tay trong thoi gian nay -> dung xe
IDLE_DROP_S = 3.0                 # khong co du lieu tu dien thoai -> coi nhu mat ket noi
MAP_MIN_INTERVAL = 0.5            # gui ban do toi da 2 lan/giay
CANCEL_ON_DISCONNECT = True       # mat ket noi dien thoai -> huy diem den va tat tu kham pha

# Chan vat can khi lai tay (dua tren ban do /map da co + vi tri xe tren ban do)
GUARD_ENABLED = True
ROBOT_RADIUS = 0.35               # m - ban kinh vong tron bao quanh xe (do va sua cho dung xe cua ban)
GUARD_LOOK_M = 0.6                # m - nhin truoc quang duong nay theo huong dang di
GUARD_STEP_M = 0.05               # m - buoc kiem tra
GUARD_OCC = 50                    # o co gia tri >= so nay la vat can
GUARD_UNKNOWN_BLOCKS = False      # True: vung chua biet / ngoai ban do cung bi chan

EXPLORE_CMD = ["ros2", "run", "explore_lite", "explore"]
MAP_SAVE_DIR = os.path.expanduser("~/maps")

MAPS_DIR = os.path.expanduser("~/wheelchair_maps")   # moi map = 1 thu muc con, co file points.json
POINTS_FILE = "points.json"

# Camera: doi cho dung ten topic tren xe (xem bang: ros2 topic list | grep image)
CAMERA_TOPIC = "/camera/color/image_raw/compressed"
CAM_MIN_INTERVAL = 0.2            # toi da 5 anh/giay
CAM_WIDTH = 320                   # chi dung khi CAMERA_TOPIC la anh tho
JPEG_QUALITY = 60

# Dich vu tao lai ban do cua RTAB-Map (thu lan luot)
RESET_SERVICES = ["/rtabmap/reset", "/reset"]

T_MAP, T_POSE, T_TEXT, T_STATE, T_MAPS, T_POINTS, T_IMAGE, T_PATH, T_THUMB, T_RESULT = 1, 2, 3, 4, 5, 6, 7, 8, 9, 10

NAME_RE = re.compile(r"[\w\- ]{1,40}")    # ten map/diem: chu, so, _, -, dau cach (khong co / . , |)


class Bridge(Node):
    def __init__(self):
        super().__init__("phone_bridge")

        self.cmd_pub = self.create_publisher(Twist, CMD_VEL_TOPIC, 10)

        # Topic /map thuong "chot" ban do cuoi cung (transient_local)
        map_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, MAP_TOPIC, self._on_map, map_qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.nav_client = ActionClient(self, NavigateToPose, NAV_ACTION) if HAVE_NAV2 else None
        self.path_client = ActionClient(self, ComputePathToPose, PATH_ACTION) if HAVE_NAV2 else None
        self._plan_last_t = 0.0
        self._path_req = 0
        self.create_subscription(Path, PLAN_TOPIC, self._on_plan, 10)

        self._conn = None
        self._send_lock = threading.Lock()
        self._cmd_q = queue.Queue()

        self._last_map_frame = None
        self._last_map_t = 0.0
        self._guard_msg = None        # ban do day du moi nhat (de chan vat can)
        self._guard_cache = None
        self._guard_warned = False
        self._guard_note_t = 0.0

        self._manual_alive = False
        self._manual_last_rx = 0.0

        self._goal_id = 0
        self._goal_handle = None
        self._nav_active = False
        self._explore_proc = None

        self._active_map = None
        self._cam_on = False
        self._cam_last = 0.0
        self._reset_clients = [self.create_client(Empty, n) for n in RESET_SERVICES]

        if CAMERA_TOPIC.endswith("compressed"):
            self.create_subscription(CompressedImage, CAMERA_TOPIC, self._on_cam_compressed, qos_profile_sensor_data)
        else:
            self.create_subscription(Image, CAMERA_TOPIC, self._on_cam_raw, qos_profile_sensor_data)
            if cv2 is None:
                self.get_logger().warn("Chua cai python3-opencv nen khong gui duoc anh tho; dung topic /compressed")

        self.create_timer(0.02, self._process_cmds)
        self.create_timer(0.1, self._watchdog)
        self.create_timer(0.1, self._pose_tick)

    # ---------- Ket noi voi dien thoai ----------

    def set_connection(self, conn):
        with self._send_lock:
            self._conn = conn
        if conn is not None:
            self._text("Đã kết nối tới xe")
            if self._last_map_frame is not None:
                self._send_frame(*self._last_map_frame)
            self._send_state()
            self._send_maps()
            if self._active_map is not None:
                self._send_points()

    def enqueue(self, line: str):
        self._cmd_q.put(line)

    def _send_frame(self, ftype: int, payload: bytes, droppable: bool = False):
        # droppable (anh camera): neu dang gui khung khac thi bo qua, khong cho
        if not self._send_lock.acquire(blocking=not droppable):
            return
        try:
            conn = self._conn
            if conn is None:
                return
            try:
                conn.sendall(struct.pack(">BI", ftype, len(payload)) + payload)
            except OSError:
                # Khung co the bi gui do -> dong ket noi de dien thoai ket noi lai
                self._conn = None
                try:
                    conn.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
        finally:
            self._send_lock.release()

    def _text(self, s: str):
        self.get_logger().info(s)
        self._send_frame(T_TEXT, s.encode("utf-8"))

    def _send_state(self):
        flags = (1 if self._explore_proc is not None else 0) | (2 if self._nav_active else 0)
        self._send_frame(T_STATE, bytes([flags]))

    # ---------- Ban do va vi tri ----------

    def _on_map(self, msg: OccupancyGrid):
        self._guard_msg = msg
        now = time.monotonic()
        if now - self._last_map_t < MAP_MIN_INTERVAL:
            return
        self._last_map_t = now

        w, h = msg.info.width, msg.info.height
        if w == 0 or h == 0:
            return
        grid = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
        known = grid != -1
        if not known.any():
            return

        # Cat bo vung chua biet o vien de gui it du lieu
        rows = np.where(known.any(axis=1))[0]
        cols = np.where(known.any(axis=0))[0]
        m = 5
        r0, r1 = max(rows[0] - m, 0), min(rows[-1] + m + 1, h)
        c0, c1 = max(cols[0] - m, 0), min(cols[-1] + m + 1, w)
        crop = np.ascontiguousarray(grid[r0:r1, c0:c1])

        res = msg.info.resolution
        ox = msg.info.origin.position.x + c0 * res
        oy = msg.info.origin.position.y + r0 * res
        head = struct.pack(">iifff", crop.shape[1], crop.shape[0], res, ox, oy)
        payload = head + zlib.compress(crop.tobytes(), 3)

        self._last_map_frame = (T_MAP, payload)
        self._send_frame(T_MAP, payload)

    def _pose_tick(self):
        if self._conn is None:
            return
        try:
            t = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, rclpy.time.Time())
        except TransformException:
            return
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        p = t.transform.translation
        self._send_frame(T_POSE, struct.pack(">fff", p.x, p.y, yaw))

    # ---------- Xu ly lenh tu dien thoai ----------

    def _process_cmds(self):
        while True:
            try:
                line = self._cmd_q.get_nowait()
            except queue.Empty:
                break
            try:
                self._handle_line(line)
            except Exception as e:  # khong de mot lenh loi lam sap ca cau noi
                self.get_logger().error(f"Loi khi xu ly lenh {line!r}: {e}")

    def _busy(self) -> bool:
        return self._nav_active or self._explore_proc is not None

    def _handle_line(self, line: str):
        if not line:
            return
        parts = line.split(",")
        head = parts[0]
        if line == "#DISCONNECT":
            self._cam_on = False
            if CANCEL_ON_DISCONNECT:
                self._cancel_autonomy("Mất kết nối điện thoại: đã dừng xe")
            elif not self._busy():
                self._publish(0.0, 0.0)
            self._manual_alive = False
        elif head == "G":
            self._cmd_goal(line)
        elif head == "C":
            self._cancel_autonomy("Đã dừng")
        elif head == "E1":
            self._explore_start()
        elif head == "E0":
            self._explore_stop()
        elif head == "M":
            self._save_map()
        elif head == "LM":
            self._send_maps()
        elif head == "NM":
            self._new_map(parts[1] if len(parts) > 1 else "")
        elif head == "OM":
            self._open_map(parts[1] if len(parts) > 1 else "")
        elif head == "LP":
            self._send_points()
        elif head == "SP":
            self._save_point(parts)
        elif head == "DP":
            self._delete_point(parts[1] if len(parts) > 1 else "")
        elif head == "SM":
            self._save_active_map()
        elif head == "RS":
            self._reset_slam()
        elif head == "PING":
            pass
        elif head == "PP":
            self._cmd_path(line)
        elif head == "RN":
            self._rename_map(parts[1] if len(parts) > 1 else "", parts[2] if len(parts) > 2 else "")
        elif head == "CAM1":
            self._cam_on = True
        elif head == "CAM0":
            self._cam_on = False
        else:
            self._cmd_vel(line)

    def _publish(self, v: float, w: float):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.cmd_pub.publish(msg)

    def _cmd_vel(self, line: str):
        try:
            v_str, w_str = line.split(",")
            v, w = float(v_str), float(w_str)
        except ValueError:
            self.get_logger().warn(f"Bo qua du lieu khong hop le: {line!r}")
            return
        v = max(-MAX_V, min(MAX_V, v))
        w = max(-MAX_W, min(MAX_W, w))
        nonzero = abs(v) > 1e-3 or abs(w) > 1e-3

        if nonzero:
            if self._busy():
                self._cancel_autonomy("Điều khiển tay: đã tắt chế độ tự động")
            if self._guard_blocks(v, w):
                v = 0.0                       # chi chan tinh tien/lui, van cho xoay de thoat
                self._guard_note()
            self._publish(v, w)
        elif not self._busy():
            # Dang tu dong thi bo qua "0,0" de khong tranh quyen voi Nav2
            self._publish(0.0, 0.0)

        self._manual_alive = True
        self._manual_last_rx = time.monotonic()

    # ---------- Chan vat can khi lai tay ----------

    def _guard_grid(self):
        msg = self._guard_msg
        if msg is None or msg.info.width == 0 or msg.info.height == 0:
            return None
        c = self._guard_cache
        if c is not None and c["msg"] is msg:
            return c
        w, h, res = msg.info.width, msg.info.height, msg.info.resolution
        arr = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
        occ = arr >= GUARD_OCC
        if GUARD_UNKNOWN_BLOCKS:
            occ = occ | (arr == -1)
        r = int(math.ceil(ROBOT_RADIUS / res))
        dy, dx = np.mgrid[-r:r + 1, -r:r + 1]
        inside = dx * dx + dy * dy <= (ROBOT_RADIUS / res) ** 2
        self._guard_cache = {
            "msg": msg, "occ": occ, "res": res, "h": h, "w": w,
            "ox": msg.info.origin.position.x, "oy": msg.info.origin.position.y,
            "dx": dx[inside].astype(int), "dy": dy[inside].astype(int),
        }
        return self._guard_cache

    def _guard_count(self, g, x: float, y: float) -> int:
        ci = int(math.floor((x - g["ox"]) / g["res"]))
        cj = int(math.floor((y - g["oy"]) / g["res"]))
        cols = ci + g["dx"]
        rows = cj + g["dy"]
        ok = (cols >= 0) & (cols < g["w"]) & (rows >= 0) & (rows < g["h"])
        n = int(g["occ"][rows[ok], cols[ok]].sum())
        if GUARD_UNKNOWN_BLOCKS:
            n += int((~ok).sum())
        return n

    def _guard_blocks(self, v: float, w: float) -> bool:
        """True neu di tiep theo lenh (v, w) se dua xe vao vung vat can trong ban do."""
        if not GUARD_ENABLED or abs(v) < 1e-3:
            return False
        g = self._guard_grid()
        try:
            t = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, rclpy.time.Time())
        except TransformException:
            t = None
        if g is None or t is None:
            if not self._guard_warned:
                self._guard_warned = True
                self._text("Chưa có bản đồ hoặc vị trí xe: không chặn được vật cản khi lái tay")
            return False
        self._guard_warned = False
        q = t.transform.rotation
        th = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x, y = t.transform.translation.x, t.transform.translation.y

        base = self._guard_count(g, x, y)
        dt = GUARD_STEP_M / abs(v)
        for _ in range(max(1, int(GUARD_LOOK_M / GUARD_STEP_M))):
            th += 0.5 * w * dt
            x += v * dt * math.cos(th)
            y += v * dt * math.sin(th)
            th += 0.5 * w * dt
            if self._guard_count(g, x, y) > base:
                return True
        return False

    def _guard_note(self):
        now = time.monotonic()
        if now - self._guard_note_t > 2.0:
            self._guard_note_t = now
            self._text("Có vật cản trên bản đồ phía trước: xe không đi tiếp")

    def _watchdog(self):
        # Mat lenh tay qua lau -> dung xe (chi khi khong o che do tu dong)
        if self._manual_alive and time.monotonic() - self._manual_last_rx > TIMEOUT_S:
            self._manual_alive = False
            if not self._busy():
                self._publish(0.0, 0.0)
                self.get_logger().warn("Mat tin hieu -> dung xe")
        # explore_lite tu thoat
        p = self._explore_proc
        if p is not None and p.poll() is not None:
            self._explore_proc = None
            self._text("Tự khám phá đã kết thúc")
            self._send_state()

    # ---------- Diem den (Nav2) ----------

    def _cmd_goal(self, line: str):
        if not HAVE_NAV2:
            self._text("Chưa cài nav2_msgs (sudo apt install ros-humble-nav2-msgs)")
            return
        try:
            _, xs, ys, yaws = line.split(",")
            x, y, yaw = float(xs), float(ys), float(yaws)
        except ValueError:
            self.get_logger().warn(f"Diem den khong hop le: {line!r}")
            return
        if not self.nav_client.server_is_ready():
            self._text("Nav2 chưa chạy (không thấy navigate_to_pose)")
            return

        if self._explore_proc is not None:
            self._explore_stop(silent=True)

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = MAP_FRAME
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self._goal_id += 1
        gid = self._goal_id
        self._nav_active = True
        self._send_state()
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(lambda f, g=gid: self._on_goal_response(f, g))

    def _on_goal_response(self, fut, gid):
        gh = fut.result()
        if gid != self._goal_id:
            if gh.accepted:
                gh.cancel_goal_async()  # diem den nay da bi huy hoac thay the
            return
        if not gh.accepted:
            self._nav_active = False
            self._text("Nav2 từ chối điểm đến")
            self._send_state()
            self._send_frame(T_RESULT, bytes([3]))
            return
        self._goal_handle = gh
        self._text("Đang đi tới điểm đến...")
        gh.get_result_async().add_done_callback(lambda f, g=gid: self._on_goal_result(f, g))

    def _on_goal_result(self, fut, gid):
        if gid != self._goal_id:
            return
        status = fut.result().status
        self._nav_active = False
        self._goal_handle = None
        names = {
            GoalStatus.STATUS_SUCCEEDED: "Đã tới điểm đến",
            GoalStatus.STATUS_CANCELED: "Đã huỷ điểm đến",
            GoalStatus.STATUS_ABORTED: "Không đi được tới điểm đến",
        }
        self._text(names.get(status, f"Kết thúc (mã {status})"))
        self._send_state()
        code = {GoalStatus.STATUS_SUCCEEDED: 1, GoalStatus.STATUS_CANCELED: 2}.get(status, 3)
        self._send_frame(T_RESULT, bytes([code]))

    # ---------- Duong di (xem truoc va dang di) ----------

    def _send_path(self, poses):
        pts = [(p.pose.position.x, p.pose.position.y) for p in poses]
        if len(pts) > PATH_MAX_POINTS:
            step = len(pts) / PATH_MAX_POINTS
            pts = [pts[int(i * step)] for i in range(PATH_MAX_POINTS)] + [pts[-1]]
        payload = b"".join(struct.pack(">ff", x, y) for x, y in pts)
        self._send_frame(T_PATH, payload)

    def _on_plan(self, msg):
        if not self._nav_active or self._conn is None:
            return
        now = time.monotonic()
        if now - self._plan_last_t < PLAN_MIN_INTERVAL:
            return
        self._plan_last_t = now
        self._send_path(msg.poses)

    def _cmd_path(self, line: str):
        """PP,x,y,yaw: hoi Nav2 duong se di (khong di), gui ve app de ve len ban do."""
        if not HAVE_NAV2:
            self._text("Chưa cài nav2_msgs (sudo apt install ros-humble-nav2-msgs)")
            return
        try:
            _, xs, ys, yaws = line.split(",")
            x, y, yaw = float(xs), float(ys), float(yaws)
        except ValueError:
            self.get_logger().warn(f"Diem khong hop le: {line!r}")
            return
        self._send_frame(T_PATH, b"")  # xoa duong cu
        if not self.path_client.server_is_ready():
            self._text("Nav2 chưa chạy (không thấy compute_path_to_pose)")
            return
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = MAP_FRAME
        goal.goal.pose.position.x = x
        goal.goal.pose.position.y = y
        goal.goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.goal.pose.orientation.w = math.cos(yaw / 2.0)
        goal.use_start = False  # bat dau tu vi tri hien tai cua xe
        self._path_req += 1
        rid = self._path_req
        fut = self.path_client.send_goal_async(goal)
        fut.add_done_callback(lambda f, r=rid: self._on_path_response(f, r))

    def _on_path_response(self, fut, rid):
        gh = fut.result()
        if not gh.accepted:
            if rid == self._path_req:
                self._text("Nav2 từ chối tính đường đi")
            return
        gh.get_result_async().add_done_callback(lambda f, r=rid: self._on_path_result(f, r))

    def _on_path_result(self, fut, rid):
        if rid != self._path_req or self._nav_active:
            return  # co yeu cau moi hon, hoac xe da dang di (dung /plan)
        res = fut.result()
        poses = list(res.result.path.poses) if res.result is not None else []
        if not poses:
            self._text("Không tìm được đường tới điểm này")
            return
        self._send_path(poses)

    def _cancel_autonomy(self, msg=None):
        self._goal_id += 1  # cac phan hoi tre cua diem den cu se tu bo
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        self._nav_active = False
        if self._explore_proc is not None:
            self._explore_stop(silent=True)
        self._publish(0.0, 0.0)
        if msg:
            self._text(msg)
        self._send_state()

    # ---------- Tu kham pha (explore_lite) ----------

    def _explore_start(self):
        if self._explore_proc is not None:
            return
        if not HAVE_NAV2:
            self._text("Cần Nav2 để tự khám phá")
            return
        if self._nav_active:
            self._cancel_autonomy()
        try:
            self._explore_proc = subprocess.Popen(EXPLORE_CMD, start_new_session=True)
        except Exception as e:
            self._text(f"Không chạy được explore_lite: {e}")
            return
        self._text("Đang tự khám phá...")
        self._send_state()

    def _explore_stop(self, silent=False):
        p = self._explore_proc
        self._explore_proc = None
        if p is None:
            return

        def reap():
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGINT)
                p.wait(timeout=3)
            except Exception:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except Exception:
                    pass

        threading.Thread(target=reap, daemon=True).start()
        self._publish(0.0, 0.0)
        if not silent:
            self._text("Đã tắt tự khám phá")
        self._send_state()

    # ---------- Luu ban do ----------

    def _save_map(self):
        def work():
            try:
                os.makedirs(MAP_SAVE_DIR, exist_ok=True)
                name = os.path.join(MAP_SAVE_DIR, "map_" + time.strftime("%Y%m%d_%H%M%S"))
                r = subprocess.run(
                    ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", name],
                    capture_output=True,
                    timeout=30,
                )
                if r.returncode == 0:
                    self._text(f"Đã lưu bản đồ: {name}.yaml")
                else:
                    self._text("Lưu bản đồ thất bại (đã cài nav2_map_server chưa?)")
            except Exception as e:
                self._text(f"Lưu bản đồ thất bại: {e}")

        self._text("Đang lưu bản đồ...")
        threading.Thread(target=work, daemon=True).start()


    # ---------- Quan ly map va diem da luu ----------

    @staticmethod
    def _valid_name(name: str) -> bool:
        return bool(NAME_RE.fullmatch(name)) and name.strip() == name

    def _map_dir(self, name: str) -> str:
        return os.path.join(MAPS_DIR, name)

    def _list_maps(self):
        os.makedirs(MAPS_DIR, exist_ok=True)
        return sorted(
            d for d in os.listdir(MAPS_DIR)
            if self._valid_name(d) and os.path.isdir(self._map_dir(d))
        )

    def _send_maps(self):
        try:
            names = self._list_maps()
        except OSError as e:
            self._text(f"Không đọc được thư mục map: {e}")
            return
        self._send_frame(T_MAPS, "\n".join(names).encode("utf-8"))
        self._send_thumbs(names)

    @staticmethod
    def _read_pgm(path: str):
        """Doc file .pgm dang P5 (8 bit). Tra ve mang numpy (cao x rong) hoac None."""
        with open(path, "rb") as f:
            data = f.read()
        pos = 0
        tokens = []
        while len(tokens) < 4 and pos < len(data):
            while pos < len(data) and data[pos:pos + 1].isspace():
                pos += 1
            if pos < len(data) and data[pos:pos + 1] == b"#":
                while pos < len(data) and data[pos:pos + 1] != b"\n":
                    pos += 1
                continue
            start = pos
            while pos < len(data) and not data[pos:pos + 1].isspace():
                pos += 1
            tokens.append(data[start:pos])
        if len(tokens) < 4 or tokens[0] != b"P5":
            return None
        w, h, maxv = int(tokens[1]), int(tokens[2]), int(tokens[3])
        if maxv > 255 or w <= 0 or h <= 0 or w * h > 100_000_000:
            return None
        pos += 1  # mot ky tu trang sau maxval
        raw = np.frombuffer(data, dtype=np.uint8, count=w * h, offset=pos)
        return raw.reshape(h, w)

    @staticmethod
    def _png_gray(img) -> bytes:
        h, w = img.shape
        raw = b"".join(b"\x00" + img[r].tobytes() for r in range(h))

        def chunk(tag: bytes, body: bytes) -> bytes:
            return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body) & 0xFFFFFFFF)

        return (b"\x89PNG\r\n\x1a\n"
                + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 6))
                + chunk(b"IEND", b""))

    def _thumbnail(self, name: str):
        """PNG xem truoc cua map (tu <map>/<map>.pgm), hoac None neu chua luu ban do."""
        path = os.path.join(self._map_dir(name), name + ".pgm")
        if not os.path.isfile(path):
            return None
        img = self._read_pgm(path)
        if img is None:
            return None
        known = img != 205                       # 205 = vung chua biet trong map_saver
        if known.any():
            rows = np.where(known.any(axis=1))[0]
            cols = np.where(known.any(axis=0))[0]
            m = 3
            img = img[max(rows[0] - m, 0): rows[-1] + m + 1, max(cols[0] - m, 0): cols[-1] + m + 1]
        h, w = img.shape
        f = max(1, int(math.ceil(max(h, w) / THUMB_MAX_SIDE)))
        if f > 1:
            ph, pw = (-h) % f, (-w) % f
            img = np.pad(img, ((0, ph), (0, pw)), constant_values=205)
            H, W = img.shape
            img = img.reshape(H // f, f, W // f, f).min(axis=(1, 3))   # lay o toi nhat: giu duoc tuong mong
        return self._png_gray(np.ascontiguousarray(img))

    def _send_thumbs(self, names):
        for n in names:
            try:
                png = self._thumbnail(n)
            except Exception as e:
                self.get_logger().warn(f"Khong tao duoc hinh map {n}: {e}")
                continue
            if png is not None:
                self._send_frame(T_THUMB, n.encode("utf-8") + b"\n" + png)

    def _rename_map(self, old: str, new: str):
        old, new = old.strip(), new.strip()
        if not self._valid_name(old) or not os.path.isdir(self._map_dir(old)):
            self._text(f"Không có map: {old!r}")
            return
        if not self._valid_name(new):
            self._text("Tên map không hợp lệ (chỉ chữ, số, dấu cách, _ và -)")
            return
        if old == new:
            return
        if os.path.exists(self._map_dir(new)):
            self._text(f"Đã có map tên {new}")
            return
        try:
            os.rename(self._map_dir(old), self._map_dir(new))
            d = self._map_dir(new)
            for ext in (".pgm", ".yaml"):
                src = os.path.join(d, old + ext)
                if os.path.isfile(src):
                    os.rename(src, os.path.join(d, new + ext))
            ypath = os.path.join(d, new + ".yaml")
            if os.path.isfile(ypath):
                with open(ypath, encoding="utf-8") as f:
                    lines = f.read().splitlines()
                lines = [("image: " + new + ".pgm") if ln.startswith("image:") else ln for ln in lines]
                with open(ypath, "w", encoding="utf-8") as f:
                    f.write("\n".join(lines) + "\n")
        except OSError as e:
            self._text(f"Không đổi được tên: {e}")
            return
        if self._active_map == old:
            self._active_map = new
        self._send_maps()
        self._text(f"Đã đổi tên map thành {new}")

    def _new_map(self, name: str):
        name = name.strip()
        if not self._valid_name(name):
            self._text("Tên map không hợp lệ (chỉ chữ, số, dấu cách, _ và -)")
            return
        d = self._map_dir(name)
        existed = os.path.isdir(d)
        try:
            os.makedirs(d, exist_ok=True)
        except OSError as e:
            self._text(f"Không tạo được map: {e}")
            return
        self._send_maps()
        self._open_map(name, quiet=False)
        if existed:
            self._text(f"Map {name} đã có, đã mở")

    def _open_map(self, name: str, quiet: bool = True):
        name = name.strip()
        if not self._valid_name(name) or not os.path.isdir(self._map_dir(name)):
            self._text(f"Không có map: {name!r}")
            return
        self._active_map = name
        self._send_points()
        if not quiet:
            self._text(f"Đã mở map {name}")

    def _points_path(self):
        return os.path.join(self._map_dir(self._active_map), POINTS_FILE)

    def _load_points(self):
        path = self._points_path()
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            return []
        except (OSError, ValueError):
            try:
                os.replace(path, path + ".bad")  # file hong: giu lai ban sao, khong ghi de mat
            except OSError:
                pass
            self._text("File điểm bị hỏng, đã đổi tên thành points.json.bad")
            return []
        pts = []
        for d in data if isinstance(data, list) else []:
            try:
                pts.append({
                    "name": str(d["name"]),
                    "x": float(d["x"]),
                    "y": float(d["y"]),
                    "yaw": float(d.get("yaw", 0.0)),
                })
            except (KeyError, TypeError, ValueError):
                continue
        return pts

    def _store_points(self, pts):
        path = self._points_path()
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(pts, f, ensure_ascii=False, indent=2)
        os.replace(tmp, path)

    def _send_points(self):
        if self._active_map is None:
            self._text("Chưa chọn map")
            return
        pts = [p for p in self._load_points() if self._valid_name(p["name"])]
        lines = [f"{p['name']}|{p['x']:.4f}|{p['y']:.4f}|{p['yaw']:.4f}" for p in pts]
        self._send_frame(T_POINTS, "\n".join(lines).encode("utf-8"))

    def _save_point(self, parts):
        if self._active_map is None:
            self._text("Chưa chọn map")
            return
        try:
            _, name, xs, ys, yaws = parts
            name = name.strip()
            x, y, yaw = float(xs), float(ys), float(yaws)
        except ValueError:
            self.get_logger().warn(f"Diem khong hop le: {parts!r}")
            self._text("Điểm không hợp lệ")
            return
        if not self._valid_name(name):
            self._text("Tên điểm không hợp lệ (chỉ chữ, số, dấu cách, _ và -)")
            return
        if not all(map(math.isfinite, (x, y, yaw))):
            self._text("Toạ độ không hợp lệ")
            return
        try:
            pts = [p for p in self._load_points() if p["name"] != name]
            pts.append({"name": name, "x": x, "y": y, "yaw": yaw})
            self._store_points(pts)
        except OSError as e:
            self._text(f"Không lưu được điểm: {e}")
            return
        self._send_points()
        self._text(f"Đã lưu điểm {name}")

    def _delete_point(self, name: str):
        if self._active_map is None:
            self._text("Chưa chọn map")
            return
        name = name.strip()
        try:
            pts = self._load_points()
            kept = [p for p in pts if p["name"] != name]
            if len(kept) != len(pts):
                self._store_points(kept)
        except OSError as e:
            self._text(f"Không xoá được điểm: {e}")
            return
        self._send_points()
        self._text(f"Đã xoá điểm {name}")

    def _save_active_map(self):
        if self._active_map is None:
            self._text("Chưa chọn map")
            return
        name = self._active_map
        out = os.path.join(self._map_dir(name), name)

        def work():
            try:
                r = subprocess.run(
                    ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", out],
                    capture_output=True,
                    timeout=60,
                )
                if r.returncode == 0:
                    self._text(f"Đã lưu bản đồ vào map {name}")
                    self._send_maps()
                else:
                    self._text("Lưu bản đồ thất bại (đã cài nav2_map_server chưa, có /map chưa?)")
            except Exception as e:
                self._text(f"Lưu bản đồ thất bại: {e}")

        self._text("Đang lưu bản đồ...")
        threading.Thread(target=work, daemon=True).start()

    def _reset_slam(self):
        if self._busy():
            self._cancel_autonomy()
        for c in self._reset_clients:
            if c.service_is_ready():
                fut = c.call_async(Empty.Request())
                fut.add_done_callback(lambda f: self._text("Đã tạo lại bản đồ (reset RTAB-Map)"))
                self._last_map_frame = None
                return
        self._text("Không thấy dịch vụ reset của RTAB-Map (" + ", ".join(RESET_SERVICES) + ")")

    # ---------- Camera ----------

    def _cam_ready(self) -> bool:
        if not self._cam_on or self._conn is None:
            return False
        now = time.monotonic()
        if now - self._cam_last < CAM_MIN_INTERVAL:
            return False
        self._cam_last = now
        return True

    def _on_cam_compressed(self, msg: CompressedImage):
        if self._cam_ready():
            self._send_frame(T_IMAGE, bytes(msg.data), droppable=True)

    def _on_cam_raw(self, msg: Image):
        if cv2 is None or not self._cam_ready():
            return
        if msg.encoding not in ("rgb8", "bgr8"):
            return
        row = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        img = row[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            img = img[:, :, ::-1]
        if msg.width > CAM_WIDTH:
            img = cv2.resize(img, (CAM_WIDTH, int(msg.height * CAM_WIDTH / msg.width)))
        ok, buf = cv2.imencode(".jpg", np.ascontiguousarray(img), [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            self._send_frame(T_IMAGE, buf.tobytes(), droppable=True)


def serve(node: Bridge):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((HOST, PORT))
    srv.listen(1)
    print(f"Dang cho dien thoai ket noi tai cong {PORT} ...")
    print("IP cua may nay (nhap vao app): chay lenh  hostname -I")

    while True:
        conn, addr = srv.accept()
        print(f"Dien thoai da ket noi: {addr[0]}")
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        conn.settimeout(1.0)
        node.set_connection(conn)
        buf = b""
        last_data = time.monotonic()
        try:
            while True:
                try:
                    data = conn.recv(1024)
                except socket.timeout:
                    # App gui 20 lan/giay; im lang qua lau = ket noi da chet
                    if time.monotonic() - last_data > IDLE_DROP_S:
                        print("Qua lau khong co du lieu, dong ket noi")
                        break
                    continue
                if not data:
                    break
                last_data = time.monotonic()
                buf += data
                if len(buf) > 4096:
                    buf = buf[-1024:]
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    node.enqueue(line.decode("utf-8", errors="ignore").strip())
        except OSError:
            pass
        finally:
            node.set_connection(None)
            try:
                conn.close()
            except OSError:
                pass
            node.enqueue("#DISCONNECT")
            print("Dien thoai da ngat ket noi")


def main():
    rclpy.init()
    node = Bridge()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        serve(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._cancel_autonomy()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
