#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
debug_bridge — debug_hmi 的唯一数据通道（WebSocket + protobuf）。

替代 rosbridge：TF、定位状态、日志、路径、LaserScan、足迹、点云、栅格、
话题列表/统计、服务调用、/initialpose 全部走这一个 9100 端口。

在机器人本地做：
  - 点云体素降采样（默认 5~10cm）
  - 坐标 int16 厘米量化 + zlib
  - 按客户端订阅的 rate_hz 主动推送
  - 服务/初始位姿/话题查询按请求执行

协议：debug_bridge/proto/debug_bridge.proto（包名 debug_bridge）
浏览器：protobufjs/light + 生成的 JSON descriptor

Python 2.7（Melodic）没有 protobuf runtime，这里按 wire format 手工编码；
字段编号与 .proto 一一对应。

用法：
  source /opt/ros/melodic/setup.bash
  python debug_bridge.py --port 9100

  # 本地联调（无 ROS）
  python3 debug_bridge.py --demo --port 9100
"""

from __future__ import print_function

import argparse
import collections
import gc
import json
import math
import os
import signal
import struct
import sys
import threading
import time
import zlib

from tornado import web, httpserver, ioloop, websocket

try:
    TEXT_TYPE = unicode  # noqa: F821  (Python 2)
except NameError:
    TEXT_TYPE = str

VERSION = "10"
# 单帧点云进入缓存前最多保留多少点（/global_map 有 600 万点，全量 Python tuple
# 会吃掉 1.5GB+ 内存和大量 CPU）。HMI 显示上限通常 30 万，100 万足够；
# 需要全量时用 DEBUG_BRIDGE_MAX_CLOUD_POINTS=0 关闭上限。
MAX_CLOUD_POINTS = int(os.environ.get("DEBUG_BRIDGE_MAX_CLOUD_POINTS", "1000000"))
# zlib 级别：1 比默认 6 快很多，包略大；隧道吃带宽的话可调到 3~6。
ZLIB_LEVEL = max(0, min(9, int(os.environ.get("DEBUG_BRIDGE_ZLIB_LEVEL", "1"))))
# 2026-12-02: 在途字节上限. 客户端/链路消费不过来时, 只保留每话题最新帧, 超过就丢,
# 否则发送队列无限堆积 -> 时差从 2s 线性涨到几十秒.
MAX_BUFFERED_BYTES = int(os.environ.get("DEBUG_BRIDGE_MAX_BUFFERED_BYTES", "262144"))
# 2026-12-02: 单帧尺寸上限. TCP 是顺序的, 一个几 MB 的抓帧会把后面所有流堵住,
# 超限的点云逐级降采样重编 (encode_within_budget); 仍超限的帧直接丢弃.
MAX_FRAME_BYTES = int(os.environ.get("DEBUG_BRIDGE_MAX_FRAME_BYTES", "393216"))
# 没有 HMI 客户端连接超过该时长后，释放 ROS 订阅与所有缓存（秒；<=0 关闭）
IDLE_RELEASE_S = float(os.environ.get("DEBUG_BRIDGE_IDLE_RELEASE_S", "30"))

ENV_HELLO = 1
ENV_GRID = 2
ENV_CLOUD = 3
ENV_STATUS = 4
ENV_ERROR = 5
ENV_TF = 6
ENV_SLAM = 7
ENV_LOG = 8
ENV_PATH = 9
ENV_LASER = 10
ENV_POLYGON = 11
ENV_TOPICS = 12
ENV_STAT = 13
ENV_RAW = 14
ENV_SERVICE = 15
ENV_IMAGE = 16
ENV_MAPS = 17

ACTION_SUBSCRIBE = 0
ACTION_UNSUBSCRIBE = 1
ACTION_REQUEST = 2
ACTION_SET_INITIAL_POSE = 3
ACTION_CALL_SERVICE = 4
ACTION_GET_TOPICS = 5
ACTION_RAW_SUBSCRIBE = 6
ACTION_RAW_UNSUBSCRIBE = 7
ACTION_PUBLISH_TWIST = 8
ACTION_SET_NAV_GOAL = 9   # 2026-12-02: RViz "2D Nav Goal" 远程版 (x/y/yaw 复用 7/8/9 字段)
ACTION_GET_MAPS = 10
ACTION_SET_CACHE = 11
NAV_GOAL_TOPIC = "/move_base_simple/goal"   # 与 RViz 默认一致; 导航节点 rviz_goal_topic 订阅它

COMP_NONE = 0
COMP_ZLIB = 1

# 内置流: 只有 TF / 定位状态 / 日志。其余全部按标准 ROS 话题动态订阅
# (stream 直接就是话题名，例如 "/curr_scan_point")。
STREAM_TF = "tf"
STREAM_STATUS = "status"
STREAM_LOGS = "logs"

DEFAULT_RATES = {
    STREAM_TF: 20.0,
    STREAM_STATUS: 10.0,
    STREAM_LOGS: 5.0,
}

STREAM_TOPICS = {
    STREAM_TF: ["/tf", "/tf_static"],
    STREAM_STATUS: ["/slam/info"],
    STREAM_LOGS: ["/rosout_agg"],
}

BUILTIN_STREAMS = (STREAM_TF, STREAM_STATUS, STREAM_LOGS)

# 话题类型 -> 归一化种类
KIND_CLOUD = "cloud"
KIND_GRID = "grid"
KIND_LASER = "laser"
KIND_PATH = "path"
KIND_POLYGON = "polygon"
KIND_IMAGE = "image"
KIND_RAW = "raw"

TYPE_KIND = {
    "sensor_msgs/PointCloud2": KIND_CLOUD,
    "sensor_msgs/PointCloud": KIND_CLOUD,
    "nav_msgs/OccupancyGrid": KIND_GRID,
    "sensor_msgs/LaserScan": KIND_LASER,
    "nav_msgs/Path": KIND_PATH,
    "geometry_msgs/PolygonStamped": KIND_POLYGON,
    "sensor_msgs/Image": KIND_IMAGE,
    "sensor_msgs/CompressedImage": KIND_IMAGE,
}

ALLOWED_SERVICES = set(
    [
        "/relocation",
        "/localization/relocalize",
        "/localization/set_initial_pose",
        "/slam/mode_switch",
        "/slam/dump_recorder",
        "/stop_map_operation",
        "/switch_map",
        "/localization/switch_map",
        "/update_map_operation",
        "/start_task",
        "/finish_task",
        "/nav/charge",
        "/task/list",
        "/task/start",
    ]
)

MAX_RAW_JSON = 300000


def now():
    return time.time()


def log(msg):
    sys.stderr.write("[debug_bridge] %s\n" % msg)
    sys.stderr.flush()


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def clamp_int(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# --------------------------------------------------------------------------- protobuf


def pb_varint(n):
    if n < 0:
        n += 1 << 64
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        if n:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def pb_key(field, wire):
    return pb_varint((field << 3) | wire)


def pb_uint(field, value):
    if not value:
        return b""
    return pb_key(field, 0) + pb_varint(int(value))


def pb_bool(field, value):
    if not value:
        return b""
    return pb_key(field, 0) + b"\x01"


def pb_float(field, value):
    if not value:
        return b""
    return pb_key(field, 5) + struct.pack("<f", float(value))


def pb_double(field, value):
    if not value:
        return b""
    return pb_key(field, 1) + struct.pack("<d", float(value))


def pb_bytes(field, value):
    if not value:
        return b""
    return pb_key(field, 2) + pb_varint(len(value)) + value


def pb_string(field, value):
    if not value:
        return b""
    if isinstance(value, bytes):
        data = value  # Python2 str (ROS 字符串) 已经是 UTF-8 字节
    elif isinstance(value, TEXT_TYPE):
        data = value.encode("utf-8")
    else:
        data = str(value).encode("utf-8")
    return pb_key(field, 2) + pb_varint(len(data)) + data


def pb_message(field, payload):
    if not payload:
        return b""
    return pb_key(field, 2) + pb_varint(len(payload)) + payload


def envelope(field, payload):
    return pb_message(field, payload)


def read_varint(buf, offset):
    shift = 0
    result = 0
    while True:
        b = bytearray(buf[offset:offset + 1])[0]
        offset += 1
        result |= (b & 0x7F) << shift
        if not (b & 0x80):
            return result, offset
        shift += 7


def pb_decode(buf):
    out = {}
    i = 0
    n = len(buf)
    while i < n:
        key, i = read_varint(buf, i)
        field = key >> 3
        wire = key & 7
        if wire == 0:
            val, i = read_varint(buf, i)
            out[field] = val
        elif wire == 5:
            out[field] = struct.unpack_from("<f", buf, i)[0]
            i += 4
        elif wire == 1:
            out[field] = struct.unpack_from("<d", buf, i)[0]
            i += 8
        elif wire == 2:
            length, i = read_varint(buf, i)
            out[field] = buf[i:i + length]
            i += length
        else:
            break
    return out


def header(frame, stamp):
    return pb_string(1, frame or "map") + pb_double(2, stamp or 0.0)


def pose2d(x, y, theta):
    return pb_double(1, x) + pb_double(2, y) + pb_float(3, theta)


def vector3(x, y, z):
    return pb_double(1, x) + pb_double(2, y) + pb_double(3, z)


def quaternion(x, y, z, w):
    return pb_double(1, x) + pb_double(2, y) + pb_double(3, z) + pb_double(4, w)


def encode_hello(streams):
    frame = pb_string(1, "debug_bridge") + pb_string(2, VERSION)
    for name, available, rate in streams:
        info = pb_string(1, name) + pb_bool(2, available) + pb_float(3, rate)
        frame += pb_message(3, info)
    return envelope(ENV_HELLO, frame)


def encode_status(stream, ok, message):
    frame = pb_string(1, stream) + pb_bool(2, ok) + pb_string(3, message)
    frame += pb_uint(4, int(now() * 1000))
    return envelope(ENV_STATUS, frame)


def encode_error(message):
    return envelope(ENV_ERROR, pb_string(1, message))


def encode_slam(s):
    frame = (
        pb_uint(1, s.get("slam_state", 0))
        + pb_uint(2, s.get("location_status", 0))
        + pb_float(3, s.get("matching_degree", 0.0))
        + pb_uint(4, s.get("update_request", 0))
        + pb_string(5, s.get("map_name", ""))
        + pb_double(6, s.get("map_area", 0.0))
        + pb_message(7, pose2d(s.get("x", 0.0), s.get("y", 0.0), s.get("theta", 0.0)))
        + pb_double(8, s.get("stamp", 0.0))
    )
    return envelope(ENV_SLAM, frame)


def encode_log(entry):
    frame = (
        pb_uint(1, int(entry.get("level", 0)))
        + pb_string(2, entry.get("name", ""))
        + pb_string(3, entry.get("msg", ""))
        + pb_double(4, entry.get("stamp", 0.0))
    )
    return envelope(ENV_LOG, frame)


def encode_tf(transforms, is_static):
    frame = b""
    for it in transforms:
        tr = pb_string(1, it["parent"]) + pb_string(2, it["child"])
        tr += pb_message(3, vector3(*it["t"]))
        tr += pb_message(4, quaternion(*it["q"]))
        tr += pb_double(5, it.get("stamp", 0.0))
        frame += pb_message(1, tr)
    if is_static:
        frame += pb_bool(2, True)
    return envelope(ENV_TF, frame)


def encode_path(stream, msg):
    frame = pb_message(1, header(msg.get("frame"), msg.get("stamp")))
    for p in msg.get("poses", []):
        pose = pose2d(p[0], p[1], p[2])
        item = pb_message(1, pose) + pb_double(2, p[3] if len(p) > 3 else 0.0)
        frame += pb_message(2, item)
    frame += pb_uint(3, msg.get("seq", 0))
    frame += pb_string(4, stream)
    return envelope(ENV_PATH, frame)


def encode_laser(msg, stream):
    ranges = msg["ranges"]
    try:
        raw = struct.pack("<%df" % len(ranges), *ranges)
    except Exception:
        raw = b""
    intensities = msg.get("intensities") or []
    try:
        raw_i = struct.pack("<%df" % len(intensities), *intensities) if intensities else b""
    except Exception:
        raw_i = b""
    frame = (
        pb_message(1, header(msg.get("frame"), msg.get("stamp")))
        + pb_float(2, msg.get("angle_min", 0.0))
        + pb_float(3, msg.get("angle_max", 0.0))
        + pb_float(4, msg.get("angle_increment", 0.0))
        + pb_float(5, msg.get("range_min", 0.0))
        + pb_float(6, msg.get("range_max", 0.0))
        + pb_bytes(7, raw)
        + pb_string(8, stream)
        + pb_bytes(9, raw_i)
    )
    return envelope(ENV_LASER, frame)


def encode_polygon(msg, stream):
    raw = struct.pack("<%df" % (len(msg["xy"])), *msg["xy"])
    frame = (
        pb_message(1, header(msg.get("frame"), msg.get("stamp")))
        + pb_bytes(2, raw)
        + pb_string(3, stream)
    )
    return envelope(ENV_POLYGON, frame)


def encode_image(msg, stream):
    frame = (
        pb_message(1, header(msg.get("frame"), msg.get("stamp")))
        + pb_uint(2, msg.get("w", 0))
        + pb_uint(3, msg.get("h", 0))
        + pb_string(4, msg.get("encoding", ""))
        + pb_uint(5, msg.get("step", 0))
        + pb_bytes(6, msg.get("data", b""))
        + pb_uint(7, next_seq())
        + pb_string(8, stream)
    )
    return envelope(ENV_IMAGE, frame)


def encode_topics(topics):
    frame = b""
    for name, typ in topics:
        info = pb_string(1, name) + pb_string(2, typ)
        frame += pb_message(1, info)
    return envelope(ENV_TOPICS, frame)


def encode_stat(topic, count, age_ms, size, total_bytes=0, rate_hz=0.0,
                dropped=0, encode_ms=0.0, queued_bytes=0, total_dropped=0):
    frame = (
        pb_string(1, topic)
        + pb_uint(2, count)
        + pb_uint(3, age_ms)
        + pb_uint(4, size)
        + pb_uint(5, total_bytes)
        + pb_float(6, rate_hz)
        + pb_uint(7, dropped)
        + pb_float(8, encode_ms)
        + pb_uint(9, queued_bytes)
        + pb_uint(10, total_dropped)
    )
    return envelope(ENV_STAT, frame)


def encode_maps(maps, current_map, error=""):
    frame = b""
    for m in maps:
        item = (
            pb_uint(1, m.get("id", 0))
            + pb_string(2, m.get("name", ""))
            + pb_string(3, m.get("uuid", ""))
            + pb_double(4, m.get("origin_x", 0.0))
            + pb_double(5, m.get("origin_y", 0.0))
            + pb_float(6, m.get("resolution", 0.05))
            + pb_string(7, m.get("map_yaml", ""))
            + pb_bool(8, m.get("current", False))
        )
        frame += pb_message(1, item)
    frame += pb_string(2, current_map or "")
    frame += pb_string(3, error or "")
    return envelope(ENV_MAPS, frame)


def encode_raw(topic, typ, text, stamp):
    frame = pb_string(1, topic) + pb_string(2, typ) + pb_string(3, text) + pb_double(4, stamp)
    return envelope(ENV_RAW, frame)


def encode_service(request_id, service, ok, text):
    frame = pb_string(1, request_id) + pb_string(2, service) + pb_bool(3, ok) + pb_string(4, text)
    return envelope(ENV_SERVICE, frame)


def robot_pose_map():
    """当前机器人位置 (map 帧 x,y): 优先 map->base_link TF, 回退 /slam/info robot_pose."""
    try:
        rb = _chain_to_map("base_link")
    except Exception:
        rb = None
    if rb is not None:
        t = rb[1]
        return (float(t[0]), float(t[1]))
    s = CACHE.slam
    if s and s.get("x") is not None and s.get("y") is not None:
        try:
            return (float(s["x"]), float(s["y"]))
        except Exception:
            pass
    return None


def crop_cloud_points(points, cx, cy, radius):
    """只保留 map 帧 XY 平面内到 (cx, cy) 距离 <= radius 的点."""
    if points is None or radius <= 0:
        return points
    r2 = float(radius) * float(radius)
    if _np is not None and isinstance(points, _np.ndarray):
        if len(points) == 0:
            return points
        dx = points[:, 0] - float(cx)
        dy = points[:, 1] - float(cy)
        return points[(dx * dx + dy * dy) <= r2]
    return [
        p for p in points
        if (float(p[0]) - float(cx)) ** 2 + (float(p[1]) - float(cy)) ** 2 <= r2
    ]


def ensure_pose_streams():
    """开启半径裁剪时确保桥端也订阅了位姿来源, 不依赖 HMI 是否恰好打开 TF/定位插件."""
    src = globals().get("SOURCE")
    if src is None or not hasattr(src, "ensure_stream"):
        return
    for stream in (STREAM_TF, STREAM_STATUS):
        try:
            src.ensure_stream(stream)
        except Exception as e:
            log("ensure pose stream %s: %s" % (stream, e))


def prepare_cloud_range(data, range_radius, wait=False):
    """解析并校验机器人半径裁剪; 返回 (实际半径, 中心, 警告文本)."""
    try:
        rr = float(range_radius or 0.0)
    except Exception:
        rr = 0.0
    if rr <= 0 or not data or data.get("kind") != KIND_CLOUD:
        return 0.0, None, ""
    frame = data.get("frame") or "map"
    if frame not in ("map", "world"):
        return 0.0, None, "range ignored: frame %s is not map" % frame
    center = robot_pose_map()
    if center is None:
        ensure_pose_streams()
        center = robot_pose_map()
        if center is None and wait:
            deadline = now() + 1.0
            while center is None and now() < deadline:
                time.sleep(0.05)
                center = robot_pose_map()
    if center is None:
        return 0.0, None, "robot pose unavailable: range ignored"
    return max(0.01, min(500.0, rr)), center, ""


def encode_cloud(stream, c, voxel, max_points, range_radius=0.0, center=None):
    src = c.get("points")
    source_count = len(src) if src is not None else 0
    used_range = 0.0
    cx = 0.0
    cy = 0.0
    if range_radius and range_radius > 0 and center is not None:
        cx = float(center[0])
        cy = float(center[1])
        src = crop_cloud_points(src, cx, cy, range_radius)
        used_range = float(range_radius)
    pts = voxelize(src, voxel, max_points)
    count = len(pts)
    iw = None
    origin = [0.0, 0.0, 0.0]
    if _np is not None and isinstance(pts, _np.ndarray):
        if count > 0:
            mn = _np.min(pts[:, :3], axis=0)
            mx = _np.max(pts[:, :3], axis=0)
            origin = [float((mn[i] + mx[i]) * 0.5) for i in range(3)]
        xyz = _np.asarray(pts[:, :3], dtype=_np.float64) - _np.asarray(origin)
        xyz_cm = _np.clip(_np.round(xyz * 100.0), -32768, 32767).astype("<i2")
        body = zlib.compress(xyz_cm.tobytes(), ZLIB_LEVEL)
        if c.get("has_intensity"):
            if pts.shape[1] > 3:
                iv = _np.asarray(pts[:, 3], dtype=_np.float64)
                iv = _np.where(_np.isfinite(iv), iv, 0.0)
            else:
                iv = _np.zeros(count, dtype=_np.float64)
            iv = _np.clip(_np.round(iv), 0, 255).astype("u1")
            iw = zlib.compress(iv.tobytes(), ZLIB_LEVEL)
    else:
        if count > 0:
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            zs = [p[2] for p in pts]
            origin = [(min(xs) + max(xs)) * 0.5, (min(ys) + max(ys)) * 0.5,
                      (min(zs) + max(zs)) * 0.5]
        raw = bytearray(count * 6)
        off = 0
        for p in pts:
            struct.pack_into(
                "<hhh",
                raw,
                off,
                clamp_int(int(round((p[0] - origin[0]) * 100.0)), -32768, 32767),
                clamp_int(int(round((p[1] - origin[1]) * 100.0)), -32768, 32767),
                clamp_int(int(round((p[2] - origin[2]) * 100.0)), -32768, 32767),
            )
            off += 6
        body = zlib.compress(bytes(raw), ZLIB_LEVEL)
        if c.get("has_intensity"):
            iwr = bytearray(count)
            for i, p in enumerate(pts):
                v = float(p[3]) if len(p) > 3 else 0.0
                iwr[i] = 0 if v < 0.0 else (255 if v > 255.0 else int(round(v)))
            iw = zlib.compress(bytes(iwr), ZLIB_LEVEL)
    frame = (
        pb_message(1, header(c.get("frame"), c.get("stamp")))
        + pb_uint(2, count)
        + pb_float(3, voxel or 0.0)
        + pb_uint(4, COMP_ZLIB)
        + pb_bytes(5, body)
        + pb_uint(6, next_seq())
        + pb_string(7, stream)
        + pb_double(11, origin[0])
        + pb_double(12, origin[1])
        + pb_double(13, origin[2])
        + pb_uint(14, int(max_points or 0))
        + pb_uint(15, int(source_count))
        + pb_float(16, used_range)
        + pb_double(17, cx)
        + pb_double(18, cy)
    )
    if iw is not None:
        frame += pb_bytes(10, iw)
    return envelope(ENV_CLOUD, frame)


def encode_grid(g, stream):
    raw = g["data"]
    if hasattr(raw, "tobytes"):
        raw = raw.tobytes()
    elif hasattr(raw, "tostring"):
        raw = raw.tostring()
    elif not isinstance(raw, (bytes, bytearray)):
        raw = bytes(bytearray(raw))
    body = zlib.compress(raw, ZLIB_LEVEL)
    frame = (
        pb_message(1, header(g.get("frame"), g.get("stamp")))
        + pb_uint(2, g["w"])
        + pb_uint(3, g["h"])
        + pb_float(4, g["res"])
        + pb_message(5, pose2d(g["ox"], g["oy"], g.get("oth") or 0.0))
        + pb_uint(6, COMP_ZLIB)
        + pb_bytes(7, body)
        + pb_uint(8, next_seq())
        + pb_string(9, stream)
    )
    return envelope(ENV_GRID, frame)


SEQ_LOCK = threading.Lock()
SEQ = [0]


def next_seq():
    with SEQ_LOCK:
        SEQ[0] += 1
        return SEQ[0]


def voxelize(points, voxel, max_points):
    if not voxel or voxel <= 0:
        return points[: max_points or len(points)]
    if _np is not None and isinstance(points, _np.ndarray):
        try:
            inv = 1.0 / voxel
            keys = _np.floor(points[:, :3] * inv).astype(_np.int64)
            # 1D 打包 key 比 unique(axis=0) 快很多（百万点在 ARM 上也能秒级完成）。
            # 20 bit/轴 -> 每轴可覆盖 1,048,575 个体素；超出时回退结构化 unique。
            mn = keys.min(axis=0)
            shifted = keys - mn
            max_v = int(shifted.max()) if shifted.size else 0
            if max_v < (1 << 20):
                flat = (shifted[:, 0] << 40) | (shifted[:, 1] << 20) | shifted[:, 2]
                _, idx = _np.unique(flat, return_index=True)
            else:
                _, idx = _np.unique(keys, axis=0, return_index=True)
            idx.sort()              # 保持原始点序，取每个体素第一次出现的点
            out = points[idx]
            if max_points and out.shape[0] > max_points:
                stride = int(math.ceil(float(out.shape[0]) / max_points))
                out = out[::stride][:max_points]
            return out
        except Exception:
            points = points.tolist()
    seen = set()
    out = []
    inv = 1.0 / voxel
    for p in points:
        key = (int(p[0] * inv), int(p[1] * inv), int(p[2] * inv))
        if key in seen:
            continue
        seen.add(key)
        out.append(p)
    if max_points and len(out) > max_points:
        stride = int(math.ceil(float(len(out)) / max_points))
        out = out[::stride][:max_points]
    return out


# --------------------------------------------------------------------------- cache


class Cache(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.tf_dynamic = {}
        self.tf_static = {}
        self.slam = None
        self.logs = collections.deque(maxlen=500)
        self.log_seq = 0
        self.laser = None
        self.paths = {"global_path": None, "local_path": None}
        self.footprint = None
        self.stats = {}  # topic -> {count, last, size}
        self.started = now()

    def touch(self, topic, size=0):
        with self.lock:
            st = self.stats.get(topic)
            if st is None:
                st = {"count": 0, "last": 0.0, "size": 0}
                self.stats[topic] = st
            st["count"] += 1
            st["last"] = now()
            st["size"] = size

    def stat(self, topic):
        with self.lock:
            st = self.stats.get(topic)
            if not st:
                return None
            return (st["count"], now() - st["last"], st["size"])

    def add_log(self, level, name, msg, stamp):
        with self.lock:
            self.log_seq += 1
            self.logs.append(
                {"seq": self.log_seq, "level": level, "name": name, "msg": msg, "stamp": stamp}
            )

    def logs_since(self, seq, limit=20):
        with self.lock:
            out = [e for e in self.logs if e["seq"] > seq]
        return out[:limit]

    def max_log_seq(self):
        with self.lock:
            return self.log_seq

    def set_tf(self, is_static, transforms):
        with self.lock:
            target = self.tf_static if is_static else self.tf_dynamic
            for it in transforms:
                target[it["child"]] = it

    def tf_snapshot(self, is_static):
        with self.lock:
            src = self.tf_static if is_static else self.tf_dynamic
            return list(src.values())

    def clear(self):
        """空闲释放：清空 TF/SLAM/日志/统计等内存缓存。"""
        with self.lock:
            self.tf_dynamic.clear()
            self.tf_static.clear()
            self.slam = None
            self.logs.clear()
            self.log_seq = 0
            self.laser = None
            self.paths = {"global_path": None, "local_path": None}
            self.footprint = None
            self.stats.clear()


CACHE = Cache()
STORE_LOCK = threading.Lock()
CLOUDS = {}
GRID = {"data": None}
# 通用话题缓存: topic -> {"kind":..., "stamp":..., "recv":..., ...}
TOPIC_DATA = {}
# 用户显式开启“保留最后一次消息”的话题；无客户端时也不丢弃 TOPIC_DATA
KEEP_CACHE_LOCK = threading.Lock()
KEEP_CACHE = set()
# 多客户端共享的编码缓存: (stream, recv, voxel, max) -> (frame, used_voxel, ts)
ENCODE_CACHE_LOCK = threading.Lock()
ENCODE_CACHE = {}
# 最后一个客户端断开的时间；0 表示当前有客户端或已经释放过
IDLE_SINCE = 0.0


def set_cache_pin(topic, enabled):
    with KEEP_CACHE_LOCK:
        if enabled:
            KEEP_CACHE.add(topic)
        else:
            KEEP_CACHE.discard(topic)


def is_cache_pinned(topic):
    with KEEP_CACHE_LOCK:
        return topic in KEEP_CACHE


def set_topic_data(topic, data):
    data = dict(data)
    data["recv"] = now()
    with STORE_LOCK:
        TOPIC_DATA[topic] = data
    CACHE.touch(topic)


def get_topic_data(topic):
    with STORE_LOCK:
        return TOPIC_DATA.get(topic)


def set_cloud(topic, points, frame, stamp, has_intensity=False):
    with STORE_LOCK:
        CLOUDS[topic] = {"points": points, "frame": frame, "stamp": stamp,
                         "recv": now(), "has_intensity": has_intensity}
    CACHE.touch(topic, len(points) * 7)


def get_cloud(topic):
    with STORE_LOCK:
        return CLOUDS.get(topic)


def set_grid(g):
    with STORE_LOCK:
        g = dict(g)
        g["recv"] = now()
        GRID["data"] = g
    CACHE.touch("/map", g["w"] * g["h"])


def get_grid():
    with STORE_LOCK:
        return GRID["data"]


def clear_all_caches():
    """释放桥端缓存，避免长时间运行后大点云/历史数据占用内存。"""
    CACHE.clear()
    with STORE_LOCK:
        TOPIC_DATA.clear()
        CLOUDS.clear()
        GRID["data"] = None
    with ENCODE_CACHE_LOCK:
        ENCODE_CACHE.clear()
    with KEEP_CACHE_LOCK:
        KEEP_CACHE.clear()


def release_all_resources(duration=0.0):
    """无客户端空闲超时：取消所有 ROS 订阅并清空缓存。"""
    released = 0
    src = globals().get("SOURCE")
    if src is not None and hasattr(src, "release_all"):
        try:
            released = src.release_all() or 0
        except Exception as e:
            log("idle release subscriptions: %s" % e)
    clear_all_caches()
    gc.collect()
    log("idle %.1fs: released %d subscriptions and all caches" % (duration, released))


def maybe_release_idle(t0=None):
    """在 publisher_loop 中调用；无客户端超过 IDLE_RELEASE_S 后释放资源。"""
    global IDLE_SINCE
    t = now() if t0 is None else t0
    with CLIENTS_LOCK:
        if CLIENTS:
            IDLE_SINCE = 0.0
            return False
        if IDLE_RELEASE_S <= 0 or IDLE_SINCE <= 0:
            return False
        if t - IDLE_SINCE < IDLE_RELEASE_S:
            return False
        duration = t - IDLE_SINCE
        IDLE_SINCE = 0.0
        release_all_resources(duration)
        return True


# --------------------------------------------------------------------------- ROS


class OneShot(object):
    def __init__(self, topic, msg_cls):
        self.event = threading.Event()
        self.msg = None
        self.sub = None
        import rospy

        self.sub = rospy.Subscriber(topic, msg_cls, self._cb, queue_size=1,
                                    buff_size=2 ** 27)  # 128MB: overlay_map 可达 ~30MB

    def _cb(self, msg):
        if self.event.is_set():
            return
        self.msg = msg
        self.event.set()
        try:
            self.sub.unregister()
        except Exception:
            pass

    def wait(self, timeout):
        if self.event.wait(timeout):
            return self.msg
        try:
            if self.sub is not None:
                self.sub.unregister()
        except Exception:
            pass
        return None


_NP_FMT = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def _np_dtype_str(code, big):
    s = _NP_FMT.get(code)
    if s is None:
        return None
    if s in ("i1", "u1"):
        return s
    return (">" if big else "<") + s


def pc2_points_np(msg, max_points=0):
    """PointCloud2 -> numpy (N,3) 或 (N,4=[x,y,z,intensity])，避免百万级 Python tuple。"""
    fields = dict((f.name, f) for f in msg.fields)
    empty = _np.zeros((0, 3), dtype=_np.float64)
    if not all(k in fields for k in ("x", "y", "z")):
        return empty, False
    specs = []
    for name in ("x", "y", "z"):
        f = fields[name]
        if f.count != 1:
            return empty, False
        s = _np_dtype_str(f.datatype, msg.is_bigendian)
        if s is None:
            return empty, False
        specs.append((name, s, f.offset))
    fi = fields.get("intensity") or fields.get("i")
    i_name = None
    if fi is not None and fi.count == 1:
        s = _np_dtype_str(fi.datatype, msg.is_bigendian)
        if s is not None:
            i_name = fi.name
            specs.append((i_name, s, fi.offset))
    step = int(msg.point_step)
    if step <= 0:
        return empty, i_name is not None
    dt = _np.dtype(
        {
            "names": [s[0] for s in specs],
            "formats": [s[1] for s in specs],
            "offsets": [s[2] for s in specs],
            "itemsize": step,
        }
    )
    n = int(msg.width) * int(msg.height)
    n = min(n, len(msg.data) // step)
    if n <= 0:
        return empty, i_name is not None
    arr = _np.frombuffer(msg.data, dtype=dt, count=n)
    if max_points and n > max_points:
        stride = int(math.ceil(float(n) / max_points))
        arr = arr[::stride]
    x = arr["x"].astype(_np.float64)
    y = arr["y"].astype(_np.float64)
    z = arr["z"].astype(_np.float64)
    mask = _np.isfinite(x) & _np.isfinite(y) & _np.isfinite(z)
    xyz = _np.column_stack((x[mask], y[mask], z[mask]))
    if i_name is not None:
        iv = arr[i_name].astype(_np.float64)
        iv = _np.where(_np.isfinite(iv), iv, 0.0)
        return _np.column_stack((xyz, iv[mask])), True
    return xyz, False


def pc2_points(msg, max_points=0):
    if _np is not None:
        try:
            return pc2_points_np(msg, max_points)
        except Exception:
            pass
    fields = dict((f.name, f) for f in msg.fields)
    if not all(k in fields for k in ("x", "y", "z")):
        return [], False
    step = msg.point_step
    data = msg.data
    fmt = {1: "b", 2: "B", 3: "h", 4: "H", 5: "i", 6: "I", 7: "f", 8: "d"}
    fx, fy, fz = fields["x"], fields["y"], fields["z"]
    if fx.datatype not in fmt or fy.datatype not in fmt or fz.datatype not in fmt:
        return [], False
    cx = "<" + fmt[fx.datatype]
    cy = "<" + fmt[fy.datatype]
    cz = "<" + fmt[fz.datatype]
    ox, oy, oz = fx.offset, fy.offset, fz.offset
    # 强度/标量: 有 intensity 字段就按 uint8 带上 (雷达强度、overlay 的持久度 w).
    fi = fields.get("intensity") or fields.get("i")
    ci = None
    oi = 0
    if fi is not None and fi.datatype in fmt:
        ci = "<" + fmt[fi.datatype]
        oi = fi.offset
    n = msg.width * msg.height
    stride = int(math.ceil(float(n) / max_points)) if max_points and n > max_points else 1
    out = []
    try:
        for i in range(0, n, stride):
            base = i * step
            x = struct.unpack_from(cx, data, base + ox)[0]
            y = struct.unpack_from(cy, data, base + oy)[0]
            z = struct.unpack_from(cz, data, base + oz)[0]
            if math.isnan(x) or math.isnan(y) or math.isnan(z):
                continue
            if math.isinf(x) or math.isinf(y) or math.isinf(z):
                continue
            if ci is None:
                out.append((x, y, z))
            else:
                iv = struct.unpack_from(ci, data, base + oi)[0]
                if math.isnan(iv) or math.isinf(iv):
                    iv = 0.0
                out.append((x, y, z, iv))
    except struct.error:
        pass
    return out, (ci is not None)


def pc_points(msg, max_points=0):
    pts = msg.points
    if _np is not None:
        try:
            n = len(pts)
            if not n:
                return _np.zeros((0, 3), dtype=_np.float64)
            stride = int(math.ceil(float(n) / max_points)) if max_points and n > max_points else 1
            arr = _np.asarray([[p.x, p.y, p.z] for p in pts[::stride]], dtype=_np.float64)
            return arr[_np.isfinite(arr).all(axis=1)]
        except Exception:
            pass
    stride = int(math.ceil(float(len(pts)) / max_points)) if max_points and len(pts) > max_points else 1
    out = []
    for i in range(0, len(pts), stride):
        p = pts[i]
        if math.isnan(p.x) or math.isnan(p.y) or math.isnan(p.z):
            continue
        out.append((p.x, p.y, p.z))
    return out


def grid_dict(msg):
    w = int(msg.info.width)
    h = int(msg.info.height)
    try:
        from array import array

        data = array("b", msg.data)
    except Exception:
        data = bytearray(bytearray((v & 0xFF) for v in msg.data))
    o = msg.info.origin
    return {
        "kind": KIND_GRID,
        "data": data,
        "w": w,
        "h": h,
        "res": float(msg.info.resolution),
        "ox": float(o.position.x),
        "oy": float(o.position.y),
        "oth": yaw_from_quat(o.orientation),
        "frame": msg.header.frame_id or "map",
        "stamp": msg.header.stamp.to_sec(),
    }


def laser_dict(msg):
    intensities = getattr(msg, "intensities", None)
    return {
        "kind": KIND_LASER,
        "frame": msg.header.frame_id,
        "stamp": msg.header.stamp.to_sec(),
        "angle_min": msg.angle_min,
        "angle_max": msg.angle_max,
        "angle_increment": msg.angle_increment,
        "range_min": msg.range_min,
        "range_max": msg.range_max,
        "ranges": list(msg.ranges),
        "intensities": list(intensities) if intensities else [],
    }


def path_dict(msg):
    poses = []
    for ps in msg.poses:
        p = ps.pose.position
        q = ps.pose.orientation
        poses.append((p.x, p.y, yaw_from_quat(q), p.z))
    return {
        "kind": KIND_PATH,
        "frame": msg.header.frame_id,
        "stamp": msg.header.stamp.to_sec(),
        "seq": msg.header.seq,
        "poses": poses,
    }


def polygon_dict(msg):
    xy = []
    for p in msg.polygon.points:
        xy.extend([p.x, p.y])
    return {
        "kind": KIND_POLYGON,
        "frame": msg.header.frame_id,
        "stamp": msg.header.stamp.to_sec(),
        "xy": xy,
    }


def image_dict(msg):
    frame = msg.header.frame_id
    stamp = msg.header.stamp.to_sec()
    if hasattr(msg, "format"):
        fmt = (msg.format or "").lower()
        encoding = "jpeg" if ("jpeg" in fmt or "jpg" in fmt) else ("png" if "png" in fmt else fmt)
        return {
            "kind": KIND_IMAGE,
            "frame": frame,
            "stamp": stamp,
            "w": 0,
            "h": 0,
            "encoding": encoding,
            "step": 0,
            "data": msg.data,
        }

    w = int(msg.width)
    h = int(msg.height)
    enc = (msg.encoding or "").lower()
    try:
        import numpy as np
        import cv2

        buf = np.frombuffer(msg.data, dtype=np.uint8)
        img = None
        if enc in ("bgr8", "rgb8"):
            img = buf.reshape(h, msg.step)[:, : w * 3].reshape(h, w, 3)
            if enc == "rgb8":
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif enc in ("mono8", "8uc1"):
            img = buf.reshape(h, msg.step)[:, :w]
        elif enc in ("mono16", "16uc1"):
            arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(h, msg.step // 2)[:, :w]
            img = cv2.normalize(arr, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        elif enc in ("32fc1", "32fc1"):
            arr = np.frombuffer(msg.data, dtype=np.float32).reshape(h, msg.step // 4)[:, :w]
            img = cv2.normalize(arr, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        if img is not None:
            ok, jpg = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                return {
                    "kind": KIND_IMAGE,
                    "frame": frame,
                    "stamp": stamp,
                    "w": w,
                    "h": h,
                    "encoding": "jpeg",
                    "step": 0,
                    "data": jpg.tobytes(),
                }
    except Exception as e:
        log("image encode %s: %s" % (enc, e))
    return {
        "kind": KIND_IMAGE,
        "frame": frame,
        "stamp": stamp,
        "w": w,
        "h": h,
        "encoding": enc,
        "step": msg.step,
        "data": msg.data,
    }


def raw_dict(topic, typ, msg):
    from rosbridge_library.internal.message_conversion import extract_values

    text = json.dumps(extract_values(msg))
    if len(text) > MAX_RAW_JSON:
        text = text[:MAX_RAW_JSON] + "...(truncated)"
    stamp = 0.0
    try:
        stamp = msg.header.stamp.to_sec()
    except Exception:
        stamp = now()
    return {"kind": KIND_RAW, "type": typ, "json": text, "stamp": stamp}


# --------------------------------------------------------------------------- 点云观感修正
# 万集驱动把点云去旋转成"重力对齐"系, 但 frame_id 仍是 vanjee_lidar, TF 树里没有
# 这个 frame; 前端查不到 TF 时会把点云放在地图原点且不旋转 -> 画面上和地图差一个
# 大角度(约等于机器人 yaw). 这里统一转到 map 系: 平移用 lidar 的位置, 旋转用
# base_link 的姿态(重力对齐), 这样任何前端拿到的都是地图系点云.
try:
    import numpy as _np
except Exception:
    _np = None


def _quat_mat(q):
    x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]


def _mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mv(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def _chain_to_map(leaf):
    """leaf -> map 的 (R, t); 查不到返回 None."""
    edges = {}
    with CACHE.lock:
        for src in (CACHE.tf_static, CACHE.tf_dynamic):
            for e in src.values():
                edges[e["child"]] = e
    R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    t = [0.0, 0.0, 0.0]
    cur = leaf
    for _ in range(8):
        if cur in ("map", "world"):
            return R, t
        e = edges.get(cur)
        if not e:
            return None
        Re = _quat_mat(e.get("q") or [0.0, 0.0, 0.0, 1.0])
        te = e.get("t") or [0.0, 0.0, 0.0]
        R = _mm(Re, R)                              # T = T_edge * T (子 -> 父)
        t = [a + b for a, b in zip(_mv(Re, t), te)]
        cur = e.get("parent") or ""
    return None


_CM_LAST = {}


def _cm_log(tag, msg):
    t = now()
    if t - _CM_LAST.get(tag, 0.0) < 2.0:
        return
    _CM_LAST[tag] = t
    log(msg)


def cloud_to_map(points, frame):
    """把"重力对齐但 frame 不在 TF 里"的点云转到 map 系."""
    if points is None or len(points) == 0 or not frame or frame in ("map", "world"):
        return points, frame
    if frame not in ("vanjee_lidar", "lidar"):
        return points, frame
    rt = _chain_to_map("lidar")
    rb = _chain_to_map("base_link")
    if not rt or not rb:
        _cm_log(frame, "cloud_to_map %s: TF not ready (lidar=%s base=%s)" % (
            frame, rt is not None, rb is not None))
        return points, frame
    R, t = rb[0], rt[1]   # 姿态跟随 base_link(水平), 位置用雷达
    _cm_log(frame, "cloud_to_map %s -> map pts=%d t=(%.2f,%.2f,%.2f)" % (
        frame, len(points), t[0], t[1], t[2]))
    if _np is not None:
        arr = _np.asarray(points, dtype=_np.float64)
        xyz = arr[:, :3].dot(_np.asarray(R).T) + _np.asarray(t)
        if arr.shape[1] > 3:
            xyz = _np.hstack([xyz, arr[:, 3:4]])   # 强度列原样保留
        return xyz, "map"
    out = []
    for p in points:
        q = (
            R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2] + t[0],
            R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2] + t[1],
            R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2] + t[2],
        )
        out.append(q + (p[3],) if len(p) > 3 else q)
    return out, "map"


def normalize_topic(topic, typ, msg):
    kind = TYPE_KIND.get(typ)
    if kind == KIND_CLOUD:
        if typ == "sensor_msgs/PointCloud2":
            pts, has_i = pc2_points(msg, MAX_CLOUD_POINTS)
        else:
            pts = pc_points(msg, MAX_CLOUD_POINTS)
            has_i = False
        frame = msg.header.frame_id or "map"
        pts, frame = cloud_to_map(pts, frame)
        return {
            "kind": KIND_CLOUD,
            "points": pts,
            "frame": frame,
            "stamp": msg.header.stamp.to_sec(),
            "has_intensity": has_i,
        }
    if kind == KIND_GRID:
        return grid_dict(msg)
    if kind == KIND_LASER:
        return laser_dict(msg)
    if kind == KIND_PATH:
        return path_dict(msg)
    if kind == KIND_POLYGON:
        return polygon_dict(msg)
    if kind == KIND_IMAGE:
        return image_dict(msg)
    return raw_dict(topic, typ, msg)


class RosSource(object):
    def __init__(self):
        import rospy

        self.rospy = rospy
        self.subs = {}
        self.sub_specs = {}
        self.lock = threading.Lock()
        self.grid_lock = threading.Lock()
        self.topic_types = {}
        self.types_at = 0.0
        self.twist_pub = None

    def set_twist(self, linear, angular):
        import rospy
        from geometry_msgs.msg import Twist

        with self.lock:
            if self.twist_pub is None:
                self.twist_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
                time.sleep(0.15)
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.twist_pub.publish(msg)
        CACHE.touch("/cmd_vel", 32)
        return True

    # --- subscriptions -----------------------------------------------------

    def start(self):
        t = threading.Thread(target=self._watchdog)
        t.daemon = True
        t.start()

    def _sub(self, topic, cls, cb, buff_size=2 ** 27):
        with self.lock:
            if topic in self.subs:
                return
            self.subs[topic] = self.rospy.Subscriber(topic, cls, cb, queue_size=1, buff_size=buff_size)
            self.sub_specs[topic] = (cls, cb, buff_size)

    def _resubscribe(self, topic):
        """rospy 的 TCPROS 线程在节点重启时偶尔会异常退出，订阅从此收不到数据。
        重新创建一个 Subscriber（同 topic/类型/回调）即可恢复。"""
        with self.lock:
            sub = self.subs.pop(topic, None)
            spec = self.sub_specs.get(topic)
        if sub is not None:
            try:
                sub.unregister()
            except Exception:
                pass
        if not spec:
            return
        cls, cb, buff_size = spec
        with self.lock:
            self.subs[topic] = self.rospy.Subscriber(topic, cls, cb, queue_size=1, buff_size=buff_size)
        # 重置计时，避免新连接还在握手时下一轮 watchdog 又把它拆掉
        CACHE.touch(topic, 0)
        log("watchdog: resubscribed %s" % topic)

    def _watchdog(self):
        # 只盯持续高频的内置话题：/slam/info 10Hz、/tf 50Hz+。
        # /tf_static 是 latched、/rosout_agg 可能长时间安静，不能按“无数据”重建。
        limits = {"/slam/info": 4.0, "/tf": 4.0}
        while not STOP.is_set():
            STOP.wait(2.0)
            if STOP.is_set():
                break
            try:
                for topic, limit in limits.items():
                    with self.lock:
                        has_sub = topic in self.subs
                    if not has_sub:
                        continue
                    stat = CACHE.stat(topic)
                    if not stat or stat[1] <= limit:
                        continue
                    self._resubscribe(topic)
            except Exception as e:
                log("watchdog: %s" % e)

    def release_all(self):
        """空闲释放：取消当前所有 ROS 订阅（含内置 tf/status/logs 与 REQUEST 话题）。"""
        with self.lock:
            subs = list(self.subs.values())
            self.subs.clear()
            self.sub_specs.clear()
            self.topic_types = {}
            self.types_at = 0.0
            pub = self.twist_pub
            self.twist_pub = None
        for sub in subs:
            try:
                sub.unregister()
            except Exception:
                pass
        if pub is not None:
            try:
                pub.unregister()
            except Exception:
                pass
        return len(subs)

    def release_topic(self, topic):
        """没有客户端再需要这个普通话题时，取消 ROS 订阅并丢掉缓存。
        否则点过一次 /global_map 就会永久占着 600 万点缓存 + 持续归一化。"""
        if topic in BUILTIN_STREAMS or topic in ("/tf", "/tf_static", "/slam/info", "/rosout_agg"):
            return
        with CLIENTS_LOCK:
            clients = list(CLIENTS)
        for c in clients:
            if topic in c.subs or topic in c.raw_subs:
                return
        with self.lock:
            sub = self.subs.pop(topic, None)
            self.sub_specs.pop(topic, None)
        if sub is not None:
            try:
                sub.unregister()
            except Exception:
                pass
        if not is_cache_pinned(topic):
            with STORE_LOCK:
                TOPIC_DATA.pop(topic, None)
            log("released %s (no clients)" % topic)
        else:
            log("released %s (no clients, cache kept)" % topic)

    def ensure_stream(self, stream):
        from sensor_msgs.msg import PointCloud2, LaserScan
        from nav_msgs.msg import Path
        from geometry_msgs.msg import PolygonStamped

        if stream == STREAM_TF:
            from tf2_msgs.msg import TFMessage

            self._sub("/tf", TFMessage, lambda m: self._on_tf(m, False), 2 ** 20)
            self._sub("/tf_static", TFMessage, lambda m: self._on_tf(m, True), 2 ** 20)
        elif stream == STREAM_STATUS:
            from xzrobot_ros_dependency.msg import SlamInfo

            self._sub("/slam/info", SlamInfo, self._on_slam)
        elif stream == STREAM_LOGS:
            from rosgraph_msgs.msg import Log

            self._sub("/rosout_agg", Log, self._on_log)
        elif stream.startswith("/"):
            self.ensure_topic(stream)

    def ensure_topic(self, topic):
        """按真实消息类型动态订阅任意话题，缓存归一化后的数据。"""
        with self.lock:
            if topic in self.subs:
                return
        typ = self.type_of(topic)
        if not typ:
            raise RuntimeError("topic not found: %s" % topic)
        from roslib.message import get_message_class

        cls = get_message_class(typ)
        if cls is None:
            raise RuntimeError("cannot load message class for %s" % typ)
        with self.lock:
            if topic in self.subs:
                return
            self.subs[topic] = self.rospy.Subscriber(
                topic,
                cls,
                lambda m: self._on_topic(topic, typ, m),
                queue_size=1,
                buff_size=2 ** 27,
            )
            self.sub_specs[topic] = (cls, lambda m: self._on_topic(topic, typ, m), 2 ** 24)

    def topic_data(self, topic):
        return get_topic_data(topic)

    def request_topic(self, topic, timeout):
        """等一帧（latched 话题会立刻返回），归一化后写入缓存。"""
        self.ensure_topic(topic)
        typ = self.type_of(topic)
        from roslib.message import get_message_class

        cls = get_message_class(typ)
        msg = OneShot(topic, cls).wait(timeout)
        if msg is None:
            return get_topic_data(topic)
        data = normalize_topic(topic, typ, msg)
        set_topic_data(topic, data)
        return get_topic_data(topic)

    # --- callbacks ---------------------------------------------------------

    def _on_tf(self, msg, is_static):
        items = []
        for tr in msg.transforms:
            items.append(
                {
                    "parent": tr.header.frame_id,
                    "child": tr.child_frame_id,
                    "t": (
                        tr.transform.translation.x,
                        tr.transform.translation.y,
                        tr.transform.translation.z,
                    ),
                    "q": (
                        tr.transform.rotation.x,
                        tr.transform.rotation.y,
                        tr.transform.rotation.z,
                        tr.transform.rotation.w,
                    ),
                    "stamp": tr.header.stamp.to_sec(),
                }
            )
        CACHE.set_tf(is_static, items)
        CACHE.touch("/tf_static" if is_static else "/tf", 64 * len(items))

    def _on_slam(self, msg):
        CACHE.slam = {
            "slam_state": msg.slam_state,
            "location_status": msg.location_status,
            "matching_degree": msg.matching_degree,
            "update_request": msg.update_request,
            "map_name": msg.map_name,
            "map_area": msg.map_area,
            "x": msg.robot_pose.x,
            "y": msg.robot_pose.y,
            "theta": msg.robot_pose.theta,
            "stamp": msg.header.stamp.to_sec() if hasattr(msg, "header") else now(),
        }
        if not CACHE.slam["stamp"]:
            CACHE.slam["stamp"] = now()
        CACHE.touch("/slam/info", 64)

    def _on_topic(self, topic, typ, msg):
        try:
            data = normalize_topic(topic, typ, msg)
            set_topic_data(topic, data)
        except Exception as e:
            log("normalize %s (%s): %s" % (topic, typ, e))

    def _on_log(self, msg):
        CACHE.add_log(msg.level, msg.name, msg.msg, msg.header.stamp.to_sec() or now())
        CACHE.touch("/rosout_agg", len(msg.msg))

    # --- one-shot ----------------------------------------------------------

    def grid(self, refresh=False, timeout=8.0):
        return self.request_topic("/map", timeout)

    # --- commands ----------------------------------------------------------

    def set_initial_pose(self, x, y, yaw):
        import rospy
        from geometry_msgs.msg import PoseWithCovarianceStamped

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        pub = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1)
        time.sleep(0.2)
        pub.publish(msg)
        CACHE.touch("/initialpose", 128)
        return True

    def set_nav_goal(self, x, y, yaw):
        # 2026-12-02: 与 RViz "2D Nav Goal" 等价. 导航节点无条件订阅 /move_base_simple/goal
        # (rviz_goal_topic, rviz_goal_align_yaw=true) -> 车按导航栈开过去.
        # 与 initialpose 同样是一次性发布: 先建 publisher 等 0.2s 让订阅方连上.
        import rospy
        from geometry_msgs.msg import PoseStamped

        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        pub = rospy.Publisher(NAV_GOAL_TOPIC, PoseStamped, queue_size=1)
        time.sleep(0.2)
        pub.publish(msg)
        CACHE.touch(NAV_GOAL_TOPIC, 64)
        return True

    def call_service(self, name, args_json):
        import rosservice
        from rospy import ServiceProxy
        from rosbridge_library.internal.message_conversion import populate_instance, extract_values

        if name not in ALLOWED_SERVICES:
            raise RuntimeError("service not allowed: %s" % name)
        args = json.loads(args_json or "{}")
        cls = rosservice.get_service_class_by_name(name)
        req = populate_instance(args, cls._request_class())
        resp = ServiceProxy(name, cls)(req)
        return extract_values(resp)

    def get_topics(self):
        code, msg, state = self.rospy.get_master().getTopicTypes()
        if code != 1:
            raise RuntimeError("getTopicTypes failed: %s" % msg)
        return state

    def get_maps(self):
        import sqlite3
        root = "/opt/xzrobot"
        db = os.path.join(root, "database.db")
        con = sqlite3.connect(db, timeout=5)
        rows = con.execute(
            "select id,name,uuid,originX,originY,resolution from map order by id"
        ).fetchall()
        con.close()
        current = CACHE.slam.get("map_name", "") if CACHE.slam else ""
        maps = []
        for mid, name, uuid, ox, oy, res in rows:
            yaml_path = os.path.join(root, "maps", uuid, "map.yaml")
            maps.append({
                "id": int(mid),
                "name": name or "",
                "uuid": uuid or "",
                "origin_x": float(ox or 0.0),
                "origin_y": float(oy or 0.0),
                "resolution": float(res or 0.05),
                "map_yaml": yaml_path,
                "current": (name == current),
            })
        return maps, current

    def type_of(self, topic):
        t = now()
        if t - self.types_at > 5.0:
            code, msg, state = self.rospy.get_master().getTopicTypes()
            if code == 1:
                self.topic_types = dict(state)
                self.types_at = t
        return self.topic_types.get(topic)

    def raw_subscribe(self, topic, cb):
        typ = self.type_of(topic)
        if not typ:
            raise RuntimeError("topic not found: %s" % topic)
        from roslib.message import get_message_class

        cls = get_message_class(typ)
        if cls is None:
            raise RuntimeError("cannot load message class for %s" % typ)
        import rospy

        def _cb(msg):
            cb(topic, typ, msg)

        return rospy.Subscriber(topic, cls, _cb, queue_size=1, buff_size=2 ** 27)


# --------------------------------------------------------------------------- demo


class DemoSource(object):
    def __init__(self):
        self.t0 = now()
        self.w = 800
        self.h = 600
        self.res = 0.05
        self.ox = -20.0
        self.oy = -15.0
        g = self._make_grid()
        set_grid(g)
        set_topic_data("/map", g)
        self.thread = threading.Thread(target=self._loop)
        self.thread.daemon = True
        self.thread.start()

    def _make_grid(self):
        w, h = self.w, self.h
        from array import array

        data = array("b", [-1]) * (w * h)
        for y in range(h):
            for x in range(w):
                v = -1
                if 40 <= x < w - 40 and 40 <= y < h - 40:
                    v = 0
                    if x in (40, w - 41) or y in (40, h - 41):
                        v = 100
                    if (x == 300 and 40 <= y < 380) or (x == 540 and 220 <= y < h - 40):
                        v = 100
                    if (y == 380 and 40 <= x < 300) or (y == 220 and 540 <= x < w - 40):
                        v = 100
                    if 120 <= x <= 135 and 120 <= y <= 135:
                        v = 100
                data[y * w + x] = v
        return {
            "kind": KIND_GRID,
            "data": data,
            "w": w,
            "h": h,
            "res": self.res,
            "ox": self.ox,
            "oy": self.oy,
            "oth": 0.0,
            "frame": "map",
            "stamp": now(),
        }

    def _loop(self):
        while True:
            t = now() - self.t0
            x = 10.0 + 4.0 * math.cos(t * 0.15)
            y = 7.0 + 3.0 * math.sin(t * 0.15)
            yaw = t * 0.15 + math.pi / 2
            q = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
            CACHE.set_tf(
                False,
                [
                    {
                        "parent": "map",
                        "child": "base_link",
                        "t": (x, y, 0.0),
                        "q": q,
                        "stamp": now(),
                    }
                ],
            )
            CACHE.set_tf(
                True,
                [
                    {
                        "parent": "base_link",
                        "child": "lidar",
                        "t": (0.4, 0.0, 0.9),
                        "q": (0.0, 0.0, 0.0, 1.0),
                        "stamp": now(),
                    }
                ],
            )
            CACHE.touch("/tf", 64)
            CACHE.touch("/tf_static", 64)
            CACHE.slam = {
                "slam_state": 1,
                "location_status": 0,
                "matching_degree": 0.92,
                "update_request": 0,
                "map_name": "demo",
                "map_area": 107733.0,
                "x": x,
                "y": y,
                "theta": yaw,
                "stamp": now(),
            }
            CACHE.touch("/slam/info", 64)
            ranges = []
            intensities = []
            for i in range(720):
                a = i * math.pi / 360.0
                ranges.append(6.0 + 0.5 * math.sin(a * 3.0 + t))
                intensities.append(200.0 + 1800.0 * (0.5 + 0.5 * math.sin(a * 5.0 + t)))
            set_topic_data(
                "/scan",
                {
                    "kind": KIND_LASER,
                    "frame": "map",
                    "stamp": now(),
                    "angle_min": 0.0,
                    "angle_max": math.pi * 2,
                    "angle_increment": math.pi / 360.0,
                    "range_min": 0.1,
                    "range_max": 20.0,
                    "ranges": ranges,
                    "intensities": intensities,
                },
            )
            poses = []
            for i in range(120):
                a = t * 0.15 + i * 0.05
                poses.append((10.0 + 4.0 * math.cos(a), 7.0 + 3.0 * math.sin(a), a, 0.0))
            set_topic_data(
                "/global_path",
                {
                    "kind": KIND_PATH,
                    "frame": "map",
                    "stamp": now(),
                    "seq": int(t * 10),
                    "poses": poses,
                },
            )
            xy = [-0.5, -0.35, 0.5, -0.35, 0.5, 0.35, -0.5, 0.35]
            set_topic_data(
                "/robot_footprint",
                {"kind": KIND_POLYGON, "frame": "base_link", "stamp": now(), "xy": xy},
            )
            pts = []
            for i in range(720):
                a = i * math.pi / 360.0 + t * 0.2
                r = 5.0 + 0.3 * math.sin(a * 5.0 + t)
                px = x + r * math.cos(a)
                py = y + r * math.sin(a)
                if 2.0 <= px <= 16.0 and 2.0 <= py <= 13.0:
                    pts.append((px, py, 0.25 + 0.15 * math.sin(a * 3.0)))
            set_topic_data(
                "/curr_scan_point", {"kind": KIND_CLOUD, "points": pts, "frame": "map", "stamp": now()}
            )
            set_topic_data(
                "/global_map", {"kind": KIND_CLOUD, "points": pts, "frame": "map", "stamp": now()}
            )
            if int(t) % 10 == 0:
                CACHE.add_log(2, "/demo", "demo heartbeat %d" % int(t), now())
            time.sleep(0.1)

    def start(self):
        pass

    def ensure_stream(self, stream):
        pass

    def ensure_topic(self, topic):
        pass

    def release_all(self):
        return 0

    def topic_data(self, topic):
        return get_topic_data(topic)

    def request_topic(self, topic, timeout):
        return get_topic_data(topic)

    def grid(self, refresh=False, timeout=6.0):
        return get_topic_data("/map")

    def set_initial_pose(self, x, y, yaw):
        CACHE.add_log(2, "/demo", "initial pose %.2f %.2f %.2f" % (x, y, yaw), now())
        return True

    def set_twist(self, linear, angular):
        CACHE.add_log(2, "/demo", "twist %.2f %.2f" % (linear, angular), now())
        return True

    def set_nav_goal(self, x, y, yaw):
        CACHE.add_log(2, "/demo", "nav goal %.2f %.2f %.2f" % (x, y, yaw), now())
        return True

    def call_service(self, name, args_json):
        return {"ok": True, "service": name, "args": json.loads(args_json or "{}")}

    def get_topics(self):
        names = [
            "/tf",
            "/tf_static",
            "/slam/info",
            "/rosout_agg",
            "/curr_scan_point",
            "/scan",
            "/points_2d",
            "/global_path",
            "/local_path",
            "/robot_footprint",
            "/map",
            "/global_map",
            "/vanjee_points722",
            "/initialpose",
        ]
        return [[n, self.type_of(n)] for n in names]

    def type_of(self, topic):
        if topic in ("/curr_scan_point", "/global_map", "/points_2d", "/vanjee_points722"):
            return "sensor_msgs/PointCloud2"
        if topic == "/map":
            return "nav_msgs/OccupancyGrid"
        if topic == "/scan":
            return "sensor_msgs/LaserScan"
        if topic in ("/global_path", "/local_path"):
            return "nav_msgs/Path"
        if topic == "/robot_footprint":
            return "geometry_msgs/PolygonStamped"
        if topic == "/slam/info":
            return "xzrobot_ros_dependency/SlamInfo"
        if topic == "/rosout_agg":
            return "rosgraph_msgs/Log"
        return "std_msgs/String"

    def raw_subscribe(self, topic, cb):
        raise RuntimeError("raw subscribe not available in demo mode")

    def get_maps(self):
        current = CACHE.slam.get("map_name", "demo") if CACHE.slam else "demo"
        return ([{
            "id": 1,
            "name": current,
            "uuid": "demo",
            "origin_x": self.ox,
            "origin_y": self.oy,
            "resolution": self.res,
            "map_yaml": "/opt/xzrobot/maps/demo/map.yaml",
            "current": True,
        }], current)


# --------------------------------------------------------------------------- ws


class Client(object):
    def __init__(self, handler):
        self.handler = handler
        self.subs = {}
        self.subs_lock = threading.RLock()
        self.closed = False
        self.last_send = now()
        self.log_seq = CACHE.max_log_seq()
        self.raw_subs = {}
        self.raw_last = {}
        self.last_stats = 0.0
        self.sent = {}  # topic -> {count, total, size, last}
        self.dropped = {}  # topic -> 背压/超大帧丢弃计数
        self.encode_ms = {}  # topic -> 最近编码耗时 ms
        self.stat_prev = {}
        self.last_twist = 0.0
        self.twist_active = False
        # 2026-12-02 背压: 每话题只保留最新一帧; unsent = 已交给 tornado 但还没写进
        # socket 的字节数 (write_message 的 Future 完成才减)。超过 MAX_BUFFERED_BYTES
        # 就不再写新帧, 等排空后只补发最新帧 -> 延迟有界, 不再线性涨到几十秒。
        self.pending = {}
        self.flush_scheduled = False
        self.unsent = 0
        self.dropped_big = 0
        self.send_lock = threading.RLock()

    def send(self, payload):
        if self.closed:
            return
        LOOP.add_callback(self._write, payload)

    def send_topic(self, topic, payload):
        if self.closed:
            return
        if topic:
            st = self.sent.get(topic)
            if st is None:
                st = {"count": 0, "total": 0, "size": 0, "last": 0.0}
                self.sent[topic] = st
            st["count"] += 1
            st["total"] += len(payload)
            st["size"] = len(payload)
            st["last"] = now()
        # 单帧硬上限: 再大就整帧丢掉 (否则 TCP 顺序发送会堵住所有流)
        if len(payload) > MAX_FRAME_BYTES:
            self.dropped_big += 1
            if topic:
                self.dropped[topic] = self.dropped.get(topic, 0) + 1
            return
        # 每话题只保留最新一帧 (旧帧直接丢弃: 反正下一帧就是更新的状态)
        with self.send_lock:
            old = self.pending.get(topic or "\x00frame")
            if old is not None and topic:
                self.dropped[topic] = self.dropped.get(topic, 0) + 1
            self.pending[topic or "\x00frame"] = payload
            if self.flush_scheduled or self.unsent > MAX_BUFFERED_BYTES:
                return
            self.flush_scheduled = True
        try:
            LOOP.add_callback(self._flush)
        except Exception:
            with self.send_lock:
                self.flush_scheduled = False

    def _flush(self):
        with self.send_lock:
            self.flush_scheduled = False
            if self.closed:
                self.pending = {}
                return
            items, self.pending = self.pending, {}
        for key, payload in items.items():
            with self.send_lock:
                if self.unsent > MAX_BUFFERED_BYTES:
                    self.pending[key] = payload   # 放回, 等排空后再发
                    continue
            self._write(payload)
        with self.send_lock:
            need = bool(self.pending) and not self.flush_scheduled
        if need:
            self._schedule_flush()

    def _schedule_flush(self):
        with self.send_lock:
            if self.closed or self.flush_scheduled:
                return
            if self.unsent > MAX_BUFFERED_BYTES:
                return    # 等 _on_written 再触发
            self.flush_scheduled = True
        try:
            LOOP.add_callback(self._flush)
        except Exception:
            with self.send_lock:
                self.flush_scheduled = False

    def _write(self, payload):
        if self.closed:
            return
        try:
            n = len(payload)
            fut = self.handler.write_message(payload, binary=True)
            with self.send_lock:
                self.unsent += n
            if fut is not None and hasattr(fut, "add_done_callback"):
                fut.add_done_callback(lambda _f: self._on_written(n))
            else:
                self._on_written(n)
            self.last_send = now()
        except Exception:
            self.closed = True

    def _on_written(self, n):
        with self.send_lock:
            self.unsent = max(0, self.unsent - n)
            need = bool(self.pending) and not self.flush_scheduled and not self.closed
        if need:
            self._schedule_flush()

    def close_raw(self):
        for sub in self.raw_subs.values():
            try:
                sub.unregister()
            except Exception:
                pass
        self.raw_subs.clear()


CLIENTS = []
CLIENTS_LOCK = threading.Lock()
LOOP = None
SOURCE = None
STOP = threading.Event()
PUB_COND = threading.Condition()
CAPTURE_LOCKS = {}


def wake_publisher():
    """订阅/退订/控制指令/退出时唤醒发布线程，避免固定 50ms 轮询。"""
    with PUB_COND:
        PUB_COND.notify_all()


def stream_available(stream):
    if stream == STREAM_TF:
        return bool(CACHE.tf_snapshot(False) or CACHE.tf_snapshot(True))
    if stream == STREAM_STATUS:
        return CACHE.slam is not None
    if stream == STREAM_LOGS:
        return CACHE.max_log_seq() > 0
    return False


def hello_streams():
    names = [STREAM_TF, STREAM_STATUS, STREAM_LOGS]
    return [(n, stream_available(n), DEFAULT_RATES.get(n, 0.0)) for n in names]


def encode_topic_frame(topic, data, sub):
    kind = data.get("kind")
    if kind == KIND_CLOUD:
        return encode_cloud(
            topic, data, sub.get("voxel", 0.0), sub.get("max", 0),
            sub.get("range", 0.0), sub.get("center"),
        )
    if kind == KIND_GRID:
        return encode_grid(data, topic)
    if kind == KIND_LASER:
        return encode_laser(data, topic)
    if kind == KIND_PATH:
        return encode_path(topic, data)
    if kind == KIND_POLYGON:
        return encode_polygon(data, topic)
    if kind == KIND_IMAGE:
        return encode_image(data, topic)
    if kind == KIND_RAW:
        return encode_raw(topic, data.get("type", ""), data.get("json", ""), data.get("stamp", 0.0))
    return None


def encode_within_budget(stream, data, voxel, max_points, max_bytes,
                         range_radius=0.0, center=None):
    """编码一帧; 超预算的点云逐级降采样重编, 返回 (frame, 实际 voxel)."""
    mp = max_points or MAX_CLOUD_POINTS
    sub = {"voxel": voxel, "max": mp, "range": range_radius, "center": center}
    frame = encode_topic_frame(stream, data, sub)
    if frame is None or len(frame) <= max_bytes:
        return frame, voxel
    if data.get("kind") != KIND_CLOUD:
        return frame, voxel      # 栅格/图像不能靠 voxel 降采样
    v = voxel if voxel > 0 else 0.05
    # 先加粗体素；体素 >=1m 仍超预算时按当前帧大小等比例收缩点数上限，
    # 保证请求总能返回而不是卡到超时（overlay_map 等大图很容易超过 384KB）。
    for _ in range(16):
        prev_v = v
        v = min(2.0, max(0.1, v * 1.7))
        over = len(frame) if frame is not None else 0
        if v >= 1.0 and mp > 1000:
            if over > max_bytes and max_bytes > 0:
                ratio = float(max_bytes) * 0.8 / over
                shrink = min(0.5, max(0.05, ratio))
            else:
                shrink = 0.5
            mp = max(1000, int(mp * shrink))
        elif v == prev_v and mp > 1000:
            mp = max(1000, int(mp * 0.5))
        sub = {"voxel": v, "max": mp, "range": range_radius, "center": center}
        frame = encode_topic_frame(stream, data, sub)
        if frame is None or len(frame) <= max_bytes:
            return frame, v
    return frame, v


def encode_topic_cached(stream, data, voxel, max_points, max_bytes=None,
                        range_radius=0.0, center=None):
    """多客户端共享编码结果：同一话题同一帧(voxel/max/范围裁剪相同)只编码一次。"""
    if max_bytes is None:
        max_bytes = MAX_FRAME_BYTES
    center_key = None
    if range_radius and range_radius > 0 and center is not None:
        center_key = (round(float(center[0]), 2), round(float(center[1]), 2))
    key = (
        stream,
        data.get("recv", 0.0),
        round(float(voxel or 0.0), 4),
        int(max_points or 0),
        round(float(range_radius or 0.0), 3),
        center_key,
    )
    tnow = now()
    with ENCODE_CACHE_LOCK:
        hit = ENCODE_CACHE.get(key)
        # 清理过期/超量缓存
        if len(ENCODE_CACHE) > 48:
            dead = [k for k, v in ENCODE_CACHE.items() if tnow - v[2] > 15.0]
            for k in dead:
                ENCODE_CACHE.pop(k, None)
            if len(ENCODE_CACHE) > 48:
                oldest = sorted(ENCODE_CACHE.items(), key=lambda kv: kv[1][2])[:16]
                for k, _ in oldest:
                    ENCODE_CACHE.pop(k, None)
        if hit is not None and tnow - hit[2] <= 10.0:
            return hit[0], hit[1]
    if range_radius and range_radius > 0:
        frame, used_voxel = encode_within_budget(
            stream, data, voxel or 0.0, max_points or 0, max_bytes,
            range_radius=range_radius, center=center,
        )
    else:
        frame, used_voxel = encode_within_budget(stream, data, voxel or 0.0,
                                                 max_points or 0, max_bytes)
    if frame is not None:
        with ENCODE_CACHE_LOCK:
            ENCODE_CACHE[key] = (frame, used_voxel, tnow)
    return frame, used_voxel


def frames_for_stream(stream, sub, client):
    out = []
    if stream == STREAM_TF:
        dyn = CACHE.tf_snapshot(False)
        if dyn:
            out.append(encode_tf(dyn, False))
        if now() - sub.get("last_static", 0.0) > 2.0:
            sta = CACHE.tf_snapshot(True)
            if sta:
                out.append(encode_tf(sta, True))
                sub["last_static"] = now()
    elif stream == STREAM_STATUS:
        if CACHE.slam:
            out.append(encode_slam(CACHE.slam))
    elif stream == STREAM_LOGS:
        entries = CACHE.logs_since(client.log_seq, 20)
        for e in entries:
            client.log_seq = e["seq"]
            out.append(encode_log(e))
    elif stream.startswith("/"):
        data = get_topic_data(stream)
        if not data:
            return out
        # 去重键用 recv (桥接收到 ROS 消息的本地时间), 不用 header.stamp:
        # /curr_scan_point 这类话题的 header.stamp 可能冻结(定位位姿时间不更新),
        # 只比 stamp 会把之后所有新帧都丢掉, HMI 看起来就是 0Hz 不刷新。
        recv = data.get("recv", 0.0)
        range_eff = 0.0
        center = None
        if sub.get("range", 0.0) > 0:
            range_eff, center, warn = prepare_cloud_range(data, sub.get("range", 0.0))
            if warn and now() - sub.get("range_warn_at", 0.0) > 10.0:
                sub["range_warn_at"] = now()
                client.send(encode_status(stream, True, warn))
        pose_key = None
        if range_eff > 0 and center is not None:
            # 机器人移动超过约 0.5m 才重新裁剪编码，避免原地抖动反复算
            pose_key = (int(round(float(center[0]) * 2.0)), int(round(float(center[1]) * 2.0)))
        dedupe_key = (recv, round(float(range_eff), 3), pose_key)
        if sub.get("last_key") == dedupe_key:
            return out
        if now() - recv > 10.0 and not is_cache_pinned(stream):
            return out
        t_enc = now()
        if range_eff > 0:
            frame, used_voxel = encode_topic_cached(
                stream, data, sub.get("voxel", 0.0), sub.get("max", 0), MAX_FRAME_BYTES,
                range_radius=range_eff, center=center,
            )
        else:
            frame, used_voxel = encode_topic_cached(
                stream, data, sub.get("voxel", 0.0), sub.get("max", 0), MAX_FRAME_BYTES,
            )
        client.encode_ms[stream] = (now() - t_enc) * 1000.0
        if frame is not None:
            sub["last_recv"] = recv
            sub["last_key"] = dedupe_key
            if used_voxel > 0 and used_voxel != sub.get("voxel", 0.0):
                sub["voxel"] = used_voxel     # 记住, 下帧直接从这里开始 (地图大时自动变粗)
            out.append(frame)
    return out


class BridgeWS(websocket.WebSocketHandler):
    def check_origin(self, origin):
        return True

    def open(self):
        global IDLE_SINCE
        self.client = Client(self)
        with CLIENTS_LOCK:
            CLIENTS.append(self.client)
            IDLE_SINCE = 0.0
        self.client.send(encode_hello(hello_streams()))
        self.client.send(encode_status("bridge", True, "connected"))
        wake_publisher()

    def on_message(self, message):
        if isinstance(message, TEXT_TYPE):
            self.client.send(encode_error("expected protobuf binary frame"))
            return
        try:
            fields = pb_decode(message)
        except Exception as e:
            self.client.send(encode_error("bad ClientCommand: %s" % e))
            return

        action = fields.get(1, ACTION_SUBSCRIBE)
        stream = fields.get(2, b"")
        if isinstance(stream, bytes):
            stream = stream.decode("utf-8", "replace")
        rate = fields.get(3, 0.0)
        voxel = fields.get(4, 0.0)
        max_points = fields.get(5, 0)
        refresh = bool(fields.get(6, 0))
        x = fields.get(7, 0.0)
        y = fields.get(8, 0.0)
        yaw = fields.get(9, 0.0)
        service = fields.get(10, b"")
        if isinstance(service, bytes):
            service = service.decode("utf-8", "replace")
        args_json = fields.get(11, b"")
        if isinstance(args_json, bytes):
            args_json = args_json.decode("utf-8", "replace")
        request_id = fields.get(12, b"")
        if isinstance(request_id, bytes):
            request_id = request_id.decode("utf-8", "replace")
        topic = fields.get(13, b"")
        if isinstance(topic, bytes):
            topic = topic.decode("utf-8", "replace")
        manual = bool(fields.get(15, 0))
        linear_x = fields.get(16, 0.0)
        angular_z = fields.get(17, 0.0)
        keep_cache = bool(fields.get(18, 0))
        range_radius = float(fields.get(19, 0.0) or 0.0)

        try:
            if action == ACTION_SUBSCRIBE:
                is_topic = stream.startswith("/")
                SOURCE.ensure_stream(stream)
                if is_topic:
                    typ = SOURCE.type_of(stream)
                    default_voxel = 0.05 if TYPE_KIND.get(typ) == KIND_CLOUD else 0.0
                    default_rate = 2.0
                else:
                    default_voxel = 0.0
                    default_rate = DEFAULT_RATES.get(stream, 5.0)
                rate = 0.0 if manual else min(30.0, max(0.5, rate or default_rate))
                sub_entry = {
                    "rate": rate,
                    "voxel": min(1.0, max(0.0, voxel if voxel > 0 else default_voxel)),
                    "max": max_points or 0,
                    "range": max(0.0, min(500.0, range_radius)),
                    "last": 0.0,
                    "last_static": 0.0,
                    "last_recv": None,
                    "last_key": None,
                }
                with self.client.subs_lock:
                    self.client.subs[stream] = sub_entry
                self.client.send(
                    encode_status(stream, True, "manual" if manual else "subscribed %.1fHz" % rate)
                )
            elif action == ACTION_UNSUBSCRIBE:
                with self.client.subs_lock:
                    self.client.subs.pop(stream, None)
                self.client.send(encode_status(stream, True, "unsubscribed"))
                try:
                    SOURCE.release_topic(stream)
                except Exception as e:
                    log("release %s: %s" % (stream, e))
            elif action == ACTION_REQUEST:
                self._request(self.client, stream, voxel, max_points, refresh, range_radius)
            elif action == ACTION_SET_INITIAL_POSE:
                SOURCE.set_initial_pose(x, y, yaw)
                self.client.send(encode_status("initialpose", True, "published"))
            elif action == ACTION_SET_NAV_GOAL:
                SOURCE.set_nav_goal(x, y, yaw)
                self.client.send(encode_status(NAV_GOAL_TOPIC, True,
                                               "published x=%.2f y=%.2f yaw=%.2f" % (x, y, yaw)))
            elif action == ACTION_PUBLISH_TWIST:
                SOURCE.set_twist(linear_x, angular_z)
                self.client.last_twist = now()
                self.client.twist_active = abs(linear_x) > 1e-4 or abs(angular_z) > 1e-4
            elif action == ACTION_CALL_SERVICE:
                self._service(self.client, service, args_json, request_id)
            elif action == ACTION_GET_TOPICS:
                self._topics(self.client)
            elif action == ACTION_GET_MAPS:
                self._maps(self.client)
            elif action == ACTION_SET_CACHE:
                if stream.startswith("/"):
                    set_cache_pin(stream, keep_cache)
                    if not keep_cache and hasattr(SOURCE, "release_topic"):
                        try:
                            SOURCE.release_topic(stream)
                        except Exception:
                            pass
                    self.client.send(encode_status(
                        stream, True, "cache on" if keep_cache else "cache off"))
            elif action == ACTION_RAW_SUBSCRIBE:
                self._raw_subscribe(self.client, topic, rate)
            elif action == ACTION_RAW_UNSUBSCRIBE:
                sub = self.client.raw_subs.pop(topic, None)
                if sub is not None:
                    try:
                        sub.unregister()
                    except Exception:
                        pass
            else:
                self.client.send(encode_error("unknown action %s" % action))
        except Exception as e:
            self.client.send(encode_error("%s" % e))
        wake_publisher()

    def _request(self, client, stream, voxel, max_points, refresh, range_radius=0.0):
        if stream == "grid":
            stream = "/map"
        if not stream.startswith("/"):
            client.send(encode_error("request needs a topic name: %s" % stream))
            return

        def run():
            lock = CAPTURE_LOCKS.setdefault(stream, threading.Lock())
            if not lock.acquire(False):
                client.send(encode_status(stream, False, "busy"))
                return
            try:
                client.send(encode_status(stream, True, "capturing"))
                typ = SOURCE.type_of(stream)
                kind = TYPE_KIND.get(typ, KIND_RAW)
                voxel_eff = voxel
                if kind == KIND_CLOUD and voxel_eff <= 0:
                    voxel_eff = 0.05
                cached = SOURCE.topic_data(stream)
                timeout = 60.0
                if cached is not None and not refresh and (
                    now() - cached["recv"] < 3.0 or is_cache_pinned(stream)
                ):
                    data = cached
                else:
                    client.send(
                        encode_status(
                            stream,
                            True,
                            "waiting for %s (%s)" % (stream, typ or "unknown"),
                        )
                    )
                    data = SOURCE.request_topic(stream, timeout)
                if data is None:
                    client.send(encode_error("no message on %s" % stream))
                    return
                client.send(encode_status(stream, True, "encoding"))
                t_enc = now()
                range_eff = 0.0
                center = None
                if range_radius > 0:
                    range_eff, center, warn = prepare_cloud_range(data, range_radius, wait=True)
                    if warn:
                        client.send(encode_status(stream, True, warn))
                if range_eff > 0:
                    frame, voxel_eff = encode_topic_cached(
                        stream, data, voxel_eff, max_points or 0, MAX_FRAME_BYTES,
                        range_radius=range_eff, center=center,
                    )
                else:
                    frame, voxel_eff = encode_topic_cached(
                        stream, data, voxel_eff, max_points or 0, MAX_FRAME_BYTES,
                    )
                client.encode_ms[stream] = (now() - t_enc) * 1000.0
                if frame is None:
                    client.send(encode_error("unsupported message on %s" % stream))
                    return
                if len(frame) > MAX_FRAME_BYTES:
                    client.send(encode_status(
                        stream, False,
                        "frame too big (%dKB > %dKB): lower voxel/max" %
                        (len(frame) // 1024, MAX_FRAME_BYTES // 1024)))
                    return
                if voxel_eff > 0 and voxel_eff != voxel:
                    client.send(encode_status(stream, True, "downsampled voxel=%.2f" % voxel_eff))
                client.send_topic(stream, frame)
            except Exception as e:
                client.send(encode_error("%s: %s" % (stream, e)))
            finally:
                lock.release()

        t = threading.Thread(target=run)
        t.daemon = True
        t.start()

    def _service(self, client, service, args_json, request_id):
        def run():
            try:
                result = SOURCE.call_service(service, args_json)
                client.send(encode_service(request_id, service, True, json.dumps(result)))
            except Exception as e:
                client.send(encode_service(request_id, service, False, str(e)))

        t = threading.Thread(target=run)
        t.daemon = True
        t.start()

    def _topics(self, client):
        def run():
            try:
                topics = SOURCE.get_topics()
                client.send(encode_topics(topics))
            except Exception as e:
                client.send(encode_error("get_topics: %s" % e))

        t = threading.Thread(target=run)
        t.daemon = True
        t.start()

    def _maps(self, client):
        def run():
            try:
                maps, current = SOURCE.get_maps()
                client.send(encode_maps(maps, current))
            except Exception as e:
                client.send(encode_maps([], "", "get_maps: %s" % e))

        t = threading.Thread(target=run)
        t.daemon = True
        t.start()

    def _raw_subscribe(self, client, topic, rate):
        if topic in client.raw_subs:
            return

        def cb(t, typ, msg):
            tnow = now()
            if tnow - client.raw_last.get(t, 0.0) < 1.0 / max(0.5, rate or 2.0):
                return
            client.raw_last[t] = tnow
            try:
                from rosbridge_library.internal.message_conversion import extract_values

                text = json.dumps(extract_values(msg))
                if len(text) > MAX_RAW_JSON:
                    text = text[:MAX_RAW_JSON] + "...(truncated)"
                stamp = 0.0
                try:
                    stamp = msg.header.stamp.to_sec()
                except Exception:
                    stamp = now()
                client.send(encode_raw(t, typ, text, stamp))
                CACHE.touch(t, len(text))
            except Exception as e:
                client.send(encode_error("raw %s: %s" % (t, e)))

        client.raw_subs[topic] = SOURCE.raw_subscribe(topic, cb)
        client.send(encode_status(topic, True, "raw subscribed"))

    def on_close(self):
        global IDLE_SINCE
        self.client.closed = True
        if self.client.twist_active:
            try:
                SOURCE.set_twist(0.0, 0.0)
            except Exception:
                pass
        with self.client.subs_lock:
            streams = list(self.client.subs.keys())
        self.client.close_raw()
        with CLIENTS_LOCK:
            if self.client in CLIENTS:
                CLIENTS.remove(self.client)
            if not CLIENTS:
                IDLE_SINCE = now()
        for topic in streams:
            try:
                SOURCE.release_topic(topic)
            except Exception as e:
                log("release %s: %s" % (topic, e))
        wake_publisher()


def publisher_loop():
    log("publisher loop started")
    while not STOP.is_set():
        try:
            t0 = now()
            maybe_release_idle(t0)
            with CLIENTS_LOCK:
                clients = list(CLIENTS)
            for client in clients:
                if client.closed:
                    continue
                # 内置流 (tf/status/logs) 优先：大点云编码很慢 (ARM 上单帧可到秒级)，
                # 不能让 /slam/info 排在大点云后面被饿死。
                with client.subs_lock:
                    subs_snapshot = sorted(
                        client.subs.items(),
                        key=lambda kv: 0 if kv[0] in BUILTIN_STREAMS else 1,
                    )
                for stream, sub in subs_snapshot:
                    if sub.get("rate", 0.0) <= 0:
                        continue
                    interval = 1.0 / sub["rate"]
                    if t0 - sub["last"] < interval:
                        continue
                    # 无论本帧有没有新数据都推进节拍，否则无新数据时会退化成忙循环
                    sub["last"] = t0
                    try:
                        frames = frames_for_stream(stream, sub, client)
                    except Exception as e:
                        log("encode %s: %s" % (stream, e))
                        continue
                    if frames:
                        target = stream if stream.startswith("/") else (STREAM_TOPICS.get(stream) or [stream])[0]
                        for f in frames:
                            if stream == STREAM_LOGS:
                                client.send(f)      # 日志是增量流: 合并会丢行
                            else:
                                client.send_topic(target, f)
                if t0 - client.last_send > 10.0:
                    client.send(encode_status("heartbeat", True, "alive"))
                # 手动控制看门狗：超过 0.5s 没收到新速度就发 0
                if client.twist_active and t0 - client.last_twist > 0.5:
                    try:
                        SOURCE.set_twist(0.0, 0.0)
                    except Exception as e:
                        log("twist stop: %s" % e)
                    client.twist_active = False
                # 话题速率 / 流量统计（约 2Hz）
                if t0 - client.last_stats >= 0.5:
                    dt = t0 - client.last_stats
                    for topic, st in list(client.sent.items()):
                        prev = client.stat_prev.get(topic)
                        rate = 0.0
                        if prev and dt > 0:
                            rate = (st["count"] - prev[0]) / dt
                        client.stat_prev[topic] = (st["count"], t0)
                        age_ms = int(max(0.0, t0 - st["last"]) * 1000)
                        client.send(
                            encode_stat(
                                topic, st["count"], age_ms, st["size"], st["total"], rate,
                                client.dropped.get(topic, 0),
                                client.encode_ms.get(topic, 0.0),
                                min(int(client.unsent), 0xFFFFFFFF),
                                client.dropped_big,
                            )
                        )
                    client.last_stats = t0

            # 事件驱动等待：睡到下一个订阅到期/统计节拍/控制看门狗，订阅变更会 wake_publisher
            tnow = now()
            delay = 0.5
            with CLIENTS_LOCK:
                next_clients = list(CLIENTS)
                idle_since = IDLE_SINCE
            if not next_clients:
                # 无客户端时降低唤醒频率；有 idle 计时则睡到释放时刻，新连接会 wake_publisher
                if IDLE_RELEASE_S > 0 and idle_since > 0:
                    delay = max(0.05, idle_since + IDLE_RELEASE_S - tnow)
                else:
                    delay = 5.0
            for c in next_clients:
                if c.closed:
                    continue
                with c.subs_lock:
                    sub_values = list(c.subs.values())
                for sub in sub_values:
                    rate = sub.get("rate", 0.0)
                    if rate <= 0:
                        continue
                    due = sub.get("last", 0.0) + 1.0 / rate
                    delay = min(delay, max(0.0, due - tnow))
                if c.twist_active:
                    delay = min(delay, max(0.0, c.last_twist + 0.5 - tnow))
                delay = min(delay, max(0.0, c.last_stats + 0.5 - tnow))
            with PUB_COND:
                if not STOP.is_set():
                    PUB_COND.wait(max(0.002, delay))
        except Exception as e:
            # 发布线程不能因单次订阅并发变化/编码异常退出；否则 ws 还能握手和回
            # subscribed，但永远没有 topic 数据。记录后继续下一轮。
            log("publisher loop error: %s: %s" % (type(e).__name__, e))
            time.sleep(0.05)


def main(argv=None):
    global LOOP, SOURCE
    ap = argparse.ArgumentParser(description="rosiwit debug_bridge (WebSocket/protobuf)")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=9100)
    ap.add_argument("--demo", action="store_true", help="不用 ROS，生成假数据")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)

    if args.demo:
        SOURCE = DemoSource()
        log("DEMO mode, serving fake map/scan/tf/slam")
    else:
        try:
            import rospy
        except ImportError:
            log("rospy not found. Source /opt/ros/<distro>/setup.bash, or use --demo.")
            return 2
        rospy.init_node("debug_bridge", anonymous=False, disable_signals=True)
        SOURCE = RosSource()
        log("ROS mode, waiting for subscriptions ...")

    SOURCE.start()
    LOOP = ioloop.IOLoop.current()
    app = web.Application([(r"/", BridgeWS)])
    server = httpserver.HTTPServer(app)
    server.listen(args.port, address=args.host)
    log("listening on ws://%s:%d (protocol v%s)" % (args.host, args.port, VERSION))

    t = threading.Thread(target=publisher_loop)
    t.daemon = True
    t.start()

    def _stop(signum, frame):
        STOP.set()
        wake_publisher()
        LOOP.add_callback(LOOP.stop)

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    try:
        LOOP.start()
    finally:
        STOP.set()
        server.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
