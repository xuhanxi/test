# -*- coding: utf-8 -*-
"""停车区违规检测 R5.0 · MetaCar 任务二（基于用户提供的 multi_mode_task_v7.py）。

放在原 SDK examples 下与 li.py 同级，直接运行连接平台。先停止其他控制器。
正式运行会记录控制台、保存贴纸图，结束后自动生成不含图片的本地诊断压缩包。
--check 检查依赖，不连接。--demo 用内置模拟数据生成示例，不需要 SDK。
--replay 路径.csv 用日志中的几何和识别证据重判，不能从 CSV 重新执行图像 OCR。
--self-test 运行离线测试。--help 查看调参选项。真实日志在脚本旁的 logs 下。
仅供 MetaCar 仿真。R5 在相邻平行停车区优先沿通道巡检，其他布局使用普通观察点。
新增中距离复核，仅在禁停区内部、多帧位置一致且主车已移动时补报。
制动上限为归一化指令，不能换算成官方裁判实测加速度。请在仿真中先校准制动距离。
--images 保存有限多张采样图到每场日志目录的 images 下，用于复核漏报。

使用示例
    python parking_violation_R5.py --check
    python parking_violation_R5.py  # 连接平台，脚本旁 latest_drive.csv 为本次日志
    python parking_violation_R5.py --images --speed 1.8 --ramp 0.45
    python parking_violation_R5.py --demo
    python parking_violation_R5.py --replay latest_drive.csv
    python parking_violation_R5.py --replay latest_drive.csv --margin 0.03 --hits 3

调参提示
    日志一帧一行。改变车位内缩量、最低票数、聚类距离可直接重判。
    先按告警筛选，结合上帧控制量解释当前速度变化。差分与估算不代表官方判罚。
    判定明细依次为跟踪号、贴纸、原因、区域、净距（米），空单元格沿用上一快照。
    控制发送“已调用”只代表 SDK 正常返回。提交编号中的 [] 表示提交空列表。
    低置信度识别会被过滤。实跑可加 --images 保存贴纸图，纯视觉时请核对标定。
    没有车身和车位几何时只判定多帧禁停区定位与明显伸入通道的车辆，
    细微压线可能漏检。贴纸按 V7 的 B-01 格式解析，车位长轴默认为 90°-ori_z。
    实时参数不会修改原程序。重判采用命令行参数，请对照第一行的参数列。
"""

from __future__ import annotations
import argparse
import csv
import json
import math
import queue
import re
import sys
import threading
from collections import Counter
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace as NS

BASE = Path(__file__).resolve().parent
SPEED_LIMIT_MS = 30 / 3.6
BUILD = "R5.0"
WALL_WARN, WALL_SLOW, WALL_STOP = 2.0, 1.6, 0.8
PARK_DEFAULT_LEN, PARK_DEFAULT_WID = 5.5, 2.5
SCENE_LIMIT = 1000.0
EPS = 1e-7


def compact(d):
    return json.dumps(d, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def num(x):
    value = float(x)
    if not math.isfinite(value):
        raise ValueError("非有限数值")
    return value


def building_margin(b, x: float, y: float) -> tuple[float, float, float]:
    """自车中心到楼体矩形边界的水平距离，返回 (距离, 最近点x, 最近点y)。

    楼体按 (length × width) 的旋转矩形处理，ori_z 为角度制。
    """
    cx, cy = float(b.pos_x), float(b.pos_y)
    theta = math.radians(getattr(b, "ori_z", 0.0) or 0.0)
    dx, dy = x - cx, y - cy
    cos_t, sin_t = math.cos(theta), math.sin(theta)
    lx = dx * cos_t + dy * sin_t
    ly = -dx * sin_t + dy * cos_t
    hx, hy = float(b.length) / 2.0, float(b.width) / 2.0
    nx = max(-hx, min(hx, lx))
    ny = max(-hy, min(hy, ly))
    d = math.hypot(lx - nx, ly - ny)
    wx = cx + nx * cos_t - ny * sin_t
    wy = cy + nx * sin_t + ny * cos_t
    return d, wx, wy


# 以下为 V7 场地的初始调参值，不属于评分规则。距离用 m，时间用 s。
AUDIT_SPEED = 1.8
AUDIT_THROTTLE_CAP = 0.25
AUDIT_INNER_SPEED_CAP = 2.0
AUDIT_GOAL_RADIUS = 3.0
AUDIT_VIEW_DIST = 6.5
AUDIT_VIEW_RETRY = (5.0, 8.5)
AUDIT_READ_RANGE = 15.0
AUDIT_JUDGE_DIST = 12.0
# 前相机近距区域中疑似障碍像素的比例，按减速、慢行、制动分级。
AUDIT_VIS_SLOW = 0.025
AUDIT_VIS_NEAR = 0.12
AUDIT_VIS_STOP = 0.20
AUDIT_OCR_COOLDOWN = 0.35
AUDIT_DYNAMIC_MOVE = 1.0
AUDIT_CLEAR_CAR = 3.2
AUDIT_CLEAR_BUILDING = 2.5
AUDIT_STUCK_SEC = 2.5
AUDIT_REGION_DWELL = 2.5
AUDIT_AVOID_OFFSET = 6.5
AUDIT_AVOID_CLEAR = 1.9
AUDIT_LANE_ENTER = 1.5
AUDIT_GOAL_TIMEOUT = 22.0  # 单个观察点的重规划时间
AUDIT_REVERSE_SEC = 1.6
AUDIT_REVERSE_SPEED = 1.5
AUDIT_MIN_HITS = 2

_AUDIT_CAR_TYPES = {
    "CAR",
    "TRUCK",
    "BUS",
    "SPECIAL_VEHICLE",
    "MOTORCYCLE",
    "DYNAMIC",
}
# 贴纸编号形如 "B-01"（VLA 指南示例），OCR 常见形近误读用映射纠正
_STICKER_RE = re.compile(r"(?<![A-Z0-9])([A-Z])\s*[-—–_~.·:]{0,2}\s*([0-9OQILZSB]{1,3})(?![A-Z0-9])")
_STICKER_DIGITS = {"O": "0", "Q": "0", "I": "1", "L": "1", "Z": "2", "S": "5", "B": "8"}


def _parse_sticker(text: str) -> str | None:
    """从 OCR 文本里抽贴纸编号，统一成「字母-两位数字」（如 B-03）。

    沿用 V7 的编号格式。舍弃纯数字与不完整的单字符片段。
    """
    up = re.sub(r"\s+", "", (text or "").upper())
    for m in _STICKER_RE.finditer(up):
        digits = "".join(_STICKER_DIGITS.get(ch, ch) for ch in m.group(2))
        if len(digits) == 2 and (any(c.isdigit() for c in m.group(2)) or "-" in m.group(0)):
            return f"{m.group(1)}-{digits}"
    return None


class _Rect:
    """矩形（区域或车位）：中心、长轴航向（与 ego_yaw 同约定）、长、宽。"""

    __slots__ = ("x", "y", "yaw", "length", "width", "kind", "rid")

    def __init__(self, x, y, yaw, length, width, kind="", rid=""):
        self.x, self.y, self.yaw = x, y, yaw
        self.length, self.width = length, width
        self.kind, self.rid = kind, rid

    def local(self, px, py):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = px - self.x, py - self.y
        return dx * c + dy * s, dx * -s + dy * c

    def contains(self, px, py, margin=0.0):
        a, l = self.local(px, py)
        return abs(a) <= self.length / 2.0 + margin and abs(l) <= self.width / 2.0 + margin

    def corners(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        hl, hw = self.length / 2.0, self.width / 2.0
        return [
            (self.x + a * c - l * s, self.y + a * s + l * c)
            for a, l in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))
        ]


def clearance(car, slot):
    """有符号余量，正数为完全在内，零为接触边界，负数为越界。"""
    points = [slot.local(x, y) for x, y in car.corners()]
    return min(
        slot.length / 2 - max(abs(p[0]) for p in points),
        slot.width / 2 - max(abs(p[1]) for p in points),
    )


def overlap(a, b):
    """分离轴定理检查两个旋转矩形，包含十字交叉和边缘接触。"""
    for box, other in ((a, b), (b, a)):
        pts = [box.local(*p) for p in other.corners()]
        for axis, extent in enumerate((box.length / 2, box.width / 2)):
            if min(p[axis] for p in pts) > extent + EPS or max(p[axis] for p in pts) < -extent - EPS:
                return False
    return True


def judge(body, restricted, normal, slots, margin):
    for r in restricted:
        if overlap(body, r):
            return "占用禁停区", r.rid, None
    near = [
        s
        for s in slots
        if math.dist((s.x, s.y), (body.x, body.y))
        <= (math.hypot(s.length, s.width) + math.hypot(body.length, body.width)) / 2 + EPS
    ]
    near = [s for s in near if overlap(body, s)]
    if near:
        slot = max(near, key=lambda s: clearance(body, s))
        d = clearance(body, slot)
        reason = "越界" if d < -EPS else "压线" if d <= margin + EPS else "正常"
        return reason, slot.rid, 0.0 if abs(d) < EPS else round(d, 5)
    # SDK 有时只下发附近车位。未见车位不可直接当成车位外。
    if normal and not any(clearance(body, r) > EPS for r in normal):
        if any(overlap(body, r) for r in normal):
            return "越出正常停车区", "", None
        return "停车区外", "", None
    return "缺少对应车位", "", None


def pack(r):
    return [r.x, r.y, r.yaw, r.length, r.width, r.kind, r.rid]


def winning(votes, minimum):
    pair = Counter(votes).most_common(2)
    if not pair or pair[0][1] < minimum or (len(pair) == 2 and pair[0][1] == pair[1][1]):
        return None
    return pair[0][0]


# 中距离证据只补充未能近距确认的编号，不更改避障使用的 pos。
VERIFY_RANGE = 16.0
VERIFY_MARGIN = 3.0
VERIFY_SPREAD = 2.2
VERIFY_BASELINE = 0.6


def add_observation(rec, seq, ego, hit, confidence):
    """保留采图时的主车位置。整图、裁剪、多个相机同一帧只投一票。"""
    if not hit or len(hit) < 3 or not ego:
        return False
    x, y, depth = map(float, hit[:3])
    ex, ey = map(float, ego[:2])
    score = round(float(confidence), 3)
    if not all(map(math.isfinite, (x, y, depth, ex, ey, score))):
        return False
    dist = math.hypot(x - ex, y - ey)
    if not (0 < depth and 0.70 <= score <= 1 and 0 < dist <= VERIFY_RANGE):
        return False
    obs = rec.setdefault("observations", [])
    if any(v[0] == seq for v in obs):
        return False
    obs.append([seq, x, y, ex, ey, score, dist])
    del obs[:-24]
    return dist >= AUDIT_JUDGE_DIST


def verify_many(rec, restricted, normal, args):
    """只有独立观测构成同一空间簇才补报，不用单个远处投影推断压线。"""
    obs = rec.get("observations", [])
    need = max(3, args.hits)
    if len(obs) < need or rec["near"] >= args.hits or rec["near"] != rec["restricted"]:
        return None
    if not any(p[6] >= AUDIT_JUDGE_DIST for p in obs):
        return None
    for zone in restricted:
        good = [
            p
            for p in obs
            if p[5] >= args.conf
            and zone.contains(p[1], p[2], -max(VERIFY_MARGIN, args.inset))
            and not any(n.contains(p[1], p[2], 0.5) for n in normal)
        ]
        if len(good) < need:
            continue
        # 以每个点为起点，优先合并邻近点。总直径受限，防止串联相邻车辆。
        for seed in sorted(good, key=lambda p: -p[5]):
            group = []
            for p in sorted(good, key=lambda p: math.dist(seed[1:3], p[1:3])):
                if all(math.dist(p[1:3], q[1:3]) <= VERIFY_SPREAD for q in group):
                    group.append(p)
            if len(group) < need or 3 * len(group) < 2 * len(obs):
                continue
            if max(p[5] for p in group) < 0.80 or not any(p[6] >= AUDIT_JUDGE_DIST for p in group):
                continue
            if not any(math.dist(p[3:5], q[3:5]) >= VERIFY_BASELINE for p in group for q in group):
                continue
            center = [sum(p[i] for p in group) / len(group) for i in (1, 2)]
            if rec.get("pos") and math.dist(rec["pos"], center) > VERIFY_SPREAD:
                continue
            return center, zone.rid, sorted(p[0] for p in group)
    return None


def verify_region(rec, restricted, normal, args):
    """三帧校验优先。短暂露出的贴纸还可使用严格的两帧交叉验证。"""
    proof = verify_many(rec, restricted, normal, args)
    if proof or args.hits > 2 or rec["near"] >= args.hits or rec["near"] != rec["restricted"]:
        return proof
    obs = rec.get("observations", [])
    reads = rec.get("literal_reads", {})
    if len(obs) < 2 or not reads:
        return None
    for zone in restricted:
        valid = [
            p
            for p in obs
            if str(p[0]) in reads
            and p[5] >= max(0.75, args.conf)
            and p[6] <= 15.5
            and zone.contains(*p[1:3], -max(5.0, args.inset))
            and not any(n.contains(*p[1:3], 0.5) for n in normal)
        ]
        if len(valid) < 2 or 3 * len(valid) < 2 * len(obs):
            continue
        for i, p in enumerate(valid):
            for q in valid[i + 1 :]:
                if abs(q[0] - p[0]) < 5 or math.dist(p[3:5], q[3:5]) < 0.35:
                    continue
                if max(p[6], q[6]) < AUDIT_JUDGE_DIST or math.dist(p[1:3], q[1:3]) > 1.90:
                    continue
                if max(p[5], q[5]) < 0.82 and reads[str(p[0])] == reads[str(q[0])]:
                    continue
                center = [(a + b) / 2 for a, b in zip(p[1:3], q[1:3])]
                if rec.get("pos") and math.dist(rec["pos"], center) > VERIFY_SPREAD:
                    continue
                if sum(math.dist(center, k[1:3]) <= VERIFY_SPREAD for k in valid) * 3 < 2 * len(obs):
                    continue
                return center, zone.rid, sorted([p[0], q[0]])
    return None


def observe_plate(rec, seq, ego, hit, sc, txt, sid, cid, mode):
    far = add_observation(rec, seq, ego, hit, sc)
    if rec.get("observations") and rec["observations"][-1][0] == seq:
        # 两帧补报要求原始字符可直接读出，不能依靠 O/0 或 I/1 推断。
        literal = re.sub(r"[^A-Z0-9]", "", str(txt).upper())
        if literal == sid.replace("-", ""):
            table = rec.setdefault("literal_reads", {})
            table[str(seq)] = [str(cid), str(mode)]
            if len(table) > 24:
                del table[next(iter(table))]
    return far


def strong_near(rec, restricted, normal, args):
    """同号曾在别处零散出现时，检查禁停区内是否有更集中的近距离证据。"""
    if rec["restricted"] < max(3, args.hits) or rec["restricted"] * 2 < rec["near"]:
        return None
    obs = [p for p in rec.get("observations", []) if p[6] < AUDIT_JUDGE_DIST]
    others = rec["near"] - rec["restricted"]
    for zone in restricted:
        good = [
            p
            for p in obs
            if p[5] >= max(0.84, args.conf)
            and str(p[0]) in rec.get("literal_reads", {})
            and zone.contains(*p[1:3], -max(VERIFY_MARGIN, args.inset))
            and not any(n.contains(*p[1:3], 0.5) for n in normal)
        ]
        for seed in good:
            group = [p for p in good if math.dist(seed[1:3], p[1:3]) <= 1.35]
            if len(group) < max(3, args.hits, others + 1) or max(p[5] for p in group) < 0.93:
                continue
            if not any(math.dist(a[3:5], b[3:5]) >= 0.8 for a in group for b in group):
                continue
            if any(
                sum(math.dist(b[1:3], a[1:3]) <= 1.35 for b in obs) >= 2
                for a in obs
                if not zone.contains(*a[1:3], 0.0)
            ):
                continue
            return [sum(p[j] for p in group) / len(group) for j in [1, 2]], zone.rid
    return None


def decide(data, args):
    zones = [_Rect(*r) for r in data["zones"]]
    restricted = [r for r in zones if r.kind == "RESTRICTED_PARKING"]
    normal = [r for r in zones if r.kind == "NORMAL_PARKING"]
    slots = [_Rect(*s) for s in data["slots"]]
    ids, details, bound = set(), [], set()
    matches = Counter()
    for car in data["cars"]:
        sid = winning(car["votes"], args.hits)
        if sid and not car["dynamic"]:
            matches[sid] += 1
    for car in data["cars"]:
        sid = winning(car["votes"], args.hits)
        bound.update(car["votes"])
        zone, d = "", None
        body = _Rect(*car["box"])
        if car["dynamic"]:
            why = "动态车仅避让"
        elif not sid:
            why = "编号待确认"
        elif matches[sid] > 1:
            why = "同编号关联冲突"
        else:
            why, zone, d = judge(body, restricted, normal, slots, args.margin)
            if why in ("占用禁停区", "越界", "压线", "越出正常停车区", "停车区外"):
                ids.add(sid)
        details.append([car["track"], sid, why, zone, d])
    # 没有车辆轮廓时，只在多帧近距离观测形成一致证据时上报。
    # 同一编号已匹配具体车辆时，由车身几何判定优先，不能让视觉猜测覆盖它。
    kept = {}
    for sid, rec in sorted(data["vis"].items(), key=lambda x: -x[1]["n"]):
        pos = rec["pos"]
        if sid in bound or not pos:
            continue
        cluster = None
        if rec["restricted"] * 3 < rec["near"] * 2:
            cluster = strong_near(rec, restricted, normal, args)
            if cluster:
                pos = cluster[0]
        if any(math.dist(pos, p) < args.cluster for other, p in kept.items() if other != sid):
            details.append(["视觉", sid, "邻近重复候选", "", None])
            continue
        if rec["n"] < args.hits or ("best" in rec and rec["best"] < 0.63 and rec["n"] < 3):
            details.append(["视觉", sid, "编号待确认", "", None])
            continue
        kept[sid] = pos
        why = "仅有贴纸位置，待核实"
        if rec["restricted"] >= args.hits and rec["restricted"] * 3 >= rec["near"] * 2:
            why = "多帧定位在禁停区"
            ids.add(sid)
        elif cluster:
            why = "禁停区内有稳定近距定位，其他读数分散"
            ids.add(sid)
        elif rec["outside"] >= args.hits and rec["outside"] * 3 >= rec["near"] * 2:
            why = "多帧车身伸入通道"
            ids.add(sid)
        details.append(["视觉", sid, why, cluster[1] if cluster else rec["region"], None])
    # 车身关联和近距离结论优先。中距离证据不能抢占已确认的车辆。
    supplements = []
    for sid, rec in data["vis"].items():
        if sid in bound or sid in ids:
            continue
        proof = verify_region(rec, restricted, normal, args)
        if proof:
            pos, region, frames = proof
            supplements.append((-len(frames), -rec.get("best", 0), sid, pos, region, frames))
    for _, _, sid, pos, region, frames in sorted(supplements):
        if len(frames) == 2:
            # 防止邻近车辆在多帧中偶发读错一位，排除同位置更强的其他编号。
            duplicate = False
            for other in ids:
                track = data["vis"].get(other, {}).get("observations", [])
                if len(track) >= 3 and sum(
                    math.dist(pos, p[1:3]) < max(1.5, args.cluster) for p in track
                ) * 2 >= len(track):
                    duplicate = True
                    break
            if duplicate:
                details.append(["复核", sid, "与已确认编号的多数定位重合", region, None])
                continue
        if any(math.dist(pos, p) < args.cluster for other, p in kept.items() if other != sid):
            details.append(["复核", sid, "与已定位车辆重合", region, None])
            continue
        if any(_Rect(*car["box"]).contains(*pos, margin=0.5) for car in data["cars"]):
            details.append(["复核", sid, "与已跟踪车身重合", region, None])
            continue
        if sid in kept:
            details = [d for d in details if not (d[0] == "视觉" and d[1] == sid)]
        kept[sid] = pos
        ids.add(sid)
        details.append(
            ["复核", sid, "禁停区内多帧一致，采图帧 " + ",".join(map(str, frames)), region, None]
        )
    return sorted(ids), details


def estimate(truth, submitted, seconds, bonus=False, speeding=False, excessive=False, hits=0):
    """仅供本地复盘。超速和异常加速度各按整场触发一次估算，碰撞按事件计。"""
    a, b = set(map(str, truth)), set(map(str, submitted))
    c = len(a & b)
    rate = 2 * c / (len(a) + len(b)) if a or b else 1.0
    extra = round(max(0, min(200, 200 - num(seconds))), 2) if bonus else 0
    penalty = 50 * bool(speeding) + 50 * bool(excessive) + 100 * hits
    return {
        "A": len(a),
        "B": len(b),
        "C": c,
        "成功率": round(rate, 6),
        "漏报": sorted(a - b),
        "误报": sorted(b - a),
        "时间附加分": extra,
        "估算扣分": penalty,
        "估算总分": round(max(0, min(1200, 1000 * rate + extra - penalty)), 2),
    }


def match_cameras(msg, frames, front_override=None):
    """按图像 ID 对齐标定。只在无标识时沿用 SDK 数组顺序。"""
    cams = list(getattr(getattr(msg, "sensor", None), "ego_rgb_cams", None) or [])
    frames = list(frames) if frames is not None else []
    by_id = {str(c.id): c for c in cams}
    pairs, choices = [], []
    for i, cf in enumerate(frames):
        image = getattr(cf, "frame", cf if hasattr(cf, "shape") else None)
        shape = getattr(image, "shape", ())
        if len(shape) != 3 or min(shape[:2]) < 16 or shape[2] not in (3, 4):
            continue
        fid = getattr(cf, "id", None)
        cam = by_id.get(str(fid))
        if cam is None and i < len(cams) and (fid is None or (len(cams) == len(frames) == 1)):
            cam = cams[i]
        if cam is not None:
            pairs.append((cam, image))
        key = str(fid if fid is not None else getattr(cam, "id", ""))
        angle = read_number(getattr(cam, "orientation", None), "ori_z")
        angle = abs(math.remainder(angle, 360.0)) if angle is not None else None
        if front_override is not None:
            if key != front_override:
                continue
        elif angle is not None:
            if angle > 30:
                continue
        elif key.lower() not in ("0", "front", "front_camera", "camera_front", "rgb_front", "前视"):
            continue
        rank = (angle if angle is not None else 31, key != "0", i)
        choices.append((rank, key, image))
    if not choices:
        return pairs, None, ""
    _, key, image = min(choices, key=lambda c: c[0])
    return pairs, image, key


class SmoothMotion:
    """仿真专用。使用仿真时间，不在重复帧上累计踏板或目标速度。
    速度差分是事后量，紧急避碰优先；不得裁剪原始信号伪造达标。
    """

    def __init__(self):
        self.t = None
        self.v = self.yaw = self.ref = 0.0
        self.a = self.lateral = self.peak = 0.0
        self.axis = None
        self.last_axis = None
        self.no_rise_until = -1.0
        self.power = self.brake = self.steer = 0.0
        self.elapsed = self.wait = self.gear_elapsed = 0.0
        self.mode = "初始化"
        self.gear = None
        self.hold_until = -1.0
        self.last_print = -1e6
        self.last_note = ""
        self.assist = 0.0

    def apply(self, msg, vc, request, reason, urgent, ramp, events):
        t = num(msg.scene_status.used_time or 0)
        speed = abs(num(msg.main_vehicle.speed or 0))
        yaw = -math.radians(float(msg.pose_gnss.ori_z or 0))
        first = self.t is None
        raw_dt = 0.0 if first else t - self.t
        dt = min(0.10, max(0.0, raw_dt))
        sdk, _, _ = signals(msg)
        if first:
            self.gear = GearMode.DRIVE
            self.ref = speed
            # 支持空挡且确实处于静止状态时，先等待几帧再挂 D。
            planar = math.hypot(
                read_number(msg.pose_gnss, "vel_x") or 0, read_number(msg.pose_gnss, "vel_y") or 0
            )
            if max(speed, planar) < 0.05:
                for name in ("NEUTRAL", "N"):
                    gear = getattr(GearMode, name, None)
                    if gear is not None and gear not in (GearMode.DRIVE, GearMode.REVERSE):
                        self.gear = gear
                        break
        vx = read_number(msg.pose_gnss, "vel_x")
        self.axis = None
        if 0.001 <= raw_dt <= 0.5 and vx is not None and self.last_axis is not None:
            self.axis = (vx - self.last_axis) / raw_dt
        if first or raw_dt >= 0.001:
            self.last_axis = vx
        if 0.001 <= raw_dt <= 0.5:
            self.a = (speed - self.v) / raw_dt
            self.lateral = (
                abs(math.remainder(yaw - self.yaw, 2 * math.pi)) * (speed + self.v) / (2 * raw_dt)
            )
        elif first or raw_dt > 0.5:
            self.a = self.lateral = 0.0
        if first or raw_dt >= 0.001:
            self.t, self.v, self.yaw = t, speed, yaw
        self.elapsed += dt
        self.gear_elapsed += dt
        total = math.hypot(self.a, self.lateral)
        observed = max(total, abs(sdk or 0), abs(self.axis or 0))
        self.peak = max(self.peak, observed)
        if observed > 1.65 or self.a > 0.70:
            self.no_rise_until = t + 0.19
        if observed > 5:
            events.append("加速度绝对值超5，保留原始读数")
        if observed >= 2.75:
            self.hold_until = t + 0.22
        asking_reverse = vc.gear == GearMode.REVERSE
        desired = GearMode.REVERSE if asking_reverse else GearMode.DRIVE
        release = self.gear not in (GearMode.DRIVE, GearMode.REVERSE)
        if release and self.elapsed < 0.25:
            reason = "开场空挡稳定"
        elif self.gear != desired:
            if speed < 0.07 and self.power == 0 and self.gear_elapsed >= 0.22:
                self.gear = desired
                self.gear_elapsed = self.ref = self.wait = 0.0
                reason = "静止换挡"
            else:
                reason = "换挡前减速"
        vc.gear = self.gear
        if not reason and self.gear_elapsed < 0.40 and speed < 0.1:
            reason = "挂挡稳定"
        if raw_dt <= 0 and not first and not urgent:
            events.append("等待仿真时间递增")
            if not reason:
                vc.throttle, vc.brake, vc.steering = self.power, self.brake, self.steer
                return
        want = max(0.0, min(abs(request), AUDIT_INNER_SPEED_CAP))
        if reason or urgent:
            want = 0.0
        if not want:
            self.wait = self.assist = 0.0

        # 低速时逐步释放轻刹。运动时按减速度反馈调整制动压力。
        brake = power = 0.0
        steering = max(-1.0, min(1.0, float(vc.steering)))
        if reason or urgent or want <= 0:
            self.ref = 0.0
            self.mode = reason or "目标速度为零"
            steering = 0.0
            if speed < 0.09:
                brake = 0.018
            else:
                brake = min(0.046, 0.016 + 0.028 * speed)
            if urgent and speed > 0.18:
                # 从低速实跑数据可见，固定 0.45 的制动在 0.46 m/s 也会造成尖峰。
                # 近距急停仍优先减速，按速度和剩余响应量给制动。
                brake = max(brake, min(0.046, 0.024 + 0.038 * speed))
                events.append("紧急避碰优先")
            if urgent and speed <= 0.18:
                brake = min(brake, 0.018)
            if self.a < -0.90 and speed < 0.7:
                brake = min(brake, 0.012 + 0.018 * speed)
        elif self.brake > 0.00001 and speed < 0.15:
            self.mode = "渐松制动"
            self.ref = 0.0
            brake = max(0.0, self.brake - 0.042 * dt)
        else:
            self.mode = "平顺起步" if speed < 0.35 else "巡检"
            # 初期限制期望速度超前量，防止变速器接合后突加速。
            rise = min(ramp, 0.29 if speed < 0.65 else 0.52)
            self.ref = min(speed + 0.32, max(self.ref - 1.1 * dt, min(want, self.ref + rise * dt)))
            if speed < 0.08 and want > 0.05:
                self.wait += dt
            else:
                self.wait = 0.0
            err = self.ref - speed
            if err < -0.12 or speed > want + 0.12:
                brake = min(0.062, 0.055 * max(0.0, speed - min(self.ref, want) - 0.09))
                self.mode = "渐进减速"
            elif err > -0.05:
                # 限制低速给油，起步迟滞时小步越过动力死区，禁止一次跳到大油门。
                if err > 0.12 and self.a < 0.18 and self.power >= 0.0058:
                    self.assist = min(0.017, self.assist + 0.002 * dt)
                elif self.a > 0.5 or err < 0.05:
                    self.assist = max(0.0, self.assist - 0.006 * dt)
                cap = 0.0065 + 0.008 * min(speed, 2.0) + self.assist
                demand = max(0.0, 0.010 * self.ref + 0.044 * err)
                power = min(cap, demand)
                if self.wait > 2.5:
                    self.mode = "低速等待动力响应"
                if self.a > 0.65:
                    power *= max(0.0, (1.30 - self.a) / 0.65)
                if self.lateral > 1.15:
                    power *= max(0.0, (1.9 - self.lateral) / 0.75)
        # 非紧急时双向约束。超过预警阈值时先卸载驱动或制动，冷却后重新爬升。
        if not urgent:
            if self.a < -0.95 and speed > 0.04:
                brake *= max(0.0, (1.90 + self.a) / 0.95)
            if t < self.hold_until:
                power = 0.0
                self.ref = min(self.ref, speed)
                if speed > 0.04:
                    brake = 0.0
                events.append("加速度保护")
            if speed > 0.04 or brake > 0.018:
                brake = min(brake, self.brake + 0.070 * dt, 0.058)
            elif not first:
                brake = min(brake, self.brake + 0.06 * dt)
        if brake > 0 or self.brake > 0.00001:
            power = 0.0
        rate = 0.0035 if speed < 0.3 else 0.0075 if speed < 1.4 else 0.016
        if self.power >= 0.0055:
            rate = min(rate, 0.0033)
        if t < self.no_rise_until:
            rate = 0.0
        if speed > 0.25 and want < speed and self.a > 0:
            power = 0.0
        if urgent:
            brake = min(brake, self.brake + 0.024 + 0.14 * dt)
            if self.a < -1.65:
                brake = min(brake, 0.022)
        elif self.a < -1.65 and speed > 0.04:
            brake = 0.0
        if abs(speed) < 0.2 and self.power >= 0.005 and self.a < 0.1 and abs(steering) > 0.4:
            rate = min(rate, 0.003)
        # 模拟最高制动增益 85，预留滚阻和转弯余量。所有踏板输出都经过此处。
        brake = min(brake, 0.046)
        self.power = min(
            power, self.power + rate * dt, 0.0108 + min(0.005, max(0.0, self.wait - 4.0) * 0.001)
        )
        if self.a > 1.25 or total > 2.4:
            self.power = 0.0
        self.brake = brake
        self.steer += max(-0.85 * dt, min(0.85 * dt, steering - self.steer))
        vc.throttle, vc.brake, vc.steering = self.power, self.brake, self.steer
        if self.mode != self.last_note or t - self.last_print >= 2.0:
            self.last_note, self.last_print = self.mode, t
            print(
                f"[控制] {t:.2f}s {self.mode} v={speed:.3f} 参考={self.ref:.3f} "
                f"油门={self.power:.5f} 刹车={self.brake:.4f} 差分={self.a:+.2f}m/s²",
                flush=True,
            )


def patrol_course(normal, restricted, pose, outer=False):
    """从区域边界推导通道与环线。只在两区近似平行、通道足够宽时启用。"""
    if len(normal) != 1 or len(restricted) != 1:
        return []
    n, r = normal[0], restricted[0]
    if abs(math.sin(n.yaw - r.yaw)) > 0.06:
        return []
    cx, cy = n.local(r.x, r.y)
    direction = 1 if cy > 0 else -1
    gap = abs(cy) - (n.width + r.width) / 2
    lo, hi = cx - r.length / 2, cx + r.length / 2
    if not (3.3 <= gap <= 10 and min(r.length, r.width) > 18 and abs(cx) < 0.3 * r.length):
        return []
    u, v = n.local(float(pose.pos_x), float(pose.pos_y))
    if abs(v) > n.width / 2 + gap + 1.0 or lo + 2 < u < hi - 2:
        return []
    side = 1 if u < cx else -1
    lane = n.width / 2 + gap / 2
    far = abs(cy) + r.width / 2
    left, right = -r.length / 2, r.length / 2
    inset = min(4.2, 0.14 * r.length)
    # 先扫整条通道，向远端转入禁停区，再从北侧折回。软拐角允许连续跟踪。
    pts = [
        (left - 1, lane),
        (0, lane),
        (right - 8, lane),
        (right - inset, lane + 4.5),
        (right - inset, abs(cy)),
        (right - inset, far - 7),
        (right - 8, far - 3.5),
        (0, far - 3.5),
        (left + 8, far - 3.5),
        (left + inset, far - 7),
        (left + inset, abs(cy) + 2),
        (left + 8, abs(cy) - 2),
        (0, abs(cy) - 2),
        (right - 8, abs(cy) - 2),
    ]
    if outer and r.width >= 24 and r.length >= 24:
        pts[5:10] = [
            (right - inset, far - 6.5),
            (right - 7.5, far - 2.2),
            (0, far - 1.8),
            (left + 7.5, far - 2.2),
            (left + inset, far - 6.5),
        ]
    c, s = math.cos(n.yaw), math.sin(n.yaw)

    def world(a, b):
        a, b = cx + side * a, direction * b
        return (n.x + a * c - b * s, n.y + a * s + b * c)

    return [world(a, b) for a, b in pts]


def visual_speed(ratio, approach, cruise):
    """随遮挡率连续收油，给低速制动留出距离。"""
    x = max(0.0, ratio + 0.18 * max(0.0, min(0.20, approach)))
    profile = [
        (0.0, cruise),
        (0.025, min(1.45, cruise)),
        (0.075, min(1.10, cruise)),
        (0.11, min(0.78, cruise)),
        (0.145, min(0.45, cruise)),
        (0.17, min(0.22, cruise)),
        (0.19, 0.0),
    ]
    for (a, va), (b, vb) in zip(profile, profile[1:]):
        if x <= b:
            return va + (vb - va) * (x - a) / (b - a)
    return 0.0


class ParkingAuditController:
    """停车区违规检测。step 每帧返回车辆控制量与可选的提交结果。"""

    def __init__(self, static, reader, folder, args):
        self.static = static
        self.cfg = Config()
        self.pursuit = PurePursuit(self.cfg)
        self.motion = SmoothMotion()
        self.course = None
        self._escape_start = None
        self._last_vis = None
        self._vis_cap = None
        self._escape_steer = 0.0
        self._rr = 0
        self._ocr_count = {}
        self._burst = None
        self._band_seen = {}
        self._focus = None
        self._prefer_front = False
        self._stall = None
        self._visited = set()
        self._missed = set()
        self._repeat_done = False
        self._stalled_until = -1.0
        self._raw_count = 0
        self.buildings = list(static.vla_extension.buildings or [])
        self.regions = list(static.vla_extension.regions or [])
        self.ocr = reader
        self.args, self.folder = args, folder
        self.events = []
        self.round = 1
        self._last_scene = None
        self._epoch = 0
        self._pending = 0
        self.submission = None
        self._vis_ratio = None
        self._bumper = None
        self._target = 0.0
        self._reason = ""
        self._ocr_stop = threading.Event()

        self.restricted = [
            self._region_rect(r) for r in self.regions if r.type.name == "RESTRICTED_PARKING"
        ]
        self.normal = [self._region_rect(r) for r in self.regions if r.type.name == "NORMAL_PARKING"]
        self._rect_by_id = {r.rid: r for r in self.restricted + self.normal}
        self.observed = {r.rid: False for r in self.restricted + self.normal}
        self._region_retry = {}  # 区域被挡后的重试次数
        self._region_points = {}  # 区域 -> 观察点列表（禁停区多个）
        self._region_sub_done = {}  # 区域 -> 已完成观察点下标集合
        self._dwell_until = None  # 观察点驻留扫视截止时刻
        self._blocked_pts = []  # 卡住点：下次规划路径时绕开（不依赖OCR定位）
        self.slots = {}  # PARKING_SLOT 缓存：key -> _Rect
        self.cars = {}  # 障碍物 id -> 车辆记录
        self.vis = {}  # 贴纸编号 -> {n, pos, region}（全图 OCR 视觉检出）
        self._blocked_now = False  # 当前被前方车辆挡住去路（防撞刹停中）
        self.goals = []  # 待巡检观察点
        self._goal = None
        self._goal_path = None
        self._goal_refs = set()

        self._submitted = False
        self._last_used = None
        self._stuck_start = None
        self._reverse_until = None
        self._tick = 0
        self._dbg_dir = folder / "images" if args.images else None
        self._dbg_saved = 0

        # OCR 放到独立线程：单张 640x480 识别要几百毫秒，放控制回路里会把
        # 整个仿真帧率拖垮（巡检车会一顿一顿地走）。
        self._ocr_q = queue.Queue(maxsize=2) if self.ocr is not None else None
        self._ocr_out = []
        self._ocr_lock = threading.Lock()
        if self.ocr is not None:
            self.worker = threading.Thread(target=self._ocr_loop, daemon=True)
            self.worker.start()

        print(
            f"[巡检] 初始化 任务二 禁停区={len(self.restricted)} "
            f"正常区={len(self.normal)} 车位障碍={len(self.slots)} "
            f"OCR={'RapidOCR' if self.ocr is not None else '未安装'} "
            f"巡航={self.args.speed}m/s 油门上={AUDIT_THROTTLE_CAP}"
        )
        for r in self.restricted + self.normal:
            print(
                f"[巡检] 区域 {r.rid} {r.kind} 中心=({r.x:.1f},{r.y:.1f}) "
                f"尺寸={r.length:.1f}x{r.width:.1f} "
                f"yaw={math.degrees(r.yaw):.1f}°"
            )

    # ---------- 6.1 静态几何 ----------

    @staticmethod
    def _region_rect(r):
        """RegionInfo → _Rect。ori_z 与 BuildingInfo 同约定（长边沿局部 x）。"""
        return _Rect(
            float(r.pos_x),
            float(r.pos_y),
            -math.radians(float(getattr(r, "ori_z", 0.0) or 0.0)),
            float(r.length or 0.0) or 1.0,
            float(r.width or 0.0) or 1.0,
            r.type.name,
            str(r.id),
        )

    def _sync_slots(self, msg):
        """缓存违规检测场景的 PARKING_SLOT，保留本场景原有角度约定。"""
        for ob in msg.obstacles or []:
            if ob.type.name != "PARKING_SLOT":
                continue
            try:
                x, y = float(ob.pos_x), float(ob.pos_y)
            except (TypeError, ValueError):
                continue
            key = (round(x * 10), round(y * 10))
            if key in self.slots:
                continue
            ori = float(getattr(ob, "ori_z", 0.0) or 0.0)
            length = float(getattr(ob, "length", 0.0) or 0.0) or PARK_DEFAULT_LEN
            width = float(getattr(ob, "width", 0.0) or 0.0) or PARK_DEFAULT_WID
            # 违规检测场景沿用原角度转换。
            yaw = math.radians(self.args.slot_offset - ori)
            rect = _Rect(x, y, yaw, max(length, width), min(length, width), "slot", f"{key}")
            self.slots[key] = rect
            print(
                f"[巡检] 车位 ({x:.1f},{y:.1f}) 尺寸={rect.length:.1f}x{rect.width:.1f} ori={ori:.0f}°"
            )

    # ---------- 6.2 车辆跟踪与贴纸 OCR ----------

    def _update_cars(self, msg):
        for ob in msg.obstacles or []:
            tn = ob.type.name
            if tn not in _AUDIT_CAR_TYPES:
                continue
            try:
                ox, oy = float(ob.pos_x), float(ob.pos_y)
            except (TypeError, ValueError):
                continue
            car = self.cars.get(ob.id)
            if car is None:
                car = {
                    "x": ox,
                    "y": oy,
                    "yaw": -math.radians(float(ob.ori_z or 0.0)),
                    "len": float(ob.length or 0.0) or 4.6,
                    "wid": float(ob.width or 0.0) or 1.85,
                    "first": (ox, oy),
                    "dynamic": tn == "DYNAMIC",
                    "votes": {},
                    "raw": {},
                    "last_ocr": 0.0,
                    "visits": 0,
                    "type": tn,
                    "extra": getattr(ob, "extra_info", None) or "",
                }
                self.cars[ob.id] = car
                print(
                    f"[巡检] 车辆 id={ob.id} {tn} pos=({ox:.1f},{oy:.1f}) "
                    f"ori={float(ob.ori_z or 0):.0f}° "
                    f"size={car['len']:.1f}x{car['wid']:.1f} "
                    f"extra={car['extra']!r}"
                )
            car["seen"] = self.seq
            car["x"], car["y"] = ox, oy
            car["yaw"] = -math.radians(float(ob.ori_z or 0))
            if not car["dynamic"]:
                moved = math.hypot(ox - car["first"][0], oy - car["first"][1])
                if tn == "DYNAMIC" or moved > AUDIT_DYNAMIC_MOVE:
                    car["dynamic"] = True
                    # 保留历史票以抑制视觉分支重复上报，动态车不会入选。
                    print(f"[巡检] id={ob.id} 判为动态车（位移 {moved:.1f}m），仅避让")

    @staticmethod
    def _cam_K(cam):
        """取 (fx, fy, cx, cy)；内参缺失时按 fov 反算。"""
        k = [float(v) for v in (getattr(cam, "intrinsic_matrix", None) or [])]
        if len(k) >= 9:
            if abs(k[6]) > 1e-6 or abs(k[7]) > 1e-6:  # 列优先存储
                k = [k[0], k[3], k[6], k[1], k[4], k[7], k[2], k[5], k[8]]
            fx, fy, cx0, cy0 = k[0], k[4], k[2], k[5]
            if fx > 1.0 and fy > 1.0:
                return fx, fy, cx0, cy0
        w = float(getattr(cam, "image_width", 640) or 640)
        fov = float(getattr(cam, "fov", 120.0) or 120.0)
        fx = (w / 2.0) / math.tan(math.radians(fov) / 2.0)
        return fx, fx, w / 2.0, float(getattr(cam, "image_height", 480) or 480) / 2.0

    @staticmethod
    def _project(cam, K, ego, px, py, pz):
        """世界点 → 该相机像素坐标；在相机后方返回 None。

        自车系：x 前、y 左、z 上；ori_z 与 pose 同约定（航向 = -ori_z）。
        相机光轴为相机系 +x，u 向右增大、v 向下增大。
        """
        ex, ey, ez, yaw = ego
        dx, dy, dz = px - ex, py - ey, pz - ez
        c, s = math.cos(yaw), math.sin(yaw)
        lx = dx * c + dy * s  # 前向分量
        ly = -dx * s + dy * c  # 左向分量
        cam_yaw = -math.radians(float(cam.orientation.ori_z or 0.0))
        rx0 = lx - float(cam.position.x)
        ry0 = ly - float(cam.position.y)
        cc, ss = math.cos(cam_yaw), math.sin(cam_yaw)
        rx = rx0 * cc + ry0 * ss
        ry = -rx0 * ss + ry0 * cc
        rz = dz - float(cam.position.z)
        if rx <= 0.3:
            return None
        fx, fy, cx0, cy0 = K
        return cx0 - fx * ry / rx, cy0 - fy * rz / rx, rx

    def _sticker_of(self, car):
        return winning(car["votes"], self.args.hits)

    def snapshot(self):
        return {
            "zones": [pack(z) for z in self.normal + self.restricted],
            "slots": [pack(z) for z in self.slots.values()],
            "cars": [
                {
                    "track": str(key),
                    "box": [c["x"], c["y"], c["yaw"], c["len"], c["wid"]],
                    "dynamic": c["dynamic"],
                    "votes": dict(c["votes"]),
                }
                for key, c in self.cars.items()
            ],
            "vis": {s: dict(rec) for s, rec in self.vis.items()},
        }

    def close(self):
        self._ocr_stop.set()
        if self._ocr_q is not None:
            try:
                self._ocr_q.put_nowait(None)
            except queue.Full:
                pass
            self.worker.join()

    def _panel_read(self, img):
        """辅助读小贴纸。仅在旧版 RapidOCR 提供文字行识别接口时启用。"""
        rec = getattr(self.ocr, "text_rec", None)
        if not callable(rec):
            return []
        h, w = img.shape[:2]
        top = int(0.38 * h)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        _, bw = cv2.threshold(gray[top:], 195, 255, cv2.THRESH_BINARY)
        contours = cv2.findContours(bw, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        tiles = []
        for contour in contours:
            x, y, dx, dy = cv2.boundingRect(contour)
            y += top
            if not (20 <= dx <= w * 0.38 and 8 <= dy <= h * 0.23 and 1.5 <= dx / dy <= 5.3):
                continue
            if cv2.contourArea(contour) < 0.6 * dx * dy:
                continue
            crop = gray[y : y + dy, x : x + dx]
            if not 0.045 < float((crop < 125).mean()) < 0.48:
                continue
            pts = cv2.findNonZero((crop < 130).astype("uint8"))
            if pts is None:
                continue
            u, v, tw, th = cv2.boundingRect(pts)
            if tw < 0.42 * dx or th < 0.35 * dy or tw / th < 1.45:
                continue
            patch = img[
                y + max(v - 1, 0) : y + min(dy, v + th + 2),
                x + max(u - 2, 0) : x + min(dx, u + tw + 2),
                :3,
            ]
            box = [(x + u, y + v), (x + u + tw, y + v), (x + u + tw, y + v + th), (x + u, y + v + th)]
            tiles.append((tw * th, box, patch))
        best = sorted(tiles, key=lambda x: -x[0])[:4]
        if not best:
            return []
        try:
            results, _ = rec(
                [
                    cv2.resize(
                        im,
                        (max(48, round(48 * im.shape[1] / im.shape[0])), 48),
                        interpolation=cv2.INTER_CUBIC,
                    )
                    for _, _, im in best
                ]
            )
            return [
                (str(item[0]), float(item[1]), box)
                for (_, box, _), item in zip(best, results)
                if float(item[1]) >= max(0.69, self.args.conf) and _parse_sticker(str(item[0]))
            ]
        except (TypeError, AttributeError, IndexError, ValueError):
            return []

    def _ocr_loop(self):
        while not self._ocr_stop.is_set():
            job = self._ocr_q.get()
            if job is None:
                return
            epoch, seq, img, meta, projections, offset = job
            if epoch != self._epoch:
                continue
            boxes, error = [], None
            try:
                # 交替全图与地平线下方放大图，所有文字框转换回原相机坐标。
                ox, oy = offset
                sx = sy = 1.0
                if meta[4] == "focus" and offset == (0, 0):
                    # 只处理新采图帧，按上次小贴纸的位置放大周边，并恢复到原图坐标。
                    hh, ww = img.shape[:2]
                    u, v = meta[6]
                    tw, th = max(1, int(ww * 0.46)), max(1, int(hh * 0.38))
                    ox = max(0, min(ww - tw, round(ww * u - tw / 2)))
                    oy = max(0, min(hh - th, round(hh * v - th / 2)))
                    nw = min(1024, tw * 3)
                    nh = max(1, round(th * nw / tw))
                    sx, sy = nw / tw, nh / th
                    img = cv2.resize(
                        img[oy : oy + th, ox : ox + tw], (nw, nh), interpolation=cv2.INTER_CUBIC
                    )
                elif len(meta) > 4 and meta[4] == "band" and offset == (0, 0):
                    hh, ww = img.shape[:2]
                    oy = int(hh * 0.36)
                    crop = img[oy : int(hh * 0.93)]
                    nw = int(min(1280, ww * 1.7))
                    nh = round(nw * crop.shape[0] / ww)
                    sx, sy = nw / ww, nh / crop.shape[0]
                    img = cv2.resize(crop, (nw, nh), interpolation=cv2.INTER_CUBIC)
                result = self.ocr(img)
                if hasattr(result, "txts"):
                    result = (
                        [] if result.txts is None else zip(result.boxes, result.txts, result.scores)
                    )
                elif isinstance(result, tuple):
                    result = result[0]
                for box, txt, sc in [] if result is None else result:
                    if txt and float(sc) >= self.args.conf:
                        pts = [(float(x) / sx + ox, float(y) / sy + oy) for x, y in box]
                        if len(pts) == 4:
                            boxes.append((txt.strip(), float(sc), pts))
                if offset == (0, 0):
                    for txt, sc, box in self._panel_read(meta[3]):
                        cx = sum(pt[0] for pt in box) / 4
                        cy = sum(pt[1] for pt in box) / 4
                        prev = next(
                            (
                                i
                                for i, (old, score, b) in enumerate(boxes)
                                if min(q[0] for q in b) <= cx <= max(q[0] for q in b)
                                and min(q[1] for q in b) <= cy <= max(q[1] for q in b)
                            ),
                            None,
                        )
                        if prev is None:
                            boxes.append((txt, sc, box))
                        elif sc > boxes[prev][1] or not _parse_sticker(boxes[prev][0]):
                            boxes[prev] = (txt, sc, box)
            except Exception as exc:
                error = str(exc)
            with self._ocr_lock:
                self._ocr_out.append((epoch, seq, meta, projections, boxes, error))

    def _choose_camera(self, pairs, msg):
        # 在禁停区让前视与其余各方向交替。定点补读最多连续占用一次处理机会。
        p = msg.pose_gnss
        inside = any(z.contains(p.pos_x, p.pos_y, 1.0) for z in self.restricted)
        front = next((pair for pair in pairs if str(pair[0].id) == str(self.front_id)), None)
        sides = [pair for pair in pairs if str(pair[0].id) != str(self.front_id)]
        if self._focus and self._last_used > self._focus["until"]:
            self._focus = None
        if self._focus and self._last_used >= self._focus["next"] and not self._prefer_front:
            task = self._focus
            selected = next((pair for pair in pairs if str(pair[0].id) == task["cam"]), None)
            if selected:
                task["next"] = self._last_used + 0.26
                task["remaining"] -= 1
                if not task["remaining"]:
                    self._focus = None
                self._prefer_front = True
                self._burst = None
                return selected[0], selected[1], task["uv"] if task["remaining"] % 2 == 0 else None
        if self._burst and self.seq - self._burst[1] < 18 and not self._prefer_front:
            selected = next((pair for pair in pairs if str(pair[0].id) == self._burst[0]), None)
            self._burst = None
            if selected:
                self._prefer_front = True
                return selected[0], selected[1], None
        self._burst = None
        if inside and front and sides and not self._prefer_front:
            self._prefer_front = True
            return front[0], front[1], None
        pool = sides if inside and front and sides else pairs
        cam, img = pool[self._rr % len(pool)]
        self._rr += 1
        self._prefer_front = False
        return cam, img, None

    def _scan(self, msg, frames):
        if self._ocr_q is None or self._ocr_q.full():
            return
        pairs = self._pairs
        if not pairs:
            return
        cam, image, focus = self._choose_camera(pairs, msg)
        p = msg.pose_gnss
        ego = (
            num(p.pos_x),
            num(p.pos_y),
            float(getattr(p, "pos_z", 0) or 0),
            -math.radians(float(p.ori_z or 0)),
        )
        K = self._cam_K(cam)
        projections = []
        h, w = image.shape[:2]
        for key, car in self.cars.items():
            if car.get("seen") != self.seq:
                continue
            hit = self._project(cam, K, ego, car["x"], car["y"], ego[2] + 0.85)
            if not hit:
                continue
            u, v, depth = hit
            if 0 <= u < w and 0 <= v < h and 1.0 < depth < AUDIT_READ_RANGE:
                projections.append(
                    (key, u, v, max(20, K[0] * 1.7 / depth), max(14, K[1] * 1.1 / depth))
                )
        image = image.copy()
        cid = str(cam.id)
        count = self._band_seen.get(cid, 0)
        self._band_seen[cid] = count + 1
        mode = "band" if count % 2 == 1 else "full"
        if focus is not None:
            mode = "focus"
        meta = (cam, K, ego, image, mode, self._last_used, focus)
        self._pending += 1
        self._ocr_q.put_nowait((self._epoch, self.seq, image, meta, projections, (0, 0)))
        # 只在队列有空位时补读尚未确认的车辆。
        for key, u, v, du, dv in projections:
            if self._ocr_q.full():
                break
            car = self.cars[key]
            if (
                car["dynamic"]
                or self._sticker_of(car)
                or self._last_used - car["last_ocr"] < AUDIT_OCR_COOLDOWN
            ):
                continue
            x0, y0 = max(0, int(u - du * 1.5)), max(0, int(v - dv * 1.5))
            crop = image[y0 : int(v + dv * 1.5), x0 : int(u + du * 1.5)]
            if crop.size:
                self._ocr_q.put_nowait(
                    (self._epoch, self.seq, crop.copy(), meta, projections, (x0, y0))
                )
                self._pending += 1
                car["last_ocr"] = self._last_used
                break

    def _drain_ocr(self):
        with self._ocr_lock:
            out, self._ocr_out = self._ocr_out, []
        for epoch, seq, meta, projections, boxes, error in out:
            if epoch != self._epoch:
                continue
            self._pending = max(0, self._pending - 1)
            cid = str(meta[0].id)
            self._raw_count += 1
            self._ocr_count[cid] = self._ocr_count.get(cid, 0) + 1
            if self._dbg_dir is not None and self._raw_count % 9 == 1 and self._raw_count < 810:
                # 保存有限数量的诊断图，下一轮可以区分看不到、读错和判错。
                try:
                    self._dbg_dir.mkdir(exist_ok=True, parents=True)
                    path = self._dbg_dir / f"frame_{seq:05d}_{self._raw_count:04d}.jpg"
                    ok, blob = cv2.imencode(".jpg", meta[3], [cv2.IMWRITE_JPEG_QUALITY, 88])
                    if ok:
                        path.write_bytes(blob.tobytes())
                        self.events.append(["采样图", seq, cid, path.name])
                except (OSError, ValueError, cv2.error):
                    pass
            if error:
                self.events.append(["OCR错误", error])
                print("[OCR]", error)
            for txt, sc, box in sorted(boxes, key=lambda x: -x[1]):
                sid = _parse_sticker(txt)
                if not sid:
                    continue
                u = sum(p[0] for p in box) / 4
                v = sum(p[1] for p in box) / 4
                candidates = []
                for key, x, y, du, dv in projections:
                    d = math.hypot((u - x) / du, (v - y) / dv)
                    if d < 1.15:
                        candidates.append((d, key))
                candidates.sort(key=lambda t: t[0])
                link = None
                if candidates:
                    if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < 0.18:
                        self.events.append([seq, sid, "相邻车辆关联不明"])
                        continue
                    key = candidates[0][1]
                    car = self.cars.get(key)
                    if not car or car["dynamic"] or car.get("voted") == seq:
                        continue
                    car["voted"] = seq
                    car["votes"][sid] = car["votes"].get(sid, 0) + 1
                    link = str(key)
                rec = self.vis.setdefault(
                    sid,
                    {
                        "n": 0,
                        "near": 0,
                        "restricted": 0,
                        "outside": 0,
                        "pos": None,
                        "region": None,
                        "dist": 1e9,
                        "seq": -1,
                    },
                )
                if rec["seq"] == seq:
                    continue
                rec["seq"] = seq
                rec["n"] += 1
                if rec["n"] == 1:
                    self._burst = (cid, self.seq)
                rec["best"] = max(rec.get("best", 0.0), round(sc, 3))
                hit = self._backproject(meta, u, max(p[1] for p in box), self.args.height)
                proof = "未定位"
                if link is None and observe_plate(rec, seq, meta[2], hit, sc, txt, sid, cid, meta[4]):
                    proof = "中距离，待多帧复核"
                    if verify_region(rec, self.restricted, self.normal, self.args):
                        proof = "中距离禁停区证据一致"
                    elif rec["n"] == 2 and self._burst is None:
                        # 再读一次原相机，正常轮询随后恢复。
                        self._burst = (cid, self.seq)
                if hit and math.dist(hit[:2], meta[2][:2]) < AUDIT_JUDGE_DIST:
                    x, y, d = hit
                    rec["near"] += 1
                    if d < rec["dist"]:
                        rec.update(dist=d, pos=(x, y), region=self._region_of(x, y))
                    proof = "位置待核实"
                    if any(r.contains(x, y, -self.args.inset) for r in self.restricted):
                        rec["restricted"] += 1
                        proof = "禁停区内"
                    elif self._in_aisle(meta, box, x, y, d):
                        rec["outside"] += 1
                        proof = "车身伸入通道"
                self.events.append(
                    [
                        seq,
                        cid,
                        txt,
                        round(sc, 3),
                        sid,
                        link,
                        proof,
                        hit,
                        meta[4],
                        round(self._last_used - meta[5], 3),
                    ]
                )
                if (
                    link is None
                    and hit
                    and sc >= 0.60
                    and rec["n"] <= 4
                    and rec["restricted"] < self.args.hits
                    and any(z.contains(*hit[:2], -2.0) for z in self.restricted)
                    and math.dist(hit[:2], meta[2][:2]) <= 18
                    and not rec.get("rescanned")
                    and (self._focus is None or self._focus["until"] < self._last_used)
                    and getattr(meta[3], "shape", None) is not None
                ):
                    h, w = meta[3].shape[:2]
                    self._focus = {
                        "cam": cid,
                        "uv": (u / w, v / h),
                        "until": self._last_used + 2.2,
                        "remaining": 3,
                        "next": self._last_used,
                    }
                    rec["rescanned"] = True
                    self.events.append(["贴纸补拍", sid, cid, seq])
                if rec["n"] <= 3:
                    self._save_vis_crop(sid, meta, box)

    def _in_aisle(self, meta, box, x, y, dist):
        """只在近处、水平相机、平地和 V7 场地配色下估计车身底沿。"""
        if dist > 8 or not any(z.contains(x, y, 3.5) for z in self.normal):
            return False
        img = meta[3]
        h, w = img.shape[:2]
        u = int(sum(p[0] for p in box) / 4)
        top = max(0, int(max(p[1] for p in box)))
        strip = img[top:, max(0, u - 8) : min(w, u + 9)]
        if strip.size == 0:
            return False
        hsv = cv2.cvtColor(strip, cv2.COLOR_BGR2HSV)
        H, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        mask = ((V < 80) | ((S > 90) & ((H < 10) | (H > 45)))).mean(axis=1)
        last, count = -1, 0
        for i, m in enumerate(mask):
            if i - last > 8:
                break
            if m > 0.45:
                last, count = i, count + 1
        if count < 6 or top + last >= h - 4:
            return False
        contact = self._backproject(meta, u, top + last, 0.0)
        if not contact or abs(contact[2] - dist) > 2.5:
            return False
        px, py, _ = contact
        return not any(z.contains(px, py, 0.45) for z in self.normal + self.restricted) and any(
            z.contains(px, py, 3.5) for z in self.normal
        )

    @staticmethod
    def _backproject(meta, u, v, height=0.85):
        """贴纸像素 → 世界坐标。平地假设：贴纸离地 height，相机水平安装。

        由 cy0 - v = fy*rz/rx 与 rz = height - z_cam 得 rx；
        再由 cx0 - u = fx*ry/rx 得 ry，旋回世界系。
        """
        cam, K, ego = meta[0], meta[1], meta[2]
        fx, fy, cx0, cy0 = K
        z_cam = float(cam.position.z)
        if v <= cy0 + 3.0:  # 在地平线附近/上方，无法稳定反投影
            return None
        rx = (z_cam - height) * fy / (v - cy0)
        if rx <= 0.5 or rx > 80.0:
            return None
        ry = (cx0 - u) * rx / fx
        cam_yaw = -math.radians(float(cam.orientation.ori_z or 0.0))
        cc, ss = math.cos(cam_yaw), math.sin(cam_yaw)
        lx = rx * cc - ry * ss + float(cam.position.x)
        ly = rx * ss + ry * cc + float(cam.position.y)
        ex, ey, _ez, yaw = ego
        return (
            ex + lx * math.cos(yaw) - ly * math.sin(yaw),
            ey + lx * math.sin(yaw) + ly * math.cos(yaw),
            rx,
        )

    def _region_of(self, x, y, margin=0.0):
        for r in self.restricted:
            if r.contains(x, y, margin):
                return "RESTRICTED"
        for r in self.normal:
            if r.contains(x, y, margin):
                return "NORMAL"
        return None

    def _save_vis_crop(self, sid, meta, box):
        """存贴纸局部放大图，便于离线确认识别是否正确。"""
        if self._dbg_dir is None or self._dbg_saved >= 60:
            return
        img = meta[3] if len(meta) > 3 else None
        if img is None:
            return
        try:
            self._dbg_dir.mkdir(parents=True, exist_ok=True)
            xs = [p[0] for p in box]
            ys = [p[1] for p in box]
            x0 = max(0, int(min(xs)) - 15)
            x1 = min(img.shape[1], int(max(xs)) + 15)
            y0 = max(0, int(min(ys)) - 25)
            y1 = min(img.shape[0], int(max(ys)) + 25)
            crop = img[y0:y1, x0:x1]
            if crop.size == 0:
                return
            big = cv2.resize(crop, None, fx=5, fy=5, interpolation=cv2.INTER_CUBIC)
            ok, blob = cv2.imencode(".png", big)
            if ok:
                (self._dbg_dir / f"sticker_{sid}_{self._dbg_saved:02d}.png").write_bytes(blob.tobytes())
            self._dbg_saved += 1
        except Exception:
            pass

    # ---------- 6.3 巡检点规划 ----------

    def _point_free(self, px, py, msg):
        for b in self.buildings:
            if building_margin(b, px, py)[0] < AUDIT_CLEAR_BUILDING:
                return False
        for car in self.cars.values():
            if math.hypot(car["x"] - px, car["y"] - py) < AUDIT_CLEAR_CAR:
                return False
        # 正常车位区内部不进：里面全是停好的车，开进去必撞（碰撞-100）。
        # 只沿区域外通道观察；禁停区是划线平地，允许进入（靠视觉防撞）。
        for rect in self.normal:
            if rect.contains(px, py, 0.4):
                return False
        return True

    def _viewpoint(self, center, msg):
        """在目标附近找一个空闲观察点：环形搜索，优先靠自车这一侧。"""
        cx, cy = center
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        ring = []
        for radius in (AUDIT_VIEW_DIST, *AUDIT_VIEW_RETRY):
            for k in range(12):
                ang = k * math.pi / 6.0
                ring.append((radius, ang))
        ring.sort(
            key=lambda ra: (
                math.hypot(cx + ra[0] * math.cos(ra[1]) - x, cy + ra[0] * math.sin(ra[1]) - y)
                + (
                    300.0
                    if math.hypot(cx + ra[0] * math.cos(ra[1]) - x, cy + ra[0] * math.sin(ra[1]) - y)
                    < 4.0
                    else 0.0
                )
            )
        )  # 太近的点等于原地不动，排到最后
        for radius, ang in ring:
            px = cx + radius * math.cos(ang)
            py = cy + radius * math.sin(ang)
            if self._point_free(px, py, msg):
                return px, py
        return None

    def _make_region_points(self, rect, msg):
        """禁停区选择四个观察点，正常区在外侧巡检。"""
        if rect.kind == "RESTRICTED_PARKING":
            hl, hw = rect.length / 2, rect.width / 2
            c, s = math.cos(rect.yaw), math.sin(rect.yaw)
            pts = []
            for fa, fl in [(-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5), (0.5, 0.5)]:
                a, l = fa * hl, fl * hw
                pts.append((rect.x + a * c - l * s, rect.y + a * s + l * c))
            return pts
        # 沿正常区外侧扫描，避免直接驶入车位排。
        c, s = math.cos(rect.yaw), math.sin(rect.yaw)
        x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        offsets = [-0.30, 0.30] if rect.length > 15 else [0]
        pts = []
        for f in offsets:
            a = f * rect.length
            options = [
                (rect.x + a * c - l * s, rect.y + a * s + l * c)
                for l in (rect.width / 2 + 4, -rect.width / 2 - 4)
            ]
            valid = [p for p in options if self._point_free(*p, msg)]
            if valid:
                pts.append(min(valid, key=lambda p: math.dist(p, (x, y))))
        p = self._viewpoint((rect.x, rect.y), msg) if not pts else None
        return pts or ([p] if p else [])

    def _course_goals(self, msg, used):
        if self.course is None:
            self.course = patrol_course(self.normal, self.restricted, msg.pose_gnss, outer=True)
            if self.course and not all(
                self._point_free(a[0] + (b[0] - a[0]) * k / 6, a[1] + (b[1] - a[1]) * k / 6, msg)
                for a, b in zip(self.course[4:10], self.course[5:11])
                for k in range(7)
            ):
                self.course = patrol_course(self.normal, self.restricted, msg.pose_gnss)
            if self.course:
                self.goals = [
                    dict(x=x, y=y, kind="pass", ref=str(i + 1), t0=used)
                    for i, (x, y) in enumerate(self.course)
                ]
                self.events.append(["巡检路线", self.course])
                print("[巡检] 通道优先", self.course, flush=True)
        if not self.course:
            return False
        x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        # 绕障后仍会经过原观察点，按真实位置登记，避免再次折返。
        if self._front is not None:
            for ref in list(self._missed):
                if math.dist((x, y), self.course[int(ref) - 1]) < 2.25:
                    self._visited.add(ref)
                    self._missed.remove(ref)
                    self.events.append(["绕行后到达", ref])
        if self._goal and self._reverse_until is None and self._front is not None:
            g = self._goal
            d = math.hypot(x - g["x"], y - g["y"])
            if d < g.get("best", 1e6) - 0.3:
                g.update(best=d, progress=used)
            timeout = max(18.0, g.get("start_dist", 10.0) * 1.4 + 10.0)
            if used - g.get("progress", 0) < 1.5 and d < 6.0 and self.force - used > 8.0:
                timeout += 4.0
            if d < 2.25 or used - g["t0"] > timeout:
                if d < 2.25:
                    self._visited.add(g["ref"])
                    self._missed.discard(g["ref"])
                else:
                    self._missed.add(g["ref"])
                self.events.append(["通过" if d < 2.25 else "绕开超时点", g["ref"], round(d, 2)])
                self._goal = None
        if self._goal is None and not self.goals and self._missed and not self._repeat_done:
            self._repeat_done = True
            left = self.force - used - 6.0
            for ref in sorted(self._missed, key=lambda k: math.dist((x, y), self.course[int(k) - 1])):
                a, b = self.course[int(ref) - 1]
                distance = math.hypot(a - x, b - y)
                if left > distance / 0.7 + 3 and self._point_free(a, b, msg):
                    self.goals.append(dict(x=a, y=b, kind="pass", ref=ref, t0=used))
                    self.events.append(["复查跳过的巡检点", ref])
                    break
        if self._goal is None and self.goals:
            self._goal = self.goals.pop(0)
            g = self._goal
            g["t0"] = used
            g["start_dist"] = math.hypot(x - g["x"], y - g["y"])
            self.leg_origin = x, y
            self._goal_path = None
            self._stuck_start = None
        if self._goal is None:
            self.observed = dict.fromkeys(self.observed, True)
        return True

    def _course_steer(self, x, y, yaw, speed):
        """在当前折线上取前视点，提前过弯，降低满舵时间。"""
        g = self._goal
        pts = [self.leg_origin, (g["x"], g["y"])]
        pts += [(o["x"], o["y"]) for o in self.goals[:2]]
        ax, ay = pts[0]
        dx, dy = pts[1][0] - ax, pts[1][1] - ay
        k = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / max(0.01, dx * dx + dy * dy)))
        px, py = ax + k * dx, ay + k * dy
        look = 3.9 + min(1.4, abs(speed) * 0.65)
        for nx, ny in pts[1:]:
            length = math.hypot(nx - px, ny - py)
            if length > look:
                px += look * (nx - px) / length
                py += look * (ny - py) / length
                break
            px, py = nx, ny
            look -= length
        err = math.remainder(math.atan2(py - y, px - x) - yaw, 2 * math.pi)
        turn = (
            2
            * math.sin(max(-math.pi / 2, min(math.pi / 2, err)))
            / max(2.8, math.hypot(px - x, py - y))
        )
        return max(-0.78, min(0.78, -turn / 0.30))

    def _retreat(self, msg, vc, used, x, y):
        """后视持续可用才允许退让。按实际位移结束，换挡等待时间不计入后退距离。"""
        if self._reverse_until is None:
            return False
        dist = math.dist((x, y), self._retreat_from)
        if used >= self._reverse_until or dist >= 1.65 or not self._rear_clear(msg):
            self._reverse_until = None
            self._stuck_start = None
            self.stop_reason = "退让结束"
            self._target = 0.0
            self._goal_path = None
            self._escape_start = (x, y) if dist >= 0.25 else None
            self.events.append(["退让距离", round(dist, 2)])
            return True
        vc.gear = GearMode.REVERSE
        vc.steering = -0.33 * self._escape_steer
        self._target = -min(0.65, max(0.16, 1.6 - dist))
        return True

    def _refresh_goals(self, msg, used):
        if self._course_goals(msg, used):
            return
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)

        # 区域巡检：禁停区拆成多个观察点逐个驻留扫视；不再用「进入观察范围
        # 就标完成」（那会让车蹭到区域边缘就收工，漏掉区域深处的违规车）
        for rid, done in self.observed.items():
            if done:
                continue
            rect = self._rect_by_id.get(rid)
            if rect is None:
                self.observed[rid] = True
                continue
            # 正常区也要巡检，单凭区域名称不判违规。
            if rid not in self._region_points:
                self._region_points[rid] = self._make_region_points(rect, msg)
                self._region_sub_done[rid] = set()
            pts = self._region_points[rid]
            for i, (px, py) in enumerate(pts):
                if i in self._region_sub_done[rid]:
                    continue
                if ("region", rid, i) in self._goal_refs:
                    continue
                self.goals.append(
                    {"x": px, "y": py, "kind": "region", "ref": rid, "sub": i, "t0": used}
                )
                self._goal_refs.add(("region", rid, i))
            if len(self._region_sub_done[rid]) >= len(pts):
                self.observed[rid] = True
                print(f"[巡检] 区域 {rid} 全部{len(pts)}个观察点巡检完成")

        # 车辆巡检点：没读到贴纸的静态车
        for cid, car in self.cars.items():
            if car["dynamic"] or self._sticker_of(car):
                continue
            if car["visits"] >= 3:
                continue
            if ("car", cid) in self._goal_refs:
                continue
            p = self._viewpoint((car["x"], car["y"]), msg)
            if p is None:
                continue
            self.goals.append({"x": p[0], "y": p[1], "kind": "car", "ref": cid, "t0": used})
            self._goal_refs.add(("car", cid))

        # 丢弃已失效的观察点（车已读到贴纸 / 已判动态）
        keep = []
        for g in self.goals:
            if g["kind"] == "car":
                car = self.cars.get(g["ref"])
                if car is None or car["dynamic"] or self._sticker_of(car):
                    self._goal_refs.discard(("car", g["ref"]))
                    continue
            keep.append(g)
        self.goals = keep

        if self._goal is None and self.goals:
            # 优先走访禁停区，同类目标优先最近点。
            def _pri(g):
                rect = self._rect_by_id.get(g["ref"])
                rest = rect is not None and rect.kind == "RESTRICTED_PARKING"
                return (0 if rest else 1, math.hypot(g["x"] - x, g["y"] - y))

            best = min(self.goals, key=_pri)
            self.goals.remove(best)
            self._goal = best
            best["t0"] = used  # 计时从「出发」算，否则排队久的点一出发就超时
            self._goal_path = None
            self.pursuit.reset()
            print(
                f"[巡检] 前往观察点 ({best['x']:.1f},{best['y']:.1f}) "
                f"{best['kind']}={best['ref']} "
                f"距离={math.hypot(best['x'] - x, best['y'] - y):.1f}m"
            )

    def _finish_goal(self, msg, dist, forced=False):
        goal, self._goal, self._goal_path = self._goal, None, None
        if goal is None:
            return
        if goal["kind"] == "region":
            rid = goal["ref"]
            sub = goal.get("sub", 0)
            self._goal_refs.discard(("region", rid, sub))
            if forced:
                # 被挡路车堵在半路 = 没真正观察到，不能算完成。
                # 换绕障路径再来，重试几次仍进不去才放弃该点（防死循环）。
                n = self._region_retry.get((rid, sub), 0) + 1
                self._region_retry[(rid, sub)] = n
                if n < 2:
                    print(f"[巡检] 区域 {rid} 点{sub} 被阻挡，换绕障路径重试（第{n}次）")
                    return
                print(f"[巡检] 区域 {rid} 点{sub} 重试{n}次仍进不去，放弃该点")
            self._region_sub_done[rid].add(sub)
            print(f"[巡检] 区域 {rid} 点{sub} 巡检完成（{dist:.1f}m）")
        else:
            cid = goal["ref"]
            self._goal_refs.discard(("car", cid))
            car = self.cars.get(cid)
            if car is None:
                return
            sid = self._sticker_of(car)
            if sid:
                print(f"[巡检] id={cid} 贴纸={sid}（{dist:.1f}m）")
            else:
                car["visits"] += 1
                print(f"[巡检] id={cid} 未读到贴纸（第 {car['visits']} 次，{dist:.1f}m）")

    # ---------- 6.4 行驶 ----------

    @staticmethod
    def _seg_dist(px, py, x1, y1, x2, y2):
        dx, dy = x2 - x1, y2 - y1
        L2 = dx * dx + dy * dy
        if L2 < 1e-6:
            return math.hypot(px - x1, py - y1)
        t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / L2))
        return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))

    def _plan_path(self, x, y, gx, gy):
        """用折线路径绕过已知车辆和历史受阻点。"""
        obs = [rec["pos"] for rec in self.vis.values() if rec["pos"]]
        obs += [(c["x"], c["y"]) for c in self.cars.values() if not c["dynamic"]]
        obs += list(self._blocked_pts)
        pts = [(x, y)]
        cx, cy = x, y
        # 自车若已在正常车位区内部，先退到区域外通道：车位排里全是车，
        # 在里面穿行必撞，且会把合规车误判成「越界挡路」
        for rect in self.normal:
            if rect.contains(x, y, 0.0):
                a, l = rect.local(x, y)
                hl, hw = rect.length / 2.0, rect.width / 2.0
                c, s = math.cos(rect.yaw), math.sin(rect.yaw)
                # 四条边各算一个退出点，选离目标最近的那条（只选最近边会把车
                # 往反方向推出去，再绕回来）
                cand = []
                for nl in (hw + 3.0, -(hw + 3.0)):
                    cand.append((rect.x + a * c - nl * s, rect.y + a * s + nl * c))
                for na in (hl + 3.0, -(hl + 3.0)):
                    cand.append((rect.x + na * c - l * s, rect.y + na * s + l * c))
                ex_, ey_ = min(
                    cand,
                    key=lambda p: (
                        math.hypot(p[0] - x, p[1] - y) + 0.5 * math.hypot(p[0] - gx, p[1] - gy)
                    ),
                )
                pts.append((ex_, ey_))
                cx, cy = ex_, ey_
                print(f"[巡检] 自车在正常车位区内，先退出到通道 ({ex_:.1f},{ey_:.1f})")
                break
        # 两区南北排列时，经中间的东西向通道接近禁停区。
        if self.normal and any(r.contains(gx, gy, 0.0) for r in self.restricted):
            ny_ = max(r.y + r.width / 2.0 for r in self.normal)
            sy = min(r.y - r.width / 2.0 for r in self.restricted)
            if sy > ny_ + 1.0:
                ch = (ny_ + sy) / 2.0
                if cy < ch - AUDIT_LANE_ENTER:
                    west = min(r.x - r.length / 2.0 for r in self.normal)
                    east = max(r.x + r.length / 2.0 for r in self.normal)
                    if cx <= west or cx >= east:
                        pts.append((cx, ch))  # 已在车排两端之外，直接北上
                        cy = ch
                    else:
                        # 正对车排，先横移到最近的一端外侧再北上，避免穿越车位排
                        gx_ = west - 4.0 if cx - west < east - cx else east + 4.0
                        pts.append((gx_, cy))
                        pts.append((gx_, ch))
                        cx, cy = gx_, ch
        for _ in range(3):  # 最多绕三个障碍
            best, bestd = None, 4.0
            for ox, oy in obs:
                d = self._seg_dist(ox, oy, cx, cy, gx, gy)
                if d < bestd:
                    bestd, best = d, (ox, oy)
            if best is None:
                break
            ox, oy = best
            dx, dy = gx - cx, gy - cy
            L = math.hypot(dx, dy) or 1.0
            nx, ny = -dy / L, dx / L
            # 两侧绕行点都算一遍，选「总长度最短且不蹭其它车」的那侧。
            others = [o for o in obs if math.hypot(o[0] - ox, o[1] - oy) > 0.5]
            best_pt, best_len = None, 1e9
            fallback, fb_score = None, -1e9
            for sign in (1.0, -1.0):
                wx, wy = ox + sign * AUDIT_AVOID_OFFSET * nx, oy + sign * AUDIT_AVOID_OFFSET * ny
                if any(math.hypot(wx - a, wy - b) < 3.0 for a, b in obs):
                    continue
                # 两段折线都要与其它已知障碍保持净空，否则绕了还是撞
                clear = 99.0
                for a, b in others:
                    clear = min(
                        clear,
                        self._seg_dist(a, b, cx, cy, wx, wy),
                        self._seg_dist(a, b, wx, wy, gx, gy),
                    )
                ln = math.hypot(wx - cx, wy - cy) + math.hypot(gx - wx, gy - wy)
                # 兜底：两侧都过不了净空检查时，选净空最大的那侧继续走。
                if clear > fb_score:
                    fb_score, fallback = clear, (wx, wy)
                if clear < AUDIT_AVOID_CLEAR:
                    continue
                if ln < best_len:
                    best_len, best_pt = ln, (wx, wy)
            if best_pt is None:
                best_pt = fallback
            if best_pt is None:
                break
            # 同一障碍只绕一次，避免折线反复折返。
            obs = others
            pts.append(best_pt)
            cx, cy = best_pt
        pts.append((gx, gy))
        if len(pts) > 2:
            print("[巡检] 绕障路径 " + " → ".join(f"({px:.1f},{py:.1f})" for px, py in pts))
        return PolylinePath(pts)

    def _bumper_cap(self, msg, x, y, yaw):
        """近处车辆限速（虚拟保险杠）：碰撞一次 -100，宁可慢。"""
        best = 1e9
        for ob in msg.obstacles or []:
            if ob.type.name not in _AUDIT_CAR_TYPES:
                continue
            dx = float(ob.pos_x) - x
            dy = float(ob.pos_y) - y
            fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
            if fwd <= 0.2:
                continue
            lat = -dx * math.sin(yaw) + dy * math.cos(yaw)
            if abs(lat) > 2.6:
                continue
            if abs(math.atan2(lat, fwd)) > math.radians(40.0):
                continue
            best = min(best, math.hypot(dx, dy))
        if best < 12.0:
            return max(0.0, (best - 3.6) * 0.7)
        return self.args.speed

    def _visual_guard(self, msg, frames):
        """前向近处「非地面」像素 = 静止车辆（本场景 obstacles 不上报它们）。

        V7 场地标定（HSV）：纯地面 H≈19/S≈55-83/V≈150，obstacle 占比 0.00
        （含地面车辙也不误检）；贴近红车 B-03 时占比 0.49-0.63，分离干净。
        返回 (整体占比, 左半占比, 右半占比)，用于分级减速 + 选择绕行方向。
        """
        img = self._front
        if img is None:
            return 0.0, 0.0, 0.0
        h, w = img.shape[:2]
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        roi = hsv[int(h * 0.55) : int(h * 0.95), int(w * 0.10) : int(w * 0.90)]
        H, S, V = roi[..., 0], roi[..., 1], roi[..., 2]
        mask = (V < 80) | ((S > 90) & ((H < 10) | (H > 45)))
        half = mask.shape[1] // 2
        return (float(mask.mean()), float(mask[:, :half].mean()), float(mask[:, half:].mean()))

    def _wall_guard(self, msg, vc):
        if not self.buildings:
            return
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        yaw = -math.radians(float(msg.pose_gnss.ori_z or 0.0))
        best_m, best_px, best_py = float("inf"), 0.0, 0.0
        for b in self.buildings:
            m, px, py = building_margin(b, x, y)
            if m < best_m:
                best_m, best_px, best_py = m, px, py
        if best_m >= WALL_WARN:
            return
        ax, ay = x - best_px, y - best_py
        if math.hypot(ax, ay) < 1e-3:
            return
        err = math.atan2(math.sin(math.atan2(ay, ax) - yaw), math.cos(math.atan2(ay, ax) - yaw))
        vc.steering = max(
            -1.0,
            min(
                1.0,
                vc.steering + max(-0.45, min(0.45, -math.degrees(err) / 45.0 * self.cfg.STEERING_GAIN)),
            ),
        )
        if best_m < WALL_SLOW:
            self._target = min(0.45, self._target)
        if best_m < WALL_STOP:
            self.stop_reason = "楼体过近"
            self.urgent = True

    def _slow_block(self, t, x, y, speed, ratio, dist):
        if (
            not self.course
            or dist < 2.5
            or ratio < 0.155
            or abs(speed) > 0.11
            or self._target > 0.30
            or t > self.force - 10.5
        ):
            self._stall = None
            self._stalled_until = -1.0
            return False
        if self._stall is None or math.dist((x, y), self._stall[1:]) > 0.12:
            self._stall = (t, x, y)
        if t - self._stall[0] >= 2.4 and t >= self._stalled_until:
            self.events.append(["通道低速受阻", round(ratio, 3), round(t - self._stall[0], 2)])
            self._stalled_until = t + 2.1
        return t < self._stalled_until

    def _drive(self, msg, vc, speed, now, used, frames):
        x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        yaw = -math.radians(float(msg.pose_gnss.ori_z or 0.0))
        ratio, left, right = self._visual_guard(msg, frames)
        self._vis_ratio = ratio
        old = self._last_vis
        trend = 0.0
        if old and 0.01 <= used - old[0] <= 0.35:
            trend = (ratio - old[1]) / (used - old[0])
        self._last_vis = (used, ratio)
        self._bumper = self._bumper_cap(msg, x, y, yaw)
        self._vis_cap = visual_speed(ratio, trend, self.args.speed)
        self._blocked_now = ratio >= 0.19 or self._bumper <= 0.05
        if self._retreat(msg, vc, used, x, y):
            return
        goal = self._goal
        if goal is None:
            self.stop_reason = "等待观察目标"
            return
        dist = math.hypot(goal["x"] - x, goal["y"] - y)
        target = min(self.args.speed, self._bumper, self._vis_cap)
        if goal["kind"] == "pass":
            steer = self._course_steer(x, y, yaw, speed)
            if not self.goals:
                target = min(target, max(0.22, (dist - 2.1) * 0.68))
        else:
            arrived = dist <= AUDIT_GOAL_RADIUS
            if arrived or used - goal["t0"] >= AUDIT_GOAL_TIMEOUT + min(8.0, self.motion.wait):
                if arrived and goal["kind"] == "region":
                    if self._dwell_until is None:
                        self._dwell_until = used + AUDIT_REGION_DWELL
                    if used < self._dwell_until:
                        self.stop_reason = "驻留扫描"
                        return
                self._dwell_until = None
                self._finish_goal(msg, dist, forced=not arrived)
                self.stop_reason = "切换观察点"
                return
            if self._goal_path is None:
                self._goal_path = self._plan_path(x, y, goal["x"], goal["y"])
                self.pursuit.reset()
            s, _, _ = self._goal_path.project(x, y)
            target = min(target, max(0.2, (dist - AUDIT_GOAL_RADIUS) * 0.72))
            target = min(
                target,
                self._goal_path.speed_limit_ahead(
                    s, ahead=10.0, lateral_accel=1.1, decel=1.2, base=target
                ),
            )
            steer = self.pursuit.command(msg, self._goal_path, s, speed, forward=True)
        # 左半图被挡时向右小幅修正；倒车后的短距离绕行使用同一方向。
        if ratio > 0.045 and abs(left - right) > 0.035:
            steer += max(-0.32, min(0.32, 1.4 * (left - right)))
        if self._escape_start:
            progress = math.dist(self._escape_start, (x, y))
            if progress < 3.6:
                w = min(1.0, (3.6 - progress) / 1.2)
                steer = steer * (1.0 - w) + w * self._escape_steer
            else:
                self._escape_start = None
        vc.steering = max(-0.80, min(0.80, steer))
        self._target = min(target, 1.75 - 0.75 * abs(vc.steering))
        # 限速曲线接近零时，小油门可能不足以克服静摩擦。按实际位移检测停滞。
        if self._slow_block(used, x, y, speed, ratio, dist):
            self._blocked_now = True
        if self._blocked_now:
            self.stop_reason = (
                "通道低速受阻"
                if used < self._stalled_until
                else ("前方图像受阻" if ratio >= 0.19 else "前车过近")
            )
            self._target = 0.0
            self.urgent = self._bumper <= 0.05 or ratio > 0.28 or abs(speed) > 0.85
        if self._blocked_now and abs(speed) < 0.07:
            if self._stuck_start is None:
                self._stuck_start = used
            elif used - self._stuck_start >= 1.25:
                self._stuck_start = used
                repeat = any(math.dist((x, y), p) < 2.3 for p in self._blocked_pts)
                self._blocked_pts.append((x, y))
                # 受阻点不是车中心，禁止反复向同一点发出短距离倒车。
                sign = 1.0 if left > right else -1.0
                if repeat and abs(left - right) < 0.05:
                    sign = -math.copysign(1.0, self._escape_steer)
                self._escape_steer = 0.74 * sign
                self._escape_start = None
                if not self.course:
                    self._finish_goal(msg, dist, forced=True)
                elif repeat and self.goals and self._rear_clear(msg) and used < self.force - 10.5:
                    self._missed.add(self._goal["ref"])
                    self._goal = self.goals.pop(0)
                    self._goal.update(
                        t0=used, start_dist=math.hypot(self._goal["x"] - x, self._goal["y"] - y)
                    )
                    self.leg_origin = x, y
                if self._rear_clear(msg) and used < self.force - 10.5:
                    self._stall = None
                    self._stalled_until = -1.0
                    self._retreat_from = x, y
                    self._reverse_until = used + 8.0
                    self.events.append(
                        ["后方可用，准备退让", round(x, 2), round(y, 2), self._escape_steer]
                    )
                else:
                    self.events.append("后方未确认或剩余时间不足，保持停车")
                self.stop_reason = "受阻重规划"
        else:
            self._stuck_start = None

    def _rear_clear(self, msg):
        yaw = -math.radians(float(msg.pose_gnss.ori_z or 0)) + math.pi
        if self._bumper_cap(msg, float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y), yaw) < 0.65:
            return False
        for cam, img in self._pairs:
            angle = read_number(getattr(cam, "orientation", None), "ori_z")
            if angle is None or abs(math.remainder(angle - 180, 360)) > 30:
                continue
            h, w = img.shape[:2]
            roi = img[int(0.55 * h) : int(0.95 * h), int(0.1 * w) : int(0.9 * w)]
            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            H, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
            return float(((V < 80) | ((S > 90) & ((H < 10) | (H > 45)))).mean()) < AUDIT_VIS_NEAR
        return False

    def _restart(self):
        self.round += 1
        self._epoch += 1
        self._pending = 0
        if self._ocr_q is not None:
            while True:
                try:
                    self._ocr_q.get_nowait()
                except queue.Empty:
                    break
        with self._ocr_lock:
            self._ocr_out.clear()
        self._quiet = None
        self.cars.clear()
        self.slots.clear()
        self.vis.clear()
        self.goals.clear()
        self._goal = self._goal_path = None
        self._goal_refs.clear()
        self._region_points.clear()
        self._region_sub_done.clear()
        self._region_retry.clear()
        self.observed = dict.fromkeys(self.observed, False)
        self._blocked_pts.clear()
        self._reverse_until = self._dwell_until = self._stuck_start = None
        self._submitted = False
        self._reason = ""
        self.submission = None
        self.motion = SmoothMotion()
        self.course = None
        self._escape_start = None
        self._last_vis = None
        self._vis_cap = None
        self._escape_steer = 0.0
        self._rr = 0
        self._ocr_count = {}
        self._burst = None
        self._band_seen = {}
        self._focus = None
        self._prefer_front = False
        self._stall = None
        self._visited = set()
        self._missed = set()
        self._repeat_done = False
        self._stalled_until = -1.0
        self._raw_count = 0
        self.pursuit.reset()

    def step(self, msg, frames):
        self.stop_reason = ""
        self.urgent = False
        self._pairs, self._front, self.front_id = match_cameras(msg, frames, self.args.front_id)
        vc, out = self._plan_step(msg, frames)
        if self._submitted:
            self.stop_reason = "已提交停车"
        if not self.stop_reason and self._target == 0.0:
            self.stop_reason = "目标速度为零"
        self.motion.apply(
            msg, vc, self._target, self.stop_reason, self.urgent, self.args.ramp, self.events
        )
        return vc, out

    def _plan_step(self, msg, frames):
        status = msg.scene_status
        t = num(status.used_time or 0)
        name = getattr(status, "sub_scene_name", "") or ""
        if any(s in name for s in ("文本导航", "规范停车", "功能区", "合规审查")):
            raise RuntimeError("只适用于任务二，当前场景为 " + name)
        if self._last_used is not None and (
            t < self._last_used - 0.5 or (name and self._last_scene and name != self._last_scene)
        ):
            self._restart()
        self.seq = getattr(self, "seq", 0) + 1
        self._last_used, self._last_scene = t, name
        self.events = []
        self._vis_ratio = self._bumper = self._vis_cap = None
        self._target = 0.0
        self._blocked_now = False
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        vc.throttle, vc.brake, vc.steering = 0.0, 0.0, 0.0
        if self._submitted:
            return vc, None
        speed = num(msg.main_vehicle.speed or 0)
        limit = float(getattr(status, "time_limit", 0) or 0)
        limit = min(limit, SCENE_LIMIT) if limit > 0 else SCENE_LIMIT
        self.force = limit - min(4.0, limit * 0.1)
        self._sync_slots(msg)
        self._update_cars(msg)
        self._drain_ocr()
        self._refresh_goals(msg, t)
        done = self._goal is None and not self.goals and all(self.observed.values())
        if not done:
            self._quiet = None
        elif getattr(self, "_quiet", None) is None:
            self._quiet = t
        # 继续读到巡检结束，在提交前短暂等待队列，场景截止优先。
        draining = done and t >= min(12.0, 0.6 * limit) and t - self._quiet >= 1.5
        if not draining and t < self.force - 0.75:
            self._scan(msg, frames)
        if self._front is None:
            self.urgent = True
            self.stop_reason = "未匹配前相机"
            self.events.append("无可用前视画面，请核对相机编号与 --front-id")
            if self._goal:
                self._goal["t0"] = t
        else:
            if t < self.force - 2.5:
                self._drive(msg, vc, speed, t, t, frames)
            else:
                self.stop_reason = "提交前平顺停车"
            self._wall_guard(msg, vc)
        if self.seq == 1:
            print(
                "[相机] 标定编号",
                [c.id for c, _ in self._pairs],
                "前视",
                self.front_id or "无",
                flush=True,
            )
        if abs(speed) > SPEED_LIMIT_MS - 0.55:
            self.stop_reason = "接近限速"
            self.urgent = True
        if vc.gear == GearMode.REVERSE and (
            not self._rear_clear(msg) or abs(speed) >= AUDIT_REVERSE_SPEED
        ):
            self._reverse_until = None
            self.stop_reason = "倒车保护"
            self.urgent = True
        if t >= self.force - 2.5:
            self._target = 0.0
            self.stop_reason = "提交前平顺停车"
            self._reverse_until = None
            vc.gear = self.motion.gear if self.motion.gear is not None else GearMode.DRIVE
            vc.steering = 0.0
        if t >= self.force or (draining and t - self._quiet >= 2.5):
            self._drain_ocr()
            # 最后一批识别任务尚未结束时先停车等待，预留提交时间，控制循环不阻塞。
            cutoff = limit - min(1.0, limit * 0.05)
            if self._pending and t < cutoff and (t >= self.force or t - self._quiet < 4.5):
                self.stop_reason = "等待末批识别"
                self._target = vc.steering = 0.0
                self.events.append("等待末批识别")
                return vc, None
            ids, why = decide(self.snapshot(), self.args)
            if self.course:
                missing = [i + 1 for i in range(len(self.course)) if str(i + 1) not in self._visited]
                print(
                    f"[覆盖] 到达 {len(self._visited)}/{len(self.course)} 点，未到达 {missing}。巡检点只记录路线进度。",
                    flush=True,
                )
            print(
                "[识别] 每个编号的总次数、近距禁停次数",
                {sid: (rec["n"], rec["restricted"]) for sid, rec in self.vis.items()},
                flush=True,
            )
            self._reason = "临近场景截止" if t >= self.force else "巡检结束"
            self._submitted, self.submission = True, ids
            vc.steering = 0.0
            self._target = 0.0
            print(f"[任务二] t={t:.2f}s {self._reason} 准备提交 {ids} 依据={why}")
            return vc, VLAExtensionOutput(parking_result=ParkingResult(violating_sticker_ids=ids))
        return vc, None


def read_number(obj, field):
    try:
        return num(getattr(obj, field))
    except (AttributeError, TypeError, ValueError):
        return None


def signals(msg):
    acc, source, collision = None, "", None
    for label in ("main_vehicle", "pose_gnss", "scene_status"):
        obj = getattr(msg, label, None)
        for key in (
            "local_forward_acceleration",
            "longitudinal_acceleration",
            "forward_acceleration",
            "LocalForwardAcceleration",
        ):
            if acc is None and read_number(obj, key) is not None:
                acc, source = read_number(obj, key), label + "." + key
        for key in ("is_collision", "is_collided", "has_collision", "collided", "collision"):
            flag = getattr(obj, key, None)
            if isinstance(flag, (bool, int)) and flag in (0, 1):
                collision = int(bool(collision or flag))
    return acc, source, collision


def run_summary(path):
    """单独输出可检查的峰值，避免把辅助诊断量等同于平台裁判信号。"""
    csv.field_size_limit(32 * 1024 * 1024)
    fields = (
        "速率差分(m/s²)",
        "横向估算(m/s²)",
        "合加速度估算(m/s²)",
        "vel_x差分(m/s²)",
        "SDK纵向原值",
    )
    high, counts, items = {}, Counter(), []
    n = 0
    gaps = 0
    ids = set()
    with Path(path).open(encoding="utf-8-sig", newline="") as file:
        for row in csv.DictReader(file):
            n += 1
            if "采样间隔异常" in row["告警"]:
                gaps += 1
            for k in fields:
                if not row.get(k):
                    continue
                val = float(row[k])
                if k not in high or abs(val) > abs(high[k][0]):
                    high[k] = (val, row["帧"], row["仿真时间(s)"], row["控制状态"], row["上帧制动"])
                counts[k] += int(abs(val) > 5)
            if row["提交编号"]:
                if row.get("路线点总数") and int(row["路线点总数"]) > 0:
                    items.append(
                        f"巡检点总数 {row['路线点总数']}，未到达 {row['未到达点']}，不代表车辆检测数量。"
                    )
                for detail in json.loads(row.get("判定明细") or "[]"):
                    if detail[0] == "复核":
                        items.append(f"第{row['轮次']}轮 {detail[1]}  {detail[2]}  区域 {detail[3]}")
                items.append(
                    f"第{row['轮次']}轮 {row['仿真时间(s)']} s  编号 {row['提交编号']}  SDK {row['控制发送']}"
                )
            if row["复盘快照"]:
                ids.update(json.loads(row["复盘快照"]).get("vis", {}))
    lines = [
        f"停车区巡检复盘   {n} 帧   采样间隔异常 {gaps} 帧",
        "峰值按绝对值选帧，保留方向。速度差分及估算只用于诊断。",
    ]
    for k in fields:
        if k not in high:
            lines.append(f"{k}   无数据")
            continue
        v, f, t, state, b = high[k]
        lines.append(
            f"{k}   峰值 {v:.4f}   第{f}帧   {t} s   {state}   上帧制动 {b}   超5共 {counts[k]} 帧"
        )
    lines += ["视觉候选（包含未确认项）   " + ", ".join(sorted(ids))] + (items or ["尚未记录提交"])
    return "\n".join(lines) + "\n"


class DriveLog:
    def __init__(self, folder, args, source):
        self.args, self.source = args, source
        self.path = folder / "drive.csv"
        self.file = self.path.open("x", encoding="utf-8-sig", newline="")
        self.latest = None
        if source == "MetaCar平台":
            try:
                current = BASE / "latest_drive.csv"
                if current.is_file() and current.stat().st_size:
                    import shutil

                    backup = folder.parent / (folder.name + "_previous.csv")
                    shutil.copyfile(current, backup)
                    print("[历史备份]", backup, flush=True)
                self.latest = current.open("w", encoding="utf-8-sig", newline="")
                print("[本次实跑日志]", BASE / "latest_drive.csv", flush=True)
            except OSError as exc:
                print("[日志] 最新副本不可写，分场次日志仍保存", exc)
        self.prev = None
        self.rows = 0
        self.last_snapshot = None
        self.cached = ([], [])
        print("[日志]", self.path)

    def record(self, c, msg, vc, sent, submit=False):
        p = msg.pose_gnss
        t = num(msg.scene_status.used_time)
        x, y, yaw = num(p.pos_x), num(p.pos_y), -float(p.ori_z or 0)
        speed = num(msg.main_vehicle.speed)
        vx, vy = read_number(p, "vel_x"), read_number(p, "vel_y")
        sdk, src, hit = signals(msg)
        flags = []
        prev = self.prev if self.prev and self.prev[0] == c.round else None
        dt = a = axis = lat = total = rate = None
        if prev:
            _, t0, x0, y0, yaw0, v0, vx0, _, _, _, oldhit = prev
            dt = t - t0
            if 0.001 <= dt <= 0.5:
                a = (abs(speed) - abs(v0)) / dt
                if vx is not None and vx0 is not None:
                    axis = (vx - vx0) / dt
                lat = (
                    abs(math.remainder(math.radians(yaw - yaw0), 2 * math.pi))
                    * (abs(speed) + abs(v0))
                    / (2 * dt)
                )
                total = math.hypot(a, lat)
                rate = math.hypot(x - x0, y - y0) / dt
                if abs(v0) > 2 and abs(speed) < 0.25:
                    flags.append("车速突降待复核")
            else:
                flags.append("采样间隔异常")
        if abs(speed) > SPEED_LIMIT_MS:
            flags.append("超速")
        for label, val in (
            ("速率差分", a),
            ("合加速度估算", total),
            ("SDK纵向", sdk),
            ("vel_x差分", axis),
        ):
            if val is not None and abs(val) > 5:
                flags.append(label + "超5")
        if hit and (not prev or not oldhit):
            flags.append("碰撞信号上升沿")
        if not sent and self.source != "模拟":
            flags.append("发送异常")
        goal = c._goal or {}
        dist = math.hypot(goal["x"] - x, goal["y"] - y) if goal else None
        snapshot = compact(c.snapshot())
        changed = snapshot != self.last_snapshot or submit or not prev
        if changed:
            self.cached = decide(json.loads(snapshot), self.args)
            self.last_snapshot = snapshot
        ids, why = self.cached
        stage = (
            "提交"
            if submit
            else "已提交等待"
            if c._submitted
            else "倒车脱困"
            if vc.gear.name == "REVERSE"
            else "避障"
            if c._blocked_now
            else "驻留扫描"
            if c._dwell_until is not None
            else "等待"
            if not goal
            else "巡检"
        )
        settings = {
            key: getattr(self.args, key)
            for key in (
                "speed",
                "ramp",
                "hits",
                "margin",
                "cluster",
                "slot_offset",
                "conf",
                "height",
                "inset",
            )
        }
        m = getattr(c, "motion", None)
        row = {
            "来源": self.source,
            "版本": BUILD,
            "前相机ID": getattr(c, "front_id", ""),
            "控制状态": m.mode if m else "模拟示例",
            "平滑参考速度(m/s)": m.ref if m else None,
            "本轮加速度峰值估算(m/s²)": m.peak if m else None,
            "轮次": c.round,
            "帧": self.rows + 1,
            "仿真时间(s)": t,
            "间隔(s)": dt,
            "阶段": stage,
            "X(m)": x,
            "Y(m)": y,
            "航向(度)": yaw,
            "主车速度(m/s)": speed,
            "速率(km/h)": abs(speed) * 3.6,
            "目标速度(m/s)": c._target,
            "位移速率(m/s)": rate,
            "vel_x": vx,
            "vel_y": vy,
            "速率差分(m/s²)": a,
            "vel_x差分(m/s²)": axis,
            "横向估算(m/s²)": lat,
            "合加速度估算(m/s²)": total,
            "SDK纵向原值": sdk,
            "SDK字段": src,
            "挡位": vc.gear.name,
            "油门": vc.throttle,
            "制动": vc.brake,
            "转向": vc.steering,
            "上帧油门": prev[7] if prev else None,
            "上帧制动": prev[8] if prev else None,
            "上帧转向": prev[9] if prev else None,
            "目标X": goal.get("x"),
            "目标Y": goal.get("y"),
            "距目标(m)": dist,
            "前方遮挡率": c._vis_ratio,
            "视觉限速(m/s)": getattr(c, "_vis_cap", None),
            "巡检点": goal.get("ref"),
            "路线点总数": len(getattr(c, "course", None) or []),
            "已到达点": compact(sorted(getattr(c, "_visited", set()), key=int)),
            "未到达点": compact(
                [
                    i + 1
                    for i in range(len(getattr(c, "course", None) or []))
                    if str(i + 1) not in c._visited
                ]
            ),
            "紧急制动": int(getattr(c, "urgent", False)),
            "OCR累计帧": getattr(c, "_raw_count", None),
            "相机处理次数": compact(getattr(c, "_ocr_count", {})),
            "障碍限速(m/s)": c._bumper,
            "碰撞信号": hit,
            "告警": "|".join(flags),
            "车位数": len(c.slots),
            "动态车数": sum(car["dynamic"] for car in c.cars.values()),
            "待处理OCR": getattr(c, "_pending", 0),
            "识别事件": compact(c.events) if c.events else "",
            "判定明细": compact(why) if changed else "",
            "违规候选": compact(ids),
            "提交编号": compact(c.submission) if submit else "",
            "提交原因": c._reason if submit else "",
            "控制发送": ("未发送" if self.source == "模拟" else "已调用" if sent else "失败"),
            "参数": compact(settings) if not prev else "",
            "复盘快照": snapshot if changed else "",
        }
        import io

        buf = io.StringIO()
        writer = csv.DictWriter(buf, fieldnames=list(row))
        if self.rows == 0:
            writer.writeheader()
        writer.writerow({k: round(v, 6) if isinstance(v, float) else v for k, v in row.items()})
        self.file.write(buf.getvalue())
        if self.latest:
            try:
                self.latest.write(buf.getvalue())
                self.latest.flush()
            except OSError as exc:
                print("[日志] 副本写入失败", exc)
                self.latest = None
        self.prev = c.round, t, x, y, yaw, speed, vx, vc.throttle, vc.brake, vc.steering, hit
        self.rows += 1
        if submit or flags or self.rows % 10 == 1:
            self.file.flush()

    def close(self):
        self.file.close()
        if self.latest:
            self.latest.close()
        print(f"[日志] 共 {self.rows} 帧，已保存至 {self.path}")
        if self.source == "MetaCar平台" and self.rows:
            try:
                report = run_summary(self.path)
                print(report, flush=True)
                self.path.with_name("summary.txt").write_text(report, encoding="utf-8-sig")
                if self.latest:
                    (BASE / "latest_summary.txt").write_text(report, encoding="utf-8-sig")
            except (OSError, ValueError, KeyError, csv.Error) as exc:
                print("[日志] 未能生成摘要", exc)


def replay_observations(r, row):
    """对旧日志按采图帧号配对，异步识别完成时的车位姿不能替代采图位姿。"""
    positions = r.setdefault("positions", {})
    if row.get("X(m)") and row.get("Y(m)"):
        positions[int(row["帧"])] = float(row["X(m)"]), float(row["Y(m)"])
    if not row.get("识别事件"):
        return
    for ev in json.loads(row["识别事件"]):
        if not isinstance(ev, list) or len(ev) < 8 or not isinstance(ev[0], int):
            continue
        seq, _, text, score, sid, link, _, hit = ev[:8]
        if link is not None or not sid or _parse_sticker(text) != sid or not isinstance(hit, list):
            continue
        rec = r.setdefault("history", {}).setdefault(sid, {})
        observe_plate(
            rec, seq, positions.get(seq), hit, score, text, sid, ev[1], ev[8] if len(ev) > 8 else ""
        )


def replay(path, args):
    csv.field_size_limit(32 * 1024 * 1024)
    data = {}
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            r = data.setdefault(
                row["轮次"], dict(peak=0, acc=0, n=0, hits=0, collision=False, submitted=False)
            )
            if r["submitted"]:
                continue
            replay_observations(r, row)
            r["n"] += 1
            r["peak"] = max(r["peak"], float(row["速率(km/h)"]))
            r["acc"] = max(r["acc"], abs(float(row["速率差分(m/s²)"] or 0)))
            r["total"] = max(r.get("total", 0), abs(float(row.get("合加速度估算(m/s²)") or 0)))
            r["hits"] += int("碰撞信号上升沿" in row["告警"])
            r["collision"] |= row["碰撞信号"] != ""
            if row["复盘快照"]:
                r["state"] = json.loads(row["复盘快照"])
            r["t"] = float(row["仿真时间(s)"])
            r["submitted"] = bool(row["提交编号"])
            r["original"] = row["提交编号"]
    if not data:
        raise ValueError("日志中没有数据行")
    for n, r in data.items():
        for sid, rec in r["state"]["vis"].items():
            hist = r.get("history", {}).get(sid, {})
            for k, v in hist.items():
                rec.setdefault(k, v)
        ids, why = decide(r["state"], args)
        print(f"轮次 {n} 共{r['n']}帧 峰值 {r['peak']:.2f} km/h 速率差分峰值 {r['acc']:.3f} m/s²")
        print("原提交记录", r["original"] or "无", "重判", ids, "详情", why)
        if args.truth is not None:
            print(
                "本地估算",
                estimate(
                    args.truth,
                    ids,
                    r["t"],
                    args.bonus,
                    r["peak"] > 30,
                    max(r["acc"], r["total"]) > 5,
                    r["hits"],
                ),
            )
            if not r["collision"]:
                print("缺少碰撞信号，估算未扣碰撞分。")
    return ids


def demo(folder, args):
    """虚构的直线巡检。仅验证判定与日志，不调用 SDK 或控制器。"""
    c = ParkingAuditController.__new__(ParkingAuditController)
    c.round, c.args, c.cars, c.vis, c.slots = 1, args, {}, {}, {}
    c.normal = [_Rect(6, 4, 0, 12, 6, "NORMAL_PARKING", "N")]
    c.restricted = [_Rect(14, 4, 0, 3.5, 4, "RESTRICTED_PARKING", "R")]
    for i, x in enumerate((2, 5, 8, 11)):
        c.slots[i] = _Rect(x, 4, math.pi / 2, 5.5, 2.5, "slot", "P" + str(i + 1))
    log = DriveLog(folder, args, "模拟")
    c._dwell_until, c.submission, c._reason = None, None, ""
    try:
        old = x = 0.0
        for i in range(141):
            t = i / 10
            # 匀加速、巡航、让行、重新起步、减速停车。
            v = min(t, 2, max(0, 6 - t)) if t <= 7 else min(t - 7, 2, max(0, 13 - t))
            x = 0 if i == 0 else x + (old + v) * 0.05
            a = 0 if i == 0 else (v - old) * 10
            old = v
            c._target = 2.0 if t < 4 or 7 <= t < 11 else 0.0
            c._blocked_now = 4 <= t < 7
            c._vis_ratio = 0.23 if c._blocked_now else 0.01
            c._bumper = 0.0 if c._blocked_now else 2.0
            c._goal = {"x": 16.0, "y": 0.0} if t < 13 else {}
            c._dwell_until = 14 if t >= 13 else None
            c.events = []
            for j, (px, py) in enumerate(((2, 4), (5.25, 4), (8.55, 4), (11, 4), (14, 4)), 1):
                if abs(px - x) > 3:
                    continue
                car = c.cars.setdefault(
                    j, dict(x=px, y=py, yaw=math.pi / 2, len=4.6, wid=2.0, votes={}, dynamic=False)
                )
                sid = f"B-{j:02d}"
                if car["votes"].get(sid, 0) < 4 and i % 3 == 0:
                    car["votes"][sid] = car["votes"].get(sid, 0) + 1
                    c.events.append([i + 1, "模拟贴纸", sid, j])
            if 3 <= t <= 7:
                c.cars[99] = dict(
                    x=11, y=2 * (t - 5), yaw=math.pi / 2, len=4.0, wid=1.9, votes={}, dynamic=True
                )
            else:
                c.cars.pop(99, None)
            c._submitted = i == 140
            if c._submitted:
                c.submission = decide(c.snapshot(), args)[0]
                c._reason = "模拟巡检完成"
            msg = NS(
                scene_status=NS(used_time=t),
                main_vehicle=NS(speed=v, is_collision=False),
                pose_gnss=NS(pos_x=x, pos_y=0.0, ori_z=0.0, vel_x=v, vel_y=0.0),
            )
            vc = NS(
                gear=NS(name="DRIVE"),
                throttle=0.04 if a > 0.01 else 0.015 if v and a >= 0 else 0.0,
                brake=0.06 if a < 0 or v == 0 else 0.0,
                steering=0.0,
            )
            log.record(c, msg, vc, False, c._submitted)
    finally:
        log.close()
    print("模拟结果", c.submission, "（未连接平台）")
    return log.path


def test_observations(args):
    zone = _Rect(0, 0, 0.2, 20, 20, "RESTRICTED_PARKING", "Z")

    def test(points, speed=0.5, confidence=0.86):
        v = dict(n=3, near=0, restricted=0, outside=0, pos=None, region=None)
        for i, x in enumerate(points):
            add_observation(v, i, (-14 + i * speed, 0), (x, 0, 11), confidence)
        data = dict(zones=[pack(zone)], slots=[], cars=[], vis={"K-37": v})
        return data, decide(data, args)[0]

    data, result = test([0.1, 0.2, 0.3])
    assert result == ["K-37"]
    rec = data["vis"]["K-37"]
    assert not add_observation(rec, 2, (-13, 0), (0.3, 0, 11), 0.94)
    assert len(rec["observations"]) == 3
    hybrid, _ = test([0, 0, 0], speed=1.1)
    hybrid["vis"]["K-37"].update(near=1, restricted=1, pos=[0, 0])
    assert decide(hybrid, args)[0] == ["K-37"]
    assert test([0, 0])[1] == []
    pair, _ = test([0, 0.25])
    pair["vis"]["K-37"]["observations"] = []
    for i in (1, 10):
        observe_plate(
            pair["vis"]["K-37"],
            i,
            (-14 + i * 0.08, 0),
            (0, 0, 10),
            0.81,
            "K-37",
            "K-37",
            "front",
            "full" if i == 1 else "band",
        )
    assert decide(pair, args)[0] == ["K-37"]
    pair["vis"]["K-37"]["literal_reads"].clear()
    assert decide(pair, args)[0] == []
    assert test([0, 0, 0], speed=0)[1] == []
    assert test([0, 0, 0], confidence=0.78)[1] == []
    assert test([-1.8, 0, 1.5])[1] == []
    assert test([4, 4, 4])[1] == []
    data["zones"] = [pack(_Rect(8, 0, 0, 20, 20, "RESTRICTED_PARKING", "edge"))]
    assert decide(data, args)[0] == []
    data["zones"] = [pack(zone), pack(_Rect(0, 0, 0, 6, 6, "NORMAL_PARKING", "N"))]
    assert decide(data, args)[0] == []
    data["zones"] = [pack(zone)]
    data["cars"] = [dict(track="8", dynamic=True, box=[0, 0, 0, 4, 2], votes={"K-37": 3})]
    assert decide(data, args)[0] == []
    data["cars"] = []
    data["vis"]["M-11"] = dict(pos=[0, 0], region="Z", n=3, near=3, restricted=3, outside=0)
    assert decide(data, args)[0] == ["M-11"]
    del data["vis"]["M-11"]
    rec.update(near=1, restricted=0, pos=[0, 0])
    assert decide(data, args)[0] == []


def self_test():
    from tempfile import TemporaryDirectory

    args = parser().parse_args([])
    test_observations(args)
    s = _Rect(0, 0, 0, 5, 2.5, "slot", "P1")
    normal = _Rect(0, 0, 0, 5, 9, "NORMAL_PARKING", "N1")
    assert normal.contains(0, 4) and not normal.contains(4, 0)
    sample = {
        "zones": [pack(normal)],
        "cars": [],
        "slots": [],
        "vis": {
            "B-01": {
                "pos": [0, 0],
                "n": 3,
                "near": 3,
                "restricted": 0,
                "outside": 0,
                "region": "NORMAL",
            }
        },
    }
    assert decide(sample, args)[0] == []
    sample["cars"] = [dict(track="7", box=[0, 0, 0, 4, 2], dynamic=True, votes={"B-01": 3})]
    sample["vis"]["B-01"]["restricted"] = 3
    assert decide(sample, args)[0] == []
    for y, expected in [(0, "正常"), (0.25, "压线"), (0.26, "越界")]:
        assert judge(_Rect(0, y, 0, 4, 2), [], [], [s], 0)[0] == expected
    assert overlap(_Rect(0, 0, 0, 6, 1), _Rect(0, 0, math.pi / 2, 6, 1))
    assert judge(_Rect(0, 0, math.pi / 2, 4, 2), [], [], [s], 0)[0] == "越界"
    assert judge(_Rect(0, 0, 0, 4, 2), [], [s], [], 0)[0] == "缺少对应车位"
    assert _parse_sticker("B—O1") == "B-01" and not _parse_sticker("123")
    assert winning({"B-01": 2, "B-02": 2}, 2) is None
    assert estimate([], [], 0)["成功率"] == 1 and estimate([], ["B-01"], 0)["成功率"] == 0
    assert estimate(["A"], [], 0)["成功率"] == 0
    assert estimate(["A"], ["A", "A"], 0, True)["估算总分"] == 1200
    assert estimate(["A"], ["A"], 200, True, True, True, 1)["估算总分"] == 800
    with TemporaryDirectory() as tmp:
        path = demo(Path(tmp), args)
        assert replay(path, args) == ["B-02", "B-03", "B-05"]
        args.hits = 5
        assert replay(path, args) == []
    print("离线自检通过")


def load_runtime():
    global SceneAPI, VehicleControl, GearMode, VLAExtensionOutput, ParkingResult
    global Config, PolylinePath, PurePursuit, cv2
    if (BASE.parent / "metacar").is_dir():
        sys.path.insert(0, str(BASE.parent))
    try:
        from metacar import SceneAPI, VehicleControl, GearMode, VLAExtensionOutput, ParkingResult
        from li import Config, Path as PolylinePath, PurePursuit
        import cv2
    except ImportError as exc:
        raise SystemExit(
            f"平台依赖缺失 {exc}。请放在原 SDK 的 examples 目录，与 li.py 同级，使用原解释器。离线测试加 --demo。"
        )
    errors = []
    for module in ("rapidocr_onnxruntime", "rapidocr"):
        try:
            engine = __import__(module, fromlist=["RapidOCR"]).RapidOCR
            cv2.setNumThreads(1)
            if module == "rapidocr_onnxruntime":
                try:
                    reader = engine(intra_op_num_threads=1, inter_op_num_threads=1, text_score=0.42)
                except (TypeError, KeyError):
                    reader = engine()
            else:
                reader = engine()
            detector = getattr(reader, "text_det", None)
            if module == "rapidocr_onnxruntime" and getattr(detector, "limit_type", None) == "min":
                detector.limit_side_len = 416
            print("[自检] metacar、li、OpenCV 和", module, "加载成功")
            return reader
        except Exception as exc:
            errors.append(str(exc))
    raise SystemExit("请检查 RapidOCR，尚未连接平台。" + " / ".join(errors))


def new_folder(args):
    folder = args.out / (
        ("demo_" if args.demo else "audit_") + datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    )
    folder.mkdir(parents=True, exist_ok=False)
    return folder


class ConsoleCopy:
    def __init__(self, stream, report):
        self.stream = stream
        self.report = report

    def write(self, message):
        try:
            self.report.write(message)
            self.report.flush()
        except (ValueError, OSError):
            pass
        try:
            return self.stream.write(message)
        except UnicodeEncodeError:
            return self.stream.write(message.encode(self.encoding, "replace").decode(self.encoding))

    def flush(self):
        self.stream.flush()

    def __getattr__(self, name):
        return getattr(self.stream, name)


class RunMonitor:
    """监测运行进度，提示只读，不控制车速或修改驾驶指令。"""

    def __init__(self):
        import time

        self.clock = time.monotonic
        self.stop = threading.Event()
        self.has_submission = False
        self.directory = None
        self.first = None
        self.moving = False
        self.first_power = False
        self.warned = False
        self.info = ("正在初始化 Python 和识别引擎", self.clock())

    def update(self, text):
        self.info = (text, self.clock())

    def watch(self):
        while not self.stop.wait(10):
            stage, when = self.info
            if self.clock() - when >= 9.9:
                print("[进度提示]", stage, flush=True)

    def observe(self, msg, c, vc, output):
        t = float(msg.scene_status.used_time or 0)
        rnd = c.round
        if self.first is None or rnd != self.first[0]:
            self.first = (rnd, t, float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y))
            self.first_power = self.moving = self.warned = self.has_submission = False
            self.last_sim_time = None
        _, start, x, y = self.first
        if output is not None:
            self.has_submission = True
        if self.has_submission:
            self.update("已经调用 SDK 提交，等待平台结束场景并显示分数。")
            return
        if self.last_sim_time != t:
            self.update("仿真时间或帧流已停止更新，请检查暂停状态和平台连接。")
            self.last_sim_time = t
        if vc.throttle > 0 and not self.first_power:
            self.first_power = True
            print(f"[起步] 第一次调用油门指令，仿真时间 {t:.2f} 秒，挡位 {vc.gear.name}。", flush=True)
        distance = math.hypot(float(msg.pose_gnss.pos_x) - x, float(msg.pose_gnss.pos_y) - y)
        if not self.moving and distance >= 0.15:
            self.moving = True
            print(f"[起步] 定位已变化 {distance:.2f} 米，仿真时间 {t:.2f} 秒。", flush=True)
        if not self.moving and t - start >= 8 and not self.warned:
            self.warned = True
            if c._front is None:
                hint = "没有可用的前视相机，检查场景相机和 SDK 数据。"
            elif self.first_power:
                hint = "已有油门记录但位置变化不足，请核对控制权、挡位和其他运行中的控制器。"
            else:
                hint = "尚无驱动指令，请核对观察目标和避障状态。"
            print("[起步诊断]", c.motion.mode, hint, flush=True)


def run(args, reader, monitor):
    print("[任务二] 等待 MetaCar 连接，请启动停车区违规检测场景。", flush=True)
    api = SceneAPI()
    c = log = None
    try:
        monitor.update("正在等待元动力连接，请启动停车区违规检测任务，检查其他控制器是否仍在运行。")
        api.connect()
        print("[连接] 已连接，读取场景。", flush=True)
        monitor.update("连接已建立，等待平台下发场景数据。")
        static = api.get_scene_static_data()
        if not static or not getattr(static, "vla_extension", None):
            raise RuntimeError("未收到 VLA 静态场景")
        names = [getattr(s, "name", "") or "" for s in (getattr(static, "sub_scenes", None) or [])]
        print("[任务二] 子场景", names)
        folder = new_folder(args)
        monitor.directory = folder
        c = ParkingAuditController(static, reader, folder, args)
        if not c.normal and not c.restricted:
            raise RuntimeError("无 NORMAL_PARKING 或 RESTRICTED_PARKING 区域，请核对所选场景和 SDK")
        log = DriveLog(folder, args, "MetaCar平台")
        print("[连接] 等待平台第一帧，未收到帧时不会发出控制指令。", flush=True)
        monitor.update("已读取场景，尚未收到第一帧。请启动仿真，确认计时器在走。")
        for msg, frames in api.main_loop():
            if not log.rows:
                monitor.update("正在处理第一帧，请检查相机输入和 SDK 控制接口。")
                print("[连接] 正在处理第一帧", flush=True)
            vc, output = c.step(msg, frames)
            sent = False
            try:
                api.set_vehicle_control(vc, vla_extension=output)
                sent = True
                if not log.rows:
                    print("[连接] 第一帧控制已发送。", flush=True)
            finally:
                try:
                    log.record(c, msg, vc, sent, output is not None)
                except Exception as exc:
                    print("[日志] 本帧记录失败", exc)
            if output is not None:
                print("[任务二] 已调用 SDK 提交", c.submission, "请以平台回执为准")
            try:
                monitor.observe(msg, c, vc, output)
            except Exception as exc:
                if not getattr(monitor, "warned_error", False):
                    print("[进度提示] 诊断暂不可用", exc)
                    monitor.warned_error = True
    finally:
        if log:
            log.close()
        if c:
            c.close()
        for name in ("_model_socket", "_streaming_socket"):
            sock = getattr(api, name, None)
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass


def run_full(args):
    """仅将本次生成的日志写进诊断包，不读取旧场次，不上传图片。"""
    import contextlib
    import os
    import traceback
    import zipfile

    args.images = True
    monitor = RunMonitor()
    args.out.mkdir(exist_ok=True, parents=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    console = args.out / ("console_" + stamp + ".txt")
    watcher = threading.Thread(target=monitor.watch, daemon=True)
    rc = 1
    with (
        console.open("x", encoding="utf-8-sig") as log,
        contextlib.redirect_stdout(ConsoleCopy(sys.stdout, log)),
        contextlib.redirect_stderr(ConsoleCopy(sys.stderr, log)),
    ):
        print(f"[停车巡检 {BUILD}] {Path(__file__).resolve()}")
        print("[解释器]", sys.executable)
        print("[控制台日志]", console)
        watcher.start()
        try:
            print("[初始化] 加载 SDK 与 OCR，请稍候。", flush=True)
            reader = load_runtime()
            run(args, reader, monitor)
            if monitor.has_submission:
                print("[结束] 已记录 SDK 提交调用。请查看元动力评分，退出码不代表成绩。")
                rc = 0
            else:
                print("[结束] 本轮没有记录到提交调用，请核对控制台和场景结束原因。")
                rc = 2
        except KeyboardInterrupt:
            print("[结束] 已手动中止。")
            rc = 130
        except SystemExit as exc:
            print("[启动失败]", exc)
            print("请确认本文件与 li.py 同级，并使用能运行比赛示例的 Python 环境。")
        except Exception:
            traceback.print_exc()
        finally:
            monitor.stop.set()
            watcher.join(timeout=1)
    target = BASE / "R5_diagnostics.zip"
    tmp = args.out / ("diag_" + stamp + ".zip")
    try:
        with zipfile.ZipFile(tmp, "x", zipfile.ZIP_DEFLATED) as z:
            z.write(console, "console.txt")
            if monitor.directory:
                for name in ["drive.csv", "summary.txt"]:
                    f = monitor.directory / name
                    if f.is_file():
                        z.write(f, name)
        try:
            os.replace(tmp, target)
        except OSError:
            target = tmp
        print("[本次诊断文件]", target, flush=True)
        print("请发送上方的 ZIP 诊断包和评分截图。CMD 文件只负责启动。", flush=True)
    except OSError as exc:
        print("[诊断包保存失败]", exc, "本次控制台记录在", console)
    return rc


def parser():
    p = argparse.ArgumentParser(description="停车区违规检测。默认连接 MetaCar 单次运行。")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="离线模拟，不连接平台")
    mode.add_argument("--check", action="store_true", help="仅检查比赛依赖")
    mode.add_argument("--self-test", action="store_true", help="离线逻辑自检")
    mode.add_argument("--replay", type=Path, help="重判已有 CSV")
    p.add_argument("--out", type=Path, default=BASE / "logs", help="日志根目录")
    p.add_argument(
        "--images", action="store_true", help="保存有限数量的相机采样及贴纸裁剪，仅用于本机复盘"
    )
    p.add_argument("--front-id", default=None, help="显式指定已确认的前视相机编号，默认按标定识别")
    p.add_argument("--speed", type=float, default=AUDIT_SPEED, help="巡航速度 m/s，默认1.8")
    p.add_argument("--ramp", type=float, default=0.45, help="目标车速爬升率 m/s²，起步另限0.29")
    p.add_argument("--hits", type=int, default=AUDIT_MIN_HITS, help="确认编号的最少帧数")
    p.add_argument("--margin", type=float, default=0.0, help="车位内缩米数，默认接触边界即压线")
    p.add_argument("--cluster", type=float, default=1.5, help="纯视觉重复候选合并半径 m")
    p.add_argument("--slot-offset", type=float, default=90.0, help="车位长轴角度修正，沿用 V7")
    p.add_argument("--conf", type=float, default=0.50, help="OCR 置信度下限")
    p.add_argument("--height", type=float, default=0.85, help="贴纸下边缘离地高度 m")
    p.add_argument("--inset", type=float, default=0.75, help="纯视觉禁停区向内缩进距离 m")
    p.add_argument("--truth", nargs="*", help="复盘用实际违规编号，空列表表示无违规")
    p.add_argument("--bonus", action="store_true", help="本地估分启用时间附加分")
    return p


def main():
    p = parser()
    a = p.parse_args()
    if not (
        0 < a.speed <= SPEED_LIMIT_MS
        and 0 < a.ramp < 5
        and a.hits >= 1
        and 0 <= a.margin < 2
        and 0 <= a.cluster <= 5
        and 0 <= a.conf <= 1
        and 0 < a.height <= 3
        and 0 <= a.inset <= 10
        and math.isfinite(a.slot_offset)
    ):
        p.error("请核对速度、爬升率、几何参数和识别阈值")
    if (a.bonus or a.truth is not None) and not a.replay:
        p.error("--truth 与 --bonus 仅用于 --replay 复盘")
    if a.self_test or a.check or a.replay or a.demo:
        print(f"[停车巡检 {BUILD}] {Path(__file__).resolve()}", flush=True)
    if a.self_test:
        self_test()
    elif a.demo:
        demo(new_folder(a), a)
    elif a.replay:
        print(run_summary(a.replay))
        replay(a.replay, a)
    elif a.check:
        load_runtime()
    else:
        raise SystemExit(run_full(a))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("已退出。")
    except Exception:
        import traceback

        report = traceback.format_exc()
        print(report, file=sys.stderr, flush=True)
        try:
            (BASE / "startup_error.txt").write_text(report, encoding="utf-8-sig")
        except OSError:
            pass
        raise SystemExit(1)
