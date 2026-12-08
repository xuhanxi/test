"""连续场景 1（Level1）控制器 —— 复用 single_car_controller33.py。

赛题元素与评分（《连续场景评分规则》第 2 节）：

    序号  场景元素   满分  时限   扣分要点
    1     直角转弯   100   100s   单实线/双黄线/道路边线每类首次压线 -10
    2     车辆变道   100   200s   每类首次压线 -20；到达原车道终点不算完成
    3     车辆直行   100   100s   每类首次压线 -10
    4     连续转弯   100   200s   每类首次压线 -20
    5     垂直泊车   200   200s   到停车检查点保持 5s；每类压线 -20；碰撞 -5×v

公共规则：
    - 每个元素行驶中 |a|≤5m/s²，加 10 分；
    - 默认限速 60km/h，超速每个元素扣 10 分；
    - 每个元素得分下限 0 分；
    - 连续场景 1 基准用时 180s，时间附加分 = 0.1×(180 - 实际用时)，
      仅在实际用时 < 180s 时计；跳关会使整个连续场景失去时间附加分；
    - 重开只重置当前元素，整体计时继续。

控制分工（全部复用 single_car_controller33.SingleCarController）：
    直角转弯 / 连续转弯  →  CRUISE（曲率限速 + 纯追踪 + 禁压线安全层）
    车辆直行            →  CRUISE 中的 _control_straight（平稳加减速）
    车辆变道            →  LANE_CHANGE（推荐轨迹跟踪，曲率限速）
    垂直泊车            →  VERTICAL_PARK：远段用 controller33 的 park7
                             沿路线接近，距停车检查点 30m 内切换为
                             D:/tacecar/single_car_controller.py 的垂直
                             泊车流程（沿车道驶过车位 → 停稳挂倒挡 →
                             规划曲线倒入两车中间 → 保持 5s）

本文件只做「连续场景」需要而单元素控制器没有的三件事：
    1. 识别元素切换与超时重开（sub_scene_name / end_point / time_limit /
       used_time），切换时复位速度环、直行锁存、转向积分和泊车状态；
    2. 用静态 sub_scenes 的顺序给动态场景名兜底分类，保证平台只给
       “场景1/场景2…” 时仍能选中正确控制律；
    3. 为连续场景调低横向加速度、加长曲率预瞄，并在靠泊车元素前降速；
       同时统计每个元素的用时、最高车速、最大加速度和压线余量；
    4. 行驶段按最近禁压线余量给纯追踪前瞻点加「远离线」的横向偏移，
       只限速不停车，避免贴道路边线/双黄线；
    5. 全程把纵向踏板折算的加速度压到 |a|≤5 以内，守住加速加分项；
    6. 直线段「方向盘归零」：前方 20m 是直线、车身在车道内且平行时，
       方向盘收到 0 并保持不变（不再跟随推荐轨迹的厘米级抖动），只在
       进弯前、偏差过大、航向不平行、避线/变道/超车等特殊情况解锁。详见
       `ContinuousSceneController._steer_command`。

用法（先启动仿真平台并加载「连续场景1」，再运行）：
    python L1.py

热键：空格 = 重开当前元素，N = 跳过当前元素（会失去时间附加分，慎用）。
自动化运行时可用环境变量 LIANXU_HOTKEYS=0 关闭全局热键。

常驻模式（默认开启）：一个场景结束后进程不退出，重新连接并等待平台
加载下一个场景，如此循环，直到 Ctrl+C 退出。设环境变量
LIANXU_RESIDENT=0 可关闭（跑完一个场景就退出，便于调试）。
"""

from __future__ import annotations

import math
import os
import time
import traceback
from types import SimpleNamespace

from metacar import (
    GearMode,
    ObstacleType,
    SceneAPI,
    SceneStaticData,
    SimCarMsg,
    TrafficLightState,
    VehicleControl,
    Vector3,
)

# single_car_controller(2).py 包含完整的单元素控制器实现，
# 文件名带括号无法用静态 import，故通过 importlib 动态加载。
import importlib.util as _iu
from pathlib import Path as _P

_CTRL_PATH = (_P(__file__).resolve().parent / "single_car_controller(2).py")
if not _CTRL_PATH.is_file():
    raise FileNotFoundError(f"找不到控制器文件：{_CTRL_PATH}")
_CTRL_SPEC = _iu.spec_from_file_location("_single_car_controller_mod",
                                          str(_CTRL_PATH))
assert _CTRL_SPEC and _CTRL_SPEC.loader, f"无法加载 {_CTRL_PATH}"
_CTRL_MOD = _iu.module_from_spec(_CTRL_SPEC)
_CTRL_SPEC.loader.exec_module(_CTRL_MOD)

# 以下符号全部来自 single_car_controller(2).py
FORBIDDEN_LINE_TYPES = _CTRL_MOD.FORBIDDEN_LINE_TYPES
VEHICLE_TYPES = _CTRL_MOD.VEHICLE_TYPES
Config = _CTRL_MOD.Config
ParkPhase = _CTRL_MOD.ParkPhase
SceneKind = _CTRL_MOD.SceneKind
SingleCarController = _CTRL_MOD.SingleCarController
clamp = _CTRL_MOD.clamp
closest_point_index = _CTRL_MOD.closest_point_index
closest_segment_projection = _CTRL_MOD.closest_segment_projection
closest_s_on_path = _CTRL_MOD.closest_s_on_path
point_along_trajectory = _CTRL_MOD.point_along_trajectory
distance_2d = _CTRL_MOD.distance_2d
ego_pos = _CTRL_MOD.ego_pos
ego_yaw_rad = _CTRL_MOD.ego_yaw_rad
find_front_vehicle = _CTRL_MOD.find_front_vehicle
max_curvature_ahead = _CTRL_MOD.max_curvature_ahead
nearest_border_match = _CTRL_MOD.nearest_border_match
nearest_lane_match = _CTRL_MOD.nearest_lane_match
norm_angle = _CTRL_MOD.norm_angle
offset_trajectory_between = _CTRL_MOD.offset_trajectory_between
offset_trajectory_lateral = _CTRL_MOD.offset_trajectory_lateral
parking_slots = _CTRL_MOD.parking_slots
polyline_project = _CTRL_MOD.polyline_project
point_at_s = _CTRL_MOD.point_at_s
rect_corners = _CTRL_MOD.rect_corners
rect_distance = _CTRL_MOD.rect_distance
smooth_trajectory = _CTRL_MOD.smooth_trajectory
speed_control = _CTRL_MOD.speed_control
steering_control = _CTRL_MOD.steering_control

# parking_slot_center / parking_slot_contains 在 (2).py 中被移除，
# 就地补齐；函数体来自 single_car_controller(1).py，签名不变。
def parking_slot_center(slot) -> Vector3:
    """车位中心点。"""
    return Vector3(slot.pos_x, slot.pos_y, 0.0)


def parking_slot_contains(slot, point: Vector3, margin: float = 0.0) -> bool:
    """点是否落在车位矩形内（按车位朝向展开，margin 为额外容差）。"""
    yaw = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
    c, s = math.cos(yaw), math.sin(yaw)
    dx = point.x - slot.pos_x
    dy = point.y - slot.pos_y
    along = dx * c + dy * s
    lat = -dx * s + dy * c
    length = float(getattr(slot, "length", None) or 6.0)
    width = float(getattr(slot, "width", None) or 2.5)
    return (abs(along) <= length / 2.0 + margin
            and abs(lat) <= width / 2.0 + margin)

try:  # keyboard 仅用于手动重开/跳关，没有也不影响自动运行
    import keyboard
except ImportError:  # pragma: no cover - 取决于运行环境
    keyboard = None


# ---- 元素 5 垂直泊车：直接调用 D:\tacecar\single_car_controller.py 的实现 ----
# 该文件是已验证可用的单场景垂直泊车流程（沿车道驶过空位到准备点 →
# 停稳挂倒挡 → 规划圆弧/Bézier 曲线倒入两车中间 → 保持 5s）。这里以
# 独立实例加载它，只把元素 5 的泊车阶段交给它，避免与 controller33 的
# park7 状态机互相覆盖。
import importlib.util as _importlib_util
from pathlib import Path as _Path

_VPARK_MODULE_NAME = "single_car_controller_vertical_park"


def _locate_vertical_park_file() -> _Path:
    candidates = [
        _CTRL_PATH,  # single_car_controller(2).py 内含完整垂直泊车实现
        _Path(__file__).resolve().parents[3] / "single_car_controller.py",
        _Path(r"D:\tacecar\single_car_controller.py"),
    ]
    for path in candidates:
        if path.is_file():
            return path
    raise FileNotFoundError(
        "未找到垂直泊车实现 single_car_controller.py："
        + "；".join(str(p) for p in candidates))


_VPARK_PATH = _locate_vertical_park_file()
_VPARK_SPEC = _importlib_util.spec_from_file_location(
    _VPARK_MODULE_NAME, str(_VPARK_PATH))
if _VPARK_SPEC is None or _VPARK_SPEC.loader is None:
    raise ImportError(f"无法加载垂直泊车实现：{_VPARK_PATH}")
_VPARK_MODULE = _importlib_util.module_from_spec(_VPARK_SPEC)
_VPARK_SPEC.loader.exec_module(_VPARK_MODULE)
_VPARK = _VPARK_MODULE.SingleCarController

# 元素 5 自定义倒车圆弧半径：实测满舵实际半径约 3.35m（曲率≈0.30/m），
# 取 3.40m 留一点余量。
_VP_CUSTOM_R = 3.40


def _custom_vpark_plan(vp, msg) -> bool:
    """按实车可达半径生成「直线→90°圆弧→直线」倒车路径。

    外部规划器把圆弧半径上限压在 4.2m，而仿真车满舵实际只能到约
    3.35m，二者不一致会让 90° 圆弧提前转完、车头多转 6~8°，最终斜
    着压到车位白线。这里直接用可达半径出路径，并要求圆弧在车位口
    之前结束，最后沿车位轴线直着倒进去，保证入位时车身已摆正。
    """
    target = getattr(vp, "_park_target", None)
    nose = getattr(vp, "_park_nose", None)
    if target is None or nose is None:
        return False
    ux, uy = nose
    nu = math.hypot(ux, uy)
    if nu < 1e-6:
        return False
    ux, uy = ux / nu, uy / nu
    vx, vy = -uy, ux
    cx, cy = target.x, target.y
    pos = ego_pos(msg)
    yaw = ego_yaw_rad(msg)
    du = (pos.x - cx) * ux + (pos.y - cy) * uy
    dv = (pos.x - cx) * vx + (pos.y - cy) * vy
    rx, ry = -math.cos(yaw), -math.sin(yaw)
    e0 = (rx * ux + ry * uy, rx * vx + ry * vy)
    ne = math.hypot(*e0)
    if ne < 1e-6:
        return False
    e0 = (e0[0] / ne, e0[1] / ne)
    e1 = (-1.0, 0.0)
    delta = norm_angle(math.atan2(e1[1], e1[0]) - math.atan2(e0[1], e0[0]))
    # 只在起始姿态接近垂直时接管，否则交给外部规划器
    if not (math.radians(70.0) <= abs(delta) <= math.radians(110.0)):
        return False
    sign = 1.0 if delta >= 0.0 else -1.0
    l0 = (-e0[1], e0[0])
    ca, sa = math.cos(delta), math.sin(delta)
    ld = (l0[0] * ca - l0[1] * sa, l0[0] * sa + l0[1] * ca)
    det = e0[0] * e1[1] - e1[0] * e0[1]
    if abs(det) < 1e-6:
        return False
    R = _VP_CUSTOM_R
    adx = sign * R * (l0[0] - ld[0])
    ady = sign * R * (l0[1] - ld[1])
    Dx, Dy = -du - adx, -dv - ady
    s0 = (Dx * e1[1] - e1[0] * Dy) / det
    s1 = (e0[0] * Dy - Dx * e0[1]) / det
    if s0 < -0.05 or s1 < -0.05:
        return False        # 准备点不到位：让外部按失败流程补进后重试
    s0, s1 = max(0.0, s0), max(0.0, s1)

    local = []
    n0 = max(1, int(math.ceil(s0 / 0.10)))
    for i in range(n0 + 1):
        t = s0 * i / n0
        local.append((du + e0[0] * t, dv + e0[1] * t))
    p1 = local[-1]
    icx = p1[0] + sign * R * l0[0]
    icy = p1[1] + sign * R * l0[1]
    bx, by = -sign * R * l0[0], -sign * R * l0[1]
    n_arc = max(2, int(math.ceil(abs(delta) * R / 0.10)))
    for i in range(1, n_arc + 1):
        a = delta * i / n_arc
        c, s = math.cos(a), math.sin(a)
        local.append((icx + bx * c - by * s, icy + bx * s + by * c))
    p2 = local[-1]
    n1 = max(1, int(math.ceil(s1 / 0.10)))
    for i in range(1, n1 + 1):
        t = s1 * i / n1
        local.append((p2[0] + e1[0] * t, p2[1] + e1[1] * t))
    pts = [(cx + ux * p[0] + vx * p[1],
            cy + uy * p[0] + vy * p[1]) for p in local]

    def _cum(path):
        out = [0.0]
        for i in range(1, len(path)):
            out.append(out[-1] + math.hypot(path[i][0] - path[i - 1][0],
                                            path[i][1] - path[i - 1][1]))
        return out

    vp._park_path = pts
    vp._park_path_len = _cum(pts)
    vp._park_vertical_curv = 1.0 / R
    vp._park_v_arc = None
    vp._park_v_rear_path = vp._park_shift_rear_path(pts)
    vp._park_v_rear_len = _cum(vp._park_v_rear_path)
    try:
        vehicles = vp._park_vertical_neighbors(msg)
        clear = vp._park_vertical_path_clearance(pts, vehicles, msg)
        line_clear = vp._park_vertical_path_line_clearance(pts, msg)
        slot_clear = vp._park_vertical_slot_clearance(pts, msg)
    except Exception:       # noqa: BLE001 - 校核失败时退回外部规划器
        traceback.print_exc()
        return False
    vp._park_vertical_clear = clear
    print(f"[park-v] 自定义倒车路径：R={R:.2f}m s0={s0:.2f} s1={s1:.2f} "
          f"邻车间隙 {clear:.2f}m 黄线间隙 {line_clear:.2f}m "
          f"车位侧线余量 {slot_clear:.2f}m "
          f"起点=({pos.x:.2f},{pos.y:.2f},{math.degrees(yaw):.1f}°)")
    return True


# 连续场景 1 的基准用时（秒），用于时间附加分估算
CONTINUOUS_SCENE1_BASE_TIME = 180.0


# ==================== 连续场景 2 评分常量表 ====================
# 依据《连续场景评分规则》第 3 章（难度 Level1，基准用时 210s）。
# 通用规则：
#   · 压线：单实线 / 双黄线 / 道路边线三类各扣一次，重复压同类不再追加；
#   · 碰撞：-5×v（v 为碰撞时车速）；
#   · 加速度：每元素 |a|≤5m/s² 加 10 分；
#   · 默认限速 60km/h，超速每元素 -10 分；
#   · 每元素得分下限 0 分；
#   · 超时会自动重开该元素（该元素分数清零），跳关则本场时间附加分全部作废。
CONTINUOUS_SCENE2_BASE_TIME = 210.0
CONTINUOUS_ACCEL_BONUS = 10.0
CONTINUOUS_DEFAULT_SPEED_LIMIT_KMH = 60.0
CONTINUOUS_LINE_TYPES = ("单实线", "双黄线", "道路边线")

CONTINUOUS_SCENE2_ELEMENTS = (
    {
        "idx": 1,
        "name": "连续转弯",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,       # 压线：每类线扣 20 分
        "collision": False,       # 无碰撞扣分条款
        "hold_5s": False,
        "note": "S 形双反向弯，蓝色检查点在出口",
    },
    {
        "idx": 2,
        "name": "车辆直行",
        "score": 100,
        "time_limit": 100,        # 全场时限最紧
        "line_penalty": 10,
        "collision": False,
        "hold_5s": False,
        "note": "单车道长直路，守住车道中心即可",
    },
    {
        "idx": 3,
        "name": "环岛驶入驶出",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,       # 规则未列碰撞与信号灯条款
        "hold_5s": False,
        "note": "实景为多车道环岛：内岛边线与外侧边线都是禁压线",
    },
    {
        "idx": 4,
        "name": "车辆变道",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "左车道→右车道；到同一车道终点不算完成，须过目标车道检查点",
    },
    {
        "idx": 5,
        "name": "左侧车道超车",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": True,
        "hold_5s": False,
        "note": "自车与慢车同在右车道；只允许借左车道超越，"
                "检查点仅在右车道，超越后必须并回右车道",
    },
    {
        "idx": 6,
        "name": "车辆跟随",
        "score": 100,
        "time_limit": 100,
        "line_penalty": 10,
        "collision": True,
        "hold_5s": False,
        "note": "前车匀速；全程间隔≥5m，小于 5m 一次性扣 20；"
                "一段时后前车驶离（或消失或加速）",
    },
    {
        "idx": 7,
        "name": "平行车道泊车",
        "score": 200,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": True,
        "hold_5s": True,
        "note": "三个平行车位，最左为空、中右各停一辆绿车；"
                "驶过空位后倒车入位，停稳保持 5s",
    },
)

SCENE2_ELEMENT_SCORE = sum(
    e["score"] for e in CONTINUOUS_SCENE2_ELEMENTS)                  # 800
SCENE2_ACCEL_BONUS_MAX = (
    CONTINUOUS_ACCEL_BONUS * len(CONTINUOUS_SCENE2_ELEMENTS))        # 70
SCENE2_TIME_BONUS_MAX = 0.1 * CONTINUOUS_SCENE2_BASE_TIME            # 21
SCENE2_MAX_SCORE = (SCENE2_ELEMENT_SCORE + SCENE2_ACCEL_BONUS_MAX
                    + SCENE2_TIME_BONUS_MAX)                          # 891

# ==================== 连续场景 3（难度 Level2）====================
# 规则第 4 章：8 个元素，元素满分 1000，整场基准用时 285s。
# 与场景 2 的差异：
#   * 新增「十字路口通行」（200 分）：闯红灯按速度 -5v，碰撞 -5v，
#     两条车道均可；控制器已有 CROSSROADS 状态处理信号灯；
#   * 新增「匝道行驶」：回头弯引道，需提前限速避免扫线；
#   * 泊车为「垂直车道泊车」（200 分，到位保持 5s）；
#   * 直行、跟随时限仍为 100s，是最容易超时重开的两个元素。
CONTINUOUS_SCENE3_ELEMENTS = (
    {
        "idx": 1,
        "name": "车辆直行",
        "score": 100,
        "time_limit": 100,
        "line_penalty": 10,
        "collision": False,
        "hold_5s": False,
        "note": "双车道直行到蓝色检查点；时限仅 100s",
    },
    {
        "idx": 2,
        "name": "环岛驶入、驶出",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "单车道环岛，逆时针驶入并驶出",
    },
    {
        "idx": 3,
        "name": "连续转弯",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "连续 U 弯蛇形路，曲率大，需压住横向加速度",
    },
    {
        "idx": 4,
        "name": "十字路口通行",
        "score": 200,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": True,
        "hold_5s": False,
        "note": "信号灯路口；闯红灯按速度 -5v，碰撞 -5v；两条车道均可",
    },
    {
        "idx": 5,
        "name": "匝道行驶",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "回头弯引道，入弯速度需限制，避免扫到道路边线",
    },
    {
        "idx": 6,
        "name": "车辆跟随",
        "score": 100,
        "time_limit": 100,
        "line_penalty": 10,
        "collision": True,
        "hold_5s": False,
        "note": "间距≥5m，小于 5m 一次性扣 20；前车不定速且会驶离",
    },
    {
        "idx": 7,
        "name": "车辆变道",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "左车道→右车道；到同一车道终点不算完成",
    },
    {
        "idx": 8,
        "name": "垂直车道泊车",
        "score": 200,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": True,
        "hold_5s": True,
        "note": "路边垂直车位，两侧有车；到位停稳保持 5s 才得分",
    },
)

SCENE3_ELEMENT_SCORE = sum(
    e["score"] for e in CONTINUOUS_SCENE3_ELEMENTS)                  # 1000
SCENE3_ACCEL_BONUS_MAX = (
    CONTINUOUS_ACCEL_BONUS * len(CONTINUOUS_SCENE3_ELEMENTS))        # 80
SCENE3_TIME_BONUS_MAX = 0.1 * 285.0                                  # 28.5
SCENE3_MAX_SCORE = (SCENE3_ELEMENT_SCORE + SCENE3_ACCEL_BONUS_MAX
                    + SCENE3_TIME_BONUS_MAX)                          # 1108.5

# 当前整场是否为 8 元素的连续场景 3：仅由 report_continuous 按静态元素
# 个数置位。场景 1（5 元素）、场景 2（7 元素）始终为 False，因此原有
# 评分口径完全不变；这样可避免场景 1 里同名的「车辆直行/连续转弯/
# 车辆跟随/车辆变道/垂直车道泊车」被误当成场景 3 的分值。
_ACTIVE_CONTINUOUS_SCENE3 = False

# ==================== 连续场景 4 评分常量 ====================
# 《连续场景评分规则》第 5 章（Level2）：12 个元素、基础分 1500、基准
# 用时 480s。只有静态元素个数为 12 时启用（见 _ACTIVE_CONTINUOUS_SCENE4），
# 场景 1/2/3 一律不命中，行为与原来完全一致。
CONTINUOUS_SCENE4_ELEMENTS = (
    {
        "idx": 1,
        "name": "车辆直行",
        "score": 100,
        "time_limit": 100,
        "line_penalty": 10,
        "collision": False,
        "hold_5s": False,
        "note": "双车道直行到蓝色检查点；100s 是最紧的时限",
    },
    {
        "idx": 2,
        "name": "连续转弯",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "S 形连续弯，单车道，压住横向加速度",
    },
    {
        "idx": 3,
        "name": "环岛驶入、驶出",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "十字口驶入环岛，绕行后右侧驶出",
    },
    {
        "idx": 4,
        "name": "车辆跟随",
        "score": 100,
        "time_limit": 100,
        "line_penalty": 10,
        "collision": True,
        "hold_5s": False,
        "note": "间距 ≥5m，小于 5m 一次性扣 20；前车不定速且会驶离",
    },
    {
        "idx": 5,
        "name": "十字路口通行",
        "score": 200,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": True,
        "hold_5s": False,
        "note": "信号灯路口；闯红灯按速度 -5v；两条车道均可",
    },
    {
        "idx": 6,
        "name": "复杂路况超车",
        "score": 200,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": True,
        "hold_5s": False,
        "note": "双车道多辆慢车；仅限指定道路到达检查点",
    },
    {
        "idx": 7,
        "name": "匝道行驶",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "U 形匝道；直走不出匝道不得分",
    },
    {
        "idx": 8,
        "name": "车辆紧急停止",
        "score": 100,
        "time_limit": 100,
        "line_penalty": 10,
        "collision": True,
        "hold_5s": False,
        "note": "停在前车中心 5m 处保持 5s；误差 e 扣 10×max(e-0.2,0)；变道绕行＝失败",
    },
    {
        "idx": 9,
        "name": "辅路驶入、驶出",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "辅路汇入主路后再驶出；直走不得分",
    },
    {
        "idx": 10,
        "name": "车辆变道",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "左车道→右车道；到同一车道终点不算完成",
    },
    {
        "idx": 11,
        "name": "车辆切出",
        "score": 100,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": False,
        "hold_5s": False,
        "note": "锥桶封闭段切出绕行；到同一车道终点不算完成",
    },
    {
        "idx": 12,
        "name": "平行车道泊车",
        "score": 200,
        "time_limit": 200,
        "line_penalty": 20,
        "collision": True,
        "hold_5s": True,
        "note": "路边平行车位，两侧有车；到位停稳保持 5s",
    },
)

SCENE4_ELEMENT_SCORE = sum(
    e["score"] for e in CONTINUOUS_SCENE4_ELEMENTS)                  # 1500
SCENE4_ACCEL_BONUS_MAX = (
    CONTINUOUS_ACCEL_BONUS * len(CONTINUOUS_SCENE4_ELEMENTS))        # 120
SCENE4_TIME_BONUS_MAX = 0.1 * 480.0                                  # 48
SCENE4_MAX_SCORE = (SCENE4_ELEMENT_SCORE + SCENE4_ACCEL_BONUS_MAX
                    + SCENE4_TIME_BONUS_MAX)                          # 1668

# 当前整场是否为 12 元素的连续场景 4：仅由 report_continuous 置位。
# 场景 1/2/3 元素数为 5/7/8，始终为 False，因此评分口径完全不变。
_ACTIVE_CONTINUOUS_SCENE4 = False

# 连续场景编号 → 基准用时：按静态元素个数区分（5/7/8/12/14 互不重复）
CONTINUOUS_BASE_TIME_BY_COUNT = {
    5: 180.0,    # 连续场景 1
    7: 210.0,    # 连续场景 2
    8: 285.0,    # 连续场景 3
    12: 480.0,   # 连续场景 4
    14: 810.0,   # 连续场景 5
}


def scene2_spec_for(name: str) -> dict | None:
    """按元素名匹配连续场景 2 的评分常量。

    用于评分自检时取准确的基础分与压线扣分：场景 2 里环岛、超车、
    变道等 100 分元素每类压线扣 20，只有直行与跟随扣 10；仅按
    名称启发式会把环岛/超车误判成 10 分档。
    匹配不到返回 None，调用方回退到原有启发式（场景 1 走这条路）。
    """
    key = (name or "").replace("、", "").replace(" ", "")
    if not key:
        return None
    # 「复杂路况超车」不属于场景 2，先排除，避免被「超车」误命中
    if "复杂" in key:
        return None
    for spec in CONTINUOUS_SCENE2_ELEMENTS:
        k = spec["name"].replace("、", "")
        if k in key or key in k:
            return spec
    return None


def scene3_spec_for(name: str) -> dict | None:
    """按元素名匹配连续场景 3 的评分常量；非 8 元素整场返回 None。

    场景 1 里也含「车辆直行/连续转弯/车辆跟随/车辆变道/垂直车道泊车」，
    与场景 3 重名；必须先用 `_ACTIVE_CONTINUOUS_SCENE3` 做整场门控，
    否则会把场景 1 的 100 分元素误判成 200 分（垂直泊车）。
    """
    if not _ACTIVE_CONTINUOUS_SCENE3:
        return None
    key = (name or "").replace("、", "").replace(" ", "")
    if not key:
        return None
    for spec in CONTINUOUS_SCENE3_ELEMENTS:
        k = spec["name"].replace("、", "")
        if k in key or key in k:
            return spec
    return None


def scene4_spec_for(name: str) -> dict | None:
    """按元素名匹配连续场景 4 的评分常量；非 12 元素整场返回 None。

    场景 4 与场景 1/2/3 有大量同名元素（车辆直行、连续转弯、车辆跟随、
    车辆变道等），因此必须先用 `_ACTIVE_CONTINUOUS_SCENE4` 做整场门控；
    否则会把场景 1 的 100 分元素误判成 200 分。
    """
    if not _ACTIVE_CONTINUOUS_SCENE4:
        return None
    key = (name or "").replace("、", "").replace(" ", "")
    if not key:
        return None
    for spec in CONTINUOUS_SCENE4_ELEMENTS:
        k = spec["name"].replace("、", "")
        if k in key or key in k:
            return spec
    return None


class ContinuousSceneController(SingleCarController):
    """在多元素连续场景中逐元素复用单场景控制律。"""

    # ---- 弯道内轮差保护（连续场景 1 的 S 弯 / 直角弯）----
    # 长车身过弯时内侧后角比车中心更贴近内线（内轮差）。曲率超过
    # CURVE_MARGIN_KNEE 后，每 1/m 追加 CURVE_MARGIN_GAIN 米额外余量，
    # 最多追加 CURVE_MARGIN_CAP 米，让纯追踪提前远离内线。
    CURVE_MARGIN_KNEE = 0.08      # 1/m，约 R < 12.5m 开始介入
    CURVE_MARGIN_GAIN = 1.20      # 每 1/m 追加的余量
    CURVE_MARGIN_CAP = 0.20       # 追加余量上限 m

    # ---- 连续场景 4 十字路口：通过速度与红灯兜底 ----
    # 旧实现全程压到 8m/s（28.8km/h），场景 4 的路口元素要跑 50s。
    # 这里只在接近停止线时按信号灯收速，其余路段按整场巡航速度走。
    CROSSROADS_THROUGH_SPEED = 12.0   # m/s ≈ 43.2km/h（<60km/h 限速）
    CROSSROADS_EXIT_SPEED = 9.0       # 元素末段/出路口稳定速度 m/s
    CROSSROADS_EXIT_DIST = 25.0       # 距检查点该距离内按出口速度 m
    CROSSROADS_FORCE_GO_SPEED = 2.0   # 保底放行速度 m/s（闯灯按 5v 扣分）
    # 红灯最长等待：只有「灯态卡死不变」才放行，且必须留足元素时限余量。
    # 原 25s 会在正常长红灯周期里直接闯过去（-5v），这里放宽到 90s。
    CROSSROADS_RED_WAIT_LIMIT = 90.0
    CROSSROADS_UNKNOWN_WAIT = 8.0     # 灯态识别不到的停线等待上限 s
    CROSSROADS_STOP_DECEL = 3.5       # 停线规划减速度 m/s²（硬刹可达约 4.6）
    CROSSROADS_MIN_TIME_LEFT = 30.0   # 元素剩余时间低于该值才允许保底放行 s

    # ---- 直线方向盘稳定层（跟随/直行/巡航共用）----
    # 平台推荐轨迹每帧都在滑动，2~3m 前瞻的纯追踪会把厘米级抖动放大成
    # 方向盘左右摇摆。直线上改用小增益回中 + 死区保持。
    STRAIGHT_CURV_TOL = 0.008         # 1/m，约 R>125m 视为直线
    STRAIGHT_LAT_LIMIT = 0.35         # 横向偏差超过该值不再按直线处理 m
    STRAIGHT_HDG_LIMIT = math.radians(6.0)
    STRAIGHT_LAT_DEADBAND = 0.10      # 横向死区 m（内不修正）
    STRAIGHT_HDG_DEADBAND = math.radians(1.0)
    STRAIGHT_LAT_GAIN = 0.90          # 横向误差 → 转角
    STRAIGHT_HDG_GAIN = 1.10          # 航向误差 → 转角
    STEER_FILTER_GAIN = 0.35          # 转向一阶平滑
    STEER_SLEW_PER_FRAME = 0.10       # 每帧最大转角变化（按 dt 折算）

    # ---- 直线「方向盘归零」----
    # 用户要求：直线段方向盘角度为 0 且不变。进入锁定后按限幅速率收到
    # 0 并保持 0，不再逐帧计算，直到出现下列「特殊情况」才退出：
    #   · 前方 20m 内曲率变大（进弯前必须提前打方向）
    #   · 横向偏差 > 退出阈值（已经明显偏离车道）
    #   · 航向与车道夹角 > 退出阈值（车身不平行）
    #   · 有避线/车道回中/变道等横向偏移需求（lateral_hint）
    # 进入锁定要同时满足更严的进入阈值，避免在车道边缘来回进出。
    STRAIGHT_HOLD_CURV_AHEAD = 20.0   # 前视曲率距离 m（提前进弯）
    STRAIGHT_HOLD_ENTER_LAT = 0.15    # 进入锁定的横向偏差上限 m
    STRAIGHT_HOLD_ENTER_HDG = math.radians(1.5)
    STRAIGHT_HOLD_ENTER_STEER = 0.15  # 进入归零时的转角上限（先收敛再归零）
    STRAIGHT_HOLD_EXIT_LAT = 0.35     # 退出锁定的横向偏差 m
    STRAIGHT_HOLD_EXIT_HDG = math.radians(3.0)
    STRAIGHT_HOLD_HINT = 0.12         # 横向偏移需求超过该值即退出锁定 m

    def __init__(self, cfg: Config | None = None):
        super().__init__(cfg)

        # 连续场景专用参数（Config 是普通类，可直接补默认值）
        if not hasattr(self.cfg, "CONTINUOUS_LAT_ACCEL"):
            self.cfg.CONTINUOUS_LAT_ACCEL = self.cfg.LAT_ACCEL_LIMIT
        if not hasattr(self.cfg, "CONTINUOUS_CURVE_LOOKAHEAD"):
            self.cfg.CONTINUOUS_CURVE_LOOKAHEAD = self.cfg.CURVE_LOOKAHEAD
        if not hasattr(self.cfg, "STRAIGHT_SPEED_CONTINUOUS"):
            self.cfg.STRAIGHT_SPEED_CONTINUOUS = 11.0
        if not hasattr(self.cfg, "CONTINUOUS_MAX_SPEED_MPS"):
            self.cfg.CONTINUOUS_MAX_SPEED_MPS = 16.0      # 57.6km/h
        if not hasattr(self.cfg, "CONTINUOUS_PARK_APPROACH_DIST"):
            self.cfg.CONTINUOUS_PARK_APPROACH_DIST = 15.0
        if not hasattr(self.cfg, "CONTINUOUS_PARK_APPROACH_SPEED"):
            self.cfg.CONTINUOUS_PARK_APPROACH_SPEED = 5.0
        if not hasattr(self.cfg, "CONTINUOUS_VERTICAL_FAR_APPROACH_DIST"):
            self.cfg.CONTINUOUS_VERTICAL_FAR_APPROACH_DIST = 20.0
        if not hasattr(self.cfg, "CONTINUOUS_PARALLEL_FAR_APPROACH_DIST"):
            self.cfg.CONTINUOUS_PARALLEL_FAR_APPROACH_DIST = 20.0

        # 元素 5 垂直泊车：single_car_controller.py 的独立实例
        self._vpark = None
        self._vpark_ready = False
        self._vpark_log_t = -1e9
        self._vp_rev_thr = 0.0
        self._vp_rev_brk = 0.0

        self._continuous = False
        self._lat_accel_limit = self.cfg.LAT_ACCEL_LIMIT
        self._curve_lookahead = self.cfg.CURVE_LOOKAHEAD
        # 所有禁压线边界（单实线/双黄线/道路边线），行驶段主动避线
        # 用它同时守住两侧：既不能压双黄线，也不能压道路边线。
        self._lx_all_borders: list[list[tuple[float, float]]] = []
        # 行驶段主动避线的平滑横向偏移（正值=向左）
        self._line_offset_f = 0.0
        self._lx_park_near_started = False
        self._lx_edge_warned = False
        self._lx_deep_target = False
        self._lx_park_near_started = False
        self._parallel_park_started = False
        # 直线方向盘锁定状态（见 _steer_command）
        self._straight_hold = False
        self._hold_cooldown = 0.0
        self._beam_t = 0.0
        self._beam_log_t = -1e9
        self._sim_dt_t = None
        self._sim_dt_cache = None

        # ---- 元素切换状态 ----
        self._element_signature: tuple | None = None
        self._element_candidate: tuple | None = None
        self._element_candidate_frames = 0
        self._element_name = ""
        self._element_kind_name = ""
        self._element_class_kind: SceneKind | None = None
        self._element_index = -1
        self._element_start_used = 0.0
        self._element_prev_used: float | None = None
        self._element_time_limit = float("inf")

        # _element_durations 保持 [(名称, 用时)] 结构，兼容离线测试/外部统计
        self._element_durations: list[tuple[str, float]] = []
        self._element_notes: list[dict] = []
        self._total_element_time = 0.0
        self._used_time_resets = 0

        # ---- 当前元素评分遥测 ----
        self._element_max_speed = 0.0
        self._element_max_accel = 0.0
        self._element_min_margin = float("inf")
        self._element_line_touch = False
        # 车身角点（含侧边中点）到禁压线的最小余量，每帧由
        # _driving_line_avoid 刷新；inf 表示当前控制律未做车角测距。
        self._last_corner_margin = float("inf")

        # ---- 连续场景 3/4 十字路口：信号灯/停止线锁存 ----
        self._cross_line_xy: tuple[float, float] | None = None
        self._cross_light_state: TrafficLightState | None = None
        self._cross_light_id = ""
        self._cross_light_remaining = 0.0
        self._cross_movement = "straight"
        self._cross_passed = False
        self._cross_committed = False
        self._cross_red_since: float | None = None
        self._cross_green_since: float | None = None
        self._cross_unknown_since: float | None = None
        self._cross_force_go = False
        self._cross_log_t = -1e9

    # ==================== 场景初始化 ====================
    def init_scene(self, static: SceneStaticData, msg: SimCarMsg | None = None):
        super().init_scene(static, msg)

        # 建立「全部禁压线」折线表：单实线、双黄线、道路边线都参与泊车
        # 两侧安全余量计算（基类 LineIndex 只用于测距，不带线型）。
        self._lx_all_borders = []
        if static is not None:
            for road in getattr(static, "roads", []) or []:
                for lane in getattr(road, "lanes", []) or []:
                    for border in (getattr(lane, "left_border", None),
                                   getattr(lane, "right_border", None)):
                        if border is None:
                            continue
                        if getattr(border, "type", None) not in FORBIDDEN_LINE_TYPES:
                            continue
                        pts = [(p.x, p.y)
                               for p in (getattr(border, "path_points", []) or [])]
                        if len(pts) >= 2:
                            self._lx_all_borders.append(pts)

        # 连续场景判定：非 VLA、且静态 sub_scenes 多于 1 个。
        try:
            n_sub = len(getattr(static, "sub_scenes", []) or [])
        except TypeError:
            n_sub = 0
        self._continuous = bool(
            static is not None
            and getattr(static, "vla_extension", None) is None
            and n_sub > 1
        )

        # 每次加载场景都重置元素状态，避免上一局残留
        self._element_signature = None
        self._element_candidate = None
        self._element_candidate_frames = 0
        self._element_name = ""
        self._element_kind_name = ""
        self._element_class_kind = None
        self._element_index = -1
        self._element_start_used = 0.0
        self._element_prev_used = None
        self._element_time_limit = float("inf")
        self._element_durations = []
        self._element_notes = []
        self._total_element_time = 0.0
        self._used_time_resets = 0
        self._element_max_speed = 0.0
        self._element_max_accel = 0.0
        self._element_min_margin = float("inf")
        self._element_line_touch = False

        if self._continuous:
            # 连续场景弯道更保守：降低横向加速度、加长曲率预瞄。
            self._lat_accel_limit = min(
                self.cfg.LAT_ACCEL_LIMIT, self.cfg.CONTINUOUS_LAT_ACCEL
            )
            self._curve_lookahead = max(
                self.cfg.CURVE_LOOKAHEAD, self.cfg.CONTINUOUS_CURVE_LOOKAHEAD
            )
            names = [getattr(s, "name", "") or "" for s in static.sub_scenes]
            self._element_count = len(names)
            print(f"[连续场景] 检测到 {len(names)} 个场景元素：{names}")
            print("[连续场景] 元素切换时将自动复位控制器状态")
        else:
            self._lat_accel_limit = self.cfg.LAT_ACCEL_LIMIT
            self._curve_lookahead = self.cfg.CURVE_LOOKAHEAD

        # 元素 5 的垂直泊车实例按同一份静态地图初始化
        self._init_vertical_park()

    def _init_vertical_park(self):
        """加载 single_car_controller.py 的垂直泊车实现（独立实例）。"""
        self._vpark = None
        self._vpark_ready = False
        if self._static is None:
            return
        try:
            self._vpark = _VPARK(_VPARK_MODULE.Config())
            self._vpark.cfg.PARK_SLOT_MAX_DIST = 80.0
            self._vpark.cfg.PARK_HOLD_TIME = 5.0
            # 连续场景 1 的车位紧贴车道：准备点的横向偏移由 _control_park7
            # 按「可实现的圆弧半径」动态计算，这里不再固定偏移。
            self._vpark.cfg.PARK_VERTICAL_STAGE_OFFSET = 0.0
            # 接近限速取 8m/s 与巡航衔接：远段 v=sqrt(2·1.5·s) 仍大于 8，
            # 切换瞬间不会从 8m/s 急刹到 5m/s（实测该台阶产生 -7m/s²，
            # 是元素 5 加速度超限的来源）；进入 21m 内后按 1.5m/s² 平滑减速。
            self._vpark.cfg.PARK_VERTICAL_APPROACH_SPEED = 8.0
            self._vpark.cfg.PARK_VERTICAL_APPROACH_DECEL = 1.5
            self._vpark.cfg.PARK_VERTICAL_APPROACH_TIMEOUT = 15.0
            # 实测满舵（steering=+1.0）实际曲率约 0.24/m（R≈4.2m），
            # 原规划 3.1~3.5m 半径物理上不可达，倒车必然切内角蹭邻车。
            # 按可达半径 4.4m 规划（曲率 0.227/m），前轮只用到约 93% 行程。
            self._vpark.cfg.PARK_VERTICAL_MAX_CURV = 1.0 / 4.4
            # 车位宽 2.5m、自车宽 2.18m，左右各只有约 0.16m 余量：
            # 收紧到位容差，并降低倒车速度，保证最终姿态在车位白线内。
            self._vpark.cfg.PARK_VERTICAL_REACH_DIST = 0.15
            self._vpark.cfg.PARK_VERTICAL_ALIGN_TOL = 0.06
            self._vpark.cfg.PARK_VERTICAL_REVERSE_SPEED = 0.30
            self._vpark.init_scene(self._static)
            print("[连续场景] 元素5 垂直泊车已加载："
                  f"{_VPARK_PATH}")
        except Exception:  # noqa: BLE001 - 加载失败时退回 park7
            traceback.print_exc()
            self._vpark = None
            print("[连续场景] 垂直泊车外部实现加载失败，退回 controller33 park7")

    # ==================== 元素识别 ====================
    def _static_element_names(self) -> list[str]:
        if self._static is None:
            return []
        return [getattr(s, "name", "") or "" for s in self._static.sub_scenes]

    def _match_element_index(self, name: str,
                             end_point) -> int:
        """在静态 sub_scenes 中定位当前元素下标（日志/分类兜底用）。"""
        names = self._static_element_names()
        if not names:
            return -1

        # 1) 动态名与静态名完全一致
        for i, n in enumerate(names):
            if n and n == name:
                return i

        # 2) 一方包含另一方（平台可能加前后缀）
        for i, n in enumerate(names):
            if n and name and (n in name or name in n):
                return i

        # 3) 名称完全不可用时，用元素终点（蓝色检查点）就近匹配
        if end_point is not None and self._static is not None:
            best, best_d = -1, float("inf")
            for i, s in enumerate(self._static.sub_scenes):
                ep = getattr(s, "end_point", None)
                if ep is None:
                    continue
                d = distance_2d(ep, end_point)
                if d < best_d:
                    best, best_d = i, d
            if best >= 0 and best_d <= 5.0:
                return best
        return -1

    def _element_display_name(self, name: str, end_point) -> str:
        """选出能正确分类的元素名（静态名 ↔ 动态名互为兜底）。"""
        names = self._static_element_names()
        idx = self._match_element_index(name, end_point)
        dynamic_kind = self.classify_scene(name)
        if 0 <= idx < len(names):
            static_name = names[idx]
            # 静态名有明确类别时优先用静态名
            if self.classify_scene(static_name) != SceneKind.DRIVE:
                return static_name
            # 静态名只是普通行驶时，动态名若更具体则用动态名
            if dynamic_kind != SceneKind.DRIVE:
                return name
            return static_name
        return name

    def _next_static_element_kind(self) -> SceneKind | None:
        """按静态子场景顺序返回下一元素的场景类别。"""
        names = self._static_element_names()
        idx = self._element_index
        if 0 <= idx < len(names) - 1:
            return self.classify_scene(names[idx + 1])
        return None

    @staticmethod
    def _refine_element_kind(kind: SceneKind, msg: SimCarMsg,
                             end_point) -> SceneKind:
        """名称没给出关键词时，用停车位障碍物兜底识别泊车元素。"""
        if kind != SceneKind.DRIVE or end_point is None:
            return kind
        for ob in msg.obstacles:
            if ob.type != ObstacleType.PARKING_SLOT:
                continue
            center = parking_slot_center(ob)
            if (distance_2d(center, end_point) <= 4.0
                    or parking_slot_contains(ob, end_point, margin=3.0)):
                return SceneKind.VERTICAL_PARK
        return kind

    # ==================== 元素切换 / 重开检测 ====================
    def _maybe_switch_element(self, msg: SimCarMsg):
        """检测「进入下一元素」和「超时自动重开」，并复位控制器。"""
        if not self._continuous:
            return

        st = msg.scene_status
        name = st.sub_scene_name or ""
        ep = st.end_point

        # 元素签名：名称 + 限时 + 终点。终点用 0.1m 精度，避免浮点抖动。
        sig = (
            name,
            round(st.time_limit, 3),
            ((round(ep.x, 1), round(ep.y, 1)) if ep is not None else None),
        )
        now = st.used_time

        if self._element_signature is None:
            self._start_element(msg, sig, name, ep, now)
            return

        prev_used = (self._element_prev_used
                     if self._element_prev_used is not None else now)
        prev_sig = self._element_signature
        if sig[0] == prev_sig[0]:
            same_element = sig[2] == prev_sig[2]
        else:
            same_element = False

        # used_time 回退超过 0.5s → 超时重开 / 进入下一元素时计时归零
        time_reset = now + 0.5 < prev_used

        if sig == prev_sig and not time_reset:
            self._element_candidate = None
            self._element_candidate_frames = 0
            self._element_prev_used = now
            return

        if not time_reset:
            # 全局计时下，元素切换需连续 2 帧确认，过滤瞬时抖动
            if sig == self._element_candidate:
                self._element_candidate_frames += 1
            else:
                self._element_candidate = sig
                self._element_candidate_frames = 1
            if self._element_candidate_frames < 2:
                self._element_prev_used = now
                return

        # ---- 记录上一元素用时 ----
        if time_reset and same_element:
            dur = prev_used                     # 超时重开：最后一帧的计时
            reason = "超时/重开"
        else:
            dur = max(0.0, prev_used - self._element_start_used)
            reason = "进入下一元素"

        if time_reset:
            self._used_time_resets += 1

        old_name = self._element_kind_name or self._element_name
        self._element_durations.append((old_name, dur))
        self._total_element_time += dur
        self._element_notes.append({
            "name": old_name,
            "duration": dur,
            "limit": self._element_time_limit,
            "reason": reason,
            "max_speed": self._element_max_speed,
            "max_accel": self._element_max_accel,
            "min_margin": self._element_min_margin,
            "line_touch": self._element_line_touch,
        })
        print(f"[连续场景] {reason}: {old_name} 用时 {dur:.1f}s"
              f"（限时 {self._element_time_limit:.0f}s）")

        self._element_signature = sig
        self._element_candidate = None
        self._element_candidate_frames = 0
        self._start_element(msg, sig, name, ep, now)

    def _start_element(self, msg: SimCarMsg, sig, name: str, ep, now: float):
        self._element_signature = sig
        self._element_name = name
        self._element_kind_name = self._element_display_name(name, ep)
        self._element_index = self._match_element_index(name, ep)
        self._element_start_used = now
        self._element_prev_used = now
        self._element_time_limit = msg.scene_status.time_limit
        self._reset_element_state()

        kind = self._refine_element_kind(
            self.classify_scene(self._element_kind_name), msg, ep
        )
        self._element_class_kind = kind
        self._apply_scene_kind(kind)

        total = len(self._static_element_names())
        label = (f"{self._element_index + 1}/{total}"
                 if self._element_index >= 0 else f"?/{total}")
        print(f"[连续场景] 开始元素 {label}: {self._element_kind_name}"
              f"（动态名={name}，限时={msg.scene_status.time_limit:.0f}s）"
              f" → {self.state_kind_name(kind)}")
        self._apply_scene3_speed_profile()
        self._apply_scene4_speed_profile()

    # ==================== 连续场景 3 车速配置 ====================
    # [连续场景3] 行驶时间压缩 | 任务：8 元素整场提高巡航/过弯速度
    def _apply_scene3_speed_profile(self):
        """仅当整场为 8 元素（连续场景 3）时提高车速，缩短总用时。

        场景 3 共 8 个元素、基准 285s，其中直行/跟随各只有 100s；
        原连续场景配置（直行 11m/s、变道 12m/s、横向 2.2m/s²）是按
        场景 2 的 7 元素调的，跑到场景 3 会明显偏慢、容易吃满 200s。
        这里只在 8 元素整场生效；一旦切回场景 1（5 元素）或场景 2
        （7 元素），会把保存的原值还原，因此不影响原有场景表现。
        """
        keys = (
            "TARGET_SPEED", "STRAIGHT_SPEED_CONTINUOUS", "LANE_CHANGE_SPEED",
            "CONTINUOUS_LAT_ACCEL", "CONTINUOUS_CURVE_LOOKAHEAD",
            "ROUNDABOUT_LAT_ACCEL", "ROUNDABOUT_CURVE_LOOKAHEAD",
        )
        base = getattr(self, "_scene3_speed_base", None)
        if len(self._static_element_names()) == 8:
            if base is None:
                self._scene3_speed_base = {
                    k: getattr(self.cfg, k, None) for k in keys}
            # 16m/s=57.6km/h 仍低于 60km/h 限速；横向 3.6 仍在 4.0 上限内
            self.cfg.TARGET_SPEED = 16.0
            self.cfg.STRAIGHT_SPEED_CONTINUOUS = 14.5
            # 场景 3 的变道只有约 38m：14m/s 会让纯追踪切内角压道路
            # 边线，降到场景 2 已验证的 12m/s；元素限时 200s 足够。
            self.cfg.LANE_CHANGE_SPEED = 12.0
            # 连续转弯实测 195.9s/200s，距超时只剩 4s。把横向加速度和
            # 预瞄对齐场景 4 的实测值（3.6 / 14m），不再提前老远减速；
            # 预期降到 ~175s，摆脱超时重开风险。
            self.cfg.CONTINUOUS_LAT_ACCEL = 3.6
            self.cfg.CONTINUOUS_CURVE_LOOKAHEAD = 14.0
            # 环岛原来被曲率限速压到 1.3m/s（4.7km/h），单个元素 126s。
            # 横向 1.5→2.5、预瞄 40→15，环内速度约提升 1.6 倍，
            # 同时保留足够余量不压环内实线。
            self.cfg.ROUNDABOUT_LAT_ACCEL = 2.5
            self.cfg.ROUNDABOUT_CURVE_LOOKAHEAD = 15.0
            # 这两个值在 __init__ 里缓存过，改 cfg 不会自动生效，必须同步
            self._lat_accel_limit = min(
                self.cfg.LAT_ACCEL_LIMIT, self.cfg.CONTINUOUS_LAT_ACCEL)
            self._curve_lookahead = self.cfg.CONTINUOUS_CURVE_LOOKAHEAD
        elif base is not None:
            # 切回其他场景：还原原始速度配置
            for k, v in base.items():
                if v is not None:
                    setattr(self.cfg, k, v)
            self._scene3_speed_base = None
            if self._continuous:
                self._lat_accel_limit = min(
                    self.cfg.LAT_ACCEL_LIMIT, self.cfg.CONTINUOUS_LAT_ACCEL)
                self._curve_lookahead = max(
                    self.cfg.CURVE_LOOKAHEAD,
                    self.cfg.CONTINUOUS_CURVE_LOOKAHEAD)
            else:
                self._lat_accel_limit = self.cfg.LAT_ACCEL_LIMIT
                self._curve_lookahead = self.cfg.CURVE_LOOKAHEAD

    # ==================== 连续场景 4 车速配置 ====================
    # [连续场景4] 12 元素整场 | 任务：巡航/过弯速度按场景 4 重新设定
    def _apply_scene4_speed_profile(self):
        """仅当整场为 12 元素（连续场景 4）时调整车速。

        场景 4 基准 480s、12 个元素，平均 40s/元素，时间压力小于场景 3，
        但含「复杂路况超车（双车道密集慢车）」与「十字路口」，横纵向
        余量要留足：巡航 14m/s(50.4km/h)、直行 13m/s、变道/超车 12m/s、
        横向 2.6m/s²。切回场景 1/2/3 时还原原值，不影响原有表现。
        """
        keys = (
            "TARGET_SPEED", "STRAIGHT_SPEED_CONTINUOUS", "LANE_CHANGE_SPEED",
            "CONTINUOUS_LAT_ACCEL", "CONTINUOUS_CURVE_LOOKAHEAD",
        )
        base = getattr(self, "_scene4_speed_base", None)
        if len(self._static_element_names()) == 12:
            if base is None:
                self._scene4_speed_base = {
                    k: getattr(self.cfg, k, None) for k in keys}
            # 14m/s=50.4km/h 距 60km/h 限速留足余量；横向 2.6 仍低于 4.0
            self.cfg.TARGET_SPEED = 15.5
            self.cfg.STRAIGHT_SPEED_CONTINUOUS = 14.5
            self.cfg.LANE_CHANGE_SPEED = 13.5
            # 场景 4 连续转弯是一段很长的蛇形弯，按 2.6m/s² 只有 ~3.5m/s，
            # 200s 跑不完会被判超时并从头重开。提高到 3.6m/s²（仍 <4.0），
            # 预瞄从 26m 收到 14m，避免提前老远就为弯道减速。
            self.cfg.CONTINUOUS_LAT_ACCEL = 3.6
            self.cfg.CONTINUOUS_CURVE_LOOKAHEAD = 14.0
            # 这两个值在 __init__ 里缓存过，改 cfg 不会自动生效，必须同步
            self._lat_accel_limit = min(
                self.cfg.LAT_ACCEL_LIMIT, self.cfg.CONTINUOUS_LAT_ACCEL)
            self._curve_lookahead = self.cfg.CONTINUOUS_CURVE_LOOKAHEAD
        elif base is not None:
            for k, v in base.items():
                if v is not None:
                    setattr(self.cfg, k, v)
            self._scene4_speed_base = None
            if self._continuous:
                self._lat_accel_limit = min(
                    self.cfg.LAT_ACCEL_LIMIT, self.cfg.CONTINUOUS_LAT_ACCEL)
                self._curve_lookahead = max(
                    self.cfg.CURVE_LOOKAHEAD,
                    self.cfg.CONTINUOUS_CURVE_LOOKAHEAD)
            else:
                self._lat_accel_limit = self.cfg.LAT_ACCEL_LIMIT
                self._curve_lookahead = self.cfg.CURVE_LOOKAHEAD

    def _reset_element_state(self):
        """元素切换时复位所有「跨元素不能复用」的控制器状态。"""
        # 速度/加速度估计
        self._last_time = None
        self._last_speed = None
        self._dt = 1.0 / 30.0
        self._accel_f = 0.0
        self._a_raw = 0.0
        self._target_speed_f = None
        self._steer_f = 0.0
        self._steer_cmd = 0.0
        self._steer_cmd_t = None
        self._sim_dt_t = None
        self._sim_dt_cache = None
        # 新元素重新判断是否进入直线方向盘锁定
        self._straight_hold = False
        self._hold_cooldown = 0.0
        self._beam_t = 0.0
        self._beam_log_t = -1e9
        self._last_cross_track = 0.0
        self._last_target_speed = 0.0
        self._throttle_cap = self.cfg.U_TURN_START_THROTTLE
        self._brake_cap = self.cfg.U_TURN_START_BRAKE

        # 直行锁存
        self._straight_braking = False
        self._straight_done = False
        self._straight_last_throttle = 0.0

        # 泊车 / 转弯 / 信号灯流程
        self._reset_park()
        self._reset_left_turn()
        self._reset_green_state()
        self._lane_match = None
        # 元素 5 的垂直泊车实例也按新元素复位（重开时从头泊车）
        self._vpark_ready = False
        self._vpark_log_t = -1e9
        self._vp_rev_thr = 0.0
        self._vp_rev_brk = 0.0
        if self._vpark is not None:
            self._vpark._reset_park()

        # 停止线/前车统计（新元素重新累计）
        self._stop_line_front_dist = float("inf")
        self._stop_line_dist = float("inf")
        self._stop_line_ahead = float("inf")
        self._last_front_gap = float("inf")
        self._min_front_gap = float("inf")
        self._last_end_distance = float("inf")
        self._min_end_distance = float("inf")
        self._last_body_margin = float("inf")
        self._last_corner_margin = float("inf")
        self._line_offset_f = 0.0
        self._lx_park_near_started = False
        self._lx_edge_warned = False
        self._lx_deep_target = False
        self._lx_park_near_started = False
        # 平行泊车：新元素重新判定接管时机
        self._parallel_park_started = False
        self._lane_change_steer = 0.0
        self._park_stall_since = None
        self._park_stall_logged = False

        # 当前元素评分遥测
        self._element_max_speed = 0.0
        self._element_max_accel = 0.0
        self._element_min_margin = float("inf")
        self._element_line_touch = False

        # ---- 连续场景 3/4 十字路口：信号灯/停止线锁存 ----
        # 停止线用推荐轨迹上的世界坐标锁存（不用弧长，避免平台轨迹窗口
        # 滑动导致 s 坐标跳变）；灯态每帧更新，识别短暂丢失时沿用上一帧。
        self._cross_line_xy: tuple[float, float] | None = None
        self._cross_light_state: TrafficLightState | None = None
        self._cross_light_id = ""
        self._cross_light_remaining = 0.0
        self._cross_movement = "straight"
        self._cross_passed = False
        self._cross_committed = False
        self._cross_red_since = None
        self._cross_green_since = None
        self._cross_unknown_since = None
        self._cross_force_go = False
        self._cross_log_t = -1e9
        # 基类 report() 的十字路口评分自检读取这些字段；本类自己控制
        # 路口时也要按元素复位并累计，否则报告永远显示 red_stops=0。
        self._reset_line_crossing()
        self._cross_red_stops = 0
        self._cross_red_stopped = False
        self._cross_red_violation = False
        self._cross_red_violation_speed = 0.0
        self._cross_head_gap = float("inf")
        self._cross_signal_state = None

        # ---- 左侧超车状态机：重开当前元素时从头规划 ----
        self._reset_overtake5()
        # ---- 复杂路况超车（场景 4 元素 6）：一次左并 → 超越 → 回并 ----
        # 基类只在 used_time 回退时复位这些状态；连续场景里元素切换
        # 由 _maybe_switch_element 处理，必须在这里同步复位，否则重开
        # 元素后会沿用上一次的变道进度。
        self._cx_phase = "CRUISE"
        self._cx_lane_offsets = None
        self._cx_base_off = 0.0
        self._cx_target_off = 0.0
        self._cx_path_from = 0.0
        self._cx_path_to = 0.0
        self._cx_path_start = 0.0
        self._cx_ramp = self.cfg.COMPLEX_RAMP_MIN
        self._cx_committed = False
        self._cx_reason = "idle"
        self._cx_log_t = -1e9
        self._cx_last_throttle = 0.0
        self._cx_last_brake = 0.0
        self._cx_last_steer = 0.0
        self._cx_center_steer = 0.0

    @staticmethod
    def state_kind_name(kind: SceneKind) -> str:
        # 变道在本版 single_car_controller(2).py 里归在 DRIVE 类别下，
        # 由 _control_lane_change 处理，SceneKind 没有 LANE_CHANGE。
        names = {
            SceneKind.DRIVE: "CRUISE/轨迹跟踪",
            SceneKind.VERTICAL_PARK: "VERTICAL_PARK/垂直泊车",
            SceneKind.PARALLEL_PARK: "PARALLEL_PARK/平行泊车",
            SceneKind.SLOPE_PARK: "SLOPE_PARK/斜坡泊车",
        }
        return names.get(kind, kind.name)

    def _apply_scene_kind(self, kind: SceneKind):
        """切换场景类别，并同步基类用于 report() 的 _saw_* 标志。"""
        if kind == SceneKind.HOLD_GAP and self.scene_kind != kind:
            self._reset_green_state()
        self.scene_kind = kind

        # 标志表以基类 SCENE_SAW_ATTR 为准，避免在子类里重复维护
        # 一张与新版本 SceneKind 不一致的表（旧表引用了本版并不存在的
        # LANE_CHANGE / COMPLEX_OVERTAKE，会在首帧直接 AttributeError）。
        self._mark_scene_seen(kind)

        if kind == SceneKind.OVERTAKE:
            self._saw_overtake = True
            self._overtake_stop_at_end = True

    def _refresh_scene_kind(self, msg: SimCarMsg):
        """连续场景中，元素类别以本元素开始时锁存的类别为准。"""
        if not self._continuous:
            super()._refresh_scene_kind(msg)
            return
        name = msg.scene_status.sub_scene_name
        if not name:
            return
        kind = self._element_class_kind
        if kind is None:
            base_name = self._element_kind_name or name
            kind = self.classify_scene(base_name)
        if kind != self.scene_kind:
            self._apply_scene_kind(kind)

    # ==================== 每帧决策 ====================
    def decide(self, msg: SimCarMsg) -> VehicleControl:
        # 每帧先清空车角余量：只有做了车角测距的控制律（巡航/变道/
        # 直行）才会刷新它，泊车等其它路径沿用车中心估算。
        self._last_corner_margin = float("inf")
        # 控制律本帧若声明「必须刹住」（红灯停线等），下面的加速度兜底
        # 不能再按 4.0m/s² 把刹车砍掉。
        self._hard_stop = False
        vc = super().decide(msg)
        if self._continuous:
            # 全程统计（时间附加分/限速/加速度加分自检）
            self._max_speed = max(
                self._max_speed, abs(msg.main_vehicle.speed))
            # 元素切换/重开瞬间平台会把车瞬移回起点，speed/位置会跳变，
            # 单帧差分算出 20+ m/s² 的伪加速度。跳过切换后 0.5s 再累计，
            # 避免自检把真实元素误判成 |a|>5（场景 4 的 12 元素尤其明显）。
            settled = ((msg.scene_status.used_time - self._element_start_used)
                       >= 0.5)
            if settled and math.isfinite(self._a_raw):
                self._max_abs_accel = max(
                    self._max_abs_accel, abs(self._a_raw), abs(self._accel_f))

                # 当前元素统计
                self._element_max_speed = max(
                    self._element_max_speed, abs(msg.main_vehicle.speed))
                self._element_max_accel = max(
                    self._element_max_accel,
                    abs(self._a_raw), abs(self._accel_f))
            # 取中心估算与车角实测的较小值：弯道里最先压线的是车角
            margin = min(self._last_body_margin, self._last_corner_margin)
            if math.isfinite(margin):
                self._element_min_margin = min(
                    self._element_min_margin, margin)
                if margin < 0.0:
                    self._element_line_touch = True

            # 全局加速度最后保险：动态段踏板 4.0m/s² 封顶。
            # 规则按合成加速度判 |a|≤5：弯道横向最多约 2.5m/s²，
            # 纵向留到 4.0 时合成 sqrt(4²+2.5²)=4.72，仍有余量。
            speed_abs = abs(msg.main_vehicle.speed)
            a_cap = max(3.0, self.cfg.MAX_ACCEL - 1.0)
            if self.scene_kind == SceneKind.VERTICAL_PARK:
                # 泊车段（含 170m 接近段）把纵向加速度压到 ±2.0m/s²：
                # 平台会持续检查加速度上下限，柔和加减速既避免报错，
                # 也让到位姿态更稳、不甩尾。
                a_cap = 2.0
            # 「必须刹住」时放宽到 4.6m/s²：平台一帧约 0.7s，按 4.0
            # 砍刹车后实测减速度只有 2.2~2.5m/s²（刹车命令被削到 0.30
            # 后又被削），红灯停止线前 28m 开始收速仍然会以 5m/s 越线。
            a_cap_brake = (max(a_cap, 4.6) if self._hard_stop else a_cap)
            vc.throttle = min(
                vc.throttle,
                a_cap / max(self.cfg.A_FULL_THROTTLE, 1e-3))
            if speed_abs > 0.005:
                vc.brake = min(
                    vc.brake,
                    a_cap_brake / max(self.cfg.A_FULL_BRAKE, 1e-3))
            if speed_abs > 0.10:
                if self._accel_f < -4.0 or self._a_raw < -4.0:
                    vc.brake = min(vc.brake, 0.62 if self._hard_stop else 0.30)
                if self._accel_f > 4.0 or self._a_raw > 4.0:
                    vc.throttle = min(vc.throttle, 0.45)
        vc = self._scene3_ramp_speed_cap(msg, vc)
        vc = self._scene3_speed_limit_cap(msg, vc)
        vc = self._scene4_guards(msg, vc)
        if (self._continuous and len(self._static_element_names()) == 12
                and "连续转弯" in (self._element_kind_name or "")):
            self._scene4_curve_debug(msg)
        return vc

    # ==================== 连续场景 3 专项 ====================
    # [连续场景3] 全程硬限速 | 任务：把瞬时速度压在 60km/h 以下，杜绝超速扣分
    def _scene3_speed_limit_cap(self, msg: SimCarMsg, vc):
        """连续场景 3 全程硬限速：瞬时速度不超过 15.8m/s（约 56.9km/h）。

        规则默认限速 60km/h，每个元素只要瞬时超速就扣 10 分。场景 3 的
        TARGET_SPEED=16.0m/s（57.6km/h）本身已低于 60，但下坡滑行或速度
        环超调会让瞬时速度冲到 16.7m/s 以上触发扣分。这里给一个硬上限，
        余量 3km/h，确保任何瞬时都不越线。仅 8 元素整场（连续场景 3）
        生效，场景 1/2 不受影响；泊车等低速元素正常速度远低于此，无副作用。
        """
        if not self._continuous:
            return vc
        if len(self._static_element_names()) != 8:
            return vc
        cap = 15.8  # m/s ≈ 56.9km/h，留 3km/h 余量不碰 60km/h 红线
        speed = abs(msg.main_vehicle.speed)
        if speed > cap:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, min(0.70, 0.20 * (speed - cap)))
        elif speed > cap - 0.5:
            # 接近上限时收油，靠滑行回落，避免反复刹-冲
            vc.throttle = min(vc.throttle, 0.05)
        return vc

    # [连续场景4] 连续转弯定位遥测 | 任务：确认是否绕圈/未到检查点
    def _scene4_curve_debug(self, msg: SimCarMsg):
        """每 2s 打印一次位置与到终点距离，用于定位连续转弯超时。

        只打印，不改变任何控制指令；仅场景 4 的「连续转弯」元素调用。
        """
        used = msg.scene_status.used_time
        if used - getattr(self, "_s4dbg_t", -1e9) < 2.0:
            return
        self._s4dbg_t = used
        pos = ego_pos(msg)
        ep = msg.scene_status.end_point
        d_ep = distance_2d(pos, ep) if ep is not None else float("nan")
        print(f"[s4curve] used={used:.1f}s pos=({pos.x:.1f},{pos.y:.1f}) "
              f"d_ep={d_ep:.1f}m spd={msg.main_vehicle.speed:.2f} "
              f"tgt={self._last_target_speed:.2f} steer={self._steer_f:.2f}")

    # ==================== 连续场景 4 专项守卫 ====================
    # [连续场景4] 全程守卫 | 任务：硬限速 + 「车辆跟随」≥5m 间距
    def _scene4_guards(self, msg: SimCarMsg, vc):
        """场景 4 全程硬限速与跟车间距保护。

        · 瞬时速度压到 15.8m/s（约 56.9km/h），杜绝 60km/h 超速扣分；
        · 「车辆跟随」元素要求与前车中心距 ≥5m，小于 5m 一次性扣 20，
          这里按中心距做软保护：接近时收油，过近时补制动。
        仅 12 元素整场（连续场景 4）生效，场景 1/2/3 直接返回原指令。
        """
        if not self._continuous or len(self._static_element_names()) != 12:
            return vc
        speed = abs(msg.main_vehicle.speed)
        cap = 15.8
        if speed > cap:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, min(0.70, 0.20 * (speed - cap)))
        elif speed > cap - 0.5:
            vc.throttle = min(vc.throttle, 0.05)

        name = getattr(self, "_element_kind_name", "") or ""
        # 紧急停止元素由专用流程控制，这里不介入
        if "跟随" in name and "紧急" not in name:
            pos = ego_pos(msg)
            front = find_front_vehicle(
                msg, pos, ego_yaw_rad(msg), self.cfg)
            if front is not None:
                gap = distance_2d(pos, Vector3(
                    float(front.pos_x), float(front.pos_y), pos.z))
                if gap < 5.0:
                    vc.throttle = 0.0
                    vc.brake = max(
                        vc.brake, min(0.80, 0.10 + 0.30 * (5.0 - gap)))
                elif gap < 5.6:
                    vc.throttle = min(vc.throttle, 0.10)
        return vc

    # [连续场景3] 匝道行驶 | 任务：回头弯入弯限速
    def _scene3_ramp_speed_cap(self, msg: SimCarMsg, vc):
        """匝道行驶元素把目标速度压到 8m/s（约 29km/h）。

        场景 3 的匝道是一段回头弯，曲率半径小。CRUISE 的曲率限速通常
        到 10~12m/s 才开始收油，入弯时车头已贴近内线；提前压到 8m/s
        可留出转向余量，避免扫到道路边线（每类压线 -20）。
        仅对名称含「匝道」的元素生效，场景 1/2 没有该元素，不受影响。
        """
        if not self._continuous:
            return vc
        name = getattr(self, "_element_kind_name", "") or ""
        if "匝道" not in name:
            return vc
        cap = 8.0
        speed = abs(msg.main_vehicle.speed)
        if speed > cap + 0.5:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, min(0.60, 0.15 * (speed - cap)))
        elif speed > cap:
            vc.throttle = min(vc.throttle, 0.0)
            vc.brake = max(vc.brake, 0.10)
        return vc

    # ==================== 连续场景 4 紧急停止 ====================
    # [连续场景4] 车辆紧急停止 | 任务：跟车到前车后方 5m 停稳并保持 5s
    def _control_stop(self, msg: SimCarMsg) -> VehicleControl:
        """场景 4（12 元素）的「车辆紧急停止」交给专用实现。

        基类 `_control_stop` 在「按终点停车」和「按前车中心 5m 停车」
        之间二选一，但连续场景里终点往往是元素末端的蓝色检查点（位于
        前车之后），直接按终点开过去会贴上前车；而只按前车停车又可能
        错过平台指定的红色停车点。这里把两者融合：终点若位于自车与
        前车之间就按终点精确停车，否则退化为「前车中心 5m」。
        其它场景（1/2/3）与「车辆停止」元素仍走基类实现，行为不变。
        """
        name = (f"{self._element_kind_name} "
                f"{msg.scene_status.sub_scene_name or ''}")
        # 12 元素 = 连续场景 4；1 元素 = 单独调试「车辆紧急停止」时也启用。
        # 其它场景（1/2/3）没有该元素，行为完全不变。
        if (self._continuous
                and len(self._static_element_names()) in (1, 12)
                and "紧急" in name):
            return self._control_emergency_stop4(msg)
        return super()._control_stop(msg)

    def _control_emergency_stop4(self, msg: SimCarMsg) -> VehicleControl:
        """元素 8 专用：跟车 → 停到指定点 → 保持 5s。

        规则要点（连续场景评分规则 4.2-8）：
          · 100s 内完成，满分 100；
          · 必须停在指定位置，误差 e 扣 10×max(e-0.2, 0)；
          · 变道绕行、不停车视为场景失败 → 全程只沿推荐轨迹行驶；
          · 停车 5s 后前车驶离/消失才判定结束；
          · 压线每类 -10，碰撞 -5×v，|a|≤5 每元素 +10。
        控制上：巡航阶段低速跟随前车，接近停车点用 v=sqrt(2·a·s)
        曲线收速，末端蠕行贴合，停稳后锁定制动保持。
        """
        cfg = self.cfg
        self._saw_stop = True
        self._update_longitudinal_state(msg)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        used = msg.scene_status.used_time
        half_len = msg.main_vehicle.length * 0.5

        # 元素切换 / 重开时用 (元素下标, 起始时刻) 识别并复位内部状态
        sig = (self._element_index, self._element_start_used)
        if getattr(self, "_es4_sig", None) != sig:
            self._es4_sig = sig
            self._es4_hold = False
            self._es4_hold_t = 0.0
            self._es4_last_used = None
            self._es4_log_t = -1e9
        dt = 0.0
        if self._es4_last_used is not None:
            dt = min(0.5, max(0.0, used - self._es4_last_used))
        self._es4_last_used = used

        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        # 只沿推荐轨迹纯追踪，绝不主动变道（变道不停车=失败）
        vc.steering = steering_control(pos, yaw, speed, msg.trajectory, cfg)

        # 起步 0.6s 稳压：先让挡位/动力接合，油门刹车都给 0
        if used < 0.6:
            self._last_target_speed = 0.0
            return vc

        # ---- 前车信息（同车道最近车辆）----
        front = find_front_vehicle(msg, pos, yaw, cfg)
        front_clear = float("inf")
        front_center = float("inf")
        v_front = 0.0
        if front is not None:
            front_center = distance_2d(
                pos, Vector3(float(front.pos_x), float(front.pos_y), pos.z))
            lead_len = float(getattr(front, "length", 0.0) or 4.6)
            front_clear = max(0.0, front_center - half_len - lead_len * 0.5)
            v_front = math.hypot(float(getattr(front, "vel_x", 0.0)),
                                 float(getattr(front, "vel_y", 0.0)))

        # ---- 停车点：平台终点与前车车尾 5m 取更近的可信值 ----
        stop_d = float("inf")
        src = "none"
        target = self._target_point(msg)
        if target is not None:
            along = ((target.x - pos.x) * math.cos(yaw)
                     + (target.y - pos.y) * math.sin(yaw))
            if front is not None:
                # 终点要落在「前车后方 5m」附近才可信：既不能在前车之后
                # （那是元素末端的蓝色检查点），也不能远早于该停车点
                # （否则是起点或别处的点）。
                expect = front_center - cfg.FOLLOW_GAP
                if 0.0 < along < front_center - 0.8 and along > expect - 6.5:
                    stop_d = along
                    src = "end"
            elif along > 0.0:
                # 前车还没出现：先把终点当作大致的停车点低速接近
                stop_d = along
                src = "end"
        if not math.isfinite(stop_d) and front is not None:
            # 规则与基类一致，按「前车中心点 5m」计（FOLLOW_GAP=5.0）
            stop_d = front_center - cfg.FOLLOW_GAP
            src = "lead"

        # ---- 目标速度 ----
        if front is not None and v_front > 0.5 and not self._es4_hold:
            # 前车还在走：跟车，按相对速度预留制动距离
            v_safe = (math.sqrt(v_front * v_front
                                + 2.0 * 2.0 * max(stop_d, 0.0))
                      if math.isfinite(stop_d) else v_front + 2.0)
            target_v = max(0.0, min(v_front + 1.2, v_safe, 12.0))
        elif not math.isfinite(stop_d):
            # 既无前车也无终点：低速直行等前车出现，避免冲过停车点
            target_v = 4.0
        elif stop_d <= 0.15:
            target_v = 0.0
        elif stop_d <= 0.70:
            target_v = min(0.35 * stop_d, 0.12)          # 蠕行贴合指定点
        else:
            target_v = min(8.0, math.sqrt(2.0 * 1.2 * (stop_d - 0.05)))

        near_point = math.isfinite(stop_d) and stop_d <= 0.18
        if (near_point and speed <= 0.10) or self._es4_hold:
            # 停稳保持：平台统计保持 5s，期间不动、不转向
            if near_point and speed <= 0.12:
                if not self._es4_hold:
                    self._es4_hold = True
                    self._es4_hold_t = 0.0
                    print(f"[estop4] 已停到指定点：误差 {stop_d:+.2f}m"
                          f"（目标源={src}），开始保持 5s")
                self._es4_hold_t += dt
            vc.throttle = 0.0
            vc.brake = 0.10 if speed > 0.03 else 0.06
            # 前车驶离（加速并拉开距离）→ 解除保持，交回平台判定结束
            if v_front > 0.8 and front_clear > cfg.FOLLOW_GAP + 1.0:
                self._es4_hold = False
                self._es4_hold_t = 0.0
            target_v = 0.0
        else:
            thr, brk = speed_control(
                speed, target_v, cfg, dt if dt > 1e-3 else None)
            # 平缓加减速：油门折合 ≤2.0m/s²、刹车折合 ≤4.0m/s²
            vc.throttle = min(thr, 2.0 / max(cfg.A_FULL_THROTTLE, 1e-3))
            vc.brake = min(brk, 4.0 / max(cfg.A_FULL_BRAKE, 1e-3))

        # 碰撞保护：车尾净距过小立即重刹（碰撞 -5×v 优先于加速加分）。
        # 阈值放在 0.35m，避免和「中心点 5m」的停车目标互相打架。
        if front is not None and front_clear < 0.35:
            vc.throttle = 0.0
            vc.brake = 1.0

        self._last_target_speed = target_v
        self._last_end_distance = stop_d if math.isfinite(stop_d) else 0.0
        if used - self._es4_log_t >= 1.0:
            self._es4_log_t = used
            gap_txt = (f"{front_clear:.2f}m" if math.isfinite(front_clear)
                       else "inf")
            sd_txt = f"{stop_d:+.2f}m" if math.isfinite(stop_d) else "inf"
            print(f"[estop4] used={used:.1f}s v={speed:.2f} "
                  f"vf={v_front:.2f} clearance={gap_txt} "
                  f"stop_d={sd_txt}({src}) hold={self._es4_hold_t:.1f}s "
                  f"target={target_v:.2f}")
        return vc

    # ==================== 连续场景 3 十字路口 ====================
    # [连续场景3] 十字路口通行 | 任务：红灯停线、绿灯限速通过、守住黄线
    def _li_control(self, msg: SimCarMsg) -> VehicleControl:
        """连续场景的十字路口改走本文件实现。

        (2).py 的 ``STATE_HANDLERS`` 把 CROSSROADS 固定分派给 li.py 路口
        管线。该管线在场景 3 的路口实测失控：车速冲到 16m/s（超速）、
        横向误差累积到 18m（压双黄线/冲上中央分隔带），红灯停稳后绿灯
        起步又满油满舵卡死在原地。这里只复用它的信号灯与停止线识别，
        横向仍用推荐轨迹纯追踪 + 主动避线，纵向自己做红灯停车与限速。
        """
        if self._continuous and self.scene_kind == SceneKind.CROSSROADS:
            return self._control_crossroads_continuous(msg)
        return super()._li_control(msg)

    def _crossroads_stop_line(self, msg: SimCarMsg):
        """锁存本路口的停止线投影点，并刷新灯态/剩余时间。

        返回推荐轨迹上的 ``(x, y)``（停止线处），识别不到返回 None。
        停止线用世界坐标锁存：平台 ``msg.trajectory`` 可能是滑动窗口，
        按时线弧长 s 锁存会随窗口滑动跳变；世界坐标不受影响。

        灯/停止线分两级识别，任一级失败都不影响另一级：

          1. li 管线的 ``_li_find_signal``（按道路连通关系挑灯）；
          2. 直接遍历 ``msg.traffic_light_groups`` 就近匹配
             （``_cross_signal_fallback``）：li 的横向容差只有 12m、且
             要求停止线在灯前，灯柱斜置或停止线在灯后时会整个漏掉——
             漏掉就等于没有停止线，车辆会直接闯红灯。

        灯识别不到时不再凭空停车，只沿用已锁存的停止线并刷新灯态。
        """
        li = self._li_intersection
        if li is None or self._static is None:
            return self._cross_line_xy
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        try:
            path = li._select_path(msg)
            s_now, _d, _i = path.project(pos.x, pos.y)
            movement = _CTRL_MOD._li_planned_movement(path, s_now)
            sig = _CTRL_MOD._li_find_signal(
                msg, self._static, path, s_now, li.cfg, movement)
        except Exception:  # noqa: BLE001 - 识别失败时沿用上一帧锁存
            return self._cross_line_xy

        if sig is not None:
            line_xy = path.point_at(sig.s_stop_line)
            light_id = str(sig.light_id)
            state = sig.state
            remaining = self._finite_remaining(
                getattr(sig, "remaining", 0.0))
        else:
            fallback = self._cross_signal_fallback(
                msg, path, s_now, movement)
            if fallback is None:
                # 车头贴近/越过停止线后 li 可能不再返回该灯；按锁存
                # 的灯 id 直接刷新灯态，避免「灯已变绿、控制器还停在
                # 红灯」而一直等下去。
                self._refresh_cross_light_by_id(msg)
                return self._cross_line_xy
            line_xy, light_id, state, remaining = fallback

        if self._cross_passed:
            # 本元素若经过多个路口：已通过上一个停止线后，只有前方
            # 25m 以外的「新停止线」才重新接管，避免在同一路口内
            # 把对向/横向灯误当成下一个灯又停一次。
            d_new = ((line_xy[0] - pos.x) * math.cos(yaw)
                     + (line_xy[1] - pos.y) * math.sin(yaw)
                     ) - msg.main_vehicle.length * 0.5
            if d_new < 25.0:
                return self._cross_line_xy
            print(f"[路口] 前方 {d_new:.1f}m 检测到下一个路口，重新接管")
            self._cross_passed = False
            self._cross_line_xy = None
            self._cross_light_id = ""
            self._cross_committed = False
            self._cross_red_since = None
            self._cross_green_since = None
            self._cross_unknown_since = None
            self._cross_force_go = False
            self._cross_red_stopped = False
        if (self._cross_line_xy is None
                or math.hypot(line_xy[0] - self._cross_line_xy[0],
                              line_xy[1] - self._cross_line_xy[1]) > 8.0):
            self._cross_line_xy = line_xy
        if light_id:
            self._cross_light_id = light_id
        # 同一停止线/相邻灯组：灯态与剩余时间按最新识别更新
        if state is not None:
            self._cross_light_state = state
        self._cross_light_remaining = remaining
        self._cross_movement = movement
        return self._cross_line_xy

    # ==================== 连续场景 3/4 十字路口：灯与停止线兜底识别 ====================
    # [连续场景3/4] 十字路口 | 任务：按规划方向取灯态，方向无灯时退回直行
    @staticmethod
    def _cross_state_for(light, movement: str):
        """返回 ``(灯态, 剩余时间)``；该方向没有灯态时退回直行灯态。"""
        state = None
        remaining = 0.0
        try:
            state, remaining = _CTRL_MOD._li_state_for_movement(
                light, movement or "straight")
        except Exception:  # noqa: BLE001 - 字段缺失时退回直行灯
            state = None
        if state is None:
            state = getattr(light, "straight_state", None)
            remaining = getattr(light, "straight_remaining_time", 0.0)
        return state, remaining

    # [连续场景3/4] 十字路口 | 任务：直接按轨迹投影就近匹配前方信号灯
    def _cross_signal_fallback(self, msg: SimCarMsg, path, s_now: float,
                               movement: str):
        """绕开 li 的严格条件，直接就近匹配前方信号灯（兜底）。

        li 的 ``_li_find_signal`` 要求：灯在轨迹横向 12m 以内、停止线
        必须在灯之前（``s_line >= ego_s - 0.5``）。实景里灯柱常挂在
        路口角上（横向 >12m），或静态数据只给了灯前的斑马线，任一条件
        不满足就返回 None，控制器于是「没有停止线」直接以巡航速度闯
        过去——这正是场景 4 路口闯红灯的主因。这里放宽到横向 20m、
        纵向 90m，任何灯都能兜住。

        返回 ``(停止线xy, 灯id, 灯态, 剩余时间)``，找不到返回 None。
        """
        best = None
        best_key = float("inf")
        for group in getattr(msg, "traffic_light_groups", []) or []:
            for light in getattr(group, "traffic_lights", []) or []:
                lpos = getattr(light, "position", None)
                if lpos is None:
                    continue
                s_light, d_light, _idx = path.project(
                    float(lpos.x), float(lpos.y))
                ds = s_light - s_now
                if ds < -3.0 or ds > 90.0:
                    continue
                if abs(d_light) > 20.0:
                    continue
                state, remaining = self._cross_state_for(light, movement)
                if state is None:
                    continue
                key = ds + 0.3 * abs(d_light)
                if key < best_key:
                    best_key = key
                    best = (light, s_light, state, remaining)
        if best is None:
            return None
        light, s_light, state, remaining = best
        s_line = None
        try:
            s_line = _CTRL_MOD._li_stop_line_s(
                self._static, light, path, s_now, s_light)
        except Exception:  # noqa: BLE001 - 静态数据缺字段时用灯前 6m
            s_line = None
        if s_line is None or s_line < s_now - 0.5:
            # 没有静态停止线：按「灯前 6m」估算，宁早停不越线
            s_line = s_light - 6.0
        if s_line < s_now - 0.5:
            return None
        x, y = path.point_at(s_line)
        return ((x, y), str(getattr(light, "id", "")), state,
                self._finite_remaining(remaining))

    @staticmethod
    def _finite_remaining(value) -> float:
        """绿灯/红灯剩余时间清洗：非数字或 NaN 一律按 0（未知）处理。"""
        try:
            remaining = float(value)
        except (TypeError, ValueError):
            return 0.0
        return remaining if math.isfinite(remaining) else 0.0

    def _refresh_cross_light_by_id(self, msg: SimCarMsg):
        """按锁存的灯 id 直接刷新灯态，不依赖停止线附近的路径投影。"""
        lid = self._cross_light_id
        if not lid:
            return
        for group in getattr(msg, "traffic_light_groups", []) or []:
            for light in getattr(group, "traffic_lights", []) or []:
                if str(getattr(light, "id", "")) != lid:
                    continue
                state, remaining = self._cross_state_for(
                    light, self._cross_movement or "straight")
                if state is None:
                    return
                self._cross_light_state = state
                self._cross_light_remaining = self._finite_remaining(remaining)
                return

    def _cross_light_object(self, msg: SimCarMsg):
        """返回锁存的交通灯对象（供基类越线快照使用）。"""
        lid = self._cross_light_id
        if not lid:
            return None
        for group in getattr(msg, "traffic_light_groups", []) or []:
            for light in getattr(group, "traffic_lights", []) or []:
                if str(getattr(light, "id", "")) == lid:
                    return light
        return None

    def _s4_cross_hazard(self, msg: SimCarMsg, pos: Vector3,
                         yaw: float) -> float | None:
        """返回路口内正前方最近车辆的纵向距离（仅场景 4 使用）。

        框选 14m × 横向 ±3.5m，包含横向驶过的车辆：横向车进入这个矩形
        时纵向距离很近，按距离补刹即可避免碰撞扣分。
        """
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        types = None
        ot = getattr(_CTRL_MOD, "ObstacleType", None)
        if ot is not None:
            types = {ot.CAR, ot.TRUCK, ot.BUS,
                     ot.SPECIAL_VEHICLE, ot.MOTORCYCLE}
        best = None
        for ob in getattr(msg, "obstacles", []) or []:
            if types is not None and ob.type not in types:
                continue
            dx = float(ob.pos_x) - pos.x
            dy = float(ob.pos_y) - pos.y
            fwd = dx * cos_y + dy * sin_y
            lat = abs(-dx * sin_y + dy * cos_y)
            if fwd <= 0.0 or fwd > 14.0 or lat > 3.5:
                continue
            best = fwd if best is None else min(best, fwd)
        return best

    def _cross_force_go_speed(self) -> float:
        """红灯停滞兜底放行速度：场景 4 降到 2m/s。

        闯红灯按 -5×v 计分，兜底越线速度越低罚分越少（2m/s=-10，
        原 5m/s=-25），且更容易在灯变红后及时停回。
        """
        if len(self._static_element_names()) == 12:
            return 2.0
        return self.CROSSROADS_FORCE_GO_SPEED

    def _cross_stop_approach(self, target: float, brake_floor: float,
                             d_stop: float, speed: float, v_allow: float,
                             d_front: float) -> tuple[float, float]:
        """停线速度曲线：返回 ``(目标速度, 刹车下限)``。

        远处按 v=sqrt(2·a·d) 平滑收速；车头到停车点 0.30m 内全刹停稳；
        实测车速高于允许速度时补制动（只加不减，不覆盖更强的刹车）。
        """
        if d_stop <= 0.30:
            return 0.0, 1.0
        if d_front < 0.0:
            return target, brake_floor
        target = min(target, max(0.8, v_allow))
        if speed > v_allow + 0.30:
            brake_floor = max(
                brake_floor, min(0.55, 0.25 * (speed - v_allow)))
        # 已经落后于停车曲线时，直接按「停下还需要多大减速度」给刹车：
        # 平台一帧约 0.7s，只靠速度环追 v_allow 会晚半帧，实测灯前
        # 12m 才开始收速就以 5m/s 越线（闯红灯 -25）。刹车行程按
        # 满刹 7.5m/s² 折算，上限 0.66（≈4.9m/s²，仍守住 |a|≤5）。
        need = speed * speed / (2.0 * max(d_stop, 0.05))
        if need > self.CROSSROADS_STOP_DECEL:
            brake_floor = max(brake_floor, min(0.62, need / 7.5))
        return target, brake_floor

    # ==================== 连续场景 3 十字路口（重写版） ====================
    # [连续场景3] 十字路口通行 | 任务：红灯停线、绿灯限速通过、守住黄线
    def _crossroads_light_plan(self, state, d_front: float, d_stop: float,
                               v_allow: float, speed: float,
                               remaining: float, used: float):
        """按灯态给出 ``(速度上限, 刹车下限)``，并维护等待计时。

        只做纵向决策；横向由调用方统一用推荐轨迹 + 避线偏移。
        规则依据：闯红灯 -5×v，所以宁可停在线上游，也不在红灯越线。
        """
        target_cap = float("inf")
        brake_floor = 0.0
        time_left = self._element_time_limit - used
        can_force_go = (math.isfinite(time_left)
                        and time_left < self.CROSSROADS_MIN_TIME_LEFT)

        if state != TrafficLightState.RED:
            self._cross_red_stopped = False

        if state == TrafficLightState.RED and not self._cross_committed:
            self._cross_unknown_since = None
            if not can_force_go and self._cross_force_go:
                self._cross_force_go = False
                print("[路口] 元素时间恢复充裕，取消保底放行")
            target_cap, brake_floor = self._cross_stop_approach(
                target_cap, brake_floor, d_stop, speed, v_allow, d_front)
            if d_stop <= 0.30 and speed <= 0.30:
                if not self._cross_red_stopped:
                    self._cross_red_stopped = True
                    self._cross_red_stops += 1
                    self._cross_head_gap = d_front
            # 停稳在线上游、红灯长期不变 → 只有元素快超时才低速放行
            if d_stop <= 0.60 and speed < 0.25:
                if self._cross_red_since is None:
                    self._cross_red_since = used
                waited = used - self._cross_red_since
                if can_force_go and waited >= self.CROSSROADS_RED_WAIT_LIMIT:
                    self._cross_force_go = True
                    print(f"[路口] 红灯已等待 {waited:.1f}s 仍不变"
                          f"（剩余 {time_left:.0f}s），低速谨慎放行")
            else:
                self._cross_red_since = None
            if self._cross_force_go:
                target_cap = min(target_cap, self._cross_force_go_speed())
                brake_floor = 0.0
            return target_cap, brake_floor

        if state == TrafficLightState.YELLOW and not self._cross_committed:
            self._cross_red_since = None
            self._cross_unknown_since = None
            brake_dist = speed * speed / (2.0 * self.CROSSROADS_STOP_DECEL)
            if d_stop > brake_dist + 1.0:
                return self._cross_stop_approach(
                    target_cap, brake_floor, d_stop, speed, v_allow, d_front)
            # 黄灯已停不住：承诺通过，之后不再被灯色拉回减速
            self._cross_committed = True
            return target_cap, brake_floor

        if state == TrafficLightState.GREEN:
            self._cross_red_since = None
            self._cross_unknown_since = None
            can_stop = d_stop > speed * speed / (2.0 * self.CROSSROADS_STOP_DECEL)
            if (not self._cross_committed and remaining > 0.5
                    and d_front > 4.0 and can_stop):
                t_reach = d_front / max(speed, 1.0)
                if remaining < t_reach + 1.0:
                    # 赶不上本轮绿灯且还能停住：停在线上游等下一轮
                    target_cap, brake_floor = self._cross_stop_approach(
                        target_cap, brake_floor, d_stop, speed, v_allow,
                        d_front)
                    if d_stop <= 0.60 and speed < 0.25:
                        if self._cross_green_since is None:
                            self._cross_green_since = used
                        elif used - self._cross_green_since >= 3.0:
                            # 剩余时间固定/不刷新：别在原地等死
                            self._cross_committed = True
                            target_cap = min(self.CROSSROADS_THROUGH_SPEED,
                                             target_cap + 3.0)
                    else:
                        self._cross_green_since = None
                else:
                    self._cross_green_since = None
            else:
                self._cross_green_since = None
            return target_cap, brake_floor

        if self._cross_committed:
            # 黄灯停不住已承诺通过：保持驶离，不在路口中间再刹车
            return target_cap, brake_floor

        # 灯态未知：先按「还能停住」的速度接近，停稳后等 8s 再低速通过
        if d_front > 2.5:
            self._cross_unknown_since = None
            target_cap = max(2.0, v_allow)
        else:
            target_cap = 0.0
            brake_floor = max(brake_floor, 0.80)
            if self._cross_unknown_since is None:
                self._cross_unknown_since = used
            waited = used - self._cross_unknown_since
            if waited >= self.CROSSROADS_UNKNOWN_WAIT or can_force_go:
                target_cap = self._cross_force_go_speed()
                brake_floor = 0.0
        return target_cap, brake_floor

    def _control_crossroads_continuous(self, msg: SimCarMsg) -> VehicleControl:
        """连续场景十字路口（场景 3/4 共用）：停线前按灯态停/走，越线后驶离。

        规则依据（场景 3 元素 4 / 场景 4 元素 5，均 200 分）：
          · 到达出口检查点即得分，两条车道均可通行；
          · 闯红灯 -5×v、碰撞 -5×v、压线每类首次 -20；
          · 默认限速 60km/h，超速 -10；|a|≤5 才有 +10。
        控制只有一条流水线：
          横向 推荐轨迹纯追踪 + 避线/车道回中偏移 + 方向盘稳定层；
          纵向 远段按巡航速度，停止线前按 v=sqrt(2·a·d) 收速，
               停稳等绿灯；一旦越线就不再受灯态影响，平稳驶离。
        """
        cfg = self.cfg
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        used = msg.scene_status.used_time
        half_len = msg.main_vehicle.length * 0.5

        # 刷新并锁存停止线/灯态（识别失败时沿用上一帧）
        line_xy = self._crossroads_stop_line(msg)

        # ---- 纵向基准：巡航速度 + 通过上限 + 避线限速 + 出口降速 ----
        target = min(self._continuous_cruise_target(msg),
                     self.CROSSROADS_THROUGH_SPEED)
        line_offset, line_cap = self._driving_line_avoid(msg)
        target = min(target, line_cap)
        steer_offset = clamp(
            line_offset + self._lane_center_offset(msg), -0.90, 0.90)
        ep = msg.scene_status.end_point
        if ep is not None and distance_2d(pos, ep) < self.CROSSROADS_EXIT_DIST:
            target = min(target, self.CROSSROADS_EXIT_SPEED)

        # ---- 停止线决策 ----
        brake_floor = 0.0
        d_front = float("inf")
        state = self._cross_light_state
        remaining = self._finite_remaining(
            getattr(self, "_cross_light_remaining", 0.0))
        if line_xy is not None and not self._cross_passed:
            d_front = ((line_xy[0] - pos.x) * math.cos(yaw)
                       + (line_xy[1] - pos.y) * math.sin(yaw)) - half_len
            d_stop = d_front - cfg.CROSSROADS_STOP_GAP
            v_allow = math.sqrt(
                2.0 * self.CROSSROADS_STOP_DECEL * max(d_stop - 0.50, 0.0))
            if d_front < -0.10:
                # 车头越线：记录越线瞬间灯态（评分自检），此后按已通过处理
                light = self._cross_light_object(msg)
                if light is not None:
                    self._record_head_crossing(
                        light, state, d_front, speed, used)
                self._cross_passed = True
                self._cross_committed = False
                self._cross_red_since = None
                self._cross_green_since = None
                self._cross_unknown_since = None
                self._cross_force_go = False
            else:
                cap, brake_floor = self._crossroads_light_plan(
                    state, d_front, d_stop, v_allow, speed, remaining, used)
                target = min(target, cap)

        # ---- 纵向执行 ----
        vc.throttle, vc.brake = speed_control(
            speed, target, cfg, self._sim_dt(msg))
        if brake_floor > 0.0:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, brake_floor)
            # 本帧是「必须停在线前」：让 decide() 放宽加速度兜底
            self._hard_stop = True

        # ---- 场景 4：路口内横向来车保护（碰撞 -5v）----
        if self._cross_passed and len(self._static_element_names()) == 12:
            hazard = self._s4_cross_hazard(msg, pos, yaw)
            if hazard is not None:
                if hazard < 8.0:
                    vc.throttle = 0.0
                    vc.brake = max(
                        vc.brake, min(0.85, 0.15 + 0.10 * (8.0 - hazard)))
                elif hazard < 12.0:
                    vc.throttle = min(vc.throttle, 0.45)

        # ---- 起步油门斜坡 / 超速硬保护 ----
        if speed < 1.0 and vc.throttle > 0.0:
            vc.throttle = min(vc.throttle, 0.22 + 0.30 * speed)
        hard = self.CROSSROADS_THROUGH_SPEED + 1.5
        if speed > hard:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, min(0.60, 0.20 * (speed - hard)))

        # ---- 纵向 |a| ≤ 5 保护 ----
        accel_limit = cfg.MAX_ACCEL - 0.3
        vc.throttle = min(
            vc.throttle, accel_limit / max(cfg.A_FULL_THROTTLE, 1e-3))
        vc.brake = min(
            vc.brake, accel_limit / max(cfg.A_FULL_BRAKE, 1e-3))
        if vc.throttle > 0.0 and self._accel_f > 4.0:
            vc.throttle = 0.0
        if vc.brake > 0.0 and self._accel_f < -4.0:
            vc.brake = 0.0

        # ---- 诊断与遥测（1s 一条）----
        if used - self._cross_log_t >= 1.0:
            self._cross_log_t = used
            st = state.name if state is not None else "?"
            print(f"[路口] t={used:.1f}s state={st} "
                  f"remain={remaining:.1f}s d_line={d_front:+.1f}m "
                  f"v={speed:.2f} target={target:.2f} "
                  f"committed={self._cross_committed} "
                  f"force_go={self._cross_force_go}")
        if self._line_index is not None:
            clearance, _, _ = self._line_index.nearest_with_point(
                pos, cfg.LINE_INDEX_MAX_DIST)
            self._last_line_clearance = clearance
            self._last_body_margin = (
                clearance - msg.main_vehicle.width * 0.5)
        if ep is not None:
            d_end = distance_2d(pos, ep)
            self._last_end_distance = d_end
            self._min_end_distance = min(self._min_end_distance, d_end)

        vc.steering = self._steer_command(
            msg, pos, yaw,
            steering_control(pos, yaw, speed, msg.trajectory, cfg,
                             lateral_offset=steer_offset),
            lateral_hint=steer_offset)
        self._last_target_speed = target
        return vc

    def _update_state(self, msg: SimCarMsg):
        self._maybe_switch_element(msg)
        super()._update_state(msg)

    # ==================== 控制律（连续场景定制） ====================
    # [连续场景] 弯道保护 | 任务：按车身角点计算到禁压线的真实余量
    def _corner_line_margin(self, msg: SimCarMsg) -> tuple[float, float, float]:
        """车身四角与左右侧边中点到最近禁压线的最小距离。

        `nearest_with_point(车中心)` 再减半车宽只是直道近似：长车身进
        S 弯时内侧后角比车中心更贴近内线（内轮差），按中心估算会高估
        余量，出现「中心还安全、车角已压线」。这里对 4 个角点 + 左右
        侧边中点分别查询禁压线网格索引，取最小值。
        返回 ``(余量, 最近点x, 最近点y)``；查询走网格索引，单帧 6 次
        的开销远小于一帧控制周期。
        """
        if self._line_index is None:
            return float("inf"), 0.0, 0.0
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        half_l = msg.main_vehicle.length * 0.5
        half_w = msg.main_vehicle.width * 0.5
        c, s = math.cos(yaw), math.sin(yaw)
        max_d = self.cfg.LINE_INDEX_MAX_DIST
        best = float("inf")
        best_qx, best_qy = pos.x, pos.y
        for al, la in ((half_l, half_w), (half_l, -half_w),
                       (-half_l, half_w), (-half_l, -half_w),
                       (0.0, half_w), (0.0, -half_w)):
            px = pos.x + c * al - s * la
            py = pos.y + s * al + c * la
            d, qx, qy = self._line_index.nearest_with_point(
                Vector3(px, py, 0.0), max_d)
            if d < best:
                best, best_qx, best_qy = d, qx, qy
        return best, best_qx, best_qy

    def _lane_center_offset(self, msg: SimCarMsg,
                            max_offset: float = 0.55) -> float:
        """按推荐轨迹前方所在车道，返回把车拉回车道中心的横向偏移。

        返回正 = 向左。路口出口/回并时纯追踪跟踪的是推荐轨迹，若轨迹
        本身贴近道路边线，高速下容易把车带到线外；这里取前方 10m 处
        所属车道中心线，补一个回中量。
        """
        if not self._lanes or len(msg.trajectory) < 2:
            return 0.0
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        i, t, _proj, _cross, path_yaw = closest_segment_projection(
            msg.trajectory, pos)
        ahead = point_along_trajectory(msg.trajectory, i, t, 10.0)
        match = nearest_lane_match(ahead, path_yaw, self._lanes)
        if match is None:
            return 0.0
        lane_pts = match[0]
        if len(lane_pts) < 2:
            return 0.0
        lane_vec = [Vector3(float(x), float(y), pos.z)
                    for x, y in lane_pts]
        _i2, _t2, _p2, cross, lane_yaw = closest_segment_projection(
            lane_vec, pos)
        # 车道点序可能与行驶方向相反，按航向翻转横向误差
        if math.cos(norm_angle(lane_yaw - yaw)) < 0.0:
            cross = -cross
        return clamp(-cross, -max_offset, max_offset)

    def _sim_dt(self, msg: SimCarMsg) -> float:
        """用仿真 used_time 估算帧间隔（平台一帧约 0.7s）。

        基类 ``_dt`` 只在 (0, 0.5) 内更新，平台 0.7s 的帧间隔永远进不去，
        实际一直停在 1/30；凡是需要真实周期的地方（转向限幅、速度环
        dt）都用这个函数，避免用墙钟时间在不同仿真倍速下变来变去。
        """
        now = float(msg.scene_status.used_time)
        cache = getattr(self, "_sim_dt_cache", None)
        if cache is not None and abs(cache[0] - now) < 1e-9:
            return cache[1]          # 同一帧多次调用返回同一个值
        prev = getattr(self, "_sim_dt_t", None)
        dt = (1.0 / 30.0 if prev is None
              else clamp(now - prev, 1.0 / 60.0, 0.8))
        self._sim_dt_t = now
        self._sim_dt_cache = (now, dt)
        return dt

    def _log_straight_hold(self, entering: bool, cross: float, hdg: float,
                           curv: float, reason: str = ""):
        """直线方向盘锁定状态变化时打一条日志（最多 2s 一条）。"""
        now = getattr(self, "_beam_t", 0.0)
        if now - getattr(self, "_beam_log_t", -1e9) < 2.0:
            return
        self._beam_log_t = now
        if entering:
            print(f"[直线保持] 方向盘归零锁定：偏差 {cross:+.2f}m "
                  f"航向 {math.degrees(hdg):+.1f}° "
                  f"前视曲率 {curv:.4f}/m")
        else:
            print(f"[直线保持] 解除归零（{reason}）：偏差 {cross:+.2f}m "
                  f"航向 {math.degrees(hdg):+.1f}° 前视曲率 {curv:.4f}/m")

    def _steer_command(self, msg: SimCarMsg, pos: Vector3, yaw: float,
                       steer_raw: float, lateral_hint: float = 0.0,
                       straight_hold: bool = True) -> float:
        """转向命令稳定层：直线「锁定方向盘」+ 平滑 + 每帧限幅。

        为什么需要：`steering_control` 的前瞻距离是
        ``max(0.5·v, 2m)``，跟车/直行元素在 5~8m/s 时只有 2~4m。仿真
        平台的推荐轨迹每帧都在滑动、且带厘米级横向抖动，这么短的前瞻
        会把抖动直接放大到方向盘上（表现为车走直线时方向盘左右来回
        转）。

        处理分两层：

          1. **直线归零锁定**：前方 20m 曲率很小、偏差/航向都在进入
             阈值内、且没有横向偏移需求时，进入锁定——方向盘按正常限幅
             速率收到 **0 并保持为 0**，不滤波、不跟随轨迹抖动。以下
             「特殊情况」立即退出归零，回到正常控制：
               · 前方 20m 出现弯道（进弯前必须打方向）；
               · 横向偏差 > STRAIGHT_HOLD_EXIT_LAT（明显偏离车道）；
               · 航向误差 > STRAIGHT_HOLD_EXIT_HDG（车身不平行）；
               · 有避线/车道回中/变道/超车等横向偏移需求（lateral_hint）。
          2. **非锁定段**：一阶低通 + 按真实控制周期折算的每帧限幅；
             直线段用「横向误差 + 航向误差」的小增益回中式，弯道沿用
             纯追踪结果。

        ``straight_hold=False`` 时整层失效、只做平滑+限幅（变道/超车
        横移段用，那里自车本来就该偏离推荐轨迹）。
        """
        traj = msg.trajectory
        if straight_hold and traj and len(traj) >= 3:
            i, _t, _proj, cross, path_yaw = closest_segment_projection(
                traj, pos)
            hdg = norm_angle(path_yaw - yaw)
            # 前视曲率：提前 20m 判断「接下来是不是直线」，进弯前就退出。
            # 必须先在**平滑后的轨迹**上算：平台轨迹点本身带厘米级抖动，
            # 三点外接圆会把这点噪声算成 0.006~0.01/m 的假曲率，直接导致
            # 永远判定「不是直线」、锁定从不生效。
            curv_ahead = max_curvature_ahead(
                smooth_trajectory(traj, 0.6), i,
                self.STRAIGHT_HOLD_CURV_AHEAD)
            straight = curv_ahead < self.STRAIGHT_CURV_TOL
            hint = abs(lateral_hint) > self.STRAIGHT_HOLD_HINT
            aligned = (abs(cross) < self.STRAIGHT_LAT_LIMIT
                       and abs(hdg) < self.STRAIGHT_HDG_LIMIT)
            self._beam_t = float(msg.scene_status.used_time)

            # 刚退出锁定时给 1.5s 冷却，避免在阈值附近一帧锁定一帧解锁、
            # 方向盘反而抖得更厉害。
            self._hold_cooldown = max(
                0.0, self._hold_cooldown - self._sim_dt(msg))
            if self._straight_hold:
                reason = ""
                if not straight:
                    reason = "前方曲率增大，准备进弯"
                elif hint:
                    reason = f"横向偏移需求 {lateral_hint:+.2f}m"
                elif abs(cross) > self.STRAIGHT_HOLD_EXIT_LAT:
                    reason = "横向偏差过大"
                elif abs(hdg) > self.STRAIGHT_HOLD_EXIT_HDG:
                    reason = "车身与车道不平行"
                if reason:
                    self._straight_hold = False
                    self._hold_cooldown = 1.5
                    self._log_straight_hold(
                        False, cross, hdg, curv_ahead, reason)
            elif (self._hold_cooldown <= 0.0
                    and straight and aligned
                    and abs(cross) < self.STRAIGHT_HOLD_ENTER_LAT
                    and abs(hdg) < self.STRAIGHT_HOLD_ENTER_HDG
                    and not hint
                    and abs(steer_raw) < self.STRAIGHT_HOLD_ENTER_STEER
                    and abs(self._steer_cmd) < self.STRAIGHT_HOLD_ENTER_STEER):
                self._straight_hold = True
                self._steer_f = self._steer_cmd
                self._log_straight_hold(True, cross, hdg, curv_ahead)

            if self._straight_hold:
                # 直线段方向盘**归零并保持不变**（用户要求：走直线时角度
                # 为 0）。进入锁定时通常已经很接近 0，这里按正常限幅速率
                # 收到 0，避免从上一段弯道的角度瞬间打到零造成甩动。
                if self._steer_cmd != 0.0:
                    step = clamp(0.35 * self._sim_dt(msg), 0.06, 0.35)
                    self._steer_cmd -= math.copysign(
                        min(step, abs(self._steer_cmd)), self._steer_cmd)
                    if abs(self._steer_cmd) < 1e-3:
                        self._steer_cmd = 0.0
                    self._steer_f = self._steer_cmd
                return self._steer_cmd

            if straight and aligned:
                if (abs(cross) < self.STRAIGHT_LAT_DEADBAND
                        and abs(hdg) < self.STRAIGHT_HDG_DEADBAND):
                    # 已经在线上且车头摆正：只保留一点避线偏置。
                    steer_raw = -0.20 * lateral_hint
                else:
                    # 直线段小增益回中：正 cross = 自车在轨迹左侧 →
                    # 向右（正转角）修正；正 hdg = 轨迹偏左 → 向左修正。
                    steer_raw = clamp(
                        self.STRAIGHT_LAT_GAIN * cross
                        - self.STRAIGHT_HDG_GAIN * hdg
                        - 0.20 * lateral_hint,
                        -0.30, 0.30)
        else:
            self._straight_hold = False
        # 每帧限幅按真实控制周期折算：平台的 used_time 每帧前进约 0.7s，
        # 而基类 `_dt` 一直停在 1/30，用它会把限幅压成 0.05/帧
        #（≈0.07/s），方向盘根本跟不上并线。
        slew = clamp(0.35 * self._sim_dt(msg), 0.06, 0.35)
        self._steer_f += self.STEER_FILTER_GAIN * (steer_raw - self._steer_f)
        self._steer_cmd = clamp(
            self._steer_f,
            self._steer_cmd - slew,
            self._steer_cmd + slew)
        return clamp(self._steer_cmd, -1.0, 1.0)

    def _driving_line_avoid(self, msg: SimCarMsg) -> tuple[float, float]:
        """行驶段的主动避线：返回 (横向偏移 m, 目标速度上限 m/s)。

        与泊车段的低速保护不同，这里不能直接刹停——比赛要求车辆继续
        行驶到终点。做法是把纯追踪的前瞻点向「远离最近禁压线」的一侧
        平移：线在右侧就向左偏，线在左侧就向右偏；余量越小时偏移越大。
        同时只给一个速度上限（最低 3m/s），车辆仍然继续前进。

        最近线包括单实线、双黄线和道路边线（_lx_all_borders），所以
        170m 接近段既能避开右侧道路边线，也不会被左侧双黄线挤住。
        """
        target_offset = 0.0
        cap = float("inf")
        # 场景 4（12 元素）线路更长、车道更窄，避线限速整体放宽一档，
        # 否则长弯道会被压在 3~6m/s 导致超时重开；偏移逻辑不变。
        s4 = (self._continuous
              and len(self._static_element_names()) == 12)
        # 场景 3/4 都是长线路：避线限速统一放宽一档。原来余量临界时
        # 压到 3m/s 是连续转弯跑到 195.9s 的主因，这里只改限速档位，
        # 避线偏移量/触发距离仍按各自场景原值。
        long_run = (self._continuous
                    and len(self._static_element_names()) in (8, 12))

        if self._line_index is not None:
            pos = ego_pos(msg)
            yaw = ego_yaw_rad(msg)
            clearance, qx, qy = self._line_index.nearest_with_point(
                pos, self.cfg.LINE_INDEX_MAX_DIST)
            valid = (math.isfinite(clearance) and clearance <= 4.0)
            # 最近线已在车后较远时不修正，避免刚越过后反向摆方向
            if valid and ((qx - pos.x) * math.cos(yaw)
                          + (qy - pos.y) * math.sin(yaw)) < -1.0:
                valid = False

            # 最近禁压线必须「与本车航向基本平行」才参与横向避让。
            # 十字路口内部本车道边线中断，最近线往往是横向道路的边线
            # （与航向近乎垂直）。按它做「远离线」会把车推向本车道的
            # 道路边线，表现为路口出口压道路边线，还会在路口里反复
            # 减速/摆方向（实测元素 5 在 10~19s 被压到 5.5~6.9m/s）。
            para_match = None
            if valid and self._lx_all_borders:
                para_match = nearest_border_match(
                    pos, yaw, self._lx_all_borders, max_dist=8.0)
                if para_match is None:
                    valid = False
                else:
                    _bp, _bi, _bt, _bside, _byaw = para_match
                    _ax, _ay = _bp[_bi]
                    _bx, _by = _bp[_bi + 1]
                    _px = _ax + (_bx - _ax) * _bt
                    _py = _ay + (_by - _ay) * _bt
                    same_line = (
                        math.hypot(_px - qx, _py - qy) <= 0.60
                        and abs(abs(_bside) - clearance) <= 0.75)
                    if not same_line:
                        # 最近线和平行边线不是同一条，说明最近线是横向线
                        valid = False

            if valid:
                half_l = msg.main_vehicle.length * 0.5
                half_w = msg.main_vehicle.width * 0.5
                half_eff = half_w
                if para_match is not None:
                    _pts, _i, _t, _side, border_yaw = para_match
                    hdg = abs(norm_angle(yaw - border_yaw))
                    half_eff = (half_w * abs(math.cos(hdg))
                                + half_l * abs(math.sin(hdg)))

                margin = clearance - half_eff
                # 车角余量：直道上与中心点估算基本一致；弯道内侧后角
                # 更贴近内线时改以车角为准，并把避线方向改为背向车角
                # 最近的那条线，避免「车中心安全、车角压线」。
                corner_margin, corner_qx, corner_qy = \
                    self._corner_line_margin(msg)
                self._last_corner_margin = corner_margin
                if corner_margin < margin:
                    margin = corner_margin
                    qx, qy = corner_qx, corner_qy
                # 死区随车道宽度自适应：正常居中行驶不触发，窄车道也
                # 不会因为两侧余量都小于 0.70m 而来回摆。
                # 场景 4 的车道更窄、车速更高，提前到 0.90m 就开始
                # 回中，避免高速漂移把车身带到道路边线上。
                warn = 0.90 if s4 else 0.70
                max_margin = None
                if self._lanes:
                    lane_match = nearest_lane_match(pos, yaw, self._lanes)
                    if lane_match is not None:
                        lane_half = (lane_match[1] or 0.0) * 0.5
                        max_margin = lane_half - half_w
                        warn = min(
                            warn,
                            max(0.30, max_margin - (0.05 if s4 else 0.08)))

                # 弯道内轮差：曲率越大，越早把前瞻点往车道内侧挪，
                # 让车在进入 S 弯前就远离内线，而不是等车角贴线。
                curv = 0.0
                if len(msg.trajectory) >= 3:
                    idx = closest_point_index(msg.trajectory, pos)
                    curv = max_curvature_ahead(
                        msg.trajectory, idx, self._curve_lookahead)
                warn += min(
                    self.CURVE_MARGIN_CAP,
                    max(0.0, curv - self.CURVE_MARGIN_KNEE)
                    * self.CURVE_MARGIN_GAIN)
                # 曲率补偿不能超过「居中行驶时的最大余量」，否则车明明
                # 在车道正中也会一直触发避线，被持续推向一侧（S 弯里
                # 实测被推过双黄线）。
                # 「锁定带」必须明显小于居中时的余量：原来只留 0.05m，
                # 车一偏离正中 5cm 就触发避线，被推向另一侧后又触发
                # 反向避线，形成左右打方向的极限环（跟车元素实测）。
                if max_margin is not None and max_margin > 0.25:
                    band = 0.16 if s4 else 0.12
                    warn = min(warn, max(0.28, max_margin - band))

                if margin < warn:
                    # 避线方向优先用「平行边线」的有符号侧向：
                    # side>0 表示自车在该线左侧（线在右）→ 前瞻点左移。
                    # 比用「车角最近点 → 车中心」向量稳定，车角靠近
                    # 另一条线时不会把方向打了反。
                    if para_match is not None:
                        away_left = math.copysign(1.0, para_match[3])
                    else:
                        ax, ay = pos.x - qx, pos.y - qy
                        norm = math.hypot(ax, ay)
                        away_left = ((-math.sin(yaw) * ax
                                      + math.cos(yaw) * ay) / norm
                                     if norm > 1e-6 else 0.0)
                    if abs(away_left) > 1e-6:
                        strength = min(
                            1.0, max(0.0, (warn - margin) / warn))
                        # 不再加固定偏置：strength→0 时偏移必须→0，
                        # 否则居中行驶时也会被恒定推开。
                        mag = 0.85 * strength if s4 else 0.70 * strength
                        target_offset = math.copysign(
                            min(mag, 0.95 if s4 else 0.75), away_left)
                    if margin < 0.65 * warn:
                        cap = 14.0 if long_run else 10.0   # 36km/h
                    if margin < 0.35 * warn:
                        cap = 8.5 if long_run else 6.0     # 21.6km/h
                    if margin < 0.15 * warn:
                        cap = 4.5 if long_run else 3.0     # 继续走但不蹭线

        # 一阶平滑，避免横向偏移突变导致方向盘抖动；小量直接归零，
        # 防止滤波残值让方向盘长期偏一点。
        self._line_offset_f += 0.35 * (target_offset - self._line_offset_f)
        if abs(target_offset) < 0.02 and abs(self._line_offset_f) < 0.03:
            self._line_offset_f = 0.0
        return self._line_offset_f, cap

    def _control_cruise_continuous(self, msg: SimCarMsg) -> VehicleControl:
        """连续场景通用巡航（直行/直角转弯/连续转弯共用）。

        直角转弯不能走基类的 `_control_right_angle`：那里为了压制单帧
        加速度把油门硬限在 0.02（低速再收紧到 0.002+v*0.012），v=0 时
        只有 0.002 油门，低于仿真平台的起步门限，车会一直 speed=0.00
        （日志 19:45 直角转弯持续 76s 不动）。连续场景这里用常规速度环
        起步，加速度仍由 decide() 里的 4.0m/s² 踏板上限兜住。
        """
        if not self._continuous:
            return super()._control_cruise(msg)

        # 车辆直行元素：稳定匀速 + 终点平滑停车
        name = f"{self._element_kind_name} {msg.scene_status.sub_scene_name or ''}"
        lower = name.lower()
        if "直行" in name or "直线" in name or "straight" in lower:
            return self._control_straight(msg)
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = msg.main_vehicle.speed
        # 场景 3/4 长线路：余量临界档从 3.0 放宽到 4.5m/s（见
        # _driving_line_avoid 的 long_run），否则连续转弯会被压到超时。
        s4 = (self._continuous
              and len(self._static_element_names()) in (8, 12))
        target = self._continuous_cruise_target(msg)
        # 主动避线：靠近道路边线/双黄线时把前瞻点向车道内侧平移，
        # 只限速不停车，保证 170m 接近段继续行驶。
        line_offset, line_speed_cap = self._driving_line_avoid(msg)
        target = min(target, line_speed_cap)

        # 禁压线安全层：车身边缘余量不足时先降速
        if self._line_index is not None:
            clearance, _, _ = self._line_index.nearest_with_point(
                pos, self.cfg.LINE_INDEX_MAX_DIST
            )
            body_margin = clearance - msg.main_vehicle.width * 0.5
            # _driving_line_avoid 已在本帧刷新车角余量；车角比车中心
            # 更贴近内线时以车角为准，弯道里提前收速。
            control_margin = min(body_margin, self._last_corner_margin)
            self._last_line_clearance = clearance
            self._last_body_margin = body_margin
            self._min_line_clearance = min(
                self._min_line_clearance, clearance)
            self._min_body_margin = min(self._min_body_margin, control_margin)
            if control_margin < self.cfg.LINE_CRITICAL_DIST:
                target = min(target, 4.5 if s4 else 3.0)
            elif control_margin < self.cfg.LINE_WARN_DIST:
                target = min(target,
                             max(4.5, target * 0.78) if s4
                             else max(3.0, target * 0.6))

        vc.throttle, vc.brake = speed_control(speed, target, self.cfg)

        # 起步油门斜坡：v=0 时常规速度环会给出接近满油门，平台低速
        # 响应偏强，容易单帧把 |a| 顶过 5。低车速按线性上限给油，
        # 0.20 已远高于平台起步门限（倒车 0.08 就能动），又不会冲高。
        if speed < 1.0:
            vc.throttle = min(
                vc.throttle, 0.20 + 0.25 * max(speed, 0.0))

        # 接近路口（连续场景 1 实际没有信号灯，保留通用保护）
        if (0.0 < self._stop_line_front_dist
                < self.cfg.INTERSECTION_SLOW_DIST
                and speed > self.cfg.INTERSECTION_SPEED + 0.15):
            vc.throttle = 0.0
            vc.brake = max(vc.brake, min(
                0.62, (speed - self.cfg.INTERSECTION_SPEED) * 0.8))

        # 纵向 |a| ≤ 5 的加分保护（满油门 4.5、满刹车 7.5 的标定）
        accel_limit = self.cfg.MAX_ACCEL - 0.3
        vc.throttle = min(
            vc.throttle, accel_limit / max(self.cfg.A_FULL_THROTTLE, 1e-3))
        vc.brake = min(
            vc.brake, accel_limit / max(self.cfg.A_FULL_BRAKE, 1e-3))
        if vc.throttle > 0.0 and self._accel_f > 4.0:
            vc.throttle = 0.0
        if vc.brake > 0.0 and self._accel_f < -4.0:
            vc.brake = 0.0

        # 默认限速 60km/h 的硬保护
        hard_cap = self.cfg.CONTINUOUS_MAX_SPEED_MPS
        if speed >= hard_cap:
            vc.throttle = 0.0
            if speed > hard_cap + 0.2:
                vc.brake = max(vc.brake, 0.12)

        vc.steering = self._steer_command(
            msg, pos, yaw,
            steering_control(pos, yaw, speed, msg.trajectory, self.cfg,
                             lateral_offset=line_offset),
            lateral_hint=line_offset)
        return vc

    def _continuous_cruise_target(self, msg: SimCarMsg) -> float:
        """连续场景巡航目标速度：曲率限速 + 限速硬上限 + 泊车入口降速。"""
        traj = msg.trajectory
        if not traj:
            target = self.cfg.TARGET_SPEED
        else:
            idx = closest_point_index(traj, ego_pos(msg))
            curv = max_curvature_ahead(traj, idx, self._curve_lookahead)
            if curv > 1e-3:
                target = min(
                    self.cfg.TARGET_SPEED,
                    math.sqrt(self._lat_accel_limit / curv),
                )
            else:
                target = self.cfg.TARGET_SPEED

        # 接近路口时按路口限速
        if (0.0 < self._stop_line_front_dist
                < self.cfg.INTERSECTION_SLOW_DIST):
            target = min(target, self.cfg.INTERSECTION_SPEED)

        # 下一元素是泊车：提前把速度收到入口速度，避免冲过准备点
        nxt = self._next_static_element_kind()
        if nxt in (SceneKind.PARK, SceneKind.VERTICAL_PARK,
                   SceneKind.PARALLEL_PARK, SceneKind.SLOPE_PARK):
            ep = msg.scene_status.end_point
            if ep is not None:
                d_end = distance_2d(ego_pos(msg), ep)
                if d_end < self.cfg.CONTINUOUS_PARK_APPROACH_DIST:
                    target = min(
                        target, self.cfg.CONTINUOUS_PARK_APPROACH_SPEED)

        # 垂直泊车元素自身：全程按泊车接近速度收速。场景 3 的泊车元素
        # 有约 240m 接近段，若按巡航 16m/s 冲到检查点，20m 内根本来不及
        # 交给外部泊车流程（实测冲过车位后无法倒车）。8m/s 与外部
        # PARK_VERTICAL_APPROACH_SPEED 一致，切换瞬间没有速度台阶。
        if self.scene_kind == SceneKind.VERTICAL_PARK:
            target = min(target, 8.0)

        return min(target, self.cfg.CONTINUOUS_MAX_SPEED_MPS)

    def _control_lane_change(self, msg: SimCarMsg) -> VehicleControl:
        """车辆变道：保留基类轨迹跟踪，叠加主动避线偏移。

        场景 3 的变道元素只有约 38m（右车道 → 左车道），场景 3 提速档
        把 LANE_CHANGE_SPEED 提到 14m/s 后，纯追踪长前瞻会切内角，
        起步段车头偏右压右侧道路边线、并线后又可能过冲压左侧边线。
        因此 8 元素整场单独把变道限到 9m/s，并显式用 4m 短前瞻让车
        更贴推荐轨迹；两侧禁压线的避让仍由 ``_driving_line_avoid``
        按车角余量实时给出。
        """
        if not self._continuous:
            return super()._control_lane_change(msg)
        line_offset, line_speed_cap = self._driving_line_avoid(msg)
        raw_target = min(
            self._lane_change_target_speed(msg, msg.trajectory),
            line_speed_cap)
        # 场景 3 的变道只有约 38m，且两侧紧邻道路边线（车道中心到
        # 边线约 2m，车身半宽 1.1m）。14m/s 时纯追踪切内角 + 转向
        # 滞后会顶到边线；降到场景 2 已验证的 12m/s，并保留默认前瞻
        # （再短会在 10m/s 以下因纯追踪增益过高出现左右摆）。
        # 线性近线偏置略加强一点，帮助车头提前回中。
        gain = 0.25 if len(self._static_element_names()) == 8 else 0.18
        return self._control_speed_regulated(
            msg, raw_target, u_turn=False,
            line_bias_gain=gain,
            lateral_offset=line_offset,
        )

    def _control_straight(self, msg: SimCarMsg) -> VehicleControl:
        """车辆直行元素：平稳加速/匀速/平滑刹停，|a| 远低于 5m/s²。"""
        if not self._continuous:
            return super()._control_straight(msg)

        cfg = self.cfg
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        v = max(0.0, msg.main_vehicle.speed)
        ep = msg.scene_status.end_point
        if ep is not None:
            along = ((ep.x - pos.x) * math.cos(yaw)
                     + (ep.y - pos.y) * math.sin(yaw))
            d = max(0.0, along)
        elif msg.trajectory:
            d = distance_2d(pos, msg.trajectory[-1])
            along = d
        else:
            d = along = float("inf")

        line_offset, line_speed_cap = self._driving_line_avoid(msg)
        # 禁压线遥测：与 cruise 一致，记录车身边缘余量供评分自检
        if self._line_index is not None:
            clearance, _, _ = self._line_index.nearest_with_point(
                pos, cfg.LINE_INDEX_MAX_DIST)
            self._last_line_clearance = clearance
            self._last_body_margin = (
                clearance - msg.main_vehicle.width * 0.5)
        v_cruise = min(getattr(cfg, "STRAIGHT_SPEED_CONTINUOUS", 11.0),
                       line_speed_cap)
        # 场景 4 的 100s 直行元素需要更快起速/收速（仍守 |a|≤5）
        s4 = (self._continuous
              and len(self._static_element_names()) == 12)
        a_up = 2.5 if s4 else 1.2    # 目标速度变化率 m/s²
        a_down = 2.2 if s4 else 1.5  # 减速/停车目标变化率 m/s²
        a_cmd_cap = 3.2 if s4 else 2.0  # 踏板命令折算的加速度上限 m/s²
        dt = self._dt if 1e-3 < self._dt < 0.5 else 1.0 / 30.0
        brake_gain = max(cfg.A_FULL_BRAKE, 1e-3)
        throttle_gain = max(cfg.A_FULL_THROTTLE, 1e-3)
        brake_cap = min(1.0, a_cmd_cap / brake_gain)
        throttle_cap = min(1.0, a_cmd_cap / throttle_gain)

        if self._straight_done:
            vc.throttle = 0.0
            vc.brake = min(1.0, a_down / brake_gain)
            self._straight_last_throttle = 0.0
            vc.steering = self._steer_command(
                msg, pos, yaw,
                steering_control(pos, yaw, v, msg.trajectory, cfg,
                                 lateral_offset=line_offset),
                lateral_hint=line_offset)
            return vc

        if math.isfinite(along) and along <= 0.10:
            vc.throttle = 0.0
            vc.brake = brake_cap
            self._straight_last_throttle = 0.0
            if v <= 0.10:
                self._straight_done = True
            vc.steering = self._steer_command(
                msg, pos, yaw,
                steering_control(pos, yaw, v, msg.trajectory, cfg,
                                 lateral_offset=line_offset),
                lateral_hint=line_offset)
            return vc

        v_brake = (math.sqrt(2.0 * a_down * max(d - 0.05, 0.0))
                   if math.isfinite(d) else float("inf"))
        v_target = min(v_cruise, v_brake)
        if v_target > v:
            v_target = min(v_target, v + a_up * dt)
        else:
            v_target = max(v_target, v - a_down * dt)
        self._straight_braking = (math.isfinite(d)
                                  and v_target < v_cruise - 1e-3)

        err = v_target - v
        a_cmd = clamp(err / max(dt, 1e-3), -a_cmd_cap, a_cmd_cap)
        if a_cmd >= 0.0:
            vc.throttle = min(throttle_cap, a_cmd / throttle_gain)
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = min(brake_cap, -a_cmd / brake_gain)

        # 起步油门斜坡 + 实测加速度兜底
        if vc.throttle > 0.0:
            last_thr = getattr(self, "_straight_last_throttle", 0.0)
            vc.throttle = min(vc.throttle, last_thr + 0.04)
            if self._accel_f > 2.0:
                vc.throttle *= 0.5
            if self._accel_f > 3.0:
                vc.throttle = 0.0
        self._straight_last_throttle = vc.throttle

        if math.isfinite(d) and d <= 0.15 and v <= 0.10:
            self._straight_done = True

        vc.steering = self._steer_command(
            msg, pos, yaw,
            steering_control(pos, yaw, v, msg.trajectory, cfg,
                             lateral_offset=line_offset),
            lateral_hint=line_offset)
        return vc

    # ==================== 元素5 垂直泊车：调用 single_car_controller.py ====================
    # [连续场景] 平行泊车接管 | 任务：远段沿推荐轨迹，靠近泊车区再切倒车
    def _control_park_lane(self, msg: SimCarMsg) -> VehicleControl:
        """平行车道泊车入口保护。

        (2).py 的接近段用 ``_park_lane_aim`` 直接朝准备点打方向：一旦在
        元素一开始就接管，车辆会从几十米外斜穿路边，撞上路缘、锥桶等
        静态障碍（实测距终点约 30m 处发生）。这里距子场景终点较远时
        仍按推荐轨迹巡航，进入泊车区再交还原实现。
        场景 1 没有平行泊车元素，该分支不会触发。
        """
        if not (self._continuous
                and self.scene_kind == SceneKind.PARALLEL_PARK):
            return super()._control_park_lane(msg)
        # 每个元素只判定一次「是否已进入泊车区」，避免车开过车位后
        # 车位距离重新变大又被踢回巡航，导致泊车中途被打断。
        if not getattr(self, "_parallel_park_started", False):
            far = getattr(
                self.cfg, "CONTINUOUS_PARALLEL_FAR_APPROACH_DIST", 20.0)
            pos = ego_pos(msg)
            # 主判据用「到最近车位」而不是「到检查点」：平行泊车的
            # 检查点在车位之后，只看终点会等车开过空位才接管，只能
            # 斜着倒进车位（实测停成 30° 斜角）。
            slot_d = float("inf")
            for slot in parking_slots(msg):
                slot_d = min(
                    slot_d, distance_2d(pos, parking_slot_center(slot)))
            ep = msg.scene_status.end_point
            end_d = (distance_2d(pos, ep)
                     if ep is not None else float("inf"))
            if min(slot_d, end_d) > far:
                return self._control_cruise(msg)
            self._parallel_park_started = True
        vc = super()._control_park_lane(msg)
        # 倒车阶段若被车身间隙保护刹停，打印一次诊断，便于区分是
        # 「路径走完」还是「离邻车太近」导致的停住。
        if getattr(self, "_park_lane_phase", None) == "REVERSE":
            pos2 = ego_pos(msg)
            speed2 = abs(msg.main_vehicle.speed)
            if speed2 < 0.05 and vc.brake >= 0.90:
                now = msg.scene_status.used_time
                if getattr(self, "_park_stall_since", None) is None:
                    self._park_stall_since = now
                elif (now - self._park_stall_since > 1.5
                      and not getattr(self, "_park_stall_logged", False)):
                    self._park_stall_logged = True
                    try:
                        clear2 = self._park_vertical_pose_clearance(
                            msg, pos2, ego_yaw_rad(msg))
                    except Exception:
                        clear2 = -1.0
                    tgt = getattr(self, "_park_target", None)
                    d2 = distance_2d(pos2, tgt) if tgt is not None else -1.0
                    print(f"[park-l] 倒车被间隙保护刹停：clear={clear2:.3f} "
                          f"d={d2:.2f} speed={speed2:.2f}")
            else:
                self._park_stall_since = None
        # 车位几何还没算出来（_park_lane_phase 为 None）时不要按巡航全速冲：
        # 实测元素开始后 6s 内没有可用车道/车位，车速冲到 14m/s，冲过准备点
        # 约 5m，倒车 S 形路径只能到距车位中心 2.1m，最终斜停 26°。
        if getattr(self, "_park_lane_phase", None) is None:
            if msg.main_vehicle.speed > 3.0:
                vc.throttle = 0.0
        return vc

    # [连续场景] 车辆变道 / 复杂路况超车 | 任务：保留基类专项控制
    def _control_cruise(self, msg: SimCarMsg) -> VehicleControl:
        """连续场景巡航入口：通用元素走连续巡航，专项元素保留基类并平滑。

        注意这里不能对所有连续元素都调用 super()：基类 `_control_cruise`
        会把「直角转弯」分派给 `_control_right_angle`，而后者 v=0 时
        油门只有 0.002，仿真起不了步。连续场景 1 的第一个元素正是直角
        转弯，所以必须走本类的 `_control_cruise_continuous`。

        「复杂路况超车」走本文件重写的相位机（见 `_overtake4_control`）：
        一次并到左侧空车道 → 超越 → 一次回并。若落进
        `_control_cruise_continuous`，只会沿推荐轨迹直冲，既不跟车也
        不变道（scene4_run.log 元素 6 在 25.8s 撞停）。
        """
        name = (self._element_kind_name
                or getattr(msg.scene_status, "sub_scene_name", "") or "")
        if self._continuous and "复杂路况" in name:
            return self._control_complex_overtake(msg)
        if self._continuous and "变道" not in name:
            vc = self._control_cruise_continuous(msg)
        else:
            vc = super()._control_cruise(msg)
        if not self._continuous:
            return vc
        pos = ego_pos(msg)
        v = max(0.0, msg.main_vehicle.speed)

        # 转弯类元素：按前方 30m 最大曲率限速（横向加速度 2m/s²）。
        # 实测连续转弯以 9.5m/s 入弯会冲出车道压双黄线、卡在路肩，
        # 元素耗时 162s/200s，还触发加速度越界告警。
        if ("转弯" in name and getattr(self, "_element_count", 0) >= 7
                and len(msg.trajectory) >= 3):
            idx = closest_point_index(msg.trajectory, pos)
            curv = max_curvature_ahead(msg.trajectory, idx, 30.0)
            if curv > 1e-3 and v > math.sqrt(2.0 / curv):
                vc.throttle = 0.0

        if "变道" in name:
            dt = getattr(self, "_dt", 0.7) or 0.7
            dt = max(0.05, min(0.80, float(dt)))
            prev = getattr(self, "_lane_change_steer", 0.0)
            lim = 0.50 * dt            # 约 0.5/s，0→0.6 需要 1.2s
            steer = clamp(vc.steering, prev - lim, prev + lim)
            steer = clamp(steer, -0.60, 0.60)   # 变道不需要大角度
            vc.steering = steer
            self._lane_change_steer = steer
        return vc

    def _control_complex_overtake(self, msg: SimCarMsg) -> VehicleControl:
        """复杂路况超车（场景 4 元素 6）：走本文件重写的状态机。

        只有 12 元素整场（连续场景 4）用重写版；其它场景（若单独调试
        该元素）继续用基类实现，行为不变。
        """
        if not (self._continuous
                and len(self._static_element_names()) == 12):
            return super()._control_complex_overtake(msg)
        return self._overtake4_control(msg)

    # ==================== 复杂路况超车（场景 4，重写版）====================
    # 设计目标（对照《连续场景评分规则》5.2-6）：
    #   · 200s 内沿指定道路到达检查点（超时重开、0 分）；
    #   · 压线每类首次 -20，碰撞 -5×v，|a|≤5 加 10，限速 60km/h。
    # 旧实现直接复用基类：基类会自动按车道连通关系重建参考线，在路口
    # 出口偶发选错路线（offset 路径投到路外 → 纯追踪满舵冲出路沿），
    # 又在外面套了「抛异常回退 / 偏离 4.5m 回退 / 转向打满回退」等
    # 一堆补丁，任何一层触发都退化成「沿推荐轨迹直冲」，结果是撞停。
    #
    # 重写版只用一个明确的相位机，参考线只来自「静态路线/推荐轨迹」，
    # 横向用车道中心偏移表达，任何一步不满足就退回跟车，不存在会把车
    # 带出路外分支：
    #
    #     CRUISE ──慢车在前且左道空──► SHIFT_OUT ──到位──► PASS
    #        ▲                                              │
    #        └──────────── SHIFT_BACK ◄──原车道甩开──────────┘
    #                          │
    #                          └──────────► DONE
    CX4_CRUISE_SPEED = 13.0       # 超车段目标速度 m/s（46.8km/h）
    CX4_GAP_TARGET = 12.0         # 跟车目标中心距 m
    CX4_GAP_MIN = 7.0             # 硬线：小于该距离必须先减速 m
    # 平台一帧约 0.7s、8.5m/s 时一帧走 6m：过渡只有 26m 的话整段横移
    # 只能拿到 4 次控制更新，必然过冲。过渡拉长到 40m（约 5s、7 帧）。
    CX4_TRIGGER_DIST = 70.0       # 距慢车该距离内开始准备左并 m
    CX4_SHIFT_RAMP_MIN = 40.0     # 横移过渡长度下限 m
    CX4_SHIFT_RAMP_MAX = 70.0     # 横移过渡长度上限 m
    CX4_SHIFT_RAMP_FACTOR = 7.0   # 过渡长度 = 横向距离 × 系数
    CX4_RETURN_AHEAD = 60.0       # 原车道前方该距离内无车才回并 m
    CX4_LOOKAHEAD_MAX = 8.0       # 横移段纯追踪前瞻上限 m（与基类同值）
    CX4_BODY_STOP_GAP = 0.45      # 车身矩形间距低于该值全力制动 m
    CX4_BODY_SLOW_GAP = 1.20      # 低于该值收油轻刹 m

    def _cx4_lookahead(self, speed: float) -> float:
        """超车段纯追踪前瞻：与基类复杂超车一致（1.2m + 0.4·v）。

        横移段要「车头一开始就朝目标车道偏」，前瞻必须短；这里沿用基类
        在同一地图上已验证的取值，避免换一套横向标定引入新风险。
        """
        return clamp(self.cfg.COMPLEX_LOOKAHEAD_MIN
                     + self.cfg.COMPLEX_LOOKAHEAD_GAIN * abs(speed),
                     self.cfg.COMPLEX_LOOKAHEAD_MIN,
                     self.CX4_LOOKAHEAD_MAX)

    @staticmethod
    def _cx4_densify(route: list, step: float = 2.0) -> list:
        """把稀疏路线重采样到约 ``step`` 米一个点。

        ``offset_trajectory_between`` 只在既有顶点上做横向偏移：路线如果
        只有起终点两个点，26m 的横移过渡会被摊到整条路上（横向参考线
        变成一条斜线），纯追踪必然冲过目标车道。地图路线点距一般 3~5m，
        这里统一压到 2m。
        """
        if len(route) < 2:
            return list(route)
        out = []
        for a, b in zip(route, route[1:]):
            seg = math.hypot(b.x - a.x, b.y - a.y)
            n = max(1, int(math.ceil(seg / step)))
            for k in range(n):
                r = k / n
                out.append(Vector3(a.x + (b.x - a.x) * r,
                                   a.y + (b.y - a.y) * r, a.z))
        out.append(route[-1])
        return out if len(out) >= 2 else list(route)

    def _cx4_lead(self, msg: SimCarMsg, route: list, cum: list[float],
                  ego_s: float, off: float, horizon: float):
        """返回 ``off`` 走廊内前方最近车辆 ``(ds, d, v)``，没有返回 None。"""
        best = None
        for ob in getattr(msg, "obstacles", []) or []:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            os_, od_ = self._cx_project(
                route, cum,
                Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
            ds = os_ - ego_s
            if not (0.0 < ds < horizon):
                continue
            if abs(od_ - off) > 2.2:
                continue
            v = math.hypot(float(ob.vel_x), float(ob.vel_y))
            if v > 18.0:
                continue
            if best is None or ds < best[0]:
                best = (ds, od_, v)
        return best

    def _cx4_lane_clear(self, msg: SimCarMsg, route: list,
                        cum: list[float], ego_s: float, speed: float,
                        off: float, ahead: float, back: float):
        """目标车道（横向 off）前后窗口是否净空，返回 ``(bool, 原因)``。"""
        for ob in getattr(msg, "obstacles", []) or []:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            os_, od_ = self._cx_project(
                route, cum,
                Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
            if abs(od_ - off) > 2.2:
                continue
            ds = os_ - ego_s
            if abs(ds) < 6.0:
                return False, f"并排(ds={ds:.1f})"
            if 0.0 < ds < ahead:
                return False, f"前方有车(ds={ds:.1f})"
            ob_v = math.hypot(float(ob.vel_x), float(ob.vel_y))
            if -back < ds < 0.0 and ob_v > speed + 1.5:
                return False, f"后方来车(ds={ds:.1f})"
        return True, "clear"

    def _cx4_base_ahead(self, msg: SimCarMsg, route: list,
                        cum: list[float], ego_s: float, base_off: float,
                        ahead: float) -> bool:
        """原车道前方 ``ahead`` 米内是否还有车（用于判断能否回并）。"""
        for ob in getattr(msg, "obstacles", []) or []:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            os_, od_ = self._cx_project(
                route, cum,
                Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
            if abs(od_ - base_off) > 1.9:
                continue
            ds = os_ - ego_s
            if -2.0 < ds < ahead:
                return True
        return False

    def _overtake4_control(self, msg: SimCarMsg) -> VehicleControl:
        """场景 4 复杂路况超车：一次左并 → 超越 → 一次回并。"""
        cfg = self.cfg
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        used_s = float(msg.scene_status.used_time)
        self._update_longitudinal_state(msg)
        dt = self._dt if 1e-3 < self._dt < 0.5 else 1.0 / 30.0

        route = self._cx_reference_route(msg)
        if len(route) < 2:
            return self._control_cruise_continuous(msg)
        route = self._cx4_densify(route)
        cum = _CTRL_MOD.arc_lengths5(route)
        total = cum[-1]
        ego_s, ego_d = self._cx_project(route, cum, pos)

        self._cx_refresh_lane_offsets(route, cum, pos, ego_d)
        base_off = self._cx_base_off
        offsets = self._cx_lane_offsets or [base_off]
        left_offs = sorted(d for d in offsets if d > base_off + 1.2)
        target_off = left_offs[-1] if left_offs else base_off

        def begin_shift(to_off: float, phase_name: str):
            """从当前横向位置平滑过渡到 to_off。"""
            self._cx_path_from = ego_d
            self._cx_path_to = to_off
            self._cx_path_start = ego_s + 3.0
            self._cx_target_off = to_off
            ramp = clamp(abs(to_off - ego_d) * self.CX4_SHIFT_RAMP_FACTOR,
                         self.CX4_SHIFT_RAMP_MIN, self.CX4_SHIFT_RAMP_MAX)
            avail = total - self._cx_path_start - 4.0
            self._cx_ramp = max(4.0, min(ramp, max(4.0, avail)))
            self._cx_phase = phase_name
            print(f"[超车] {phase_name}: {ego_d:+.2f}→{to_off:+.2f}m "
                  f"过渡 {self._cx_ramp:.0f}m s={ego_s:.0f}/{total:.0f}m")

        phase = str(getattr(self, "_cx_phase", "CRUISE") or "CRUISE")
        reason = "巡航"

        if phase == "CRUISE":
            lead = self._cx4_lead(msg, route, cum, ego_s, ego_d,
                                  self.CX4_TRIGGER_DIST)
            slow_lead = (lead is not None
                         and lead[2] < self.CX4_CRUISE_SPEED - 1.5
                         # 元素刚起步（<1.5s 或车速 <6m/s）不并线：此时
                         # 还在加速，横向控制余量最小，先稳住本车道。
                         and used_s > 1.5 and speed > 6.0)
            if slow_lead and target_off > base_off + 1.2:
                clear, why = self._cx4_lane_clear(
                    msg, route, cum, ego_s, speed, target_off,
                    ahead=26.0, back=12.0)
                if clear and len(left_offs) > 1:
                    # 跨多条车道：中间车道也必须净空
                    for d_mid in [d for d in offsets
                                  if base_off + 0.8 < d < target_off - 0.8]:
                        ok, why_mid = self._cx4_lane_clear(
                            msg, route, cum, ego_s, speed, d_mid,
                            ahead=14.0, back=12.0)
                        if not ok:
                            clear = False
                            why = f"中间道{d_mid:+.1f}:{why_mid}"
                            break
                if clear:
                    begin_shift(target_off, "SHIFT_OUT")
                else:
                    reason = f"等待左道({why})"
            elif slow_lead:
                reason = "无可借车道"
            else:
                reason = "本车道跟随"
        elif phase == "SHIFT_OUT":
            if (ego_s >= self._cx_path_start + self._cx_ramp
                    or abs(ego_d - self._cx_path_to) < 0.35):
                self._cx_phase = "PASS"
            else:
                reason = "向左并线"
        elif phase == "PASS":
            reason = "超车中"
            if not self._cx4_base_ahead(
                    msg, route, cum, ego_s, base_off,
                    ahead=self.CX4_RETURN_AHEAD):
                begin_shift(base_off, "SHIFT_BACK")
            elif total - ego_s < 70.0:
                # 剩余路段不足以「甩开再回并」：先并回去，避免到终点
                # 还停在左车道（规则要求沿指定道路到达检查点）。
                begin_shift(base_off, "SHIFT_BACK")
        elif phase == "SHIFT_BACK":
            reason = "回并"
            if (ego_s >= self._cx_path_start + self._cx_ramp
                    or abs(ego_d - base_off) < 0.30):
                self._cx_phase = "DONE"
        else:
            phase = "DONE"
            self._cx_phase = "DONE"
            self._cx_target_off = base_off
            reason = "完成"
        phase = str(self._cx_phase)
        self._cx_reason = reason

        # ---- 横向参考线：横移段用「当前偏移→目标偏移」过渡，其余保持 ----
        if phase in ("SHIFT_OUT", "SHIFT_BACK"):
            ref = offset_trajectory_between(
                route, self._cx_path_start, self._cx_ramp,
                self._cx_path_from, self._cx_path_to)
            desired = self._cx_desired_off(ego_s)
        else:
            desired = target_off if phase == "PASS" else base_off
            ref = offset_trajectory_lateral(
                route, 0.0, total, desired, ramp=1.0)

        # ---- 纵向：目标走廊前车 + 安全间距 ----
        target_v = min(self.CX4_CRUISE_SPEED,
                       cfg.CONTINUOUS_MAX_SPEED_MPS)
        lead = self._cx4_lead(msg, route, cum, ego_s, desired, 45.0)
        if lead is not None:
            gap, _od, lv = lead
            safe = lv + math.sqrt(
                2.0 * 2.5 * max(gap - self.CX4_GAP_TARGET, 0.0))
            target_v = min(target_v, max(0.0, safe))
            if gap < self.CX4_GAP_MIN:
                target_v = min(target_v, max(0.0, lv * 0.6))
        # 目标速度变化率限制，守住 |a|≤5
        if target_v > speed:
            target_v = min(target_v, speed + 2.5 * dt)
        else:
            target_v = max(target_v, speed - 3.0 * dt)

        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        thr, brk = speed_control(speed, target_v, cfg, dt)
        vc.throttle = min(thr, 3.0 / max(cfg.A_FULL_THROTTLE, 1e-3))
        vc.brake = min(brk, 3.5 / max(cfg.A_FULL_BRAKE, 1e-3))

        # ---- 横向：跟踪「偏移参考线」ref（里面已经含目标车道偏移）----
        # 横移段自车本就该偏离推荐轨迹，所以这里只做平滑/限幅，不做
        # 直线保持，避免两套参考线互相打架。
        steer = steering_control(pos, yaw, speed, ref, cfg,
                                 lookahead=self._cx4_lookahead(speed))
        vc.steering = self._steer_command(msg, pos, yaw, steer,
                                          straight_hold=False)

        # ---- 最后一道碰撞保护：车身矩形间距 ----
        body_gap = self._cx_body_gap(msg, route, cum, ego_s, ego_d)
        if body_gap < self.CX4_BODY_STOP_GAP:
            vc.throttle = 0.0
            vc.brake = 1.0
        elif body_gap < self.CX4_BODY_SLOW_GAP:
            span = max(self.CX4_BODY_SLOW_GAP - self.CX4_BODY_STOP_GAP, 1e-3)
            sev = clamp((self.CX4_BODY_SLOW_GAP - body_gap) / span, 0.0, 1.0)
            vc.throttle = min(vc.throttle, 0.30)
            vc.brake = max(vc.brake, 0.15 + 0.35 * sev)

        self._last_target_speed = target_v
        self._last_end_distance = (
            distance_2d(pos, msg.scene_status.end_point)
            if msg.scene_status.end_point is not None else float("inf"))
        now = msg.scene_status.used_time
        if now - getattr(self, "_cx_log_t", -9.0) >= 1.0:
            self._cx_log_t = now
            gap_txt = (f"{lead[0]:.1f}" if lead is not None else "inf")
            print(f"[超车] t={now:.1f}s phase={phase} "
                  f"d={ego_d:+.2f} base={base_off:+.2f} "
                  f"tgt_off={self._cx_target_off:+.2f} "
                  f"v={speed:.1f}→{target_v:.1f} gap={gap_txt} "
                  f"body={body_gap:.2f} {reason}")
        return vc

    # [连续场景] 车辆跟随 | 任务：前车驶离后沿轨迹平稳到达检查点
    def _control_follow(self, msg: SimCarMsg) -> VehicleControl:
        """车辆跟随（规则 2.6）：前车在时保持 ≥5m，前车走后平稳到检查点。

        规则只要求「100s 内到达蓝色检查点」，并在前车仍在时保持中心距
        ≥5m（小于 5m 一次性扣 20）。前车开出/消失/加速后，基类会回落到
        ``_control_cruise``，巡航分支自带避线偏移；而前车仍在时基类只做
        纯追踪，完全没有避线。

        连续场景 2 的跟随段是「右侧紧邻道路边线」的单车道（实景地图
        车道中心 y≈0.35，右侧 SIDE 边线 y≈-1.56，两者只差约 1.9m），
        推荐轨迹又略偏右（y≈0.05~0.35）。纯追踪在并回右车道和长直段
        会切内角偏右，车身边缘很容易压到 SIDE 边线（每类首次 -10）。
        因此这里两件事：
          1. 前车在时也叠加巡航的 ``_driving_line_avoid``：余量不足时
             把前瞻点向远离边线的一侧平移，并按余量压速度；
          2. 前车消失时基类已走巡航分支、偏移已生效，这里不再用
             无偏移的纯追踪覆盖它（旧实现会把这层保护抹掉）。
        速度仍统一压到 8m/s 以内，并随距检查点递减。
        场景 1 没有跟随元素，该分支不会触发。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        # 先判定一次前车：基类在「无前车」时会回落到 _control_cruise，
        # 该分支内部已经调用过 _driving_line_avoid；这里据此避免同一帧
        # 重复推进避线平滑器。
        front = find_front_vehicle(msg, pos, yaw, self.cfg)
        vc = super()._control_follow(msg)
        if not (self._continuous and self.scene_kind == SceneKind.FOLLOW):
            return vc
        v = max(0.0, msg.main_vehicle.speed)

        # 统一限速：无论前车是否还在，跟车元素都不超过 8m/s。
        # 实测前车在 55~80m 外时，基类间距闭环会把车速拉到 14m/s（51km/h），
        # 前车一消失就要从 14m/s 急刹，触发加速度越界告警，进弯还会甩到
        # 道路边上。规则只要求 ≥5m 且 100s 内到检查点，压到 8m/s 足够。
        v_cap = 8.0
        ep = msg.scene_status.end_point
        if ep is not None:
            d_end = distance_2d(pos, ep)
            v_cap = min(v_cap, 3.0 + 0.15 * max(d_end, 0.0))
        # 前方曲率限速：横向加速度按 3m/s² 反解，弯道前先降速
        if msg.trajectory:
            idx = closest_point_index(msg.trajectory, pos)
            curv = max_curvature_ahead(msg.trajectory, idx, 20.0)
            if curv > 1e-3:
                v_cap = min(v_cap, math.sqrt(3.0 / curv))

        # 主动避线：前车仍在、或基类还处在起步稳压早期（未走巡航）时，
        # 偏移还没算过，需要在这里补上并覆盖转向。前车消失后基类走
        # _control_cruise，转向已带偏移，直接沿用。
        used = msg.scene_status.used_time
        if not (front is None and used >= 0.8):
            line_offset, line_speed_cap = self._driving_line_avoid(msg)
            v_cap = min(v_cap, line_speed_cap)
            # 基类/本文件此前的转向都是「裸纯追踪」：跟随元素的前瞻只有
            # 2~4m，推荐轨迹一抖方向盘就左右摆。这里统一过稳定层
            # （直线段直接保持、其余一阶平滑 + 每帧限幅）。
            vc.steering = self._steer_command(
                msg, pos, yaw,
                steering_control(pos, yaw, v, msg.trajectory, self.cfg,
                                 lateral_offset=line_offset),
                lateral_hint=line_offset)

        if v > v_cap:
            vc.throttle = 0.0
            # 明显超速时补一点制动（只加不减，不覆盖基类更强的跟车刹车），
            # 避免前车丢失回落到巡航后冲到 8m/s 以上再贴线。
            if v > v_cap + 0.5:
                vc.brake = max(vc.brake, min(0.50, 0.15 * (v - v_cap)))
        return vc

    # [连续场景] 左侧超车收尾保护 | 任务：临近检查点不再急加速
    def _control_overtake5(self, msg: SimCarMsg) -> VehicleControl:
        vc = super()._control_overtake5(msg)
        if not (self._continuous and self.scene_kind == SceneKind.OVERTAKE):
            return vc
        ep = msg.scene_status.end_point
        if ep is None:
            return vc
        pos = ego_pos(msg)
        d_end = distance_2d(pos, ep)
        if d_end < 15.0:
            # 并回终点车道后距检查点不足 15m，速度压到 6m/s 以内，
            # 避免突然加速冲过检查点或撞上前方障碍物。
            if abs(msg.main_vehicle.speed) > 6.0:
                vc.throttle = min(vc.throttle, 0.0)
        # 规则 2.5-5：到达同一车道终点不算结束，检查点只在右车道。
        # 最后 8m 若车身明显偏离推荐轨迹（仍在左车道），强制回到轨迹，
        # 避免「超完车停在左车道」导致该元素 0 分。
        if d_end < 8.0 and msg.trajectory:
            off = min(distance_2d(pos, p) for p in msg.trajectory)
            if off > 1.0:
                vc.steering = steering_control(
                    pos, ego_yaw_rad(msg), max(0.0, msg.main_vehicle.speed),
                    msg.trajectory, self.cfg)
        return vc

    # [连续场景] 泊车入口 | 任务：把垂直泊车拦截到本文件的远段接近流程
    def _control_park(self, msg: SimCarMsg) -> VehicleControl:
        """垂直泊车接管入口。

        `(2).py` 的 `_dispatch` 通过 `STATE_HANDLERS` 把 VERTICAL_PARK
        固定分派到 `_control_park`，不会调用本文件的 `_control_park7`。
        若直接走父类实现，泊车元素一进入就会在 80m 内选车位并斜着开向
        准备点，实测在距终点约 140m 处就把车带出了车道、开上路边。
        这里显式转交：远段仍沿推荐轨迹正常巡航，靠近泊车区再切倒车。
        """
        if (self._continuous
                and self.scene_kind == SceneKind.VERTICAL_PARK
                and self._vpark is not None):
            return self._control_park7(msg)
        return super()._control_park(msg)

    def _control_park7(self, msg: SimCarMsg) -> VehicleControl:
        """垂直泊车：远段沿推荐轨迹接近，泊车区改用外部实现。

        规则 2 元素 5：200s 内到达停车检查点并保持 5s，压线每类 -20，
        碰撞 -5×v。controller33 的 park7 在车位前约 5m 会因邻车触发
        反复「借道」而卡住；这里仅在距停车检查点较远时借它沿路线接近，
        进入 40m 泊车区后交给 single_car_controller.py 的垂直泊车流程：
        沿车道驶过车位到准备点 → 停稳挂倒挡 → 规划曲线倒入两车中间 →
        停稳保持 5s。
        """
        if not (self._continuous
                and self.scene_kind == SceneKind.VERTICAL_PARK
                and self._vpark is not None):
            return super()._control_park(msg)

        far = getattr(
            self.cfg, "CONTINUOUS_VERTICAL_FAR_APPROACH_DIST", 20.0)
        if len(self._static_element_names()) == 8:
            # 场景 3 的垂直车道泊车元素接近段长（约 240m），提前到
            # 35m 切换，给「沿车道驶过车位 → 停稳挂倒挡」留足距离。
            far = max(far, 35.0)

        if not self._vpark_ready:
            if self._park_area_distance(msg) > far:
                # 远段：沿推荐轨迹正常巡航。不能交给泊车控制器——它
                # 会从几十米外就斜着开向车位，把车带出车道开上路边。
                return self._control_cruise(msg)

            # 进入泊车区：用当前位姿/地图计算准备点与倒车目标
            self._vpark._lane_match = None
            try:
                ok = self._vpark._prepare_park_target(msg)
            except Exception:  # noqa: BLE001 - 外部实现异常时退回泊车入口
                traceback.print_exc()
                return super()._control_park(msg)
            if not ok or not getattr(self._vpark, "_park_vertical", False):
                if ok:
                    print("[连续场景] 元素5 车位未被识别为垂直车位，"
                          "退回 controller33 park7")
                return super()._control_park(msg)

            # 该地图车位口几乎与车道中心重合：若准备点停在车道中心，
            # 90° 倒车圆弧的半径被几何关系锁死为「车位中心到准备点的
            # 横向距离」（实测约 2.3m），而满舵实际最小半径约 4.2m，
            # 路径不可跟踪，车身会切内角蹭到邻车。
            # 因此把准备点沿车位入口方向（远离车位）外移，使横向距离
            # ≥ 规划半径 + 末段直线余量；外移量上限 2.6m，车身最远只
            # 进入相邻同向车道约 1.2m（该车道线为虚线，不属禁压线）。
            target = getattr(self._vpark, "_park_target", None)
            entry = getattr(self._vpark, "_park_entry", None)
            staging = getattr(self._vpark, "_park_staging", None)
            if target is not None and entry is not None and staging is not None:
                curv = max(self._vpark.cfg.PARK_VERTICAL_MAX_CURV, 1e-6)
                r_plan = 1.0 / curv
                # 准备点到车位中心的横向距离（沿车位入口方向）
                lateral = ((staging.x - target.x) * entry[0]
                           + (staging.y - target.y) * entry[1])
                shift = min(max(0.0, r_plan + 0.45 - lateral), 2.6)
                if shift > 0.0:
                    self._vpark._park_staging = Vector3(
                        staging.x + entry[0] * shift,
                        staging.y + entry[1] * shift, 0.0)
                    print(f"[连续场景] 元素5 准备点外移 {shift:.2f}m："
                          f"横向 {lateral:.2f}→{lateral + shift:.2f}m，"
                          f"规划半径 {r_plan:.2f}m")

            self._vpark_ready = True
            staging = self._vpark._park_staging
            staging_txt = (f"({staging.x:.1f},{staging.y:.1f})"
                           if staging is not None else "?")
            print("[连续场景] 元素5 进入泊车区：切换为 "
                  "single_car_controller.py 垂直泊车流程，"
                  f"准备点={staging_txt}")

        # 倒车末段兜底：距车位中心足够近且已基本停住时，先检查航向。
        # 外部纯追踪在该仿真里会稳定多转 7~8°，直接保持会斜停在车位里、
        # 车身角点压到白线。航向偏差大时先进/倒一次姿态回正，再保持。
        if (getattr(self._vpark._park_phase, "name", "") == "REVERSE"
                and getattr(self._vpark, "_park_target", None) is not None):
            d_target = distance_2d(ego_pos(msg),
                                   self._vpark._park_target)
            aligning = getattr(self, "_vp_align_phase", None) is not None
            if aligning or (d_target < 0.18
                            and abs(msg.main_vehicle.speed) < 0.12):
                vc = self._vp_align(msg, d_target)
                if vc is not None:
                    self._update_park_telemetry(msg)
                    self._log_vpark_debug(msg, vc)
                    return vc
                print(f"[连续场景] 元素5 距车位中心 {d_target:.2f}m，"
                      "进入 5s 保持")
                vc = self._vpark._park_enter_hold(msg)
                self._update_park_telemetry(msg)
                self._log_vpark_debug(msg, vc)
                return vc

        # 每帧按当前位姿重新判定黄线安全侧：external 的
        # _park_line_guard 用「准备时记录的一侧」判断余量，若最近线段
        # 的符号翻转，会把正常的 6m 余量算成负值并一直满刹车（表现为
        # 车在车位前突然停死）。这里强制保持 room=|side|，只有真的
        # 贴近黄线时才减速。
        self._refresh_vpark_line_side(msg)
        vc = self._vpark._control_park_vertical(msg)
        self._smooth_vpark_reverse(msg, vc)
        self._update_park_telemetry(msg)
        self._log_vpark_debug(msg, vc)
        return vc

    def _smooth_vpark_reverse(self, msg: SimCarMsg, vc: VehicleControl):
        """倒车段：把速度稳定在 0.42m/s，并给踏板加斜率限制。

        仿真车低速油门响应偏强，外部实现按 0.45m/s 目标会给到 0.1~0.18
        油门，实际车速冲到 1m/s，再急刹回来，导致左右摆动、切内角蹭
        邻车。这里改成小油门 + 死区 + 限斜率，并保持一个明显为负的
        倒车速度，避免在 0 附近反复穿越触发平台加速度告警。
        """
        if getattr(self._vpark._park_phase, "name", "") != "REVERSE":
            self._vp_rev_thr = 0.0
            self._vp_rev_brk = 0.0
            self._vp_align_phase = None
            return
        # 外部的邻车/黄线/到位急刹优先，直接放行
        if vc.brake >= 0.70:
            self._vp_rev_thr = 0.0
            self._vp_rev_brk = vc.brake
            return

        # 转向沿用此前能稳定泊入的 1.10 倍补偿（实测满舵曲率约 0.30/m）。
        # 试过限幅/航向阻尼，都会破坏纯追踪收敛（0.02m 急停或偏 16°），
        # 因此保留这组已验证参数，姿态误差改用泊入后微调处理。
        vc.steering = clamp(vc.steering * 1.10, -1.0, 1.0)
        speed = abs(msg.main_vehicle.speed)
        target = 0.30
        target_obj = getattr(self._vpark, "_park_target", None)
        if target_obj is not None:
            d = distance_2d(ego_pos(msg), target_obj)
            if d < 0.8:
                # 临近车位中心线性降速，最后一次减速到停，减少急刹冲击
                target = min(target, max(0.08, 0.50 * d))
        # 车位后白线余量减速：规则要求停稳后车身四角距后白线仍留
        # VERTICAL_PARK_SLOT_MARGIN(0.10m)。仿真控制周期约 0.7s，
        # 0.30m/s 一帧推进 0.21m，远超 0.10~0.20m 的容差窗口，
        # 会停深到 0.07m 而判失败、被迫反复揉库。这里按后白线余量
        # 线性降速到 0.06~0.2m/s，把落点收进容差窗口。
        try:
            _side, rear_clear, _near = \
                self._vpark._park_vertical_slot_clearances(
                    msg, ego_pos(msg), ego_yaw_rad(msg))
        except Exception:  # noqa: BLE001 - 取不到余量时保持原速度策略
            rear_clear = float("inf")
        if math.isfinite(rear_clear):
            target = min(target, max(0.06, (rear_clear - 0.16) * 0.45))
        err = target - speed
        if err > 0.04:
            thr, brk = min(0.10, max(0.03, err * 0.25)), 0.0
        elif err < -0.04:
            thr, brk = 0.0, min(0.35, -err * 0.80)
        else:
            thr, brk = 0.0, 0.0
        thr = clamp(thr, self._vp_rev_thr - 0.02,
                    self._vp_rev_thr + 0.02)
        brk = clamp(brk, self._vp_rev_brk - 0.03,
                    self._vp_rev_brk + 0.03)
        self._vp_rev_thr = thr
        self._vp_rev_brk = brk
        vc.throttle = thr
        vc.brake = brk

    def _vp_align(self, msg: SimCarMsg, d_target: float):
        """泊入后的姿态回正：前进小弧转正车头，再直线倒回中心。

        仿真里倒车纯追踪会稳定多转约 7~8°，直接保持会斜停在车位里，
        车身角点压白线。这里不动原倒车控制，只在到位后用一次
        「前进打舵 → 直线倒回」把车头与参考车摆平。
        返回 None 表示回正结束（调用方进入 5s 保持）。
        """
        vp = self._vpark
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        nose = getattr(vp, "_park_nose", None)
        target = getattr(vp, "_park_target", None)
        if nose is None or target is None:
            self._vp_align_phase = None
            return None
        nose_yaw = math.atan2(nose[1], nose[0])
        e = norm_angle(yaw - nose_yaw)
        now = msg.scene_status.used_time
        phase = getattr(self, "_vp_align_phase", None)
        if phase is None:
            if abs(e) <= 0.035:
                return None          # 航向已够准，直接保持
            self._vp_align_phase = "FWD"
            self._vp_align_t = now
            self._vp_align_e0 = e
            self._vp_align_travel = 0.0
            self._vp_align_prev = (pos.x, pos.y)
            print(f"[元素5-对齐] 航向误差 {math.degrees(e):+.1f}°，"
                  "前进打舵回正")
            phase = "FWD"
        prev = getattr(self, "_vp_align_prev", None)
        if prev is not None:
            self._vp_align_travel += math.hypot(
                pos.x - prev[0], pos.y - prev[1])
        self._vp_align_prev = (pos.x, pos.y)
        if now - self._vp_align_t > 20.0:
            print("[元素5-对齐] 超时，直接保持")
            self._vp_align_phase = None
            return None
        try:
            clear = vp._park_vertical_pose_clearance(msg, pos, yaw)
        except Exception:  # noqa: BLE001 - 校核失败时不冒险
            clear = float("inf")
        if clear < 0.10:
            print(f"[元素5-对齐] 邻车间隙 {clear:.2f}m，放弃回正")
            self._vp_align_phase = None
            return None

        vc = VehicleControl()
        if phase == "FWD":
            vc.gear = GearMode.DRIVE
            if speed < 0.05:
                vc.throttle, vc.brake = 0.05, 0.0
            elif speed > 0.28:
                vc.throttle, vc.brake = 0.0, 0.25
            else:
                vc.throttle, vc.brake = 0.02, 0.0
            # 该仿真前进时正转向=顺时针（与倒车相反），取与误差同号
            vc.steering = math.copysign(0.42, self._vp_align_e0)
            done = (e * self._vp_align_e0 <= 0.0 or abs(e) < 0.010
                    or self._vp_align_travel > 1.6)
            if done:
                vc.throttle, vc.brake, vc.steering = 0.0, 0.60, 0.0
                if speed < 0.05:
                    self._vp_align_phase = "REV"
                    self._vp_align_travel = 0.0
                    self._vp_align_prev = (pos.x, pos.y)
                    print(f"[元素5-对齐] 车头已回正（误差 "
                          f"{math.degrees(e):+.1f}°），倒车回位")
            return vc

        # REV：方向盘保持直，沿当前车头方向倒回中心
        vc.gear = GearMode.REVERSE
        vc.steering = 0.0
        # 回位倒车同样守住车位后白线余量：0.28m/s × 0.7s 一帧就
        # 推进近 0.2m，必须提前收住，避免对齐动作把停深问题带回来。
        try:
            _side, rear_clear, _near = \
                vp._park_vertical_slot_clearances(msg, pos, yaw)
        except Exception:  # noqa: BLE001
            rear_clear = float("inf")
        if math.isfinite(rear_clear) and rear_clear <= 0.16:
            vc.throttle, vc.brake = 0.0, 0.60
            if speed < 0.05:
                print(f"[元素5-对齐] 回位到后白线余量 {rear_clear:.2f}m，"
                      "停稳进入保持")
                self._vp_align_phase = None
                return None
            return vc
        if speed < 0.05:
            vc.throttle, vc.brake = 0.05, 0.0
        elif speed > 0.28:
            vc.throttle, vc.brake = 0.0, 0.25
        else:
            vc.throttle, vc.brake = 0.02, 0.0
        if d_target < 0.12 or self._vp_align_travel > 2.0:
            vc.throttle, vc.brake = 0.0, 0.60
            if speed < 0.05:
                print(f"[元素5-对齐] 回位完成：距中心 {d_target:.2f}m，"
                      f"航向 {math.degrees(e):+.1f}°")
                self._vp_align_phase = None
                return None
        return vc

    def _refresh_vpark_line_side(self, msg: SimCarMsg):
        border = getattr(self._vpark, "_park_line_border", None)
        if border is None:
            return
        match = nearest_border_match(
            ego_pos(msg), ego_yaw_rad(msg), [border])
        if match is not None:
            self._vpark._park_line_side = 1.0 if match[3] >= 0.0 else -1.0

    def _log_vpark_debug(self, msg: SimCarMsg, vc: VehicleControl):
        """元素5 每 0.5s 打印一次外部泊车状态，定位卡死点。"""
        now = msg.scene_status.used_time
        if now - self._vpark_log_t < 0.5:
            return
        self._vpark_log_t = now
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        staging = getattr(self._vpark, "_park_staging", None)
        d_stage = distance_2d(pos, staging) if staging is not None else float("inf")
        ahead = float("nan")
        if staging is not None and getattr(self._vpark, "_park_lane_dir", None):
            lane = self._vpark._park_lane_dir
            ahead = ((staging.x - pos.x) * lane[0]
                     + (staging.y - pos.y) * lane[1])
        stage_edge = getattr(self._vpark, "_park_stage_edge", None)
        short = float("nan")
        if stage_edge is not None and getattr(self._vpark, "_park_target", None):
            half_len = msg.main_vehicle.length * 0.5
            rear_x = pos.x - math.cos(yaw) * half_len
            rear_y = pos.y - math.sin(yaw) * half_len
            lane = self._vpark._park_lane_dir
            rear_s = ((rear_x - self._vpark._park_target.x) * lane[0]
                      + (rear_y - self._vpark._park_target.y) * lane[1])
            short = stage_edge - rear_s
        print(
            f"[元素5] t={now:.1f}s pos=({pos.x:.1f},{pos.y:.1f}) "
            f"yaw={math.degrees(yaw):.1f} v={msg.main_vehicle.speed:+.2f} "
            f"phase={self._vpark._park_phase.name} "
            f"d_stage={d_stage:.2f} ahead={ahead:+.2f} short={short:+.2f} "
            f"thr={vc.throttle:.2f} brk={vc.brake:.2f} "
            f"str={vc.steering:+.2f} gear={vc.gear.name}")

    def _park_area_distance(self, msg: SimCarMsg) -> float:
        """自车到停车检查点的距离（决定是否进入泊车区）。

        只认子场景终点，不取「最近的任意车位」：连续场景沿途（例如
        距终点约 140m 处）可能还有其他车位，按最近车位判定会让控制器
        提前几十米离开车道、斜着开向路边车位。
        """
        pos = ego_pos(msg)
        ep = msg.scene_status.end_point
        if ep is not None:
            return distance_2d(pos, ep)
        best = float("inf")
        for ob in msg.obstacles:
            if ob.type != ObstacleType.PARKING_SLOT:
                continue
            best = min(best, distance_2d(pos, parking_slot_center(ob)))
        return best

    def _update_park_telemetry(self, msg: SimCarMsg):
        """把车身边缘到禁压线的余量同步给连续场景评分自检。"""
        if self._line_index is None:
            return
        clearance, _, _ = self._line_index.nearest_with_point(
            ego_pos(msg), self.cfg.LINE_INDEX_MAX_DIST)
        self._last_line_clearance = clearance
        self._last_body_margin = (
            clearance - msg.main_vehicle.width * 0.5)

    @staticmethod
    def _estimate_element_score(note: dict) -> float:
        """按连续场景评分规则估算单个元素得分（不含时间附加分）。

        口径：到达检查点得基础分（垂直泊车 200，其余 100）；
        |a|≤5 加 10；超速 60km/h 扣 10；压线按元素难度扣 10/20。
        压线只按“检测到车身边缘越线”估一类，实际平台按线型分别扣。
        """
        name = note.get("name", "")
        dur = float(note.get("duration", 0.0))
        limit = float(note.get("limit", 0.0) or 0.0)
        if limit > 0.0 and dur > limit:
            return 0.0
        # 命中连续场景 2 的常量表时用准确分值；否则回退原有启发式，
        # 场景 1 的直角转弯/变道/直行/连续转弯/垂直泊车结果不变。
        spec = scene2_spec_for(name)
        if spec is None:
            spec = scene3_spec_for(name)
        if spec is None:
            spec = scene4_spec_for(name)
        if spec is not None:
            score = float(spec["score"])
            line_penalty = float(spec["line_penalty"])
        else:
            score = 200.0 if "泊车" in name else 100.0
            heavy = ("泊车" in name or "变道" in name or "连续转弯" in name)
            line_penalty = 20.0 if heavy else 10.0
        if float(note.get("max_accel", 999.0)) <= 5.0:
            score += 10.0
        if float(note.get("max_speed", 0.0)) * 3.6 > 60.0:
            score -= 10.0
        if note.get("line_touch"):
            score -= line_penalty
        return max(0.0, score)

    def report_continuous(self):
        if not self._continuous:
            return

        current_used = (self._element_prev_used
                        if self._element_prev_used is not None else 0.0)
        if self._used_time_resets > 0:
            total = self._total_element_time + max(0.0, current_used)
            total_note = "按元素用时累加"
        else:
            total = max(0.0, current_used)
            total_note = "按全局计时"

        # 按静态元素个数取基准用时：场景 1=180s、2=210s、3=285s…
        base_time = CONTINUOUS_BASE_TIME_BY_COUNT.get(
            len(self._static_element_names()), CONTINUOUS_SCENE1_BASE_TIME)
        # 场景门控：仅 8 元素整场（连续场景 3）启用场景 3 分值表。
        # 必须在下面调用 _estimate_element_score 之前置位。
        global _ACTIVE_CONTINUOUS_SCENE3, _ACTIVE_CONTINUOUS_SCENE4
        count = len(self._static_element_names())
        _ACTIVE_CONTINUOUS_SCENE3 = (count == 8)
        _ACTIVE_CONTINUOUS_SCENE4 = (count == 12)
        print("=" * 64)
        print("[连续场景评分自检]")

        notes = list(self._element_notes)
        if self._element_kind_name:
            notes.append({
                "name": self._element_kind_name,
                "duration": max(0.0, current_used),
                "limit": self._element_time_limit,
                "reason": "当前元素",
                "max_speed": self._element_max_speed,
                "max_accel": self._element_max_accel,
                "min_margin": self._element_min_margin,
                "line_touch": self._element_line_touch,
            })

        for i, note in enumerate(notes, 1):
            dur = note["duration"]
            limit = note["limit"]
            over = dur > limit
            status = "超时" if over else "OK"
            margin = note["min_margin"]
            margin_txt = (f"{margin:+.2f}m" if math.isfinite(margin) else "?")
            print(f"  元素{i}: {note['name']}  用时 {dur:.1f}s"
                  f"/{limit:.0f}s [{status}]  原因={note['reason']}")
            print(f"         最高 {note['max_speed'] * 3.6:.1f}km/h"
                  f"  max|a|={note['max_accel']:.2f}m/s²"
                  f"  压线余量={margin_txt}"
                  f"{'  ⚠压线' if note['line_touch'] else ''}"
                  f"  规则估算得分={self._estimate_element_score(note):.0f}")

        # 每个元素只计最后一次尝试（超时重开以最后一次为准）
        last_by_name = {}
        for note in notes:
            last_by_name[note["name"]] = note
        est_total = sum(
            self._estimate_element_score(n) for n in last_by_name.values())

        def full_score(name: str) -> float:
            spec = scene2_spec_for(name)
            if spec is None:
                spec = scene3_spec_for(name)
            if spec is None:
                spec = scene4_spec_for(name)
            base = (float(spec["score"]) if spec is not None
                    else (200.0 if "泊车" in name else 100.0))
            return base + 10.0

        full_total = sum(full_score(n["name"])
                         for n in last_by_name.values())
        print(f"  元素估算总分: {est_total:.0f} / {full_total:.0f}"
              f"（满分口径：到达检查点 + |a|≤5 + 不超速 + 不压线）")
        if est_total >= full_total:
            print("  ★ 已达到规则意义上的元素满分状态")
        else:
            print("  ⚠ 未达满分：检查上面带 ⚠ 的元素"
                  "（超时/压线/超速/|a|>5）")

        print(f"  总用时: {total:.1f}s（{total_note}；基准 {base_time:.0f}s）")
        if total < base_time:
            bonus = 0.1 * (base_time - total)
            print(f"  时间附加分估算: {bonus:.1f} 分")
        else:
            print("  时间附加分估算: 0.0 分（超过基准，无附加分）")

        print(f"  全程最高车速: {self._max_speed * 3.6:.1f}km/h"
              f"（限速 60km/h）")
        print(f"  全程 max|a|: {self._max_abs_accel:.2f}m/s²"
              f"（≤5 每元素 +10）")
        if math.isfinite(self._min_body_margin):
            print(f"  车身边缘距禁压线最小余量: {self._min_body_margin:+.2f}m"
                  f"（<0 即压线）")
        print("=" * 64)


def make_config() -> Config:
    """连续场景的调参配置。"""
    cfg = Config()
    # 平直路段允许跑到 54km/h，仍留 6km/h 余量；弯道再按曲率降速
    cfg.TARGET_SPEED = 15.0
    # 跟随元素（场景 2/3/4）：规则红线是中心距 <5m 扣 20 分。
    # 目标间距多留 0.4m 余量，避免紧跟时瞬时跌到 5m 以下被罚。
    # 场景 1 没有跟随元素，不受影响。
    cfg.FOLLOW_GAP = 5.4
    # 连续场景弯道更稳：横向加速度 2.2m/s²（压线余量优先）、曲率预瞄 35m
    cfg.CONTINUOUS_LAT_ACCEL = 2.2
    cfg.CONTINUOUS_CURVE_LOOKAHEAD = 35.0
    # 车辆直行元素采用 11m/s（39.6km/h）的平稳匀速
    cfg.STRAIGHT_SPEED_CONTINUOUS = 11.0
    # 车辆变道保持基类的 12m/s（43.2km/h）
    cfg.LANE_CHANGE_SPEED = 12.0
    # 靠泊车元素入口提前减速，避免冲过准备点
    cfg.CONTINUOUS_PARK_APPROACH_DIST = 15.0
    cfg.CONTINUOUS_PARK_APPROACH_SPEED = 5.0
    # 平行泊车：距最近车位该距离内才交给平行泊车接近流程。
    # 远了会朝准备点斜插；近了会开过空位，只能斜着倒进车位。
    cfg.CONTINUOUS_PARALLEL_FAR_APPROACH_DIST = 20.0
    # 连续场景 2 元素 7：前后邻车中心距约 12m、空位仅 5.5m。原准备点
    # 越过车位 3.5m，位置几乎顶到前车，S 形倒车末段车头扫过前车车尾，
    # 规划间隙只有约 0.3m；实测跟踪误差一大就撞上前车并卡死。准备点
    # 收 1.5m（越过车位 2.0m），并让倒车路径终点向车位后方收 0.4m，
    # 规划间隙可抬到 0.8m 以上；少退的 0.4m 由末端对正前进补回。
    cfg.PARK_LANE_STAGE_EXTRA = 2.0
    # 准备点再向车位一侧偏 0.30m（0.55→0.85）：横向倒车距离从 4.26m
    # 降到约 3.96m，同样的纵向空间下可用更大的转弯半径（曲率从
    # 0.22 降到 0.19 左右），纯追踪才不会因满舵饱和而落后 27°。
    cfg.PARK_LANE_STAGE_OFFSET = 0.85
    cfg.PARK_LANE_GOAL_BACKOFF = 0.40
    # 倒车途中离邻车不足 0.22m 就提前转末端对正（此时尚未接触），
    # 不足 0.06m 立即刹停，避免碰撞扣 -5×v。
    cfg.PARK_LANE_CLEAR_ABORT = 0.22
    cfg.PARK_LANE_CLEAR_STOP = 0.06
    # 倒车踏板限斜率：平台控制帧约 0.7s，油门从 0.12 一帧掉到 0 会让
    # 车速在 0 与 0.5m/s 之间来回跳，第二段圆弧的转向被抵消一半，
    # 车头到车位口还差 15~20°。限斜率让倒车速度连续、跟踪更稳。
    cfg.PARK_LANE_CMD_SLEW = 0.05
    cfg.CONTINUOUS_MAX_SPEED_MPS = 16.0       # 57.6km/h，硬保护 60 限速
    # 垂直泊车：距停车检查点该距离内切换到
    # D:\tacecar\single_car_controller.py 的垂直泊车流程；
    # 更远时用 controller33 的 park7 沿路线接近。
    cfg.CONTINUOUS_VERTICAL_FAR_APPROACH_DIST = 20.0
    cfg.PARK_SLOT_MAX_DIST = 250.0
    cfg.P7_PARK_APPROACH_SPEED = 8.0
    cfg.P7_PARK_REVERSE_SPEED = 0.8
    # 到位后保持 5s（规则要求）
    cfg.PARK_HOLD_TIME = 5.0
    cfg.VERTICAL_PARK_HOLD_TIME = 5.0
    return cfg


# ==================== 入口 ====================
# ---- 常驻模式 ----
# True：一个场景跑完后不退出，重新连接并等待平台加载下一个场景，
#       如此循环，直到 Ctrl+C 退出；
# False：只跑一个场景就退出（调试用）。
# 可用环境变量 LIANXU_RESIDENT=0 临时关闭。
RESIDENT_MODE = os.environ.get("LIANXU_RESIDENT", "1") != "0"

# 热键回调通过「当前连接」转发：常驻模式下每个场景都会新建 SceneAPI，
# 不能像单场景入口那样在启动时把某个 api 实例的方法直接注册进 keyboard。
_current_api: SceneAPI | None = None


def _retry_current():
    """重开当前元素（热键 Space）。"""
    if _current_api is not None:
        _current_api.retry_level()


def _skip_current():
    """跳过当前元素（热键 N）。"""
    if _current_api is not None:
        _current_api.skip_level()


def run_one_scene() -> None:
    """连接一个场景并运行到场景结束；返回后由常驻循环重新连接。

    场景结束（平台发 Code5）、连接中断、按 Ctrl+C 或发生异常时返回。
    KeyboardInterrupt 会继续向上抛，由 main 决定是退出进程，避免常驻
    循环把 Ctrl+C 当成普通异常吞掉后重连。
    """
    global _current_api
    api = SceneAPI()
    print("[lianxu] 等待仿真平台连接…")
    api.connect()           # 阻塞直到平台加载场景，常驻循环靠它等下一场
    _current_api = api

    static = api.get_scene_static_data()
    names = [s.name for s in static.sub_scenes]
    print(f"[lianxu] 静态子场景（{len(names)} 个）: {names}")
    if len(names) <= 1:
        print("[lianxu] 提示：当前加载的是单元素场景，控制器按单场景运行。")

    controller = ContinuousSceneController(make_config())
    controller.init_scene(static)

    try:
        for msg, _ in api.main_loop():
            vc = controller.decide(msg)
            api.set_vehicle_control(vc)
    except KeyboardInterrupt:
        print("[lianxu] 手动中断")
        raise
    except Exception:  # noqa: BLE001 - 仿真结束后仍要打印总结
        traceback.print_exc()
    finally:
        try:
            controller.report()
            controller.report_continuous()
        except Exception:  # noqa: BLE001 - 报告失败不影响重连
            traceback.print_exc()
        _current_api = None
        print("[lianxu] 场景结束")


def main() -> int:
    if (keyboard is not None
            and os.environ.get("LIANXU_HOTKEYS", "1") != "0"):
        try:
            keyboard.add_hotkey("space", _retry_current)   # 重开当前元素
            keyboard.add_hotkey("n", _skip_current)        # 跳过当前元素
            print("[热键] 空格=重开当前元素，N=跳过当前元素")
        except Exception:  # noqa: BLE001 - 热键不是必需功能
            print("[提示] 热键注册失败（可能需要管理员权限），继续运行")

    if not RESIDENT_MODE:
        try:
            run_one_scene()
        except KeyboardInterrupt:
            pass
        return 0

    print("[lianxu] 进入常驻模式：场景结束后自动等待下一个场景，"
          "Ctrl+C 退出")
    try:
        while True:
            try:
                run_one_scene()
            except KeyboardInterrupt:
                raise
            except Exception:  # noqa: BLE001 - 单场失败不能终止常驻循环
                print("[lianxu] 场景运行失败：")
                traceback.print_exc()
                time.sleep(1.0)
    except KeyboardInterrupt:
        print("[lianxu] 收到 Ctrl+C，退出")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
