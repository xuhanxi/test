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
    5. 全程把纵向踏板折算的加速度压到 |a|≤5 以内，守住加速加分项。

用法（先启动仿真平台并加载「连续场景1」，再运行）：
    python L1.py

热键：空格 = 重开当前元素，N = 跳过当前元素（会失去时间附加分，慎用）。
自动化运行时可用环境变量 LIANXU_HOTKEYS=0 关闭全局热键。
"""

from __future__ import annotations

import math
import os
import traceback
from types import SimpleNamespace

from metacar import (
    GearMode,
    ObstacleType,
    SceneAPI,
    SceneStaticData,
    SimCarMsg,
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
closest_s_on_path = _CTRL_MOD.closest_s_on_path
distance_2d = _CTRL_MOD.distance_2d
ego_pos = _CTRL_MOD.ego_pos
ego_yaw_rad = _CTRL_MOD.ego_yaw_rad
max_curvature_ahead = _CTRL_MOD.max_curvature_ahead
nearest_border_match = _CTRL_MOD.nearest_border_match
nearest_lane_match = _CTRL_MOD.nearest_lane_match
norm_angle = _CTRL_MOD.norm_angle
parking_slots = _CTRL_MOD.parking_slots
polyline_project = _CTRL_MOD.polyline_project
point_at_s = _CTRL_MOD.point_at_s
rect_corners = _CTRL_MOD.rect_corners
rect_distance = _CTRL_MOD.rect_distance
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


class ContinuousSceneController(SingleCarController):
    """在多元素连续场景中逐元素复用单场景控制律。"""

    # ---- 弯道内轮差保护（连续场景 1 的 S 弯 / 直角弯）----
    # 长车身过弯时内侧后角比车中心更贴近内线（内轮差）。曲率超过
    # CURVE_MARGIN_KNEE 后，每 1/m 追加 CURVE_MARGIN_GAIN 米额外余量，
    # 最多追加 CURVE_MARGIN_CAP 米，让纯追踪提前远离内线。
    CURVE_MARGIN_KNEE = 0.08      # 1/m，约 R < 12.5m 开始介入
    CURVE_MARGIN_GAIN = 1.20      # 每 1/m 追加的余量
    CURVE_MARGIN_CAP = 0.20       # 追加余量上限 m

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

        # 当前元素评分遥测
        self._element_max_speed = 0.0
        self._element_max_accel = 0.0
        self._element_min_margin = float("inf")
        self._element_line_touch = False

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
        vc = super().decide(msg)
        if self._continuous:
            # 全程统计（时间附加分/限速/加速度加分自检）
            self._max_speed = max(
                self._max_speed, abs(msg.main_vehicle.speed))
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f))

            # 当前元素统计
            self._element_max_speed = max(
                self._element_max_speed, abs(msg.main_vehicle.speed))
            self._element_max_accel = max(
                self._element_max_accel, abs(self._a_raw), abs(self._accel_f))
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
            vc.throttle = min(
                vc.throttle,
                a_cap / max(self.cfg.A_FULL_THROTTLE, 1e-3))
            if speed_abs > 0.005:
                vc.brake = min(
                    vc.brake,
                    a_cap / max(self.cfg.A_FULL_BRAKE, 1e-3))
            if speed_abs > 0.10:
                if self._accel_f < -4.0 or self._a_raw < -4.0:
                    vc.brake = min(vc.brake, 0.30)
                if self._accel_f > 4.0 or self._a_raw > 4.0:
                    vc.throttle = min(vc.throttle, 0.45)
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

            if valid:
                half_l = msg.main_vehicle.length * 0.5
                half_w = msg.main_vehicle.width * 0.5
                half_eff = half_w
                if self._lx_all_borders:
                    match = nearest_border_match(
                        pos, yaw, self._lx_all_borders, max_dist=8.0)
                    if match is not None:
                        _pts, _i, _t, _side, border_yaw = match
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
                warn = 0.70
                if self._lanes:
                    lane_match = nearest_lane_match(pos, yaw, self._lanes)
                    if lane_match is not None:
                        lane_half = (lane_match[1] or 0.0) * 0.5
                        max_margin = lane_half - half_w
                        warn = min(0.70, max(0.30, max_margin - 0.08))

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

                if margin < warn:
                    ax, ay = pos.x - qx, pos.y - qy
                    norm = math.hypot(ax, ay)
                    if norm > 1e-6:
                        # 车体坐标下「远离最近线」：正=线在右，前瞻点左移
                        away_left = (-math.sin(yaw) * ax
                                     + math.cos(yaw) * ay) / norm
                        strength = min(
                            1.0, max(0.0, (warn - margin) / warn))
                        target_offset = math.copysign(
                            0.10 + 0.65 * strength, away_left)
                    if margin < 0.65 * warn:
                        cap = 10.0          # 36km/h
                    if margin < 0.35 * warn:
                        cap = 6.0           # 21.6km/h
                    if margin < 0.15 * warn:
                        cap = 3.0           # 10.8km/h，继续走但不蹭线

        # 一阶平滑，避免横向偏移突变导致方向盘抖动
        self._line_offset_f += 0.50 * (target_offset - self._line_offset_f)
        return self._line_offset_f, cap

    def _control_cruise(self, msg: SimCarMsg) -> VehicleControl:
        if not self._continuous:
            return super()._control_cruise(msg)

        # 车辆直行元素：稳定匀速 + 终点平滑停车
        name = f"{self._element_kind_name} {msg.scene_status.sub_scene_name or ''}"
        lower = name.lower()
        if "直行" in name or "直线" in name or "straight" in lower:
            return self._control_straight(msg)
        # 直角转弯/连续转弯走连续场景通用巡航：起步用常规油门，
        # 避免基类直角专项在 v=0 时油门只有 0.002、仿真里起不了步
        # （日志 19:45 直角转弯 speed=0.00 持续 76s）。
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = msg.main_vehicle.speed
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
                target = min(target, 3.0)
            elif control_margin < self.cfg.LINE_WARN_DIST:
                target = min(target, max(3.0, target * 0.6))

        vc.throttle, vc.brake = speed_control(speed, target, self.cfg)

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

        vc.steering = steering_control(
            pos, yaw, speed, msg.trajectory, self.cfg,
            lateral_offset=line_offset)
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

        return min(target, self.cfg.CONTINUOUS_MAX_SPEED_MPS)

    def _control_lane_change(self, msg: SimCarMsg) -> VehicleControl:
        """车辆变道：保留基类轨迹跟踪，叠加主动避线偏移。"""
        if not self._continuous:
            return super()._control_lane_change(msg)
        line_offset, line_speed_cap = self._driving_line_avoid(msg)
        raw_target = min(self._lane_change_target_speed(msg),
                         line_speed_cap)
        return self._control_speed_regulated(
            msg, raw_target, u_turn=False,
            line_bias_gain=0.18,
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
        a_up = 1.2            # 目标速度变化率 m/s²
        a_down = 1.5          # 减速/停车目标变化率 m/s²
        a_cmd_cap = 2.0       # 踏板命令折算的加速度上限 m/s²
        dt = self._dt if 1e-3 < self._dt < 0.5 else 1.0 / 30.0
        brake_gain = max(cfg.A_FULL_BRAKE, 1e-3)
        throttle_gain = max(cfg.A_FULL_THROTTLE, 1e-3)
        brake_cap = min(1.0, a_cmd_cap / brake_gain)
        throttle_cap = min(1.0, a_cmd_cap / throttle_gain)

        if self._straight_done:
            vc.throttle = 0.0
            vc.brake = min(1.0, a_down / brake_gain)
            self._straight_last_throttle = 0.0
            vc.steering = steering_control(
                pos, yaw, v, msg.trajectory, cfg,
                lateral_offset=line_offset)
            return vc

        if math.isfinite(along) and along <= 0.10:
            vc.throttle = 0.0
            vc.brake = brake_cap
            self._straight_last_throttle = 0.0
            if v <= 0.10:
                self._straight_done = True
            vc.steering = steering_control(
                pos, yaw, v, msg.trajectory, cfg,
                lateral_offset=line_offset)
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

        vc.steering = steering_control(
                pos, yaw, v, msg.trajectory, cfg,
                lateral_offset=line_offset)
        return vc

    # ==================== 元素5 垂直泊车：调用 single_car_controller.py ====================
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
        score = 200.0 if "泊车" in name else 100.0
        if float(note.get("max_accel", 999.0)) <= 5.0:
            score += 10.0
        if float(note.get("max_speed", 0.0)) * 3.6 > 60.0:
            score -= 10.0
        if note.get("line_touch"):
            heavy = ("泊车" in name or "变道" in name or "连续转弯" in name)
            score -= 20.0 if heavy else 10.0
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

        print("=" * 64)
        print("[连续场景1 评分自检]")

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
        full_total = sum(
            (200.0 if "泊车" in n["name"] else 100.0) + 10.0
            for n in last_by_name.values())
        print(f"  元素估算总分: {est_total:.0f} / {full_total:.0f}"
              f"（满分口径：到达检查点 + |a|≤5 + 不超速 + 不压线）")
        if est_total >= full_total:
            print("  ★ 已达到规则意义上的元素满分状态")
        else:
            print("  ⚠ 未达满分：检查上面带 ⚠ 的元素"
                  "（超时/压线/超速/|a|>5）")

        print(f"  总用时: {total:.1f}s（{total_note}；基准 180s）")
        if total < CONTINUOUS_SCENE1_BASE_TIME:
            bonus = 0.1 * (CONTINUOUS_SCENE1_BASE_TIME - total)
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
    """连续场景 1 的调参配置。"""
    cfg = Config()
    # 平直路段允许跑到 54km/h，仍留 6km/h 余量；弯道再按曲率降速
    cfg.TARGET_SPEED = 15.0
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
def main() -> int:
    api = SceneAPI()

    if (keyboard is not None
            and os.environ.get("LIANXU_HOTKEYS", "1") != "0"):
        keyboard.add_hotkey("space", api.retry_level)   # 重开当前元素
        keyboard.add_hotkey("n", api.skip_level)        # 跳过当前元素

    print("[lianxu] 等待仿真平台连接（连续场景 1）…")
    api.connect()
    static = api.get_scene_static_data()

    names = [s.name for s in static.sub_scenes]
    print(f"[lianxu] 静态子场景（{len(names)} 个）: {names}")
    if len(names) <= 1:
        print("[lianxu] 警告：当前加载的似乎不是连续场景（只有一个子场景）。"
              "控制器仍会按单场景运行，但请确认平台已选择「连续场景1」。")

    controller = ContinuousSceneController(make_config())
    controller.init_scene(static)

    try:
        for msg, _ in api.main_loop():
            vc = controller.decide(msg)
            api.set_vehicle_control(vc)
    except KeyboardInterrupt:
        print("[lianxu] 手动中断")
    except Exception:  # noqa: BLE001 - 仿真结束后仍要打印总结
        traceback.print_exc()
    finally:
        controller.report()
        controller.report_continuous()

    print("[lianxu] 连续场景 1 结束")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
