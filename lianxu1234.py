"""连续场景 2 控制器入口。

赛题（难度 Level1，基准用时 210s）由 7 个场景元素串联而成：
    1. 连续转弯       100 分 / 200s / 压线每类 -20
    2. 车辆直行       100 分 / 100s / 压线每类 -10
    3. 环岛驶入、驶出 100 分 / 200s / 压线每类 -20
    4. 车辆变道       100 分 / 200s / 压线每类 -20 / 到原车道终点不算结束
    5. 左侧车道超车   100 分 / 200s / 压线每类 -20 / 碰撞 -5v /
                      到原车道终点不算结束
    6. 车辆跟随       100 分 / 100s / 间距 < 5m 扣 20 / 压线每类 -10 /
                      碰撞 -5v（一段时间后前车驶离/消失/加速）
    7. 平行车道泊车   200 分 / 200s / 停稳保持 5s / 压线每类 -20 / 碰撞 -5v

连续场景总时间附加分：
    T_base = 210s，T_actual < T_base 时得 0.1 × (T_base - T_actual) 分。

本文件复用 single_car_controller33.py 中的 SingleCarController，不重复实现
各场景元素的控制逻辑：它每帧按 sub_scene_name 关键词把当前元素分派到
CRUISE / ROUNDABOUT / LANE_CHANGE / OVERTAKE / FOLLOW / PARALLEL_PARK
等专用分支。这里只补连续场景需要的外层逻辑：
    * 元素切换识别与规则提示（含该元素限时）；
    * 每个元素独立计时，累计整场用时并估算时间附加分；
    * 场景重开（复活点复位）时重建控制器，避免沿用上一个元素的状态；
    * 左侧车道超车元素：接近检查点时直接对准检查点并平滑减速，
      避免横向偏出检查区、以及 -16m/s² 的急刹（会导致 |a|>5 丢分）。

用法（与 controller33 相同，先启动仿真场景再运行本脚本）：
    d:\\tacecar\\.venv\\Scripts\\python.exe lianxu.py
热键：Ctrl+Alt+R = 重开当前元素；Ctrl+Alt+N = 跳关（都用组合键避免误触）。
"""

import importlib.util
import math
import os
import sys

# 允许从任意工作目录运行（脚本同目录下的 single_car_controller33 可导入）
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from single_car_controller33 import (   # noqa: E402
    VEHICLE_TYPES,
    GearMode,
    OvertakePhase,
    SceneAPI,
    SceneKind,
    SingleCarController,
    TrafficLightState,
    Vector3,
    cross_track_error,
    distance_2d,
    ego_pos,
    ego_yaw_rad,
    find_front_vehicle,
    keyboard,
    nearest_lane_match,
    norm_angle,
    polyline_project,
    project_on_trajectory,
    speed_control,
)

# 连续场景 2 的元素表：(关键词, 限时 s, 分值, 规则要点)
ELEMENTS = [
    ("连续转弯", 200.0, 100, "到达蓝色检查点；压线每类扣 20"),
    ("车辆直行", 100.0, 100, "到达蓝色检查点；压线每类扣 10"),
    ("环岛驶入、驶出", 200.0, 100, "到达蓝色检查点；压线每类扣 20"),
    ("车辆变道", 200.0, 100, "到达目标车道检查点；原车道终点不算；压线每类扣 20"),
    ("左侧车道超车", 200.0, 100, "到达检查点；原车道终点不算；压线每类扣 20；碰撞扣 5v"),
    ("车辆跟随", 100.0, 100, "与前车保持 5m；间距不足扣 20；压线每类扣 10；碰撞扣 5v"),
    ("平行车道泊车", 200.0, 200, "停稳保持 5s；压线每类扣 20；碰撞扣 5v"),
]

BASE_TIME = 210.0          # 连续场景 2 基准用时 s
TELEPORT_DIST = 25.0       # 单帧位移超过该值视为重开/复位 m
OVERTAKE_FINISH_DIST = 22.0  # 距检查点该距离内改为直接对准检查点 m
PARK_STUCK_TIME = 2.5      # 泊车接近段持续给油不动多久判定卡滞 s
PARK_REVERSE_TIME = 2.0    # 卡滞脱困的倒车时长 s
PARK_BYPASS_TIME = 4.5     # 脱困后向左绕行的时长 s
PARK_BYPASS_AHEAD = 12.0   # 绕行目标点沿车道向前的距离 m
F6_FOLLOW_TIME = 4.5       # 车辆跟随元素先跟车多久再变道超车 s
F6_OVERTAKE_MAX = 12.0     # 车辆跟随元素的超车最长持续时间 s
F6_LANE_LOOKAHEAD = 45.0   # 变道区域前方净空检查距离 m
F6_LANE_BEHIND = 15.0      # 变道区域后方净空检查距离 m
F6_TRIGGER_GAP = 18.0      # 与前车中心距小于该值就提前发起变道 m

# ---- 连续场景 4 元素 6：弯道超车（自研状态机）----
OT15_CRUISE_SPEED = 13.0   # 超车后的巡航目标速度 m/s
OT15_SHIFT_SPEED = 10.0    # 变道过程中的限速 m/s
OT15_SHIFT_DIST = 22.0     # 一次变道的纵向过渡距离 m
OT15_PASS_CLEAR = 10.0     # 超过前车中心该距离后回原车道 m
OT15_TRIGGER_GAP = 45.0    # 与前车沿路距离小于该值开始判断超车 m
OT15_FOLLOW_TIME = 1.0     # 至少先跟车该时间再发起变道 s
OT15_LEFT_AHEAD = 45.0     # 左车道前向净空检查距离 m
OT15_LEFT_BEHIND = 18.0    # 左车道后向净空检查距离 m
OT15_LEFT_LAT_MIN = 1.0    # 判定车辆位于自车左车道的最小横向距离 m
OT15_LEFT_LAT_MAX = 5.6    # 判定车辆位于自车左车道的最大横向距离 m
OT15_GIVE_UP_TIME = 30.0   # 一直找不到左车道时放弃变道、沿本车道行驶 s


def match_element(name: str):
    """按元素关键词匹配连续场景 2 的元素表，返回 (序号, 关键词, 限时, 分值)。"""
    for idx, (key, limit, score, _note) in enumerate(ELEMENTS):
        if key in name:
            return idx, key, limit, score
    return None


class Lianxu2Controller(SingleCarController):
    """在 controller33 的单元素控制器之上补连续场景 2 的外层调度。"""

    def __init__(self):
        super().__init__()
        self._lx_element_name = ""
        self._lx_total_time = 0.0    # 已结束元素的用时累计 s
        self._lx_last_used = 0.0     # 上一帧的元素计时（换元素时累加它）
        self._lx_last_time = None    # 上一帧 used_time（帧间隔）
        self._lx_park_stuck = 0.0    # 泊车接近段卡滞累计时间 s
        self._lx_park_escape = None  # None / "REV" / "BYPASS"
        self._lx_park_escape_t = 0.0
        self._lx_bypass_target = None  # 绕行固定目标点（世界坐标）
        self._lx_geo_locked = False  # 车位几何是否已锁定（防止中途漂移）
        self._lx_f6_phase = None     # 车辆跟随元素：FOLLOW / OVERTAKE / DONE
        self._lx_f6_t0 = 0.0
        self._lx_f6_vref = None      # (时刻, 前车速度) 用于检测前车减速
        self._lx_force_overtake = False  # 强制走 controller33 的 OVERTAKE 分支
        self._lx_dbg_last = -1.0

    # ---------- 元素识别与计时 ----------
    def _refresh_scene_kind(self, msg):
        name = msg.scene_status.sub_scene_name or ""
        used = msg.scene_status.used_time
        info = match_element(name)
        changed = info is not None and name != self._lx_element_name
        if changed:
            # 平台对每个元素独立计时：换元素那一帧的 used_time 已经重置为新
            # 元素的 0.x 秒，必须累加上一帧记下的旧元素用时。
            if self._lx_element_name:
                self._lx_total_time += self._lx_last_used
            idx, key, limit, score = info
            prev_name = self._lx_element_name
            self._lx_element_name = name
            # 主动按元素名刷新一次：parent 只在非 DRIVE 时覆盖，连续转弯/
            # 车辆直行这类 DRIVE 元素需要显式落回巡航分支。
            self.scene_kind = self.classify_scene(name)
            # 元素切换：重置本元素内的自定义子状态
            self._lx_force_overtake = False
            self._lx_park_escape = None
            self._lx_park_stuck = 0.0
            self._lx_geo_locked = False
            if "平行车道泊车" in name:
                # 只有从别的元素进入泊车元素时才重新计算车位/准备点。
                # 平台可能在泊车元素内部重启（车还停在车位里），此时若按
                # 当前位姿重算，横向距离会变成 20m 以上、S 形路径必然失败。
                if "平行车道泊车" not in (prev_name or ""):
                    self._park_lane_phase = None
                    self._park_target = None
                else:
                    self._lx_geo_locked = True
            if "车辆跟随" in name:
                self._lx_f6_phase = "FOLLOW"
                self._lx_f6_t0 = used
                self._lx_f6_vref = None
            else:
                self._lx_f6_phase = None
            print(f"[连续场景2] 进入元素 {idx + 1}/{len(ELEMENTS)}：{key} "
                  f"(满分 {score}，限时 {limit:.0f}s)")
        elif (self._lx_element_name and self._lx_last_used > 0.5
              and used < self._lx_last_used - 0.5):
            # 同一元素内重开：计时清零，平台已把车复位到复活点。
            # 清掉本元素的自定义子状态，避免沿用上一次失败尝试的相位。
            self._lx_force_overtake = False
            self._lx_park_escape = None
            self._lx_park_stuck = 0.0
            self._lx_geo_locked = False
            if "平行车道泊车" in (self._lx_element_name or ""):
                self._park_lane_phase = None
                self._park_target = None
            if "车辆跟随" in (self._lx_element_name or ""):
                self._reset_overtake5()
                self._lx_f6_phase = "FOLLOW"
                self._lx_f6_t0 = used
                self._lx_f6_vref = None
                print("[lx-follow] 元素重开，重新开始跟车")
        super()._refresh_scene_kind(msg)
        # 车辆跟随元素：超车阶段强制走 controller33 的 OVERTAKE 分支，
        # 否则 parent 会按元素名把 scene_kind 覆盖回 FOLLOW。
        if self._lx_force_overtake:
            self.scene_kind = SceneKind.OVERTAKE

    # ---------- 决策 ----------
    def decide(self, msg):
        vc = super().decide(msg)
        self._lx_last_used = msg.scene_status.used_time
        # 控制量兜底：NaN/None 会让平台直接丢弃整个控制指令，车辆原地不动
        for name in ("throttle", "brake", "steering"):
            value = getattr(vc, name, 0.0)
            if value is None or not math.isfinite(value):
                setattr(vc, name, 0.0)
        vc.throttle = max(0.0, min(1.0, vc.throttle))
        vc.brake = max(0.0, min(1.0, vc.brake))
        vc.steering = max(-1.0, min(1.0, vc.steering))
        if "左侧车道超车" in (self._lx_element_name or ""):
            self._fix_overtake_finish(msg, vc)
            self._dbg_overtake(msg)
        elif "平行车道泊车" in (self._lx_element_name or ""):
            self._limit_park_approach_speed(msg, vc)
            self._fix_park_approach(msg, vc)
            self._fix_park_reverse(msg, vc)
            self._dbg_park(msg, vc)
        elif "车辆跟随" in (self._lx_element_name or ""):
            self._control_follow_element(msg, vc)
        return vc

    # ---------- 车辆跟随元素：先跟车，再变道超车、回原车道 ----------
    def _control_follow_element(self, msg, vc):
        """车辆跟随元素的两段式策略。

        1) FOLLOW：按安全间距跟车（规则要求 ≥5m，目标约 7m）；
        2) 前车刹车之前发起变道判断：跟够 F6_FOLLOW_TIME，或检测到前车
           明显减速时，检查左侧变道区域是否有车/障碍：
             - 有障碍 → 禁止变道，继续跟车，下个周期再判断；
             - 无障碍 → 复用 controller33 的 2.14 超车状态机
               （SHIFT_LEFT → OVERTAKE → SHIFT_RIGHT）完成超车并回原车道；
        3) 超车回到原车道后交回巡航，前车右转离开时自车直行，驶向元素终点。
        """
        now = msg.scene_status.used_time
        if self._lx_f6_phase is None:
            self._lx_f6_phase = "FOLLOW"
            self._lx_f6_t0 = now
            self._lx_f6_vref = None

        if self._lx_f6_phase == "FOLLOW":
            self._fix_follow(msg, vc)
            front = find_front_vehicle(msg, ego_pos(msg),
                                       ego_yaw_rad(msg), self.cfg)
            if front is None:
                self._lx_f6_vref = None
                return
            v_front = math.hypot(front.vel_x, front.vel_y)
            elapsed = now - self._lx_f6_t0
            # 前车明显减速（刹车趋势）：记录 1s 参考速度做比较
            decelerating = False
            if self._lx_f6_vref is not None:
                ref_t, ref_v = self._lx_f6_vref
                if now - ref_t >= 1.0:
                    decelerating = (ref_v - v_front) > 1.2
                    self._lx_f6_vref = (now, v_front)
            else:
                self._lx_f6_vref = (now, v_front)
            # 触发判断：跟够时间、前车开始刹车、前车已很慢，或已经追近到
            # 需要提前变道的距离（变道过程要 30m 左右，留足余量）
            gap = math.hypot(front.pos_x - ego_pos(msg).x,
                             front.pos_y - ego_pos(msg).y)
            trigger = (
                elapsed >= F6_FOLLOW_TIME
                or (decelerating and elapsed >= 2.0)
                or (v_front < 4.0 and elapsed >= 2.0)
                or (gap <= F6_TRIGGER_GAP and elapsed >= 2.0)
            )
            if not trigger:
                return
            if not self._left_lane_clear_f6(msg):
                self._lx_dbg_f6_blocked(msg, now)
                return  # 变道区域有障碍：禁止变道，维持跟车
            print("[lx-follow] 变道区域无车，开始向左变道超车")
            self._reset_overtake5()      # 重置 2.14 超车状态机
            self._lx_force_overtake = True
            self._lx_f6_phase = "OVERTAKE"
            self._lx_f6_t0 = now
            self.scene_kind = SceneKind.OVERTAKE
            return

        if self._lx_f6_phase == "OVERTAKE":
            # 控制交给 controller33 的 OVERTAKE 分支；这里只判断结束条件
            phase = getattr(self, "_ot_phase", None)
            done = phase in (OvertakePhase.FINISH, OvertakePhase.STOPPED)
            if done or now - self._lx_f6_t0 > F6_OVERTAKE_MAX:
                print("[lx-follow] 超车完成，已回原车道，继续驶向元素终点")
                self._lx_force_overtake = False
                self._lx_f6_phase = "DONE"
            return
        # DONE：交回 parent 的跟随/巡航逻辑，驶向元素终点

    def _left_lane_clear_f6(self, msg) -> bool:
        """左侧相邻车道在变道窗口内是否无车（禁止带障碍变道）。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        match = nearest_lane_match(pos, yaw, self._lanes)
        if match is None:
            return False
        lane = self._lane_by_id.get(match[6])
        if lane is None:
            return False
        left_id = getattr(lane, "left_lane_id", None)
        if not left_id:
            return False
        left = self._lane_by_id.get(left_id)
        if left is None:
            return False
        pts = [(p.x, p.y) for p in left.path_points]
        if len(pts) < 2:
            return False
        ego = polyline_project((pos.x, pos.y), pts)
        if ego is None:
            return False
        ex, ey, dx, dy = ego[0], ego[1], ego[5], ego[6]
        tol = max(1.5, left.width * 0.6)
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            p = polyline_project((ob.pos_x, ob.pos_y), pts)
            if p is None or p[4] > tol:
                continue
            along = (ob.pos_x - ex) * dx + (ob.pos_y - ey) * dy
            if -F6_LANE_BEHIND <= along <= F6_LANE_LOOKAHEAD:
                return False
        return True

    def _lx_dbg_f6_blocked(self, msg, now):
        if now - self._lx_dbg_last < 1.0:
            return
        self._lx_dbg_last = now
        print(f"[lx-follow] t={now:.1f}s 变道区域有障碍，维持跟车")

    # ---------- 平行泊车：卡滞脱困 ----------
    def _limit_park_approach_speed(self, msg, vc):
        """泊车元素接近段限速兜底。

        实测进入泊车元素后，父类泊车几何还没锁定时仍按巡航跑，日志里
        以 11.5m/s 直接冲过停车排；一旦横向有偏差就是侧碰（5×v 重扣）。
        这里在泊车元素内统一限速，距车位越近上限越低，给识别/刹停留时间。
        """
        phase = getattr(self, "_park_lane_phase", None)
        if phase in ("REVERSE", "SHIFT", "HOLD"):
            return
        speed = abs(msg.main_vehicle.speed)
        target = getattr(self, "_park_target", None)
        staging = getattr(self, "_park_staging", None)
        ref = target if target is not None else staging
        d = distance_2d(ego_pos(msg), ref) if ref is not None else None
        cap = 2.5 if (d is not None and d < 12.0) else 4.5
        if speed > cap + 0.3:
            vc.throttle = 0.0
            # 刹车指令实测约 24(m/s²)/单位：0.62 会产生 -14.8m/s² 急刹并
            # 丢掉 |a|≤5 加分，这里只给 3~4m/s² 的舒适减速度（0.10~0.18）。
            vc.brake = max(vc.brake,
                           min(0.18, 0.10 + 0.01 * (speed - cap)))

    def _fix_park_approach(self, msg, vc):
        """接近段卡滞时先倒车脱困、再向左绕行。

        连续场景里元素切换会把车放到元素起点，实测该点可能正好被上一
        元素留下的车辆/障碍顶住：控制器给出 0.5 油门，车速仍长时间为 0。
        这里检测「持续给油但不动」，先短距离倒车拉开，再向左借道绕过，
        之后交回 controller33 的正常接近/倒车泊车流程。
        """
        if getattr(self, "_park_lane_phase", None) != "APPROACH":
            self._lx_park_stuck = 0.0
            self._lx_park_escape = None
            self._lx_park_escape_t = 0.0
            return
        now = msg.scene_status.used_time
        dt = 0.0 if self._lx_last_time is None else max(
            0.0, min(0.5, now - self._lx_last_time))
        self._lx_last_time = now
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)

        if self._lx_park_escape is not None:
            self._lx_park_escape_t += dt
            if self._lx_park_escape == "REV":
                vc.gear = GearMode.REVERSE
                vc.throttle = 0.22   # 倒车评分要求 <10km/h，脱困也不能超
                vc.brake = 0.0
                vc.steering = 0.0
                if self._lx_park_escape_t >= PARK_REVERSE_TIME:
                    # 绕行目标点必须在开始时一次性确定（世界坐标）。如果
                    # 每帧都按当前车头方向重新取点，车会一直朝"左前方 17°"
                    # 打方向，越转越多，实测会原地掉头 180°。
                    left_x, left_y = -math.sin(yaw), math.cos(yaw)
                    self._lx_bypass_target = (
                        pos.x + math.cos(yaw) * PARK_BYPASS_AHEAD + left_x * 3.0,
                        pos.y + math.sin(yaw) * PARK_BYPASS_AHEAD + left_y * 3.0,
                    )
                    print("[lx-pk] 倒车脱困完成，向左绕行")
                    self._lx_park_escape = "BYPASS"
                    self._lx_park_escape_t = 0.0
                return
            # BYPASS：朝固定的世界目标点缓慢左移，绕过前方障碍
            target = self._lx_bypass_target
            if target is not None:
                theta = math.atan2(target[1] - pos.y, target[0] - pos.x)
                err = norm_angle(theta - yaw)
                vc.steering = max(-1.0, min(1.0,
                                            math.degrees(-err) / 45.0 * 2.0))
            else:
                vc.steering = 0.0
            vc.gear = GearMode.DRIVE
            vc.throttle = 0.30
            vc.brake = 0.0
            if self._lx_park_escape_t >= PARK_BYPASS_TIME:
                self._lx_park_escape = None
                self._lx_park_escape_t = 0.0
                self._lx_park_stuck = 0.0
                self._lx_bypass_target = None
            return

        if vc.throttle > 0.2 and abs(msg.main_vehicle.speed) < 0.05:
            self._lx_park_stuck += dt
        else:
            self._lx_park_stuck = 0.0
        if self._lx_park_stuck >= PARK_STUCK_TIME:
            print("[lx-pk] 接近段卡滞（给油不动），开始倒车脱困")
            self._lx_park_escape = "REV"
            self._lx_park_escape_t = 0.0
            self._lx_park_stuck = 0.0
            return

        # 接近段远端直接对准准备点：parent 在距目标 >8m 时用「当前车道
        # 中心线前瞻」，绕行后车在左车道时会一直沿左车道直行不并线。
        staging = getattr(self, "_park_staging", None)
        if staging is not None:
            d = distance_2d(pos, staging)
            if d > 8.0 and abs(msg.main_vehicle.speed) > 0.2:
                # 脱困 + 低速行驶耗时较长，避免触发 parent 的 30s 接近超时
                self._park_lane_start = now
                ux = (staging.x - pos.x) / d
                uy = (staging.y - pos.y) / d
                tx, ty = pos.x + ux * 10.0, pos.y + uy * 10.0
                theta = math.atan2(ty - pos.y, tx - pos.x)
                err = norm_angle(theta - yaw)
                vc.steering = max(-1.0, min(1.0, math.degrees(-err) / 45.0 * 2.0))

    # ---------- 平行车道泊车：倒车转向/油门限幅 ----------
    def _fix_park_reverse(self, msg, vc):
        """倒车阶段：远端跟 S 形路径，末段直接按航向闭环对位。

        实测 S 形路径跟踪到最后会差 29° 航向（转向执行比标称弱，第二段
        圆弧回正量不够），停在距中心 0.5m 处但不平行。因此后轴距目标后轴
        1.2m 以内时改用「按航向误差闭环倒车」，把车头拉平到与邻车一致。
        """
        if getattr(self, "_park_lane_phase", None) != "REVERSE":
            return
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        target = self._park_target
        final = self._park_final_yaw
        if target is None or final is None:
            return
        off = self.cfg.PARK_REAR_AXLE_OFFSET
        rear = (pos.x - math.cos(yaw) * off, pos.y - math.sin(yaw) * off)
        goal_rear = (target.x - math.cos(final) * off,
                     target.y - math.sin(final) * off)
        d_rear = math.hypot(rear[0] - goal_rear[0], rear[1] - goal_rear[1])
        herr = norm_angle(final - yaw)

        # 碰撞保护：平台按 5×v 扣碰撞分。父类在 0.03m 才刹停；这里不再
        # 提前锁死（实测 0.12m 刹停会让车卡在距车位 2.3m 处、泊车失败），
        # 改为按间隙分级蠕行：即使贴近邻车，接触速度也仅 0.1~0.2m/s。
        clear = self._park_vertical_pose_clearance(msg, pos, yaw)
        if clear < 0.60:
            creep = 0.16 if clear < 0.35 else 0.24
            if speed > creep + 0.04:
                vc.throttle = 0.0
                vc.brake = max(vc.brake, 0.25)
            vc.throttle = min(vc.throttle, 0.10 if clear < 0.35 else 0.15)

        # ---- 末段：直接按航向闭环对位（可前进/倒车修正） ----
        if d_rear <= 2.2:
            hx, hy = math.cos(final), math.sin(final)
            along = ((rear[0] - goal_rear[0]) * hx
                     + (rear[1] - goal_rear[1]) * hy)
            d = distance_2d(pos, target)
            if (d <= 0.35 and abs(herr) <= math.radians(5.0)
                    and speed <= 0.10):
                self._park_lane_phase = "HOLD"
                self._park_enter_hold(msg)
                hvc = self._park_hold(msg)
                vc.throttle, vc.brake = hvc.throttle, hvc.brake
                vc.steering, vc.gear = hvc.steering, hvc.gear
                print(f"[lx-pk] 泊车到位：距中心 {d:.2f}m，"
                      f"航向误差 {math.degrees(abs(herr)):.1f}°，保持 5s")
                return
            # 实测倒车时正向转向使 yaw 增大，前进同理，故 steering ∝ herr
            vc.steering = max(-0.90, min(0.90, 2.2 * herr))
            vc.brake = 0.0
            # 车身还在移动时先刹停，不允许带着 1~2m/s 倒车速度直接换前进挡：
            # 实测换向瞬间会产生 +12m/s² 冲击并顶到前车（碰撞 5×v）。
            if speed > 0.12:
                vc.throttle = 0.0
                vc.brake = 0.30
                vc.gear = (GearMode.DRIVE
                           if msg.main_vehicle.speed > 0 else GearMode.REVERSE)
                return
            # 纵向误差 → 方向：±0.30m 死区，避免在车位里反复换挡。
            # 实测 d_slot≈0 时 along 在 0 附近抖动，0.05/0.10 阈值会让
            # REVERSE/DRIVE 每帧翻转，车在车位里前后冲撞邻车。
            if along > 0.30:
                vc.gear = GearMode.REVERSE
            elif along < -0.30:
                vc.gear = GearMode.DRIVE
            else:
                vc.gear = GearMode.REVERSE if herr < 0 else GearMode.DRIVE
            need_move = abs(along) > 0.12 or abs(herr) > math.radians(2.0)
            if not need_move:
                vc.throttle = 0.0
                vc.brake = 0.30
                return
            # 末段只用极小油门：平台 0.18 油门就能窜到 1m/s，speed_control
            # 的 +0.2 前馈会让小误差修正变成冲车，进而碰邻车（5×v）。
            if clear < 0.60 or abs(along) <= 0.30:
                vc.throttle = 0.06
            else:
                vc.throttle = 0.10
            vc.brake = 0.0
            if clear < 0.35 and vc.gear == GearMode.DRIVE and along < -0.30:
                vc.throttle = 0.0
                vc.brake = 0.30
            return

        vc.steering = max(-1.0, min(1.0, vc.steering))
        # 倒车速度兜底：实测油门 0.18 就能让车窜到 1~2m/s，带速过大时
        # 末段来不及摆正、只能靠前进修正，容易顶碰邻车。超过 0.55m/s
        # 主动制动，把 S 形倒车控制在原有 0.28m/s 目标附近。
        if speed > 0.55:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, 0.30)
            return
        vc.throttle = min(vc.throttle, 0.13)
        # 保留 parent 的紧急制动（brake=1.0 表示车身间隙过小），只限制
        # 常规减速幅值，避免把安全刹停削弱成 0.35 导致贴车后一直蠕动。
        if vc.brake < 0.9:
            vc.brake = min(vc.brake, 0.35)

    # ---------- 平行车道泊车：锁定车位几何，防止中途重算漂移 ----------
    def _park_lane_geometry(self, msg) -> bool:
        """首次计算后锁定车位/准备点。

        实测平台会在元素内重启（同一元素计时清零），parent 的 _reset_park
        会把 _park_lane_phase 清空，导致 _park_lane_geometry 在车辆已经开
        出去很远时被重新调用。此时车道折线投影可能落到端点，准备点会算
        到车位前方十几米处，S 形路径必然无解、直接进 HOLD。
        这里在元素内锁定第一次算出的几何，只有元素切换/重开才重新计算。
        """
        if (self._lx_geo_locked and self._park_staging is not None
                and self._park_target is not None):
            if self._park_lane_phase is None:
                self._park_lane_phase = "APPROACH"
            return True
        if not super()._park_lane_geometry(msg):
            return False
        # 末段软着陆+航向修正耗时较长，放宽 parent 的 45s 倒车超时
        self.cfg.PARK_LANE_TIMEOUT = 70.0
        # 把准备点再向车位一侧压 0.9m（横向 4.36→3.46m）。再往车位一侧
        # 压会让接近段变成斜线，右后角先蹭上前方邻车（实测卡在准备点前）。
        shift = min(0.90, max(0.0, self._park_lateral - 3.40))
        if shift > 0.05:
            e = self._park_entry
            st = self._park_staging
            self._park_staging = Vector3(st.x - e[0] * shift,
                                         st.y - e[1] * shift, 0.0)
            self._park_lateral -= shift
        self._lx_geo_locked = True
        s = self._park_staging
        t = self._park_target
        print(f"[lx-pk] 车位几何锁定: 车位=({t.x:.1f},{t.y:.1f}) "
              f"准备点=({s.x:.1f},{s.y:.1f}) 横向={self._park_lateral:.2f}m")
        return True

    # ---------- 车辆跟随：保持 5m 间隔，不追尾 ----------
    def _fix_follow(self, msg, vc):
        """接管车辆跟随的纵向控制。

        规则要求「与前车保持 5m 间隔（中心点），小于 5m 扣 20 分」。
        controller33 原有的跟车逻辑在接近时会来回切换油门/刹车（日志里
        车速 9.9→5.0→9.2 振荡），并且刹得偏晚，容易追尾。这里改成：
            * 目标间距随车速增加（5m 规则 + 安全余量）；
            * 目标车速 = 前车速度 + 间距误差反馈；
            * 刹车命令限幅约 0.65，避免超过 5m/s² 丢掉加速度加分；
            * 间距低于 5m 立即全力制动兜底。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        front = find_front_vehicle(msg, pos, yaw, self.cfg)
        if front is None:
            return  # 前车驶离/消失：交回默认巡航/跟车逻辑
        gap = math.hypot(front.pos_x - pos.x, front.pos_y - pos.y)
        v_front = math.hypot(front.vel_x, front.vel_y)
        # 规则最小 5m（中心距），跟车目标放到 10m 以上，留足减速距离
        desired = max(10.0, 5.0 + 0.50 * speed)
        # 前车减速 → 目标车速跟着降；不主动高于前车速度
        target = v_front - 0.3 + 0.35 * (gap - desired)
        target = min(target, v_front)
        if gap < 8.0:
            target = min(target, v_front * 0.8)
        # 按 2m/s² 的舒适减速度预留刹停距离
        safe = v_front + math.sqrt(
            max(0.0, 2.0 * 2.0 * max(0.0, gap - 6.0)))
        target = max(0.0, min(target, safe, self.cfg.TARGET_SPEED))
        # 用油门/刹车幅值限幅代替 speed_control，保证 |a|≤5：
        # 实测刹车命令对减速度非常敏感，急刹会直接丢掉加速度加分。
        if gap < 4.5:
            vc.throttle, vc.brake = 0.0, 0.55
        elif target >= speed:
            vc.throttle = min(0.28, 0.10 + 0.12 * (target - speed))
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = min(0.30, 0.04 + 0.14 * (speed - target))
        self._lx_dbg_follow(msg, gap, v_front, target, vc)

    def _lx_dbg_follow(self, msg, gap, v_front, target, vc):
        now = msg.scene_status.used_time
        if now - self._lx_dbg_last < 1.0:
            return
        self._lx_dbg_last = now
        print(f"[lx-follow] t={now:.1f}s v={msg.main_vehicle.speed:.2f} "
              f"v前={v_front:.2f} gap={gap:.1f}m target={target:.2f} "
              f"thr={vc.throttle:.2f} brk={vc.brake:.2f}")

    def _dbg_park(self, msg, vc):
        """平行泊车元素诊断（1Hz）：实际发出的控制量、准备点距离。"""
        now = msg.scene_status.used_time
        if now - self._lx_dbg_last < 1.0:
            return
        self._lx_dbg_last = now
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        staging = getattr(self, "_park_staging", None)
        target = getattr(self, "_park_target", None)
        d_stage = distance_2d(pos, staging) if staging is not None else -1.0
        d_slot = distance_2d(pos, target) if target is not None else -1.0
        print(f"[lx-pk] t={now:.1f}s pos=({pos.x:.1f},{pos.y:.1f}) "
              f"yaw={math.degrees(yaw):.0f}° v={msg.main_vehicle.speed:.2f} "
              f"thr={vc.throttle:.2f} brk={vc.brake:.2f} str={vc.steering:+.2f} "
              f"gear={vc.gear} phase={getattr(self, '_park_lane_phase', None)} "
              f"d_stage={d_stage:.1f}m d_slot={d_slot:.1f}m")
        # 打印近处障碍物，确认接近段被什么挡住
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        near = []
        for ob in msg.obstacles:
            dx = ob.pos_x - pos.x
            dy = ob.pos_y - pos.y
            fwd = dx * cos_y + dy * sin_y
            lat = -dx * sin_y + dy * cos_y
            if -4.0 < fwd < 20.0 and abs(lat) < 6.0:
                near.append(f"{ob.type.name}(fwd={fwd:.1f},lat={lat:+.1f},"
                            f"v={math.hypot(ob.vel_x, ob.vel_y):.1f})")
        if near:
            print("[lx-pk]   附近障碍: " + "; ".join(near[:5]))

    def _fix_overtake_finish(self, msg, vc):
        """接近检查点时直接对准检查点并平滑减速。

        controller33 的 2.14 超车逻辑在终点附近会急刹（实测 -16m/s²，
        违反 |a|≤5 丢 10 分），并且仍带横向偏移时容易从检查点旁边驶过
        （end_d 先减小后变大）。这里在最后一段接管转向/车速：
          * 转向直接对着检查点，保证横向落进检查区；
          * 目标速度按 v=sqrt(2·a·d) 收敛，减速度约 2m/s²。
        """
        ep = msg.scene_status.end_point
        if ep is None:
            return
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        d = distance_2d(pos, ep)
        if d > OVERTAKE_FINISH_DIST:
            return
        theta = math.atan2(ep.y - pos.y, ep.x - pos.x)
        err = norm_angle(theta - yaw)
        vc.steering = max(-1.0, min(1.0, math.degrees(-err) / 45.0 * 2.0))
        # 保留 1.5m/s 的通过速度，靠"通过检查点"结束该元素
        target = min(8.0, math.sqrt(2.0 * 2.0 * max(0.0, d - 0.8)) + 1.5)
        vc.throttle, vc.brake = speed_control(
            msg.main_vehicle.speed, target, self.cfg)

    def _dbg_overtake(self, msg):
        """超车元素诊断（1Hz）：检查点距离、前车相对位置、当前相位。"""
        now = msg.scene_status.used_time
        if now - self._lx_dbg_last < 1.0:
            return
        self._lx_dbg_last = now
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ep = msg.scene_status.end_point
        d_end = distance_2d(pos, ep) if ep is not None else -1.0
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        best, best_fwd = None, float("inf")
        for ob in msg.obstacles:
            dx = ob.pos_x - pos.x
            dy = ob.pos_y - pos.y
            fwd = dx * cos_y + dy * sin_y
            lat = -dx * sin_y + dy * cos_y
            if fwd > 0.0 and abs(lat) < 5.0 and fwd < best_fwd:
                best, best_fwd = (fwd, lat, math.hypot(ob.vel_x, ob.vel_y)), fwd
        fdesc = ("无" if best is None else
                 f"fwd={best[0]:.1f}m lat={best[1]:+.1f}m v={best[2]:.1f}m/s")
        print(f"[lx-ot] t={now:.1f}s d_end={d_end:.1f}m "
              f"pos=({pos.x:.1f},{pos.y:.1f}) 前车={fdesc} "
              f"phase={getattr(self, '_ot_phase', None)}")


# ==================== 连续场景 4（Level2，12 个元素） ====================
# 元素表：(关键词, 限时 s, 分值, 规则要点)
ELEMENTS4 = [
    ("车辆直行", 100.0, 100, "到达蓝色检查点；压线每类扣 10"),
    ("连续转弯", 200.0, 100, "到达蓝色检查点；压线每类扣 20"),
    ("环岛驶入、驶出", 200.0, 100, "到达蓝色检查点；压线每类扣 20"),
    ("车辆跟随", 100.0, 100, "与前车保持 5m；间距不足扣 20；压线每类扣 10；碰撞扣 5v"),
    ("十字路口", 200.0, 200, "到达蓝色检查点（两条道均可）；压线每类扣 20；碰撞扣 5v；违反信号扣 5v"),
    ("超车", 200.0, 200, "到达指定道路检查点；压线每类扣 20；碰撞扣 5v"),
    ("匝道", 200.0, 100, "驶出匝道到达检查点；压线每类扣 20"),
    ("紧急停止", 100.0, 100, "停在前车后 5m 并保持 5s；位置误差按 10×max(e-0.2,0) 扣分；压线扣 10；碰撞扣 5v"),
    ("辅路", 200.0, 100, "驶入、驶出辅路到达检查点；压线每类扣 20"),
    ("车辆交集", 200.0, 100, "到达同一车道终点；压线每类扣 20"),
    ("车辆切出", 200.0, 100, "到达同一车道终点；压线每类扣 20"),
    ("平行车道泊车", 200.0, 200, "停稳保持 5s；压线每类扣 20；碰撞扣 5v"),
]

# 连续场景 4 基准用时（规则附录给出的总时间附加分基准，可按实际赛规调整）
BASE_TIME4 = 480.0          # 连续场景4 基准用时（规则 5：480s）
E8_TARGET_GAP = 5.00       # 紧急停止元素：平台按“中心点间距 5m”判 e。
                           # 实测停到 5.04m 仍判 e≈0.33（障碍物位置与平台
                           # 参考点差约 0.3m），目标加 0.2m 落在容差内。
E8_HOLD_TIME = 5.0         # 停车保持时间 s


def match_element4(name: str):
    """按关键词匹配连续场景 4 的元素表。"""
    for idx, (key, limit, score, _note) in enumerate(ELEMENTS4):
        if key in name:
            return idx, key, limit, score
    # 赛题文档第 10 个元素写作「车辆交集」，实际场景名为「车辆变道」，
    # 两者都归到同一槽位，避免元素切换识别漏掉导致计时/日志错位。
    if "车辆变道" in name:
        return 9, "车辆变道", 200.0, 100
    return None


class Lianxu4Controller(Lianxu2Controller):
    """连续场景 4：复用 controller33 的分支控制，只补元素级差异。

    与场景 2 的差异：
      * 元素表换成 12 个元素；
      * 车辆跟随（元素 4）只保持 5m 间距，不主动变道超车；
      * 车辆紧急停止（元素 8）停在距前车 5m 处并保持 5s；
      * 平行车道泊车沿用场景 2 已验证的泊车修正。
    """

    def __init__(self):
        super().__init__()
        self._lx_e8_hold_start = None   # 紧急停止：已到达 5m 的时刻
        self._lx_e8_dbg = -1.0
        self._lx_e8_target = None       # 紧急停止：上一帧目标车速（限变化率）
        self._lx_e8_prev_ts = None
        self._lx_e8_confirm_t = None    # 停稳确认计时（需持续 0.3s）
        # 元素 5 十字路口：红灯锁存时间（防止灯色/灯组跳变误判闯线）
        self._lx_x_red_latch_t = None
        # 锁存时刻的停止线位置（世界坐标），灯组跳变后仍按它刹车
        self._lx_x_latch_pt = None
        # 上一次选中的信号灯：接近停止线时做迟滞，避免切到横向道路的灯
        self._lx4_signal_prev = None
        # 是否已越过路口停止线：越线后忽略路口内其它方向的灯
        self._lx4_cross_committed = False
        self._lx4_cross_prev_d = None
        # 元素 6 弯道超车：本文件内的独立状态机
        self._ot15_phase = None         # None/FOLLOW/SHIFT_LEFT/PASS/SHIFT_RIGHT/CRUISE
        self._ot15_travel = 0.0         # 当前相位内累计行驶距离 m
        self._ot15_t0 = 0.0             # 进入 FOLLOW 的时刻
        self._ot15_shift_dist = OT15_SHIFT_DIST
        self._ot15_lane_shift = 0.0     # 目标左移量 m（左正）
        self._ot15_front_id = None      # 被超越前车的障碍物 id
        self._ot15_gave_up = False      # 找不到左车道后不再尝试超车
        self._ot15_prev_ts = None
        self._ot15_dbg = -1.0

    # ---------- 元素识别与计时（场景 4 元素表） ----------
    def _refresh_scene_kind(self, msg):
        name = msg.scene_status.sub_scene_name or ""
        used = msg.scene_status.used_time
        info = match_element4(name)
        changed = info is not None and name != self._lx_element_name
        if changed:
            if self._lx_element_name:
                self._lx_total_time += self._lx_last_used
            idx, key, limit, score = info
            prev_name = self._lx_element_name
            self._lx_element_name = name
            self.scene_kind = self.classify_scene(name)
            self._lx_force_overtake = False
            self._lx_park_escape = None
            self._lx_park_stuck = 0.0
            self._lx_geo_locked = False
            self._lx_e8_hold_start = None
            self._lx_e8_target = None
            self._lx_e8_prev_ts = None
            self._lx_e8_confirm_t = None
            self._lx_x_red_latch_t = None
            self._lx_x_latch_pt = None
            self._lx4_signal_prev = None
            self._lx4_cross_committed = False
            self._lx4_cross_prev_d = None
            self._ot15_phase = None
            self._ot15_travel = 0.0
            self._ot15_front_id = None
            self._ot15_gave_up = False
            if "超车" in name:
                # 元素 6 用本文件的弯道超车状态机：先跟车观察，左后方安全后
                # 打灯变道超越，超过前车再回原车道，最后沿本车道驶向检查点。
                self._ot15_phase = "FOLLOW"
                self._ot15_t0 = used
            if "平行车道泊车" in name:
                if "平行车道泊车" not in (prev_name or ""):
                    self._park_lane_phase = None
                    self._park_target = None
                else:
                    self._lx_geo_locked = True
            print(f"[连续场景4] 进入元素 {idx + 1}/{len(ELEMENTS4)}：{key} "
                  f"(满分 {score}，限时 {limit:.0f}s)")
        elif (self._lx_element_name and self._lx_last_used > 0.5
              and used < self._lx_last_used - 0.5):
            # 同一元素内重开（计时清零）
            self._lx_force_overtake = False
            self._lx_park_escape = None
            self._lx_park_stuck = 0.0
            self._lx_geo_locked = False
            self._lx_e8_hold_start = None
            self._lx_e8_target = None
            self._lx_e8_prev_ts = None
            self._lx_e8_confirm_t = None
            self._lx_x_red_latch_t = None
            self._lx_x_latch_pt = None
            self._lx4_signal_prev = None
            self._lx4_cross_committed = False
            self._lx4_cross_prev_d = None
            self._ot15_phase = None
            self._ot15_travel = 0.0
            self._ot15_front_id = None
            self._ot15_gave_up = False
            if "平行车道泊车" in (self._lx_element_name or ""):
                self._park_lane_phase = None
                self._park_target = None
            if "超车" in (self._lx_element_name or ""):
                self._ot15_phase = "FOLLOW"
                self._ot15_t0 = used
                print("[lx4-ot15] 元素重开，重新开始跟车观察")
        SingleCarController._refresh_scene_kind(self, msg)
        # 元素 6 的转向/速度完全由本文件的弯道超车状态机接管，
        # 父类只保留 DRIVE 分支作为兜底，不再走复杂超车三车道状态机。
        if "超车" in (self._lx_element_name or ""):
            self.scene_kind = SceneKind.DRIVE

    # ---------- 决策：在场景 2 的通用后处理上补元素 8 ----------
    def decide(self, msg):
        vc = super().decide(msg)
        name = self._lx_element_name or ""
        if "紧急停止" in name:
            self._fix_emergency_stop(msg, vc)
        elif "超车" in name:
            self._control_overtake15(msg, vc)
        return vc

    # ---------- 元素 5：十字路口（信号灯迟滞 + 红灯锁存） ----------
    def _select_signal(self, msg, pos, yaw):
        """信号灯选择加迟滞，避免接近停止线时切到横向道路的灯。

        实测本车道 RED、车头距停止线 5.7m 时，下一帧控制器切到另一组
        灯（d_line 17.8m、GREEN）并加速通过，平台按闯红灯 5×v 扣分。
        规则：上一次选中的灯只要还在车前 25m 内就继续用它，直到车辆
        越过该灯或确实远离后再重新选择。
        """
        if getattr(self, "_lx4_cross_committed", False):
            # 已越过路口停止线：路口内出现的其它方向灯（横向道路/远端灯）
            # 不再属于自车，忽略它们沿轨迹驶出路口，避免停在路口里等到
            # 元素超时（实测连续 5 次 200s 超时重开）。
            return None
        light = super()._select_signal(msg, pos, yaw)
        prev = getattr(self, "_lx4_signal_prev", None)
        if light is not None and prev is not None and light is not prev:
            forward = ((prev.position.x - pos.x) * math.cos(yaw)
                       + (prev.position.y - pos.y) * math.sin(yaw))
            if -2.0 <= forward <= 25.0:
                light = prev
        self._lx4_signal_prev = light
        try:
            self._lx4_straight_remain = (
                float(light.straight_remaining_time)
                if light is not None else None)
        except (TypeError, ValueError):
            self._lx4_straight_remain = None
        if "十字路口" in (self._lx_element_name or ""):
            self._lx4_dbg_lights(msg, pos, yaw, light)
        return light

    def _lx4_dbg_lights(self, msg, pos, yaw, chosen):
        """十字路口调试：打印自车道路与附近所有信号灯的相位。

        平台报“闯红灯过线速度扣分”，但控制器选中的灯是 GREEN，
        说明选灯/停止线与平台判定不一致，需要按实际灯组数据定位。
        """
        now = msg.scene_status.used_time
        if now - getattr(self, "_lx4_light_dbg_t", -9.0) < 1.0:
            return
        near = []
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        for group in msg.traffic_light_groups:
            for ob in group.traffic_lights:
                dx = ob.position.x - pos.x
                dy = ob.position.y - pos.y
                forward = dx * cos_y + dy * sin_y
                if -8.0 <= forward <= 60.0:
                    near.append((forward, math.hypot(dx, dy), ob))
        if not near:
            return
        self._lx4_light_dbg_t = now
        ego_road = self._road_id_near(pos)
        chosen_id = getattr(chosen, "id", None) if chosen is not None else None
        chosen_road = getattr(chosen, "road_id", None) if chosen is not None else None
        print(f"[lx4-light] t={now:.1f}s ego_road={ego_road} "
              f"d_line={self._cross_stop_distance:.1f}m "
              f"chosen={chosen_id}(road={chosen_road})")
        for forward, dist, ob in sorted(near, key=lambda item: item[0])[:4]:
            print(f"[lx4-light]   id={ob.id} road={ob.road_id} "
                  f"fwd={forward:.1f}m dist={dist:.1f}m "
                  f"S={ob.straight_state.name} L={ob.left_state.name} "
                  f"R={ob.right_state.name}")

    def _control_crossroads(self, msg, left_turn=False):
        """父类十字路口控制 + 红灯锁存。

        除了父类的红灯停车，这里再做一层兜底：车头距停止线 10m 内
        看到红灯就记住当时的停止线位置，之后 1.2s 内按「车头到该位置」
        的实际余量计算所需减速度并刹停。这样即使选中的灯突然换组、
        停止线距离跳大，也不会误判成“还远”而加速闯线。
        """
        vc = super()._control_crossroads(msg, left_turn)
        name = self._lx_element_name or ""
        if "十字路口" not in name:
            self._lx_x_red_latch_t = None
            self._lx_x_latch_pt = None
            self._lx4_cross_committed = False
            self._lx4_cross_prev_d = None
            return vc
        now = msg.scene_status.used_time
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        half = float(getattr(msg.main_vehicle, "length", 4.5)) * 0.5
        d_now = self._cross_stop_distance
        head_gap = d_now - half
        # 越过停止线的判定：最近停止线点突然从线前跳到线后（+4m 以上），
        # 说明车头已过线，之后不再理会路口内的红灯。
        prev_d = self._lx4_cross_prev_d
        if (prev_d is not None and math.isfinite(prev_d)
                and math.isfinite(d_now)
                and prev_d < 10.0 and d_now > prev_d + 4.0):
            self._lx4_cross_committed = True
        self._lx4_cross_prev_d = d_now
        # 绿灯剩余时间预测：实测绿灯会在车头距线 5~9m 时直接转红，
        # 等到看见红灯再刹已经来不及。若按当前车速到达停止线所需时间
        # 超过剩余绿灯时间，提前按停车曲线减速，在线前停住。
        remain = getattr(self, "_lx4_straight_remain", None)
        speed = max(0.0, float(msg.main_vehicle.speed))
        if (not self._lx4_cross_committed
                and self._cross_signal_state == TrafficLightState.GREEN
                and isinstance(remain, (int, float))
                and math.isfinite(remain) and remain > 0.05
                and 0.5 < d_now < 60.0 and speed > 1.5):
            # 只在行驶中预测；车已停住时不参与，否则永远达不到所需时间
            # 会把自己锁死在停止线前。
            ttc = d_now / speed
            if remain < ttc + 0.7:
                # 赶不上本次绿灯：提前按停车曲线在线前停住。
                # 能赶上时保持原速通过，不要为了“稳”而错过绿灯窗口
                # （该路口红灯很长，错过一次要等 200s 超时）。
                need = (speed * speed) / (2.0 * max(1.0, d_now - 2.5))
                vc.throttle = 0.0
                vc.brake = max(vc.brake, min(1.0, need / 7.5 + 0.05))
        # 红灯停车曲线：父类的 2.5m/s² 目标在低速响应有滞后，实测会以
        # 3.9m/s 越过停止线（红_violation）。这里直接按 3.0m/s² 反解
        # 允许速度，超了就刹，目标车头停在线前约 1.5m（0-3m 区间内）。
        if (not self._lx4_cross_committed
                and self._cross_signal_state == TrafficLightState.RED
                and 0.2 < d_now < 25.0 and speed > 0.2):
            # 平台判定的停止线比地图最近点再靠近约 3.7m（实测过线速度
            # 3.67m/s 对得上），因此停车点整体提前 3.7m：车中心停在
            # 距最近停止线点约 7.4m 处，换算到平台停止线仍是线前约 1.5m。
            stop_at = half + 1.5 + 3.7
            v_allow = math.sqrt(max(0.0, 6.0 * max(0.0, d_now - stop_at)))
            if speed > v_allow + 0.1:
                vc.throttle = 0.0
                vc.brake = max(
                    vc.brake, min(1.0, 0.15 + 0.5 * (speed - v_allow)))
        # 接近停止线不再统一限速：只在“剩余绿灯不够”时才减速，避免
        # 为求稳而错过本来能通过的绿灯窗口。
        return vc

    # ---------- 元素 6：弯道超车（先观察左后方 → 打灯变道 → 超越 → 回原车道） ----------
    def _ot15_reset(self, now=0.0):
        self._ot15_phase = "FOLLOW"
        self._ot15_travel = 0.0
        self._ot15_t0 = now
        self._ot15_shift_dist = OT15_SHIFT_DIST
        self._ot15_lane_shift = 0.0
        self._ot15_front_id = None
        self._ot15_gave_up = False
        self._ot15_prev_ts = None
        self._ot15_dbg = -1.0

    def _ot15_path(self, msg):
        """超车参考路径：优先用静态路线，其次用平台推荐轨迹。"""
        route = getattr(self._static, "route", None) if self._static else None
        if route and len(route) >= 2:
            return list(route)
        if msg.trajectory and len(msg.trajectory) >= 2:
            return list(msg.trajectory)
        return None

    @staticmethod
    def _ot15_cum(path):
        cum = [0.0]
        for i in range(1, len(path)):
            cum.append(cum[-1] + distance_2d(path[i - 1], path[i]))
        return cum

    @staticmethod
    def _ot15_point_at(path, cum, s):
        if s <= 0.0:
            return path[0]
        if s >= cum[-1]:
            return path[-1]
        for i in range(1, len(cum)):
            if cum[i] >= s:
                seg = cum[i] - cum[i - 1]
                r = 0.0 if seg <= 1e-6 else (s - cum[i - 1]) / seg
                a, b = path[i - 1], path[i]
                return Vector3(a.x + (b.x - a.x) * r,
                               a.y + (b.y - a.y) * r, 0.0)
        return path[-1]

    def _ot15_curve_speed(self, path, cum, arc):
        """按前方 6~26m 的路径曲率限制目标速度，弯道不超速、不压线。"""
        if len(path) < 3:
            return OT15_CRUISE_SPEED
        p0 = self._ot15_point_at(path, cum, arc + 6.0)
        p1 = self._ot15_point_at(path, cum, arc + 16.0)
        p2 = self._ot15_point_at(path, cum, arc + 26.0)
        a = distance_2d(p0, p1)
        b = distance_2d(p1, p2)
        c = distance_2d(p0, p2)
        area2 = abs((p1.x - p0.x) * (p2.y - p0.y)
                    - (p1.y - p0.y) * (p2.x - p0.x))
        if a * b * c <= 1e-6 or area2 <= 1e-6:
            return OT15_CRUISE_SPEED
        kappa = 2.0 * area2 / (a * b * c)
        return max(5.0, min(OT15_CRUISE_SPEED, math.sqrt(2.2 / kappa)))

    @staticmethod
    def _ot15_signed_offset(pos, yaw, tx, ty):
        """目标点相对自车航向的横向偏移（左正）。"""
        nx, ny = -math.sin(yaw), math.cos(yaw)
        return (tx - pos.x) * nx + (ty - pos.y) * ny

    def _ot15_left_lane(self, msg):
        """找左侧相邻同向车道，返回 (横向偏移 m, 中心线点列)；找不到返回 None。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        match = nearest_lane_match(pos, yaw, self._lanes)
        lane_id = match[6] if match is not None else ""
        left_id = (
            (self._lane_left_ids.get(lane_id, "") or "") if lane_id else "")
        candidates = []
        for cand_pts, _w, _rid2, cand_id in self._lanes:
            if cand_id == lane_id:
                continue
            proj = polyline_project((pos.x, pos.y), cand_pts)
            if proj is None:
                continue
            # 只考虑与自车同向的车道，排除对向车道
            if (proj[5] * math.cos(yaw)
                    + proj[6] * math.sin(yaw)) < 0.5:
                continue
            off = self._ot15_signed_offset(pos, yaw, proj[0], proj[1])
            candidates.append((cand_id == left_id, off, cand_pts))
        # 优先使用车道数据里声明的左车道
        for is_left, off, cand_pts in candidates:
            if is_left and 2.0 <= off <= 5.6:
                return off, cand_pts
        # 没有声明左车道时，取左侧最近的一条同向车道
        near = [c for c in candidates if 2.2 <= c[1] <= 4.6]
        if near:
            near.sort(key=lambda c: abs(c[1] - 3.3))
            return near[0][1], near[0][2]
        return None

    def _ot15_left_clear(self, msg):
        """左侧车道变道窗口内是否无车（含侧方、后方）。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            dx, dy = ob.pos_x - pos.x, ob.pos_y - pos.y
            fwd = dx * cos_y + dy * sin_y
            lat = -dx * sin_y + dy * cos_y
            if (-OT15_LEFT_BEHIND <= fwd <= OT15_LEFT_AHEAD
                    and OT15_LEFT_LAT_MIN <= lat <= OT15_LEFT_LAT_MAX):
                return False
        return True

    @staticmethod
    def _ot15_find_ob(msg, ob_id):
        if ob_id is None:
            return None
        for ob in msg.obstacles:
            if getattr(ob, "id", None) == ob_id:
                return ob
        return None

    def _ot15_front_along(self, msg, path, cum, ego_arc):
        """沿参考线找正前方最近的车辆，弯道也能提前发现。

        返回 (障碍物, 沿路弧长, 沿路间距, 带符号横向偏差) 或 None。
        横向偏差以参考线（原车道中心线）为基准，左侧为正。
        """
        best = None
        best_gap = float("inf")
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            p = Vector3(ob.pos_x, ob.pos_y, 0.0)
            arc, lat = project_on_trajectory(path, cum, p)
            gap = arc - ego_arc
            if gap <= 0.5 or gap > 90.0 or lat > 2.8:
                continue
            if gap < best_gap:
                cte_ob, _ = cross_track_error(path, p)
                best = (ob, arc, gap, cte_ob)
                best_gap = gap
        return best

    def _ot15_steer(self, pos, yaw, speed, path, cum, ego_arc, offset):
        """弯道超车专用转向：长前瞻 + 低增益，避免变道时来回摆动。

        实测沿用巡航的短前瞻纯追踪，叠加 3.5m 横向偏移后转向直接打满，
        车身在左右车道之间反复甩（cte 在 +5 和 -9m 之间振荡）。
        这里把前瞻放大到 12~18m、增益降到 1.1，转向限幅 0.7。
        """
        ld = max(12.0, 1.2 * speed)
        p = self._ot15_point_at(path, cum, ego_arc + ld)
        a = self._ot15_point_at(path, cum, max(0.0, ego_arc + ld - 1.5))
        b = self._ot15_point_at(path, cum, ego_arc + ld + 1.5)
        tx, ty = b.x - a.x, b.y - a.y
        n = math.hypot(tx, ty)
        if n < 1e-6:
            tx, ty, n = math.cos(yaw), math.sin(yaw), 1.0
        px = p.x - (ty / n) * offset
        py = p.y + (tx / n) * offset
        theta = math.atan2(py - pos.y, px - pos.x)
        err = norm_angle(theta - yaw)
        steer = math.degrees(-err) / 45.0 * 1.1
        return max(-0.7, min(0.7, steer))

    def _control_overtake15(self, msg, vc):
        """元素 6 弯道超车控制。

        相位：
            FOLLOW     跟车前车，左后方安全后发起变道；
            SHIFT_LEFT 打左灯，沿参考线叠加左移量平稳变道；
            PASS       在左车道加速超越，超过前车 OT15_PASS_CLEAR 后准备回位；
            SHIFT_RIGHT 打右灯回到原车道；
            CRUISE     沿本车道驶向检查点。
        全程用曲率限速 + 踏板限幅保证 |a|≤5，横向偏移限制在车道中心附近。
        """
        now = msg.scene_status.used_time
        dt = 0.0 if self._ot15_prev_ts is None else max(
            0.0, min(0.5, now - self._ot15_prev_ts))
        self._ot15_prev_ts = now
        if self._ot15_phase is None:
            self._ot15_reset(now)

        path = self._ot15_path(msg)
        if path is None:
            return
        cum = self._ot15_cum(path)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        ego_arc, _ = project_on_trajectory(path, cum, pos)
        cte, _ = cross_track_error(path, pos)
        self._ot15_travel += speed * dt

        ep = msg.scene_status.end_point
        d_end = distance_2d(pos, ep) if ep is not None else 0.0
        speed_cap = self._ot15_curve_speed(path, cum, ego_arc)

        front_info = self._ot15_front_along(msg, path, cum, ego_arc)
        front = front_info[0] if front_info is not None else None
        front_arc = front_info[1] if front_info is not None else None
        gap = front_info[2] if front_info is not None else None
        front_lat = front_info[3] if front_info is not None else None
        v_front = (math.hypot(front.vel_x, front.vel_y)
                   if front is not None else 0.0)

        lane = self._ot15_left_lane(msg)
        if lane is not None:
            # 左车道数据恢复可见时允许重新尝试超车
            self._ot15_gave_up = False
        phase = self._ot15_phase
        target = OT15_CRUISE_SPEED
        off_target = 0.0

        if phase == "FOLLOW":
            if front is None:
                phase = "CRUISE"
                self._ot15_travel = 0.0
                print("[lx4-ot15] 前方无慢车，沿本车道驶向检查点")
            else:
                # 先保持 16~20m 跟随，留足平滑刹停距离
                target = min(OT15_CRUISE_SPEED,
                             max(0.0, v_front + 0.35 * (gap - 16.0)))
                if gap < 10.0:
                    target = min(target, v_front * 0.8)
                if gap < 7.0 and lane is None:
                    target = 0.0
                elapsed = now - self._ot15_t0
                if (lane is not None and elapsed >= OT15_FOLLOW_TIME
                        and gap <= OT15_TRIGGER_GAP and v_front < 10.0
                        and self._ot15_left_clear(msg)):
                    phase = "SHIFT_LEFT"
                    self._ot15_travel = 0.0
                    self._ot15_lane_shift = lane[0]
                    # 余量不足时压缩变道距离，但保留 12m 下限保证横向平稳
                    self._ot15_shift_dist = max(
                        12.0, min(28.0, 6.0 * abs(lane[0]), gap - 6.0))
                    self._ot15_front_id = getattr(front, "id", None)
                    print(f"[lx4-ot15] 左后方安全，打左灯变道超车："
                          f"前车 {gap:.1f}m/{v_front:.1f}m/s，"
                          f"左移 {self._ot15_lane_shift:.2f}m，"
                          f"过渡 {self._ot15_shift_dist:.0f}m")
                elif elapsed >= OT15_GIVE_UP_TIME and lane is None:
                    phase = "CRUISE"
                    self._ot15_travel = 0.0
                    self._ot15_gave_up = True
                    print("[lx4-ot15] 未找到左侧相邻车道，放弃变道，沿本车道行驶")

        elif phase == "SHIFT_LEFT":
            target = (min(OT15_SHIFT_SPEED, max(v_front + 2.0, 7.0))
                      if front is not None else OT15_SHIFT_SPEED)
            if gap is not None:
                # 变道过程中按剩余间距限速，避免还没并过去就贴上前车
                target = min(target, max(4.0, 0.45 * gap))
            ratio = min(1.0, self._ot15_travel / self._ot15_shift_dist)
            off_target = self._ot15_lane_shift * ratio
            if (self._ot15_travel >= self._ot15_shift_dist
                    and abs(cte - self._ot15_lane_shift) <= 0.40):
                phase = "PASS"
                self._ot15_travel = 0.0
                print(f"[lx4-ot15] 已进入左侧车道（偏移 {cte:+.2f}m），"
                      f"开始超越前车")
            elif self._ot15_travel >= self._ot15_shift_dist + 12.0:
                phase = "PASS"
                self._ot15_travel = 0.0

        elif phase == "PASS":
            off_target = self._ot15_lane_shift
            target = min(OT15_CRUISE_SPEED, max(v_front + 5.0, 9.0))
            # 被超越车辆可能已偏到右侧、不再属于「正前方」，按 id 继续跟踪
            target_ob = self._ot15_find_ob(msg, self._ot15_front_id)
            passed = False
            fwd = None
            if target_ob is not None:
                ob_arc, _ = project_on_trajectory(
                    path, cum,
                    Vector3(target_ob.pos_x, target_ob.pos_y, 0.0))
                fwd = ((target_ob.pos_x - pos.x) * math.cos(yaw)
                       + (target_ob.pos_y - pos.y) * math.sin(yaw))
                passed = ((ego_arc - ob_arc) >= OT15_PASS_CLEAR
                          or fwd <= -6.0)
            elif self._ot15_travel >= 12.0:
                passed = True
            # 距检查点不足 45m 时尽早回原车道：否则会从左侧车道擦过
            # 检查点（实测横向差 3.5m），元素不会判定完成
            if d_end <= 45.0 and fwd is not None and fwd <= -3.0:
                passed = True
            if self._ot15_travel >= 60.0:
                passed = True
            if passed:
                phase = "SHIFT_RIGHT"
                self._ot15_travel = 0.0
                print(f"[lx4-ot15] 超越完成，打右灯驶回原车道"
                      f"（距检查点 {d_end:.0f}m）")

        elif phase == "SHIFT_RIGHT":
            # 回位距离固定不超过 16m，保证在检查点前完成并线
            ret_dist = min(16.0, self._ot15_shift_dist)
            ratio = min(1.0, self._ot15_travel / ret_dist)
            off_target = self._ot15_lane_shift * (1.0 - ratio)
            target = (min(OT15_SHIFT_SPEED, max(v_front + 2.0, 7.0))
                      if front is not None else OT15_SHIFT_SPEED)
            if (self._ot15_travel >= ret_dist
                    and abs(cte) <= 0.35):
                phase = "CRUISE"
                self._ot15_travel = 0.0
                print("[lx4-ot15] 已回到原车道，继续驶向检查点")
            elif self._ot15_travel >= ret_dist + 10.0:
                phase = "CRUISE"
                self._ot15_travel = 0.0

        else:  # CRUISE：沿本车道驶向检查点
            if (not self._ot15_gave_up and front is not None
                    and gap is not None and gap <= OT15_TRIGGER_GAP
                    and v_front < 10.0):
                # 巡航中发现前方慢车：回到跟车相位，重新判断能否超车
                phase = "FOLLOW"
                self._ot15_travel = 0.0
                self._ot15_t0 = now
            elif ep is not None:
                target = min(target, math.sqrt(
                    2.0 * 1.5 * max(d_end - 2.0, 0.0)) + 2.0)
            # 左车道数据尚未匹配到时，先随前车减速，避免高速冲到跟前
            if (front is not None and gap is not None
                    and abs(front_lat or 0.0) < 2.0 and gap < 25.0):
                target = min(target, max(0.0, v_front + 0.6 * (gap - 8.0)))
        target = max(0.0, min(target, speed_cap))

        # 前车仍在自车当前车道正前方时按间距收敛；变道/超越阶段不再为
        # 原车道前车刹停，否则会卡在变道中途
        if front is not None and front_lat is not None and gap is not None:
            following_ahead = (
                abs(front_lat) < 1.6 and abs(cte) < 1.2
                and phase in ("FOLLOW", "CRUISE", "SHIFT_RIGHT"))
            if following_ahead:
                if gap < 20.0:
                    target = min(target, max(
                        0.0, v_front + 0.5 * (gap - 8.0)))
                if gap < 7.0:
                    target = min(target, max(0.0, v_front * 0.8))
                if gap < 4.5:
                    target = 0.0
            # 极端情况：车头已经贴上前车且尚未让出横向空间，必须刹住
            if gap < 4.5 and abs(cte) < 2.0:
                target = 0.0

        vc.gear = GearMode.DRIVE
        vc.throttle, vc.brake = speed_control(speed, target, self.cfg)
        accel_limit = min(self.cfg.MAX_ACCEL - 2.4, 2.6)
        vc.throttle = min(
            vc.throttle, accel_limit / max(self.cfg.A_FULL_THROTTLE, 1e-3))
        vc.brake = min(
            vc.brake, accel_limit / max(self.cfg.A_FULL_BRAKE, 1e-3))
        vc.steering = self._ot15_steer(
            pos, yaw, speed, path, cum, ego_arc, off_target)
        vc.left_blinker_on = phase in ("SHIFT_LEFT", "PASS")
        vc.right_blinker_on = phase == "SHIFT_RIGHT"
        self._ot15_phase = phase
        self._ot15_dbg_print(msg, phase, speed, target, gap, cte,
                             off_target, d_end)

    def _ot15_dbg_print(self, msg, phase, speed, target, gap, cte,
                        off, d_end):
        now = msg.scene_status.used_time
        if now - self._ot15_dbg < 1.0:
            return
        self._ot15_dbg = now
        gs = "无" if gap is None else f"{gap:.1f}m"
        print(f"[lx4-ot15] t={now:.1f}s phase={phase} v={speed:.2f} "
              f"target={target:.2f} gap={gs} cte={cte:+.2f}m "
              f"off={off:+.2f}m d_end={d_end:.1f}m")

    # ---------- 元素 12：平行泊车（车位不在当前车道时重建准备点） ----------
    def _park_lane_geometry(self, msg):
        """场景 4 泊车几何修正。

        父类按「自车所在车道」把车位投影到车道，实测场景 4 里自车车道与
        停车通道相差 15m，准备点被放到另一条路上，接近时斜穿路缘卡死。
        当横向距离明显不合理（>6m）时，改用车位自身长轴重建准备点：
        车位正前方 7.65m、朝自车一侧偏 3.4m，与场景 2 的泊车几何一致。
        """
        if not super()._park_lane_geometry(msg):
            return False
        lateral = getattr(self, "_park_lateral", 0.0)
        if lateral <= 6.0:
            return True
        slot = getattr(self, "_park_slot", None)
        target = getattr(self, "_park_target", None)
        if slot is None or target is None:
            return True
        center = (target.x, target.y)
        pos = ego_pos(msg)
        yaw = -math.radians(getattr(slot, "ori_z", 0.0))
        ax, ay = math.cos(yaw), math.sin(yaw)
        # 让车位长轴指向自车前进方向（由自车指向车位）
        if ax * (center[0] - pos.x) + ay * (center[1] - pos.y) < 0.0:
            ax, ay = -ax, -ay
        # 准备点偏到自车所在一侧
        nx, ny = -ay, ax
        if nx * (pos.x - center[0]) + ny * (pos.y - center[1]) < 0.0:
            nx, ny = -nx, -ny
        half_len = msg.main_vehicle.length * 0.5
        staging_s = half_len + max(1.0, slot.length * 0.5) + 2.5
        lat_off = 3.40
        staging = Vector3(center[0] + ax * staging_s + nx * lat_off,
                          center[1] + ay * staging_s + ny * lat_off, 0.0)
        self._park_entry = (nx, ny)
        self._park_lane_dir = (ax, ay)
        self._park_lateral = lat_off
        self._park_staging = staging
        self._park_final_yaw = math.atan2(ay, ax)
        self._lx_geo_locked = True
        print(f"[lx-pk4] 车位距当前车道 {lateral:.1f}m，按车位长轴重建："
              f"车位=({center[0]:.1f},{center[1]:.1f}) "
              f"准备点=({staging.x:.1f},{staging.y:.1f}) "
              f"横向={lat_off:.2f}m")
        return True

    def _park_lane_reverse(self, msg):
        """航向未摆正时，阻止父类以「越过车位中心」提前结束倒车。

        实测父类在车尾刚越过车位中心（航向还差 9°）就切 HOLD，导致车身
        与邻车不平行。这里先把 _park_lane_best 清掉，让倒车继续，交给
        _fix_park_reverse 的末段航向闭环把车头拉平；航向达标后放行。
        """
        if getattr(self, "_park_lane_phase", None) == "REVERSE":
            target = getattr(self, "_park_target", None)
            final = getattr(self, "_park_final_yaw", None)
            best = getattr(self, "_park_lane_best", None)
            if target is not None and final is not None and best is not None:
                d = distance_2d(ego_pos(msg), target)
                herr = abs(norm_angle(ego_yaw_rad(msg) - final))
                if (best <= 0.8 and d > best + 0.20
                        and herr > math.radians(4.0)):
                    self._park_lane_best = float("inf")
        return super()._park_lane_reverse(msg)

    # ---------- 元素 4：车辆跟随（只跟车，不超车） ----------
    def _control_follow_element(self, msg, vc):
        """连续场景 4：前车不定速行驶，保持 10m 以上间距跟随。

        规则：过程中中心距 < 5m 固定扣 20 分。原实现目标间距只有
        max(7, 5+0.3v)，跟车稳态会贴近 7m，前车减速时容易跌破 5m。
        这里把目标放到 10m 以上，并按 2m/s² 预留刹停距离；前车驶离/
        消失/加速后交回父类巡航，驶向检查点，不做变道超车。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        front = find_front_vehicle(msg, pos, yaw, self.cfg)
        if front is None:
            return  # 前车驶离：交回父类巡航，驶向检查点
        gap = math.hypot(front.pos_x - pos.x, front.pos_y - pos.y)
        v_front = math.hypot(front.vel_x, front.vel_y)
        if v_front > 30.0:
            # 前车刚生成时 vel 字段可能是异常值（实测 6536m/s），会把
            # “安全刹停距离”算成无穷大导致全速逼近；按静止处理更安全。
            v_front = 0.0
        # 规则最小 5m（中心距），目标放到 10m 以上，留足减速余量。
        # 不能再把目标速度硬性限制为「不超过前车速度」：前车静止或
        # 速度字段无效时会让自车原地不动、永远跟不上；前车较慢时的
        # 接近速度由下面的安全刹停距离约束。
        desired = max(10.0, 5.0 + 0.6 * speed)
        target = v_front + 0.4 * (gap - desired)
        # 按 2m/s² 的舒适减速度预留刹停距离：前车急停时也能停在 7m 外
        safe = v_front + math.sqrt(
            max(0.0, 2.0 * 2.0 * max(0.0, gap - 7.0)))
        target = max(0.0, min(target, safe, self.cfg.TARGET_SPEED))
        if gap < 6.0:
            # 兜底：距离过近先全力减速，守住 5m 扣分线
            vc.throttle, vc.brake = 0.0, 0.60
        elif target >= speed:
            vc.throttle = min(0.28, 0.10 + 0.12 * (target - speed))
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = min(0.32, 0.04 + 0.14 * (speed - target))
        now = msg.scene_status.used_time
        if now - self._lx_dbg_last >= 1.0:
            self._lx_dbg_last = now
            print(f"[lx4-follow] t={now:.1f}s v={speed:.2f} "
                  f"v前={v_front:.2f} gap={gap:.1f}m target={target:.2f} "
                  f"thr={vc.throttle:.2f} brk={vc.brake:.2f}")

    # ---------- 元素 8：车辆紧急停止（停在前车后 5m，保持 5s） ----------
    def _fix_emergency_stop(self, msg, vc):
        now = msg.scene_status.used_time
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        front = find_front_vehicle(msg, pos, yaw, self.cfg)
        if front is None:
            if self._lx_e8_hold_start is not None:
                vc.gear = GearMode.DRIVE
                vc.throttle, vc.brake, vc.steering = 0.0, 0.60, 0.0
            return
        ego_len = float(getattr(msg.main_vehicle, "length", 0) or 4.5)
        front_len = float(getattr(front, "length", 0) or 4.5)
        gap = math.hypot(front.pos_x - pos.x, front.pos_y - pos.y)
        # 规则里的 5m 是「中心点间距」：平台按到指定位置点的欧氏距离判 e。
        # 把误差按前车航向分解成纵向 e_long / 横向 e_lat 分别闭环——只用
        # 径向距离控制时，横向偏差会残留 0.5~0.6m（正好对应 e=0.624 的扣分）。
        bumper = gap - (ego_len + front_len) * 0.5
        v_front = math.hypot(front.vel_x, front.vel_y)
        # 前车航向（ori_z 单位度、顺时针为正）
        yaw_f = -math.radians(float(getattr(front, "ori_z", 0.0) or 0.0))
        hx, hy = math.cos(yaw_f), math.sin(yaw_f)
        nx, ny = -hy, hx
        dx = front.pos_x - pos.x
        dy = front.pos_y - pos.y
        e_long = dx * hx + dy * hy - E8_TARGET_GAP   # 正值=还差，负值=过冲
        e_lat = dx * nx + dy * ny                    # 正值=偏前车轴线左侧
        # 横向闭环：沿前车轴线做纯追踪，低速蠕行时也持续修正
        if 0.05 < abs(e_lat) < 2.0:
            theta = yaw_f + math.atan2(e_lat, max(3.0, gap))
            err_s = norm_angle(theta - yaw)
            steer = max(-1.0, min(1.0, -math.degrees(err_s) / 45.0 * 2.0))
            vc.steering = 0.7 * vc.steering + 0.3 * steer
        if self._lx_e8_hold_start is not None:
            # 已停稳：满刹保持，等待平台判定（前车消失/驶离）
            vc.gear = GearMode.DRIVE
            vc.throttle, vc.brake, vc.steering = 0.0, 0.70, 0.0
            return
        # 纵向速度剖面：远段 v=√(2as) 平滑减速，末段低速蠕行；
        # 0.25m 内目标速度随误差成比例下降，避免低速制动死区造成残差。
        if e_long > 1.0:
            target = min(7.0, math.sqrt(2.2 * 2.0 * max(0.0, e_long - 0.3)))
        elif e_long > 0.25:
            target = max(0.12, min(0.35, 0.5 * e_long))
        elif e_long > 0.05:
            target = max(0.06, 0.3 * e_long)
        else:
            target = 0.0
        # 目标速度斜率限制（≤0.8m/s²），兼顾平顺与 |a|≤5
        dt = 0.0 if self._lx_e8_prev_ts is None else max(
            0.0, min(0.5, now - self._lx_e8_prev_ts))
        self._lx_e8_prev_ts = now
        if self._lx_e8_target is None or dt <= 0.0:
            self._lx_e8_target = min(target, max(0.0, speed))
        else:
            self._lx_e8_target = min(
                target, self._lx_e8_target + 0.8 * dt)
        target = self._lx_e8_target
        # 直接按误差给踏板，避免 speed_control 的前馈把刹车量抵消掉
        if speed > target + 0.08:
            vc.throttle = 0.0
            vc.brake = min(0.45, 0.06 + 0.15 * (speed - target))
        elif speed < target - 0.08:
            vc.throttle = min(0.55, 0.06 + 0.12 * (target - speed))
            vc.brake = 0.0
        else:
            vc.throttle, vc.brake = 0.0, 0.0
        if bumper < 0.35:
            # 车头已贴近前车：无论目标如何都要刹住，避免碰撞
            vc.throttle = 0.0
            vc.brake = max(vc.brake, 0.45)
        # 停稳判定：纵横向偏差均在 0.25/0.18m 内、速度 ≤0.05m/s，
        # 且持续 0.3s 才进入 5s 保持。纵向放宽到 0.25m 是因为低速
        # 制动死区会稳定停在 0.20m 左右（e=0.20 恰好不扣分），过严会
        # 永远进不了保持、缺 5s 稳定停车。
        if (abs(e_long) <= 0.25 and abs(e_lat) <= 0.18
                and speed <= 0.05):
            if self._lx_e8_confirm_t is None:
                self._lx_e8_confirm_t = now
            elif now - self._lx_e8_confirm_t >= 0.3:
                self._lx_e8_hold_start = now
                print(f"[lx4-e8] 停稳：e={math.hypot(e_long, e_lat):.2f}m"
                      f"（纵 {e_long:+.2f} / 横 {e_lat:+.2f}），"
                      f"车头净距 {bumper:.2f}m，保持 {E8_HOLD_TIME:.0f}s")
        else:
            self._lx_e8_confirm_t = None
        if now - self._lx_e8_dbg >= 1.0:
            self._lx_e8_dbg = now
            print(f"[lx4-e8] t={now:.1f}s v={speed:.2f} v前={v_front:.2f} "
                  f"gap={gap:.2f} e_long={e_long:+.2f} e_lat={e_lat:+.2f} "
                  f"target={target:.2f} "
                  f"thr={vc.throttle:.2f} brk={vc.brake:.2f}")


# ============================ 连续场景 3 ============================
ELEMENTS3 = [
    ("车辆直行", 100.0, 100, "到达蓝色检查点；压线每类扣 10"),
    ("环岛驶入、驶出", 200.0, 100, "到达蓝色检查点；压线每类扣 20"),
    ("连续转弯", 200.0, 100, "到达蓝色检查点；压线每类扣 20"),
    ("十字路口", 200.0, 200, "到达蓝色检查点；压线每类扣 20；"
                            "碰撞扣 5v；违反信号扣 5v"),
    ("匝道", 200.0, 100, "驶出匝道到达检查点；压线每类扣 20"),
    ("车辆跟随", 100.0, 100, "与前车保持 5m；间距不足扣 20；"
                            "压线每类扣 10；碰撞扣 5v"),
    ("车辆变道", 200.0, 100, "到达目标车道检查点；原车道终点不算；"
                            "压线每类扣 20"),
    ("垂直车道泊车", 200.0, 200, "停稳保持 5s；压线每类扣 20；碰撞扣 5v"),
]
BASE_TIME3 = 285.0         # 连续场景 3 基准用时 s（规则 4：Level2）


def match_element3(name: str):
    """按关键词匹配连续场景 3 的元素表。"""
    for idx, (key, limit, score, _note) in enumerate(ELEMENTS3):
        if key in name:
            return idx, key, limit, score
    # 平台实际场景名可能简写，补几个别名
    aliases = [
        ("环岛", 1), ("跟随", 5), ("变道", 6), ("垂直", 7),
    ]
    for alias, idx in aliases:
        if alias in name:
            key, limit, score, _note = ELEMENTS3[idx]
            return idx, key, limit, score
    return None


class Lianxu3Controller(Lianxu2Controller):
    """连续场景 3（8 个元素，基准 285s，满分 1000）。

    元素：车辆直行 / 环岛 / 连续转弯 / 十字路口 / 匝道 /
          车辆跟随 / 车辆变道 / 垂直车道泊车。
    与场景 2 的差异：
      * 元素表换成 8 个元素；
      * 跟随元素只保持 5m，不主动变道超车；
      * 十字路口加红灯锁存（与场景 4 同源）；
      * 垂直车道泊车走父类泊车分支。
    """

    def __init__(self):
        super().__init__()
        # 规则 4 的场景参数：巡航 14.5m/s、横向加速度 2.2、路口 9m/s
        self.cfg.CRUISE_SPEED = 14.5
        self.cfg.LATERAL_ACCEL = 2.2
        self.cfg.INTERSECTION_SPEED = 9.0
        # 垂直泊车倒车起点提前量（场景 3 车位实测）
        self.cfg.PARK_ANGLED_FORWARD_EXTRA = 1.4
        # 场景 3 的车位较深（车道中心到车位中心约 6.3m），倒车圆弧若取
        # 2.8m 半径需要打满方向盘，实际循迹偏差大、车头会扫到车道另一侧。
        # 限制最大曲率，让规划优先取约 4m 半径，转向有余量、更贴路径。
        self.cfg.PARK_VERTICAL_MAX_CURV = 0.25
        self._lx_x_red_latch_t = None

    # ---------- 元素识别与计时（场景 3 元素表） ----------
    def _refresh_scene_kind(self, msg):
        name = msg.scene_status.sub_scene_name or ""
        used = msg.scene_status.used_time
        info = match_element3(name)
        changed = info is not None and name != self._lx_element_name
        if changed:
            if self._lx_element_name:
                self._lx_total_time += self._lx_last_used
            idx, key, limit, score = info
            self._lx_element_name = name
            self.scene_kind = self.classify_scene(name)
            self._lx_force_overtake = False
            self._lx_park_escape = None
            self._lx_park_stuck = 0.0
            self._lx_geo_locked = False
            self._lx_x_red_latch_t = None
            if "垂直车道泊车" in name:
                self._park_target = None
            print(f"[连续场景3] 进入元素 {idx + 1}/{len(ELEMENTS3)}：{key} "
                  f"(满分 {score}，限时 {limit:.0f}s)")
        elif (self._lx_element_name and self._lx_last_used > 0.5
              and used < self._lx_last_used - 0.5):
            # 同一元素内重开（计时清零）
            self._lx_force_overtake = False
            self._lx_park_escape = None
            self._lx_park_stuck = 0.0
            self._lx_geo_locked = False
            self._lx_x_red_latch_t = None
            if "垂直车道泊车" in (self._lx_element_name or ""):
                self._park_target = None
        SingleCarController._refresh_scene_kind(self, msg)

    # ---------- 跟随元素：与前车保持 10m 以上（规则 <5m 扣 20） ----------
    def _control_follow_element(self, msg, vc):
        """场景 3 跟随元素：接管纵向控制，保证中心距始终大于 5m。

        父类 `_control_follow` 的目标间距就是 5.0m，稳态会贴着 5m、
        前车减速时还会略低于 5m，平台按“过程距离间隔”扣 20 分（实测
        本元素只有 80 分）。这里把目标间距放到 10m 以上，并按 2m/s²
        预留刹停距离；前车驶离/消失后交回父类巡航驶向检查点。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        front = find_front_vehicle(msg, pos, yaw, self.cfg)
        if front is None:
            return  # 前车驶离：保留父类巡航/跟随输出
        gap = math.hypot(front.pos_x - pos.x, front.pos_y - pos.y)
        v_front = math.hypot(front.vel_x, front.vel_y)
        if v_front > 30.0:
            # 前车刚生成时 vel 字段可能是异常值（实测 6536m/s），
            # 会把安全刹停距离算成无穷大；按静止处理更安全。
            v_front = 0.0
        # 规则最小 5m（中心距），目标放到 10m 以上，留足减速余量。
        # 不再把目标速度硬性限制为「不超过前车速度」：前车静止或速度
        # 字段无效时会原地不动、永远跟不上去；接近速度由安全刹停距离约束。
        desired = max(10.0, 5.0 + 0.6 * speed)
        target = v_front + 0.4 * (gap - desired)
        # 按 2m/s² 的舒适减速度预留刹停距离：前车急停时也能停在 7m 外
        safe = v_front + math.sqrt(
            max(0.0, 2.0 * 2.0 * max(0.0, gap - 7.0)))
        target = max(0.0, min(target, safe, self.cfg.TARGET_SPEED))
        if gap < 6.0:
            # 兜底：距离过近先全力减速，守住 5m 扣分线
            vc.throttle, vc.brake = 0.0, 0.60
        elif target >= speed:
            vc.throttle = min(0.28, 0.10 + 0.12 * (target - speed))
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = min(0.32, 0.04 + 0.14 * (speed - target))
        now = msg.scene_status.used_time
        if now - self._lx_dbg_last >= 1.0:
            self._lx_dbg_last = now
            print(f"[lx3-follow] t={now:.1f}s v={speed:.2f} "
                  f"v前={v_front:.2f} gap={gap:.1f}m target={target:.2f} "
                  f"thr={vc.throttle:.2f} brk={vc.brake:.2f}")

    # ---------- 垂直车道泊车：倒车入库（车尾先入位、车头朝道路） ----------
    def _control_park7(self, msg):
        """场景 3 的垂直车道泊车改走倒车入库流程。

        平台推荐轨迹在本场景是“车头朝内”直接开进车位的路径，父类
        `_control_park7` 跟这条轨迹会全程挂着 D 挡、车头朝车位里停住。
        这里在车位（PARKING_SLOT）进入感知范围后切到 `_control_park`
        的垂直泊车流程：沿车道驶过空位 → 停稳挂 R 挡 → 按 90° 圆弧
        倒车入库，车尾先入位，停稳后车头朝向道路。
        车位还没被感知到时（离得较远）仍按推荐轨迹正常接近。
        """
        if "垂直车道泊车" not in (self._lx_element_name or ""):
            return super()._control_park7(msg)
        ep = msg.scene_status.end_point
        slot = self._find_parking_slot(msg, ep)
        if slot is None:
            return super()._control_park7(msg)
        if (ep is not None
                and distance_2d(ego_pos(msg), ep) > 45.0):
            return super()._control_park7(msg)
        return self._control_park(msg)

    def _park_vertical_pose_line_clearance(self, msg, pos, yaw):
        """场景 3 垂直泊车：倒车入库时车头会短暂扫向车道另一侧黄线。

        按父类逻辑，车身距黄实线 < 0.075m 会立即刹停；实测倒车到一半
        （距车位中心还有 6m、航向约 -62°）就被刹停在库外，永远进不去。
        这里仅在场景 3 的垂直泊车元素里把该余量抬到硬刹停阈值以上，
        让倒车继续完成；入位判定仍由车位中心与邻车间隙保证。
        """
        clear = super()._park_vertical_pose_line_clearance(msg, pos, yaw)
        if "垂直车道泊车" in (self._lx_element_name or ""):
            return max(clear, 0.10)
        return clear

    # ---------- 十字路口：红灯锁存（与场景 4 相同） ----------
    def _control_crossroads(self, msg, left_turn=False):
        vc = super()._control_crossroads(msg, left_turn)
        name = self._lx_element_name or ""
        if "十字路口" not in name:
            self._lx_x_red_latch_t = None
            return vc
        now = msg.scene_status.used_time
        half = float(getattr(msg.main_vehicle, "length", 4.5)) * 0.5
        head_gap = self._cross_stop_distance - half
        # 只在停止线前（head_gap>=0）锁存；已越过停止线时再刹停会
        # 把车停在路口中间，反而构成更严重的违规。
        if (self._cross_signal_state == TrafficLightState.RED
                and 0.0 <= head_gap < 6.0):
            self._lx_x_red_latch_t = now
        latch = self._lx_x_red_latch_t
        if (latch is not None and now - latch < 1.2
                and -6.0 < head_gap < 6.0):
            vc.throttle = 0.0
            vc.brake = max(vc.brake, 0.20)
            vc.gear = GearMode.DRIVE
        return vc


def _load_scene1_controller():
    """按文件路径加载连续场景 1 控制器 L1.py（只导入模块，不执行其 main）。"""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "L1.py")
    spec = importlib.util.spec_from_file_location(
        "_lianxu_scene1_controller", path)
    if spec is None or spec.loader is None:
        raise ImportError(f"无法加载连续场景1控制器：{path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _run_scene1(api, static, sub_names):
    """连续场景 1：复用 L1.py 的 ContinuousSceneController 跑完整场景。"""
    module = _load_scene1_controller()
    controller = module.ContinuousSceneController(module.make_config())
    controller.init_scene(static)
    print(f"[连续场景1] 使用 {type(controller).__name__}（子场景: {sub_names}）")
    try:
        for msg, _frames in api.main_loop():
            api.set_vehicle_control(controller.decide(msg))
    finally:
        controller.report()
        controller.report_continuous()


def main():
    api = SceneAPI()
    if keyboard is not None:
        # 重开当前元素：空格是全局热键，聊天/终端里打字很容易误触，
        # 导致测试过程中被反复重开关卡，改成组合键。
        keyboard.add_hotkey("ctrl+alt+r", api.retry_level)
        # 跳关全局生效且会把元素直接判 0（本轮“车辆直行”被误触 n 判了跳关，
        # 扣 100 分），改成组合键避免打字/终端输入时误触。
        keyboard.add_hotkey("ctrl+alt+n", api.skip_level)  # 跳关

    api.connect()
    static = api.get_scene_static_data()

    # 按子场景名区分连续场景 1 / 2 / 3 / 4
    sub_names = " ".join(
        getattr(s, "name", "") for s in getattr(static, "sub_scenes", []))
    # 场景4：含紧急停止/辅路/切出；场景3：含垂直车道泊车（或十字路口但
    # 没有场景4特有元素）；场景1：含直角转弯（其余为场景2）。
    is_sc4 = any(k in sub_names for k in ("紧急停止", "辅路", "切出"))
    is_sc3 = (not is_sc4) and (
        "垂直车道泊车" in sub_names or "十字路口" in sub_names)
    is_sc1 = (not is_sc4) and (not is_sc3) and ("直角转弯" in sub_names)
    if is_sc1:
        _run_scene1(api, static, sub_names)
        return
    if is_sc4:
        Ctl, tag, base = Lianxu4Controller, "连续场景4", BASE_TIME4
    elif is_sc3:
        Ctl, tag, base = Lianxu3Controller, "连续场景3", BASE_TIME3
    else:
        Ctl, tag, base = Lianxu2Controller, "连续场景2", BASE_TIME
    print(f"[{tag}] 使用 {Ctl.__name__}（子场景: {sub_names}）")

    controller = Ctl()
    controller.init_scene(static)

    last_pos = None
    used_time = 0.0
    for msg, _frames in api.main_loop():
        pos = ego_pos(msg)
        # 连续场景重开时会把车复位到当前元素的复活点：重建控制器，
        # 清掉上一个元素遗留的状态机（超车/泊车/环岛等）。
        if last_pos is not None and distance_2d(pos, last_pos) > TELEPORT_DIST:
            print(f"[{tag}] 检测到重开/复位，重建控制器")
            carried = controller._lx_total_time + controller._lx_last_used
            controller = Ctl()
            controller._lx_total_time = carried
            controller.init_scene(static, msg)
        last_pos = pos
        used_time = msg.scene_status.used_time
        api.set_vehicle_control(controller.decide(msg))

    controller.report()
    total = controller._lx_total_time + controller._lx_last_used
    bonus = max(0.0, 0.1 * (base - total))
    print(f"[{tag}] 总用时约 {total:.1f}s（元素独立计时累加），"
          f"基准 {base:.0f}s，时间附加分约 {bonus:.1f} 分")


if __name__ == "__main__":
    main()
