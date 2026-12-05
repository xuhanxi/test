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
热键：空格 = 重开当前元素；N = 跳关。
"""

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
    Vector3,
    distance_2d,
    ego_pos,
    ego_yaw_rad,
    find_front_vehicle,
    keyboard,
    nearest_lane_match,
    norm_angle,
    polyline_project,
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
            # 纵向误差 → 目标车速（比例软着陆），避免倒过头顶到后车
            if along > 0.05:
                vc.gear = GearMode.REVERSE
                tgt = min(0.55, 0.85 * along)
            elif along < -0.10:
                vc.gear = GearMode.DRIVE
                tgt = min(0.55, 0.85 * (-along))
            else:
                # 纵向到位，只剩航向：用低速前进/倒车旋转修正
                vc.gear = GearMode.REVERSE if herr < 0 else GearMode.DRIVE
                tgt = 0.14
            vc.throttle, vc.brake = speed_control(speed, tgt, self.cfg)
            if vc.brake < 0.9:
                vc.brake = min(vc.brake, 0.40)
            return

        vc.steering = max(-1.0, min(1.0, vc.steering))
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


def main():
    api = SceneAPI()
    if keyboard is not None:
        keyboard.add_hotkey("space", api.retry_level)   # 重开当前元素
        keyboard.add_hotkey("n", api.skip_level)        # 跳关

    api.connect()
    static = api.get_scene_static_data()

    controller = Lianxu2Controller()
    controller.init_scene(static)

    last_pos = None
    used_time = 0.0
    for msg, _frames in api.main_loop():
        pos = ego_pos(msg)
        # 连续场景重开时会把车复位到当前元素的复活点：重建控制器，
        # 清掉上一个元素遗留的状态机（超车/泊车/环岛等）。
        if last_pos is not None and distance_2d(pos, last_pos) > TELEPORT_DIST:
            print("[连续场景2] 检测到重开/复位，重建控制器")
            carried = controller._lx_total_time + controller._lx_last_used
            controller = Lianxu2Controller()
            controller._lx_total_time = carried
            controller.init_scene(static, msg)
        last_pos = pos
        used_time = msg.scene_status.used_time
        api.set_vehicle_control(controller.decide(msg))

    controller.report()
    total = controller._lx_total_time + controller._lx_last_used
    bonus = max(0.0, 0.1 * (BASE_TIME - total))
    print(f"[连续场景2] 总用时约 {total:.1f}s（元素独立计时累加），"
          f"基准 {BASE_TIME:.0f}s，时间附加分约 {bonus:.1f} 分")


if __name__ == "__main__":
    main()
