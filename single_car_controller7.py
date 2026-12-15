"""单车场景元素题控制器骨架（基于 test.py 重构）。

用法（conda bs 环境，先启动仿真场景，再运行本脚本）：
    /c/ProgramData/anaconda3/envs/bs/python.exe single_car_controller.py

设计思路：
    SingleCarController 内部是一个场景状态机。每帧根据观测信号在
        CRUISE      —— 纯追踪轨迹跟踪 + 速度控制（默认，覆盖直行/转弯/变道/环岛/超车等）
        STOP        —— 到目标点刹停并保持（车辆停止 / 上下坡驻车）
        FOLLOW      —— 跟随前车保持间距（车辆跟随 / 紧急停止）
        WAIT_LIGHT  —— 红灯停在停止线前（路口题运行时触发）
        GREEN_HOLD  —— 绿灯禁行：绿灯但路口出口堵塞，停在停止线前等待
        MERGE       —— 车辆汇入：沿轨迹汇入目标道路，有冲突车时让行
        CUTOUT      —— 车辆切出：沿轨迹驶离原道路，进入另一条道路
        PARK        —— 泊车：低速驶入车位，停稳后保持（含斜坡泊车）
    之间切换，再分派到对应控制函数。

    状态切换优先级的约定（_update_state 中体现）：
        红灯 + 接近停止线 > 绿灯禁行堵塞 > 场景分类（停车/跟随/汇入/泊车）> 默认巡航

    场景分类（classify_scene）依赖 sub_scenes[].name 的关键词，实测到
    真实场景名后按需补 SCENE_HINTS。
"""

import logging
import math
import re
import sys
from enum import Enum, auto
from pathlib import Path

try:
    import keyboard
except ImportError:  # keyboard 库可选，没装就不注册热键
    keyboard = None

from metacar import (
    SceneAPI,
    GearMode,
    VehicleControl,
    Vector2,
    Vector3,
    SimCarMsg,
    
    SceneStaticData,
    ObstacleType,
    LineType,
    TrafficLightState,
)

# 左侧车道超车：实现在 SingleCarController._control_overtake()，车道
# 几何由 _build_lane_index / _measure_overtake_geometry 运行时测量。


# ============================ 配置 ============================
class Config:
    TARGET_SPEED = 15.0          # 默认巡航速度 m/s（默认限速 60km/h≈16.67，留余量）
    MAX_ACCEL = 5.0              # 加速度上限 m/s²，满足「|a|≤5」加分项
    # ---- 限速行驶（限速牌 extra_info = "SpeedLimit|30"，单位 km/h）----
    # 本题实测限速 20km/h；找不到限速牌时按 20 跑，保证不超速。
    SPEED_LIMIT_MARGIN = 0.30    # 目标速度比限速低多少 m/s，避免踩线超速
    SPEED_LIMIT_ACTIVE_DIST = 2.0   # 牌在车头该距离内算「已到/生效」 m
    SPEED_LIMIT_LOOKAHEAD = 100.0   # 提前感知前方限速牌的距离 m
    SPEED_LIMIT_LATERAL = 20.0   # 限速牌到轨迹的横向容差 m（宽路/广场也能匹配）
    SPEED_LIMIT_FALLBACK_KMH = 20.0  # 限速场景里找不到牌时的保守限速（km/h）
    SPEED_LIMIT_HARD_MARGIN = 0.10   # 实际车速到「限速 − 该值」就硬刹车
    DEFAULT_SPEED_LIMIT_KMH = 60.0   # 通用默认限速（规则：未特别指定 60km/h）
    # ---- 跟车（规则：中心点间距 < 5m 扣 20 分；紧急停止须停在 5m±0.2m）----
    FOLLOW_GAP = 5.0             # 规则阈值：中心点间距，低于此扣 20 分
    FOLLOW_TARGET_GAP = 6.0      # 巡航跟车目标间距（留 1m 缓冲，绝不贴线）
    FOLLOW_HARD_FLOOR = 5.35     # 跟车硬地板：安全包络不允许再靠近
    FOLLOW_STOP_GAP = 5.0        # 紧急停止目标间距（判定 5m±0.2m，取中间值）
    FOLLOW_STOP_TOL = 0.1        # 进入「已停到位」的余量：间距 ≤5.1m 即刹停
    FOLLOW_STOP_SPEED = 0.5      # 前车低于该速度视为已停车
    FOLLOW_GAIN = 0.9            # 间距误差 → 目标速度的增益（1/s）
    FOLLOW_SAFETY_DECEL = 3.0    # 运动学安全限速使用的规划减速度 m/s²
    FOLLOW_LATERAL_TOL = 2.2     # 判定「同车道前车」的横向容差 m
    FOLLOW_RANGE = 60.0          # 只关注该纵向距离内的前车，更远的交给巡航

    # ---- 纵向执行器（规则：|a| ≤ 5 m/s²，每个场景元素 +10 分）----
    A_ACCEL_CMD = 3.5            # 指令加速度上限，给 5 m/s² 阈值留足余量
    A_BRAKE_CMD = 3.2            # 指令减速度上限
    A_FULL_THROTTLE = 4.5        # 满油门对应的加速度估计（用于反算油门）
    A_FULL_BRAKE = 7.5           # 满刹车对应的减速度估计
    A_CRUISE_FF = 0.25           # 巡航前馈，抵消滚阻/风阻
    KP_SPEED = 0.9               # 速度环 P 增益
    PEDAL_SLEW = 0.08            # 每帧踏板最大变化量（@30fps 约 2.4/s）
    ACCEL_ALARM = 4.6            # 实测加速度保护线，超过就不再加油
    STOP_REACH_DIST = 1.0        # 判定「到达目标点」的距离阈值 m
    LIGHT_STOP_DIST = 12.0       # 红灯时距停止线该距离内开始制动（未匹配到道路时的保守值）
    LIGHT_STOP_DIST_ROAD = 45.0  # 匹配到自车信号灯时提前减速：覆盖 15m/s 的制动距离
    LIGHT_MIN_CLEAR_TIME = 3.0   # 绿灯剩余时间低于该值时，已在线前就等下一轮（避免红灯进路口）
    LIGHT_NEAR_LINE_DIST = 12.0  # 只有离停止线该距离内才考虑「绿灯时间不够」
    STOP_LINE_RANGE = 3.0        # 规则：车头距停止线 0-3m 内停车
    STOP_FRONT_GAP = 1.5         # 停车时车头到停止线的目标距离（留 0-3m 余量）
    LOOKAHEAD_K = 0.5            # 前瞻距离系数（速度 × K）
    MIN_LOOKAHEAD = 2.0          # 最小前瞻距离 m；低速过急弯时前瞻必须小，否则切内角
    PP_STEERING_GAIN = 9.5       # 纯追踪曲率→方向盘标定的初值；运行中会在线辨识修正
    STEER_GAIN_ALPHA = 0.03      # 在线标定的平滑系数（@30fps 约 1.1s 收敛）
    STEER_GAIN_MIN = 5.0         # 标定值下限，防止异常观测把增益带飞
    STEER_GAIN_MAX = 25.0        # 标定值上限
    LAT_ACCEL_LIMIT = 4.0        # 弯道横向加速度上限 m/s²，越小过弯越慢越稳
    SEQUENTIAL_TURN_LAT_ACCEL = 2.5  # 连续转弯：曲率大且左右交替，留更多回正余量
    SEQUENTIAL_HOLD_DIST = 20.0  # 连续转弯：刚出弯后前方该距离内仍有弯就保持弯速
    SEQUENTIAL_CTE_GAIN = 0.6    # 连续转弯横向偏差 → 额外方向盘（1/m）
    SEQUENTIAL_CTE_MAX = 0.35    # 连续转弯 CTE 修正上限
    SEQUENTIAL_TARGET_ALPHA = 0.35  # 连续转弯目标速度平滑（每帧）
    SEQUENTIAL_STEER_ALPHA = 0.75   # 连续转弯方向盘平滑（左右交替，不能太强否则换向滞后）
    UTURN_LAT_ACCEL = 1.6        # U 型弯横向加速度上限（R=50m → 约 8.9 m/s，压线扣 20 分）
    UTURN_CTE_GAIN = 0.5         # U 型弯横向偏差 → 额外方向盘（1/m），抑制压线
    UTURN_CTE_MAX = 0.30         # U 型弯 CTE 修正上限
    UTURN_TARGET_ALPHA = 0.35    # U 型弯目标速度平滑系数（每帧），抑制油门/刹车抖动
    UTURN_STEER_ALPHA = 0.50     # U 型弯方向盘平滑系数（每帧），抑制方向盘抖动
    CURVE_LOOKAHEAD = 20.0       # 曲率前瞻的最小距离 m（前瞻还会按制动距离自动加长）
    CURVE_BRAKE_MARGIN = 5.0     # 曲率前瞻在制动距离之外的额外余量 m

    # ---- 绿灯禁行（绿灯但路口出口堵塞，不得驶入路口）----
    GREEN_STOP_RANGE = 60.0      # 前方停止线的搜索范围 m
    GREEN_HOLD_DIST = 55.0       # 等待判定的最大距离 m（要覆盖 15m/s 的制动距离）
    GREEN_HOLD_MIN_DIST = 30.0   # 低速时也至少提前该距离开始等待 m
    GREEN_HOLD_MARGIN = 15.0     # 判定距离 = 制动距离 v²/(2a) + 该余量 m
    GREEN_CLEAR_DIST = 40.0      # 停止线之后该距离内有慢车/障碍即视为出口堵塞
    GREEN_PATH_HALF = 1.2        # 自车路径走廊半宽 m（车半宽+余量），判定障碍物轮廓是否挡路
    # 只把「真的走不动」的车当堵塞：静止/横向穿行/迎面驶来。
    # 前车只要开始向前蠕动就放行，跟着它走，不要求在停止线前干等。
    GREEN_BLOCK_SPEED = 0.2      # 沿路径速度低于此值才视为堵塞（m/s），前车一动就放行
    GREEN_RELEASE_TIME = 0.8     # 堵塞消失后保持等待的时间 s（防抖）
    GREEN_SAFE_GAP = 7.0         # 放行后硬间距 m（规则：中心点间距 <5m 扣 20 分，留余量）
    GREEN_SAFE_TIME = 1.0        # 放行后跟车的期望时距 s
    GREEN_SAFE_GAIN = 0.5        # 放行后间距误差 → 目标速度的增益（1/s）
    GREEN_SAFE_DECEL = 3.0       # 放行后跟车安全限速的规划减速度 m/s²
    GREEN_FOLLOW_TRIGGER = 0.2   # 前车沿路径速度超过该值就立即起步跟车（不等堵塞判定/防抖）
    GREEN_FOLLOW_CLOSING = 4.0   # 接近慢速前车时允许的最大接近速度差 m/s，避免冲上去急刹

    # ---- 车辆汇入（驶入另一条道路，压线扣 20 分）----
    MERGE_LANE_HALF = 2.5        # 目标车道判定：障碍物到推荐轨迹的横向容差 m
    MERGE_FRONT_RANGE = 45.0     # 前方目标车搜索距离（沿路径弧长）m
    MERGE_REAR_RANGE = 30.0      # 后方来车搜索距离（沿路径弧长）m
    MERGE_GAP = 10.0             # 汇入时与前车保持的目标间距 m
    MERGE_HARD_GAP = 5.0         # 间距硬地板，低于此值全力制动
    MERGE_SAFETY_DECEL = 3.0     # 间距安全限速的规划减速度 m/s²
    MERGE_REAR_HEADWAY = 3.0     # 后方来车时距小于该值就减速让行 s
    MERGE_REAR_MIN_GAP = 6.0     # 后方来车小于该距离且不慢于自车 → 让行 m
    MERGE_YIELD_SPEED = 2.0      # 让行时的目标车速 m/s
    MERGE_LAT_ACCEL = 3.0        # 汇入路径的横向加速度上限 m/s²

    # ---- 匝道行驶（驶出主路进入匝道，压线扣 20 分，直走不出匝道不得分）----
    RAMP_LAT_ACCEL = 2.8         # 匝道弯道横向加速度上限 m/s²（比普通弯道保守）
    RAMP_CTE_GAIN = 0.6          # 匝道横向偏差 → 额外方向盘（1/m）
    RAMP_CTE_MAX = 0.35          # 匝道 CTE 修正上限
    RAMP_TARGET_ALPHA = 0.35     # 匝道目标速度平滑（每帧）
    RAMP_STEER_ALPHA = 0.60      # 匝道方向盘平滑（每帧）
    RAMP_BLINK_DIST = 15.0       # 按前方路径偏转打转向灯的距离 m

    # ---- 车辆变道（终点不在同一车道线，压线扣 20 分，同车道终点不算完成）----
    LANE_LAT_ACCEL = 3.0         # 变道段横向加速度上限 m/s²（平顺）
    LANE_CTE_GAIN = 0.5          # 横向偏差 → 额外方向盘（1/m）
    LANE_CTE_MAX = 0.30          # CTE 修正上限
    LANE_TARGET_ALPHA = 0.35     # 目标速度平滑（每帧）
    LANE_STEER_ALPHA = 0.60      # 方向盘平滑（每帧）
    LANE_BLINK_DIST = 20.0       # 变道前按路径偏转打转向灯的距离 m
    LANE_LOOKAHEAD_BASE = 10.0   # 变道纯追踪前瞻基数 m（长前瞻 → 车身接近直线、缓慢平移）
    LANE_LOOKAHEAD_K = 0.8       # 前瞻 = BASE + K·速度
    LANE_LOOKAHEAD_MAX = 30.0    # 前瞻上限 m
    # 变道安全：目标车道前车 / 周边障碍物 / |a|≤5 踏板限幅
    LANE_AVOID_OBSTACLES = False  # 本题允许碰撞：默认不做避障/跟车，避免完不成变道
    LANE_FRONT_GAP = 9.0         # 目标车道前车目标间距 m
    LANE_FRONT_HARD_GAP = 4.0    # 前车硬间距，低于此全力制动 m
    LANE_SAFETY_DECEL = 3.0      # 间距安全限速的规划减速度 m/s²
    LANE_COLLISION_GAP = 0.25    # 车身矩形间距小于该值全力制动 m
    LANE_CAUTION_GAP = 1.20      # 小于该值降速 m
    LANE_NEAR_SPEED = 3.0        # 近障碍物速度上限 m/s
    LANE_THROTTLE_CAP = 0.80     # 油门行程上限（约 ≤5m/s²）
    LANE_BRAKE_CAP = 0.45        # 刹车行程上限（约 ≤5m/s²）
    LANE_PEDAL_SLEW = 0.15       # 每帧踏板最大变化量，防加速度尖峰

    # ---- 车辆切出（驶离原道路进入另一条道路，压线扣 20 分）----
    CUTOUT_LAT_ACCEL = 2.8       # 切出弯道横向加速度上限 m/s²，比普通弯道更保守
    CUTOUT_LAT_SLOW = 0.6        # 相对推荐轨迹的横向偏差超过该值时主动降速 m
    CUTOUT_SLOW_SPEED = 6.0      # 横向偏差偏大时的目标速度 m/s
    CUTOUT_BLINK_DIST = 15.0     # 前方该距离内路径有偏转则打转向灯 m

    # ---- 泊车（垂直/平行/斜坡，压线扣 20 分，碰撞 5*v）----
    PARK_APPROACH_SPEED = 8.0    # 距离车位较远时的接近速度 m/s
    PARK_SPEED = 2.5             # 进入泊车区后的速度 m/s
    PARK_CREEP_SPEED = 1.0       # 车位内最终对齐速度 m/s
    PARK_MIN_CREEP_SPEED = 0.30  # 距目标点很近时的最小蠕动速度 m/s
    PARK_CREEP_GAIN = 0.30       # 距离 → 蠕动速度的比例（1/s）
    PARK_BODY_OFFSET = 0.6       # 位姿参考点→车身中心的估计距离 m；车整体偏前就加大
    PARK_SLOW_DIST = 20.0        # 距目标该距离内降到 PARK_SPEED m
    PARK_CREEP_DIST = 6.0        # 距目标该距离内降到 PARK_CREEP_SPEED m
    PARK_STOP_DIST = 0.3         # 距目标点该距离内刹停 m
    PARK_TRAJ_DONE_DIST = 2.0    # 距推荐轨迹末端该距离内切换到目标点趋近 m
    PARK_ALIGN_DIST = 5.0        # 距车位中心该距离内开始对齐车位轴线 m
    PARK_ALIGN_LAT = 0.35        # 距车位中心线该横向误差内才「对齐车轴」，否则纯追踪入位 m
    PARK_STEER_GAIN = 1.2        # 车位轴线航向误差 → 方向盘的增益
    PARK_LAT_GAIN = 0.4          # 车位中心线横向偏差 → 航向修正（rad/m）
    PARK_CTE_GAIN = 0.6          # 相对推荐轨迹横向偏差 → 额外方向盘（1/m）
    PARK_CTE_MAX = 0.35          # CTE 修正量上限（避免抖动）
    PARK_LAT_SLOW = 0.5          # 相对推荐轨迹横向偏差超过该值时进一步降速 m
    PARK_SLOW_SPEED = 0.8        # 横向偏差偏大时的目标速度 m/s
    PARK_HOLD_SPEED = 0.1        # 判定停稳的速度阈值 m/s
    PARK_SLOPE_FEEDFORWARD = 0.25  # 坡道起步油门前馈初值（15° 坡约需 0.56）
    PARK_FF_GAIN = 0.03          # 坡道前馈自适应增益（每帧）
    PARK_FF_MAX = 0.70           # 坡道前馈上限
    PARK_STALL_TIME = 1.0        # 起步卡住超过该时间就强制加大油门 s
    # ---- 倒车入库（平行车位）：推荐轨迹可能包含倒车段，需要挂 R 档跟 ----
    PARK_PATH_LOOKAHEAD = 3.0    # 泊车轨迹前瞻距离上限 m
    PARK_LOOKAHEAD_MIN = 1.2     # 泊车前瞻下限 m：低速/急弯用小前瞻贴轨迹，避免切角压线
    PARK_LOOKAHEAD_K = 0.6       # 前瞻 = K·速度 + BIAS，再夹到 [MIN, PATH_LOOKAHEAD]
    PARK_LOOKAHEAD_BIAS = 0.8
    # ---- 泊车成功判定：位置到了但航向/车角不达标时不能直接驻车 ----
    PARK_ALIGN_OK_DEG = 10.0     # 允许的最大航向误差（度）
    PARK_ALIGN_MIN_CORNERS = 3   # 至少几个车身角进入车位
    PARK_ALIGN_MAX_OVER = 0.30   # 允许的最大越线量 m
    PARK_ALIGN_HOLD_TIMEOUT = 8.0  # 到达目标后继续精修的时限 s
    PARK_REVERSE_SPEED = 0.8     # 倒车速度上限 m/s（比前进蠕动更慢，减小车头扫掠）
    PARK_REVERSE_RANGE = 8.0     # 倒车方向障碍物搜索距离 m
    PARK_REVERSE_HARD_GAP = 0.6  # 倒车方向保险杠到障碍物的硬间距 m
    PARK_REVERSE_LATERAL = 1.2   # 倒车方向障碍物横向容差 m（只认正后方，避免误刹邻车）
    # ---- 泊车区障碍物接近保护（碰撞按 5*v 扣分）----
    PARK_COLLISION_GAP = 0.15    # 车身矩形间距小于该值 → 立即停车 m
    PARK_CAUTION_GAP = 0.80      # 车身矩形间距小于该值 → 降速 m
    PARK_NEAR_SPEED = 0.40       # 接近障碍物时的速度上限 m/s
    # ---- 加速度保护（|a|≤5 才拿得到每题 +10）----
    PARK_BRAKE_CAP = 0.5         # 泊车刹车行程上限（按满刹 ≥10m/s² 估算，≤5m/s²）
    PARK_THROTTLE_CAP = 0.85     # 泊车油门行程上限（按满油门 ≥6m/s² 估算，≤5m/s²）
    PARK_PEDAL_SLEW = 0.20       # 每帧踏板最大变化量，防加速度尖峰

    # ---- 左侧车道超车（规则 2.14，满分 100）----
    # 规则要点：
    #   1. 车辆从起点行驶到终点，超过 200s 任务失败（0 分）；
    #   2. 从高速（左侧）车道超越前车；
    #   3. 压单实线 / 双黄线 / 道路边线，每类扣 20 分（同类只扣一次）；
    #   4. 触碰对手车，按触发时刻车速 v 扣 5*v 分；
    #   5. 终点不在起步车道时，必须回到终点所在车道并通过检查点。
    OVERTAKE_CRUISE_SPEED = 15.5      # 本车道巡航 m/s（55.8km/h，默认限速 60）
    OVERTAKE_MAX_SPEED = 16.0         # 左车道超越最高 m/s（57.6km/h，接近 60 限速）
    OVERTAKE_SPEED_HARD_LIMIT = 16.4  # 实际车速硬上限 m/s（59km/h，防超速扣分）
    OVERTAKE_SHIFT_SPEED = 11.0       # 变道段速度上限 m/s（高速变道）
    OVERTAKE_SHIFT_ENTRY_SPEED = 13.5  # 开始左变道前的速度上限 m/s
    OVERTAKE_SHIFT_THROTTLE_CAP = 0.60  # 变道段油门上限（约 2.7m/s²）
    OVERTAKE_SHIFT_BRAKE_CAP = 0.45     # 变道段刹车上限（约 3.4m/s²）
    OVERTAKE_LAT_ACCEL = 3.5          # 变道横向加速度上限 m/s²（<5，保加速度加分）
    OVERTAKE_LAT_DAMP = 0.10          # 横向速度阻尼（抑制变道过冲/压线）
    OVERTAKE_LAT_DAMP_MAX = 0.20      # 横向速度阻尼上限
    OVERTAKE_MIN_LANE_SHIFT = 1.5     # 左移量小于该值视为没有可用左车道 m
    OVERTAKE_SHIFT_MIN_DIST = 12.0    # 左变道最短纵向距离 m
    OVERTAKE_RETURN_MIN_SHIFT_DIST = 9.0  # 回车道最短纵向距离 m（低速时可用更短）
    OVERTAKE_SHIFT_MAX_DIST = 45.0    # 变道最长纵向距离 m
    OVERTAKE_TRIGGER_GAP = 40.0       # 与前车保险杠间距到该值开始向左变道 m（提前，避免跟车减速）
    OVERTAKE_APPROACH_GAP = 12.0      # 左道被占时跟车目标保险杠间距 m
    OVERTAKE_HARD_GAP = 6.0           # 保险杠间距低于该值全力制动 m
    OVERTAKE_PASS_CLEARANCE = 0.0     # 车尾越过前车车头后的额外余量 m
    OVERTAKE_RETURN_RESERVE = 2.0     # 回终点车道时额外预留的距离 m
    OVERTAKE_LEFT_FRONT_CLEAR = 40.0  # 左车道前方该距离内无车才变道 m
    OVERTAKE_LEFT_REAR_CLEAR = 12.0   # 左车道后方该距离内无车才变道 m
    OVERTAKE_LANE_HALF = 2.6          # 判定前车“在本车道”的横向容差 m
    OVERTAKE_LEFT_BAND = 1.6          # 判定障碍物“在左车道”的横向半宽 m
    # 真实地图 zuocechedaochaoche 校准：推荐轨迹 x=-6 比车道2中心 x=-5.62 偏右
    # 0.38m；左车道3中心 x=-1.88（相对轨迹 +4.12m）；中线 x=0、边线 x=-7.5。
    OVERTAKE_SHIFT_INSET = 0.6        # 左移目标相对左车道中心向右内缩量 m（防压中线）
    OVERTAKE_EDGE_MARGIN = 0.30       # 车角到中线/道路边线的最小安全距离 m
    OVERTAKE_DEFAULT_LANE_WIDTH = 3.75  # 无车道数据时的车道宽兜底 m
    OVERTAKE_LANE_MIN_WIDTH = 2.5       # 左车道最小宽度（排除路肩/人行道）
    OVERTAKE_LOOKAHEAD_BASE = 5.0     # 纯追踪前瞻基数 m
    OVERTAKE_LOOKAHEAD_K = 0.7        # 前瞻 = BASE + K·速度
    OVERTAKE_LOOKAHEAD_MIN = 4.0      # 前瞻下限 m
    OVERTAKE_LOOKAHEAD_MAX = 20.0     # 前瞻上限 m
    OVERTAKE_CTE_GAIN = 0.6           # 横向偏差 → 额外方向盘（1/m）
    OVERTAKE_CTE_MAX = 0.35           # CTE 修正上限
    OVERTAKE_TARGET_ALPHA = 0.12      # 目标速度平滑（每帧，更慢过渡，减小急刹/顿挫）
    OVERTAKE_STEER_ALPHA = 0.35       # 方向盘平滑（每帧，变道更柔和）
    OVERTAKE_ADAPT_MIN_FRAC = 0.40    # 变道走了该比例后才检查横向进度
    OVERTAKE_ADAPT_PROGRESS = 0.35    # 横向进度低于期望的该比例 → 判定转向不足
    OVERTAKE_ADAPT_KICK = 0.12        # 转向不足时每帧补偿量
    OVERTAKE_ADAPT_KICK_MAX = 0.15    # 补偿上限
    OVERTAKE_STOP_AT_END = False      # 到达蓝色检查点即完成；False=不提前刹停
    OVERTAKE_STOP_DIST = 1.2          # 需要停车时，距检查点该距离内刹停 m
    OVERTAKE_STOP_DECEL = 4.0         # 需要停车时的规划减速度 m/s²
    OVERTAKE_THROTTLE_CAP = 0.60      # 超越/终点阶段油门上限（约 2.7m/s²，避免横向残余叠加超 5）
    OVERTAKE_FOLLOW_THROTTLE_CAP = 1.00  # 起步/接近段油门上限（快起步，约 4.5m/s²）
    OVERTAKE_BRAKE_CAP = 0.60         # 超车刹车行程上限（约 4.5m/s²，保 |a|≤5）
    OVERTAKE_COLLISION_GAP = 0.30     # 车身矩形间距低于该值全力制动 m
    OVERTAKE_CAUTION_GAP = 1.00       # 车身矩形间距低于该值降速 m
    OVERTAKE_NEAR_SPEED = 2.0         # 接近障碍物时的速度上限 m/s

    # ---- 复杂路况超车（规则 2.15，满分 200）----
    # 场景 fuzalukuangchaoche：单方向 4 条 3.5m 行车道，最左侧靠双黄线的车道为高速/超车道。
    # 必须从高速车道超越；低速车道（右侧）超越视为违规。
    COMPLEX_FRONT_RANGE = 120.0       # 前车/障碍搜索距离 m（多车道变道要提前）
    COMPLEX_TRIGGER_GAP = 60.0        # 距前车保险杠该距离开始左移超车 m
    # 多条车道一次连续横移：横向总距离 10.5m 的 S 形只比单车道长 √3 倍，
    # 比“逐条变道 + 车道间直行保持”省 40% 以上纵向距离，短地图尤其关键。
    COMPLEX_COMBINED_SHIFT = True     # 允许一次跨多条车道完成变道
    COMPLEX_COMBINED_RETURN = True    # 回终点车道也允许一次跨多条车道
    COMPLEX_SHIFT_MAX_DIST = 70.0     # 连续变道 S 形纵向距离上限 m（12m/s 时约 51m）
    COMPLEX_RETURN_MARGIN = 8.0       # 回车道 S 形完成后至少预留的纵向距离 m
    COMPLEX_FOLLOW_GAP = 18.0         # 跟车目标保险杠间距 m（跟车时匹配前车速度）
    COMPLEX_LANE_HOLD_TIME = 0.6      # 两次变道之间的直行保持时间 s（不连续变道）
    COMPLEX_PREP_SPEED_MARGIN = 3.0   # 逐条向左准备时最多比前车快多少 m/s
    COMPLEX_APPROACH_SPEED = 9.0      # 接近/变道段速度上限 m/s（保横向加速度 <=5）
    COMPLEX_MAX_SPEED = 12.0          # 高速车道超越最高速度 m/s（减小速度跳变）
    COMPLEX_TARGET_ALPHA = 0.18       # 目标速度平滑（比左超更慢，减小顿挫）
    COMPLEX_STEER_ALPHA = 0.30        # 方向盘平滑（更慢，变道更柔和）
    COMPLEX_PASS_KEEP_GAP = 20.0      # 未进入高速车道前不超越前车的保护间距 m
    COMPLEX_RETURN_CLEAR_DIST = 120.0  # 回终点车道前，静止障碍物前方搜索距离 m
    COMPLEX_LANE_HALF = 2.2           # 判定障碍物“在目标车道”的横向半宽 m
    COMPLEX_LANE_MIN_WIDTH = 2.5      # 仅把宽度≥该值的车道当作行车道 m
    COMPLEX_LANE_MAX_OFFSET = 25.0    # 同向车道相对本车道最大横向跨度 m
    COMPLEX_HIGH_INSET = 0.45         # 高速车道目标相对车道中心向右内缩 m
    COMPLEX_MAX_LANE_CHANGES = 4      # 最多连续变道数（防止异常车道数据）
    COMPLEX_MERGE_FRONT_RANGE = 50.0  # 目标车道前方搜索距离 m
    COMPLEX_MERGE_REAR_RANGE = 30.0   # 目标车道后方搜索距离 m
    COMPLEX_MERGE_FRONT_MIN_GAP = 6.0  # 汇入后跟车的最小保险杠间距 m
    COMPLEX_MERGE_REAR_MIN_GAP = 6.0   # 后方来车最小保险杠间距 m
    COMPLEX_MERGE_REAR_TIME = 10.0     # 后方来车 TTC 要求 s（变道后可能减速，留足余量）
    COMPLEX_MERGE_MIN_LEAD_SPEED = 1.0  # 前方慢于该速度视为静止
    COMPLEX_OBSTACLE_RANGE_PAD = 12.0  # 障碍物欧氏距离粗筛余量 m
    COMPLEX_SHIFT_MIN_PLAN_SPEED = 0.8  # 变道规划的最低参考车速 m/s
    COMPLEX_SHIFT_MIN_DIST = 1.5       # 允许的最短 S 形纵向距离 m
    COMPLEX_SHIFT_ROOM_MARGIN = 1.0    # 变道须在障碍物前该距离完成横移 m
    COMPLEX_PREP_GAP_MARGIN = 5.0      # 向前车逐条靠近时至少保留的保险杠间距 m
    COMPLEX_SHIFT_SPEED_SLACK = 0.5    # 变道阶段允许超出规划车速的量 m/s
    COMPLEX_RETURN_RESERVE = 1.0       # 回车道/终点预留距离 m
    COMPLEX_BLOCKED_GAP = 12.0         # 高速道被静止车堵住判定的保险杠间距 m
    COMPLEX_BLOCKED_TIMEOUT = 8.0      # 被堵超过该时间就放弃超车 s
    COMPLEX_SHIFT_STALL_TIMEOUT = 8.0  # 变道中途被卡死的超时 s


# ============================ 枚举 ============================
class DriveState(Enum):
    CRUISE = auto()       # 轨迹跟踪巡航
    STOP = auto()         # 定点停车保持
    FOLLOW = auto()       # 跟车
    WAIT_LIGHT = auto()   # 等红灯
    GREEN_HOLD = auto()   # 绿灯禁行：绿灯但路口出口堵塞，停在停止线前等待
    MERGE = auto()        # 车辆汇入：沿轨迹汇入目标道路，有冲突车时让行
    CUTOUT = auto()       # 车辆切出：沿轨迹驶离原道路，进入另一条道路
    LANE_CHANGE = auto()  # 车辆变道：沿轨迹平滑换到目标车道
    OVERTAKE = auto()     # 左侧车道超车：从高速车道超越前车
    COMPLEX_OVERTAKE = auto()  # 复杂路况超车：多车道，必须从高速车道超越
    PARK = auto()         # 泊车


class SceneKind(Enum):
    DRIVE = auto()        # 纯行驶到终点
    STOP = auto()         # 到点停车
    FOLLOW = auto()       # 跟车
    MERGE = auto()        # 车辆汇入
    CUTOUT = auto()       # 车辆切出
    LANE_CHANGE = auto()  # 车辆变道
    OVERTAKE = auto()     # 左侧车道超车
    COMPLEX_OVERTAKE = auto()  # 复杂路况超车：多车道/从高速车道超越
    PARK = auto()         # 泊车


class OvertakePhase(Enum):
    """超车状态机（左侧车道超车 2.14）。"""
    FOLLOW = auto()        # 原车道接近前车
    SHIFT_LEFT = auto()    # S 形移到高速（左）车道
    WAIT_LEFT = auto()     # 目标左车道被占，保持当前车道等待
    OVERTAKE = auto()      # 左车道超越前车
    SHIFT_RIGHT = auto()   # 回到终点所在车道
    WAIT_RIGHT = auto()    # 回车道时机未到/被占，保持当前车道
    FINISH = auto()        # 沿终点车道驶向检查点并减速
    STOPPED = auto()       # 已到达检查点，保持停车


# 场景名关键词 → 场景类别。实测到真实 sub_scene_name 后按需补充。
# 注意「紧急停止」含「停」字，必须先于 STOP 匹配，否则永远进不了跟车逻辑。
SCENE_HINTS = {
    "紧急": SceneKind.FOLLOW,  # 紧急停止：本质是跟车并停在 5m±0.2m
    "禁行": SceneKind.DRIVE,   # 绿灯禁行：驶向终点，堵塞时由 GREEN_HOLD 拦住
    "停": SceneKind.STOP,      # 车辆停止 / 上下坡驻车
    "泊": SceneKind.PARK,      # 垂直/平行/斜坡泊车
    "跟": SceneKind.FOLLOW,    # 车辆跟随
    "汇入": SceneKind.MERGE,   # 车辆汇入
    # 以下为纯行驶类：连续场景里子场景切换后要把类别复位成 DRIVE
    "直行": SceneKind.DRIVE,
    "转弯": SceneKind.DRIVE,
    "型弯": SceneKind.DRIVE,
    "路口": SceneKind.DRIVE,
    "限速": SceneKind.DRIVE,
    "匝道": SceneKind.DRIVE,
    "变道": SceneKind.LANE_CHANGE,  # 车辆变道：平顺换道 + 转向灯
    "切出": SceneKind.CUTOUT,  # 车辆切出：驶离原道路，走专属控制策略
    # 「复杂」必须放在「超车」之前：复杂路况超车含“超车”字样
    "复杂": SceneKind.COMPLEX_OVERTAKE,  # 多车道高速，从高速车道超越
    "超车": SceneKind.OVERTAKE,  # 左侧车道超车：高速车道超越前车
    "环岛": SceneKind.DRIVE,
}


# ============================ 工具函数 ============================
def ego_pos(msg: SimCarMsg) -> Vector3:
    return Vector3(msg.pose_gnss.pos_x, msg.pose_gnss.pos_y, msg.pose_gnss.pos_z)


def ego_yaw_rad(msg: SimCarMsg) -> float:
    """自车航向角（弧度）。ori_z 为欧拉角 Z（度），负号与推荐轨迹坐标系对齐。"""
    return -math.radians(msg.pose_gnss.ori_z)


def distance_2d(a: Vector3, b: Vector3) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)


def norm_angle(rad: float) -> float:
    """把角度归一化到 [-π, π]。"""
    return (rad + math.pi) % (2 * math.pi) - math.pi


def smoothstep01(t: float) -> float:
    """0~1 的平滑过渡曲线（S 形），用于变道横向偏移。"""
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def smootherstep01(t: float) -> float:
    """0~1 的五次平滑过渡；两端一、二阶导都为 0。

    比 smoothstep01 在起点/终点更平顺：变道开始和结束时方向盘不需要
    突变，车身不会在换道瞬间“甩一下”。
    """
    t = max(0.0, min(1.0, t))
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


def speed_control(current: float, target: float, cfg: Config) -> tuple[float, float]:
    """速度 P 控制 + 前馈，返回 (throttle, brake)。

    TODO: 为满足「|a|≤5」加分项，可改成带加速度限幅的 PID 或对目标速度做 rate-limit。
    """
    K, B = 0.2, 0.2
    accel = (target - current) * K + B
    if accel > 0:
        return min(accel, 1.0), 0.0
    return 0.0, min(-accel * 0.5, 1.0)


def steering_control(pos: Vector3, yaw: float, speed: float,
                     trajectory: list[Vector3], cfg: Config,
                     steer_gain: float | None = None,
                     lookahead: float | None = None) -> float:
    """纯追踪（Pure Pursuit）转向，返回 steering ∈ [-1, 1]。

    两点改进：
    1. 前瞻点按「路径弧长」从最近点向前找，而不是遍历全表取第一个距离超限
       的点。U 型弯两条腿靠近时，按直线距离可能选到回头路上的点，方向盘会
       突然打反；按弧长取点也不会再选中车后的旧轨迹点。
    2. 曲率指令 κ = 2·sinα/d，与车速无关。旧公式 steering ∝ α 会让转向量
       随前瞻距离（即车速）缩放，低速过弯转向不足、高速转向过度。
    """
    if not trajectory:
        return 0.0
    if lookahead is None:
        lookahead = max(cfg.LOOKAHEAD_K * speed, cfg.MIN_LOOKAHEAD)
    lookahead = max(lookahead, cfg.MIN_LOOKAHEAD)
    idx = closest_point_index(trajectory, pos)

    target = trajectory[-1]
    arc = 0.0
    reached_end = True
    for i in range(idx, len(trajectory) - 1):
        arc += math.hypot(trajectory[i + 1].x - trajectory[i].x,
                          trajectory[i + 1].y - trajectory[i].y)
        if arc >= lookahead:
            target = trajectory[i + 1]
            reached_end = False
            break
    if reached_end and len(trajectory) >= 2:
        # 推荐轨迹走完了（或车已经越过末端）：沿最后一段方向延长一个
        # 前瞻距离。否则末端目标点会落到车后方，地图终点附近会突然打满
        # 方向盘、驶出车道。延长方向取最后一段的切向，保持车道走向。
        remain = max(lookahead - arc, 0.0)
        # 末尾可能有重复点，向前找最后一段有效线段
        a, b = trajectory[-2], trajectory[-1]
        dx = dy = 0.0
        for k in range(len(trajectory) - 1, 0, -1):
            a, b = trajectory[k - 1], trajectory[k]
            dx, dy = b.x - a.x, b.y - a.y
            if math.hypot(dx, dy) > 1e-6:
                break
        n = math.hypot(dx, dy)
        if n > 1e-6:
            target = Vector3(b.x + dx / n * remain,
                             b.y + dy / n * remain, b.z)

    dx = target.x - pos.x
    dy = target.y - pos.y
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return 0.0
    err = norm_angle(math.atan2(dy, dx) - yaw)
    if abs(err) > math.pi / 2:      # 目标在侧后方：直接打满，避免 sin 回落
        return -1.0 if err > 0 else 1.0
    gain = cfg.PP_STEERING_GAIN if steer_gain is None else steer_gain
    steering = gain * 2.0 * math.sin(-err) / dist
    return max(-1.0, min(1.0, steering))


def cross_track_error(traj: list[Vector3],
                      pos: Vector3) -> tuple[float, int]:
    """自车相对推荐轨迹的带符号横向偏差（正值=在轨迹左侧）及最近点下标。

    用于日志观测：U 型弯里 |偏差| 接近半个车道宽时就是快压线了。
    """
    idx = closest_point_index(traj, pos)
    a = traj[max(idx - 1, 0)]
    b = traj[min(idx + 1, len(traj) - 1)]
    tx, ty = b.x - a.x, b.y - a.y
    n = math.hypot(tx, ty)
    if n < 1e-9:
        return 0.0, idx
    tx, ty = tx / n, ty / n
    dx, dy = pos.x - traj[idx].x, pos.y - traj[idx].y
    return tx * dy - ty * dx, idx


def path_forward_axis(pos: Vector3, yaw: float,
                      trajectory: list[Vector3]) -> tuple[float, float]:
    """自车所在车道的航向单位向量。

    优先取推荐轨迹在自车附近的切向（弯道上比自车航向更准），
    轨迹不可用时退化为自车航向。
    """
    if len(trajectory) >= 2:
        idx = closest_point_index(trajectory, pos)
        a = trajectory[max(idx - 1, 0)]
        b = trajectory[min(idx + 1, len(trajectory) - 1)]
        dx, dy = b.x - a.x, b.y - a.y
        n = math.hypot(dx, dy)
        if n > 1e-6:
            return dx / n, dy / n
    return math.cos(yaw), math.sin(yaw)


def find_front_vehicle(msg: SimCarMsg, pos: Vector3, yaw: float,
                       cfg: Config, include_pedestrians: bool = False):
    """找自车车道正前方、最近的目标。返回 ObstacleInfo 或 None。

    用推荐轨迹切向而不是自车航向判断「前方/同车道」，弯道上不会漏检或
    误把邻道车辆当成本车道前车。`include_pedestrians` 用于紧急停止场景，
    此时行人/非机动车也必须作为刹车目标。
    """
    front_types = {
        ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
        ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
    }
    if include_pedestrians:
        front_types |= {
            ObstacleType.PEDESTRIAN, ObstacleType.BICYCLE,
            ObstacleType.RIDER, ObstacleType.DYNAMIC,
        }

    fx, fy = path_forward_axis(pos, yaw, msg.trajectory)
    best, best_dist = None, float("inf")
    for ob in msg.obstacles:
        if ob.id == msg.main_vehicle.id or ob.type not in front_types:
            continue
        dx = ob.pos_x - pos.x
        dy = ob.pos_y - pos.y
        forward = dx * fx + dy * fy
        if forward <= 0 or forward > cfg.FOLLOW_RANGE:  # 只看前方有效范围内
            continue
        lateral = abs(-dx * fy + dy * fx)
        if lateral > cfg.FOLLOW_LATERAL_TOL:  # 大致同车道
            continue
        d = math.hypot(dx, dy)
        if d < best_dist:
            best, best_dist = ob, d
    return best


def front_forward_speed(front, fx: float, fy: float) -> float:
    """前车沿自车车道方向的速度分量（m/s）。

    用投影而不是速度标量：前车横穿/变道时标量会高估「在远离」，
    投影才是真正决定间距变化的速度。
    """
    return max(0.0, front.vel_x * fx + front.vel_y * fy)


def limit_brake(brake: float, cfg: Config) -> float:
    """把常规刹车行程限制在 |a| ≤ MAX_ACCEL 对应的范围内。

    评分规则：每个场景元素「加速度绝对值不超过 5 m/s²」加 10 分。常规跟踪
    用这个上限保加分；碰撞/刹不住的安全兜底分支仍然直接用满刹，不经过这里。
    A_FULL_BRAKE 是满刹对应的减速度估计（7.5 m/s²），满刹行程 ≈ 0.67。
    """
    return min(brake, cfg.MAX_ACCEL / cfg.A_FULL_BRAKE)


def tracking_speed_control(current: float, target: float,
                           cfg: Config) -> tuple[float, float]:
    """精确跟踪目标车速的速度环：不带常值前馈的 P 控制。

    通用 speed_control 的 +0.2 前馈会让实际速度稳定高出目标约 1 m/s：
    跟车时间距会被一路压缩到 5m 红线以下，弯道限速也会因此超速，
    所以巡航/跟车都用这个版本——只用 cfg.KP_SPEED 做误差反馈，
    稳态略低于目标（弯道更慢、间距偏大，方向安全）。
    刹车行程做了 |a|≤5 的限幅，保「加速度加分」。
    """
    accel = (target - current) * cfg.KP_SPEED
    if accel > 0:
        return min(accel, 1.0), 0.0
    return 0.0, limit_brake(min(-accel * 0.5, 1.0), cfg)


def nearest_stop_line_dist(static: SceneStaticData, pos: Vector3) -> float:
    """返回自车到最近停止线点的距离（简化：遍历所有 road.stop_line）。"""
    best = float("inf")
    for road in static.roads:
        for pt in road.stop_line:
            d = math.hypot(pt.x - pos.x, pt.y - pos.y)
            if d < best:
                best = d
    return best


def closest_point_index(traj: list[Vector3], pos: Vector3) -> int:
    """返回轨迹上离 pos 最近的点的下标。"""
    best, best_d = 0, float("inf")
    for i, p in enumerate(traj):
        d = math.hypot(p.x - pos.x, p.y - pos.y)
        if d < best_d:
            best, best_d = i, d
    return best


def curvature_at(traj: list[Vector3], i: int) -> float:
    """轨迹第 i 个点处的曲率（=1/转弯半径），三点外接圆法。

    曲率 = 2·|cross(b-a, c-a)| / (|ab|·|bc|·|ac|)。
    """
    if i < 0 or i + 2 >= len(traj):
        return 0.0
    a, b, c = traj[i], traj[i + 1], traj[i + 2]
    ab = math.hypot(b.x - a.x, b.y - a.y)
    bc = math.hypot(c.x - b.x, c.y - b.y)
    ac = math.hypot(c.x - a.x, c.y - a.y)
    if ab * bc * ac == 0:
        return 0.0
    cross = abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x))
    return 2.0 * cross / (ab * bc * ac)


def curvature_behind(traj: list[Vector3], start_idx: int,
                     max_arc: float) -> float:
    """自车后方 max_arc 米内的最大曲率（用于判断是否刚出弯）。"""
    max_curv = 0.0
    arc = 0.0
    for i in range(start_idx, 1, -1):
        arc += math.hypot(traj[i].x - traj[i - 1].x,
                          traj[i].y - traj[i - 1].y)
        if arc > max_arc:
            break
        curv = curvature_at(traj, i - 1)
        if curv > max_curv:
            max_curv = curv
    return max_curv


def curve_speed_limit(traj: list[Vector3], start_idx: int, lat_accel: float,
                      brake_decel: float, max_arc: float) -> float:
    """考虑制动距离的前方弯道限速，返回「当前」允许的最大车速。

    对前方弧长 s 处的曲率 κ：该点允许车速 v_curve = √(lat_accel/κ)。
    从现在开始以 brake_decel 减速，到达该点时的车速为
        v = √(v_curve² + 2·brake_decel·s)
    取前方所有点的最小值：既能在弯前及时减速，又不会很早就降到弯道速度。
    """
    limit = float("inf")
    arc = 0.0
    for i in range(start_idx, len(traj) - 2):
        if i > start_idx:
            arc += math.hypot(traj[i].x - traj[i - 1].x,
                              traj[i].y - traj[i - 1].y)
            if arc > max_arc:
                break
        curv = curvature_at(traj, i)
        if curv <= 1e-4:
            continue
        v_curve = math.sqrt(lat_accel / curv)
        allow = math.sqrt(v_curve * v_curve + 2.0 * brake_decel * arc)
        if allow < limit:
            limit = allow
    return limit


GREEN_BLOCK_IGNORE = {
    ObstacleType.ROAD_MARK, ObstacleType.TRAFFIC_SIGN,
    ObstacleType.TRAFFIC_LIGHT, ObstacleType.SPEED_LIMIT_SIGN,
    ObstacleType.PARKING_SLOT,
}


def arc_lengths(traj: list[Vector3]) -> list[float]:
    """轨迹每个点处的累计弧长。"""
    cum = [0.0]
    for i in range(1, len(traj)):
        cum.append(cum[-1] + math.hypot(traj[i].x - traj[i - 1].x,
                                        traj[i].y - traj[i - 1].y))
    return cum


def segment_intersection_t(p1, p2, q1, q2) -> float | None:
    """线段 p1p2 与 q1q2 的交点参数 t（沿 p1→p2），不相交返回 None。"""
    d1x, d1y = p2.x - p1.x, p2.y - p1.y
    d2x, d2y = q2.x - q1.x, q2.y - q1.y
    denom = d1x * d2y - d1y * d2x
    if abs(denom) < 1e-9:      # 平行（含重合）
        return None
    rx, ry = q1.x - p1.x, q1.y - p1.y
    t = (rx * d2y - ry * d2x) / denom
    u = (rx * d1y - ry * d1x) / denom
    if 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0:
        return t
    return None


def project_on_trajectory(traj: list[Vector3], cum: list[float],
                          p: Vector3) -> tuple[float, float]:
    """把点 p 投影到轨迹折线上，返回 (最近点的弧长, 横向距离)。"""
    best_arc, best_lat = 0.0, float("inf")
    for i in range(len(traj) - 1):
        ax, ay = traj[i].x, traj[i].y
        bx, by = traj[i + 1].x, traj[i + 1].y
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        t = 0.0 if seg2 < 1e-12 else max(
            0.0, min(1.0, ((p.x - ax) * dx + (p.y - ay) * dy) / seg2))
        px, py = ax + t * dx, ay + t * dy
        lat = math.hypot(p.x - px, p.y - py)
        if lat < best_lat:
            best_lat = lat
            best_arc = cum[i] + t * (cum[i + 1] - cum[i])
    return best_arc, best_lat


def stop_line_ahead_info(
        traj: list[Vector3], static: SceneStaticData | None, pos: Vector3,
        max_dist: float = 60.0,
) -> tuple[float, str | None] | None:
    """返回 (自车沿轨迹到前方停止线的距离, 停止线所属道路 id)；找不到 None。

    用「停止线段 × 轨迹线段」求交，比直接取欧氏最近的停止线可靠：
    交叉路口其他进口的停止线不会被误选。
    """
    if not traj or len(traj) < 2 or static is None:
        return None
    cum = arc_lengths(traj)
    idx = closest_point_index(traj, pos)
    ego_arc = cum[idx]

    # 从最近点稍往前找：停车点就在停止线上时，交点可能落在 idx 之前的段上
    start = max(idx - 2, 0)
    best = None
    for road in static.roads:
        sl = road.stop_line
        for k in range(len(sl) - 1):
            q1, q2 = sl[k], sl[k + 1]
            for i in range(start, len(traj) - 1):
                if cum[i] - ego_arc > max_dist:
                    break
                t = segment_intersection_t(traj[i], traj[i + 1], q1, q2)
                if t is None:
                    continue
                d = cum[i] + t * (cum[i + 1] - cum[i]) - ego_arc
                # 允许 0.6m 的边界容差：车头压在线上的瞬间仍视为「前方停止线」
                if -0.6 <= d <= max_dist:
                    d = max(d, 0.0)
                    if best is None or d < best[0]:
                        best = (d, getattr(road, "id", None))

    # 兜底：停止线只有一个点、或与轨迹有间隙时，用点投影
    if best is None:
        for road in static.roads:
            for pt in road.stop_line:
                arc, lat = project_on_trajectory(
                    traj, cum, Vector3(pt.x, pt.y, 0.0))
                d = arc - ego_arc
                if lat < 4.0 and -0.6 <= d <= max_dist:
                    d = max(d, 0.0)
                    if best is None or d < best[0]:
                        best = (d, getattr(road, "id", None))
    return best


def stop_line_ahead_dist(traj: list[Vector3], static: SceneStaticData | None,
                         pos: Vector3, max_dist: float = 60.0) -> float | None:
    """只要距离的便捷版本，见 stop_line_ahead_info。"""
    info = stop_line_ahead_info(traj, static, pos, max_dist)
    return None if info is None else info[0]


def obstacle_blocks_path(traj: list[Vector3], ob, lat_center: float,
                         cfg: Config) -> tuple[bool, float]:
    """判断障碍物是否压到自车路径走廊，并给出它沿路径的速度分量。

    只看中心横向距离会漏掉「横在出口」的车：车头/车身可能已经侵入
    自车车道，但中心离推荐轨迹很远。这里按障碍物朝向把车长/车宽
    投影到路径横向，得到包络半宽后再判断重叠。

    返回 (是否挡路, 沿路径速度)。绿灯禁行必须用「沿路径速度」而不是
    速度标量：横穿路口的车标量可能 >2m/s，但它仍然堵着出口；沿路径
    为正才说明它真的在给自车让路。
    """
    width = getattr(ob, "width", None) or 1.8
    length = getattr(ob, "length", None) or 4.5
    ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
    j = closest_point_index(traj, ob_pos)
    a = traj[max(j - 1, 0)]
    b = traj[min(j + 1, len(traj) - 1)]
    tx, ty = b.x - a.x, b.y - a.y
    n = math.hypot(tx, ty)
    if n < 1e-9:
        return False, 0.0
    tx, ty = tx / n, ty / n
    ob_yaw = -math.radians(getattr(ob, "ori_z", 0.0) or 0.0)
    rel = norm_angle(ob_yaw - math.atan2(ty, tx))
    lateral_extent = (abs(math.cos(rel)) * float(width) / 2.0
                      + abs(math.sin(rel)) * float(length) / 2.0)
    along_speed = ob.vel_x * tx + ob.vel_y * ty
    return abs(lat_center) - lateral_extent < cfg.GREEN_PATH_HALF, along_speed


def green_blocked_ahead(msg: SimCarMsg, pos: Vector3, cfg: Config,
                        stop_line_dist: float,
                        speed_limit: float | None = None) -> bool:
    """绿灯禁行：自车车道上、停止线后最近的障碍物是否挡住去路。

    只看压到自车路径走廊、离停止线最近的障碍物（队首）。判定规则：
    - 队首沿自车方向已经走起来（> speed_limit）→ 不算堵，跟着它走；
    - 队首静止/横穿/迎面 → 只有停止线后留够 GREEN_CLEAR_DIST 空间
      （能整车停进去、不堵住路口）才放行，否则停在停止线前等待。
    stop_line_dist 由调用方用 stop_line_ahead_dist 算好传入，避免重复计算。
    """
    traj = msg.trajectory
    if not traj or len(traj) < 2:
        return False
    if not math.isfinite(stop_line_dist) or stop_line_dist < 0.0:
        return False
    limit = cfg.GREEN_BLOCK_SPEED if speed_limit is None else speed_limit
    cum = arc_lengths(traj)
    idx = closest_point_index(traj, pos)
    ego_arc = cum[idx]
    sl_arc = ego_arc + stop_line_dist

    # 停止线在轨迹上的位置，先做一次直线距离预筛
    k = idx
    while k + 1 < len(traj) and cum[k] < sl_arc:
        k += 1
    sl_pos = traj[k]
    near = cfg.GREEN_CLEAR_DIST + 20.0

    # 只看自车车道上、离停止线最近的障碍物。前面的车在动就跟着它走，
    # 不再因为队列后方还有静止车而一直等在停止线前。
    nearest = None      # (车尾到停止线的距离, 沿路径速度)
    for ob in msg.obstacles:
        if ob.id == msg.main_vehicle.id or ob.type in GREEN_BLOCK_IGNORE:
            continue
        ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
        if distance_2d(ob_pos, sl_pos) > near:
            continue
        # 车身半长：中心在窗口外、但车尾已经压进出口的车同样算
        half = max(float(getattr(ob, "length", None) or 4.5),
                   float(getattr(ob, "width", None) or 1.8)) / 2.0
        arc, lat = project_on_trajectory(traj, cum, ob_pos)
        d_after = arc - sl_arc
        if d_after < -half or d_after - half > cfg.GREEN_CLEAR_DIST:
            continue
        blocks, along_speed = obstacle_blocks_path(traj, ob, lat, cfg)
        if not blocks:
            continue
        d_near = d_after - half
        if nearest is None or d_near < nearest[0]:
            nearest = (d_near, along_speed)

    if nearest is None:
        return False
    d_near, along_speed = nearest
    if along_speed > limit:
        return False    # 队首正沿自车方向驶离 → 跟着它走，不在线前干等
    # 队首静止/迎面：停止线后留够空间才进，否则停在路口中间就是阻塞
    return d_near < cfg.GREEN_CLEAR_DIST


MERGE_TARGET_TYPES = {
    ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
    ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
    ObstacleType.DYNAMIC, ObstacleType.STATIC, ObstacleType.ROAD_OBSTACLE,
}

PARK_VEHICLE_TYPES = {
    ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
    ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
    ObstacleType.DYNAMIC, ObstacleType.STATIC, ObstacleType.ROAD_OBSTACLE,
}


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


def available_parking_slots(msg: SimCarMsg) -> list:
    """返回未被其他车辆占用的停车位（type=PARKING_SLOT 的障碍物）。

    车位本身以障碍物形式给出（位置/朝向/长宽）。把车位矩形按朝向展开，
    任何车辆中心落在矩形内（留 0.3m 余量）即视为占用。
    """
    slots = [ob for ob in msg.obstacles
             if ob.type == ObstacleType.PARKING_SLOT]
    if not slots:
        return []
    vehicles = [ob for ob in msg.obstacles
                if ob.id != msg.main_vehicle.id
                and ob.type in PARK_VEHICLE_TYPES]
    free = []
    for slot in slots:
        yaw = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
        c, s = math.cos(yaw), math.sin(yaw)
        length = float(getattr(slot, "length", None) or 6.0)
        width = float(getattr(slot, "width", None) or 2.5)
        occupied = False
        for v in vehicles:
            dx = v.pos_x - slot.pos_x
            dy = v.pos_y - slot.pos_y
            along = dx * c + dy * s
            lat = -dx * s + dy * c
            if (abs(along) < length / 2.0 + 0.3
                    and abs(lat) < width / 2.0 + 0.3):
                occupied = True
                break
        if not occupied:
            free.append(slot)
    return free


def find_rear_vehicle(msg: SimCarMsg, pos: Vector3, yaw: float,
                      cfg: Config, max_dist: float | None = None):
    """找自车正后方、最近的目标车辆（倒车入库防撞用）。返回 ObstacleInfo 或 None。"""
    limit = cfg.PARK_REVERSE_RANGE if max_dist is None else max_dist
    rx, ry = -math.cos(yaw), -math.sin(yaw)
    best, best_d = None, float("inf")
    for ob in msg.obstacles:
        if ob.id == msg.main_vehicle.id or ob.type not in PARK_VEHICLE_TYPES:
            continue
        dx = ob.pos_x - pos.x
        dy = ob.pos_y - pos.y
        back = dx * rx + dy * ry
        if back <= 0.0 or back > limit:
            continue
        lateral = abs(-dx * ry + dy * rx)
        if lateral > cfg.PARK_REVERSE_LATERAL:
            continue
        d = math.hypot(dx, dy)
        if d < best_d:
            best, best_d = ob, d
    return best


def _rect_half_proj(yaw: float, length: float, width: float,
                    ax: float, ay: float) -> float:
    """矩形在方向 (ax, ay) 上的半投影长度。"""
    return (abs(math.cos(yaw) * ax + math.sin(yaw) * ay) * length / 2.0
            + abs(-math.sin(yaw) * ax + math.cos(yaw) * ay) * width / 2.0)


def obb_gap(a_pos: Vector3, a_yaw: float, a_len: float, a_wid: float,
            b_pos: Vector3, b_yaw: float, b_len: float, b_wid: float) -> float:
    """两个有向矩形的近似间距（SAT）：>0 分离，<0 重叠深度。

    用于泊车时判断车身与周边车辆/障碍物的最近距离，接近就降速/停车，
    避免碰撞（每次 5*v 扣分）。
    """
    dx = b_pos.x - a_pos.x
    dy = b_pos.y - a_pos.y
    axes = []
    for yaw in (a_yaw, b_yaw):
        axes.append((math.cos(yaw), math.sin(yaw)))
        axes.append((-math.sin(yaw), math.cos(yaw)))
    best = -float("inf")
    for ax, ay in axes:
        proj = abs(dx * ax + dy * ay)
        ext = (_rect_half_proj(a_yaw, a_len, a_wid, ax, ay)
               + _rect_half_proj(b_yaw, b_len, b_wid, ax, ay))
        best = max(best, proj - ext)
    return best


def trajectory_lookahead_point(traj: list[Vector3], idx: int,
                               lookahead: float) -> Vector3:
    """轨迹上从 idx 沿弧长前进 lookahead 米处的点（到末端则返回末端）。"""
    arc = 0.0
    for i in range(max(0, idx), len(traj) - 1):
        arc += distance_2d(traj[i], traj[i + 1])
        if arc >= lookahead:
            return traj[i + 1]
    return traj[-1]


def merge_path_targets(
        msg: SimCarMsg, pos: Vector3, cfg: Config,
) -> tuple[tuple[float, float] | None, tuple[float, float] | None]:
    """找推荐轨迹（即汇入后的目标车道）上最近的前车和后车。

    返回 (front, rear)：front=(沿路径间距, 速度)，rear=(间距, 速度)；
    没有则为 None。用轨迹投影而不是自车航向，汇入后目标车道上的车
    在自车还没打方向时就能被看到。
    """
    traj = msg.trajectory
    if not traj or len(traj) < 2:
        return None, None
    cum = arc_lengths(traj)
    ego_arc = cum[closest_point_index(traj, pos)]
    reach = max(cfg.MERGE_FRONT_RANGE, cfg.MERGE_REAR_RANGE) + 30.0

    front = None
    rear = None
    for ob in msg.obstacles:
        if ob.id == msg.main_vehicle.id or ob.type not in MERGE_TARGET_TYPES:
            continue
        ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
        if distance_2d(ob_pos, pos) > reach:  # 粗筛，省投影计算
            continue
        arc, lat = project_on_trajectory(traj, cum, ob_pos)
        if lat > cfg.MERGE_LANE_HALF:
            continue
        d = arc - ego_arc
        speed = math.hypot(ob.vel_x, ob.vel_y)
        if 0.0 <= d <= cfg.MERGE_FRONT_RANGE:
            if front is None or d < front[0]:
                front = (d, speed)
        elif -cfg.MERGE_REAR_RANGE <= d < 0.0:
            gap = -d
            if rear is None or gap < rear[0]:
                rear = (gap, speed)
    return front, rear


def light_for_road(msg: SimCarMsg, pos: Vector3, road_id: str):
    """找自车道路最近的一组信号灯（包含左/直/右状态）。"""
    best, best_dist = None, float("inf")
    for group in msg.traffic_light_groups:
        for light in group.traffic_lights:
            if light.road_id != road_id:
                continue
            d = distance_2d(light.position, pos)
            if d < best_dist:
                best, best_dist = light, d
    return best


def relevant_red_light(msg: SimCarMsg, pos: Vector3, yaw: float,
                       cfg: Config, road_id: str | None = None,
                       max_dist: float | None = None):
    """找「前方、且在减速距离内、直行为红灯」的交通灯。返回 TrafficLightInfo 或 None。

    给出 road_id 时只认该道路的红灯，避免把交叉方向的灯误当成自车的灯；
    max_dist 不传则用 LIGHT_STOP_DIST。
    """
    limit = cfg.LIGHT_STOP_DIST if max_dist is None else max_dist
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    best, best_dist = None, float("inf")
    for group in msg.traffic_light_groups:
        for light in group.traffic_lights:
            if light.straight_state != TrafficLightState.RED:
                continue
            if road_id is not None and light.road_id != road_id:
                continue
            dx = light.position.x - pos.x
            dy = light.position.y - pos.y
            forward = dx * cos_y + dy * sin_y
            if forward <= 0:
                continue
            d = math.hypot(dx, dy)
            if d < limit and d < best_dist:
                best, best_dist = light, d
    return best


def parse_speed_limit(ob) -> float | None:
    """从限速牌障碍物解析限速值（m/s）。

    兼容 "SpeedLimit|30"、"SpeedLimit: 40"、"限速30" 等写法，单位 km/h；
    对 SPEED_LIMIT_SIGN 类型，extra_info 只给一个裸数字也支持。
    """
    info = getattr(ob, "extra_info", None)
    if not info:
        return None
    text = str(info)
    m = re.search(
        r"(?:SpeedLimit|限速)\s*[|:：]?\s*([0-9]+(?:\.[0-9]+)?)",
        text, re.IGNORECASE)
    if m is None and getattr(ob, "type", None) == ObstacleType.SPEED_LIMIT_SIGN:
        # 限速牌类型明确，extra_info 可能就只有 "30"
        m = re.search(r"([0-9]+(?:\.[0-9]+)?)", text)
    if m is None:
        return None
    try:
        kmh = float(m.group(1))
    except ValueError:
        return None
    if not 5.0 <= kmh <= 200.0:     # 过滤异常值/编号
        return None
    return kmh / 3.6


def speed_limit_for_ego(msg: SimCarMsg, pos: Vector3,
                        cfg: Config) -> float | None:
    """当前该遵守的限速（m/s）。找不到限速牌返回 None。

    规则（限速行驶）：超过限速按 20*(v_max-v_limit) 扣分，低了不扣分，
    所以策略是「只封顶、不加速」：取已经生效或前方最近的限速牌值。
    """
    signs = []
    for ob in msg.obstacles:
        # 限速牌通常是 SPEED_LIMIT_SIGN；个别地图放在 TRAFFIC_SIGN，
        # 甚至类型未知但 extra_info 里明确写了 "SpeedLimit|xx"——都允许。
        v = parse_speed_limit(ob)
        if v is not None:
            signs.append((ob, v))
    if not signs:
        return None

    traj = msg.trajectory
    if len(traj) >= 2:
        cum = arc_lengths(traj)
        ego_arc = cum[closest_point_index(traj, pos)]
        passed = []     # 已到/已过（含极近处） (arc, lat, limit)
        upcoming = []   # 前方 (距离, lat, limit)
        for ob, v in signs:
            arc, lat = project_on_trajectory(
                traj, cum, Vector3(ob.pos_x, ob.pos_y, 0.0))
            if lat > cfg.SPEED_LIMIT_LATERAL:
                continue
            d = arc - ego_arc
            if d <= cfg.SPEED_LIMIT_ACTIVE_DIST:
                passed.append((arc, lat, v))
            elif d <= cfg.SPEED_LIMIT_LOOKAHEAD:
                upcoming.append((d, lat, v))

        current = None
        if passed:
            # 最近生效的一块（沿轨迹最靠后；同位置取横向更近的）
            current = max(passed, key=lambda x: (x[0], -x[1]))[2]

        if current is not None:
            # 前方有「更低」的限速：提前减速；前方限速更高则等过了牌再提速，
            # 不能提前按高限速跑（否则当前限速区就超速了）。
            lower = [u[2] for u in upcoming if u[2] < current - 1e-6]
            return min(lower) if lower else current

        if upcoming:
            # 还没到任何牌：按前方最近的牌提前限速，避免进区时超速
            return min(upcoming, key=lambda x: x[0])[2]
        return None

    # 没有可用轨迹时，按直线距离最近的限速牌兜底
    return min(signs, key=lambda s: math.hypot(
        s[0].pos_x - pos.x, s[0].pos_y - pos.y))[1]


# ============================ 控制器 ============================
class SingleCarController:
    def __init__(self, cfg: Config | None = None):
        self.cfg = cfg or Config()
        self.state = DriveState.CRUISE
        self.scene_kind = SceneKind.DRIVE
        self._static: SceneStaticData | None = None
        self._stop_enter_used = 0.0     # 进入 STOP 态时的场景已用时间
        self._last_live_scene_name = None
        self._log_counter = 0
        # 跟车调试缓存：日志复用控制步的结果，避免重复计算
        self._follow_front = None
        self._follow_gap: float | None = None
        self._follow_target: float | None = None
        self._emergency_scene = False
        self._speed_limit_scene = False
        self._uturn_scene = False
        self._sequential_scene = False
        self._merge_scene = False
        self._cutout_scene = False
        self._ramp_scene = False
        self._lane_change_scene = False
        self._overtake_scene = False
        # 超车状态机（左侧车道超车）
        self._ot_phase = OvertakePhase.FOLLOW
        self._ot_shift_start_arc = 0.0
        self._ot_shift_from = 0.0
        self._ot_shift_to = 0.0
        self._ot_shift_dist = self.cfg.OVERTAKE_SHIFT_MIN_DIST
        self._ot_front_id: int | None = None
        self._ot_smooth_target: float | None = None
        self._ot_smooth_steer = 0.0
        self._ot_stall_since: float | None = None
        self._ot_last_diag: float | None = None
        # 超车车道几何（运行时从 static.roads 测量，真实地图校准）
        self._lane_index: list = []              # (lane, pts, cum)
        self._lane_by_id: dict = {}
        self._ot_geometry_done = False
        self._ot_ref_path: list[Vector3] = []    # 偏移剖面叠加用的参考轨迹
        self._ot_ref_cum: list[float] = []
        self._ot_base_lane = None
        self._ot_left_lane = None
        self._ot_base_offset = 0.0               # 原车道中心相对参考轨迹偏移
        self._ot_left_offset: float | None = None  # 左车道中心相对参考轨迹偏移
        self._ot_left_target: float | None = None  # 变道目标（内缩后）
        self._ot_final_offset = 0.0              # 终点车道偏移
        self._ot_left_border: float | None = None  # 左边界(中线)相对参考轨迹偏移
        self._ot_right_border: float | None = None  # 右边界(边线)相对参考轨迹偏移
        self._ot_use_lane_path = False           # 推荐轨迹已含变道时改用车道中心线
        self._ot_finish_arc: float | None = None  # 终点在参考轨迹上的弧长
        # 复杂路况超车：多车道索引与目标
        self._cx_geometry_done = False
        self._cx_lanes: list = []       # (offset, lane, pts, cum) 按偏移升序
        self._cx_base_idx = 0
        self._cx_high_idx = 0
        self._cx_final_idx = 0
        self._cx_target_idx = 0
        self._cx_blocker_id: int | None = None
        self._cx_blocker_arc: float | None = None
        self._cx_passed_ids: set[int] = set()
        self._cx_blocked_since: float | None = None
        self._cx_shift_speed_cap: float | None = None
        self._cx_multi_shift = False    # 当前变道是否一次跨多条车道
        self._cx_lane_hold_until_time = 0.0
        self._cx_last_phase = None
        self._cx_phase_since = 0.0
        # 汇入调试缓存
        self._merge_front: tuple[float, float] | None = None
        self._merge_rear: tuple[float, float] | None = None
        # 泊车：坡道自适应油门前馈 + 卡住检测 + 轨迹单调进度（倒车段不跳点）
        self._park_ff = self.cfg.PARK_SLOPE_FEEDFORWARD
        self._park_stall_since: float | None = None
        self._park_traj_idx: int | None = None
        self._park_reverse = False
        self._park_slot_id = None
        self._park_parallel_slot: bool | None = None
        self._park_reverse_latched = False
        self._park_traj_hint_done = False
        self._park_align_wait_since: float | None = None
        self._park_near_log_t: float | None = None
        self._park_avoid_path: list[Vector3] | None = None
        self._park_avoid_slot = None
        self._park_avoid_done = False
        self._park_reverse_entry = False
        self._park_reverse_path_pts: list[Vector3] | None = None
        self._park_reverse_path_slot = None
        self._park_last_throttle = 0.0
        self._park_last_brake = 0.0
        self._lane_last_throttle = 0.0
        self._lane_last_brake = 0.0
        self._park_mode = "-"
        self._park_heading_err = 0.0
        self._park_gap = float("inf")
        # 绿灯禁行：堵塞判定 + 释放防抖
        self._green_block_scene = False
        self._green_blocked = False
        self._green_hold_active = False       # 已开始等待则锁存，避免减速时状态抖动
        self._green_clear_since: float | None = None
        self._last_stop_line_d: float | None = None  # 本帧停止线距离缓存
        self._last_stop_line_road: str | None = None
        self._last_cte = 0.0            # 最近一帧相对推荐轨迹的横向偏差，供日志
        # 在线转向标定：纯追踪的曲率→方向盘增益
        self._steer_gain = self.cfg.PP_STEERING_GAIN
        self._prev_yaw: float | None = None
        self._prev_used_time: float | None = None
        # U 型弯平滑：目标速度/方向盘一阶滤波，抑制曲率离散点和增益抖动
        self._smooth_target: float | None = None
        self._smooth_steer = 0.0
        # 当前生效的限速（m/s），None 表示没有限速牌
        self._speed_limit: float | None = None
        self._warned_speed_sign = False
        self._warned_speed_default = False

    # ---------- 场景初始化与分类 ----------
    def init_scene(self, static: SceneStaticData, msg: SimCarMsg | None = None):
        self._static = static
        names = [s.name for s in static.sub_scenes]
        self.scene_kind = next(
            (kind for n in names
             if (kind := self.classify_scene(n)) is not None),
            SceneKind.DRIVE,
        )
        # 紧急停止 / U 型弯：仅作为运行时 sub_scene_name 缺失时的兜底判断
        self._emergency_scene = any("紧急" in n for n in names)
        self._speed_limit_scene = any("限速" in n for n in names)
        self._uturn_scene = any(self._match_uturn_name(n) for n in names)
        self._sequential_scene = any(
            self._match_sequential_turn_name(n) for n in names)
        self._green_block_scene = any(
            self._match_green_block_name(n) for n in names)
        self._merge_scene = any(self._match_merge_name(n) for n in names)
        self._cutout_scene = any(self._match_cutout_name(n) for n in names)
        self._ramp_scene = any("匝道" in n for n in names)
        self._lane_change_scene = any("变道" in n for n in names)
        self._overtake_scene = any("超车" in n for n in names)
        self._reset_overtake()
        # 左侧车道超车：内嵌几何逻辑，先构建车道索引
        self._build_lane_index(static)
        self._ot_geometry_done = False
        self._cx_geometry_done = False
        self._cx_lanes = []
        print(f"[init] 子场景: {names}")
        print(f"[init] 场景类别: {self.scene_kind.name}")

    def _is_emergency_stop(self, msg: SimCarMsg) -> bool:
        """当前是否为「紧急停止」子场景（运行中会切换子场景，优先看实时名）。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return "紧急" in name
        return self._emergency_scene

    def _is_speed_limit(self, msg: SimCarMsg) -> bool:
        """当前是否为限速行驶场景（实时名优先，静态列表兜底）。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return "限速" in name
        return self._speed_limit_scene

    @staticmethod
    def _match_uturn_name(name: str) -> bool:
        name = "".join((name or "").lower().split())
        return ("u型" in name or "u形" in name or "掉头" in name
                or "u-turn" in name or "uturn" in name)

    def _is_uturn(self, msg: SimCarMsg) -> bool:
        """当前是否为 U 型弯（R=50m，压线一次扣 20 分，宁慢勿压线）。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return self._match_uturn_name(name)
        return self._uturn_scene

    @staticmethod
    def _match_sequential_turn_name(name: str) -> bool:
        name = "".join((name or "").lower().split())
        return "连续转弯" in name or ("连续" in name and "弯" in name)

    def _is_sequential_turns(self, msg: SimCarMsg) -> bool:
        """当前是否为连续转弯（曲率大且左右交替）。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return self._match_sequential_turn_name(name)
        return self._sequential_scene

    @staticmethod
    def _match_merge_name(name: str) -> bool:
        name = "".join((name or "").lower().split())
        return "汇入" in name

    def _is_merge(self, msg: SimCarMsg) -> bool:
        """当前是否为「车辆汇入」。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return self._match_merge_name(name)
        return self._merge_scene

    @staticmethod
    def _match_cutout_name(name: str) -> bool:
        name = "".join((name or "").lower().split())
        return "切出" in name

    def _is_cutout(self, msg: SimCarMsg) -> bool:
        """当前是否为「车辆切出」（驶离原道路，终点不在同一条道路上）。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return self._match_cutout_name(name)
        return self._cutout_scene

    def _is_ramp(self, msg: SimCarMsg) -> bool:
        """当前是否为「匝道行驶」（驶出主路进入匝道）。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return "匝道" in name
        return self._ramp_scene

    def _is_lane_change(self, msg: SimCarMsg) -> bool:
        """当前是否为「车辆变道」（需换到另一条车道）。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return "变道" in name
        return self._lane_change_scene

    def _is_overtake(self, msg: SimCarMsg) -> bool:
        """当前是否为「左侧车道超车」。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return "超车" in name
        return self._overtake_scene

    @staticmethod
    def _match_green_block_name(name: str) -> bool:
        name = "".join((name or "").lower().split())
        return "绿灯禁行" in name or "禁行" in name

    def _is_green_block(self, msg: SimCarMsg) -> bool:
        """当前是否为「绿灯禁行」（绿灯但路口出口堵塞）。"""
        name = msg.scene_status.sub_scene_name
        if name:
            return self._match_green_block_name(name)
        return self._green_block_scene

    def _green_light_too_short(self, msg: SimCarMsg, d: float) -> bool:
        """绿灯/黄灯剩余时间不足且已停在停止线前：等下一轮再走。

        从静止起步通过路口需要几秒，绿灯只剩一点时起步容易在红灯时
        进入路口（违反交通信号 5*v）。只在已基本停住、离停止线很近时
        生效；已经在行驶的车不会为此在线前急停。
        """
        if msg.main_vehicle.speed > 1.0:
            return False
        if d > self.cfg.LIGHT_NEAR_LINE_DIST:
            return False
        light = light_for_road(msg, ego_pos(msg), self._last_stop_line_road)
        if light is None:
            return False
        if light.straight_state not in (TrafficLightState.GREEN,
                                        TrafficLightState.YELLOW):
            return False    # 红灯交给 WAIT_LIGHT
        return light.straight_remaining_time < self.cfg.LIGHT_MIN_CLEAR_TIME

    def _reset_green_hold(self):
        """退出绿灯禁行等待（离开场景 / 已过停止线 / 堵塞解除）。"""
        self._green_blocked = False
        self._green_hold_active = False
        self._green_clear_since = None

    def _green_block_hold(self, msg: SimCarMsg) -> bool:
        """绿灯禁行：是否需要停在停止线前等待。

        与旧实现相比：
        - 等待距离按制动距离自适应（v²/(2a)+余量），高速时不会等到线前
          才重刹，避免车头冲过停止线进入路口；
        - 一旦开始等待就锁存（_green_hold_active），减速过程中阈值收缩
          不会让状态在 CRUISE/GREEN_HOLD 之间来回抖动；
        - 前车走、自车就走：检测到同车道前车沿自车方向前进
          （> GREEN_FOLLOW_TRIGGER）立即放行跟车，不等待堵塞判定和防抖；
        - 堵塞只看队首：队首沿路径速度 > 0.2m/s 就放行、跟着它走，
          只有队首真停住才在停止线前等待；
        - 已越过停止线则不再拦停：停在路口中间才是真正的路口阻塞（20*v）。
        """
        if not self._is_green_block(msg):
            self._reset_green_hold()
            return False
        pos = ego_pos(msg)
        d = self._last_stop_line_d
        if d is None or not math.isfinite(d):
            # 已过停止线或找不到停止线：放行走完路口
            self._reset_green_hold()
            return False

        # 绿灯快结束：已在线前就等下一轮，避免起步后红灯进路口（5*v）
        if self._green_light_too_short(msg, d):
            return True

        # 前车已经在走 → 自车立即跟着走（不等堵塞判定，也不等释放防抖）。
        # 队列起步往往是从极低速蠕动开始，按堵塞阈值判会多等好几秒，
        # 看起来就是「前车走了自车还停着」。
        yaw = ego_yaw_rad(msg)
        front = find_front_vehicle(msg, pos, yaw, self.cfg)
        if front is not None:
            fx, fy = path_forward_axis(pos, yaw, msg.trajectory)
            if front_forward_speed(front, fx, fy) > self.cfg.GREEN_FOLLOW_TRIGGER:
                self._reset_green_hold()
                return False

        now = msg.scene_status.used_time
        speed = max(0.0, msg.main_vehicle.speed)
        hold_dist = min(
            self.cfg.GREEN_HOLD_DIST,
            max(self.cfg.GREEN_HOLD_MIN_DIST,
                speed * speed / (2.0 * self.cfg.A_BRAKE_CMD)
                + self.cfg.GREEN_HOLD_MARGIN),
        )
        # 已经刹不住就别再拦：这时急停只会把车停在路口中间（20*v），
        # 不如保持前进、尽快驶离路口。用「车头到停止线的距离」和满刹车
        # 的 0.8 倍做可行性估计。
        room_to_line = d - self._front_offset(msg)
        can_stop = (speed <= 0.5
                    or room_to_line >= speed * speed
                    / (2.0 * self.cfg.A_FULL_BRAKE * 0.8))
        if green_blocked_ahead(msg, pos, self.cfg, d):
            self._green_blocked = True
            self._green_clear_since = None
            if (self._green_hold_active
                    or (d <= hold_dist and can_stop)):
                self._green_hold_active = True
        elif self._green_blocked:
            # 堵塞车已驶离：防抖期内保持等待，防止队列尾巴一动就往前窜
            if self._green_clear_since is None:
                self._green_clear_since = now
            elif (now - self._green_clear_since
                  >= self.cfg.GREEN_RELEASE_TIME):
                self._reset_green_hold()
        return self._green_hold_active

    def _stop_line_info(self, msg: SimCarMsg) -> tuple[float, str | None]:
        """(自车到路径前方停止线的距离, 停止线所属道路 id)。

        有推荐轨迹时以轨迹求交为准；轨迹存在但找不到前方停止线，
        说明已经越过停止线（或确实没有），此时绝不能退回欧氏最近
        停止线——那可能是一条已经落在车后的停止线，会让自车在路口
        中间误停，反而造成路口阻塞（20*v）。
        """
        info = stop_line_ahead_info(msg.trajectory, self._static,
                                    ego_pos(msg),
                                    self.cfg.GREEN_STOP_RANGE)
        if info is not None:
            return info
        if not msg.trajectory and self._static is not None:
            return nearest_stop_line_dist(self._static, ego_pos(msg)), None
        return float("inf"), None

    def _stop_line_dist(self, msg: SimCarMsg) -> float:
        """自车到路径前方停止线的距离（优先用轨迹与停止线交点）。"""
        return self._stop_line_info(msg)[0]

    @staticmethod
    def _front_offset(msg: SimCarMsg) -> float:
        """车头相对位姿参考点的纵向距离估计。

        GNSS 位姿一般在车辆中心或后轴，取 0.6 倍车长做折中：按
        「车头距停止线 1.5m」停车时，无论位姿参考点在哪，车头实际
        距离都能落在规则要求的 0-3m 内。
        """
        length = getattr(msg.main_vehicle, "length", None) or 4.5
        return max(float(length), 2.0) * 0.6

    def _can_stop_before_line(self, msg: SimCarMsg, d: float) -> bool:
        """按 ≤5m/s² 的舒适减速度，能否在停止线前把车停住。

        用于黄灯判断：能停就停（避免闯红灯 5*v），停不住就继续通过，
        不在线前硬刹。
        """
        speed = max(0.0, msg.main_vehicle.speed)
        room = d - self._front_offset(msg)
        return room >= speed * speed / (2.0 * self.cfg.MAX_ACCEL) + 1.0

    def _stop_line_stop_dist(self, msg: SimCarMsg) -> float:
        """停车时位姿参考点应距离停止线的距离（车头留 STOP_FRONT_GAP）。

        目标车头距离限制在规则要求的 0-3m 内，配置写错也不会越界。
        """
        front_gap = min(max(self.cfg.STOP_FRONT_GAP, 0.5),
                        max(self.cfg.STOP_LINE_RANGE - 0.5, 0.5))
        return self._front_offset(msg) + front_gap

    def _stop_line_room(self, msg: SimCarMsg, d: float) -> float:
        """停止线前可用的减速距离：取停止线和「排队前车」中更近的一个。

        红灯/绿灯禁行等待时前车可能已经停在停止线前，不能只盯停止线，
        否则会追尾——触碰对手车按 5*v 扣分。
        """
        room = max(d - self._stop_line_stop_dist(msg), 0.0)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        front = find_front_vehicle(msg, pos, yaw, self.cfg)
        if front is not None:
            gap = math.hypot(front.pos_x - pos.x, front.pos_y - pos.y)
            front_speed = math.hypot(front.vel_x, front.vel_y)
            if front_speed < 2.0:      # 只把停住/蠕行的前车当约束
                front_len = getattr(front, "length", None) or 4.5
                safe = (self._front_offset(msg)
                        + float(front_len) / 2.0 + 2.0)
                room = min(room, max(gap - safe, 0.0))
        return room

    def _approach_speed(self, room: float) -> float:
        """按可用制动距离给接近速度，避免到线前才重刹。"""
        return min(self.cfg.TARGET_SPEED,
                   max(1.0, math.sqrt(2.0 * self.cfg.A_BRAKE_CMD
                                      * max(room, 0.0))))

    def _apply_stop_line_control(self, msg: SimCarMsg, vc: VehicleControl,
                                 d: float):
        """停止线前接近控制：跟踪按制动距离算出的速度曲线。

        旧的 speed_control 制动偏软（误差 6m/s 只给 0.6 制动），从 15m/s
        进入等待时到线前刹不住；这里直接按超速量给制动，保证贴住减速曲线。

        减速度分两档（对应评分规则）：
        - 常规只需 ≤5m/s²：制动行程限幅，保住「加速度 |a|≤5 加 10 分」；
        - 按当前车速需要 >5m/s² 才停得住：说明已经晚了，满刹保安全，
          避免冲过停止线（红灯停车位置 -20 / 绿灯驶入堵塞路口 20*v）。
        """
        room = self._stop_line_room(msg, d)
        speed = max(0.0, msg.main_vehicle.speed)
        if room <= 0.05:
            vc.throttle, vc.brake = 0.0, 1.0
            return
        need = speed * speed / (2.0 * room)   # 在 room 内停住所需减速度
        if need > self.cfg.MAX_ACCEL:
            vc.throttle = 0.0
            vc.brake = min(1.0, need / self.cfg.A_FULL_BRAKE + 0.1)
            return
        target = self._approach_speed(room)
        err = speed - target
        if err > 0.2:
            vc.throttle = 0.0
            vc.brake = limit_brake(min(1.0, 0.15 + 0.3 * err), self.cfg)
        elif err < -0.2:
            vc.throttle = min(1.0, 0.2 * -err)
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = 0.0

    def _update_steer_gain(self, msg: SimCarMsg):
        """在线辨识「方向盘 → 曲率」增益。

        纯追踪把曲率指令乘以 PP_STEERING_GAIN 转成方向盘，这个常数与车型
        强相关：标定偏小会切内、偏大会在弯里持续外抛，稳定压线。这里用
        上一帧的实际航向变化率反算曲率 κ，由 C = -steering/κ 平滑修正。
        只在有一定转向量/曲率的弯道更新，直道和小转向不参与辨识。
        """
        t = msg.scene_status.used_time
        yaw = ego_yaw_rad(msg)
        v = msg.main_vehicle.speed
        prev_t, prev_yaw = self._prev_used_time, self._prev_yaw
        self._prev_used_time, self._prev_yaw = t, yaw
        if prev_t is None or prev_yaw is None or v < 5.0:
            return
        dt = t - prev_t
        if not 0.01 <= dt <= 0.2:
            return
        kappa = norm_angle(yaw - prev_yaw) / (v * dt)
        steer = msg.main_vehicle.steering
        if abs(kappa) < 0.005 or abs(steer) < 0.05 or abs(steer) > 0.9:
            return
        # 必须处于稳态：实测曲率要和推荐轨迹在当前点的曲率一致。
        # 急弯/入弯出弯的过渡段曲率滞后于方向盘，观测会系统性高估 C，
        # 会把连续转弯/直角转弯的增益带偏。
        if msg.trajectory:
            idx = closest_point_index(msg.trajectory, ego_pos(msg))
            path_curv = curvature_at(msg.trajectory, idx)
            if path_curv > 0.04 or abs(abs(kappa) - path_curv) > 0.01:
                return
        c_obs = -steer / kappa
        if not self.cfg.STEER_GAIN_MIN <= c_obs <= self.cfg.STEER_GAIN_MAX:
            return
        alpha = self.cfg.STEER_GAIN_ALPHA
        self._steer_gain += alpha * (c_obs - self._steer_gain)
        self._steer_gain = min(self.cfg.STEER_GAIN_MAX,
                               max(self.cfg.STEER_GAIN_MIN,
                                   self._steer_gain))

    @staticmethod
    def classify_scene(name: str) -> SceneKind | None:
        for key, kind in SCENE_HINTS.items():
            if key in name:
                return kind
        return None

    # ---------- 每帧决策入口 ----------
    def decide(self, msg: SimCarMsg) -> VehicleControl:
        self._update_state(msg)
        self._update_steer_gain(msg)
        vc = self._dispatch(msg)

        # 限速硬保护：实际车速接近/超过限速值就立即压刹车。
        # 超速按 20*(v_max-v_limit) 扣分，代价远大于一次稍大的减速度。
        self._current_speed_limit(msg)
        if self._speed_limit is not None:
            # 用仪表车速与 GNSS 速度的较大值，防止某一数据源滞后导致漏判超速
            speed_now = max(
                abs(msg.main_vehicle.speed),
                math.hypot(msg.pose_gnss.vel_x, msg.pose_gnss.vel_y))
            hard_line = max(0.2, self._speed_limit
                            - self.cfg.SPEED_LIMIT_HARD_MARGIN)
            if speed_now > hard_line:
                over = speed_now - hard_line
                vc.throttle = 0.0
                vc.brake = max(vc.brake, min(1.0, 0.6 + 0.8 * over))

        # 限速牌存在但解析失败时提示一次，方便确认 extra_info 格式
        if not self._warned_speed_sign:
            for ob in msg.obstacles:
                if (ob.type == ObstacleType.SPEED_LIMIT_SIGN
                        and parse_speed_limit(ob) is None):
                    print(f"[限速] 无法解析限速牌: extra_info={ob.extra_info!r}")
                    self._warned_speed_sign = True
                    break

        # 每 20 帧打印一次状态，方便调试
        self._log_counter += 1
        if self._log_counter % 20 == 0:
            if msg.trajectory:
                self._last_cte = cross_track_error(
                    msg.trajectory, ego_pos(msg))[0]
            extra = ""
            if self.state == DriveState.STOP:
                t = self._target_point(msg)
                if t is not None:
                    extra = (f" | target=({t.x:.1f},{t.y:.1f}) "
                             f"d={distance_2d(ego_pos(msg), t):.1f}m")
                else:
                    extra = " | target=None"
            elif self.state == DriveState.FOLLOW:
                if self._follow_front is None:
                    extra = " | front=None"
                else:
                    extra = (f" | front=#{self._follow_front.id}"
                             f" gap={self._follow_gap:.1f}m"
                             f" v_target={self._follow_target:.1f}")
            elif self.state == DriveState.GREEN_HOLD:
                d = self._last_stop_line_d
                if d is None:
                    d = self._stop_line_dist(msg)
                extra = (f" | front={d - self._front_offset(msg):.1f}m"
                         f" stopline={d:.1f}m"
                         f" blocked={self._green_blocked}")
            elif self.state == DriveState.WAIT_LIGHT:
                d = self._last_stop_line_d
                if d is None:
                    d = self._stop_line_dist(msg)
                extra = (f" | front={d - self._front_offset(msg):.1f}m"
                         f" stopline={d:.1f}m")
            elif self.state == DriveState.MERGE:
                front_gap = ("-" if self._merge_front is None
                             else f"{self._merge_front[0]:.1f}")
                rear_gap = ("-" if self._merge_rear is None
                            else f"{self._merge_rear[0]:.1f}")
                extra = f" | front_gap={front_gap} rear_gap={rear_gap}"
            elif (self.state == DriveState.CRUISE
                  and self._speed_limit is not None):
                extra = f" | lim={self._speed_limit * 3.6:.0f}km/h"
            elif self.state == DriveState.OVERTAKE:
                if self._ot_ref_path:
                    idx = closest_point_index(
                        self._ot_ref_path, ego_pos(msg))
                    lane_off = self._ot_offset_at(self._ot_ref_cum[idx])
                    cte_now = cross_track_error(
                        self._ot_ref_path, ego_pos(msg))[0]
                else:
                    lane_off = cte_now = 0.0
                extra = (f" | phase={self._ot_phase.name}"
                         f" off_now={cte_now:+.2f}"
                         f" target={lane_off:+.2f}"
                         f" steer={vc.steering:+.2f}")
            elif self.state == DriveState.COMPLEX_OVERTAKE:
                if self._ot_ref_path:
                    idx = closest_point_index(
                        self._ot_ref_path, ego_pos(msg))
                    lane_off = self._ot_offset_at(
                        self._ot_ref_cum[idx])
                else:
                    lane_off = 0.0
                extra = (f" | phase={self._ot_phase.name}"
                         f" lane={self._cx_target_idx}/{self._cx_high_idx}"
                         f" lane_off={lane_off:+.2f}"
                         f" steer={vc.steering:+.2f}")
            elif self.state == DriveState.PARK:
                t, _ = self._park_target(msg)
                if t is not None:
                    extra = (f" | park_d={distance_2d(ego_pos(msg), t):.1f}m"
                             f" mode={self._park_mode}"
                             f" rev={self._park_reverse}"
                             f" herr={math.degrees(self._park_heading_err):+.0f}"
                             f"deg gap={self._park_gap:.2f}m"
                             f" ff={self._park_ff:.2f}"
                             f" t=({t.x:.1f},{t.y:.1f})")
            print(f"[{self.state.name}] speed={msg.main_vehicle.speed:.2f} "
                  f"off={self._last_cte:+.2f}m "
                  f"cf={self._steer_gain:.1f} "
                  f"used={msg.scene_status.used_time:.1f}s "
                  f"scene={msg.scene_status.sub_scene_name}{extra}")
        return vc

    # ---------- 状态切换 ----------
    def _update_state(self, msg: SimCarMsg):
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._last_stop_line_d = None

        # 场景内会依次切换子场景：实时名称能识别时以它为准，
        # 避免静态列表里排在前面的子场景名把整场类别定死。
        name = msg.scene_status.sub_scene_name
        kind = self.classify_scene(name) if name else None
        if kind is not None:
            self.scene_kind = kind
        if name != self._last_live_scene_name:
            self._last_live_scene_name = name
            print(f"[场景] 实时子场景='{name}' 类别={self.scene_kind.name}")

        # 停止线信息：红灯停车/绿灯禁行共用，并用于把信号灯关联到自车道路
        d, road_id = self._stop_line_info(msg)
        self._last_stop_line_d = d
        self._last_stop_line_road = road_id

        # 优先级 1：红灯 + 接近停止线 → 停车等待
        own_light = (light_for_road(msg, pos, road_id)
                     if road_id is not None else None)
        if own_light is not None:
            light_state = own_light.straight_state
            if light_state == TrafficLightState.RED:
                # 自车道路红灯：提前减速，保证停在停止线前 0-3m
                if d < self.cfg.LIGHT_STOP_DIST_ROAD:
                    self.state = DriveState.WAIT_LIGHT
                    return
            elif light_state == TrafficLightState.YELLOW:
                # 黄灯：能平稳停住就停（闯红灯 5*v 比舒适性优先），
                # 停不住就继续通过，避免在停止线前硬刹冲进路口
                if (d < self.cfg.LIGHT_STOP_DIST_ROAD
                        and self._can_stop_before_line(msg, d)):
                    self.state = DriveState.WAIT_LIGHT
                    return
            # 自车灯是绿：交叉方向的红灯一律忽略，避免绿灯误停
        else:
            # 匹配不到自车灯时退回保守距离，只认近距离红灯
            light = relevant_red_light(msg, pos, yaw, self.cfg, None,
                                       self.cfg.LIGHT_STOP_DIST)
            if light is not None and d < self.cfg.LIGHT_STOP_DIST:
                self.state = DriveState.WAIT_LIGHT
                return

        # 优先级 2：绿灯禁行 —— 绿灯但路口出口堵塞，停在停止线前等待
        if self._green_block_hold(msg):
            self.state = DriveState.GREEN_HOLD
            return

        # 优先级 3：场景分类
        if self.scene_kind == SceneKind.STOP:
            self.state = DriveState.STOP
        elif self.scene_kind == SceneKind.FOLLOW:
            self.state = DriveState.FOLLOW
        elif self.scene_kind == SceneKind.MERGE:
            self.state = DriveState.MERGE
        elif self.scene_kind == SceneKind.CUTOUT:
            self.state = DriveState.CUTOUT
        elif self.scene_kind == SceneKind.LANE_CHANGE:
            self.state = DriveState.LANE_CHANGE
        elif self.scene_kind == SceneKind.OVERTAKE:
            self.state = DriveState.OVERTAKE
        elif self.scene_kind == SceneKind.COMPLEX_OVERTAKE:
            self.state = DriveState.COMPLEX_OVERTAKE
        elif self.scene_kind == SceneKind.PARK:
            self.state = DriveState.PARK
        else:
            self.state = DriveState.CRUISE

        if self.state != DriveState.PARK:
            self._park_traj_idx = None
            self._park_reverse_path_pts = None
            self._park_reverse_path_slot = None
        if self.state not in (DriveState.OVERTAKE,
                              DriveState.COMPLEX_OVERTAKE):
            # 离开超车状态就复位超车相位，避免跨场景沿用
            self._reset_overtake()

    # ---------- 分派 ----------
    def _dispatch(self, msg: SimCarMsg) -> VehicleControl:
        match self.state:
            case DriveState.CRUISE:
                return self._control_cruise(msg)
            case DriveState.STOP:
                return self._control_stop(msg)
            case DriveState.FOLLOW:
                return self._control_follow(msg)
            case DriveState.WAIT_LIGHT:
                return self._control_wait_light(msg)
            case DriveState.GREEN_HOLD:
                return self._control_green_hold(msg)
            case DriveState.MERGE:
                return self._control_merge(msg)
            case DriveState.CUTOUT:
                return self._control_cutout(msg)
            case DriveState.LANE_CHANGE:
                return self._control_lane_change(msg)
            case DriveState.OVERTAKE:
                return self._control_overtake(msg)
            case DriveState.COMPLEX_OVERTAKE:
                return self._control_complex_overtake(msg)
            case DriveState.PARK:
                return self._control_park(msg)
        return self._control_cruise(msg)

    # ---------- 各状态实现 ----------
    def _target_point(self, msg: SimCarMsg) -> Vector3 | None:
        """停车/巡航的目标点：优先当前子场景终点，其次推荐轨迹末端。"""
        ep = msg.scene_status.end_point
        if ep is not None:
            return ep
        if msg.trajectory:
            return msg.trajectory[-1]
        return None

    @staticmethod
    def _scene_name_speed_limit(msg: SimCarMsg) -> float | None:
        """子场景名里 "限速XX" 形式的限速兜底（km/h → m/s）。"""
        name = msg.scene_status.sub_scene_name or ""
        # 只认紧跟在“限速”后面的数字，避免把场景编号（如“连续场景5”）当限速
        m = re.search(r"限速\s*([0-9]+(?:\.[0-9]+)?)", name)
        if m is None:
            return None
        try:
            kmh = float(m.group(1))
        except ValueError:
            return None
        if not 5.0 <= kmh <= 200.0:     # 过滤异常值
            return None
        return kmh / 3.6

    def _current_speed_limit(self, msg: SimCarMsg) -> float | None:
        """当前限速：限速牌 → 子场景名数字 → 限速场景保守兜底 → 默认 60。"""
        limit = speed_limit_for_ego(msg, ego_pos(msg), self.cfg)
        if limit is None:
            limit = self._scene_name_speed_limit(msg)
        if limit is None and self._is_speed_limit(msg):
            # 限速场景但找不到牌子：按保守限速跑，避免 20*(v-v_limit) 重罚。
            # 宁可慢一点（200s 内基本都够），也不要吃超速扣分。
            limit = self.cfg.SPEED_LIMIT_FALLBACK_KMH / 3.6
            if not self._warned_speed_default:
                print(f"[限速] 未找到限速牌，按 "
                      f"{self.cfg.SPEED_LIMIT_FALLBACK_KMH:.0f}km/h 保守行驶")
                self._warned_speed_default = True
        if limit is None:
            # 通用规则：未特别指定限速的题目默认 60km/h
            limit = self.cfg.DEFAULT_SPEED_LIMIT_KMH / 3.6
        if self._is_speed_limit(msg):
            # 本题实测限速 20km/h：即使牌值解析成更高的数（可能是相邻
            # 车道的牌），也按 20km/h 封顶，保证不超速。
            limit = min(limit, self.cfg.SPEED_LIMIT_FALLBACK_KMH / 3.6)
        self._speed_limit = limit
        return limit

    def _speed_limited(self, msg: SimCarMsg, target: float) -> float:
        """按限速牌给目标速度封顶（只降不升，超速按 20*(v-v_limit) 扣分）。"""
        limit = self._current_speed_limit(msg)
        if limit is None:
            return target
        return min(target, max(0.5, limit - self.cfg.SPEED_LIMIT_MARGIN))

    def _cruise_target_speed(self, msg: SimCarMsg) -> float:
        """根据前方曲率与制动距离动态限速；U 型弯用更低的横向加速度。"""
        traj = msg.trajectory
        if not traj:
            return self._speed_limited(msg, self.cfg.TARGET_SPEED)
        idx = closest_point_index(traj, ego_pos(msg))
        speed = max(0.0, msg.main_vehicle.speed)

        # 前瞻至少要覆盖从当前车速刹到弯道限速的距离，否则会在弯口才发现弯
        max_arc = max(
            self.cfg.CURVE_LOOKAHEAD,
            speed * speed / (2.0 * self.cfg.A_BRAKE_CMD)
            + self.cfg.CURVE_BRAKE_MARGIN,
        )
        sequential = self._is_sequential_turns(msg)
        if self._is_uturn(msg):
            lat_accel = self.cfg.UTURN_LAT_ACCEL
        elif sequential:
            lat_accel = self.cfg.SEQUENTIAL_TURN_LAT_ACCEL
        elif self._is_merge(msg):
            lat_accel = self.cfg.MERGE_LAT_ACCEL
        elif self._is_cutout(msg):
            # 切出段通常贴着实线/导流线，用更低的横向加速度，宁慢勿压线
            lat_accel = self.cfg.CUTOUT_LAT_ACCEL
        elif self._is_ramp(msg):
            # 匝道弯道半径小、贴着边线，用更低的横向加速度提前减速
            lat_accel = self.cfg.RAMP_LAT_ACCEL
        elif self._is_lane_change(msg):
            # 变道段横向运动更平顺，避免急打方向压线
            lat_accel = self.cfg.LANE_LAT_ACCEL
        elif self._is_overtake(msg):
            # 超车变道同样用更保守的横向加速度，避免压线
            lat_accel = self.cfg.OVERTAKE_LAT_ACCEL
        else:
            lat_accel = self.cfg.LAT_ACCEL_LIMIT
        limit = curve_speed_limit(traj, idx, lat_accel,
                                  self.cfg.A_BRAKE_CMD, max_arc)

        # 连续转弯：刚出弯且前方不远处还有弯时不允许加速，保持弯道限速，
        # 避免「出弯加速→再急刹入弯」把车身甩来甩去、压线。
        # 只对弯与弯之间生效；进第一个弯前仍按制动距离正常提前减速。
        if sequential and curvature_behind(
                traj, idx, self.cfg.SEQUENTIAL_HOLD_DIST) > 0.005:
            hold = curve_speed_limit(traj, idx, lat_accel, 0.0,
                                     self.cfg.SEQUENTIAL_HOLD_DIST)
            limit = min(limit, hold)
        return self._speed_limited(msg, min(self.cfg.TARGET_SPEED, limit))

    def _green_pass_speed(self, msg: SimCarMsg, target: float) -> float:
        """绿灯禁行放行后，按安全时距限制通过路口的车速。

        堵塞消失后状态会切回 CRUISE，而巡航本身不跟车：出口队列只是从
        静止变成慢速蠕动时自车会按 15m/s 冲进路口，队列一停就追尾（5*v），
        或者被迫停在路口中间（20*v）。这里用「期望时距 + 运动学安全限速」
        兜住，保证放行后也是跟前车走，而不是盲目加速。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        front = find_front_vehicle(msg, pos, yaw, self.cfg)
        if front is None:
            return target
        gap = math.hypot(front.pos_x - pos.x, front.pos_y - pos.y)
        if gap <= self.cfg.GREEN_SAFE_GAP:
            return 0.0
        fx, fy = path_forward_axis(pos, yaw, msg.trajectory)
        front_v = front_forward_speed(front, fx, fy)
        ego_v = max(0.0, msg.main_vehicle.speed)
        desired_gap = (self.cfg.GREEN_SAFE_GAP
                       + self.cfg.GREEN_SAFE_TIME * ego_v)
        follow = front_v + self.cfg.GREEN_SAFE_GAIN * (gap - desired_gap)
        # 前车在慢速蠕动时，接近速度差要有上限：否则会为了追间距冲到高速，
        # 队列一停就要重刹（甚至追尾 5*v）。
        follow = min(follow, front_v + self.cfg.GREEN_FOLLOW_CLOSING)
        safe = math.sqrt(front_v * front_v
                         + 2.0 * self.cfg.GREEN_SAFE_DECEL
                         * max(gap - self.cfg.GREEN_SAFE_GAP, 0.0))
        return min(target, max(0.0, follow), safe)

    def _steer_trajectory(self, msg: SimCarMsg) -> list[Vector3]:
        """用于转向的参考轨迹。

        推荐轨迹缺失/不足两点时退回静态路线，避免终点附近没有参考时
        方向盘直接回 0、车顺着惯性开出车道。
        """
        if len(msg.trajectory) >= 2:
            return msg.trajectory
        if self._static is not None and len(self._static.route) >= 2:
            return self._static.route
        return msg.trajectory

    def _control_cruise(self, msg: SimCarMsg) -> VehicleControl:
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        target = self._cruise_target_speed(msg)
        steer_traj = self._steer_trajectory(msg)
        if self._is_green_block(msg):
            # 绿灯禁行场景：放行进入路口后仍有跟车安全约束
            target = self._green_pass_speed(msg, target)

        # U 型弯/连续转弯：曲率是离散点算出来的，限速目标会小幅跳动，直接
        # 进速度环会让油门/刹车来回切、车一顿一顿的。这里对目标速度做一阶
        # 平滑。连续转弯左右交替，系数取得比 U 型弯略高，避免换向滞后。
        uturn = self._is_uturn(msg)
        sequential = self._is_sequential_turns(msg)
        ramp = self._is_ramp(msg)
        smooth = uturn or sequential or ramp
        if smooth:
            if self._smooth_target is None:
                self._smooth_target = target
            if uturn:
                alpha_t = self.cfg.UTURN_TARGET_ALPHA
            elif sequential:
                alpha_t = self.cfg.SEQUENTIAL_TARGET_ALPHA
            else:
                alpha_t = self.cfg.RAMP_TARGET_ALPHA
            self._smooth_target += alpha_t * (target - self._smooth_target)
            target = self._smooth_target
        else:
            self._smooth_target = target

        # 用无前馈的速度环：旧 speed_control 的 +0.2 前馈会让实际车速
        # 稳定高出目标约 1m/s，弯道限速和 U 型弯都会因此超速。
        vc.throttle, vc.brake = tracking_speed_control(
            msg.main_vehicle.speed, target, self.cfg)

        steer = steering_control(
            ego_pos(msg), ego_yaw_rad(msg), msg.main_vehicle.speed,
            steer_traj, self.cfg, self._steer_gain)
        if smooth and len(steer_traj) >= 2:
            # 横向偏差直接反馈：窄弯里纯追踪的增益标定可能不准，会系统性
            # 切内/外抛（压线扣 20 分）。再加上方向盘一阶平滑。
            cte, _ = cross_track_error(steer_traj, ego_pos(msg))
            if uturn:
                gain, cap = (self.cfg.UTURN_CTE_GAIN,
                             self.cfg.UTURN_CTE_MAX)
                alpha_s = self.cfg.UTURN_STEER_ALPHA
            elif sequential:
                gain, cap = (self.cfg.SEQUENTIAL_CTE_GAIN,
                             self.cfg.SEQUENTIAL_CTE_MAX)
                alpha_s = self.cfg.SEQUENTIAL_STEER_ALPHA
            else:
                gain, cap = (self.cfg.RAMP_CTE_GAIN,
                             self.cfg.RAMP_CTE_MAX)
                alpha_s = self.cfg.RAMP_STEER_ALPHA
            corr = max(-cap, min(cap, gain * cte))
            steer = max(-1.0, min(1.0, steer + corr))
            self._smooth_steer += alpha_s * (steer - self._smooth_steer)
            steer = self._smooth_steer
        else:
            self._smooth_steer = steer
        vc.steering = steer

        if ramp:
            # 按前方路径偏转方向打转向灯（规范动作，不影响计分）
            direction = self._merge_direction(msg, self.cfg.RAMP_BLINK_DIST)
            vc.left_blinker_on = direction > 0
            vc.right_blinker_on = direction < 0
        return vc

    def _control_stop(self, msg: SimCarMsg) -> VehicleControl:
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        target = self._target_point(msg)
        if target is None:
            vc.brake = 1.0
            return vc

        d = distance_2d(pos, target)
        if d > self.cfg.STOP_REACH_DIST:
            # 接近阶段：低速接近，速度随距离收敛
            approach_speed = max(3.0, min(self.cfg.TARGET_SPEED, d * 1.0))
            vc.throttle, vc.brake = speed_control(
                msg.main_vehicle.speed, approach_speed, self.cfg)
            vc.steering = steering_control(
                pos, ego_yaw_rad(msg), msg.main_vehicle.speed,
                self._steer_trajectory(msg), self.cfg, self._steer_gain)
        else:
            # 刹停并保持（平台判定速度/加速度为 0 且保持 5s）
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
        return vc

    def _control_follow(self, msg: SimCarMsg) -> VehicleControl:
        """跟随前车保持间距；前车停则跟停（覆盖「车辆跟随」和「紧急停止」）。

        控制分三层，优先级从高到低：
            1. 硬地板      —— 间距到规则线，直接全力制动
            2. 停稳保持    —— 前车已停且间距到位，刹停保持（紧急停止要求 5m±0.2m）
            3. 间距 P 闭环 —— 用前车速度 + 间距误差给目标速度，再乘运动学安全限速
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ego_speed = max(0.0, msg.main_vehicle.speed)
        emergency = self._is_emergency_stop(msg)

        # 紧急停止场景把行人/非机动车也算作目标
        front = find_front_vehicle(msg, pos, yaw, self.cfg,
                                   include_pedestrians=emergency)
        self._follow_front = front
        self._follow_gap = None
        self._follow_target = None
        vc.steering = steering_control(pos, yaw, ego_speed,
                                       self._steer_trajectory(msg), self.cfg,
                                       self._steer_gain)

        # 未检测到目标
        if front is None:
            if emergency:
                # 紧急场景目标暂未出现：低速前进搜索，不能按巡航冲出去
                self._follow_target = 3.0
                vc.throttle, vc.brake = tracking_speed_control(
                    ego_speed, 3.0, self.cfg)
                return vc
            return self._control_cruise(msg)

        # 规则以「中心点间距」为准（紧急停止「距前车中心点 5 米」）
        gap = math.hypot(front.pos_x - pos.x, front.pos_y - pos.y)
        fx, fy = path_forward_axis(pos, yaw, msg.trajectory)
        front_v = front_forward_speed(front, fx, fy)
        target_gap = (self.cfg.FOLLOW_STOP_GAP if emergency
                      else self.cfg.FOLLOW_TARGET_GAP)
        floor_gap = (self.cfg.FOLLOW_STOP_GAP if emergency
                     else self.cfg.FOLLOW_HARD_FLOOR)
        self._follow_gap = gap

        # 1) 硬地板：已到规则线，或正在以不安全速度贴近硬地板 → 全力制动
        if gap <= self.cfg.FOLLOW_GAP or (
                gap <= floor_gap and ego_speed > front_v + 0.3):
            self._follow_target = 0.0
            vc.throttle, vc.brake = 0.0, 1.0
            return vc

        # 2) 前车已停且间距到位 → 刹停保持，避免低速来回蠕行
        if (front_v < self.cfg.FOLLOW_STOP_SPEED
                and gap <= target_gap + self.cfg.FOLLOW_STOP_TOL):
            self._follow_target = 0.0
            vc.throttle, vc.brake = 0.0, 1.0
            return vc

        # 3) 间距 P 闭环：gap 收敛到 target_gap 时与前车同速
        desired = front_v + self.cfg.FOLLOW_GAIN * (gap - target_gap)
        desired = max(0.0, min(self._cruise_target_speed(msg), desired))

        # 运动学安全限速：保证以 FOLLOW_SAFETY_DECEL 能在硬地板前
        # 把速度降到前车速度，避免「误差够大时已经刹不住」
        margin = max(gap - floor_gap, 0.0)
        v_safe = math.sqrt(front_v * front_v
                           + 2.0 * self.cfg.FOLLOW_SAFETY_DECEL * margin)
        target_speed = min(desired, v_safe)
        self._follow_target = target_speed

        vc.throttle, vc.brake = tracking_speed_control(
            ego_speed, target_speed, self.cfg)
        return vc

    def _merge_direction(self, msg: SimCarMsg, horizon: float = 15.0) -> int:
        """路径偏转方向：+1 向左 / -1 向右 / 0 直行，用于打转向灯。"""
        traj = msg.trajectory
        if len(traj) < 3:
            return 0
        cum = arc_lengths(traj)
        idx = closest_point_index(traj, ego_pos(msg))
        j = idx
        while j + 1 < len(traj) and cum[j] - cum[idx] < horizon:
            j += 1
        a = traj[max(idx - 1, 0)]
        b = traj[min(idx + 1, len(traj) - 1)]
        c = traj[max(j - 1, 0)]
        d = traj[min(j + 1, len(traj) - 1)]
        t1x, t1y = b.x - a.x, b.y - a.y
        t2x, t2y = d.x - c.x, d.y - c.y
        if math.hypot(t1x, t1y) < 1e-6 or math.hypot(t2x, t2y) < 1e-6:
            return 0
        delta = norm_angle(math.atan2(t2y, t2x) - math.atan2(t1y, t1x))
        if delta > 0.04:
            return 1
        if delta < -0.04:
            return -1
        return 0

    def _control_merge(self, msg: SimCarMsg) -> VehicleControl:
        """车辆汇入：沿推荐轨迹汇入目标道路，目标车道有冲突车时让行。

        判据都用「障碍物到推荐轨迹的投影」：
            - 前方目标车道上的车  → 按间距跟速/停车，避免汇入时追尾；
            - 后方来车快速接近    → 降速让行，不抢道汇入；
            - 无冲突              → 正常按曲率/限速巡航。
        同时根据轨迹前方 15m 的偏转方向打转向灯。
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ego_speed = max(0.0, msg.main_vehicle.speed)
        target = self._cruise_target_speed(msg)
        front, rear = merge_path_targets(msg, pos, self.cfg)
        self._merge_front = front
        self._merge_rear = rear

        hard_brake = False
        if front is not None:
            gap, front_speed = front
            if gap <= self.cfg.MERGE_HARD_GAP:
                hard_brake = True
            elif (front_speed < self.cfg.FOLLOW_STOP_SPEED
                  and gap <= self.cfg.MERGE_GAP):
                # 前车已停且间距到位：停在目标间距，不再往前蹭
                hard_brake = True
            else:
                desired = (front_speed
                           + self.cfg.FOLLOW_GAIN * (gap - self.cfg.MERGE_GAP))
                desired = max(0.0, min(target, desired))
                v_safe = math.sqrt(
                    front_speed * front_speed
                    + 2.0 * self.cfg.MERGE_SAFETY_DECEL
                    * max(gap - self.cfg.MERGE_HARD_GAP, 0.0))
                target = min(desired, v_safe)

        if rear is not None:
            gap, rear_speed = rear
            closing = rear_speed - ego_speed
            need_yield = (
                (gap < self.cfg.MERGE_REAR_MIN_GAP
                 and rear_speed >= ego_speed - 0.5)
                or (closing > 0.5
                    and gap / closing < self.cfg.MERGE_REAR_HEADWAY)
            )
            if need_yield:
                target = min(target, self.cfg.MERGE_YIELD_SPEED)

        if hard_brake:
            vc.throttle, vc.brake = 0.0, 1.0
        else:
            vc.throttle, vc.brake = tracking_speed_control(
                ego_speed, target, self.cfg)
        vc.steering = steering_control(pos, yaw, ego_speed, msg.trajectory,
                                       self.cfg, self._steer_gain)

        direction = self._merge_direction(msg)
        vc.left_blinker_on = direction > 0
        vc.right_blinker_on = direction < 0
        return vc

    def _control_cutout(self, msg: SimCarMsg) -> VehicleControl:
        """车辆切出：沿推荐轨迹驶离原道路，进入另一条道路。

        评分只有压线 -20，所以策略是「稳、准、提前减速」：
        - 切出段用更低的横向加速度（CUTOUT_LAT_ACCEL），避免高速外抛压线；
        - 相对推荐轨迹的横向偏差偏大时主动降速，给纯追踪留出回正距离；
        - 按前方路径的偏转方向打转向灯（规范动作，不影响评分）；
        - 「到达同一车道终点」不视为完成，必须沿推荐轨迹切到目标道路的
          蓝色检查点，场景由平台判定结束，这里不提前停车。
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        target = self._cruise_target_speed(msg)

        # 横向偏差大 → 降速回正：切出段常常贴着实线/导流线，宁可慢一点
        cte, _ = (cross_track_error(msg.trajectory, pos)
                  if len(msg.trajectory) >= 2 else (0.0, 0))
        if abs(cte) > self.cfg.CUTOUT_LAT_SLOW:
            target = min(target, self.cfg.CUTOUT_SLOW_SPEED)

        vc.throttle, vc.brake = tracking_speed_control(speed, target, self.cfg)
        vc.steering = steering_control(pos, yaw, speed, msg.trajectory,
                                       self.cfg, self._steer_gain)

        direction = self._merge_direction(msg, self.cfg.CUTOUT_BLINK_DIST)
        vc.left_blinker_on = direction > 0
        vc.right_blinker_on = direction < 0
        return vc

    def _lane_pedals(self, throttle: float, brake: float):
        """变道踏板限幅 + 每帧斜率限制，保证 |a|≤5m/s² 的加分。"""
        throttle = min(max(throttle, 0.0), self.cfg.LANE_THROTTLE_CAP)
        brake = min(max(brake, 0.0), self.cfg.LANE_BRAKE_CAP)
        slew = self.cfg.LANE_PEDAL_SLEW
        throttle = max(self._lane_last_throttle - slew,
                       min(self._lane_last_throttle + slew, throttle))
        brake = max(self._lane_last_brake - slew,
                    min(self._lane_last_brake + slew, brake))
        self._lane_last_throttle, self._lane_last_brake = throttle, brake
        return throttle, brake

    def _control_lane_change(self, msg: SimCarMsg) -> VehicleControl:
        """车辆变道：沿推荐轨迹平滑换到目标车道，提前打灯。

        本题允许碰撞障碍物（评分只扣压线，不计碰撞）：
        - 默认不做避障、不跟车，避免被障碍物拖住导致变道完不成；
          需要安全行驶时把 LANE_AVOID_OBSTACLES 置 True 即可恢复避障。
        - 变道段用更低的横向加速度（LANE_LAT_ACCEL），提前减速、不急打方向；
        - 用 CTE 直接反馈把车压在推荐轨迹上（窄车道里纯追踪容易切内）；
        - 油门/刹车限幅 + 每帧斜率限制，保证 |a|≤5；
        - 按前方路径偏转方向打转向灯；
        - 「到达同一车道终点」不视为完成，必须换到目标车道的蓝色检查点。
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        steer_traj = self._steer_trajectory(msg)
        target = self._cruise_target_speed(msg)
        hard_stop = False

        # 目标速度平滑（先平滑；安全限速在平滑之后立即生效）
        if self._smooth_target is None:
            self._smooth_target = target
        self._smooth_target += self.cfg.LANE_TARGET_ALPHA * (
            target - self._smooth_target)
        target = self._smooth_target

        if self.cfg.LANE_AVOID_OBSTACLES:
            # 目标车道前车：按间距限速，硬间距内停车（避免追尾）
            front, _ = merge_path_targets(msg, pos, self.cfg)
            if front is not None:
                gap, front_v = front
                if gap <= self.cfg.LANE_FRONT_HARD_GAP:
                    target = 0.0
                else:
                    desired = front_v + self.cfg.FOLLOW_GAIN * (
                        gap - self.cfg.LANE_FRONT_GAP)
                    v_safe = math.sqrt(
                        front_v * front_v
                        + 2.0 * self.cfg.LANE_SAFETY_DECEL
                        * max(gap - self.cfg.LANE_FRONT_HARD_GAP, 0.0))
                    target = min(target, max(0.0, desired), v_safe)

            # 周边障碍物接近保护
            gap = self._park_obstacle_gap(msg, pos, yaw)
            if gap < self.cfg.LANE_COLLISION_GAP:
                target = 0.0
                hard_stop = True
            elif gap < self.cfg.LANE_CAUTION_GAP:
                target = min(target, self.cfg.LANE_NEAR_SPEED)

        throttle, brake = tracking_speed_control(speed, target, self.cfg)
        if hard_stop:
            vc.throttle, vc.brake = 0.0, 1.0
        else:
            vc.throttle, vc.brake = self._lane_pedals(throttle, brake)

        # 长前瞻：变道时车身尽量保持沿道路直线，缓慢横向平移，
        # 而不是贴近目标车道就急打方向。
        lane_lookahead = min(
            self.cfg.LANE_LOOKAHEAD_MAX,
            self.cfg.LANE_LOOKAHEAD_BASE + self.cfg.LANE_LOOKAHEAD_K * speed)
        steer = steering_control(pos, yaw, speed, steer_traj,
                                 self.cfg, self._steer_gain,
                                 lookahead=lane_lookahead)
        if len(steer_traj) >= 2:
            cte, _ = cross_track_error(steer_traj, pos)
            corr = max(-self.cfg.LANE_CTE_MAX,
                       min(self.cfg.LANE_CTE_MAX,
                           self.cfg.LANE_CTE_GAIN * cte))
            steer = max(-1.0, min(1.0, steer + corr))
        self._smooth_steer += self.cfg.LANE_STEER_ALPHA * (
            steer - self._smooth_steer)
        vc.steering = self._smooth_steer

        direction = self._merge_direction(msg, self.cfg.LANE_BLINK_DIST)
        vc.left_blinker_on = direction > 0
        vc.right_blinker_on = direction < 0
        return vc

    # ---------- 超车：状态复位 ----------
    def _reset_overtake(self):
        """复位超车相位（不重测车道几何，几何在同一场景内可复用）。"""
        self._ot_phase = OvertakePhase.FOLLOW
        self._ot_shift_start_arc = 0.0
        self._ot_shift_from = 0.0
        self._ot_shift_to = 0.0
        self._ot_shift_dist = self.cfg.OVERTAKE_SHIFT_MIN_DIST
        self._ot_front_id = None
        self._ot_smooth_target = None
        self._ot_smooth_steer = 0.0
        self._ot_stall_since = None
        self._ot_last_diag = None
        self._cx_target_idx = self._cx_base_idx
        self._cx_blocker_id = None
        self._cx_blocker_arc = None
        self._cx_passed_ids = set()
        self._cx_blocked_since = None
        self._cx_shift_speed_cap = None
        self._cx_multi_shift = False
        self._cx_lane_hold_until_time = 0.0
        self._cx_last_phase = None
        self._cx_phase_since = 0.0

    # ---------- 超车：车道几何测量 ----------
    def _build_lane_index(self, static: SceneStaticData | None):
        """从 static.roads 构建车道中心线索引，供测量左车道偏移。"""
        self._lane_index = []
        self._lane_by_id = {}
        if static is None:
            return
        for road in static.roads:
            for lane in road.lanes:
                pts = [Vector3(p.x, p.y, 0.0) for p in lane.path_points]
                if len(pts) < 2:
                    continue
                item = (lane, pts, arc_lengths(pts))
                self._lane_index.append(item)
                self._lane_by_id[lane.id] = item

    @staticmethod
    def _path_tangent(path: list[Vector3], idx: int) -> tuple[float, float]:
        """路径第 idx 点的单位切向。"""
        a = path[max(idx - 1, 0)]
        b = path[min(idx + 1, len(path) - 1)]
        dx, dy = b.x - a.x, b.y - a.y
        n = math.hypot(dx, dy)
        if n < 1e-9:
            return 1.0, 0.0
        return dx / n, dy / n

    @staticmethod
    def _cx_border_type(border) -> int:
        """兼容 BorderInfo.type(LineType) 与测试桩的 borderType。"""
        if border is None:
            return 0
        value = getattr(border, "type", None)
        if value is None:
            value = getattr(border, "borderType", None)
        if value is None:
            return 0
        return int(getattr(value, "value", value))

    def _nearest_lane(self, pos: Vector3, yaw: float | None = None):
        """离 pos 最近、且与给定航向同向的车道。"""
        best = None
        best_lat = float("inf")
        fx, fy = (math.cos(yaw), math.sin(yaw)) if yaw is not None else (0.0, 0.0)
        for lane, pts, cum in self._lane_index:
            _, lat = project_on_trajectory(pts, cum, pos)
            if yaw is not None:
                idx = closest_point_index(pts, pos)
                tx, ty = self._path_tangent(pts, idx)
                if tx * fx + ty * fy < 0.5:      # 对向车道不要
                    continue
            if lat < best_lat:
                best_lat = lat
                best = (lane, pts, cum)
        return best

    @staticmethod
    def _border_points(lane, attr: str) -> list[Vector3]:
        border = getattr(lane, attr, None)
        points = getattr(border, "path_points", None) or []
        return [Vector3(p.x, p.y, 0.0) for p in points]

    @staticmethod
    def _offset_of(path_pts: list[Vector3], ref_pts: list[Vector3],
                   ref_idx: int) -> float:
        """path_pts（车道中心/边界）相对参考轨迹的带符号偏移，正=左。

        在参考轨迹的自车位置取点，计算它相对目标路径的横向偏差再取反：
        目标路径在参考轨迹左侧时为正。与道路走向（x 或 y 为横向）无关。
        """
        p = ref_pts[min(ref_idx, len(ref_pts) - 1)]
        cte, _ = cross_track_error(path_pts, p)
        return -cte

    def _trajectory_leaves_lane(self, traj: list[Vector3],
                                lane_pts: list[Vector3],
                                lane_cum: list[float],
                                ego_idx: int) -> bool:
        """推荐轨迹前方是否已明显离开本车道（说明轨迹自带变道）。"""
        if len(traj) < 2 or len(lane_pts) < 2:
            return False
        n = len(traj)
        for frac in (0.4, 0.6, 0.8):
            idx = min(ego_idx + max(int((n - ego_idx) * frac), 1), n - 1)
            _, lat = project_on_trajectory(lane_pts, lane_cum, traj[idx])
            if lat > 1.5:
                return True
        return False

    def _find_left_lane(self, base_lane, base_pts: list[Vector3],
                        pos: Vector3):
        """leftLane 链接缺失时，按带符号横向偏移找左侧相邻车道。"""
        base_idx = closest_point_index(base_pts, pos)
        bx, by = self._path_tangent(base_pts, base_idx)
        best = None
        best_off = float("inf")
        for lane, pts, cum in self._lane_index:
            if lane is base_lane or len(pts) < 2:
                continue
            if (float(getattr(lane, "width", None) or 0.0)
                    < self.cfg.OVERTAKE_LANE_MIN_WIDTH):
                continue
            # 只接受与本车道同向的车道
            cand_idx = closest_point_index(pts, pos)
            tx, ty = self._path_tangent(pts, cand_idx)
            if tx * bx + ty * by < 0.5:
                continue
            off = self._offset_of(pts, base_pts, base_idx)
            # 左侧相邻车道：正的横向偏移，取最近的一条
            if 0.5 < off < 8.0 and off < best_off:
                best_off = off
                best = (lane, pts, cum)
        return best

    def _resolve_final_offset(self, msg: SimCarMsg,
                              ref_pts: list[Vector3]) -> float:
        """按终点所在车道返回终点偏移：原车道→base，左车道→left_target。"""
        ep = msg.scene_status.end_point
        if ep is None:
            return self._ot_base_offset
        idx = closest_point_index(ref_pts, ep)
        tx, ty = self._path_tangent(ref_pts, idx)
        lane = self._nearest_lane(ep, math.atan2(ty, tx))
        if lane is not None:
            if self._ot_left_lane is not None and lane[0] is self._ot_left_lane:
                return (self._ot_left_target
                        if self._ot_left_target is not None
                        else self._ot_base_offset)
            if self._ot_base_lane is not None and lane[0] is self._ot_base_lane:
                return self._ot_base_offset
        # 车道匹配失败：按终点横向位置离哪条车道中心更近
        cte_end, _ = cross_track_error(ref_pts, ep)
        if (self._ot_left_target is not None
                and abs(cte_end - self._ot_left_target)
                < abs(cte_end - self._ot_base_offset)):
            return self._ot_left_target
        return self._ot_base_offset

    @staticmethod
    def _resolve_finish_arc(msg: SimCarMsg, ref_pts: list[Vector3],
                            ref_cum: list[float]) -> float:
        """终点在参考轨迹上的弧长；无终点时用轨迹末端。"""
        ep = msg.scene_status.end_point
        if ep is not None:
            arc, _ = project_on_trajectory(ref_pts, ref_cum, ep)
            return arc
        return ref_cum[-1]

    def _measure_overtake_geometry(self, msg: SimCarMsg, traj: list[Vector3],
                                   pos: Vector3, yaw: float):
        """测量原车道/左车道偏移、变道目标、不可跨越边界和终点车道。

        真实地图（zuocechedaochaoche）：
            行进方向 -y；本车道 2 中心 x=-5.62；左车道 3 中心 x=-1.88；
            推荐轨迹 x=-6（比本车道中心偏右 0.38m）；
            中线（双黄线）x=0；道路边线 x=-7.5。
        """
        cfg = self.cfg
        ego_idx = closest_point_index(traj, pos)
        ego_width = float(getattr(msg.main_vehicle, "width", None) or 1.8)

        base = self._nearest_lane(pos, yaw)
        if base is None:
            # 没有静态车道数据：按默认车道宽合成，仍可完成超车
            self._ot_use_lane_path = False
            self._ot_ref_path = traj
            self._ot_ref_cum = arc_lengths(traj)
            self._ot_base_lane = None
            self._ot_left_lane = None
            self._ot_base_offset = 0.0
            self._ot_left_offset = cfg.OVERTAKE_DEFAULT_LANE_WIDTH
            self._ot_left_target = (self._ot_left_offset
                                    - cfg.OVERTAKE_SHIFT_INSET)
            self._ot_final_offset = 0.0
            # 终点明显更靠左时，直接以左车道为终点车道
            ep = msg.scene_status.end_point
            if ep is not None:
                cte_end, _ = cross_track_error(traj, ep)
                if (abs(cte_end - self._ot_left_target)
                        < abs(cte_end - self._ot_base_offset)):
                    self._ot_final_offset = self._ot_left_target
            self._ot_left_border = None
            self._ot_right_border = None
            self._ot_finish_arc = self._resolve_finish_arc(
                msg, traj, self._ot_ref_cum)
            self._ot_geometry_done = True
            print("[超车几何] 无车道数据，按默认车道宽 "
                  f"{cfg.OVERTAKE_DEFAULT_LANE_WIDTH:.2f}m 兜底")
            return

        base_lane, base_pts, base_cum = base
        # 推荐轨迹自身已含变道时，改用本车道中心线做参考，避免二次变道
        self._ot_use_lane_path = self._trajectory_leaves_lane(
            traj, base_pts, base_cum, ego_idx)
        if self._ot_use_lane_path:
            ref_pts, ref_cum = base_pts, base_cum
        else:
            ref_pts, ref_cum = traj, arc_lengths(traj)
        ref_idx = closest_point_index(ref_pts, pos)
        self._ot_ref_path = ref_pts
        self._ot_ref_cum = ref_cum
        self._ot_base_lane = base_lane

        # 原车道中心相对参考轨迹的偏移（真实地图 +0.38m）
        self._ot_base_offset = (0.0 if self._ot_use_lane_path
                                else self._offset_of(base_pts, ref_pts, ref_idx))

        # 左车道：优先 leftLane 链接，缺失/无效时按几何找左侧最近车道
        self._ot_left_lane = None
        left = self._lane_by_id.get(
            getattr(base_lane, "left_lane_id", "") or "")
        if left is not None:
            cand_lane, cand_pts, _ = left
            cand_idx = closest_point_index(cand_pts, pos)
            tx, ty = self._path_tangent(cand_pts, cand_idx)
            bx, by = self._path_tangent(
                base_pts, closest_point_index(base_pts, pos))
            width = float(getattr(cand_lane, "width", None) or 0.0)
            if width < cfg.OVERTAKE_LANE_MIN_WIDTH or tx * bx + ty * by < 0.5:
                left = None
        if left is None:
            left = self._find_left_lane(base_lane, base_pts, pos)
        if left is not None:
            self._ot_left_lane = left[0]
            self._ot_left_offset = self._offset_of(left[1], ref_pts, ref_idx)
        else:
            lane_w = float(getattr(base_lane, "width", None)
                           or cfg.OVERTAKE_DEFAULT_LANE_WIDTH)
            self._ot_left_offset = self._ot_base_offset + lane_w
        # 变道目标 = 左车道中心向右内缩，给车头左前角留压线余量
        self._ot_left_target = (self._ot_left_offset
                                - cfg.OVERTAKE_SHIFT_INSET)

        # 不可跨越的边界：左车道左边界（中线/双黄线）、原车道右边界（边线）
        left_lane = self._ot_left_lane
        left_border_pts = (self._border_points(left_lane, "left_border")
                           if left_lane is not None else [])
        if len(left_border_pts) < 2:
            left_border_pts = self._border_points(base_lane, "left_border")
        self._ot_left_border = (
            self._offset_of(left_border_pts, ref_pts, ref_idx)
            if len(left_border_pts) >= 2 else None)
        right_border_pts = self._border_points(base_lane, "right_border")
        self._ot_right_border = (
            self._offset_of(right_border_pts, ref_pts, ref_idx)
            if len(right_border_pts) >= 2 else None)

        # 变道目标受左边界约束：车身最左角不能越过中线
        if self._ot_left_border is not None:
            max_target = (self._ot_left_border - ego_width / 2.0
                          - cfg.OVERTAKE_EDGE_MARGIN)
            self._ot_left_target = min(self._ot_left_target, max_target)
        # 原车道中心受右边界约束：车身最右角不能越过边线
        if self._ot_right_border is not None:
            min_base = (self._ot_right_border + ego_width / 2.0
                        + cfg.OVERTAKE_EDGE_MARGIN)
            self._ot_base_offset = max(self._ot_base_offset, min_base)

        # 终点所在车道决定最后停在左车道还是回原车道
        self._ot_final_offset = self._resolve_final_offset(msg, ref_pts)
        self._ot_finish_arc = self._resolve_finish_arc(msg, ref_pts, ref_cum)
        self._ot_geometry_done = True
        print(f"[超车几何] base={self._ot_base_offset:+.2f} "
              f"left={self._ot_left_offset:+.2f} "
              f"target={self._ot_left_target:+.2f} "
              f"final={self._ot_final_offset:+.2f} "
              f"左边界={self._ot_left_border} 右边界={self._ot_right_border} "
              f"finish_arc={self._ot_finish_arc:.1f}m "
              f"use_lane_path={self._ot_use_lane_path}")

    def _overtake_corner_protection(self, msg: SimCarMsg,
                                    ref_pts: list[Vector3],
                                    steer: float) -> float:
        """车身四角若逼近中线/道路边线则回正航向（压线每类 -20 分）。"""
        if self._ot_left_border is None and self._ot_right_border is None:
            return steer
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        ego_w = float(getattr(msg.main_vehicle, "width", None) or 1.8)
        margin = self.cfg.OVERTAKE_EDGE_MARGIN
        cy, sy = math.cos(yaw), math.sin(yaw)
        for along in (ego_len / 2.0, -ego_len / 2.0):
            for lat in (ego_w / 2.0, -ego_w / 2.0):
                cx = pos.x + along * cy - lat * sy
                ccy = pos.y + along * sy + lat * cy
                cte, _ = cross_track_error(ref_pts, Vector3(cx, ccy, 0.0))
                if (self._ot_left_border is not None
                        and cte > self._ot_left_border - margin):
                    excess = cte - (self._ot_left_border - margin)
                    corr = max(0.15, min(0.8, 1.0 * excess + 0.15))
                    return max(steer, corr)
                if (self._ot_right_border is not None
                        and cte < self._ot_right_border + margin):
                    excess = (self._ot_right_border + margin) - cte
                    corr = max(0.15, min(0.8, 1.0 * excess + 0.15))
                    return min(steer, -corr)
        return steer

    # ---------- 超车：前车跟踪与左道净空 ----------
    @staticmethod
    def _ot_find_obstacle(msg: SimCarMsg, ob_id: int):
        for ob in msg.obstacles:
            if ob.id == ob_id:
                return ob
        return None

    def _ot_track_front(self, msg: SimCarMsg, ref_pts: list[Vector3],
                        ref_cum: list[float], ego_arc: float):
        """返回 (前车, 前车弧长, 前车沿路速度)；没有则全 None。

        前车一旦锁定就按 id 跟踪：自车进入左车道后，前车横向偏差会
        超过“同车道”阈值，重新搜索会误判前车消失。
        """
        cfg = self.cfg
        ob = None
        if self._ot_front_id is not None:
            ob = self._ot_find_obstacle(msg, self._ot_front_id)
            if ob is None:
                self._ot_front_id = None
        if ob is None:
            best = None
            best_d = float("inf")
            near_any = None
            near_d = float("inf")
            near_cte = 0.0
            for cand in msg.obstacles:
                if (cand.id == msg.main_vehicle.id
                        or cand.type not in PARK_VEHICLE_TYPES):
                    continue
                ob_pos = Vector3(cand.pos_x, cand.pos_y, 0.0)
                arc, _ = project_on_trajectory(ref_pts, ref_cum, ob_pos)
                d = arc - ego_arc
                if not (0.5 <= d <= cfg.FOLLOW_RANGE):
                    continue
                cte, _ = cross_track_error(ref_pts, ob_pos)
                if d < near_d:
                    near_d, near_any, near_cte = d, cand, cte
                if abs(cte - self._ot_base_offset) > cfg.OVERTAKE_LANE_HALF:
                    continue
                if d < best_d:
                    best_d, best = d, cand
            if best is not None:
                self._ot_front_id = best.id
                print(f"[超车] 锁定前车 id={best.id} type={best.type} "
                      f"间距 {best_d:.1f}m")
            elif near_any is not None:
                now = msg.scene_status.used_time
                if (self._ot_last_diag is None
                        or now - self._ot_last_diag >= 2.0):
                    self._ot_last_diag = now
                    print(f"[超车] 未锁定前车: id={near_any.id} "
                          f"type={near_any.type} 间距={near_d:.1f}m "
                          f"cte={near_cte:+.2f} base={self._ot_base_offset:+.2f} "
                          f"横向差={abs(near_cte - self._ot_base_offset):.2f}m")
            ob = best
        if ob is None:
            return None, None, None
        ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
        arc, _ = project_on_trajectory(ref_pts, ref_cum, ob_pos)
        tx, ty = self._path_tangent(
            ref_pts, closest_point_index(ref_pts, ob_pos))
        v_along = max(0.0, ob.vel_x * tx + ob.vel_y * ty)
        return ob, arc, v_along

    def _ot_left_clear(self, msg: SimCarMsg, ref_pts: list[Vector3],
                       ref_cum: list[float], ego_arc: float) -> bool:
        """左车道前后一段距离内无车，才允许向左变道（碰撞 5*v）。"""
        target = self._ot_left_target
        if target is None:
            return False
        cfg = self.cfg
        for ob in msg.obstacles:
            if (ob.id == msg.main_vehicle.id
                    or ob.type not in PARK_VEHICLE_TYPES):
                continue
            ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
            cte, _ = cross_track_error(ref_pts, ob_pos)
            if abs(cte - target) > cfg.OVERTAKE_LEFT_BAND:
                continue
            arc, _ = project_on_trajectory(ref_pts, ref_cum, ob_pos)
            d = arc - ego_arc
            if (-cfg.OVERTAKE_LEFT_REAR_CLEAR <= d
                    <= cfg.OVERTAKE_LEFT_FRONT_CLEAR):
                return False
        return True

    # ---------- 超车：变道规划与参考线 ----------
    def _ot_return_speed_cap(self, remaining_after: float) -> float:
        """按“回终点车道 + 到点停车”所需距离反解允许的超车车速。

        评分有「加速度绝对值不超过 5m/s²，+10 分」：回车道时车速越高，
        同样变道距离的横向加速度越大。用运动学关系
            L(v) = v*sqrt(6*Δ/a_lat)      （S 形变道纵向距离）
            s(v) = v²/(2*a_stop)           （到检查点的制动距离）
        反解 L(v)+s(v)=可用距离，得到不会把横向/纵向加速度推过 5 的
        车速上限。终点就在左车道时不需要回车道，不限制。
        """
        cfg = self.cfg
        left = self._ot_left_target
        if left is None:
            return cfg.OVERTAKE_MAX_SPEED
        delta = abs(self._ot_final_offset - left)
        if delta < 0.5:                 # 终点就在左车道，无需回车道
            return cfg.OVERTAKE_MAX_SPEED
        available = max(remaining_after - cfg.OVERTAKE_RETURN_RESERVE, 1.0)
        min_len = cfg.OVERTAKE_RETURN_MIN_SHIFT_DIST
        if available <= min_len:
            return 4.0
        k = math.sqrt(6.0 * max(delta, 1.0) / cfg.OVERTAKE_LAT_ACCEL)
        if not cfg.OVERTAKE_STOP_AT_END:
            # 不在终点停车：只要求回车道 S 形能在剩余距离内完成，
            # 不再保留 v²/(2a) 的停车距离，允许更高速度超车。
            v = available / k
            return max(4.0, min(cfg.OVERTAKE_MAX_SPEED, v))
        a_coef = 1.0 / (2.0 * cfg.OVERTAKE_STOP_DECEL)
        disc = k * k + 4.0 * a_coef * available
        v = (-k + math.sqrt(disc)) / (2.0 * a_coef)
        if k * v < min_len:
            # 变道距离被最短距离托底：只用剩余距离来停车
            v = math.sqrt(2.0 * cfg.OVERTAKE_STOP_DECEL
                          * (available - min_len))
        return max(4.0, min(cfg.OVERTAKE_MAX_SPEED, v))

    def _ot_plan_shift(self, speed: float, delta: float,
                       min_speed: float = 4.0,
                       min_dist: float | None = None,
                       max_dist: float | None = None) -> float:
        """向左变道的纵向距离：速度封顶在变道速度内。"""
        cfg = self.cfg
        v = max(min(speed, cfg.OVERTAKE_SHIFT_SPEED), min_speed)
        lat = max(abs(delta), 1.0)
        length = v * math.sqrt(6.0 * lat / cfg.OVERTAKE_LAT_ACCEL)
        floor = (cfg.OVERTAKE_SHIFT_MIN_DIST
                 if min_dist is None else min_dist)
        ceiling = (cfg.OVERTAKE_SHIFT_MAX_DIST
                   if max_dist is None else max_dist)
        return max(floor, min(ceiling, length))

    def _ot_plan_return_shift(self, speed: float, delta: float,
                              min_speed: float = 4.0,
                              min_dist: float | None = None,
                              max_dist: float | None = None) -> float:
        """回终点车道的纵向距离：按进入变道时的实际车速规划。"""
        cfg = self.cfg
        v = max(min(speed, cfg.OVERTAKE_MAX_SPEED), min_speed)
        lat = max(abs(delta), 1.0)
        length = v * math.sqrt(6.0 * lat / cfg.OVERTAKE_LAT_ACCEL)
        floor = (cfg.OVERTAKE_RETURN_MIN_SHIFT_DIST
                 if min_dist is None else min_dist)
        ceiling = (cfg.OVERTAKE_SHIFT_MAX_DIST
                   if max_dist is None else max_dist)
        return max(floor, min(ceiling, length))

    def _ot_begin_shift(self, ego_arc: float, speed: float,
                        cte_from: float, cte_to: float,
                        phase: OvertakePhase, min_speed: float = 4.0,
                        min_dist: float | None = None,
                        max_dist: float | None = None):
        """进入变道相位：记录起点弧长、起止横向偏移和变道距离。"""
        self._ot_phase = phase
        self._ot_shift_start_arc = ego_arc
        self._ot_shift_from = cte_from
        self._ot_shift_to = cte_to
        if phase == OvertakePhase.SHIFT_RIGHT:
            self._ot_shift_dist = self._ot_plan_return_shift(
                speed, cte_to - cte_from, min_speed, min_dist, max_dist)
        else:
            self._ot_shift_dist = self._ot_plan_shift(
                speed, cte_to - cte_from, min_speed, min_dist, max_dist)

    def _ot_offset_at(self, arc: float) -> float:
        """当前相位下，弧长 arc 处的横向偏移（正=左）。"""
        phase = self._ot_phase
        base = self._ot_base_offset
        left = (self._ot_left_target
                if self._ot_left_target is not None else base)
        final = self._ot_final_offset
        if phase in (OvertakePhase.FOLLOW, OvertakePhase.STOPPED):
            return base
        if phase in (OvertakePhase.WAIT_LEFT, OvertakePhase.WAIT_RIGHT):
            return self._ot_shift_to
        if phase == OvertakePhase.OVERTAKE:
            return left
        if phase in (OvertakePhase.SHIFT_LEFT, OvertakePhase.SHIFT_RIGHT):
            shift = max(self._ot_shift_dist, 1.0)
            u = smootherstep01((arc - self._ot_shift_start_arc) / shift)
            return self._ot_shift_from + (
                self._ot_shift_to - self._ot_shift_from) * u
        return final

    def _ot_build_reference(self) -> list[Vector3]:
        """把横向偏移剖面叠加到参考轨迹上（左法向 = (-ty, tx)）。"""
        ref: list[Vector3] = []
        for i, p in enumerate(self._ot_ref_path):
            tx, ty = self._path_tangent(self._ot_ref_path, i)
            off = self._ot_offset_at(self._ot_ref_cum[i])
            ref.append(Vector3(p.x - ty * off, p.y + tx * off, p.z))
        return ref

    def _ot_front_in_lane(self, msg: SimCarMsg, ref_pts: list[Vector3],
                          ref_cum: list[float], ego_arc: float,
                          lane_off: float):
        """目标车道内最近的前方障碍物 (保险杠间距, 沿路速度)。"""
        cfg = self.cfg
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        pos = ego_pos(msg)
        best = None
        best_d = float("inf")
        for ob in msg.obstacles:
            if (ob.id == msg.main_vehicle.id
                    or ob.type not in PARK_VEHICLE_TYPES):
                continue
            ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
            if distance_2d(ob_pos, pos) > 60.0:
                continue
            cte, _ = cross_track_error(ref_pts, ob_pos)
            if abs(cte - lane_off) > cfg.OVERTAKE_LEFT_BAND:
                continue
            arc, _ = project_on_trajectory(ref_pts, ref_cum, ob_pos)
            if ref_cum[-1] - arc < 1e-6:
                # 已开出参考路线尽头的车不能因为投影被夹到末端而
                # 被当成“就在正前方 3m”，否则自车会一直硬刹不走。
                tx, ty = self._path_tangent(ref_pts, len(ref_pts) - 1)
                dx = ob_pos.x - ref_pts[-1].x
                dy = ob_pos.y - ref_pts[-1].y
                if dx * tx + dy * ty > 1.0:
                    continue
            d = arc - ego_arc
            if not (0.0 < d <= 45.0):
                continue
            flen = float(getattr(ob, "length", None) or 4.5)
            bumper = d - (ego_len + flen) / 2.0
            if bumper < best_d:
                best_d = bumper
                tx, ty = self._path_tangent(
                    ref_pts, closest_point_index(ref_pts, ob_pos))
                v_along = max(0.0, ob.vel_x * tx + ob.vel_y * ty)
                best = (bumper, v_along)
        return best

    def _ot_pedals(self, throttle: float, brake: float):
        """超车踏板：油门/刹车限幅 + 每帧斜率限制，保证 |a|<=5。

        变道段横向加速度本身已有 3.5m/s² 左右，纵向再给满 4.5 会让
        合加速度超过 5；所以变道段单独收紧到约 2.7/3.4m/s²。
        """
        cfg = self.cfg
        if self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                              OvertakePhase.SHIFT_RIGHT):
            throttle_cap = cfg.OVERTAKE_SHIFT_THROTTLE_CAP
            brake_cap = cfg.OVERTAKE_SHIFT_BRAKE_CAP
        elif self._ot_phase == OvertakePhase.FOLLOW:
            # 起步/接近段没有横向加速度，用满油门尽快起速
            throttle_cap = cfg.OVERTAKE_FOLLOW_THROTTLE_CAP
            brake_cap = cfg.OVERTAKE_BRAKE_CAP
        else:
            # 超越/终点阶段可能还有横向残余，油门收一点保 |a|≤5
            throttle_cap = cfg.OVERTAKE_THROTTLE_CAP
            brake_cap = cfg.OVERTAKE_BRAKE_CAP
        throttle = max(0.0, min(throttle_cap, throttle))
        brake = max(0.0, min(brake_cap, brake))
        slew = cfg.LANE_PEDAL_SLEW
        throttle = max(self._lane_last_throttle - slew,
                       min(self._lane_last_throttle + slew, throttle))
        brake = max(self._lane_last_brake - slew,
                    min(self._lane_last_brake + slew, brake))
        self._lane_last_throttle, self._lane_last_brake = throttle, brake
        return throttle, brake

    def _control_overtake(self, msg: SimCarMsg) -> VehicleControl:
        """左侧车道超车（竞赛规则 2.14，满分 100）。

        动作链：
            原车道接近前车 → 打左灯 S 形并入左（高速）车道 →
            左车道超越 → 打右灯回到终点所在车道 → 到检查点减速停车。

        评分约束：
            * 200s 内完成；
            * 车身四角不得越过中线/双黄线/道路边线（每类 -20）；
            * 不与对手车接触（-5*v）：跟车安全距离 + OBB 硬保护；
            * 终点不在起步车道时，必须回到终点车道（否则不算完成）；
            * 变道横向加速度与踏板斜率受限，保 |a|<=5 的 +10 分。
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        traj = self._steer_trajectory(msg)
        # 平台下发的推荐轨迹可能只是滚动窗口（几十米）。超车逻辑会在
        # 首帧缓存参考路线，必须优先用完整的静态 route；否则缓存到窗口
        # 末端后会误判“到达终点”，表现为走一半就不动了。
        if self._static is not None and len(self._static.route) >= 2:
            traj = self._static.route
        if len(traj) < 2:
            return self._control_cruise(msg)

        # 首次进入场景时测量车道几何；之后复用静态几何
        if not self._ot_geometry_done:
            route_pts = (len(self._static.route)
                         if self._static is not None else 0)
            print(f"[超车] 参考路线: 静态route={route_pts}点, "
                  f"推荐轨迹={len(msg.trajectory)}点")
            self._measure_overtake_geometry(msg, traj, pos, yaw)
        ref_pts = self._ot_ref_path
        ref_cum = self._ot_ref_cum
        if len(ref_pts) < 2:
            return self._control_cruise(msg)
        ego_idx = closest_point_index(ref_pts, pos)
        ego_arc = ref_cum[ego_idx]
        cte, _ = cross_track_error(ref_pts, pos)

        cfg = self.cfg
        base_off = self._ot_base_offset
        left_target = (self._ot_left_target
                       if self._ot_left_target is not None
                       else base_off + cfg.OVERTAKE_DEFAULT_LANE_WIDTH)
        final_off = self._ot_final_offset
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        ego_w = float(getattr(msg.main_vehicle, "width", None) or 1.8)

        front, front_arc, front_v = self._ot_track_front(
            msg, ref_pts, ref_cum, ego_arc)
        front_gap = None
        need_lead = 0.0
        if front is not None and front_arc is not None:
            flen = float(getattr(front, "length", None) or 4.5)
            front_gap = front_arc - ego_arc - (ego_len + flen) / 2.0
            need_lead = ((ego_len + flen) / 2.0
                         + cfg.OVERTAKE_PASS_CLEARANCE)
        remaining = (self._ot_finish_arc - ego_arc
                     if self._ot_finish_arc is not None else float("inf"))
        # 超越前车后还剩多少距离：用于反解不超 |a|<=5 的超车车速上限
        remaining_after = (
            self._ot_finish_arc - (front_arc + need_lead)
            if (self._ot_finish_arc is not None and front_arc is not None)
            else remaining)
        speed_cap = self._ot_return_speed_cap(remaining_after)
        if front_v is not None:
            # 至少要明显快于前车才追得上；安全性优先于加速度加分
            speed_cap = max(speed_cap, front_v + 3.0)
        speed_cap = min(speed_cap, cfg.OVERTAKE_MAX_SPEED)

        # 到达检查点是否停车：规则只要求到达蓝色检查点，默认不停车，
        # 直接以巡航速度通过（场景到达检查点会结束）。需要停车时把
        # OVERTAKE_STOP_AT_END 置 True。
        ep = msg.scene_status.end_point
        d_end = distance_2d(pos, ep) if ep is not None else None
        if cfg.OVERTAKE_STOP_AT_END:
            if d_end is not None:
                at_end = d_end <= cfg.OVERTAKE_STOP_DIST
            else:
                at_end = remaining <= cfg.OVERTAKE_STOP_DIST
            if at_end:
                self._ot_phase = OvertakePhase.STOPPED

        # ---------------- 相位切换 ----------------
        if self._ot_phase == OvertakePhase.FOLLOW:
            has_left_lane = (left_target - base_off
                             >= cfg.OVERTAKE_MIN_LANE_SHIFT)
            # 速度还很高时先减速再横移；前车已经贴得很近则不再等
            slow_enough = (
                front_gap is not None
                and (speed <= cfg.OVERTAKE_SHIFT_ENTRY_SPEED + 1.5
                     or front_gap <= cfg.OVERTAKE_TRIGGER_GAP - 8.0))
            fv = front_v if front_v is not None else 0.0
            left_clear = self._ot_left_clear(msg, ref_pts, ref_cum, ego_arc)
            if (front_gap is not None
                    and front_gap <= cfg.OVERTAKE_TRIGGER_GAP
                    and fv + 1.0 < cfg.OVERTAKE_CRUISE_SPEED
                    and has_left_lane
                    and slow_enough
                    and left_clear):
                self._ot_begin_shift(ego_arc, speed, cte, left_target,
                                     OvertakePhase.SHIFT_LEFT)
                print(f"[超车] 开始向左变道: 前车保险杠间距 "
                      f"{front_gap:.1f}m, 左移 {left_target - base_off:+.2f}m, "
                      f"变道距离 {self._ot_shift_dist:.1f}m")
            elif (front_gap is not None
                  and front_gap <= cfg.OVERTAKE_TRIGGER_GAP + 5.0):
                now = msg.scene_status.used_time
                if (self._ot_last_diag is None
                        or now - self._ot_last_diag >= 1.0):
                    self._ot_last_diag = now
                    print(f"[超车] 待变道: gap={front_gap:.1f}m "
                          f"v={speed:.1f} front_v={fv:.1f} "
                          f"left_ok={has_left_lane} clear={left_clear} "
                          f"slow={slow_enough} "
                          f"front_fast="
                          f"{fv + 1.0 >= cfg.OVERTAKE_CRUISE_SPEED}")

        elif self._ot_phase == OvertakePhase.SHIFT_LEFT:
            traveled = ego_arc - self._ot_shift_start_arc
            if (traveled >= self._ot_shift_dist
                    and abs(cte - left_target) <= 0.45):
                if abs(final_off - left_target) < 1e-6:
                    # 终点就在左车道：无需再回原车道
                    self._ot_phase = OvertakePhase.FINISH
                    print(f"[超车] 已进入左车道并到达终点车道: "
                          f"off={cte:+.2f}m")
                else:
                    self._ot_phase = OvertakePhase.OVERTAKE
                    print(f"[超车] 已进入左车道: off={cte:+.2f}m")
            elif traveled >= self._ot_shift_dist + 25.0:
                self._ot_phase = OvertakePhase.OVERTAKE
                print(f"[超车] 左变道超时，继续纠偏: off={cte:+.2f}m "
                      f"target={left_target:+.2f}m")

        elif self._ot_phase == OvertakePhase.OVERTAKE:
            if abs(final_off - left_target) < 1e-6:
                self._ot_phase = OvertakePhase.FINISH
            else:
                flen = float(getattr(front, "length", None) or 4.5)
                need_lead = ((ego_len + flen) / 2.0
                             + cfg.OVERTAKE_PASS_CLEARANCE)
                passed = (front_arc is not None
                          and ego_arc - front_arc >= need_lead)
                if front_arc is None:
                    # 前车从场景中消失：左车道再走一段就视为已超越
                    passed = (ego_arc - self._ot_shift_start_arc
                              >= self._ot_shift_dist + 12.0)
                # 前车就在旁边但终点太近：车头已过前车中心也必须回车道
                almost = (front_arc is not None
                          and ego_arc > front_arc + 2.0
                          and remaining <= self._ot_plan_return_shift(
                              speed, final_off - left_target)
                          + cfg.OVERTAKE_RETURN_RESERVE)
                if passed or almost:
                    self._ot_begin_shift(ego_arc, speed, cte, final_off,
                                         OvertakePhase.SHIFT_RIGHT)
                    lead = ("-" if front_arc is None
                            else f"{ego_arc - front_arc:.1f}m")
                    print(f"[超车] 开始回终点车道: 领先前车 {lead}, "
                          f"回移 {final_off - cte:+.2f}m, "
                          f"变道距离 {self._ot_shift_dist:.1f}m")

        elif self._ot_phase == OvertakePhase.SHIFT_RIGHT:
            traveled = ego_arc - self._ot_shift_start_arc
            if (traveled >= self._ot_shift_dist
                    and abs(cte - final_off) <= 0.5):
                self._ot_phase = OvertakePhase.FINISH
                print(f"[超车] 已回到终点车道: off={cte:+.2f}m")
            elif traveled >= self._ot_shift_dist + 25.0:
                self._ot_phase = OvertakePhase.FINISH
                print(f"[超车] 回车道超时，继续纠偏: off={cte:+.2f}m")

        # ---------------- 参考线 ----------------
        ref = self._ot_build_reference()

        # ---------------- 速度决策 ----------------
        target = cfg.OVERTAKE_CRUISE_SPEED
        hard_stop = False
        if self._ot_phase == OvertakePhase.STOPPED:
            target = 0.0
        elif self._ot_phase == OvertakePhase.OVERTAKE:
            target = min(cfg.OVERTAKE_MAX_SPEED, speed_cap)
            if front_v is not None:
                target = min(target,
                             max(cfg.OVERTAKE_CRUISE_SPEED + 0.3,
                                 front_v + 4.0))
        if self._ot_phase == OvertakePhase.SHIFT_LEFT:
            # 左变道只看变道速度；回车道限速留到超越/回车道阶段，
            # 否则前车较远时会把左变道也压得很慢。
            target = min(target, cfg.OVERTAKE_SHIFT_SPEED)
        elif self._ot_phase == OvertakePhase.SHIFT_RIGHT:
            target = min(target, cfg.OVERTAKE_SHIFT_SPEED, speed_cap)
        if (self._ot_phase == OvertakePhase.FOLLOW
                and front is not None):
            # 接近段不再按回车道几何把车速压到 7~10m/s；只在前车进入
            # 触发范围前降到变道入口速度，回车道限速由后面阶段处理。
            if (front_gap is not None and 0.0 < front_gap
                    < cfg.OVERTAKE_TRIGGER_GAP + 10.0):
                target = min(target, cfg.OVERTAKE_SHIFT_ENTRY_SPEED)
        # 需要停车时才按制动曲线减速，避免终点前几十米一直慢速。
        if cfg.OVERTAKE_STOP_AT_END:
            approach = d_end if d_end is not None else remaining
            if math.isfinite(approach):
                stop_speed = math.sqrt(
                    2.0 * cfg.OVERTAKE_STOP_DECEL
                    * max(approach - cfg.OVERTAKE_STOP_DIST, 0.0))
                target = min(target, stop_speed)

        # 目标车道前车：接近时按间距限速；变道后前车在侧后方不再拖慢
        # 变道过程中只检查“目标车道”的前车：原车道的前车正是要被超越
        # 的对象，不能因为它把正在并线的自车急刹下来。
        if self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                              OvertakePhase.SHIFT_RIGHT):
            lane_off = self._ot_shift_to
        else:
            lane_off = self._ot_offset_at(ego_arc)
        path_front = self._ot_front_in_lane(
            msg, ref_pts, ref_cum, ego_arc, lane_off)
        if path_front is not None:
            bumper, vf = path_front
            if bumper <= cfg.OVERTAKE_HARD_GAP:
                target = 0.0
                hard_stop = True
            else:
                desired = vf + 0.5 * max(
                    bumper - cfg.OVERTAKE_APPROACH_GAP, 0.0)
                v_safe = math.sqrt(
                    vf * vf + 2.0 * cfg.OVERTAKE_STOP_DECEL
                    * max(bumper - cfg.OVERTAKE_HARD_GAP, 0.0))
                target = min(target, max(0.0, desired), v_safe)

        # 周边障碍物 OBB 接近保护（碰撞 -5*v）
        obb_gap_now = self._park_obstacle_gap(msg, pos, yaw)
        if obb_gap_now < cfg.OVERTAKE_COLLISION_GAP:
            target = 0.0
            hard_stop = True
        elif obb_gap_now < cfg.OVERTAKE_CAUTION_GAP:
            target = min(target, cfg.OVERTAKE_NEAR_SPEED)

        # 被超越车辆仍在正前方且横向未让开：硬刹防追尾
        if front is not None and front_gap is not None:
            front_cte, _ = cross_track_error(
                ref_pts, Vector3(front.pos_x, front.pos_y, 0.0))
            fw = float(getattr(front, "width", None) or 1.8)
            lateral_clear = (abs(cte - front_cte)
                             > (ego_w + fw) / 2.0 + 0.3)
            # 只对被超越车仍在正前方的情况硬刹；已经落到车后的前车
            # 不能再触发刹车，否则完成超越后会停在左车道上动弹不得。
            if 0.0 < front_gap <= cfg.OVERTAKE_HARD_GAP and not lateral_clear:
                target = 0.0
                hard_stop = True

        # 目标速度一阶平滑，防止相位切换时顿挫
        if self._ot_smooth_target is None:
            self._ot_smooth_target = target
        self._ot_smooth_target += cfg.OVERTAKE_TARGET_ALPHA * (
            target - self._ot_smooth_target)
        target = self._ot_smooth_target
        if hard_stop:
            target = 0.0

        # ---------------- 纵向执行 ----------------
        throttle, brake = tracking_speed_control(speed, target, cfg)
        if hard_stop:
            # 安全兜底也按 5m/s² 收口，保 |a|≤5 的加分
            vc.throttle, vc.brake = (
                0.0, min(1.0, cfg.MAX_ACCEL / cfg.A_FULL_BRAKE))
        elif self._ot_phase == OvertakePhase.STOPPED:
            vc.throttle, vc.brake = 0.0, cfg.OVERTAKE_BRAKE_CAP
        else:
            vc.throttle, vc.brake = self._ot_pedals(throttle, brake)

        # 起步防卡死：目标要前进却几乎不动，0.8s 后强制补油
        now = msg.scene_status.used_time
        if (not hard_stop
                and self._ot_phase != OvertakePhase.STOPPED
                and target > 0.5 and speed < 0.05):
            if self._ot_stall_since is None:
                self._ot_stall_since = now
            elif now - self._ot_stall_since >= 0.8:
                vc.throttle = max(vc.throttle, 0.75)
                vc.brake = 0.0
        else:
            self._ot_stall_since = None

        # ---------------- 横向执行 ----------------
        if self._ot_phase == OvertakePhase.STOPPED:
            self._ot_smooth_steer += 0.3 * (0.0 - self._ot_smooth_steer)
            vc.steering = self._ot_smooth_steer
        else:
            lookahead = min(
                cfg.OVERTAKE_LOOKAHEAD_MAX,
                cfg.OVERTAKE_LOOKAHEAD_BASE
                + cfg.OVERTAKE_LOOKAHEAD_K * speed)
            steer = steering_control(pos, yaw, speed, ref, cfg,
                                     self._steer_gain,
                                     lookahead=lookahead)
            cte_ref, _ = cross_track_error(ref, pos)
            corr = max(-cfg.OVERTAKE_CTE_MAX,
                       min(cfg.OVERTAKE_CTE_MAX,
                           cfg.OVERTAKE_CTE_GAIN * cte_ref))
            steer = max(-1.0, min(1.0, steer + corr))
            # 横向速度阻尼：正在向左/右漂时提前回一点方向，抑制变道
            # 过冲，减少车角逼近中线/边线的概率。
            tx0, ty0 = self._path_tangent(ref_pts, ego_idx)
            v_lat = (msg.pose_gnss.vel_x * (-ty0)
                     + msg.pose_gnss.vel_y * tx0)
            steer += max(-cfg.OVERTAKE_LAT_DAMP_MAX,
                         min(cfg.OVERTAKE_LAT_DAMP_MAX,
                             cfg.OVERTAKE_LAT_DAMP * v_lat))
            # 自适应转向补偿：只有横向进度明显落后（实车转向偏软）才补，
            # 正常跟踪工况不额外加方向，避免横向加速度和平顺性变差。
            if self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                                  OvertakePhase.SHIFT_RIGHT):
                shift = max(self._ot_shift_dist, 1.0)
                frac = max(0.0, min(1.0, (ego_arc
                                          - self._ot_shift_start_arc)
                                / shift))
                delta = self._ot_shift_to - self._ot_shift_from
                if frac >= cfg.OVERTAKE_ADAPT_MIN_FRAC and abs(delta) > 0.3:
                    expected = smootherstep01(frac)
                    progress = (cte - self._ot_shift_from) / delta
                    if progress < cfg.OVERTAKE_ADAPT_PROGRESS * expected:
                        kick = min(
                            cfg.OVERTAKE_ADAPT_KICK_MAX,
                            cfg.OVERTAKE_ADAPT_KICK
                            * (expected - progress))
                        steer += -kick if delta > 0.0 else kick
            steer = self._overtake_corner_protection(msg, ref_pts, steer)
            self._ot_smooth_steer += cfg.OVERTAKE_STEER_ALPHA * (
                steer - self._ot_smooth_steer)
            vc.steering = self._ot_smooth_steer

        # 转向灯：向左变道/左道超越打左灯，回终点车道打右灯
        vc.left_blinker_on = self._ot_phase in (
            OvertakePhase.SHIFT_LEFT, OvertakePhase.OVERTAKE)
        vc.right_blinker_on = self._ot_phase == OvertakePhase.SHIFT_RIGHT
        return vc

# 复杂路况的代码
    # ==================== 复杂路况超车（规则 2.15，满分 200） ====================
    # 场景 Highway：单方向 4 条 3.5m 行车道，最左侧靠双黄线的车道为高速/超车道。
    # 关键规则：
    #   * 必须从高速车道超越前车；在低速车道（右侧车道）超越算违规；
    #   * 200s 内到达蓝色检查点；压单实线/双黄线/道路边线每类 -20；
    #   * 触碰对手车按 5*v 扣分；|a|<=5 仍有 +10 加分。
    # 做法：先识别同向全部行车道，按横向偏移从右到左排序；高速道取最左侧
    # 行车道。先在本车道跟车（保持跟随间距、匹配前车速度），等左侧有
    # 安全空隙再变道；一次只变一条车道，两条变道之间直行一小段
    # （COMPLEX_LANE_HOLD_TIME），不能连续跨多条车道；在高速道完成
    # 超越后逐条回到终点/起始车道。

    # 兼容旧测试脚本 / 外部探针读取的相位与车道名
    @property
    def _cx_phase(self):
        return self._ot_phase

    @property
    def _cx_lane_idx(self) -> int:
        if not self._cx_lanes:
            return 0
        return min(range(len(self._cx_lanes)),
                   key=lambda i: abs(self._cx_lanes[i][0] - self._last_cte))

    def _cx_lane_off(self, idx: int) -> float:
        return self._cx_lanes[idx][0]

    def _cx_shift_target_off(self, idx: int) -> float:
        """第 idx 条车道的变道目标偏移（高速道内缩，终点道用终点偏移）。"""
        if idx == self._cx_high_idx:
            return self._ot_left_target
        if idx == self._cx_final_idx:
            return self._ot_final_offset
        return self._cx_lane_off(idx)

    def _cx_obstacle_arc(self, ref_pts: list[Vector3],
                         ref_cum: list[float], pos: Vector3, ob,
                         front_range: float, rear_range: float):
        """障碍物相对参考线的 (弧长, 横向偏移, 欧氏距离)；无效返回 None。

        project_on_trajectory 会把轨迹外的点夹到端点：一辆已经开出路线
        几十米的慢车会被误认为“就在前方”，导致控制器一直跟车、永远不
        回车（真实画面表现为在高速道上停到 200s）。这里先用欧氏距离
        粗筛，再排除落在路线末端之外的点。
        """
        ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
        dist = distance_2d(ob_pos, pos)
        if dist > (max(front_range, rear_range)
                   + self.cfg.COMPLEX_OBSTACLE_RANGE_PAD):
            return None
        arc, lat = project_on_trajectory(ref_pts, ref_cum, ob_pos)
        if ref_cum[-1] - arc < 1e-6:
            # 投影落在末端点：沿最后一段切向判断是否真的在路线外
            tx, ty = self._path_tangent(ref_pts, len(ref_pts) - 1)
            dx = ob_pos.x - ref_pts[-1].x
            dy = ob_pos.y - ref_pts[-1].y
            if dx * tx + dy * ty > 1.0:
                return None
        return arc, lat, dist

    def _cx_lane_merge_clear(self, msg: SimCarMsg,
                             ref_pts: list[Vector3],
                             ref_cum: list[float], ego_arc: float,
                             lane_off: float, ego_speed: float,
                             ego_len: float | None = None) -> bool:
        """目标车道能否安全汇入（允许汇入到慢车后面跟车）。

        与“整条车道前后 40/12m 全空”相比：
        - 前方慢车只要留够减速到它车速的距离即可，汇入后由
          _ot_front_in_lane 跟车，不会在低速道超越它；
        - 后方来车按 TTC 判断，避免变道后被追尾（碰撞 5*v）。
        变道口被堵住时返回 False，由调用方等待，而不是压线硬挤。
        """
        cfg = self.cfg
        pos = ego_pos(msg)
        ego_len = float(ego_len if ego_len is not None
                        else (getattr(msg.main_vehicle, "length", None) or 4.5))
        for ob in msg.obstacles:
            if (ob.id == msg.main_vehicle.id
                    or ob.type not in PARK_VEHICLE_TYPES):
                continue
            proj = self._cx_obstacle_arc(
                ref_pts, ref_cum, pos, ob,
                cfg.COMPLEX_MERGE_FRONT_RANGE, cfg.COMPLEX_MERGE_REAR_RANGE)
            if proj is None:
                continue
            arc, cte, _ = proj
            ob_w = float(getattr(ob, "width", None) or 1.8)
            # 中心 + 半车宽包络：横跨两条车道的货车同样算占道
            half_band = cfg.COMPLEX_LANE_HALF + max(ob_w / 2.0 - 0.9, 0.0)
            if abs(cte - lane_off) > half_band:
                continue
            d = arc - ego_arc
            if d > cfg.COMPLEX_MERGE_FRONT_RANGE:
                continue
            if d < -cfg.COMPLEX_MERGE_REAR_RANGE:
                continue
            ob_len = float(getattr(ob, "length", None) or 4.5)
            tx, ty = self._path_tangent(
                ref_pts, closest_point_index(ref_pts, Vector3(
                    ob.pos_x, ob.pos_y, 0.0)))
            v_along = max(0.0, ob.vel_x * tx + ob.vel_y * ty)
            bumper = abs(d) - (ego_len + ob_len) / 2.0
            if d >= 0.0:      # 前方目标
                if bumper < cfg.COMPLEX_MERGE_FRONT_MIN_GAP:
                    return False
                if v_along + 1.0 < ego_speed:
                    # 慢前车：留出从自车车速减到它车速的距离 + 余量
                    need = ((ego_speed * ego_speed - v_along * v_along)
                            / (2.0 * cfg.MAX_ACCEL)) + 2.0
                    if bumper < max(cfg.COMPLEX_MERGE_FRONT_MIN_GAP, need):
                        return False
                # 前车不比自车慢：并到它后面不会被追上，最小间距已检查
            else:             # 后方来车
                if bumper < cfg.COMPLEX_MERGE_REAR_MIN_GAP:
                    return False
                if v_along > ego_speed:
                    closing = max(v_along - ego_speed, 0.1)
                    if bumper / closing < cfg.COMPLEX_MERGE_REAR_TIME:
                        return False
        return True

    def _cx_merge_speed_cap(self, msg: SimCarMsg, ref_pts: list[Vector3],
                            ref_cum: list[float], ego_arc: float,
                            lane_off: float, ego_len: float) -> float:
        """为了能汇入 lane_off 车道跟车，自车允许的最高车速（无车返回 inf）。

        例：终点车道前方 11m 有一辆 3m/s 的慢车，自车 12m/s 冲上去时
        没有足够的刹车距离在它后面汇入，只能被迫在低速道超越它（违规）。
        这里用 v² = v_lead² + 2·a·(gap - 最小跟车间距) 反解自车车速，
        让自车提前减速、稳稳并到慢车后面跟车，而不是从旁边超过去。
        静止车（< COMPLEX_MERGE_MIN_LEAD_SPEED）不参与限速：它应当
        在高速道上被超越，不能因此停在高速道上不走。
        """
        cfg = self.cfg
        pos = ego_pos(msg)
        cap = float("inf")
        half_band = cfg.COMPLEX_LANE_HALF + 0.5
        for ob in msg.obstacles:
            if (ob.id == msg.main_vehicle.id
                    or ob.type not in PARK_VEHICLE_TYPES):
                continue
            proj = self._cx_obstacle_arc(
                ref_pts, ref_cum, pos, ob,
                cfg.COMPLEX_MERGE_FRONT_RANGE, 0.0)
            if proj is None:
                continue
            arc, cte, _ = proj
            if abs(cte - lane_off) > half_band:
                continue
            d = arc - ego_arc
            if not (0.0 < d <= cfg.COMPLEX_MERGE_FRONT_RANGE):
                continue
            ob_len = float(getattr(ob, "length", None) or 4.5)
            bumper = d - (ego_len + ob_len) / 2.0
            if bumper <= 0.0:
                return 0.0
            tx, ty = self._path_tangent(
                ref_pts, closest_point_index(ref_pts, Vector3(
                    ob.pos_x, ob.pos_y, 0.0)))
            v_along = max(0.0, ob.vel_x * tx + ob.vel_y * ty)
            if v_along < cfg.COMPLEX_MERGE_MIN_LEAD_SPEED:
                continue
            room = max(bumper - cfg.COMPLEX_MERGE_FRONT_MIN_GAP, 0.0)
            v_max = math.sqrt(v_along * v_along
                              + 2.0 * cfg.MAX_ACCEL * room)
            cap = min(cap, v_max)
        return cap

    def _cx_return_speed_limit(self, speed: float, remaining: float,
                               n_ret: int, k_step: float) -> float:
        """逐条回车道时，当前速度允许降到的目标车速。

        回车道需要：
            制动距离 (v0²-v²)/(2a) + n 段 S 形 n·k·v + (n-1) 段直行
        之和不超过剩余距离。直接解这个二次方程，避免“先减速到能
        变道”的迟滞：剩余距离越短，返回车速越低，直到最小蠕动速度。
        """
        cfg = self.cfg
        n_ret = max(n_ret, 1)
        denom = (n_ret * max(k_step, 0.1)
                 + max(n_ret - 1, 0) * cfg.COMPLEX_LANE_HOLD_TIME)
        avail = max(remaining - cfg.COMPLEX_RETURN_RESERVE, 0.0)
        direct = max(avail / denom, cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED)
        if speed <= direct:
            return direct
        a = cfg.MAX_ACCEL
        disc = (a * a * denom * denom
                - 2.0 * a * avail + speed * speed)
        if disc <= 0.0:
            return cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED
        return max(a * denom - math.sqrt(disc),
                   cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED)

    def _cx_static_ahead(self, msg: SimCarMsg, ref_pts: list[Vector3],
                         ref_cum: list[float], ego_arc: float,
                         lane_off: float, dist: float) -> bool:
        """目标车道前方有没有静止障碍物（锥桶/停车/抛锚车）。

        静止障碍物不能“汇入到它后面跟车”——跟着它只会停在原地，
        永远到不了检查点。必须先在高速道把它超越，再回终点车道。
        """
        cfg = self.cfg
        pos = ego_pos(msg)
        half_band = cfg.COMPLEX_LANE_HALF + 0.5
        for ob in msg.obstacles:
            if (ob.id == msg.main_vehicle.id
                    or ob.type not in PARK_VEHICLE_TYPES):
                continue
            proj = self._cx_obstacle_arc(
                ref_pts, ref_cum, pos, ob, dist, 0.0)
            if proj is None:
                continue
            arc, cte, _ = proj
            if abs(cte - lane_off) > half_band:
                continue
            d = arc - ego_arc
            if not (0.0 < d <= dist):
                continue
            tx, ty = self._path_tangent(
                ref_pts, closest_point_index(ref_pts, Vector3(
                    ob.pos_x, ob.pos_y, 0.0)))
            v_along = max(0.0, ob.vel_x * tx + ob.vel_y * ty)
            if v_along < cfg.COMPLEX_MERGE_MIN_LEAD_SPEED:
                return True
        return False

    def _cx_lane_lead_gap(self, msg: SimCarMsg, ref_pts: list[Vector3],
                          ref_cum: list[float], ego_arc: float,
                          lane_off: float, dist: float):
        """目标车道前方最近障碍的保险杠间距（None=前方无车）。

        只看前方：后方来车不应当触发“降速等待”，否则自车越等
        越慢、后车反而追上来，容易在相邻车道被追尾。
        """
        cfg = self.cfg
        pos = ego_pos(msg)
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        half_band = cfg.COMPLEX_LANE_HALF + 0.5
        best = None
        for ob in msg.obstacles:
            if (ob.id == msg.main_vehicle.id
                    or ob.type not in PARK_VEHICLE_TYPES):
                continue
            proj = self._cx_obstacle_arc(
                ref_pts, ref_cum, pos, ob, dist, 0.0)
            if proj is None:
                continue
            arc, cte, _ = proj
            if abs(cte - lane_off) > half_band:
                continue
            d = arc - ego_arc
            if not (0.0 < d <= dist):
                continue
            ob_len = float(getattr(ob, "length", None) or 4.5)
            bumper = d - (ego_len + ob_len) / 2.0
            if best is None or bumper < best:
                best = bumper
        return best

    def _cx_begin_shift(self, ego_arc: float, speed: float, cte: float,
                        idx: int, phase: OvertakePhase,
                        blocker_gap: float | None = None,
                        room: float | None = None,
                        lead_speed: float | None = None):
        """进入复杂路况变道，并按可用纵向空间/车速规划 S 形长度。

        S 形纵向长度 L = v·√(6·Δ/a_lat)，车速越高 L 越长。前车很近时
        若仍按 9m/s 规划，S 形还没横移完就追上前车；旧代码随后把目标
        车速压到前车速度 0，结果停在原地、变道永远走不完。这里按
        “在碰到障碍物前完成横移”反算规划车速，必要时先降速再横移。

        逐条向左准备变道时（lead_speed 给出前车速度）规划车速不超过
        前车速度 + 1m/s：横移过程中不会一路追上并被迫在低速道超车，
        等真正进入高速道后再加速超越。
        """
        cfg = self.cfg
        target_off = self._cx_shift_target_off(idx)
        delta = abs(target_off - cte)
        # 一次跨≥2 条车道：S 形只用按总横向距离算一次，比逐条变道
        # 省掉大量纵向距离；此时不能再把规划车速压到“前车+3m/s”，
        # 因为 fit 公式已按总横移时间保证横移完成前不会超越前车。
        multi = abs(idx - self._cx_target_idx) > 1
        k = math.sqrt(6.0 * max(delta, 1.0) / cfg.OVERTAKE_LAT_ACCEL)
        if phase == OvertakePhase.SHIFT_LEFT:
            # 连续横移按最高车速规划 S 形：横移期间可以一边加速一边横移，
            # 只要 fit 保证横移完成前不超越前车即可。按 9m/s 规划会让车
            # 在变道段一直压着 9m/s，白损失纵向距离（短地图追不回来）。
            plan_speed = max(
                speed,
                cfg.COMPLEX_MAX_SPEED if multi
                else cfg.COMPLEX_APPROACH_SPEED)
            if lead_speed is not None and not multi:
                # 逐条向左准备：允许略快于前车，靠近但不超越；
                # 静止障碍物：只用最小蠕动速度完成横移。
                lead_target = (
                    lead_speed + cfg.COMPLEX_PREP_SPEED_MARGIN
                    if lead_speed >= cfg.COMPLEX_MERGE_MIN_LEAD_SPEED
                    else cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED)
                plan_speed = min(
                    plan_speed,
                    max(lead_target, cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED))
            if blocker_gap is not None:
                # 前车也在前进：变道期间它会往前走，S 形终点相对前车
                # 拉开，因此按「前车速度 + 剩余间距/k」反解，而不是
                # 要求自车降到前车速度才能完成横移。
                lead = lead_speed or 0.0
                gap_margin = (
                    cfg.COMPLEX_PREP_GAP_MARGIN
                    if lead >= cfg.COMPLEX_MERGE_MIN_LEAD_SPEED
                    else cfg.COMPLEX_SHIFT_ROOM_MARGIN)
                fit = (lead
                       + max(blocker_gap - gap_margin, 0.5) / k)
                plan_speed = min(plan_speed,
                                 max(fit, cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED))
        else:
            plan_speed = max(speed, cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED)
            if room is not None:
                fit = max(room, 0.5) / k
                plan_speed = min(plan_speed,
                                 max(fit, cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED))
        # 变道期间把车速锁在规划值：S 形长度是按这个车速规划的，
        # 实际车速更高会让横向加速度按 v² 增长、超过 5m/s²。
        self._cx_shift_speed_cap = plan_speed
        if speed > plan_speed + cfg.COMPLEX_SHIFT_SPEED_SLACK:
            # 当前车速还太快：先在原车道降速，下一帧再开始变道。
            # 调用方保持原相位即可，速度环会按 _cx_shift_speed_cap 刹车。
            # 注意不能先改 _cx_target_idx，否则 WAIT 相位会误以为已经
            # 变到目标车道，下一帧直接跳过相邻车道。
            return False
        self._cx_target_idx = idx
        self._cx_multi_shift = multi
        self._ot_begin_shift(ego_arc, plan_speed, cte, target_off, phase,
                             min_speed=cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED,
                             min_dist=cfg.COMPLEX_SHIFT_MIN_DIST,
                             max_dist=cfg.COMPLEX_SHIFT_MAX_DIST)
        return True

    def _cx_lane_clear(self, msg: SimCarMsg, ref_pts: list[Vector3],
                       ref_cum: list[float], ego_arc: float,
                       lane_off: float,
                       ego_speed: float | None = None) -> bool:
        """目标车道能否安全汇入（允许汇入到慢车后面跟车）。"""
        speed = (max(0.0, msg.main_vehicle.speed)
                 if ego_speed is None else ego_speed)
        return self._cx_lane_merge_clear(
            msg, ref_pts, ref_cum, ego_arc, lane_off, speed)

    def _cx_lanes_clear(self, msg: SimCarMsg, ref_pts: list[Vector3],
                        ref_cum: list[float], ego_arc: float,
                        from_idx: int, to_idx: int,
                        ego_speed: float) -> bool:
        """连续跨 lanes 时，途经的每一条车道都必须能安全汇入。"""
        if from_idx == to_idx:
            return True
        step = 1 if to_idx > from_idx else -1
        for i in range(from_idx + step, to_idx + step, step):
            if not self._cx_lane_clear(msg, ref_pts, ref_cum, ego_arc,
                                       self._cx_shift_target_off(i),
                                       ego_speed):
                return False
        return True

    def _cx_overtake_feasible(self, remaining: float,
                              blocker_gap: float | None,
                              blocker_v: float | None) -> bool:
        """按剩余里程粗估能否完成“追上→高速道超越→回终点道”。

        追不上就别先并到高速道：否则高速道开到检查点才发现终点在
        低速道，场景直接失败。按最高车速匀速追赶估一个下界即可。
        """
        cfg = self.cfg
        if not math.isfinite(remaining) or blocker_gap is None:
            return True
        v_lead = max(0.0, blocker_v or 0.0)
        vmax = cfg.COMPLEX_MAX_SPEED
        if v_lead >= vmax - 0.5:
            return False
        # 追上前车（保险杠间距归零）所需里程 + 完成超越的车身长度
        catch = (max(blocker_gap, 0.0) * vmax / (vmax - v_lead)
                 + 6.0)
        # 超越后还要回到终点车道（终点在高速道时不用回）
        if self._cx_final_idx == self._cx_high_idx:
            ret = 0.0
        else:
            delta = abs(self._cx_shift_target_off(self._cx_high_idx)
                        - self._ot_final_offset)
            k = math.sqrt(6.0 * max(delta, 1.0)
                          / cfg.OVERTAKE_LAT_ACCEL)
            # 回车道实际会按剩余距离降速，不按最高车速估算
            ret = min(vmax, 10.0) * k + cfg.COMPLEX_RETURN_MARGIN
        return catch + ret <= remaining

    def _cx_track_blocker(self, msg: SimCarMsg, ref_pts: list[Vector3],
                          ref_cum: list[float], ego_arc: float):
        """跟踪本侧车道前方最近的车辆/静态障碍（被超越目标）。

        不只看本车道：同向车道上更慢的前车也算，确保变到高速道后
        一次性把它们全部超越，而不是在低速道顺手超过去。

        每帧校验已锁定目标：车辆驶出路线/超出搜索范围/已被超越时
        立即释放并重新锁定下一辆。旧代码只按 id 跟踪，开到路线尽头
        的车投影会被夹到末端，误判成“一直有前车堵着”。
        """
        cfg = self.cfg
        right_off = self._cx_lane_off(0)
        left_off = self._cx_lane_off(self._cx_high_idx)
        pos = ego_pos(msg)

        def valid(cand):
            proj = self._cx_obstacle_arc(
                ref_pts, ref_cum, pos, cand,
                cfg.COMPLEX_FRONT_RANGE, 0.0)
            if proj is None:
                return None
            arc, cte, _ = proj
            if not (right_off - 2.0 <= cte <= left_off + 2.0):
                return None
            return arc

        ob = None
        arc = None
        if self._cx_blocker_id is not None:
            cand = self._ot_find_obstacle(msg, self._cx_blocker_id)
            if cand is not None:
                arc = valid(cand)
            if arc is None:
                self._cx_blocker_id = None
                self._cx_blocker_arc = None
            else:
                flen = float(getattr(cand, "length", None) or 4.5)
                if arc + flen / 2.0 < ego_arc - 0.5:
                    # 已经完全落到车后：记一次有效超越，重新锁定下一辆
                    self._cx_passed_ids.add(cand.id)
                    self._cx_blocker_id = None
                    self._cx_blocker_arc = None
                    arc = None
                else:
                    ob = cand
        if ob is None:
            best = None
            best_d = float("inf")
            for cand in msg.obstacles:
                if (cand.id == msg.main_vehicle.id
                        or cand.type not in PARK_VEHICLE_TYPES
                        or cand.id in self._cx_passed_ids):
                    continue
                cand_arc = valid(cand)
                if cand_arc is None:
                    continue
                d = cand_arc - ego_arc
                if not (0.5 <= d <= cfg.COMPLEX_FRONT_RANGE):
                    continue
                if d < best_d:
                    best_d, best, arc = d, cand, cand_arc
            if best is not None:
                self._cx_blocker_id = best.id
                print(f"[复杂超车] 锁定本侧前方障碍 id={best.id} "
                      f"type={best.type} 间距 {best_d:.1f}m")
            ob = best
        if ob is None or arc is None:
            return None, None, None
        ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
        tx, ty = self._path_tangent(
            ref_pts, closest_point_index(ref_pts, ob_pos))
        v_along = max(0.0, ob.vel_x * tx + ob.vel_y * ty)
        self._cx_blocker_arc = arc
        return ob, arc, v_along

    def _cx_passed(self, blocker, blocker_arc, ego_arc: float,
                   ego_len: float) -> bool:
        if blocker is None or blocker_arc is None:
            return (ego_arc - self._ot_shift_start_arc
                    >= self._ot_shift_dist + 12.0)
        flen = float(getattr(blocker, "length", None) or 4.5)
        need = ((ego_len + flen) / 2.0
                + self.cfg.OVERTAKE_PASS_CLEARANCE)
        return ego_arc - blocker_arc >= need

    def _cx_linked_lanes(self, base_lane, pos: Vector3,
                         bx: float, by: float) -> list:
        """沿 leftLane/rightLane 链接收集同向行车道，返回右→左顺序。

        平台地图的 leftLane/rightLane 链接通常比纯几何扫描可靠；
        跨到对向车道（切向相反）时立刻停止。
        """
        cfg = self.cfg
        chain = [base_lane]
        seen = {id(base_lane)}
        for attr, at_front in (("left_lane_id", False),
                               ("right_lane_id", True)):
            cur = base_lane
            for _ in range(cfg.COMPLEX_MAX_LANE_CHANGES + 1):
                lid = getattr(cur, attr, "") or ""
                item = self._lane_by_id.get(lid)
                if item is None or id(item[0]) in seen:
                    break
                lane, pts, _ = item
                cand_idx = closest_point_index(pts, pos)
                tx, ty = self._path_tangent(pts, cand_idx)
                if tx * bx + ty * by < 0.5:   # 跨到对向车道就停
                    break
                if at_front:
                    chain.insert(0, lane)
                else:
                    chain.append(lane)
                seen.add(id(lane))
                cur = lane
        return chain

    def _measure_complex_geometry(self, msg: SimCarMsg,
                                  traj: list[Vector3],
                                  pos: Vector3, yaw: float):
        """识别同向行车道、高速道、终点道和不可跨越边界。"""
        cfg = self.cfg
        ego_idx = closest_point_index(traj, pos)
        ego_width = float(getattr(msg.main_vehicle, "width", None) or 1.8)
        base = self._nearest_lane(pos, yaw)

        if base is None:
            # 无车道数据：退化为单车道超车兜底
            self._ot_use_lane_path = False
            self._ot_ref_path = traj
            self._ot_ref_cum = arc_lengths(traj)
            self._ot_base_lane = None
            self._ot_base_offset = 0.0
            self._ot_left_offset = cfg.OVERTAKE_DEFAULT_LANE_WIDTH
            self._ot_left_target = (self._ot_left_offset
                                    - cfg.OVERTAKE_SHIFT_INSET)
            self._ot_final_offset = 0.0
            self._ot_left_border = None
            self._ot_right_border = None
            self._ot_finish_arc = self._resolve_finish_arc(
                msg, traj, self._ot_ref_cum)
            self._cx_lanes = []
            self._cx_base_idx = self._cx_high_idx = 0
            self._cx_final_idx = self._cx_target_idx = 0
            self._cx_geometry_done = True
            self._ot_geometry_done = True
            print("[复杂超车几何] 无车道数据，按单车道兜底")
            return

        base_lane, base_pts, base_cum = base
        self._ot_use_lane_path = self._trajectory_leaves_lane(
            traj, base_pts, base_cum, ego_idx)
        if self._ot_use_lane_path:
            ref_pts, ref_cum = base_pts, base_cum
        else:
            ref_pts, ref_cum = traj, arc_lengths(traj)
        ref_idx = closest_point_index(ref_pts, pos)
        self._ot_ref_path = ref_pts
        self._ot_ref_cum = ref_cum
        self._ot_base_lane = base_lane
        self._ot_base_offset = (0.0 if self._ot_use_lane_path
                                else self._offset_of(base_pts, ref_pts, ref_idx))

        # 同向行车道：优先沿 leftLane/rightLane 链接收集（平台地图最可靠），
        # 链接缺失/不足两条时再用几何扫描兜底。
        bx, by = self._path_tangent(
            base_pts, closest_point_index(base_pts, pos))
        lanes: list[tuple[float, object, list[Vector3], list[float]]] = []
        for lane_obj in self._cx_linked_lanes(base_lane, pos, bx, by):
            item = self._lane_by_id.get(getattr(lane_obj, "id", ""))
            if item is None:
                continue
            _, pts, cum = item
            width = float(getattr(lane_obj, "width", None) or 0.0)
            if width < cfg.COMPLEX_LANE_MIN_WIDTH:
                continue
            off = self._offset_of(pts, ref_pts, ref_idx)
            lanes.append((off, lane_obj, pts, cum))
        if len(lanes) < 2:
            lanes = []
            for lane, pts, cum in self._lane_index:
                if len(pts) < 2:
                    continue
                width = float(getattr(lane, "width", None) or 0.0)
                if width < cfg.COMPLEX_LANE_MIN_WIDTH:
                    continue
                cand_idx = closest_point_index(pts, pos)
                tx, ty = self._path_tangent(pts, cand_idx)
                if tx * bx + ty * by < 0.5:
                    continue
                off = self._offset_of(pts, ref_pts, ref_idx)
                if abs(off - self._ot_base_offset) > cfg.COMPLEX_LANE_MAX_OFFSET:
                    continue
                if any(abs(o - off) < 0.6 for o, _, _, _ in lanes):
                    continue
                lanes.append((off, lane, pts, cum))
        lanes.sort(key=lambda item: item[0])
        base_idx = next((i for i, item in enumerate(lanes)
                         if item[1] is base_lane), None)
        if base_idx is None:
            lanes.append((self._ot_base_offset, base_lane, base_pts, base_cum))
            lanes.sort(key=lambda item: item[0])
            base_idx = next(i for i, item in enumerate(lanes)
                            if item[1] is base_lane)
        self._cx_lanes = lanes
        self._cx_base_idx = base_idx
        # 高速车道 = 最左侧同向行车道（Highway 地图靠双黄线的那条）。
        # 最多跨 COMPLEX_MAX_LANE_CHANGES 条，防止把并行道路的车道当成高速道。
        self._cx_high_idx = min(
            len(lanes) - 1,
            base_idx + cfg.COMPLEX_MAX_LANE_CHANGES)
        self._cx_target_idx = base_idx

        # 终点车道
        ep = msg.scene_status.end_point
        final_idx = base_idx
        if ep is not None:
            idx = closest_point_index(ref_pts, ep)
            tx, ty = self._path_tangent(ref_pts, idx)
            lane = self._nearest_lane(ep, math.atan2(ty, tx))
            if lane is not None:
                found = next((i for i, item in enumerate(lanes)
                              if item[1] is lane[0]), None)
                if found is not None:
                    final_idx = found
            if final_idx == base_idx:
                cte_end, _ = cross_track_error(ref_pts, ep)
                final_idx = min(
                    range(len(lanes)),
                    key=lambda i: abs(lanes[i][0] - cte_end))
        self._cx_final_idx = final_idx

        high_off = lanes[self._cx_high_idx][0]
        final_off = lanes[final_idx][0]
        self._ot_left_offset = high_off
        self._ot_left_target = high_off - cfg.COMPLEX_HIGH_INSET
        self._ot_final_offset = (self._ot_left_target
                                 if final_idx == self._cx_high_idx
                                 else final_off)

        # 硬边界：高速道左边界（双黄线/中线）、最右车道右边界（道路边线）
        high_lane = lanes[self._cx_high_idx][1]
        right_lane = lanes[0][1]
        left_border_pts = self._border_points(high_lane, "left_border")
        right_border_pts = self._border_points(right_lane, "right_border")
        self._ot_left_border = (
            self._offset_of(left_border_pts, ref_pts, ref_idx)
            if len(left_border_pts) >= 2 else None)
        self._ot_right_border = (
            self._offset_of(right_border_pts, ref_pts, ref_idx)
            if len(right_border_pts) >= 2 else None)
        if self._ot_left_border is not None:
            max_target = (self._ot_left_border - ego_width / 2.0
                          - cfg.OVERTAKE_EDGE_MARGIN)
            self._ot_left_target = min(self._ot_left_target, max_target)
            if final_idx == self._cx_high_idx:
                self._ot_final_offset = self._ot_left_target

        self._ot_finish_arc = self._resolve_finish_arc(msg, ref_pts, ref_cum)
        self._cx_geometry_done = True
        self._ot_geometry_done = True
        print(f"[复杂超车几何] 车道偏移="
              f"{[round(item[0], 2) for item in lanes]} "
              f"base={base_idx} high={self._cx_high_idx} "
              f"final={final_idx} target={self._ot_left_target:+.2f} "
              f"final_off={self._ot_final_offset:+.2f} "
              f"左边界={self._ot_left_border} 右边界={self._ot_right_border} "
              f"finish_arc={self._ot_finish_arc:.1f}m")

    def _cx_move_toward_final(self, msg: SimCarMsg,
                              ref_pts: list[Vector3],
                              ref_cum: list[float], ego_arc: float,
                              speed: float, cte: float):
        """没有前车时，逐条变到终点车道；已到则进入 FINISH。"""
        if self._cx_target_idx == self._cx_final_idx:
            self._ot_phase = OvertakePhase.FINISH
            return
        step = 1 if self._cx_target_idx < self._cx_final_idx else -1
        nxt = self._cx_target_idx + step
        nxt_off = self._cx_shift_target_off(nxt)
        if self._cx_lane_clear(msg, ref_pts, ref_cum, ego_arc, nxt_off,
                               speed):
            self._cx_begin_shift(
                ego_arc, speed, cte, nxt,
                OvertakePhase.SHIFT_LEFT if step > 0
                else OvertakePhase.SHIFT_RIGHT)
        else:
            self._ot_phase = (OvertakePhase.WAIT_LEFT if step > 0
                              else OvertakePhase.WAIT_RIGHT)
            self._ot_shift_to = self._cx_shift_target_off(
                self._cx_target_idx)

    def _control_complex_overtake(self, msg: SimCarMsg) -> VehicleControl:
        """复杂路况超车：多车道高速，从高速车道超越，低速车道超车违规。"""
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        traj = self._steer_trajectory(msg)
        # 与左侧超车一致：静态 route 才是完整路线，推荐轨迹可能只是窗口
        if self._static is not None and len(self._static.route) >= 2:
            traj = self._static.route
        if len(traj) < 2:
            return self._control_cruise(msg)
        if not self._cx_geometry_done:
            route_pts = (len(self._static.route)
                         if self._static is not None else 0)
            print(f"[复杂超车] 参考路线: 静态route={route_pts}点, "
                  f"推荐轨迹={len(msg.trajectory)}点")
            self._measure_complex_geometry(msg, traj, pos, yaw)
        # 无车道数据时退化为左侧车道超车，避免空车道索引导致崩溃
        if not self._cx_lanes:
            return self._control_overtake(msg)
        ref = self._ot_ref_path
        cum = self._ot_ref_cum
        if len(ref) < 2:
            return self._control_cruise(msg)
        ego_idx = closest_point_index(ref, pos)
        ego_arc = cum[ego_idx]
        cte = cross_track_error(ref, pos)[0]

        cfg = self.cfg
        final_off = self._ot_final_offset
        high_off = self._cx_shift_target_off(self._cx_high_idx)
        in_high_lane = abs(cte - high_off) <= 0.6
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        ego_w = float(getattr(msg.main_vehicle, "width", None) or 1.8)
        now = msg.scene_status.used_time
        if self._ot_phase != self._cx_last_phase:
            self._cx_last_phase = self._ot_phase
            self._cx_phase_since = now

        blocker, blocker_arc, blocker_v = self._cx_track_blocker(
            msg, ref, cum, ego_arc)
        blocker_gap = None
        if blocker is not None and blocker_arc is not None:
            flen = float(getattr(blocker, "length", None) or 4.5)
            blocker_gap = blocker_arc - ego_arc - (ego_len + flen) / 2.0
        remaining = (self._ot_finish_arc - ego_arc
                     if self._ot_finish_arc is not None else float("inf"))
        ep = msg.scene_status.end_point
        d_end = distance_2d(pos, ep) if ep is not None else None
        if cfg.OVERTAKE_STOP_AT_END:
            if d_end is not None:
                at_end = d_end <= cfg.OVERTAKE_STOP_DIST
            else:
                at_end = remaining <= cfg.OVERTAKE_STOP_DIST
            if at_end:
                self._ot_phase = OvertakePhase.STOPPED

        # ---------------- 相位切换 ----------------
        # 本帧为「先减速到可安全变道」设置的车速上限（None 表示不限）
        phase_speed_cap: float | None = None

        if self._ot_phase == OvertakePhase.FOLLOW:
            # 剩余里程不足以“追上→高速道超越→回终点道”时不要先并到
            # 高速道，否则会在高速道开到检查点、终点却在低速道。
            overtake_ok = self._cx_overtake_feasible(
                remaining, blocker_gap, blocker_v)
            if blocker is None:
                self._cx_move_toward_final(
                    msg, ref, cum, ego_arc, speed, cte)
            elif (blocker_v is not None
                  and blocker_v + 1.0 < cfg.COMPLEX_MAX_SPEED
                  and overtake_ok):
                if self._cx_target_idx < self._cx_high_idx:
                    want = (blocker_gap is not None
                            and blocker_gap <= cfg.COMPLEX_TRIGGER_GAP)
                    started = False
                    tried_combined = False
                    combined_ok = False
                    if (want and cfg.COMPLEX_COMBINED_SHIFT
                            and self._cx_target_idx + 1
                            < self._cx_high_idx):
                        # 一次连续横移到高速道：途经车道都安全才做，
                        # S 形按总横移量规划，比逐条变道省纵向距离。
                        tried_combined = True
                        combined_ok = self._cx_lanes_clear(
                            msg, ref, cum, ego_arc, self._cx_target_idx,
                            self._cx_high_idx, speed)
                        if combined_ok:
                            started = self._cx_begin_shift(
                                ego_arc, speed, cte, self._cx_high_idx,
                                OvertakePhase.SHIFT_LEFT,
                                blocker_gap=blocker_gap,
                                lead_speed=blocker_v)
                            if not started:
                                # 车速还没降到可横移值：本帧先减速，
                                # 下一帧继续尝试连续横移，不回退单步。
                                phase_speed_cap = (
                                    self._cx_shift_speed_cap)
                    if (want and not started
                            and not (tried_combined and combined_ok)
                            and (not cfg.COMPLEX_COMBINED_SHIFT
                                 or self._cx_target_idx + 1
                                 >= self._cx_high_idx
                                 or self._cx_lane_clear(
                                     msg, ref, cum, ego_arc,
                                     self._cx_shift_target_off(
                                         self._cx_target_idx + 1),
                                     speed))):
                        # 不能连续横移（中间车道被占）时退回逐条变道
                        nxt = self._cx_target_idx + 1
                        nxt_off = self._cx_shift_target_off(nxt)
                        # S 形垂直长度与车速成正比：前车很近时必须先
                        # 降到能在它前面完成横移的速度，再开始变道。
                        delta = abs(nxt_off - cte)
                        kk = math.sqrt(6.0 * max(delta, 1.0)
                                       / cfg.OVERTAKE_LAT_ACCEL)
                        lead = blocker_v or 0.0
                        gap_margin = (
                            cfg.COMPLEX_PREP_GAP_MARGIN
                            if lead >= cfg.COMPLEX_MERGE_MIN_LEAD_SPEED
                            else cfg.COMPLEX_SHIFT_ROOM_MARGIN)
                        fit = lead + max(blocker_gap - gap_margin, 0.5) / kk
                        plan = min(
                            max(speed, cfg.COMPLEX_APPROACH_SPEED),
                            max(lead + cfg.COMPLEX_PREP_SPEED_MARGIN,
                                cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED),
                            max(fit, cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED))
                        if speed <= plan + cfg.COMPLEX_SHIFT_SPEED_SLACK:
                            if not self._cx_begin_shift(
                                    ego_arc, speed, cte, nxt,
                                    OvertakePhase.SHIFT_LEFT,
                                    blocker_gap=blocker_gap,
                                    lead_speed=blocker_v):
                                phase_speed_cap = plan
                        else:
                            phase_speed_cap = plan
                else:
                    # 已在高速道：接近后超越
                    if (blocker_gap is not None
                            and blocker_gap <= cfg.COMPLEX_TRIGGER_GAP):
                        self._ot_phase = OvertakePhase.OVERTAKE
            else:
                # 前车不慢/追不上：不再向左，回到终点车道走完检查点
                self._cx_move_toward_final(
                    msg, ref, cum, ego_arc, speed, cte)

        elif self._ot_phase == OvertakePhase.SHIFT_LEFT:
            target_off = self._cx_shift_target_off(self._cx_target_idx)
            traveled = ego_arc - self._ot_shift_start_arc
            if (traveled >= self._ot_shift_dist
                    and abs(cte - target_off) <= 0.6):
                if self._cx_target_idx >= self._cx_high_idx:
                    self._ot_phase = OvertakePhase.OVERTAKE
                else:
                    # 一条车道变完：先直行一小段，不能连续变道
                    self._ot_phase = OvertakePhase.WAIT_LEFT
                    self._ot_shift_to = target_off
                    self._cx_lane_hold_until_time = (
                        now + cfg.COMPLEX_LANE_HOLD_TIME)
            elif (traveled >= self._ot_shift_dist + 25.0
                  or (now - self._cx_phase_since
                      >= cfg.COMPLEX_SHIFT_STALL_TIMEOUT
                      and speed < 0.3)):
                # 目标设为高速道不代表车辆已经到位；超时/被堵死时按实际
                # 横向位置决定。等待时参考线保持当前横向位置，不能继续
                # 指向被静止车堵住的高速道，否则会停在两车道之间死锁。
                stalled = (now - self._cx_phase_since
                           >= cfg.COMPLEX_SHIFT_STALL_TIMEOUT
                           and speed < 0.3)
                if in_high_lane and self._cx_target_idx >= self._cx_high_idx:
                    self._ot_phase = OvertakePhase.OVERTAKE
                elif stalled and self._cx_target_idx > self._cx_final_idx:
                    # 目标车道被堵死且自车已停住：直接放弃向左，开始
                    # 逐条回终点车道（WAIT_LEFT 再试一次还会被卡住）。
                    self._ot_phase = OvertakePhase.WAIT_RIGHT
                else:
                    self._ot_phase = OvertakePhase.WAIT_LEFT
                self._ot_shift_to = cte

        elif self._ot_phase == OvertakePhase.WAIT_LEFT:
            wait_long = (now - self._cx_phase_since
                         >= cfg.COMPLEX_BLOCKED_TIMEOUT)
            hold_ok = now >= self._cx_lane_hold_until_time
            if hold_ok and wait_long and self._cx_target_idx > self._cx_final_idx:
                # 目标车道长时间进不去（常见于高速道被静止车堵死）：
                # 放弃继续向左，先逐条回到终点车道，至少完成检查点。
                nxt = self._cx_target_idx - 1
                nxt_off = self._cx_shift_target_off(nxt)
                room = (max(remaining - cfg.COMPLEX_RETURN_RESERVE, 0.0)
                        if math.isfinite(remaining) else None)
                if self._cx_lane_clear(msg, ref, cum, ego_arc,
                                       nxt_off, speed):
                    self._cx_begin_shift(
                        ego_arc, speed, cte, nxt,
                        OvertakePhase.SHIFT_RIGHT, room=room)
                else:
                    self._ot_phase = OvertakePhase.WAIT_RIGHT
                    self._ot_shift_to = self._cx_shift_target_off(
                        self._cx_target_idx)
            elif not hold_ok:
                # 两条变道之间保持直行，不能连续变道
                pass
            elif self._cx_target_idx < self._cx_high_idx:
                nxt = self._cx_target_idx + 1
                nxt_off = self._cx_shift_target_off(nxt)
                if self._cx_lane_clear(msg, ref, cum, ego_arc,
                                       nxt_off, speed):
                    self._cx_begin_shift(
                        ego_arc, speed, cte, nxt,
                        OvertakePhase.SHIFT_LEFT,
                        blocker_gap=blocker_gap,
                        lead_speed=blocker_v)
            else:
                if in_high_lane:
                    self._ot_phase = OvertakePhase.OVERTAKE
                elif self._cx_lane_clear(
                        msg, ref, cum, ego_arc, high_off, speed):
                    self._cx_begin_shift(
                        ego_arc, speed, cte, self._cx_high_idx,
                        OvertakePhase.SHIFT_LEFT,
                        blocker_gap=blocker_gap,
                        lead_speed=blocker_v)

        elif self._ot_phase == OvertakePhase.OVERTAKE:
            passed = self._cx_passed(
                blocker, blocker_arc, ego_arc, ego_len)
            if passed and blocker is not None:
                self._cx_passed_ids.add(blocker.id)
            if self._cx_final_idx == self._cx_high_idx:
                if passed or blocker is None:
                    self._ot_phase = OvertakePhase.FINISH
            else:
                # 只有当前被跟踪的前车已超越（或已无前车/剩余里程
                # 追不上）才允许回终点车道；否则会提前并回低速道，
                # 从后面跟着下一辆慢车走，完不成超车。
                blocker_ok = (blocker is None or passed
                              or not self._cx_overtake_feasible(
                                  remaining, blocker_gap, blocker_v))
                n_ret = self._cx_target_idx - self._cx_final_idx
                nxt = self._cx_target_idx - 1
                nxt_off = self._cx_shift_target_off(nxt)
                ahead_range = (min(cfg.COMPLEX_RETURN_CLEAR_DIST,
                                   max(remaining, 0.0))
                               if math.isfinite(remaining)
                               else cfg.COMPLEX_RETURN_CLEAR_DIST)
                # 高速道被一辆静止车堵死时等不出结果：超车需要本车道
                # 有前车，但它不动就永远追不上。超时后放弃超车，先回
                # 终点车道走完检查点（宁可丢违规分也不要 200s 超时 0 分）。
                stalled = (not passed and blocker is not None
                           and blocker_gap is not None
                           and 0.0 < blocker_gap <= cfg.COMPLEX_BLOCKED_GAP
                           and (blocker_v or 0.0) < 1.0)
                now = msg.scene_status.used_time
                if stalled:
                    if self._cx_blocked_since is None:
                        self._cx_blocked_since = now
                    elif (now - self._cx_blocked_since
                          >= cfg.COMPLEX_BLOCKED_TIMEOUT):
                        blocker_ok = True
                else:
                    self._cx_blocked_since = None

                static_next = False
                if blocker_ok:
                    # 途经的每条车道前方都不能有静止锥桶/抛锚车：必须
                    # 在高速道把它们全部超越后再回终点车道。
                    for i in range(self._cx_final_idx,
                                   self._cx_target_idx):
                        if self._cx_static_ahead(
                                msg, ref, cum, ego_arc,
                                self._cx_shift_target_off(i),
                                ahead_range):
                            static_next = True
                            break

                combined_wait = False
                if (blocker_ok and not static_next
                        and cfg.COMPLEX_COMBINED_RETURN
                        and n_ret > 1):
                    # 一次连续横移回终点车道：按总横移量规划一条 S 形，
                    # 短地图上比逐条变道省 40%+ 纵向距离，避免开进
                    # 路线末端还没并回去导致 200s 超时。
                    delta_all = abs(
                        self._cx_shift_target_off(self._cx_target_idx)
                        - final_off)
                    kk_all = math.sqrt(6.0 * max(delta_all, 1.0)
                                       / cfg.OVERTAKE_LAT_ACCEL)
                    min_need_all = self._ot_plan_return_shift(
                        cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED, delta_all,
                        min_speed=cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED,
                        min_dist=cfg.COMPLEX_SHIFT_MIN_DIST,
                        max_dist=cfg.COMPLEX_SHIFT_MAX_DIST)
                    if math.isfinite(remaining):
                        fit_all = self._cx_return_speed_limit(
                            speed, remaining, 1, kk_all)
                        room_all = fit_all * kk_all
                        feasible_all = room_all >= min_need_all
                    else:
                        fit_all = cfg.COMPLEX_MAX_SPEED
                        room_all = None
                        feasible_all = True
                    if feasible_all and self._cx_lanes_clear(
                            msg, ref, cum, ego_arc, self._cx_target_idx,
                            self._cx_final_idx, speed):
                        if speed > fit_all + cfg.COMPLEX_SHIFT_SPEED_SLACK:
                            # 先降速，让整条回车道 S 形放得下
                            phase_speed_cap = fit_all
                            combined_wait = True
                        else:
                            self._cx_begin_shift(
                                ego_arc, speed, cte,
                                self._cx_final_idx,
                                OvertakePhase.SHIFT_RIGHT,
                                room=room_all)
                            combined_wait = True

                # 不能连续横移（中间车道被占/剩余距离不够）时退回
                # 逐条变道：先变到相邻右侧车道，直行一小段再继续。
                if (not combined_wait and blocker_ok
                        and self._cx_lane_clear(
                            msg, ref, cum, ego_arc, nxt_off, speed)):
                    static_one = self._cx_static_ahead(
                        msg, ref, cum, ego_arc, nxt_off, ahead_range)
                    if not static_one:
                        delta = abs(nxt_off - cte)
                        kk = math.sqrt(6.0 * max(delta, 1.0)
                                       / cfg.OVERTAKE_LAT_ACCEL)
                        min_need = self._ot_plan_return_shift(
                            cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED, delta,
                            min_speed=cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED,
                            min_dist=cfg.COMPLEX_SHIFT_MIN_DIST)
                        if math.isfinite(remaining):
                            fit = self._cx_return_speed_limit(
                                speed, remaining, n_ret, kk)
                            step_room = fit * kk
                            feasible = step_room >= min_need
                        else:
                            fit = cfg.COMPLEX_MAX_SPEED
                            step_room = None
                            feasible = True
                        if feasible:
                            if speed > fit + cfg.COMPLEX_SHIFT_SPEED_SLACK:
                                # 先在高速道降速，等这一步 S 形放得下再变
                                phase_speed_cap = fit
                            else:
                                self._cx_begin_shift(
                                    ego_arc, speed, cte, nxt,
                                    OvertakePhase.SHIFT_RIGHT,
                                    room=step_room)

        elif self._ot_phase == OvertakePhase.SHIFT_RIGHT:
            target_off = self._cx_shift_target_off(self._cx_target_idx)
            traveled = ego_arc - self._ot_shift_start_arc
            if (traveled >= self._ot_shift_dist
                    and abs(cte - target_off) <= 0.6):
                if self._cx_target_idx <= self._cx_final_idx:
                    self._ot_phase = OvertakePhase.FINISH
                else:
                    # 一条车道变完：先直行一小段，不能连续变道
                    self._ot_phase = OvertakePhase.WAIT_RIGHT
                    self._ot_shift_to = target_off
                    self._cx_lane_hold_until_time = (
                        now + cfg.COMPLEX_LANE_HOLD_TIME)
            elif (traveled >= self._ot_shift_dist + 25.0
                  or (now - self._cx_phase_since
                      >= cfg.COMPLEX_SHIFT_STALL_TIMEOUT
                      and speed < 0.3)):
                self._ot_phase = OvertakePhase.WAIT_RIGHT
                self._ot_shift_to = cte

        elif self._ot_phase == OvertakePhase.WAIT_RIGHT:
            hold_ok = now >= self._cx_lane_hold_until_time
            ahead_range = (min(cfg.COMPLEX_RETURN_CLEAR_DIST,
                               max(remaining, 0.0))
                           if math.isfinite(remaining)
                           else cfg.COMPLEX_RETURN_CLEAR_DIST)
            if not hold_ok:
                # 两条变道之间保持直行，不能连续变道
                pass
            elif self._cx_target_idx > self._cx_final_idx:
                nxt = self._cx_target_idx - 1
                nxt_off = self._cx_shift_target_off(nxt)
                n_ret = self._cx_target_idx - self._cx_final_idx
                delta = abs(nxt_off - cte)
                kk = math.sqrt(6.0 * max(delta, 1.0)
                               / cfg.OVERTAKE_LAT_ACCEL)
                min_need = self._ot_plan_return_shift(
                    cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED, delta,
                    min_speed=cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED,
                    min_dist=cfg.COMPLEX_SHIFT_MIN_DIST)
                if math.isfinite(remaining):
                    fit = self._cx_return_speed_limit(
                        speed, remaining, n_ret, kk)
                    step_room = fit * kk
                    feasible = step_room >= min_need
                else:
                    fit = cfg.COMPLEX_MAX_SPEED
                    step_room = None
                    feasible = True
                static_next = self._cx_static_ahead(
                    msg, ref, cum, ego_arc, nxt_off, ahead_range)
                feasible = feasible and not static_next
                if (feasible
                        and self._cx_lane_clear(msg, ref, cum, ego_arc,
                                                nxt_off, speed)):
                    if speed > fit + cfg.COMPLEX_SHIFT_SPEED_SLACK:
                        phase_speed_cap = fit
                    else:
                        self._cx_begin_shift(
                            ego_arc, speed, cte, nxt,
                            OvertakePhase.SHIFT_RIGHT, room=step_room)
            elif abs(cte - final_off) <= 0.6:
                self._ot_phase = OvertakePhase.FINISH
            else:
                # 目标索引已经是终点车道，但车身还没真正对齐（变道中途
                # 卡住过）：重新规划一次回车道，不能直接进 FINISH。
                delta = abs(cte - final_off)
                kk = math.sqrt(6.0 * max(delta, 1.0)
                               / cfg.OVERTAKE_LAT_ACCEL)
                if math.isfinite(remaining):
                    fit = self._cx_return_speed_limit(
                        speed, remaining, 1, kk)
                    room = fit * kk
                else:
                    fit = cfg.COMPLEX_MAX_SPEED
                    room = None
                if self._cx_lane_clear(msg, ref, cum, ego_arc,
                                       final_off, speed):
                    if speed > fit + cfg.COMPLEX_SHIFT_SPEED_SLACK:
                        phase_speed_cap = fit
                    else:
                        self._cx_begin_shift(
                            ego_arc, speed, cte, self._cx_final_idx,
                            OvertakePhase.SHIFT_RIGHT, room=room)

        # ---------------- 参考线 ----------------
        ref_path = self._ot_build_reference()

        # ---------------- 速度 ----------------
        # 连续横移段允许按最高车速走：S 形是按该车速规划的，横向
        # 加速度不会超限；逐条变道才压到 9m/s 的接近车速。
        target = (cfg.COMPLEX_MAX_SPEED
                  if (self._cx_multi_shift
                      and self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                                             OvertakePhase.SHIFT_RIGHT))
                  else cfg.COMPLEX_APPROACH_SPEED)
        hard_stop = False
        if self._ot_phase == OvertakePhase.STOPPED:
            target = 0.0
        elif self._ot_phase == OvertakePhase.OVERTAKE:
            target = cfg.COMPLEX_MAX_SPEED
            # 完成超越前不要为了“回车道”提前压车速，否则会一直跟在
            # 前车后面、到终点都超不过去。超越完成后再按剩余距离和
            # 逐条变道所需的 S 形长度降速回车道。
            if (self._cx_final_idx != self._cx_high_idx
                    and self._cx_passed_ids
                    and math.isfinite(remaining)):
                n_ret = max(self._cx_target_idx - self._cx_final_idx, 1)
                total_delta = abs(self._cx_shift_target_off(
                    self._cx_target_idx) - final_off)
                # 速度规划仍按“每条车道一次 S 形”保守估算：短地图上
                # 提前降速才能给最后几条车道留足距离。执行层再决定
                # 是否用一条连续 S 形横移（更省纵向距离）。
                per_delta = total_delta / n_ret
                kk = math.sqrt(6.0 * max(per_delta, 1.0)
                               / cfg.OVERTAKE_LAT_ACCEL)
                fit = self._cx_return_speed_limit(
                    speed, remaining, n_ret, kk)
                target = min(target, fit)
            # 完成一次高速道超越后，如果终点车道前方还有行驶中的慢车，
            # 提前按“能在它后面汇入”的车速减速，避免贴着它冲过去只能
            # 在低速道超车（违规），或者到路线末端才被迫并线。
            if (self._cx_final_idx != self._cx_high_idx
                    and self._cx_passed_ids):
                cap = self._cx_merge_speed_cap(
                    msg, ref, cum, ego_arc, final_off, ego_len)
                target = min(target, cap)
        elif self._ot_phase == OvertakePhase.FINISH:
            # 检查点到达即完成场景，保持高速通过，不再提前减速
            target = cfg.COMPLEX_MAX_SPEED
        # 已经到了参考路线末端但还没回到终点车道：继续按 12m/s 往前开会
        # 冲出道路（参考线结束后转向会失稳）。此时直接刹停，宁可判失败
        # 也不要冲出道路/撞边线。
        if (math.isfinite(remaining) and remaining <= 0.0
                and abs(cte - final_off) > 1.0
                and (d_end is None or d_end > 3.0)):
            target = 0.0
        elif (math.isfinite(remaining) and remaining <= -2.0
              and abs(cte - final_off) > 0.6):
            # 已开过检查点仍未回到终点车道：停车。继续往前只会在
            # 参考线尽头打满方向、冲出道路边线（压线扣分）。
            target = 0.0
        if self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                              OvertakePhase.SHIFT_RIGHT,
                              OvertakePhase.WAIT_LEFT,
                              OvertakePhase.WAIT_RIGHT):
            target = min(target, cfg.OVERTAKE_SHIFT_SPEED)
        # 变道阶段按“S 形规划车速”封顶：规划车速越低，S 形越短，
        # 实际车速必须跟着降下来，否则横向加速度会超限。
        if (self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                               OvertakePhase.SHIFT_RIGHT,
                               OvertakePhase.WAIT_LEFT,
                               OvertakePhase.WAIT_RIGHT)
                and self._cx_shift_speed_cap is not None):
            target = min(target, self._cx_shift_speed_cap
                         + cfg.COMPLEX_SHIFT_SPEED_SLACK)
        # 按实际横向位置判断，连续变道将目标设为高速道后仍持续限速，
        # 直到车身真正进入高速道，防止在低速道从右侧完成超越。
        # 变道逃离前车时允许按规划车速蠕动，不能一直压到 0（否则停在
        # 原地、S 形永远走不完）。
        if (not in_high_lane
                and self._ot_phase in (OvertakePhase.FOLLOW,
                                       OvertakePhase.SHIFT_LEFT,
                                       OvertakePhase.WAIT_LEFT)
                and blocker is not None and blocker_gap is not None
                and blocker_gap <= cfg.COMPLEX_PASS_KEEP_GAP):
            if self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                                  OvertakePhase.WAIT_LEFT):
                # 逐条向左准备：前车行驶中且还有距离时允许略快于它，
                # 逐条靠近但不在低速道超越；离前车很近时只跟它同速，
                # 静止障碍物只用最小蠕动速度完成横移。
                if (blocker_v or 0.0) >= cfg.COMPLEX_MERGE_MIN_LEAD_SPEED:
                    # 还有 5m 以上保险杠间距时允许略快于前车、逐条
                    # 靠近；再近就只保持前车速度，绝不在低速道超越。
                    margin = (cfg.COMPLEX_PREP_SPEED_MARGIN
                              if blocker_gap > 5.0 else 0.0)
                    cap = (blocker_v or 0.0) + margin
                else:
                    cap = cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED
                if self._cx_shift_speed_cap is not None:
                    cap = min(cap, self._cx_shift_speed_cap
                              + cfg.COMPLEX_SHIFT_SPEED_SLACK)
                cap = max(cap, cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED)
            else:
                cap = max(0.0, blocker_v or 0.0)
                if phase_speed_cap is not None:
                    # 正打算变道离开前车：允许降到变道规划车速，
                    # 而不是直接压到前车速度（静止车为 0）停死。
                    cap = max(cap, phase_speed_cap)
            target = min(target, cap)
        if cfg.OVERTAKE_STOP_AT_END:
            approach = d_end if d_end is not None else remaining
            if math.isfinite(approach):
                stop_speed = math.sqrt(
                    2.0 * cfg.OVERTAKE_STOP_DECEL
                    * max(approach - cfg.OVERTAKE_STOP_DIST, 0.0))
                target = min(target, stop_speed)

        # 变道过程中只看目标车道，避免被原车道的被超车辆急刹
        if self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                              OvertakePhase.SHIFT_RIGHT):
            lane_off_now = self._cx_shift_target_off(self._cx_target_idx)
        else:
            lane_off_now = self._ot_offset_at(ego_arc)
        path_front = self._ot_front_in_lane(
            msg, ref, cum, ego_arc, lane_off_now)
        if path_front is not None:
            bumper, vf = path_front
            if bumper <= cfg.OVERTAKE_HARD_GAP:
                target = 0.0
                hard_stop = True
            else:
                # 跟车阶段保持 COMPLEX_FOLLOW_GAP：前车慢就一起慢，
                # 等左侧出现安全空隙再变道，而不是贴上去再急刹。
                desired = vf + 0.5 * max(
                    bumper - cfg.COMPLEX_FOLLOW_GAP, 0.0)
                v_safe = math.sqrt(
                    vf * vf + 2.0 * cfg.OVERTAKE_STOP_DECEL
                    * max(bumper - cfg.OVERTAKE_HARD_GAP, 0.0))
                target = min(target, max(0.0, desired), v_safe)

        obb_gap_now = self._park_obstacle_gap(msg, pos, yaw)
        if obb_gap_now < cfg.OVERTAKE_COLLISION_GAP:
            target = 0.0
            hard_stop = True
        elif obb_gap_now < cfg.OVERTAKE_CAUTION_GAP:
            target = min(target, cfg.OVERTAKE_NEAR_SPEED)

        if blocker is not None and blocker_gap is not None:
            blocker_cte, _ = cross_track_error(
                ref, Vector3(blocker.pos_x, blocker.pos_y, 0.0))
            fw = float(getattr(blocker, "width", None) or 1.8)
            # 用「到达障碍物弧长时的规划横向偏移」判断未来是否冲突。
            # 正在向左/右逃离时，当前横向略有重叠并不代表会撞上；
            # 旧逻辑按当前横向位置判断，会在横移途中把车刹死，
            # 停在原地后 S 形再也无法继续（12~20m 静止前车死锁）。
            planned_off = (self._ot_offset_at(blocker_arc)
                           if blocker_arc is not None else cte)
            future_overlap = (abs(planned_off - blocker_cte)
                              <= (ego_w + fw) / 2.0 + 0.3)
            if (0.0 < blocker_gap <= cfg.OVERTAKE_HARD_GAP
                    and future_overlap):
                target = 0.0
                hard_stop = True

        # 相位逻辑给出的“先降速再变道”上限：前车很近、S 形放不下时，
        # 先在原车道把车速降到规划值，下一帧再开始横移。
        if phase_speed_cap is not None:
            target = min(target, max(0.0, phase_speed_cap))

        # 终点车道暂时进不去、剩余路线又不多时降速等待：一直按接近
        # 车速往前开会把最后的变道距离吃光，等目标车道让开时已经
        # 开过检查点（表现为卡在相邻车道、200s 超时）。
        if (self._cx_final_idx != self._cx_high_idx
                and abs(cte - final_off) > 0.6
                and math.isfinite(remaining)
                and 0.0 < remaining < 35.0):
            lead_gap = self._cx_lane_lead_gap(
                msg, ref, cum, ego_arc, final_off, 25.0)
            if lead_gap is not None and lead_gap < 12.0:
                target = min(target,
                             max(cfg.COMPLEX_SHIFT_MIN_PLAN_SPEED,
                                 remaining / 8.0))

        if self._ot_smooth_target is None:
            self._ot_smooth_target = target
        self._ot_smooth_target += cfg.COMPLEX_TARGET_ALPHA * (
            target - self._ot_smooth_target)
        target = self._ot_smooth_target
        if hard_stop:
            target = 0.0

        # ---------------- 纵向执行 ----------------
        throttle, brake = tracking_speed_control(speed, target, cfg)
        if hard_stop:
            # 安全兜底也按 5m/s² 收口，保 |a|≤5 的加分
            vc.throttle, vc.brake = (
                0.0, min(1.0, cfg.MAX_ACCEL / cfg.A_FULL_BRAKE))
        elif self._ot_phase == OvertakePhase.STOPPED:
            vc.throttle, vc.brake = 0.0, cfg.OVERTAKE_BRAKE_CAP
        else:
            vc.throttle, vc.brake = self._ot_pedals(throttle, brake)

        now = msg.scene_status.used_time
        if (not hard_stop
                and self._ot_phase != OvertakePhase.STOPPED
                and target > 0.5 and speed < 0.05):
            if self._ot_stall_since is None:
                self._ot_stall_since = now
            elif now - self._ot_stall_since >= 0.8:
                vc.throttle = max(vc.throttle, 0.75)
                vc.brake = 0.0
        else:
            self._ot_stall_since = None

        # ---------------- 横向执行 ----------------
        if self._ot_phase == OvertakePhase.STOPPED:
            self._ot_smooth_steer += 0.3 * (0.0 - self._ot_smooth_steer)
            vc.steering = self._ot_smooth_steer
        else:
            lookahead = min(
                cfg.OVERTAKE_LOOKAHEAD_MAX,
                cfg.OVERTAKE_LOOKAHEAD_BASE
                + cfg.OVERTAKE_LOOKAHEAD_K * speed)
            steer = steering_control(pos, yaw, speed, ref_path, cfg,
                                     self._steer_gain,
                                     lookahead=lookahead)
            cte_ref, _ = cross_track_error(ref_path, pos)
            corr = max(-cfg.OVERTAKE_CTE_MAX,
                       min(cfg.OVERTAKE_CTE_MAX,
                           cfg.OVERTAKE_CTE_GAIN * cte_ref))
            steer = max(-1.0, min(1.0, steer + corr))
            tx0, ty0 = self._path_tangent(ref, ego_idx)
            v_lat = (msg.pose_gnss.vel_x * (-ty0)
                     + msg.pose_gnss.vel_y * tx0)
            steer += max(-cfg.OVERTAKE_LAT_DAMP_MAX,
                         min(cfg.OVERTAKE_LAT_DAMP_MAX,
                             cfg.OVERTAKE_LAT_DAMP * v_lat))
            steer = self._overtake_corner_protection(msg, ref, steer)
            self._ot_smooth_steer += cfg.COMPLEX_STEER_ALPHA * (
                steer - self._ot_smooth_steer)
            vc.steering = self._ot_smooth_steer

        vc.left_blinker_on = self._ot_phase in (
            OvertakePhase.SHIFT_LEFT, OvertakePhase.WAIT_LEFT)
        vc.right_blinker_on = self._ot_phase in (
            OvertakePhase.SHIFT_RIGHT, OvertakePhase.WAIT_RIGHT)
        return vc

    def _control_wait_light(self, msg: SimCarMsg) -> VehicleControl:
        """红灯停车：减速停在停止线前 0-3m，绿灯自动切回巡航。"""
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)

        # 绿灯后自然由 _update_state 切回 CRUISE，这里只需负责减速停车
        d = self._last_stop_line_d
        if d is None:
            d = self._stop_line_dist(msg)

        if d > self._stop_line_stop_dist(msg):
            # 还没到位：按制动距离逼近停止线
            self._apply_stop_line_control(msg, vc, d)
            vc.steering = steering_control(pos, yaw, msg.main_vehicle.speed,
                                           self._steer_trajectory(msg), self.cfg,
                                           self._steer_gain)
        else:
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
        return vc

    def _control_green_hold(self, msg: SimCarMsg) -> VehicleControl:
        """绿灯禁行：绿灯但路口出口堵塞，停在停止线前等待。

        堵塞消失（并经过防抖时间）后由 _update_state 切回 CRUISE；
        若等待期间变红灯，红灯逻辑优先级更高，会切到 WAIT_LIGHT。
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        d = self._last_stop_line_d
        if d is None:
            d = self._stop_line_dist(msg)

        if d > self._stop_line_stop_dist(msg):
            self._apply_stop_line_control(msg, vc, d)
            vc.steering = steering_control(pos, yaw, msg.main_vehicle.speed,
                                           self._steer_trajectory(msg), self.cfg,
                                           self._steer_gain)
        else:
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
        return vc

    def _parking_target(self, msg: SimCarMsg):
        """返回 (泊车目标点, 对应的停车位障碍物或 None)。

        目标点的优先级（决定车最后停在哪）：
        1. 场景终点 end_point（停车检查点，官方判定点，最权威）；
        2. 没有检查点时用车位中心：优先空闲车位，没有空闲的用全部车位；
        3. 都没有 → 推荐轨迹末端。
        车位障碍物只用来提供朝向/轴线，不再覆盖检查点——否则检查点
        和车位中心不一致时会「距离终点差两米」。
        """
        ep = msg.scene_status.end_point
        all_slots = [ob for ob in msg.obstacles
                     if ob.type == ObstacleType.PARKING_SLOT]
        if ep is not None:
            if all_slots:
                # 检查点就在某个车位内/附近 → 以检查点为准
                near = [s for s in all_slots
                        if parking_slot_contains(s, ep, margin=2.0)]
                if near:
                    slot = min(near, key=lambda s: distance_2d(
                        parking_slot_center(s), ep))
                    return ep, slot
                # 检查点离所有车位都很远（可能只是停止线/路线终点）→ 用车位中心
                slots = available_parking_slots(msg) or all_slots
                slot = min(slots, key=lambda s: distance_2d(
                    parking_slot_center(s), ep))
                return parking_slot_center(slot), slot
            return ep, None
        free_slots = available_parking_slots(msg)
        slots = free_slots or all_slots
        if slots:
            pos = ego_pos(msg)
            slot = min(slots, key=lambda s: distance_2d(
                parking_slot_center(s), pos))
            return parking_slot_center(slot), slot
        if msg.trajectory:
            return msg.trajectory[-1], None
        return None, None

    def _park_target(self, msg: SimCarMsg):
        """最终泊车目标点（含车身中心补偿）+ 车位。

        GNSS 位姿不一定在车身几何中心（常见于后轴）。如果直接把「位姿」
        停到检查点，车身会整体偏前。把目标沿车位轴线后退
        PARK_BODY_OFFSET，让车身几何中心落在检查点上。
        车位轴线取与当前车头同向的方向，避免补偿方向反掉。
        """
        raw, slot = self._parking_target(msg)
        if raw is None:
            return None, slot
        offset = max(0.0, self.cfg.PARK_BODY_OFFSET)
        if offset <= 0.0:
            return raw, slot
        yaw = ego_yaw_rad(msg)
        if slot is not None:
            axis = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
            if abs(norm_angle(axis - yaw)) > math.pi / 2:
                axis = norm_angle(axis + math.pi)
            # 车头还没和车位长轴大致对齐（例如垂直车位还在车道里横向
            # 接近）时，补偿方向不稳定，先不做车身补偿。
            if abs(norm_angle(axis - yaw)) > 1.2:
                return raw, slot
        else:
            axis = yaw
        return Vector3(raw.x - math.cos(axis) * offset,
                       raw.y - math.sin(axis) * offset,
                       raw.z), slot

    def _park_path_index(self, traj: list[Vector3], pos: Vector3) -> int:
        """轨迹进度的单调索引。

        倒车入库的推荐轨迹在库口会「掉头」，全局最近点可能在掉头前的
        分支和掉头后的分支之间跳变，导致方向盘来回打。这里只在当前进度
        附近找最近点，进度只前进不倒退。
        """
        if not traj:
            return 0
        if (self._park_traj_idx is None
                or self._park_traj_idx >= len(traj)
                or distance_2d(traj[self._park_traj_idx], pos) > 8.0):
            self._park_traj_idx = closest_point_index(traj, pos)
            return self._park_traj_idx
        start = max(0, self._park_traj_idx - 8)
        end = min(len(traj), self._park_traj_idx + 45)
        best, best_d = self._park_traj_idx, float("inf")
        for i in range(start, end):
            d = distance_2d(traj[i], pos)
            if d < best_d:
                best, best_d = i, d
        self._park_traj_idx = best
        return best

    def _park_path_reverse(self, traj: list[Vector3], idx: int,
                           pos: Vector3, yaw: float) -> bool:
        """前瞻点落在车后方 → 这一段应该倒车（平行车位入库段）。

        用「沿轨迹弧长向前看点」而不是局部切向：库口掉头处前后两个
        轨迹分支可能重合，切向会退化成零；前瞻点越过掉头点后自然
        落到车后方，判断更稳。
        """
        pt = trajectory_lookahead_point(traj, idx,
                                        self.cfg.PARK_PATH_LOOKAHEAD)
        dx, dy = pt.x - pos.x, pt.y - pos.y
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return False
        return (dx * math.cos(yaw) + dy * math.sin(yaw)) / d < -0.3

    def _park_traj_steer(self, msg: SimCarMsg, traj: list[Vector3],
                         idx: int, reverse: bool,
                         lookahead: float | None = None) -> float:
        """沿推荐轨迹的泊车纯追踪（支持倒车）。

        倒车时以「车头反方向」作为运动方向，纯追踪曲率的符号也要反过来：
        前进 steering = G·2·sin(-e)/d，倒车 steering = G·2·sin(e)/d。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        pt = trajectory_lookahead_point(
            traj, idx,
            self._park_lookahead(msg.main_vehicle.speed)
            if lookahead is None else lookahead)
        dx, dy = pt.x - pos.x, pt.y - pos.y
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            return 0.0
        alpha = math.atan2(dy, dx)
        if reverse:
            err = norm_angle(alpha - norm_angle(yaw + math.pi))
            steer = self._steer_gain * 2.0 * math.sin(err) / dist
        else:
            err = norm_angle(alpha - yaw)
            steer = self._steer_gain * 2.0 * math.sin(-err) / dist
        # 横向偏差反馈：低速泊车时在线增益标定不参与（_update_steer_gain
        # 要求 v≥5），纯追踪可能系统性切内/外抛；用 CTE 直接补一点转向
        # 把车压在轨迹上，减少压线、提高入位精度。
        if len(traj) >= 2:
            cte, _ = cross_track_error(traj, pos)
            corr = max(-self.cfg.PARK_CTE_MAX,
                       min(self.cfg.PARK_CTE_MAX,
                           self.cfg.PARK_CTE_GAIN * cte))
            steer += -corr if reverse else corr
        return max(-1.0, min(1.0, steer))

    def _park_should_reverse(self, msg: SimCarMsg, target: Vector3, slot,
                             current_reverse: bool) -> bool:
        """最后一段（轨迹走完/接近目标）该前进还是倒车。

        目标在车前 → 前进；在车后 → 倒车；目标在侧方时，若车位与车头
        平行（平行/斜坡车位），按倒车入库处理。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        dx, dy = target.x - pos.x, target.y - pos.y
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            return current_reverse
        cos_dir = (dx * math.cos(yaw) + dy * math.sin(yaw)) / dist
        if cos_dir > 0.3:
            return False
        if cos_dir < -0.2:
            return True
        if slot is not None:
            axis = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
            if abs(norm_angle(axis - yaw)) > math.pi / 2:
                axis = norm_angle(axis + math.pi)
            if abs(norm_angle(axis - yaw)) < 0.6:
                return True     # 车位与车头平行 → 平行泊车/倒车入库
        return current_reverse

    def _park_steer_to_point(self, msg: SimCarMsg, target: Vector3,
                             slot, reverse: bool) -> float:
        """朝车位中心低速趋近的转向（支持倒车）。

        最后 PARK_ALIGN_DIST 米内「对齐车位轴线 + 修正横向偏差」；再远
        就朝目标点做纯追踪。倒车时转向对航向的作用与前进相反，符号要翻。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        dist = distance_2d(pos, target)
        if dist < 1e-3:
            return 0.0
        if slot is not None and dist < self.cfg.PARK_ALIGN_DIST:
            axis = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
            # 车位轴线是双向的：取与当前车头夹角更小的那个方向
            if abs(norm_angle(axis - yaw)) > math.pi / 2:
                axis = norm_angle(axis + math.pi)
            # 相对车位中心线的横向偏差（左正右负）
            ex = pos.x - target.x
            ey = pos.y - target.y
            lat = (-ex * math.sin(axis) + ey * math.cos(axis))
            # 横向偏差还大（例如车停在车位旁边）：先纯追踪把车带进车位，
            # 不能只对齐车轴——那样车会沿着车位旁边直直开走。
            if abs(lat) <= self.cfg.PARK_ALIGN_LAT:
                correction = max(-0.6, min(0.6,
                                          self.cfg.PARK_LAT_GAIN * lat))
                err = norm_angle(
                    (norm_angle(axis + correction) if reverse
                     else norm_angle(axis - correction)) - yaw)
                # 前进 steering = -K·err；倒车转向对航向的作用相反，取 +K·err
                sign = 1.0 if reverse else -1.0
                return max(-1.0, min(1.0,
                                     sign * self.cfg.PARK_STEER_GAIN * err))
        dx, dy = target.x - pos.x, target.y - pos.y
        look = max(min(dist, self._park_lookahead(msg.main_vehicle.speed)),
                   1e-3)
        alpha = math.atan2(dy, dx)
        if reverse:
            err = norm_angle(alpha - norm_angle(yaw + math.pi))
            steer = self._steer_gain * 2.0 * math.sin(err) / look
        else:
            err = norm_angle(alpha - yaw)
            steer = self._steer_gain * 2.0 * math.sin(-err) / look
        return max(-1.0, min(1.0, steer))

    def _park_reverse_path(self, msg: SimCarMsg, target: Vector3,
                           slot) -> list[Vector3]:
        """通用倒车入库路径（平行车位等）：倒车 Bezier + 车位轴线直线段。

        起点在车道上，运动方向 = -车道切向（倒车）；终点在车位中心，
        运动方向 = 车位长轴（车尾朝库内）。
        """
        pos = ego_pos(msg)
        dist = distance_2d(pos, target)
        slot_key = getattr(slot, "id", None)
        if (self._park_reverse_path_pts is not None
                and self._park_reverse_path_slot == slot_key):
            idx = closest_point_index(self._park_reverse_path_pts, pos)
            if distance_2d(self._park_reverse_path_pts[idx], pos) <= 1.5:
                return self._park_reverse_path_pts
        if dist < 1e-3:
            return [pos, target]
        yaw = ego_yaw_rad(msg)
        hx, hy = math.cos(yaw), math.sin(yaw)
        axis = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
        ux, uy = math.cos(axis), math.sin(axis)
        if ((pos.x - target.x) * ux
                + (pos.y - target.y) * uy) > 0.0:
            ux, uy = -ux, -uy
        straight_len = min(5.0, max(3.0, 0.35 * dist))
        bez_end = Vector3(target.x - ux * straight_len,
                          target.y - uy * straight_len, 0.0)
        d1 = max(3.0, min(0.60 * dist, 12.0))
        d2 = max(2.5, min(0.45 * (dist - straight_len), 8.0))
        p0 = pos
        # 倒车起步：运动方向与车头相反
        p1 = Vector3(pos.x - hx * d1, pos.y - hy * d1, 0.0)
        p2 = Vector3(bez_end.x - ux * d2, bez_end.y - uy * d2, 0.0)
        pts: list[Vector3] = []
        n = 24
        for i in range(n + 1):
            t = i / n
            mt = 1.0 - t
            x = (mt ** 3 * p0.x + 3 * mt * mt * t * p1.x
                 + 3 * mt * t * t * p2.x + t ** 3 * bez_end.x)
            y = (mt ** 3 * p0.y + 3 * mt * mt * t * p1.y
                 + 3 * mt * t * t * p2.y + t ** 3 * bez_end.y)
            pts.append(Vector3(x, y, 0.0))
        # 末端沿车位轴线倒车直线入位
        steps = max(int(straight_len / 0.4), 1)
        for k in range(1, steps + 1):
            t = k / steps
            pts.append(Vector3(bez_end.x + ux * straight_len * t,
                               bez_end.y + uy * straight_len * t, 0.0))
        self._park_reverse_path_pts = pts
        self._park_reverse_path_slot = slot_key
        return pts

    def _park_slot_frame(self, msg: SimCarMsg, slot):
        """车位坐标系下的自车位姿。

        返回 (ux, uy, nx, ny, along, lat)：
        u 为车位长轴方向（取与车头同向），n 为指向自车一侧的法向；
        along/lat 是自车相对车位中心的纵/横向距离。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        axis = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
        if abs(norm_angle(axis - yaw)) > math.pi / 2:
            axis = norm_angle(axis + math.pi)
        ux, uy = math.cos(axis), math.sin(axis)
        nx, ny = -uy, ux
        ex = pos.x - slot.pos_x
        ey = pos.y - slot.pos_y
        along = ex * ux + ey * uy
        lat = ex * nx + ey * ny
        if lat < 0.0:           # 统一成「自车在 +n 一侧」
            nx, ny = -nx, -ny
            lat = -lat
        return ux, uy, nx, ny, along, lat

    def _park_passed_slot(self, msg: SimCarMsg, slot) -> bool:
        """自车是否已经开过车位（车尾过了车位前端），可以开始倒车入库。"""
        _, _, _, _, along, lat = self._park_slot_frame(msg, slot)
        length = float(getattr(slot, "length", None) or 6.0)
        width = float(getattr(slot, "width", None) or 2.5)
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        ego_w = float(getattr(msg.main_vehicle, "width", None) or 1.8)
        if abs(along) <= length / 2.0 and lat <= width / 2.0 + ego_w / 2.0:
            return True     # 已经在车位里
        return along >= length / 2.0 + ego_len / 2.0 - 0.5

    def _park_start_point(self, msg: SimCarMsg, slot) -> Vector3:
        """倒车入库的起步点：车尾越过车位前端、车身留在车道一侧。"""
        ux, uy, nx, ny, _, lat = self._park_slot_frame(msg, slot)
        length = float(getattr(slot, "length", None) or 6.0)
        width = float(getattr(slot, "width", None) or 2.5)
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        ego_w = float(getattr(msg.main_vehicle, "width", None) or 1.8)
        # 横向保持在车道一侧，但不要远离车位，给倒车弧留出空间
        lat_target = min(lat, width / 2.0 + 0.5 + ego_w / 2.0)
        along_target = length / 2.0 + ego_len / 2.0 + 0.8
        return Vector3(slot.pos_x + ux * along_target + nx * lat_target,
                       slot.pos_y + uy * along_target + ny * lat_target,
                       0.0)

    def _park_obstacle_gap(self, msg: SimCarMsg, pos: Vector3,
                           yaw: float) -> float:
        """自车到最近车辆/障碍物的车身矩形间距（m）。

        >0 表示分离距离，<0 表示已经重叠。泊车全程用它做接近保护：
        碰撞按 5*v 扣分，宁可慢也不要蹭上。
        """
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        ego_w = float(getattr(msg.main_vehicle, "width", None) or 1.8)
        # GNSS 位姿→车身几何中心
        off = max(0.0, self.cfg.PARK_BODY_OFFSET)
        body = Vector3(pos.x + math.cos(yaw) * off,
                       pos.y + math.sin(yaw) * off, 0.0)
        best = float("inf")
        for ob in msg.obstacles:
            if ob.id == msg.main_vehicle.id or ob.type not in PARK_VEHICLE_TYPES:
                continue
            ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
            if distance_2d(ob_pos, body) > 12.0:
                continue
            gap = obb_gap(
                body, yaw, ego_len, ego_w,
                ob_pos, -math.radians(getattr(ob, "ori_z", 0.0) or 0.0),
                float(getattr(ob, "length", None) or 4.5),
                float(getattr(ob, "width", None) or 1.8),
            )
            if gap < best:
                best = gap
        return best

    def _park_lookahead(self, speed: float) -> float:
        """泊车前瞻：低速时用更小的前瞻贴紧轨迹，避免急弯切角压线。"""
        return max(self.cfg.PARK_LOOKAHEAD_MIN,
                   min(self.cfg.PARK_PATH_LOOKAHEAD,
                       self.cfg.PARK_LOOKAHEAD_K * abs(speed)
                       + self.cfg.PARK_LOOKAHEAD_BIAS))

    def _park_pedals(self, throttle: float, brake: float):
        """泊车踏板限幅 + 每帧斜率限制，避免加速度尖峰超过 5m/s²。

        刹车按 PARK_BRAKE_CAP、油门按 PARK_THROTTLE_CAP 收口；踏板每帧
        最多变化 PARK_PEDAL_SLEW，防止一脚下去测出大加速度。
        """
        throttle = min(max(throttle, 0.0), self.cfg.PARK_THROTTLE_CAP)
        brake = min(max(brake, 0.0), self.cfg.PARK_BRAKE_CAP)
        slew = self.cfg.PARK_PEDAL_SLEW
        throttle = max(self._park_last_throttle - slew,
                       min(self._park_last_throttle + slew, throttle))
        brake = max(self._park_last_brake - slew,
                    min(self._park_last_brake + slew, brake))
        self._park_last_throttle, self._park_last_brake = throttle, brake
        return throttle, brake

    def _park_hold_ok(self, msg: SimCarMsg, slot) -> tuple[bool, str]:
        """到达目标点后，是否满足“真正入库”的几何条件。

        位置到了但航向差很多、车角还在车位外时不能直接驻车，
        否则会出现日志里「1 个角入位、航向差 26°」也报成功的情况。
        """
        cfg = self.cfg
        if slot is None:
            return True, "no_slot"
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        ego_w = float(getattr(msg.main_vehicle, "width", None) or 1.8)
        body = Vector3(pos.x + math.cos(yaw) * cfg.PARK_BODY_OFFSET,
                       pos.y + math.sin(yaw) * cfg.PARK_BODY_OFFSET, 0.0)
        axis = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
        h_err = min(abs(norm_angle(yaw - axis)),
                    abs(norm_angle(yaw - axis - math.pi)))
        ux, uy = math.cos(axis), math.sin(axis)
        nx, ny = -uy, ux
        half_l = float(getattr(slot, "length", 5.5) or 5.5) / 2.0
        half_w = float(getattr(slot, "width", 2.5) or 2.5) / 2.0
        n_in = 0
        max_over = -1e9
        cy, sy = math.cos(yaw), math.sin(yaw)
        for along in (ego_len / 2.0, -ego_len / 2.0):
            for lat in (ego_w / 2.0, -ego_w / 2.0):
                cx = body.x + along * cy - lat * sy
                cyy = body.y + along * sy + lat * cy
                dx, dy = cx - slot.pos_x, cyy - slot.pos_y
                s = abs(dx * ux + dy * uy) - half_l
                e = abs(dx * nx + dy * ny) - half_w
                over = max(s, e)
                max_over = max(max_over, over)
                if over <= 0.0:
                    n_in += 1
        ok = (h_err <= math.radians(cfg.PARK_ALIGN_OK_DEG)
              and n_in >= cfg.PARK_ALIGN_MIN_CORNERS
              and max_over <= cfg.PARK_ALIGN_MAX_OVER)
        return ok, (f"h={math.degrees(h_err):.1f}deg n_in={n_in} "
                    f"over={max_over:.2f}m")

    def _park_front_obstacle(self, msg: SimCarMsg, pos: Vector3, yaw: float):
        """本车道正前方最近的车辆 (obstacle, 沿路距离)。"""
        fx, fy = math.cos(yaw), math.sin(yaw)
        body = Vector3(pos.x + fx * self.cfg.PARK_BODY_OFFSET,
                       pos.y + fy * self.cfg.PARK_BODY_OFFSET, 0.0)
        best = None
        best_d = float("inf")
        for ob in msg.obstacles:
            if (ob.id == msg.main_vehicle.id
                    or ob.type not in PARK_VEHICLE_TYPES):
                continue
            rx, ry = ob.pos_x - body.x, ob.pos_y - body.y
            fwd = rx * fx + ry * fy
            lat = abs(-rx * fy + ry * fx)
            if not (1.0 <= fwd <= 20.0):
                continue
            if lat > 2.5:          # 只认本车道附近，避免把邻道车当障碍
                continue
            if fwd < best_d:
                best_d, best = fwd, ob
        return best, best_d

    def _park_pass_lane_point(self, pos: Vector3,
                              yaw: float, side: float, ob):
        """绕行可借用的最外侧车道中心点与宽度。

        规则：可以压虚线借道，但不能压实线/中线/道路边线。
        因此从当前车道开始，只要相邻边界是 DASH_LINE(虚线) 就继续往
        该侧借一条车道；遇到第一条非虚线边界立即停下，绕行点限制在
        最后这条车道宽度以内。
        """
        base = self._nearest_lane(pos, yaw)
        if base is None:
            return None
        lane_obj, pts, _ = base
        bidx = closest_point_index(pts, pos)
        bx, by = self._path_tangent(pts, bidx)
        lane_attr = "left_lane_id" if side > 0 else "right_lane_id"
        border_attr = "left_border" if side > 0 else "right_border"
        cur_lane, cur_pts = lane_obj, pts
        for _ in range(6):
            btype = self._cx_border_type(
                getattr(cur_lane, border_attr, None))
            if btype != LineType.DASH_LINE.value:
                break       # 实线/中线/边线：不能再往该侧借道
            lid = getattr(cur_lane, lane_attr, "") or ""
            item = self._lane_by_id.get(lid)
            if item is None:
                break
            lane2, pts2, _ = item
            width2 = float(getattr(lane2, "width", None) or 0.0)
            if width2 < 2.5:
                break
            oidx = closest_point_index(
                pts2, Vector3(ob.pos_x, ob.pos_y, 0.0))
            tx, ty = self._path_tangent(pts2, oidx)
            if tx * bx + ty * by < 0.5:     # 对向车道不要
                break
            cur_lane, cur_pts = lane2, pts2
        width = float(getattr(cur_lane, "width", None) or 0.0)
        if width < 2.5:
            return None
        oidx = closest_point_index(
            cur_pts, Vector3(ob.pos_x, ob.pos_y, 0.0))
        p = cur_pts[oidx]
        print(f"[PARK] 可借道车道: 中心=({p.x:.1f},{p.y:.1f}) "
              f"宽={width:.1f}m 边界类型={btype}"
              f"（6=虚线可继续借，1/2/3=实线/边线不可越）")
        return p, width

    def _park_build_avoid_path(self, msg: SimCarMsg,
                               slot, ob) -> list[Vector3] | None:
        """轨迹末端到车位之间被第一辆车挡住时，先借旁边车道绕过去。"""
        if slot is None or ob is None:
            return None
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        fx, fy = math.cos(yaw), math.sin(yaw)
        lx, ly = -fy, fx
        ego_w = float(getattr(msg.main_vehicle, "width", None) or 1.8)
        ob_w = float(getattr(ob, "width", None) or 1.8)
        ob_len = float(getattr(ob, "length", None) or 4.5)
        rx, ry = ob.pos_x - pos.x, ob.pos_y - pos.y
        lat_ob = rx * lx + ry * ly
        side = -1.0 if lat_ob > 0.0 else 1.0   # 障碍在左→向右绕
        # 障碍物可能是斜着停的：它在“绕行方向”上的横向占用不是半个
        # 车宽，而是车身长轴/短轴在绕行法向上的投影之和。
        ob_yaw = -math.radians(getattr(ob, "ori_z", 0.0) or 0.0)
        oux, ouy = math.cos(ob_yaw), math.sin(ob_yaw)
        onx, ony = -ouy, oux
        half_lat = (abs(oux * lx + ouy * ly) * ob_len / 2.0
                    + abs(onx * lx + ony * ly) * ob_w / 2.0)
        clear = ego_w / 2.0 + half_lat + 0.5
        ax = ob.pos_x + lx * side * clear
        ay = ob.pos_y + ly * side * clear
        # 绕行必须发生在“马路上的相邻车道”内，不能越过道路边线：
        # 把绕行点夹到相邻车道宽度以内（留半个车宽 + 0.3m 余量）。
        pass_lane = self._park_pass_lane_point(pos, yaw, side, ob)
        if pass_lane is not None:
            lp, lw = pass_lane
            max_off = max(0.2, lw / 2.0 - ego_w / 2.0 - 0.3)
            off = (ax - lp.x) * lx + (ay - lp.y) * ly
            off = max(-max_off, min(max_off, off))
            ax = lp.x + lx * off
            ay = lp.y + ly * off
            print(f"[PARK] 借道: 相邻车道中心=({lp.x:.1f},{lp.y:.1f}) "
                  f"宽={lw:.1f}m 绕行点=({ax:.1f},{ay:.1f})")
        # 车位开口（朝车道一侧）
        axis = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
        ux, uy = math.cos(axis), math.sin(axis)
        nx, ny = -uy, ux
        if ((pos.x - slot.pos_x) * nx
                + (pos.y - slot.pos_y) * ny) < 0.0:
            nx, ny = -nx, -ny
        half_w = float(getattr(slot, "width", 2.5) or 2.5) / 2.0
        ox = slot.pos_x + nx * (half_w + 0.4)
        oy = slot.pos_y + ny * (half_w + 0.4)
        # 开口在障碍之后才可能先绕过去再转入
        ahead_open = ((ox - ob.pos_x) * fx + (oy - ob.pos_y) * fy) > 0.0
        if not ahead_open:
            return None
        mid_y = pos.y + (ay - pos.y) * 0.5
        # 先沿左侧车道开过车位开口，到车尾侧后方的倒车准备点，
        # 再挂 R 档倒进车位（用户要求：先左转到左边道路，再倒车入库）。
        stage_dist = 4.0
        stx = ax + fx * stage_dist
        sty = oy + fy * stage_dist
        pts = [pos,
               Vector3(ax, mid_y, 0.0),
               Vector3(ax, ay, 0.0),
               Vector3(ax, oy, 0.0),
               Vector3(stx, sty, 0.0)]
        print(f"[PARK] 绕行第一辆车 id={ob.id} "
              f"pos=({ob.pos_x:.1f},{ob.pos_y:.1f}) 侧向 {side:+.0f} "
              f"clear={clear:.1f}m 开口=({ox:.1f},{oy:.1f}) "
              f"倒车准备点=({stx:.1f},{sty:.1f})")
        return pts

    def _control_park(self, msg: SimCarMsg) -> VehicleControl:
        """泊车（含斜坡泊车/平行车位倒车入库）：低速入位，停稳保持。

        评分只有压线 -20 和碰撞 5*v，策略是「慢、准、稳」：
        - 推荐轨迹带倒车段时按轨迹切向自动挂 R 档倒车，前进/倒车用
          各自的纯追踪符号；轨迹走完或接近目标后按目标方位决定方向
          （平行车位在侧方 → 倒车入库），方向切换前先刹停再换挡；
        - 距离目标越近越慢，但保留最小蠕动速度，避免停在到点前不动；
        - 横向偏差大时不强行「对齐车轴」，而是纯追踪朝车位中心打方向，
          让车真正倒进车位，靠近后再对齐；
        - 坡道用自适应油门前馈 + 卡住检测；倒车方向有障碍物就刹停；
        - 到点后 DRIVE + 满刹车保持（P 档在部分仿真里没有制动力）。
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)   # 倒车时车速可能为负，取幅值
        target, slot = self._park_target(msg)
        traj = msg.trajectory

        if target is not None:
            d_target = distance_2d(pos, target)
        elif traj:
            d_target = distance_2d(pos, traj[-1])
        else:
            d_target = 0.0

        # 车位类型只在「刚识别到该车位」时判一次并锁存：平行/斜坡车位
        # 长轴与车头平行 → 「先开过车位再倒车」；垂直车位 → 转向驶入。
        if slot is not None:
            slot_key = getattr(slot, "id", None)
            if slot_key != self._park_slot_id:
                self._park_slot_id = slot_key
                slot_axis = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
                # 车位轴线是双向的：与车头夹角小于 0.5rad 视为平行车位。
                ang = min(abs(norm_angle(slot_axis - yaw)),
                          abs(norm_angle(slot_axis + math.pi - yaw)))
                self._park_parallel_slot = ang < 0.5
                self._park_reverse_latched = False
                self._park_traj_hint_done = False
                self._park_align_wait_since = None
                self._park_avoid_path = None
                self._park_avoid_slot = None
                self._park_avoid_done = False
                self._park_reverse_entry = False
        parallel_slot = bool(self._park_parallel_slot)
        # 推荐轨迹已经直接进到车位（通常是平台给的倒车入库路径）时，
        # 优先沿推荐轨迹倒车入库；只有轨迹不到车位时才用自规划路径。
        traj_reaches = False
        traj_end_dist = None
        if target is not None and msg.trajectory:
            traj_end_dist = distance_2d(msg.trajectory[-1], target)
            traj_reaches = traj_end_dist <= 4.0
        if not self._park_traj_hint_done:
            self._park_traj_hint_done = True
            t_end = msg.trajectory[-1] if msg.trajectory else None
            tgt = (f"({target.x:.1f},{target.y:.1f})"
                   if target is not None else "None")
            s_info = ""
            if slot is not None:
                s_info = (f" 车位=({slot.pos_x:.1f},{slot.pos_y:.1f})"
                          f" ori={getattr(slot, 'ori_z', 0.0):+.1f}deg")
            end_info = (f"({t_end.x:.1f},{t_end.y:.1f})"
                        if t_end is not None else "None")
            print(f"[PARK] 轨迹末端={end_info} 目标={tgt}{s_info}")
            if slot is not None:
                lane = self._nearest_lane(
                    Vector3(slot.pos_x, slot.pos_y, 0.0), None)
                if lane is not None:
                    lane_obj, lane_pts, _ = lane
                    li = closest_point_index(lane_pts, Vector3(
                        slot.pos_x, slot.pos_y, 0.0))
                    lp = lane_pts[li]
                    print(f"[PARK] 车位处车道中心=({lp.x:.1f},{lp.y:.1f}) "
                          f"宽={getattr(lane_obj, 'width', 0.0):.1f}m")
            if traj_reaches:
                print(f"[PARK] 推荐轨迹进入车位（末端距目标 "
                      f"{traj_end_dist:.1f}m），按轨迹倒车入库")
            elif traj_end_dist is not None:
                print(f"[PARK] 推荐轨迹末端距车位 {traj_end_dist:.1f}m，"
                      f"先沿轨迹行驶，末端点对点入位")
        # 路径以平台推荐轨迹为准：不再用自规划的前进/倒车曲线覆盖，
        # 避免车辆斜插到道路边沿、走错路径。轨迹走完后才切换到
        # 车位中心点对点对齐。

        # 调试信息：车头与车位长轴的夹角、车身到最近障碍物的间距
        if slot is not None:
            slot_axis_now = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
            if abs(norm_angle(slot_axis_now - yaw)) > math.pi / 2:
                slot_axis_now = norm_angle(slot_axis_now + math.pi)
            self._park_heading_err = norm_angle(slot_axis_now - yaw)
        else:
            self._park_heading_err = 0.0
        self._park_gap = self._park_obstacle_gap(msg, pos, yaw)
        if self._park_gap < 0.8:
            now_near = msg.scene_status.used_time
            if (self._park_near_log_t is None
                    or now_near - self._park_near_log_t >= 1.0):
                self._park_near_log_t = now_near
                body = Vector3(
                    pos.x + math.cos(yaw) * self.cfg.PARK_BODY_OFFSET,
                    pos.y + math.sin(yaw) * self.cfg.PARK_BODY_OFFSET, 0.0)
                near = None
                best = float("inf")
                for ob in msg.obstacles:
                    if (ob.id == msg.main_vehicle.id
                            or ob.type not in PARK_VEHICLE_TYPES):
                        continue
                    d = distance_2d(Vector3(ob.pos_x, ob.pos_y, 0.0), body)
                    if d < best:
                        best, near = d, ob
                if near is not None:
                    print(f"[PARK] 近障碍 id={near.id} type={near.type} "
                          f"pos=({near.pos_x:.1f},{near.pos_y:.1f}) "
                          f"dist={best:.1f}m gap={self._park_gap:.2f}m")
        else:
            self._park_near_log_t = None

        # 1) 到达目标点：刹停并持续踩刹车。
        #    不用 P 档保持：部分仿真里 P 档不提供制动力，15° 坡上会溜车，
        #    反而把车带离停车点；DRIVE + 满刹车是确定能刹住的。
        #    还在低速移动时刹车行程限幅，避免减速度超过 5m/s² 丢加速度加分。
        stop_dist = self.cfg.PARK_STOP_DIST
        if d_target <= stop_dist:
            was_hold = (self._park_mode == "hold")
            hold_ok, hold_why = self._park_hold_ok(msg, slot)
            now = msg.scene_status.used_time
            if not hold_ok:
                if self._park_align_wait_since is None:
                    self._park_align_wait_since = now
                    print(f"[PARK] 到点但姿态不达标，继续精修: {hold_why}")
                waited = now - self._park_align_wait_since
                if waited < self.cfg.PARK_ALIGN_HOLD_TIMEOUT:
                    # 不驻车：继续用低速向车位中心精修，下面的速度/转向
                    # 逻辑会以最小蠕动速度运行。
                    self._park_mode = "align_wait"
                else:
                    hold_ok = True
                    print(f"[PARK] 精修超时，按当前姿态驻车: {hold_why}")
            if hold_ok:
                self._park_align_wait_since = None
                if speed <= self.cfg.PARK_HOLD_SPEED:
                    # 已停稳：满刹保持（静止时加速度为 0，不影响加分）
                    vc.throttle, vc.brake = 0.0, 1.0
                    self._park_last_throttle = 0.0
                    self._park_last_brake = 1.0
                else:
                    # 低速移动中：刹车限幅 + 斜率限制，避免减速度尖峰
                    vc.throttle, vc.brake = self._park_pedals(0.0, 1.0)
                vc.steering = 0.0
                self._park_mode = "hold"
                if not was_hold:
                    print(f"[PARK] 驻车成功: {hold_why}")
                self._park_stall_since = None
                self._park_ff = self.cfg.PARK_SLOPE_FEEDFORWARD
                return vc
        else:
            self._park_align_wait_since = None

        # 2) 目标越近越慢；但保留最小蠕动速度，确保能蠕动到停车点
        if d_target <= self.cfg.PARK_CREEP_DIST:
            creep = max(self.cfg.PARK_MIN_CREEP_SPEED,
                        self.cfg.PARK_CREEP_GAIN * d_target)
            target_speed = min(self.cfg.PARK_CREEP_SPEED, creep)
        elif d_target <= self.cfg.PARK_SLOW_DIST:
            target_speed = self.cfg.PARK_SPEED
        else:
            target_speed = min(self.cfg.PARK_APPROACH_SPEED,
                               self._cruise_target_speed(msg))

        # 3) 轨迹进度 + 前进/倒车判断
        traj_done = (not traj
                     or distance_2d(pos, traj[-1])
                     <= self.cfg.PARK_TRAJ_DONE_DIST)
        idx = None
        reverse = False
        if traj and len(traj) >= 2:
            idx = self._park_path_index(traj, pos)
            reverse = self._park_path_reverse(traj, idx, pos, yaw)
        # 平行车位倒车入库：先沿车道向前开过车位，再倒进去。
        # 轨迹走完（或没有轨迹）时若还没越过车位前端，先继续向前开到
        # 倒车起步点，不要停在车位旁边硬倒。
        prepare_target = None
        if (parallel_slot and slot is not None and traj_done
                and not self._park_passed_slot(msg, slot)):
            prepare_target = self._park_start_point(msg, slot)
            reverse = False
        elif target is not None and traj_done:
            reverse = self._park_should_reverse(msg, target, slot, reverse)
        # 倒车方向锁存：一旦进入倒车段，直到到达目标都不再切回前进。
        # 否则车到车位附近时目标点落到车后/车前反复变化，会出现
        # shift/point 每帧来回切、永远停不下来的现象。
        if reverse:
            self._park_reverse_latched = True
        elif d_target > 4.0:
            self._park_reverse_latched = False
        if self._park_reverse_latched:
            reverse = True

        # 推荐轨迹末端到车位之间如果被第一辆车挡住：先向旁边借道绕过去，
        # 再从车位开口转入。避免像日志里那样直接顶到第一辆车旁停车。
        avoid_active = False
        if (target is not None and slot is not None
                and not self._park_avoid_done):
            if self._park_avoid_path is None:
                ob, ob_dist = self._park_front_obstacle(msg, pos, yaw)
                # 提前转弯：只要前方 20m 内发现挡路车，就立即规划绕行，
                # 不再等到推荐轨迹末端才打方向。
                if ob is not None and (traj_done or ob_dist < 15.0):
                    path = self._park_build_avoid_path(msg, slot, ob)
                    if path is not None:
                        self._park_avoid_path = path
                        self._park_avoid_slot = getattr(slot, "id", None)
            if self._park_avoid_path is not None:
                idx_a = closest_point_index(self._park_avoid_path, pos)
                if (idx_a >= len(self._park_avoid_path) - 2
                        or distance_2d(
                            pos, self._park_avoid_path[-1]) < 1.2):
                    print("[PARK] 绕行结束，挂 R 档倒车入库")
                    self._park_avoid_done = True
                    self._park_avoid_path = None
                    self._park_reverse_entry = True
                    self._park_reverse_path_pts = None
                    self._park_traj_idx = None
                    self._park_reverse_latched = True
                else:
                    avoid_active = True
                    reverse = False
                    self._park_reverse_latched = False
        if self._park_reverse_entry:
            # 先左转到左侧车道、开过车位，再倒车入库
            reverse = True
            avoid_active = False
            self._park_reverse_latched = True
        self._park_reverse = reverse
        if prepare_target is not None:
            target_speed = self.cfg.PARK_SPEED
        elif reverse:
            target_speed = min(target_speed, self.cfg.PARK_REVERSE_SPEED)
        if self._park_reverse_entry and d_target <= 3.0:
            # 倒车最后 3m 再降速，减小回正后的过冲
            target_speed = min(target_speed, 0.5)
        if avoid_active:
            # 绕车段速度放慢，保证横向净空和舒适性
            target_speed = min(target_speed, 2.0)

        # 4) 需要换向且车还在动：先刹停，下一帧再换挡。
        #    刹车限幅，避免换挡前的减速度超过 5m/s²。
        cur_reverse = (msg.main_vehicle.gear == GearMode.REVERSE)
        if reverse != cur_reverse and speed > 0.2:
            vc.gear = msg.main_vehicle.gear
            vc.throttle, vc.brake = self._park_pedals(0.0, 1.0)
            vc.steering = 0.0
            self._park_mode = "shift"
            return vc
        vc.gear = GearMode.REVERSE if reverse else GearMode.DRIVE

        # 5) 转向：倒车段/轨迹走完后以目标点为准（对齐车位居中）；
        #    前向接近段继续跟推荐轨迹，避免车还没摆好位置就提前打方向。
        use_point = (target is not None
                     and (traj_done
                          or (d_target <= self.cfg.PARK_ALIGN_DIST
                              and reverse)))
        cte = 0.0
        if self._park_reverse_entry:
            # 已经在左侧车道开过车位：挂 R 档倒车入库
            if d_target <= 4.0:
                self._park_mode = "reverse_align"
                vc.steering = self._park_steer_to_point(
                    msg, target, slot, True)
            else:
                self._park_mode = "reverse_entry"
                path = self._park_reverse_path(msg, target, slot)
                idx = self._park_path_index(path, pos)
                vc.steering = self._park_traj_steer(
                    msg, path, idx, True,
                    lookahead=self.cfg.PARK_PATH_LOOKAHEAD)
        elif avoid_active and self._park_avoid_path is not None:
            # 借旁边车道绕过第一辆车
            self._park_mode = "avoid"
            vc.steering = steering_control(
                pos, yaw, max(speed, 1.0), self._park_avoid_path,
                self.cfg, self._steer_gain, lookahead=1.8)
        elif prepare_target is not None:
            # 向前开到倒车起步点（车尾越过车位前端）
            self._park_mode = "prepare"
            vc.steering = steering_control(pos, yaw, max(speed, 1.0),
                                           [pos, prepare_target],
                                           self.cfg, self._steer_gain)
        elif use_point:
            self._park_mode = "point"
            vc.steering = self._park_steer_to_point(msg, target, slot, reverse)
        elif traj and idx is not None and not traj_done:
            self._park_mode = "traj"
            vc.steering = self._park_traj_steer(msg, traj, idx, reverse)
            cte, _ = cross_track_error(traj, pos)
        elif target is not None:
            self._park_mode = "point"
            vc.steering = self._park_steer_to_point(msg, target, slot, reverse)
        else:
            self._park_mode = "stop"
            vc.steering = 0.0

        # 6) 倒车防撞：后方保险杠间距过小就停
        if reverse:
            rear = find_rear_vehicle(msg, pos, yaw, self.cfg)
            if rear is not None:
                gap = math.hypot(rear.pos_x - pos.x, rear.pos_y - pos.y)
                ego_len = float(getattr(msg.main_vehicle, "length", 4.5) or 4.5)
                rear_len = float(getattr(rear, "length", 4.5) or 4.5)
                bumper = gap - (ego_len + rear_len) / 2.0
                if bumper < self.cfg.PARK_REVERSE_HARD_GAP:
                    target_speed = 0.0

        # 7) 横向偏差偏大：再降速回正，减少压线概率
        if abs(cte) > self.cfg.PARK_LAT_SLOW:
            target_speed = min(target_speed, self.cfg.PARK_SLOW_SPEED)

        # 7b) 车身四周障碍物接近保护（碰撞 5*v）：贴着别人车时降速，
        #     快贴上就停车。竖向/横向都用车身矩形算，转弯扫掠也能兜住。
        if self._park_gap < self.cfg.PARK_COLLISION_GAP:
            target_speed = 0.0
        elif self._park_gap < self.cfg.PARK_CAUTION_GAP:
            target_speed = min(target_speed, self.cfg.PARK_NEAR_SPEED)

        # 8) 速度闭环 + 坡道自适应油门前馈
        throttle, brake = tracking_speed_control(speed, target_speed, self.cfg)
        if target_speed > 0.1:
            self._park_ff += self.cfg.PARK_FF_GAIN * (target_speed - speed)
            self._park_ff = min(self.cfg.PARK_FF_MAX,
                                max(0.0, self._park_ff))
            if throttle > 0.0:
                throttle = min(1.0, throttle + self._park_ff)
        else:
            self._park_ff = self.cfg.PARK_SLOPE_FEEDFORWARD

        # 9) 卡住检测：该走了却一直不动（坡道阻力太大），1s 后强制给油
        now = msg.scene_status.used_time
        if target_speed > 0.2 and speed < 0.05:
            if self._park_stall_since is None:
                self._park_stall_since = now
            elif now - self._park_stall_since >= self.cfg.PARK_STALL_TIME:
                throttle = max(throttle, 0.75)
                brake = 0.0
                self._park_ff = max(self._park_ff, 0.45)
        else:
            self._park_stall_since = None

        vc.throttle, vc.brake = self._park_pedals(throttle, brake)
        return vc


# ============================ 入口 ============================
class _TeeStream:
    """把 print 同时写到控制台和日志文件。"""

    def __init__(self, *streams):
        self._streams = streams

    def write(self, data):
        for stream in self._streams:
            if stream is None:
                continue
            try:
                stream.write(data)
            except Exception:
                pass
        return len(data)

    def flush(self):
        for stream in self._streams:
            if stream is None:
                continue
            try:
                stream.flush()
            except Exception:
                pass

    def isatty(self):
        return False


def main():
    # IDE 调试时控制台输出不会写进 Trae 的日志，这里主动同步一份，
    # 方便把完整的 [PARK]/[init] 日志发出来定位问题。
    log_path = Path(__file__).resolve().parent / "park_run.log"
    log_fp = None
    try:
        log_fp = open(log_path, "w", encoding="utf-8", buffering=1)
    except OSError:
        log_fp = None
    if log_fp is not None:
        sys.stdout = _TeeStream(sys.stdout, log_fp)
        sys.stderr = _TeeStream(sys.stderr, log_fp)
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s",
                        stream=sys.stdout, force=True)
    print(f"[LOG] 控制台输出同步写入: {log_path}")
    api = SceneAPI()

    if keyboard is not None:
        keyboard.add_hotkey("space", api.retry_level)   # 重开
        keyboard.add_hotkey("n", api.skip_level)        # 跳关

    api.connect()
    static = api.get_scene_static_data()

    controller = SingleCarController()
    controller.init_scene(static)

    for msg, frames in api.main_loop():
        vc = controller.decide(msg)
        api.set_vehicle_control(vc)


if __name__ == "__main__":
    main()
