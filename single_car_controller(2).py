"""单车场景元素题控制器骨架（基于 test.py 重构）。

用法（conda bs 环境，先启动仿真场景，再运行本脚本）：
    /c/ProgramData/anaconda3/envs/bs/python.exe single_car_controller.py

设计思路：
    SingleCarController 内部是一个场景状态机。每帧根据观测信号在
        CRUISE      —— 纯追踪轨迹跟踪 + 速度控制（默认，覆盖直行/转弯/变道/环岛/超车等）
        STOP        —— 到目标点刹停并保持（车辆停止 / 上下坡驻车）
        FOLLOW      —— 跟随前车保持间距（车辆跟随 / 紧急停止）
        WAIT_LIGHT  —— 红灯停在停止线前（路口题运行时触发）
        WAIT_GAP    —— 绿灯禁行：出口被阻塞时停在停止线前，出口畅通后通过
        PARK        —— 通用泊车：异形/斜列车位对齐车位长轴倒车入库（规则 2.23）
        U_TURN      —— U 型弯专项：曲率限速 + 短前瞻 + 加速度保护
        SPEED_LIMIT —— 限速行驶专项：识别限速牌 + 限速目标 + 硬超速保护
        ROUNDABOUT  —— 环岛专项：环道曲率限速 + 出环加速 + 禁压线
        OVERTAKE    —— 左侧超车专项：前车间距限速 + 变道超车 + 终点车道自检
        AUXILIARY   —— 辅路驶入、驶出专项：曲率限速 + 禁压线 + 终点自检
        HILL_PARK   —— 上下坡驻车：停车曲线 + 精确驻车 + 5s 保持
        T_JUNCTION  —— 丁字路口通行：无信号让行 + 冲突车辆检测 + 禁压线
        CROSSROADS  —— 十字路口通行：信号灯停车 + 红灯位置 + 路口冲突检查
        UNPROTECTED_LEFT —— 无保护左转：左转灯判断 + 对向/横向让行 + 备用左转路径
        VERTICAL_PARK —— 垂直车道泊车（controller6 流程）：准备点停稳
                        → 规划曲线倒车入库 → 5s 保持
        PARALLEL_PARK —— 平行车道泊车：S 弯倒车入库 + 5s 保持
        CUTOUT      —— 车辆切出专项：驶离原道路进入另一条道路
    之间切换，再分派到对应控制函数。

    直行加速度保护：CRUISE 分支在输出踏板前按「满油门 4.5m/s²、满刹车
    7.5m/s²」的标定限幅，保证车辆直行过程中纵向 |a| 不超过 5m/s²。

    状态切换优先级的约定（_update_state 中体现）：
        红灯 + 接近停止线 > 场景分类（停车/跟随/泊车/U 型弯）> 默认巡航

    场景分类（classify_scene）依赖 sub_scenes[].name 的关键词，实测到
    真实场景名后按需补 SCENE_HINTS。

    U 型弯评分约束（场景元素评分规则 2.6）：
        100s 内到达终点；压单实线/双黄线/道路边沿线每类首次扣 20；
        默认限速 60km/h；|a|≤5m/s² 加 10 分。
        U_TURN 分支把目标速度压到 9m/s、横向加速度压到约 1.6m/s²，
        并对目标速度、油门/刹车、实测加速度和转向变化率做限幅。

        禁压线：从静态道路数据索引单实线/双黄线/道路边沿线，实时计算
        车身边缘到线的余量；余量不足时自动降速，日志输出
        clr/margin/min_body_margin，场景结束打印是否越过禁压线。

    限速行驶评分约束（场景元素评分规则 2.9）：
        200s 内到达终点；默认限速 60km/h；有标志时以标志值（km/h）为准；
        超速扣 20*(v_max-v_limit)；压线每类 20；|a|≤5m/s² 加 10 分。
        SPEED_LIMIT 分支解析 SpeedLimit|xx 标志，目标速度取限速的 88%
        （至少低 3km/h），实测速度硬上限为 limit-3km/h；前方更低限速牌
        提前 200m 开始降速，但不会因为前方出现更高限速牌而提前加速。

    环岛驶入、驶出评分约束（场景元素评分规则 2.13）：
        200s 内到达终点；压线每类 20；默认限速 60km/h；|a|≤5 加 10 分。
        ROUNDABOUT 分支按环道曲率把速度压到 v=sqrt(1.5/κ)，上限 8m/s，
        硬速度上限 9m/s；车身边缘余量低于 0.70m 时降速并叠加很小的
        “远离最近禁压线”转向偏置；出环后自动加速。

    左侧车道超车评分约束（场景元素评分规则 2.14 + 你的补充要求）：
        200s 内完成；压线每类 20；碰撞扣 5×v；默认限速 60km/h；
        |a|≤5 加 10 分；必须从高速（左）车道超越前车，最后回到与
        起点同一车道。
        OVERTAKE 分支主动生成向左的横向偏移：距前车 75m 内开始左移，
        在左侧车道保持高速超越；超过前车 50m 后横移回原车道；回到
        原车道后按终点距离减速并停车。
        前车纵向间距 11m 内按间距收敛，6m 时跟前车同速；一旦横向
        中心距超过“两车半宽 + 0.5m”，立即解除前车限速，高速通过。
        报告输出 start_lane/end_lane，并检查两者是否相同。

    辅路驶入、驶出评分约束（场景元素评分规则 2.12）：
        200s 内到达终点；压线每类 20；到达主路终点不视为完成；
        默认限速 60km/h；|a|≤5 加 10 分。
        AUXILIARY 分支按辅路轨迹曲率限速，上限 10m/s（36km/h）；
        复用禁压线安全层和加速度保护，报告终点距离及起止车道，
        终点距离过大时提示“可能停在主路终点”。

    车辆汇入评分约束（场景元素评分规则 2.26）：
        200s 内到达终点；压线扣 20；默认限速 60km/h，超速扣 10；
        |a|≤5 加 10 分；终点与起点不在同一条道路上，未真正驶入
        目标道路不视为完成。
        MERGE 分支沿推荐轨迹完成加速车道→主路的汇入：目标速度
        12m/s，按曲率限速并保留限速牌约束；用推荐轨迹把周围车辆
        投影成“同路径前车”，按 12m 目标间距/6m 极限间距收敛目标
        速度，避免汇入过程中追尾；报告起止道路、是否已驶入目标
        道路、最小前车间距、压线余量、超速和加速度自检结果。

    车辆切出评分约束（场景元素评分规则 2.26 车辆切出部分）：
        200s 内到达终点；压线每类 20；默认限速 60km/h；|a|≤5 加 10；
        终点与起点不在同一条道路上，未沿推荐轨迹真正驶入目标道路
        不视为完成。
        CUTOUT 分支用更低的横向加速度（2.8m/s²）提前减速、贴着推荐
        轨迹驶离原道路；相对推荐轨迹横向偏差过大时主动降速回正（切出
        段常贴着导流线/实线）；按前方路径偏转方向打转向灯；报告
        压线余量、横向偏差、终点距离、超速和加速度自检结果。

    异形（斜列）泊车评分约束（场景元素评分规则 2.23，移植自 controller1）：
        200s 内完成；压线每类 20；触碰对手车按 5×v 扣分；
        默认限速 60km/h；|a|≤5 加 10；总分 200。
        PARK 先用车位长轴与入口方向的夹角识别斜列车位（|cos| 在
        0.40~0.97 之间）：车头对齐车位长轴（优先与邻车一致），沿车道
        驶过空位到准备点停稳，再按「直线→圆弧→直线」解析路径倒车，
        斜列末段沿车位长轴直倒进中心；规划时对曲率、邻车间隙和黄实线
        余量逐条校核，倒车中再按真实位姿刹停保护，停稳后保持 5s。

    上下坡驻车评分约束（场景元素评分规则 2.16）：
        200s 内完成；压线每类 20；驻车 5s 后位置误差 e 扣
        20*max(e-0.2,0)；速度/加速度为 0 保持 5s；|a|≤5 加 10；总分 200。
        HILL_PARK 用 v=sqrt(2*a*d) 停车曲线低速接近驻车点，接近后
        限速蠕行并锁存刹车；停稳后保持，报告位置误差、预计扣分和保持时间。

    丁字路口通行评分约束（场景元素评分规则 2.17）：
        200s 内完成；压线每类 20；碰撞扣 5×v；无交通信号灯；
        默认限速 60km/h；|a|≤5 加 10 分；总分 200。
        T_JUNCTION 从静态道路端点聚类识别路口，检测路口冲突区内的
        横向/对向来车，提前减速并在让行点锁存制动；冲突清空后通过；
        同向前车按跟车间距处理，压线和加速度保护与其他场景一致。

    十字路口通行评分约束（场景元素评分规则 2.18）：
        200s 内完成；压线每类 20；碰撞扣 5×v；违反交通信号扣 5×v；
        红灯时车头距停止线 10m 进入检测区，须停在停止线前 0-3m，
        否则扣 20；默认限速 60km/h；|a|≤5 加 10；总分 200。
        CROSSROADS 选择与自车道路匹配的前方信号灯，进入路口前锁存
        同一个灯（避免接近停止线时被横向/对向的灯顶替而闯红灯）；
        红灯/黄灯按 v=sqrt(2as) 提前减速，并按当前车速的制动距离
        提前触发最终制动，保证车头停在停止线前 0-3m；绿灯检查路口
        横向冲突车辆，冲突时在让行点停车。闯红灯判定按评分口径改为
        「车头越过停止线瞬间」的灯态 + 车速快照：越线后才变红不算，
        越线瞬间是红灯则按该瞬间车速 5*v 记违规，之后灯态变化不再
        覆盖该快照。压线、碰撞和加速度保护与其他场景一致。

    无保护左转评分约束（场景元素评分规则 2.19）：
        200s 内完成；压线每类 20；碰撞扣 5×v；违反交通信号扣 5×v；
        红灯时车头距停止线 10m 进入检测区，须停在停止线前 0-3m，
        否则扣 20；默认限速 60km/h；|a|≤5 加 10；总分 200。
        UNPROTECTED_LEFT 使用独立左转控制器（移植自
        single_car_controller3.py）：只认本车道路的左转箭头/圆盘灯，
        信号灯状态做多帧校验防跳变；左转红灯必须停在停止线前 0-3m，
        左转绿灯区分 protected（保护箭头）与 permissive（无保护圆灯）
        两种相位，无保护相位按对向/横向车流的预测轨迹空隙决定是否
        进入路口；推荐轨迹不含左转时自动生成 Bézier 备用左转路径，
        越过停止线后沿左转路径完成转弯。油门/刹车命令做幅值和变化率
        限制，加速度保护与十字路口一致。

    垂直车道泊车评分约束（场景元素评分规则 2.21）：
        200s 内完成；压线扣 20；碰撞扣 5×v；到达停车检查点后速度、
        加速度均为 0 并保持 5s，否则该场景不得分；默认限速 60km/h；
        |a|≤5 加 10。
        赛题示意图为直车道旁三连垂直车位：左右车位各停一辆绿车，
        中间为空位，自车从左侧沿车道驶入，倒车入库后车头朝外。
        VERTICAL_PARK 走 controller7 的泊车流程：以平台推荐轨迹为主，
        轨迹带倒车段时按切向自动挂 R 档、前进/倒车各自纯追踪；轨迹
        走完或接近车位后朝车位中心点对点入位，航向/车角不达标时低速
        精修；全程按车身矩形做障碍物接近保护（碰撞 5×v），踏板限幅 +
        斜率限制保证 |a|≤5；到点并真正入库后 DRIVE+满刹保持 5s。
        报告用时、压线余量、停车误差、航向偏差、保持时间、最小障碍物
        余量和加速度自检。

    平行车道泊车评分约束（场景元素评分规则 2.22，移植自 controller6）：
        200s 内完成；压线扣 20；碰撞扣 5×v；驶入平行车位后速度、
        加速度均为 0 并保持 5s；默认限速 60km/h；|a|≤5 加 10。
        赛题示意图为直车道旁三连平行车位：左右车位各停一辆绿车，
        中间为空位，自车沿车道驶过空位后倒车进入车位。
        PARALLEL_PARK 先沿车道低速驶到空位前方的准备点（车位前端外侧，
        并向车道内侧偏约 0.45m，把倒车横向距离压到约 3m）停稳，再对
        后轴规划“圆弧-直线-反圆弧-直线”S 形倒车路径，对每条候选路径
        校核曲率与邻车间隙后取最安全方案；倒车用后轴纯追踪 + 缓和
        速度环（避免低速油门/刹车振荡），末端航向与车道平行；停稳后
        挂 PARKING 保持 5s。报告用时、倒车最高速度、压线/黄线余量、
        停车误差、保持时间、最小障碍物余量和加速度自检。

    算法优化（依据 1.docx《四、算法该如何优化》）：
        纵向控制：默认启用 PID（kp=0.2 / ki=0.01 / kd=0.05），带积分限幅
        与微分低通；回退支路把固定前馈 B 由 0.2 降到 0.03，避免稳态超速。
        横向控制：轨迹先做局部平滑（保留端点），再按“当前车速 × K”选前瞻
        点；方向盘映射保持 度/45 × STEERING_GAIN(2.0)，与文档推荐一致。
        泛化与简洁：公共工具集中在 clamp / norm_angle / PIDController /
        smooth_trajectory；路口工具的限幅与角度归一化复用通用实现；
        decide() 的逐状态日志分支改为 _telemetry_line() 表驱动。

    场景注释约定：
        每个模块/函数上方统一写一行
            # [场景] 场景名称 | 任务：该模块在场景中的职责
            # [通用] 模块名称 | 任务：该模块的通用职责
        27 个赛题场景与控制器入口的对照见文档末尾的索引表；
        新增场景只需在 SCENE_HINTS / SCENE_STATE / SCENE_SAW_ATTR /
        STATE_HANDLERS / DRIVE_SCENE_TASKS 五张表各补一行。

    斜坡泊车评分约束（场景元素评分规则 2.24，移植自 controller6）：
        200s 内完成；压线扣 20；碰撞扣 5×v；驶入与坡道平行的车位后
        速度/加速度为 0 并保持 5s（斜坡上靠刹车防止溜车）。
        SLOPE_PARK 走 controller6 的平行/斜坡专用流程：沿坡道驶到准备点
        停稳挂倒挡，按“圆弧-直线-反圆弧-直线”解析生成 S 形倒车路径，
        对每条候选路径校核曲率与邻车间隙后取最安全方案；倒车用后轴
        纯追踪，速度环在斜坡上加硬（低速给足油门、超速立即加刹车）；
        停稳后挂 PARKING + 0.9 刹车保持 5s。报告用时、倒车最高速度、
        压线/黄线余量、停车误差、保持时间、最小障碍物余量和加速度自检。
"""

import copy
import logging
import math
import re
import time
import traceback
from dataclasses import dataclass
from enum import Enum, auto
from types import SimpleNamespace

try:
    import keyboard
except ImportError:  # keyboard 库可选，没装就不注册热键
    keyboard = None

from metacar import (
    SceneAPI,
    GearMode,
    VehicleControl,
    Vector3,
    SimCarMsg,
    SceneStaticData,
    ObstacleType,
    TrafficLightState,
    LineType,
)

# 把 metacar 的 socket 监听/连接日志落盘，便于判断是否在等仿真场景连接。
logging.basicConfig(
    filename="single_car_controller.log",
    format="%(asctime)s - %(name)s - %(levelname)s - %(message)s",
    level=logging.INFO,
    encoding="utf-8",
    force=True,
)


# ============================ 配置 ============================
# [配置] 全部场景参数 | 任务：集中管理 27 个赛题场景的速度/限距/泊车阈值
class Config:
    TARGET_SPEED = 15.0          # 默认巡航速度 m/s（默认限速 60km/h≈16.67，留余量）
    MAX_ACCEL = 5.0              # 加速度上限 m/s²，满足「|a|≤5」加分项
    FOLLOW_GAP = 5.0             # 跟车目标「中心点间距」m（规则以中心点计）
    FOLLOW_LATERAL_TOL = 3.0     # 判定「同车道前车」的横向容差 m
    STOP_REACH_DIST = 1.0        # 判定「到达目标点」的距离阈值 m
    LIGHT_STOP_DIST = 12.0       # 红灯时距停止线该距离内开始制动
    STOP_LINE_RANGE = 2.0        # 红灯停车允许区间（规则要求停止线前 0-3m）
    STOP_LINE_MAX = 3.0          # 规则允许的最大停车距离 m
    LIGHT_DETECT_DIST = 10.0     # 规则检测距离：车头距停止线 10m 进入检测区
    LIGHT_LOOKAHEAD_DIST = 60.0  # 红灯最远探测距离，提前规划才能平稳停车
    LIGHT_APPROACH_DECEL = 2.5   # 停车曲线 v=sqrt(2·a·s) 的减速度 m/s²
    INTERSECTION_SLOW_DIST = 30.0  # 车头距停止线该距离内按路口限速行驶
    INTERSECTION_SPEED = 8.0       # 接近/通过路口时的限速 m/s
                                   # 必须先降到 8m/s：这样车头到停止线 10m
                                   # 时才有足够距离停在 0-3m 区间
    # ---- 绿灯禁行（规则 2.25：绿灯时路口出口阻塞，不得驶入路口） ----
    GREEN_HOLD_DIST = 55.0         # 停止线后该范围内有阻塞车辆 → 不驶入路口 m
    GREEN_CRUISE_SPEED = 8.0       # 全场景匀速目标 m/s（28.8km/h，|a|≤5 更稳）
    GREEN_COMMIT_DIST = 15.0       # 车头距停止线该距离内且出口畅通 → 决定驶入 m
                                   # 15m 处安全停车曲线恰为 8m/s，起步后无需再减速
    GREEN_ACCEL_RATE = 1.2         # 目标速度上升速率 m/s²（平稳起步，匀速段不抖）
    GREEN_DECEL_RATE = 2.5         # 目标速度下降速率 m/s²（≤5，留 2.5 余量）
    GREEN_LINE_BIAS_GAIN = 0.25    # 靠近双黄线/实线时的转向回中增益
    GREEN_HOLD_SPEED = 1.5         # 低于该车速的车辆视为阻塞（排队/静止） m/s
    GREEN_HOLD_LATERAL = 3.0       # 判定车辆「在自车路径上」的横向容差 m
    GREEN_MIN_CLEAR_TIME = 3.0     # 绿灯剩余时间少于该值时不驶入 s
    GREEN_CONFLICT_HORIZON = 3.0   # 起步前碰撞预判时间窗 s
    GREEN_FOLLOW_DIST = 15.0       # 起步后前方该距离内有车时限速跟随 m
    LOOKAHEAD_K = 0.5            # 前瞻距离系数（速度 × K）
    MIN_LOOKAHEAD = 2.0          # 最小前瞻距离 m；低速过急弯时前瞻必须小，否则切内角
    STEERING_GAIN = 2.0          # 转向增益（test.py 实测 ×2 效果更好）
    LAT_ACCEL_LIMIT = 4.0        # 弯道横向加速度上限 m/s²，越小过弯越慢越稳

    # ---- 算法优化（依据 1.docx：速度 PID + 局部重规划平滑 + 前瞻选点） ----
    USE_SPEED_PID = True          # True=启用 PID 速度环；False=退回 P+小前馈
    SPEED_PID_KP = 0.2            # 比例增益：响应快慢，过大超调
    SPEED_PID_KI = 0.01           # 积分增益：消除稳态误差，过大会积分饱和
    SPEED_PID_KD = 0.05           # 微分增益：抑制超调，过大对噪声敏感
    SPEED_PID_DT = 0.05           # 控制周期估计 s（无外部 dt 时使用）
    SPEED_PID_I_LIMIT = 0.5       # 积分限幅，防积分饱和
    SPEED_PID_D_ALPHA = 0.5       # 微分低通系数，0~1，越大越平滑
    SPEED_FF_BIAS = 0.03          # P 回退支路前馈（文档建议 0~0.05，原 0.2 偏大）
    USE_TRAJ_SMOOTHING = True     # 轨迹先局部平滑再前瞻选点，抑制画龙
    TRAJ_SMOOTH_ALPHA = 0.35      # 平滑权重，0=不平滑，越大越平滑但入弯略滞后
    CURVE_LOOKAHEAD = 20.0       # 弯道曲率前瞻距离 m（提前多远看前方曲率）

    # ---- U 型弯专项 ----
    # 评分要点：100s 内完成、单实线/双黄线/道路边沿线每类首次压线扣 20、
    # 默认限速 60km/h、|a|≤5m/s² 加 10 分。
    # 50m 半径的 U 型弯不需要高车速，降速换取横向精度、避免压线更划算。
    U_TURN_SPEED = 9.0             # U 型弯目标速度 m/s（32.4km/h）
    U_TURN_LAT_ACCEL = 2.0         # U 型弯横向加速度上限 m/s²（v=sqrt(a/κ)）
    U_TURN_CURVE_LOOKAHEAD = 40.0  # 曲率预瞄距离 m，提前 40m 开始降速
    U_TURN_LOOKAHEAD_K = 0.55      # U 型弯纯追踪前瞻 = 速度 × K
    U_TURN_MIN_LOOKAHEAD = 3.5     # U 型弯最小前瞻 m
    U_TURN_MAX_LOOKAHEAD = 6.0     # U 型弯最大前瞻 m
    U_TURN_MAX_THROTTLE = 0.45     # U 型弯油门硬上限
    U_TURN_MAX_BRAKE = 0.45        # U 型弯刹车硬上限
    U_TURN_START_THROTTLE = 0.08   # 起步油门，极小步自适应放大，防止第一脚就超 5
    U_TURN_START_BRAKE = 0.12      # 初始刹车，极小步自适应放大
    CAP_STEP_UP = 0.01             # 实测加速度安全时，每帧放大的油门/刹车量
    CAP_STEP_DOWN = 0.85           # 实测加速度超限时，油门/刹车上限的收缩比例
    ACCEL_TARGET = 2.0             # 目标纵向加速度 m/s²（留 3m/s² 余量）
    DECEL_TARGET = 1.6             # 目标纵向减速度 m/s²
    ACCEL_GUARD = 3.2              # 实测加速度超过该值强制收油门（距 5 留 1.8 余量）
    DECEL_GUARD = 3.2              # 实测减速度超过该值强制松刹车
    STEER_FILTER = 0.5             # 转向一阶平滑系数（0~1，越大越平滑）
    STEER_RATE_LIMIT = 0.20        # 每帧转向最大变化量

    # ---- 禁压线安全层 ----
    # 只索引单实线/道路边沿线/中线（双黄线通常属于其中一种），虚线不限制。
    USE_LINE_INDEX = True
    LINE_INDEX_CELL = 8.0          # 空间网格尺寸 m
    LINE_INDEX_MAX_DIST = 12.0     # 查询范围 m
    LINE_WARN_DIST = 0.55          # 车身边缘距线小于该值开始降速
    LINE_CRITICAL_DIST = 0.15      # 车身边缘距线小于该值强制降到 3m/s

    # ---- 限速行驶专项 ----
    # 评分要点：200s 内完成；默认限速 60km/h；有标志时以标志值为准；
    # 超速扣 20*(v_max-v_limit)，压线每类 20。
    SPEED_LIMIT_DEFAULT_KMH = 60.0   # 无标志时的默认限速
    SPEED_LIMIT_MARGIN_RATIO = 0.12  # 目标速度比限速低 12%
    SPEED_LIMIT_MIN_MARGIN_KMH = 3.0  # 至少低 3km/h
    SPEED_LIMIT_HARD_MARGIN_KMH = 3.0  # 硬上限：目标最高只到 limit-3km/h
    SPEED_LIMIT_SIGN_AHEAD_M = 200.0   # 提前 200m 识别限速牌并开始降速
    SPEED_LIMIT_SIGN_BACK_M = 15.0     # 已通过 15m 内的限速牌仍参与判定
    SPEED_LIMIT_SIGN_LATERAL_M = 20.0  # 限速牌横向容差
    SPEED_LIMIT_LAT_ACCEL = 3.0        # 限速段弯道横向加速度上限
    SPEED_LIMIT_CURVE_LOOKAHEAD = 30.0  # 弯道曲率预瞄距离
    SPEED_LIMIT_MAX_LOOKAHEAD = 12.0   # 限速段最大纯追踪前瞻

    # ---- 车辆变道（移植自 li.py） ----
    # li.py 把「变道」当作 DRIVE 场景处理：前方锥桶/水马挡路时锁存
    # 1.6m 横向让行偏移；接近终点且终点在相邻车道时平滑偏移参考路径。
    LANE_CHANGE_SPEED = 13.0          # 变道巡航速度 m/s（li.py CRUISE_SPEED）
    LANE_CHANGE_LAT_ACCEL = 1.5       # 变道/绕障横向加速度上限 m/s²
    LANE_CHANGE_LOOKAHEAD_MIN = 1.2   # 变道纯追踪最小前瞻 m
    LANE_CHANGE_LOOKAHEAD_GAIN = 0.40 # 变道前瞻 = min + gain × 速度
    LANE_CHANGE_LOOKAHEAD_MAX = 8.0   # 变道纯追踪最大前瞻 m
    STATIC_OBSTACLE_RANGE = 30.0      # 静态障碍（锥桶/水马/施工物）观察距离 m
    STATIC_OBSTACLE_SIDE = 4.5        # 进入该横向范围内才视为挡路 m
    STATIC_OBSTACLE_SPEED = 6.0       # 变道/绕障区限速，留出横向移动时间 m/s

    # ---- 复杂路况超车（移植自 li.py 的 OVERTAKE 分支） ----
    LI_OVERTAKE_CRUISE_SPEED = 13.0   # 巡航速度 m/s（li.py CRUISE_SPEED）
    LI_OVERTAKE_MAX_SPEED = 15.8      # 硬速度上限 m/s（li.py MAX_SPEED）
    LI_OVERTAKE_OFFSET = 3.3          # 左侧超车横向偏移 m
    LI_OVERTAKE_TRIGGER = 30.0        # 距前车该距离内开始超车 m
    LI_OVERTAKE_RAMP = 12.0           # 横向偏移过渡长度 m
    LI_OVERTAKE_SPEED = 8.0           # 超车过程限速 m/s
    LI_OVERTAKE_TIGHT_RAMP = 2.5      # 贴车超车最短过渡 m（间距越近过渡越短）
    LI_OVERTAKE_TIGHT_SPEED = 2.5     # 贴车超车限速 m/s（慢速完成横移再加速）
    LI_OVERTAKE_MIN_TRIGGER_GAP = 7.0  # 触发超车的最小中心间距 m（低于跟车 10m）
    LI_OVERTAKE_MIN_CLEAR_OFFSET = 2.6  # 实际横移达到该值才算离开原车道 m
    LI_OVERTAKE_CLEAR_GAP = 8.0       # 横移完成前与前车保持的中心间距 m
    LI_OVERTAKE_FOLLOW_DECEL = 1.5    # 横移保护使用的规划减速度 m/s²
    LI_OVERTAKE_RETURN_BACK = 10.0    # 被超车辆至少落后该距离才允许回并 m
    LI_OVERTAKE_LEFT_REAR_CLEAR = 20.0  # 向左变道前左后方净空检查距离 m
    LI_OVERTAKE_LAT_FB_GAIN = 0.18    # 横移进度不足时的转向反馈增益
    LI_OVERTAKE_LAT_FB_MAX = 0.30     # 横移反馈转向修正上限
    LI_OVERTAKE_BODY_STOP_GAP = 0.30  # 车身矩形间距低于该值全力制动 m
    LI_OVERTAKE_BODY_SLOW_GAP = 1.00  # 车身矩形间距低于该值立即降速 m
    LI_FOLLOW_HORIZON = 50.0          # 前车搜索距离 m
    LI_FOLLOW_LATERAL = 2.2           # 同车道横向容差 m
    LI_FOLLOW_GAP = 10.0              # 跟车目标中心间距 m
                                      # 6m 时一旦左道暂时被占，跟到位就再也
                                      # 没有空间横移出去；留 10m 才能随时超车。
    LI_FOLLOW_MIN_GAP = 6.0           # 跟车硬下限 m
    LI_SAFETY_GAP = 5.2               # 防撞硬间距 m
    LI_DECEL = 3.0                    # 制动规划减速度 m/s²
    LI_TARGET_DECEL_RATE = 8.0        # 目标速度下降速率上限 m/s²（跟随 sqrt 曲线）

    # ---- 环岛驶入、驶出专项 ----
    # 评分要点：200s 内到达终点；压线每类 20；默认限速 60km/h；|a|≤5 加 10。
    ROUNDABOUT_SPEED = 8.0            # 环岛目标速度上限 m/s（28.8km/h）
    ROUNDABOUT_LAT_ACCEL = 1.5        # 环岛弯道横向加速度上限 m/s²
    ROUNDABOUT_CURVE_LOOKAHEAD = 40.0  # 曲率预瞄距离 m
    ROUNDABOUT_HARD_SPEED_MPS = 9.0   # 环岛硬速度上限（32.4km/h）
    ROUNDABOUT_LINE_WARN_DIST = 0.70  # 车身边缘余量低于该值开始降速
    ROUNDABOUT_LINE_CRITICAL_DIST = 0.20  # 低于该值强制降到 3m/s
    ROUNDABOUT_LINE_BIAS_GAIN = 0.25  # 靠近线时的转向回中增益

    # ---- 辅路驶入、驶出专项 ----
    # 评分要点：200s 内到达终点；压线每类 20；
    # 到达主路终点不视为完成；默认限速 60km/h；|a|≤5 加 10。
    AUXILIARY_SPEED = 10.0            # 辅路目标速度上限 m/s（36km/h）
    AUXILIARY_HARD_SPEED_MPS = 11.0   # 辅路硬速度上限（39.6km/h）
    AUXILIARY_LAT_ACCEL = 2.0         # 辅路弯道横向加速度上限 m/s²
    AUXILIARY_CURVE_LOOKAHEAD = 30.0  # 曲率预瞄距离 m
    AUXILIARY_LINE_WARN_DIST = 0.65   # 车身边缘余量低于该值降速
    AUXILIARY_LINE_CRITICAL_DIST = 0.20  # 低于该值强制降到 3m/s
    AUXILIARY_LINE_BIAS_GAIN = 0.20   # 靠近禁压线时的转向回中增益

    # ---- 车辆汇入专项 ----
    # 评分要点：200s 内到达终点；压线扣 20；默认限速 60km/h，
    # 超速扣 10；|a|≤5 加 10；终点与起点不在同一条道路上。
    MERGE_SPEED = 12.0                # 汇入目标速度 m/s（43.2km/h）
    MERGE_HARD_SPEED_MPS = 15.0       # 汇入硬速度上限（54km/h，留 6km/h 余量）
    MERGE_LAT_ACCEL = 2.0             # 汇入弯道横向加速度上限 m/s²
    MERGE_CURVE_LOOKAHEAD = 35.0      # 曲率预瞄距离 m
    MERGE_LINE_WARN_DIST = 0.70       # 车身边缘余量低于该值降速
    MERGE_LINE_CRITICAL_DIST = 0.20   # 低于该值强制降到 3m/s
    MERGE_LINE_BIAS_GAIN = 0.22       # 靠近禁压线时的转向回中增益
    MERGE_DETECT_RANGE = 60.0         # 前车/主路车辆检测纵向范围 m
    MERGE_FOLLOW_LATERAL = 2.8        # 投影到推荐轨迹的横向同车道容差 m
    MERGE_FOLLOW_GAP = 12.0           # 汇入/主路跟车目标中心间距 m
    MERGE_MIN_GAP = 6.0               # 极限跟车间距 m（低于该值目标速度归零）
    MERGE_FOLLOW_GAIN = 0.8           # 间距误差 → 速度修正增益
    MERGE_END_WARN_DIST = 3.0         # 终点自检：最小终点距离超过该值告警 m

    # ---- 车辆切出专项 ----
    # 评分要点：200s 内到达终点；压线扣 20；默认限速 60km/h；
    # |a|≤5 加 10；终点与起点不在同一条道路上，必须沿推荐轨迹切出。
    CUTOUT_SPEED = 12.0                # 切出目标速度上限 m/s（43.2km/h）
    CUTOUT_HARD_SPEED_MPS = 15.0       # 切出硬速度上限（54km/h，留 6km/h 余量）
    CUTOUT_LAT_ACCEL = 2.8             # 切出弯道横向加速度上限 m/s²（比普通弯道保守）
    CUTOUT_CURVE_LOOKAHEAD = 35.0      # 曲率预瞄距离 m
    CUTOUT_LINE_WARN_DIST = 0.70       # 车身边缘余量低于该值降速
    CUTOUT_LINE_CRITICAL_DIST = 0.20   # 低于该值强制降到 3m/s
    CUTOUT_LINE_BIAS_GAIN = 0.22       # 靠近禁压线时的转向回中增益
    CUTOUT_LAT_SLOW = 0.6              # 相对推荐轨迹横向偏差超过该值主动降速 m
    CUTOUT_SLOW_SPEED = 6.0            # 横向偏差偏大时的目标速度 m/s
    CUTOUT_BLINK_DIST = 15.0           # 前方该距离内路径有偏转则打转向灯 m
    CUTOUT_END_WARN_DIST = 3.0         # 终点自检：最小终点距离超过该值告警 m

    # ---- 上下坡驻车专项 ----
    # 200s；压线每类 20；位置误差 20*max(e-0.2,0)；
    # 速度/加速度为 0 保持 5s；|a|≤5 加 10。
    HILL_PARK_SPEED = 8.0             # 接近驻车点速度上限 m/s（28.8km/h）
    HILL_PARK_DECEL = 2.0             # 停车曲线减速度 m/s²
    HILL_PARK_FINAL_DIST = 8.0        # 距驻车点该距离内改用直接制动
    HILL_PARK_BRAKE_CAP = 0.55        # 最终制动上限（约 4.1~4.7m/s²，
                                      # 仍低于规则 5m/s²；0.50 在低速
                                      # 末段略欠，容易停不到目标点）
    HILL_PARK_STOP_REACH = 0.10       # 判定到达驻车点的距离阈值 m
                                      # 原来 0.20m：误差刚好卡在规则
                                      # 0.2m 边界，实测停车位置偏后。
    HILL_PARK_HOLD_SPEED = 0.15       # 判定停稳的速度阈值 m/s
                                      # 只在这里判断「停稳」；一旦锁存
                                      # 5s 保持，就按位置漂移判断，不再
                                      # 被坡道速度噪声反复打断。
    HILL_PARK_HOLD_DRIFT = 0.20       # 保持期间允许的位置漂移 m
    HILL_PARK_HOLD_TIME = 5.0         # 要求保持时间 s
    HILL_PARK_FRONT_BUMPER_GAP = 0.40  # 与前方小车的保险杠最小间距 m
                                      # 用保险杠间距而不是中心间距，
                                      # 前车更长时也能停得更靠近目标。
    HILL_PARK_CREEP_THROTTLE = 0.40   # 末段坡道蠕行油门上限
                                      # 坡道上 0.30 可能起不来，导致停在
                                      # 目标点前；0.40 配合 |a| 保护。
    HILL_PARK_FRONT_LATERAL = 2.4     # 判定「前方小车」的横向容差 m
    HILL_PARK_LANE_RAMP = 20.0        # 起步变道横向过渡距离 m
    HILL_PARK_LANE_INSET = 0.0        # 变道目标横向内收 m
                                      # 驻车点是单个目标点，必须对准
                                      # 车道中心；内收会留下横向误差，
                                      # 导致停不到目标位置。
    HILL_PARK_LINE_WARN_DIST = 0.65   # 车身边缘余量低于该值降速
    HILL_PARK_LINE_CRITICAL_DIST = 0.20  # 低于该值强制降到 3m/s
    HILL_PARK_LINE_BIAS_GAIN = 0.20   # 靠近禁压线时的转向回中增益

    # ---- 丁字路口通行专项 ----
    # 200s；压线每类 20；碰撞 5×v；无信号灯，需对其他交通参与者让行；
    # 默认 60km/h；|a|≤5 加 10（总分 200）。
    T_JUNCTION_SPEED = 10.0           # 丁字路口目标速度上限 m/s（36km/h）
    T_JUNCTION_LAT_ACCEL = 2.0        # 转弯横向加速度上限 m/s²
    T_JUNCTION_CURVE_LOOKAHEAD = 30.0  # 曲率预瞄距离 m
    T_JUNCTION_YIELD_DIST = 15.0      # 距路口中心该距离前为让行点
    T_JUNCTION_CONFLICT_RADIUS = 30.0  # 冲突车辆距路口中心该半径内需让行
    T_JUNCTION_DECEL = 2.5            # 让行减速目标变化率 m/s²
    T_JUNCTION_YIELD_BRAKE = 0.55     # 让行点保持制动（约 4.4m/s²@B_MAX=8）
    T_JUNCTION_JUNCTION_CLUSTER = 5.0  # 路口端点聚类距离 m
    T_JUNCTION_LINE_WARN_DIST = 0.65  # 车身边缘余量低于该值降速
    T_JUNCTION_LINE_CRITICAL_DIST = 0.20  # 低于该值强制降到 3m/s
    T_JUNCTION_LINE_BIAS_GAIN = 0.20  # 靠近禁压线时的转向回中增益

    # ---- 十字路口通行专项 ----
    # 200s；压线每类 20；碰撞 5×v；闯红灯 5×v；红灯停车位置 0-3m；
    # 默认 60km/h；|a|≤5 加 10（总分 200）。
    CROSSROADS_SPEED = 10.0           # 目标速度上限 m/s（36km/h）
    CROSSROADS_LAT_ACCEL = 2.0        # 转弯横向加速度上限 m/s²
    CROSSROADS_CURVE_LOOKAHEAD = 30.0  # 曲率预瞄距离 m
    CROSSROADS_SIGNAL_AHEAD = 80.0    # 信号灯/停止线预瞄距离 m
    CROSSROADS_STOP_GAP = 1.5         # 车头距停止线目标距离 m
    CROSSROADS_SIGNAL_DECEL = 2.5     # 红灯停车目标变化率 m/s²
    CROSSROADS_RED_APPROACH_SPEED = 3.0  # 红灯最后接近速度 m/s
    CROSSROADS_RED_APPROACH_DIST = 40.0  # 距停止线该距离内限速接近
    # 十字路口红灯专用：不再在 40m 内一直压到 3m/s，否则目标速度最后
    # 会在 1.8m 内从 3 骤降到 0，制动跟不上，车头会冲过停止线。
    # 这里用接近限速 6m/s + 15m，让 v=sqrt(2as) 曲线平滑收到 0。
    CROSSROADS_STOP_APPROACH_SPEED = 6.0   # 十字路口红灯接近限速 m/s
    CROSSROADS_STOP_APPROACH_DIST = 15.0   # 该距离内按接近限速 m
    CROSSROADS_YIELD_BRAKE = 0.55     # 让行/红灯保持制动
    CROSSROADS_STOP_BRAKE_DECEL = 4.0  # 红灯停车按该减速度提前制动 m/s²
                                      # （取接近实际制动能力，避免停得太早
                                      #   或太晚；满刹约 0.55 行程 ≈ 4m/s²）
    CROSSROADS_YIELD_DIST = 8.0       # 路口让行点距中心 m
    CROSSROADS_YELLOW_STOP_DIST = 8.0  # 黄灯时距停止线该距离外可安全停车
    CROSSROADS_LINE_WARN_DIST = 0.65  # 车身边缘余量低于该值降速
    CROSSROADS_LINE_CRITICAL_DIST = 0.20  # 低于该值强制降到 3m/s
    CROSSROADS_LINE_BIAS_GAIN = 0.20  # 靠近禁压线时的转向回中增益
    # ---- 十字路口起步变道 ----
    # 用户要求：进入十字路口元素后立即换到相邻同向车道，避开本车道
    # 前车/排队车辆，再保持匀速通过路口。规则写明「两条道均可」到达
    # 检查点，所以换道后不需要再并回原车道。
    # 只允许跨越虚线换道；目标点向原车道一侧内收，留足双黄线余量。
    CROSSROADS_START_LANE_CHANGE = True
    CROSSROADS_START_LANE_SIDE = "auto"   # auto / left / right
    CROSSROADS_START_LANE_WIDTH_MIN = 2.5  # 目标车道最小宽度 m
    CROSSROADS_START_LANE_RAMP = 22.0      # 横向过渡距离 m（越大越平缓）
    CROSSROADS_START_LANE_INSET = 0.30     # 目标点向原车道一侧内收 m
    CROSSROADS_START_LANE_MIN_SHIFT = 1.5  # 有效横向偏移下限 m
    CROSSROADS_START_LANE_MAX_SHIFT = 8.0  # 有效横向偏移上限 m
    CROSSROADS_START_LANE_CLEAR_AHEAD = 12.0  # 目标车道前方净空检查 m
    CROSSROADS_START_LANE_CLEAR_REAR = 6.0    # 目标车道后方净空检查 m

    # ---- 无保护左转专项 ----
    # 200s；压线 20；碰撞 5×v；闯灯 5×v；红灯检测区车头距停止线 10m，
    # 须停在停止线前 0-3m；|a|≤5 加 10（总分 200）。
    # 速度、停车、转向阈值复用十字路口参数，仅左转专属参数单列。
    UNPROTECTED_LEFT_RED_DETECT_DIST = 10.0  # 红灯检测区：车头距停止线 m
    UNPROTECTED_LEFT_CONFLICT_RADIUS = 25.0  # 路口冲突车辆检测半径 m
    UNPROTECTED_LEFT_PEDESTRIAN_RADIUS = 25.0  # 行人距路口最大检测半径 m
    UNPROTECTED_LEFT_YIELD_TIME = 3.0          # 未进路口：让行 3s 内到达路口的车
    UNPROTECTED_LEFT_PED_NEAR = 8.0            # 未进路口：车前该距离内行人让行
    UNPROTECTED_LEFT_COMMIT_DIST = 12.0        # 已进路口：车辆距自车该距离内停车
    UNPROTECTED_LEFT_COMMIT_PED = 6.0          # 已进路口：行人距自车该距离内停车
    UNPROTECTED_LEFT_JUNCTION_CLEAR = 15.0     # 路口内解除压线偏置的半径 m
    # 左转专用控制器（从 single_car_controller3.py 移植）：
    # 按左转箭头/圆盘灯判断许可、多帧校验灯色、推荐轨迹不含左转时
    # 自生成备用左转路径，并对油门/刹车命令做幅值和变化率限制。
    LEFT_TURN_GAP_HORIZON = 5.0    # 左转前检查对向/横向车流的预测时长 s
    LEFT_TURN_SAFE_GAP = 5.5       # 与预测轨迹上其他车辆的最近中心距离 m
    LEFT_TURN_PLAN_SPEED = 6.0     # 预判左转通过速度 m/s
    LEFT_TURN_LIGHT_RANGE = 60.0   # 左转灯探测距离 m
    LEFT_TURN_YELLOW_STOP_DIST = 2.5  # 黄灯时距停止线超过该距离就停 m
    LEFT_TURN_FOLLOW_DIST = 15.0   # 同向前车在该距离内时按跟车限速 m
    LEFT_TURN_FALLBACK_SPEED = 5.0  # 使用自生成左转路径时的过弯限速 m/s
    LEFT_TURN_MAX_WAIT = 3.0       # 左转绿灯下被车流挡住最多等多久，之后强制完成 s
    LEFT_TURN_LIGHT_CONFIRM_FRAMES = 3  # 红绿灯状态需连续一致多少帧才采纳（防跳变）
    LEFT_TURN_APPROACH_SPEED = 6.0  # 距停止线 35m 内的限速，保证红灯能停在 0-3m m/s
    LEFT_TURN_CMD_SLEW = 0.10      # 每帧油门/刹车命令最大变化，抑制急加速/急刹
    LEFT_TURN_BRAKE_MAX = 0.70     # 正常减速时刹车命令上限（低速停车除外）
    LEFT_TURN_THROTTLE_MAX = 0.60  # 正常加速时油门命令上限
    LEFT_TURN_INTERSECTION_SPEED = 8.0  # 过路口/左转目标限速 m/s
    LEFT_TURN_APPROACH_DECEL = 2.5  # 停止线前停车曲线减速度 m/s²
    LEFT_TURN_WHEELBASE = 2.7      # 车辆轴距 m（纯追踪曲率 → 前轮转角）
    LEFT_TURN_COLLISION_HORIZON = 3.0  # 碰撞预判时间窗 s
    LEFT_TURN_SAFETY_MARGIN = 1.0  # 车身包围圆外额外安全余量 m
    LEFT_TURN_EMERGENCY_TTC = 0.8  # 预计碰撞时间 < 该值 → 全力制动 s

    # ---- 有行人右转专项 ----
    # 规则：200s；压线 20；触碰行人直接 0 分；闯灯 5×v；
    # 红灯检测区车头距停止线 10m，须停在停止线前 0-3m；|a|≤5 加 10。
    PED_RIGHT_RED_DETECT_DIST = 10.0     # 红灯检测区：车头距停止线 m
    PED_RIGHT_PED_RADIUS = 35.0          # 行人检测半径 m
    PED_RIGHT_PED_AHEAD = 25.0           # 轨迹前方该弧长内行人进入让行判断
    PED_RIGHT_PED_CORRIDOR = 2.5         # 运动行人距轨迹中心线横向走廊 m
    PED_RIGHT_PED_STATIC_CORRIDOR = 2.0  # 静止行人走廊：更窄，避免路边行人卡死
    PED_RIGHT_PREDICT_HORIZON = 2.5      # 行人运动预测时间 s
    PED_RIGHT_PREDICT_STEP = 0.5         # 行人运动预测步长 s
    PED_RIGHT_PED_DECEL = 2.0            # 行人让行停车曲线减速度 m/s²
    PED_RIGHT_STOP_GAP = 2.0             # 停车后车头距行人目标 m
    PED_RIGHT_STOP_TOLERANCE = 0.3       # 到达让行点的距离容差 m
    PED_RIGHT_CLEAR_TIME = 1.0           # 行人离开路径后确认净空时间 s
    PED_RIGHT_EMERGENCY_GAP = 1.0        # 行人距车身矩形小于该间隙即紧急制动
    PED_RIGHT_CROSSWALK_RADIUS = 12.0    # 路口/斑马线区域半径 m
    PED_RIGHT_CROSSWALK_SPEED = 5.0      # 斑马线区域限速 m/s
    PED_RIGHT_CROSSWALK_CAUTION_SPEED = 3.0  # 路口附近有行人时的限速 m/s
    PED_RIGHT_JUNCTION_CLEAR = 15.0      # 路口内解除压线偏置的半径 m
    PED_RIGHT_END_STOP_DIST = 12.0       # 距终点该距离内切换闭环停车
    PED_RIGHT_END_GAP = 0.6              # 终点停车：车中心距终点 m
    PED_RIGHT_END_DECEL = 2.5            # 终点停车减速度 m/s²
    PED_RIGHT_END_BRAKE = 0.55           # 终点锁存制动
    PED_RIGHT_EMERGENCY_BRAKE = 0.8      # 紧急避让制动

    # ---- 垂直车道泊车专项 ----
    # 200s；压线每次 20；碰撞 5×v；驶入垂直车位后速度/加速度为 0
    # 并保持 5s；默认 60km/h；|a|≤5 加 10；总分 200。
    VERTICAL_PARK_STOP_GAP = 0.25         # 车中心距停车检查点目标 m
    VERTICAL_PARK_DECEL = 2.5             # 接近/停车目标降速 m/s²
    VERTICAL_PARK_BRAKE = 0.45            # 制动上限（约 3.6m/s²，保证 |a|≤5）
    VERTICAL_PARK_HOLD_BRAKE = 0.45       # 保持制动（约 3.6m/s²，留足 <5 余量）
    VERTICAL_PARK_HOLD_TIME = 5.0         # 停稳保持时间 s
    VERTICAL_PARK_HOLD_SPEED = 0.10       # 视为停稳的速度 m/s
    VERTICAL_PARK_LINE_WARN_DIST = 0.65   # 车道内压线降速余量
    VERTICAL_PARK_LINE_CRITICAL_DIST = 0.20
    VERTICAL_PARK_LATERAL_TOL = 0.22      # 车位尺寸缺失时的横向容限 m
    VERTICAL_PARK_HEADING_TOL = 6.0       # 停车航向偏差容限 deg（垂直停正）
    VERTICAL_PARK_SLOT_MARGIN = 0.10      # 车身四角距车位白线的最小余量 m
                                          # 0.03 太贴线，跟踪误差/白线线宽
                                          # 会直接判成压线；留 10cm 更稳。
    VERTICAL_PARK_ENTRY_OVERHANG = 0.05   # 允许车头在入口线外的量 m
    VERTICAL_PARK_SLOT_OCCUPIED_DIST = 1.5  # 判定车位被占的距离 m
    VERTICAL_PARK_REVERSE_SPEED = 0.40    # 倒车匀速目标 m/s（1.44km/h）
                                          # 0.45 时速度环在强响应仿真里
                                          # 容易 0↔0.7 来回摆，降到 0.40
    VERTICAL_PARK_REVERSE_MAX_KMH = 10.0  # 规则要求倒车速度 < 10km/h
    VERTICAL_PARK_REVERSE_CLEAR_STOP = 0.15  # 倒车车身余量刹停（防碰撞）
    VERTICAL_PARK_COLLISION_WARN = 0.15      # 自检：车身边缘余量告警阈值 m
    VERTICAL_PARK_REVERSE_CLEAR_SLOW = 1.80  # 倒车车身余量降速
    VERTICAL_PARK_REVERSE_CLEAR_SPEED = 0.25  # 余量不足时倒车限速
    VERTICAL_PARK_REVERSE_CREEP_DIST = 1.50  # 最后该距离内蠕行
    VERTICAL_PARK_REVERSE_CREEP_SPEED = 0.08  # 蠕行速度 m/s
    VERTICAL_PARK_REVERSE_BRAKE_MAX = 0.20   # 倒车柔和制动上限
    VERTICAL_PARK_REVERSE_TARGET_UP = 1.50   # 倒车目标速度上升率 m/s²
    VERTICAL_PARK_REVERSE_TARGET_DOWN = 1.00  # 倒车目标速度下降率 m/s²
    VERTICAL_PARK_START_THROTTLE = 0.30     # 泊车起步油门下限（提高初始加速度）
    VERTICAL_PARK_REVERSE_THROTTLE_MAX = 0.30  # 倒车油门上限
    VERTICAL_PARK_ACCEL = 3.0               # 泊车目标加速度 m/s²（<5，留余量）
    VERTICAL_PARK_STEER_GAIN = 2.0           # 倒车循迹转向增益（与巡航一致）
    VERTICAL_PARK_STEER_LOOKAHEAD = 2.0      # 倒车纯追踪前瞻距离 m
    VERTICAL_PARK_CROSS_GAIN = 0.80          # 倒车横向误差反馈增益（每米）
    VERTICAL_PARK_ADJUST_MAX = 10            # 最多揉库调整次数（窄车位需多次）
    VERTICAL_PARK_ADJUST_TIME = 2.0          # 单次前进调整时间 s
    VERTICAL_PARK_ADJUST_DIST = 0.8          # 单次前进调整距离 m
    VERTICAL_PARK_ADJUST_SPEED = 0.20        # 调整前进速度 m/s
    VERTICAL_PARK_APPROACH_SPEED = 2.0       # 车道内接近倒车起始点速度 m/s
    VERTICAL_PARK_APPROACH_MIN_SPEED = 0.5   # 接近最后阶段最低蠕行速度 m/s
    VERTICAL_PARK_ARC_RADIUS_MIN = 2.8       # 倒车圆弧最小半径 m
    VERTICAL_PARK_ARC_RADIUS_MAX = 5.0       # 倒车圆弧最大半径 m
    VERTICAL_PARK_ALIGN_DIST = 3.0           # 距车位中心该距离内启用轴线对准
    VERTICAL_PARK_ALIGN_HEADING_GAIN = 4.0   # 末端对准航向增益
    VERTICAL_PARK_ALIGN_CROSS_GAIN = 1.2     # 末端对准横向误差增益
    VERTICAL_PARK_HOLD_GAP = 0.65            # 判定“已驶入车位”的到中心距离 m
    VERTICAL_PARK_LANE_OFFSET = 0.20         # 泊车路径向车位一侧偏移，避开双实线
    VERTICAL_PARK_LEFT_LINE_WARN = 0.15      # 车角距双实线告警余量 m
    VERTICAL_PARK_LEFT_LINE_SLOW = 0.10      # 距双实线过近时倒车限速
    VERTICAL_PARK_STAGE_REAR_MARGIN = 0.60   # 准备点车尾越过车位后沿的余量 m
                                             # （先驶过车位再倒车）
    VERTICAL_PARK_FRONT_LINE_WARN = 0.35     # 倒车时车头距双黄线降速/回正 m
    VERTICAL_PARK_FRONT_LINE_STOP = 0.03     # 倒车时车头距双黄线刹停 m
                                              # 移动中主要靠回正+降速，
                                              # 只有非常贴近时才刹停。
    # 从 single_car_controller0.py 移植的垂直泊车路径规划/后轴跟踪参数
    VERTICAL_PARK_MAX_CURV = 0.36            # 规划路径最大曲率 1/m
    VERTICAL_PARK_MIN_CLEAR = 0.18           # 规划路径与邻车最小间隙 m
    VERTICAL_PARK_LINE_CLEAR = 0.30          # 路径/车身距黄实线最小安全间隙 m
    VERTICAL_PARK_WHEELBASE = 2.70           # 轴距，纯追踪曲率→前轮转角
    VERTICAL_PARK_REAR_AXLE_OFFSET = 1.40    # 车辆中心到后轴距离 m
    VERTICAL_PARK_MAX_PATH_DIST = 20.0       # 倒车路径最大长度 m
    VERTICAL_PARK_ARC_R_MAX = 4.20           # 圆弧规划半径上限 m
    VERTICAL_PARK_STOP_CLEAR = 0.03          # 倒车实际间隙低于该值立即刹停 m

    # ---- 平行车道泊车专项 ----
    # 200s；压线每次 20；碰撞 5×v；驶入平行车位后速度/加速度为 0
    # 并保持 5s；默认 60km/h；|a|≤5 加 10；总分 200。
    # 赛题示意：直车道旁三连平行车位，左右车位停有绿车、中间为空位。
    # 自车沿车道驶过空位，停在空位前方，再用“起始直段 + 两段等半径
    # 圆弧 + 入库直段”的 S 弯倒车进入车位，车头与车道方向一致。
    PARALLEL_PARK_APPROACH_SPEED = 2.5       # 沿车道接近倒车起点速度 m/s
    PARALLEL_PARK_APPROACH_MIN_SPEED = 0.55  # 接近最后阶段最低速度 m/s
    PARALLEL_PARK_START_THROTTLE = 0.28      # 起步油门下限
    PARALLEL_PARK_DECEL = 2.2                # 接近阶段目标减速度 m/s²
    PARALLEL_PARK_ACCEL = 2.2                # 接近阶段目标加速度 m/s²
    PARALLEL_PARK_BRAKE = 0.45               # 制动上限（约 3.6m/s²）
    PARALLEL_PARK_REVERSE_SPEED = 0.42       # 倒车最高速度 m/s
    PARALLEL_PARK_REVERSE_MAX_KMH = 10.0     # 规则要求倒车速度 < 10km/h
    PARALLEL_PARK_REVERSE_ENTRY_SPEED = 0.22  # 进入车位段速度 m/s
    PARALLEL_PARK_REVERSE_CREEP_SPEED = 0.10  # 最后蠕行速度 m/s
    PARALLEL_PARK_ENTRY_DIST = 2.4           # 距车位目标该距离内降速 m
    PARALLEL_PARK_CREEP_DIST = 0.9           # 距车位目标该距离内蠕行 m
    PARALLEL_PARK_REVERSE_BRAKE_MAX = 0.22   # 倒车柔和制动上限
    PARALLEL_PARK_REVERSE_THROTTLE_MAX = 0.22  # 倒车油门上限
    PARALLEL_PARK_REVERSE_TARGET_UP = 0.55   # 倒车目标速度上升率 m/s²
    PARALLEL_PARK_REVERSE_TARGET_DOWN = 0.80  # 倒车目标速度下降率 m/s²
    PARALLEL_PARK_ARC_RADIUS_MIN = 2.80      # 倒车圆弧半径下限 m
    PARALLEL_PARK_ARC_RADIUS_MAX = 5.80      # 倒车圆弧半径上限 m
    PARALLEL_PARK_ARC_RADIUS_PREF = 4.60     # 优选圆弧半径（跟踪最稳）m
    PARALLEL_PARK_ARC_MAX_ANGLE = 62.0       # 单段圆弧最大转角 deg
    PARALLEL_PARK_FINAL_STRAIGHT = 0.90      # 入库前最后一段直线 m
    PARALLEL_PARK_MIN_SPAN = 4.80            # 倒车起点距车位目标最小纵向距离 m
    PARALLEL_PARK_MAX_SPAN = 10.50           # 倒车起点距车位目标最大纵向距离 m
    PARALLEL_PARK_LANE_BIAS = 0.25           # 终点向车道侧偏移（抵消纯追踪切内）m
    PARALLEL_PARK_STEER_GAIN = 1.80          # 倒车纯追踪转向增益
    PARALLEL_PARK_STEER_LOOKAHEAD = 1.60     # 倒车纯追踪前瞻距离 m
    PARALLEL_PARK_MIN_STEER_LOOKAHEAD = 1.00  # 末端最小前瞻 m
    PARALLEL_PARK_CROSS_GAIN = 0.45          # 倒车横向误差反馈增益（每米）
    PARALLEL_PARK_ALIGN_DIST = 1.20          # 距目标该距离内启用轴向对准 m
    PARALLEL_PARK_ALIGN_HEADING_GAIN = 2.60  # 末端对准航向增益
    PARALLEL_PARK_ALIGN_CROSS_GAIN = 0.80    # 末端对准横向误差增益
    PARALLEL_PARK_STOP_GAP = 0.12            # 距目标该距离内刹停 m
    PARALLEL_PARK_HOLD_GAP = 0.30            # 判定“已驶入车位”的到目标距离 m
    PARALLEL_PARK_HOLD_SPEED = 0.10          # 视为停稳的速度 m/s
    PARALLEL_PARK_HOLD_TIME = 5.0            # 停稳保持时间 s
    PARALLEL_PARK_HOLD_BRAKE = 0.50          # 保持制动
    PARALLEL_PARK_HEADING_TOL = 6.0          # 停车航向偏差容限 deg（与车道平行）
    PARALLEL_PARK_LATERAL_TOL = 0.30         # 车位内横向偏差容限 m
    PARALLEL_PARK_ALONG_TOL = 0.70           # 车位内纵向偏差容限 m
    PARALLEL_PARK_SLOT_MARGIN = 0.03         # 车身必须完全在车位框线内的余量 m
    PARALLEL_PARK_SLOT_OCCUPIED_DIST = 1.8   # 判定车位被占的距离 m
    PARALLEL_PARK_CLEAR_STOP = 0.03          # 倒车走廊余量低于该值刹停 m
    PARALLEL_PARK_CLEAR_SLOW = 0.35          # 倒车走廊余量低于该值降速 m
    PARALLEL_PARK_CLEAR_SPEED = 0.12         # 余量不足时的倒车限速 m/s
    PARALLEL_PARK_PLAN_CLEAR_MIN = 0.12      # 规划路径与邻车的最小安全余量 m
    PARALLEL_PARK_COLLISION_WARN = 0.15      # 自检：车身边缘余量告警阈值 m
    PARALLEL_PARK_STUCK_TIME = 3.00          # 卡滞多久后揉库 s
    PARALLEL_PARK_ADJUST_MAX = 6             # 最多揉库调整次数
    PARALLEL_PARK_ADJUST_TIME = 1.80         # 单次前进调整最长时间 s
    PARALLEL_PARK_ADJUST_DIST = 1.20         # 单次前进调整距离 m
    PARALLEL_PARK_ADJUST_SPEED = 0.25        # 调整前进速度 m/s
    PARALLEL_PARK_ADJUST_COOLDOWN = 1.00     # 两次揉库之间的最短间隔 s

    # ---- 斜坡泊车专项（规则 2.24） ----
    # 200s；压线每次 20；碰撞 5×v；驶入与斜坡车道平行的车位后速度/
    # 加速度为 0 并保持 5s；默认 60km/h；|a|≤5 加 10；总分 200。
    # 斜坡（约 15°）上重力会让车速持续漂移：倒车速度环要更硬，油门上
    # 限提高；停稳后必须用大刹车 + P 档保持，防止溜车导致 5s 保持失败。
    SLOPE_PARK_START_THROTTLE = 0.36         # 斜坡起步油门下限
    SLOPE_PARK_REVERSE_SPEED = 0.34          # 斜坡倒车目标速度 m/s
    SLOPE_PARK_REVERSE_THROTTLE_MAX = 0.45   # 斜坡倒车油门上限
    SLOPE_PARK_REVERSE_BRAKE_MAX = 0.90      # 斜坡倒车刹车上限
    SLOPE_PARK_REVERSE_TARGET_UP = 0.60      # 倒车目标速度上升率 m/s²
    SLOPE_PARK_REVERSE_TARGET_DOWN = 1.00    # 倒车目标速度下降率 m/s²
    SLOPE_PARK_APPROACH_SPEED = 1.8          # 沿坡道接近速度 m/s
    SLOPE_PARK_HOLD_BRAKE = 0.90             # 斜坡保持制动（防溜车）
    SLOPE_PARK_HOLD_TIME = 5.0               # 停稳保持时间 s
    SLOPE_PARK_HOLD_SPEED = 0.08             # 视为停稳的速度 m/s

    # ---- 通用泊车 / 异形（斜列）车位（移植自 single_car_controller1.py） ----
    # 规则 2.23：车位长轴与入口方向成明显夹角，车头需对齐车位长轴，
    # 倒车入位；压线 20，触碰对手车按 5×v，200s 内完成，|a|≤5 加 10。
    LINE_MARGIN = 0.20             # 车身与车道线之间至少保留的余量 m
    PARK_APPROACH_SPEED = 4.0      # 接近车位时的车速 m/s
    PARK_MIN_APPROACH = 2.0        # 接近段最低车速 m/s
    PARK_REVERSE_SPEED = 1.0       # 倒车入库车速 m/s
    PARK_LOOKAHEAD = 2.0           # 入库路径纯追踪前瞻距离 m
    PARK_STEER_GAIN = 1.5          # 倒车转向增益
    PARK_STAGING_EXTRA = 1.5       # 倒车准备点越过车位中心的附加纵向距离 m
    PARK_REVERSE_STRAIGHT_EXTRA = 0.8  # 倒车前多直行一段，保证顺利倒入车位 m
    PARK_TURN_IN_MIN = 3.0         # 前进入库转弯点距车位中心投影的最小纵向提前量 m
    PARK_MIRROR_OFFSET = 0.60      # 侧后视镜到车辆中心的纵向距离 m（对位参考）
    PARK_TURN_SPEED = 2.5          # 转向入位阶段最高车速 m/s（缓慢打方向）
    PARK_ENTRY_STRAIGHT = 1.0      # 回正后直线驶入车位的末段长度 m
    PARK_ENTRY_SIDE_CLEAR = 0.10   # 入位时车身与左右邻车的紧急余量 m
    PARK_ENTRY_SIDE_SLOW = 0.40    # 与左右邻车余量小于该值时降速 m
    PARK_ENTRY_SLOW_SPEED = 0.8    # 余量不足时的入位限速 m/s
    PARK_REACH_DIST = 0.35         # 距目标车位中心该距离内视为到位 m
    PARK_ALIGN_TOL = 0.20          # 航向到位容差 rad（约 11°）
    PARK_HOLD_TIME = 5.0           # 到位后保持时间 s（规则要求 5s）
    PARK_APPROACH_TIMEOUT = 45.0   # 接近阶段超时 s
    PARK_TURN_TIMEOUT = 30.0       # 前进入库阶段超时 s
    PARK_REVERSE_TIMEOUT = 45.0    # 倒车阶段超时 s
    PARK_MAX_PATH_DIST = 30.0      # 入库路径最大里程 m（防跑飞）
    PARK_SLOT_MAX_DIST = 80.0      # 只考虑该距离内的停车位 m
    PARK_REAR_GUARD_DIST = 0.4     # 倒车时距后方障碍物的最小间隙 m
    # ---- 泊车：不压黄实线 + 入位后姿态调整 ----
    PARK_LINE_GUARD_SPAN = 0.45    # 车身距实线余量不足该值时开始向安全侧修正 m
    PARK_SLOT_EDGE_MARGIN = 0.15   # 车位内调整时车身距车位端线的余量 m
    PARK_ADJUST_SPEED = 0.5        # 姿态调整车速 m/s
    PARK_ADJUST_POS_TOL = 0.15     # 调整到位的位置误差 m
    PARK_ADJUST_YAW_TOL = 0.05     # 调整到位的航向误差 rad（约 3°）
    PARK_ADJUST_BRAKE_DIST = 0.25  # 距目标位置该距离内开始刹停 m
    PARK_ADJUST_MAX_TRAVEL = 1.0   # 单次前进/倒车调整的最大行程 m
    PARK_ADJUST_AIM = 1.2          # 调整时的瞄准点：目标位姿沿车头方向外推 m
    PARK_ADJUST_MAX_TIME = 12.0    # 姿态调整总超时 s
    PARK_ADJUST_MAX_SHUTTLES = 3   # 姿态调整最多换向次数
    PARK_NEIGHBOR_MAX_DIST = 12.0  # 参考邻位车辆的最大距离 m
    PARK_NEIGHBOR_DEPTH_LIMIT = 0.6  # 邻位车平均停放深度的采纳上限 m
    PARK_NEIGHBOR_SIDE_CLEAR = 0.20  # 停在两车中间时与左右邻车的横向余量 m
    # ---- 垂直车道泊车（规则 2.21）专用参数 ----
    # 规则：行驶到停止线后驶入可用车位，速度、加速度均为 0 并保持 5s；
    # 车位与车道垂直；压线扣 20，触碰对手车按 5×v 扣分，200s 内完成。
    PARK_VERTICAL_APPROACH_DECEL = 1.2  # 接近停止线的规划减速度 m/s²
    PARK_VERTICAL_STAGE_STOP_DIST = 0.20  # 距准备点该距离内必须停稳 m
    PARK_VERTICAL_APPROACH_TIMEOUT = 8.0  # 到不了准备点也要停稳开始倒车 s
    PARK_VERTICAL_CREEP_TOL = 0.03      # 车尾与第二辆车前缘对齐容差 m
    PARK_VERTICAL_CREEP_SPEED = 0.30    # 低速补进速度 m/s
    PARK_VERTICAL_CREEP_MAX = 1.0       # 最多补进距离 m
    PARK_VERTICAL_CREEP_TIMEOUT = 4.0   # 补进超时 s
    PARK_VERTICAL_SHIFT_TIME = 0.5      # 停稳后挂倒挡的等待时间 s
    PARK_VERTICAL_REVERSE_SPEED = 0.45  # 倒车入库车速 m/s（降速给转向留时间）
    PARK_VERTICAL_LOOKAHEAD = 0.9       # 倒车路径前馈曲率的前瞻距离 m
    PARK_VERTICAL_STEER_FB = 1.0        # 倒车航向误差反馈增益
    PARK_VERTICAL_MAX_CURV = 0.36       # 规划路径最大曲率 1/m（约 44° 前轮转角）
    PARK_VERTICAL_MIN_CLEAR = 0.18      # 规划路径与邻车的最小间隙 m
    PARK_WHEELBASE = 2.7                # 车辆轴距 m（曲率前馈用）
    PARK_REAR_AXLE_OFFSET = 1.40        # 车辆中心到后轴的距离 m
                                        # 仿真车是单车模型：中心点的速度方向
                                        # 比车头方向偏侧偏角，必须用后轴轨迹
                                        # 跟踪，否则车身会持续切到圆弧外侧
    PARK_VERTICAL_STOP_CLEAR = 0.03     # 倒车中实际间隙低于该值立即刹停 m
                                        # （车位宽2.5/车宽1.9，居中仅剩0.30m）
    PARK_VERTICAL_REACH_DIST = 0.20     # 距车位中心该距离内视为到位 m
    PARK_VERTICAL_ALIGN_TOL = 0.10      # 到位航向容差 rad（约 5.7°）
    PARK_VERTICAL_TIMEOUT = 45.0        # 倒车阶段超时 s
    PARK_VERTICAL_STAGE_OFFSET = 0.75    # 准备点向车位一侧偏移，先靠右行驶 m
                                         # （车道内最大可用值，防止倒车时车头扫黄线）
    PARK_VERTICAL_LINE_CLEAR = 0.30     # 倒车路径/车身距黄实线的最小安全间隙 m
    PARK_VERTICAL_APPROACH_SPEED = 2.5  # 接近准备点限速 m/s（减小停车冲击）
    PARK_VERTICAL_CMD_SLEW = 0.06       # 每帧油门/刹车命令最大变化，抑制急加速/急刹
    PARK_VERTICAL_THROTTLE_MAX = 0.40   # 泊车油门命令上限
    PARK_VERTICAL_BRAKE_MAX = 0.75      # 行驶中刹车命令上限（低速停车除外）

    # ---- 平行/斜坡泊车（规则 2.22 / 2.24，移植自 controller6） ----
    # 规则：车位与车道平行，三车位相邻、左右已停车，驶进中间空位后
    # 速度/加速度为 0 保持 5s；斜坡 15° 时靠刹车保持不溜车。
    PARK_PARALLEL_LATERAL_GAP = 0.90    # 倒车起点车身与车位外缘的横向间隙 m
    PARK_PARALLEL_MIN_START_LAT = 1.30  # 起点距车位中心的最小横向距离 m
    PARK_PARALLEL_R_MIN = 3.0           # 倒车圆弧半径下限 m
    PARK_PARALLEL_R_MAX = 6.5           # 倒车圆弧半径上限 m
    PARK_PARALLEL_MAX_CURV = 0.34       # 路径最大曲率 1/m
    PARK_PARALLEL_MIN_ANGLE = math.radians(12.0)  # 中间直线段最小摆角
    PARK_PARALLEL_MAX_ANGLE = math.radians(70.0)  # 中间直线段最大摆角
    PARK_PARALLEL_MIN_CLEAR = 0.18      # 规划路径与邻车的最小间隙 m
    PARK_PARALLEL_STOP_CLEAR = 0.03     # 运行时低于该间隙立即刹停 m
    PARK_PARALLEL_SLOT_CLEAR = 0.10     # 车身与车位标线的最小余量 m
    PARK_PARALLEL_REVERSE_SPEED = 0.28  # 倒车入库车速 m/s
    PARK_PARALLEL_REACH_DIST = 0.18     # 距目标位置该距离内视为到位 m
    PARK_PARALLEL_ALIGN_TOL = 0.08      # 到位航向容差 rad（约 4.6°）
    PARK_PARALLEL_TIMEOUT = 45.0        # 倒车阶段超时 s
    PARK_PARALLEL_STAGE_STOP_DIST = 0.20  # 距准备点该距离内必须停稳 m
    PARK_PARALLEL_APPROACH_SPEED = 2.0  # 接近准备点限速 m/s
    PARK_PARALLEL_APPROACH_DECEL = 0.8  # 接近准备点的规划减速度 m/s²
    PARK_PARALLEL_APPROACH_TIMEOUT = 25.0  # 接近阶段超时 s
    PARK_PARALLEL_CMD_SLEW = 0.06       # 每帧油门/刹车命令最大变化
    PARK_PARALLEL_THROTTLE_MAX = 0.45   # 泊车油门命令上限（斜坡需克服重力）
    PARK_PARALLEL_BRAKE_MAX = 0.90      # 行驶中刹车命令上限
    PARK_PARALLEL_SHIFT_TIME = 0.5      # 停稳后挂倒挡的等待时间 s
    # ---- 平行车道泊车（规则 2.22：平地、车位与车道平行，移植自 controller6） ----
    # 与 2.24 斜坡泊车分开实现：平地无溜车，准备点更短、倒车速度更低，
    # 最终车头必须与车道/邻车平行。
    PARK_LANE_APPROACH_SPEED = 1.5   # 沿车道接近准备点限速 m/s
    PARK_LANE_STAGE_EXTRA = 0.6      # 准备点在车位前端之外的额外纵向余量 m
    PARK_LANE_REVERSE_SPEED = 0.35   # 倒车入位速度 m/s
    PARK_LANE_REACH_DIST = 0.15      # 距车位中心该距离内视为到位 m
    PARK_LANE_ALIGN_TOL = 0.08       # 到位航向容差 rad（约 4.6°）
    PARK_LANE_MIN_CLEAR = 0.15       # 规划路径与邻车的最小间隙 m
    PARK_LANE_TIMEOUT = 45.0         # 倒车阶段超时 s

    # ---- 泊车（垂直/平行/斜坡，压线扣 20 分，碰撞 5*v）----
    P7_PARK_APPROACH_SPEED = 8.0    # 距离车位较远时的接近速度 m/s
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
    P7_PARK_STEER_GAIN = 1.2        # 车位轴线航向误差 → 方向盘的增益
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
    P7_PARK_REVERSE_SPEED = 0.8     # 倒车速度上限 m/s（比前进蠕动更慢，减小车头扫掠）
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

    # ---- 左侧车道超车专项 ----
    # 评分要点：200s 内到达终点；压线每类 20；碰撞扣 5×v；
    # 超车后需回到与起点同一车道；默认限速 60km/h；|a|≤5 加 10。
    OVERTAKE_SPEED = 15.0             # 超车目标速度上限 m/s（54km/h）
    OVERTAKE_LAT_ACCEL = 2.5          # 超车/变道轨迹横向加速度上限
    OVERTAKE_CURVE_LOOKAHEAD = 35.0   # 曲率预瞄距离 m
    OVERTAKE_HARD_SPEED_MPS = 16.0    # 超车硬速度上限（57.6km/h）
    OVERTAKE_SAFE_GAP = 11.0          # 同车道前车纵向间距小于该值开始限速
    OVERTAKE_MIN_GAP = 6.0            # 极限跟车间距（纵向）
    OVERTAKE_LATERAL_MARGIN = 0.50    # 超越时车身边缘最小横向余量 m
    OVERTAKE_LINE_WARN_DIST = 0.65    # 车身边缘余量低于该值降速
    OVERTAKE_LINE_CRITICAL_DIST = 0.20  # 低于该值强制降到 3m/s
    OVERTAKE_LINE_BIAS_GAIN = 0.15    # 靠近禁压线时的转向回中增益
    OVERTAKE_START_DIST = 75.0        # 距前车该距离内开始向左变道
    OVERTAKE_LATERAL_RATE = 1.2       # 横向偏移变化率 m/s
    OVERTAKE_RETURN_MARGIN = 50.0     # 超过前车该纵向距离后才开始回原车道
    OVERTAKE_STOP_DIST = 100.0        # 回到原车道后，距终点该距离开始制动
    OVERTAKE_STOP_TRIGGER = 2.5       # 距终点该距离内锁存刹车，防止终点附近蠕动
    OVERTAKE_STOP_DECEL = 3.5         # 目标速度允许的减速变化率 m/s²
    OVERTAKE_STOP_PROFILE_DECEL = 2.5  # v=sqrt(2*a*d) 停车曲线用的减速度
    OVERTAKE_TARGET_BACK = 25.0       # 目标车道后方安全检查距离 m
    OVERTAKE_TARGET_AHEAD = 40.0      # 目标车道前方安全检查距离 m
    OVERTAKE_TARGET_HALF_WIDTH = 2.0  # 目标车道中心横向容差 m
    OVERTAKE_TARGET_MIN_GAP = 12.0    # 目标车道最小安全间距 m

    # ---- 超车完成/回正保护 ----
    OVERTAKE_RETURN_LATERAL_MARGIN = 2.5  # 回并时与前车的最小横向中心距 m
    OVERTAKE_PASS_MAX_LEFT_STEER = 0.0    # PASS 阶段禁止继续左转（只允许右/中）
    OVERTAKE_RETURN_MAX_LEFT_STEER = 0.0  # RETURN 阶段禁止继续左转（只允许右/中）
    OVERTAKE_RETURN_DONE_CROSS = 0.25     # 判定回并完成的最大横向误差 m
    OVERTAKE_RETURN_DONE_HEADING = 0.10   # 判定回并完成的最大航向误差 rad
    OVERTAKE_LEFT_STEER_EPS = 0.05        # 判定“正在左转”的转向阈值
    OVERTAKE_LEFT_STEER_MAX_TIME = 2.0    # 持续左转超过该时间触发转向重置 s
    OVERTAKE_STEER_HOLD_TIME = 0.8        # 转向重置后强制回正的时间 s
    OVERTAKE_LANE_OFFSET = 3.5        # 无法从地图取车道宽时的默认横移量

    # ---- 左侧车道超车（规则 2.14，移植自 single_car_controller5.py） ----
    FOLLOW_RANGE = 60.0               # 前车搜索范围 m
    KP_SPEED = 0.9                    # 精确速度环 P 增益
    A_FULL_THROTTLE = 4.5             # 满油门对应加速度估计 m/s²
    A_FULL_BRAKE = 7.5                # 满刹车对应减速度估计 m/s²
    LANE_PEDAL_SLEW = 0.15            # 每帧踏板最大变化量
    PP_STEERING_GAIN = 9.5            # 纯追踪曲率→方向盘标定值
    OVERTAKE_CRUISE_SPEED = 15.5      # 本车道巡航 m/s
    OVERTAKE_MAX_SPEED = 16.0         # 左车道超越最高 m/s
    OVERTAKE_SPEED_HARD_LIMIT = 16.4  # 实际车速硬上限 m/s
    OVERTAKE_SHIFT_SPEED = 11.0       # 变道段速度上限 m/s
    OVERTAKE_SHIFT_ENTRY_SPEED = 13.5  # 开始左变道前速度上限 m/s
    OVERTAKE_SHIFT_THROTTLE_CAP = 0.60  # 变道段油门上限
    OVERTAKE_SHIFT_BRAKE_CAP = 0.45     # 变道段刹车上限
    OVERTAKE_LAT_DAMP = 0.10          # 横向速度阻尼
    OVERTAKE_LAT_DAMP_MAX = 0.20      # 横向速度阻尼上限
    OVERTAKE_MIN_LANE_SHIFT = 1.5     # 可用左车道最小横移量 m
    OVERTAKE_SHIFT_MIN_DIST = 12.0    # 左变道最短纵向距离 m
    OVERTAKE_RETURN_MIN_SHIFT_DIST = 9.0  # 回车道最短纵向距离 m
    OVERTAKE_SHIFT_MAX_DIST = 45.0    # 变道最长纵向距离 m
    OVERTAKE_TRIGGER_GAP = 40.0       # 前车保险杠间距触发左变道 m
    OVERTAKE_APPROACH_GAP = 12.0      # 左道被占时跟车目标保险杠间距 m
    OVERTAKE_HARD_GAP = 6.0           # 保险杠间距低于该值全力制动 m
    OVERTAKE_PASS_CLEARANCE = 0.0     # 超越前车后的额外余量 m
    OVERTAKE_RETURN_RESERVE = 2.0     # 回终点车道额外预留距离 m
    OVERTAKE_LEFT_FRONT_CLEAR = 40.0  # 左车道前方净空 m
    OVERTAKE_LEFT_REAR_CLEAR = 12.0   # 左车道后方净空 m
    OVERTAKE_LANE_HALF = 2.6          # 判定前车在本车道的横向容差 m
    OVERTAKE_LEFT_BAND = 1.6          # 判定障碍物在左车道的横向半宽 m
    OVERTAKE_SHIFT_INSET = 0.6        # 左移目标相对左车道中心内缩量 m
    OVERTAKE_EDGE_MARGIN = 0.30       # 车角到中线/边线最小安全距离 m
    OVERTAKE_DEFAULT_LANE_WIDTH = 3.75  # 无车道数据时车道宽兜底 m
    OVERTAKE_LANE_MIN_WIDTH = 2.5     # 左车道最小宽度 m
    OVERTAKE_LOOKAHEAD_BASE = 5.0     # 纯追踪前瞻基数 m
    OVERTAKE_LOOKAHEAD_K = 0.7        # 前瞻 = BASE + K·速度
    OVERTAKE_LOOKAHEAD_MIN = 4.0      # 前瞻下限 m
    OVERTAKE_LOOKAHEAD_MAX = 20.0     # 前瞻上限 m
    OVERTAKE_CTE_GAIN = 0.6           # 横向偏差 → 额外方向盘
    OVERTAKE_CTE_MAX = 0.35           # CTE 修正上限
    OVERTAKE_TARGET_ALPHA = 0.12      # 目标速度平滑
    OVERTAKE_STEER_ALPHA = 0.35       # 方向盘平滑
    OVERTAKE_ADAPT_MIN_FRAC = 0.40    # 变道进度检查起点
    OVERTAKE_ADAPT_PROGRESS = 0.35    # 横向进度不足判定比例
    OVERTAKE_ADAPT_KICK = 0.12        # 转向不足补偿量
    OVERTAKE_ADAPT_KICK_MAX = 0.15    # 补偿上限
    OVERTAKE_STOP_AT_END = False      # 到达检查点是否停车
    OVERTAKE_END_STOP_DIST = 1.2      # 检查点停车距离 m
    OVERTAKE_END_DECEL = 4.0          # 检查点停车规划减速度 m/s²
    OVERTAKE_THROTTLE_CAP = 0.60      # 超越/终点阶段油门上限
    OVERTAKE_FOLLOW_THROTTLE_CAP = 1.00  # 起步/接近段油门上限
    OVERTAKE_BRAKE_CAP = 0.60         # 超车刹车行程上限
    OVERTAKE_COLLISION_GAP = 0.30     # 车身矩形间距低于该值全力制动 m
    OVERTAKE_CAUTION_GAP = 1.00       # 车身矩形间距低于该值降速 m
    OVERTAKE_NEAR_SPEED = 2.0         # 接近障碍物时速度上限 m/s

    # ---- 常驻模式 ----
    # True：一个场景结束后不退出，重新连接并等待下一个场景；
    #       Ctrl+C 退出。False：跑完一个场景就退出（调试用）。
    RESIDENT_MODE = True



# ============================ 枚举 ============================
# [枚举] 运行状态 | 任务：定义 21 个场景运行状态，供状态机分派
class DriveState(Enum):
    CRUISE = auto()       # 轨迹跟踪巡航
    STOP = auto()         # 定点停车保持
    FOLLOW = auto()       # 跟车
    WAIT_LIGHT = auto()   # 等红灯
    WAIT_GAP = auto()     # 绿灯禁行：出口阻塞，停止线前等待
    PARK = auto()         # 泊车（未实现）
    U_TURN = auto()       # U 型弯专项控制
    SPEED_LIMIT = auto()  # 限速行驶专项控制
    ROUNDABOUT = auto()   # 环岛驶入、驶出专项控制
    OVERTAKE = auto()     # 左侧车道超车专项控制
    AUXILIARY = auto()    # 辅路驶入、驶出专项控制
    MERGE = auto()        # 车辆汇入专项控制
    HILL_PARK = auto()    # 上下坡驻车专项控制
    T_JUNCTION = auto()   # 丁字路口通行专项控制
    CROSSROADS = auto()   # 十字路口通行专项控制
    UNPROTECTED_LEFT = auto()  # 无保护左转专项控制
    PEDESTRIAN_RIGHT_TURN = auto()  # 有行人右转专项控制
    VERTICAL_PARK = auto()  # 垂直车道泊车专项控制
    PARALLEL_PARK = auto()  # 平行车道泊车专项控制
    SLOPE_PARK = auto()     # 斜坡泊车专项控制（复用平行泊车流程）
    CUTOUT = auto()       # 车辆切出专项控制


# [枚举] 场景类别 | 任务：由场景名关键词归类，映射到运行状态
class SceneKind(Enum):
    DRIVE = auto()        # 纯行驶到终点
    STOP = auto()         # 到点停车
    FOLLOW = auto()       # 跟车
    HOLD_GAP = auto()     # 绿灯禁行：出口阻塞时不得驶入路口
    PARK = auto()         # 泊车
    U_TURN = auto()       # U 型弯
    SPEED_LIMIT = auto()  # 限速行驶
    ROUNDABOUT = auto()   # 环岛驶入、驶出
    OVERTAKE = auto()     # 左侧车道超车
    AUXILIARY = auto()    # 辅路驶入、驶出
    MERGE = auto()        # 车辆汇入
    HILL_PARK = auto()    # 上下坡驻车
    T_JUNCTION = auto()   # 丁字路口通行
    CROSSROADS = auto()   # 十字路口通行
    UNPROTECTED_LEFT = auto()  # 无保护左转
    PEDESTRIAN_RIGHT_TURN = auto()  # 有行人右转
    VERTICAL_PARK = auto()  # 垂直车道泊车
    PARALLEL_PARK = auto()  # 平行车道泊车
    SLOPE_PARK = auto()     # 斜坡泊车
    CUTOUT = auto()       # 车辆切出


# [枚举] 左侧车道超车阶段 | 任务：FOLLOW→SHIFT_LEFT→OVERTAKE→SHIFT_RIGHT→FINISH
class OvertakePhase(Enum):
    """左侧车道超车状态机（规则 2.14，来自 controller5）。"""
    FOLLOW = auto()        # 原车道接近前车
    SHIFT_LEFT = auto()    # S 形移到高速（左）车道
    WAIT_LEFT = auto()     # 目标左车道被占，保持当前车道等待
    OVERTAKE = auto()      # 左车道超越前车
    SHIFT_RIGHT = auto()   # 回到终点所在车道
    WAIT_RIGHT = auto()    # 回车道时机未到/被占，保持当前车道
    FINISH = auto()        # 沿终点车道驶向检查点
    STOPPED = auto()       # 已到达检查点，保持停车


# [枚举] 泊车阶段 | 任务：APPROACH→ALIGN→SHIFT→REVERSE→ADJUST→HOLD
class ParkPhase(Enum):
    """通用/异形泊车阶段（移植自 controller1）。"""
    APPROACH = auto()     # 沿车道直行接近车位（不压中间实线）
    ALIGN = auto()        # 低速补进，车尾精确对齐第二辆车前缘
    SHIFT = auto()        # 在停止线/准备点停稳，挂倒挡（垂直泊车）
    TURN = auto()         # 前进转弯驶入车位（车头朝车位内，与旁边车一致）
    REVERSE = auto()      # 倒车入库（旁边车车头朝道路时）
    ADJUST = auto()       # 入位后小幅前进/倒车，把姿态调整到与周围车一致
    HOLD = auto()         # 到位后刹停保持 5s


# [总控] 场景分类表 | 任务：场景名关键词 → 场景类别（新增场景在此补一行）
SCENE_HINTS = {
    "紧急": SceneKind.STOP,     # 车辆紧急停止 / 紧急停车 / 紧急制动
    "停": SceneKind.STOP,       # 车辆停止
    "驻车": SceneKind.HILL_PARK,  # 上下坡驻车
    "hill park": SceneKind.HILL_PARK,
    "slope park": SceneKind.HILL_PARK,
    "垂直车道泊车": SceneKind.VERTICAL_PARK,  # 垂直车道泊车
    "垂直泊车": SceneKind.VERTICAL_PARK,
    "vertical parking": SceneKind.VERTICAL_PARK,
    "perpendicular parking": SceneKind.VERTICAL_PARK,
    "垂直": SceneKind.VERTICAL_PARK,
    "平行车道泊车": SceneKind.PARALLEL_PARK,  # 平行车道泊车
    "平行泊车": SceneKind.PARALLEL_PARK,
    "parallel parking": SceneKind.PARALLEL_PARK,
    "parallel park": SceneKind.PARALLEL_PARK,
    "平行": SceneKind.PARALLEL_PARK,
    "斜坡泊车": SceneKind.SLOPE_PARK,  # 斜坡泊车（规则 2.24）
    "斜坡车位": SceneKind.SLOPE_PARK,
    "斜坡停车": SceneKind.SLOPE_PARK,
    "坡道泊车": SceneKind.SLOPE_PARK,
    "slope parking": SceneKind.SLOPE_PARK,
    "泊": SceneKind.PARK,       # 异形/斜坡等泊车
    "跟": SceneKind.FOLLOW,     # 车辆跟随 / 紧急停止
    "U型": SceneKind.U_TURN,    # U 型弯 / U 型转弯
    "U 型": SceneKind.U_TURN,
    "U形": SceneKind.U_TURN,
    "U-turn": SceneKind.U_TURN,
    "U turn": SceneKind.U_TURN,
    "掉头": SceneKind.U_TURN,
    "掉頭": SceneKind.U_TURN,
    "限速": SceneKind.SPEED_LIMIT,  # 限速行驶
    "speed limit": SceneKind.SPEED_LIMIT,
    "环岛": SceneKind.ROUNDABOUT,   # 环岛驶入、驶出
    "roundabout": SceneKind.ROUNDABOUT,
    "左侧": SceneKind.OVERTAKE,     # 左侧车道超车
    "left overtake": SceneKind.OVERTAKE,
    "辅路": SceneKind.AUXILIARY,    # 辅路驶入、驶出
    "auxiliary": SceneKind.AUXILIARY,
    "车辆汇入": SceneKind.MERGE,    # 车辆汇入
    "汇入": SceneKind.MERGE,
    "vehicle merge": SceneKind.MERGE,
    "merge into": SceneKind.MERGE,  # 避免 "emergency" 误匹配
    "车辆切出": SceneKind.CUTOUT,   # 车辆切出：驶离原道路进入另一条道路
    "切出": SceneKind.CUTOUT,
    "cut out": SceneKind.CUTOUT,
    "cutout": SceneKind.CUTOUT,
    "丁字": SceneKind.T_JUNCTION,   # 丁字路口通行
    "t-junction": SceneKind.T_JUNCTION,
    "t junction": SceneKind.T_JUNCTION,
    "无保护": SceneKind.UNPROTECTED_LEFT,  # 无保护左转
    "无保护左转": SceneKind.UNPROTECTED_LEFT,
    "unprotected left": SceneKind.UNPROTECTED_LEFT,
    "左转": SceneKind.UNPROTECTED_LEFT,
    "有行人右转": SceneKind.PEDESTRIAN_RIGHT_TURN,  # 有行人右转
    "行人右转": SceneKind.PEDESTRIAN_RIGHT_TURN,
    "pedestrian right": SceneKind.PEDESTRIAN_RIGHT_TURN,
    "right turn": SceneKind.PEDESTRIAN_RIGHT_TURN,
    "右转": SceneKind.PEDESTRIAN_RIGHT_TURN,
    "十字": SceneKind.CROSSROADS,   # 十字路口通行
    "crossroads": SceneKind.CROSSROADS,
}

# [总控] 场景映射表 | 任务：场景类别 → 运行状态（新增场景只需补一行）
SCENE_STATE = {
    SceneKind.STOP: DriveState.STOP,
    SceneKind.FOLLOW: DriveState.FOLLOW,
    SceneKind.PARK: DriveState.PARK,
    SceneKind.U_TURN: DriveState.U_TURN,
    SceneKind.SPEED_LIMIT: DriveState.SPEED_LIMIT,
    SceneKind.ROUNDABOUT: DriveState.ROUNDABOUT,
    SceneKind.OVERTAKE: DriveState.OVERTAKE,
    SceneKind.AUXILIARY: DriveState.AUXILIARY,
    SceneKind.MERGE: DriveState.MERGE,
    SceneKind.CUTOUT: DriveState.CUTOUT,
    SceneKind.HILL_PARK: DriveState.HILL_PARK,
    SceneKind.T_JUNCTION: DriveState.T_JUNCTION,
    SceneKind.CROSSROADS: DriveState.CROSSROADS,
    SceneKind.UNPROTECTED_LEFT: DriveState.UNPROTECTED_LEFT,
    SceneKind.PEDESTRIAN_RIGHT_TURN: DriveState.PEDESTRIAN_RIGHT_TURN,
    SceneKind.VERTICAL_PARK: DriveState.VERTICAL_PARK,
    SceneKind.PARALLEL_PARK: DriveState.PARALLEL_PARK,
    SceneKind.SLOPE_PARK: DriveState.SLOPE_PARK,
}

# [总控] 场景标志表 | 任务：场景类别 → 「已进入该场景」标志，供报告自检使用
SCENE_SAW_ATTR = {
    SceneKind.U_TURN: "_saw_u_turn",
    SceneKind.SPEED_LIMIT: "_saw_speed_limit",
    SceneKind.ROUNDABOUT: "_saw_roundabout",
    SceneKind.OVERTAKE: "_saw_overtake",
    SceneKind.AUXILIARY: "_saw_auxiliary",
    SceneKind.MERGE: "_saw_merge",
    SceneKind.CUTOUT: "_saw_cutout",
    SceneKind.HILL_PARK: "_saw_hill_park",
    SceneKind.T_JUNCTION: "_saw_t_junction",
    SceneKind.CROSSROADS: "_saw_crossroads",
    SceneKind.UNPROTECTED_LEFT: "_saw_unprotected_left",
    SceneKind.PEDESTRIAN_RIGHT_TURN: "_saw_ped_right",
    SceneKind.VERTICAL_PARK: "_saw_vertical_park",
    SceneKind.PARALLEL_PARK: "_saw_parallel_park",
    SceneKind.SLOPE_PARK: "_saw_slope_park",
    SceneKind.HOLD_GAP: "_saw_green_hold",
}

# [总控] 分派表 | 任务：运行状态 → 控制函数名（新增状态只需补一行）
STATE_HANDLERS = {
    DriveState.CRUISE: "_control_cruise",
    DriveState.STOP: "_control_stop",
    DriveState.FOLLOW: "_control_follow",
    DriveState.WAIT_LIGHT: "_control_wait_light",
    DriveState.WAIT_GAP: "_control_wait_light",
    DriveState.PARK: "_control_park",
    DriveState.U_TURN: "_control_u_turn",
    DriveState.SPEED_LIMIT: "_control_speed_limit",
    DriveState.ROUNDABOUT: "_control_roundabout",
    DriveState.OVERTAKE: "_control_overtake5",
    DriveState.AUXILIARY: "_control_auxiliary",
    DriveState.MERGE: "_control_merge",
    DriveState.CUTOUT: "_control_cutout",
    DriveState.HILL_PARK: "_control_hill_park",
    DriveState.T_JUNCTION: "_control_t_junction",
    DriveState.CROSSROADS: "_li_control",
    DriveState.UNPROTECTED_LEFT: "_li_control",
    DriveState.PEDESTRIAN_RIGHT_TURN: "_control_ped_right_turn",
    DriveState.VERTICAL_PARK: "_control_park",
    DriveState.PARALLEL_PARK: "_control_park_lane",
    DriveState.SLOPE_PARK: "_control_park",
}

# [总控] DRIVE 细分表 | 任务：场景名关键词 → 专项控制函数；未命中走通用轨迹跟踪
DRIVE_SCENE_TASKS = (
    # 车辆直行（2.1）：12m/s 优化速度曲线 + 终点不刹停
    (("直行", "直线", "straight"), "_control_straight"),
    # 直角转弯（2.5）：3m 半径低速短前瞻，抑制切内角压线
    (("直角", "right angle", "right-angle"), "_control_right_angle"),
    # 车辆变道（2.11）：静态障碍避让 + 终点相邻车道偏移
    (("变道", "lane change", "lane-change"), "_control_lane_change"),
    # 复杂路况超车（2.15）：左侧偏移超车 + 跟车防撞
    (("复杂路况", "complex overtake", "complex-overtake"), "_control_li_overtake"),
)

# 27 个赛题场景 → 控制器入口（快速查找用；各控制器上方也有对应注释）：
#   [场景] 车辆直行       | 任务：_control_straight
#   [场景] 车辆停止       | 任务：_control_stop
#   [场景] 车辆跟随       | 任务：_control_follow
#   [场景] 车辆紧急停止   | 任务：_control_stop / _control_follow（按“紧急”关键词分类）
#   [场景] 直角转弯       | 任务：_control_right_angle
#   [场景] U 型弯         | 任务：_control_u_turn
#   [场景] 连续转弯       | 任务：_control_cruise（通用轨迹跟踪）
#   [场景] 环形转弯       | 任务：_control_cruise（通用轨迹跟踪）
#   [场景] 限速行驶       | 任务：_control_speed_limit
#   [场景] 匝道行驶       | 任务：_control_cruise（通用轨迹跟踪）
#   [场景] 车辆变道       | 任务：_control_lane_change
#   [场景] 辅路驶入、驶出 | 任务：_control_auxiliary
#   [场景] 环岛驶入、驶出 | 任务：_control_roundabout
#   [场景] 左侧车道超车   | 任务：_control_overtake5
#   [场景] 复杂路况超车   | 任务：_control_li_overtake
#   [场景] 上下坡驻车     | 任务：_control_hill_park
#   [场景] 丁字路口通行   | 任务：_control_t_junction
#   [场景] 十字路口通行   | 任务：_li_control（li.py 路口管线）
#   [场景] 无保护左转     | 任务：_li_control（li.py 路口管线）
#   [场景] 有行人右转     | 任务：_control_ped_right_turn
#   [场景] 垂直车道泊车   | 任务：_control_park -> _control_park_vertical
#   [场景] 平行车道泊车   | 任务：_control_park_lane
#   [场景] 异形车道泊车   | 任务：_control_park -> _control_park_vertical（斜列分支）
#   [场景] 斜坡泊车       | 任务：_control_park -> _control_park_parallel
#   [场景] 绿灯禁行       | 任务：_control_green_hold_cruise / _update_green_hold_state
#   [场景] 车辆汇入       | 任务：_control_merge
#   [场景] 车辆切出       | 任务：_control_cutout


# ============================ 工具函数 ============================
# [通用] 位姿工具 | 任务：从 SimCarMsg 提取自车三维位置
def ego_pos(msg: SimCarMsg) -> Vector3:
    return Vector3(msg.pose_gnss.pos_x, msg.pose_gnss.pos_y, msg.pose_gnss.pos_z)


# [通用] 位姿工具 | 任务：提取自车航向角（弧度，与推荐轨迹坐标系对齐）
def ego_yaw_rad(msg: SimCarMsg) -> float:
    """自车航向角（弧度）。ori_z 为欧拉角 Z（度），负号与推荐轨迹坐标系对齐。"""
    return -math.radians(msg.pose_gnss.ori_z)


# [工具] 几何工具 | 任务：计算两点平面距离
def distance_2d(a: Vector3, b: Vector3) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)


# [工具] 角度工具 | 任务：把角度归一化到 [-π, π]
def norm_angle(rad: float) -> float:
    """把角度归一化到 [-π, π]。"""
    return (rad + math.pi) % (2 * math.pi) - math.pi


# [工具] 数值工具 | 任务：把数值限制在上下界内
def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


# [通用] 轨迹投影 | 任务：把自车投影到推荐轨迹最近线段，输出横向误差与路径航向
def closest_segment_projection(
    trajectory: list[Vector3], pos: Vector3
) -> tuple[int, float, Vector3, float, float]:
    """把自车投影到推荐轨迹的最近线段上。

    返回 ``(段索引 i, 段内比例 t, 投影点, 有符号横向误差, 路径航向)``。

    横向误差以路径前进方向为基准，自车在路径左侧为正、右侧为负。
    这比「从轨迹起点找第一个超过前瞻距离的点」稳：即使轨迹包含自车
    身后的点，也不会把目标点选到车后。
    """
    if not trajectory:
        return 0, 0.0, pos, 0.0, 0.0
    if len(trajectory) == 1:
        p = trajectory[0]
        return 0, 0.0, p, 0.0, 0.0

    best_i, best_t = 0, 0.0
    best_proj = trajectory[0]
    best_cross = 0.0
    best_yaw = 0.0
    best_d2 = float("inf")

    for i in range(len(trajectory) - 1):
        a, b = trajectory[i], trajectory[i + 1]
        dx, dy = b.x - a.x, b.y - a.y
        seg2 = dx * dx + dy * dy
        if seg2 <= 1e-9:
            continue
        t = ((pos.x - a.x) * dx + (pos.y - a.y) * dy) / seg2
        t = clamp(t, 0.0, 1.0)
        px, py = a.x + t * dx, a.y + t * dy
        d2 = (pos.x - px) ** 2 + (pos.y - py) ** 2
        if d2 < best_d2:
            seg_len = math.sqrt(seg2)
            tx, ty = dx / seg_len, dy / seg_len 
            # 2D 叉积：正 = 自车在路径左侧
            cross = tx * (pos.y - py) - ty * (pos.x - px)
            best_i, best_t = i, t
            best_proj = Vector3(px, py, pos.z)
            best_cross = cross
            best_yaw = math.atan2(ty, tx)
            best_d2 = d2

    return best_i, best_t, best_proj, best_cross, best_yaw


# [通用] 轨迹取点 | 任务：从投影点沿折线弧长前进指定距离取前瞻点
def point_along_trajectory(
    trajectory: list[Vector3], seg_idx: int, seg_t: float, distance: float
) -> Vector3:
    """从轨迹投影点沿折线前进 ``distance`` 米，返回插值后的点。"""
    if not trajectory:
        return Vector3(0.0, 0.0, 0.0)
    if len(trajectory) == 1:
        return trajectory[0]

    i = int(clamp(seg_idx, 0, len(trajectory) - 2))
    a, b = trajectory[i], trajectory[i + 1]
    seg_len = math.hypot(b.x - a.x, b.y - a.y)
    if seg_len <= 1e-9:
        return trajectory[-1]

    remain = (1.0 - seg_t) * seg_len
    if distance <= remain:
        s = seg_t + distance / seg_len
        return Vector3(
            a.x + (b.x - a.x) * s,
            a.y + (b.y - a.y) * s,
            a.z + (b.z - a.z) * s,
        )

    distance -= remain
    for j in range(i + 1, len(trajectory) - 1):
        a, b = trajectory[j], trajectory[j + 1]
        seg_len = math.hypot(b.x - a.x, b.y - a.y)
        if seg_len <= 1e-9:
            continue
        if distance <= seg_len:
            s = distance / seg_len
            return Vector3(
                a.x + (b.x - a.x) * s,
                a.y + (b.y - a.y) * s,
                a.z + (b.z - a.z) * s,
            )
        distance -= seg_len

    return trajectory[-1]


# [通用] 速度 PID | 任务：kp/ki/kd 速度环，带积分限幅与微分低通，供全部场景复用
class PIDController:
    """增量无关的位置式 PID：error = target - current。"""

    def __init__(self, kp: float, ki: float, kd: float,
                 i_limit: float = 1.0, d_alpha: float = 1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit = i_limit
        self.d_alpha = d_alpha
        self.reset()

    # [通用] 速度 PID | 任务：清空积分、微分与前一次误差
    def reset(self) -> None:
        self.integral = 0.0
        self._prev_error = 0.0
        self._d_filtered = 0.0

    # [通用] 速度 PID | 任务：根据速度误差计算加速度指令
    def update(self, error: float, dt: float) -> float:
        dt = max(dt, 1e-3)
        self.integral = clamp(self.integral + error * dt,
                              -self.i_limit, self.i_limit)
        raw_d = (error - self._prev_error) / dt
        self._d_filtered = (self.d_alpha * raw_d
                            + (1.0 - self.d_alpha) * self._d_filtered)
        self._prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * self._d_filtered


# [通用] 速度 PID 实例 | 任务：模块级单例，场景切换时由 reset_speed_pid 复位
_speed_pid = PIDController(
    Config.SPEED_PID_KP, Config.SPEED_PID_KI, Config.SPEED_PID_KD,
    Config.SPEED_PID_I_LIMIT, Config.SPEED_PID_D_ALPHA,
)
_speed_pid_last = time.monotonic()


# [通用] 速度 PID 复位 | 任务：每个场景开始时清空积分与微分状态
def reset_speed_pid() -> None:
    global _speed_pid_last
    _speed_pid.reset()
    _speed_pid_last = time.monotonic()


# [通用] 轨迹平滑 | 任务：局部重规划，保留端点、平滑中间点，抑制画龙
def smooth_trajectory(points: list[Vector3], alpha: float = 0.35) -> list[Vector3]:
    """三点移动平均式平滑；alpha=0 时原样返回，端点始终不动。"""
    if len(points) < 3 or alpha <= 0.0:
        return points
    out = [points[0]]
    for i in range(1, len(points) - 1):
        p, a, b = points[i], points[i - 1], points[i + 1]
        out.append(Vector3(
            (1.0 - alpha) * p.x + 0.5 * alpha * (a.x + b.x),
            (1.0 - alpha) * p.y + 0.5 * alpha * (a.y + b.y),
            (1.0 - alpha) * p.z + 0.5 * alpha * (a.z + b.z),
        ))
    out.append(points[-1])
    return out


# [通用] 纵向控制 | 任务：PID 速度环（可回退 P+小前馈），输出油门/刹车
def speed_control(current: float, target: float, cfg: Config) -> tuple[float, float]:
    """按 Word 文档建议优先用 PID；回退支路的固定前馈降到 0.03。"""
    global _speed_pid_last
    if getattr(cfg, "USE_SPEED_PID", False):
        now = time.monotonic()
        dt = clamp(now - _speed_pid_last, 1.0 / 120.0, 0.2)
        _speed_pid_last = now
        # 现场调参时配置可能变化，逐帧同步增益
        _speed_pid.kp, _speed_pid.ki, _speed_pid.kd = (
            cfg.SPEED_PID_KP, cfg.SPEED_PID_KI, cfg.SPEED_PID_KD)
        accel = _speed_pid.update(target - current, dt)
    else:
        accel = (target - current) * 0.2 + cfg.SPEED_FF_BIAS
    accel = clamp(accel, -1.0, 1.0)
    if accel > 0:
        return accel, 0.0
    return 0.0, min(-accel * 0.5, 1.0)


# [通用] 横向控制 | 任务：纯追踪转向，支持横向偏移，供变道/超车复用
def steering_control(pos: Vector3, yaw: float, speed: float,
                     trajectory: list[Vector3], cfg: Config,
                     lookahead: float | None = None,
                     lateral_offset: float = 0.0) -> float:
    """纯追踪（Pure Pursuit）式转向，返回 steering ∈ [-1, 1]。

    先用最近线段投影确定自车在轨迹上的位置，再沿折线弧长取前瞻点，
    避免轨迹点稀疏或包含身后点时把目标选到车后。
    ``lateral_offset`` 为正时把前瞻点沿路径左法向平移，用于主动超车变道。
    """
    if not trajectory or len(trajectory) < 2:
        return 0.0

    # Word 文档建议：先用局部重规划平滑轨迹，再按当前车速选前瞻点
    if getattr(cfg, "USE_TRAJ_SMOOTHING", False):
        trajectory = smooth_trajectory(trajectory, cfg.TRAJ_SMOOTH_ALPHA)

    if lookahead is None:
        lookahead = max(cfg.LOOKAHEAD_K * speed, cfg.MIN_LOOKAHEAD)
    lookahead = max(0.5, lookahead)

    i, t, _, _, path_yaw = closest_segment_projection(trajectory, pos)
    target = point_along_trajectory(trajectory, i, t, lookahead)
    if abs(lateral_offset) > 1e-6:
        target = Vector3(
            target.x - math.sin(path_yaw) * lateral_offset,
            target.y + math.cos(path_yaw) * lateral_offset,
            target.z,
        )
    theta = math.atan2(target.y - pos.y, target.x - pos.x)
    err = norm_angle(theta - yaw)
    steering = math.degrees(-err) / 45.0 * cfg.STEERING_GAIN
    return clamp(steering, -1.0, 1.0)


# [通用] 感知 | 任务：搜索正前方同车道最近的前车
def find_front_vehicle(msg: SimCarMsg, pos: Vector3, yaw: float,
                       cfg: Config):
    """找正前方大致同车道的最近车辆障碍物。返回 ObstacleInfo 或 None。"""
    front_types = {
        ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
        ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
    }
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    best, best_dist = None, float("inf")
    for ob in msg.obstacles:
        if ob.type not in front_types:
            continue
        dx = ob.pos_x - pos.x
        dy = ob.pos_y - pos.y
        forward = dx * cos_y + dy * sin_y
        if forward <= 0:            # 只看前方
            continue
        lateral = abs(-dx * sin_y + dy * cos_y)
        if lateral > cfg.FOLLOW_LATERAL_TOL:  # 大致同车道
            continue
        d = math.hypot(dx, dy)
        if d < best_dist:
            best, best_dist = ob, d
    return best


# [通用] 停止线 | 任务：计算自车到最近停止线点的距离
def nearest_stop_line_dist(static: SceneStaticData, pos: Vector3) -> float:
    """返回自车到最近停止线点的距离（简化：遍历所有 road.stop_line）。"""
    best = float("inf")
    for road in static.roads:
        for pt in road.stop_line:
            d = math.hypot(pt.x - pos.x, pt.y - pos.y)
            if d < best:
                best = d
    return best


# [工具] 轨迹工具 | 任务：返回轨迹上离自车最近的离散点下标
def closest_point_index(traj: list[Vector3], pos: Vector3) -> int:
    """返回轨迹上离 pos 最近的点的下标。"""
    best, best_d = 0, float("inf")
    for i, p in enumerate(traj):
        d = math.hypot(p.x - pos.x, p.y - pos.y)
        if d < best_d:
            best, best_d = i, d
    return best


# [通用] 曲率估计 | 任务：三点外接圆法估算前方路段最大曲率
def max_curvature_ahead(traj: list[Vector3], start_idx: int,
                        ahead_dist: float) -> float:
    """估算轨迹上前方 ahead_dist 米内的最大曲率（=1/转弯半径）。

    用三点外接圆法：曲率 = 2·|cross(b-a, c-a)| / (|ab|·|bc|·|ac|)。
    """
    max_curv = 0.0
    arc = 0.0
    for i in range(start_idx, len(traj) - 2):
        if i > start_idx and arc > ahead_dist:
            break
        a, b, c = traj[i], traj[i + 1], traj[i + 2]
        ab = math.hypot(b.x - a.x, b.y - a.y)
        bc = math.hypot(c.x - b.x, c.y - b.y)
        ac = math.hypot(c.x - a.x, c.y - a.y)
        arc += ab
        if ab * bc * ac == 0:
            continue
        cross = abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x))
        if cross == 0:
            continue
        curv = 2.0 * cross / (ab * bc * ac)
        if curv > max_curv:
            max_curv = curv
    return max_curv


# [通用] 弯道限速 | 任务：v=min(基速, sqrt(a_lat/κ))，供连续转弯/环岛/匝道复用
def curvature_speed_limit(traj: list[Vector3], pos: Vector3,
                          base_speed: float, lat_accel: float,
                          lookahead: float,
                          min_curv: float = 1e-4
                          ) -> tuple[float, float]:
    """通用弯道限速：v = min(base, sqrt(a_lat / κ))。

    返回 ``(target_speed, cross_track)``。所有直行/转弯/环岛/辅路/汇入/
    切出场景都复用这一处曲率限速，避免每个场景各写一遍相同的
    “投影 + 最大曲率 + sqrt”逻辑。轨迹为空或过短时返回 base 和 0。
    """
    if not traj or len(traj) < 3:
        return base_speed, 0.0
    i, _, _, cross, _ = closest_segment_projection(traj, pos)
    curv = max_curvature_ahead(traj, i, lookahead)
    if curv > min_curv:
        base_speed = min(base_speed, math.sqrt(lat_accel / curv))
    return base_speed, cross


# ==================== 无保护左转工具（移植自 controller3） ====================
# [通用] 碰撞目标类型 | 任务：判定可能与本车碰撞的机动车障碍物类型
VEHICLE_TYPES = {
    ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
    ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
}


# [通用] 碰撞预测 | 任务：用车身对角线的一半估计包围圆半径
def _circle_radius(length: float, width: float) -> float:
    """用包围圆近似车身，半径取对角线的一半。"""
    return 0.5 * math.hypot(length, width)


# [无保护左转] 碰撞预测 | 任务：匀速圆模型求解与对手车的最早碰撞时刻 TTC
def predict_collision(msg: SimCarMsg, cfg: Config,
                      horizon: float | None = None,
                      ego_speed_override: float | None = None,
                      tight: bool = False):
    """用匀速模型预测与对手车的最早碰撞时刻。

    把自车和对手车都当作匀速运动的圆，求解两个圆最早相交的时间。
    返回 (最危险的 ObstacleInfo, TTC 秒)；没有碰撞风险时返回 (None, inf)。

    ego_speed_override 用于「静止待发」时的起步预判：假设自车现在就沿
    航向以该速度起步，检查起步后 horizon 秒内是否会撞上任何车辆。

    tight=True 时改用「车身半宽」估计半径（而不是包围圆对角线）：
    只拦本车道内/横穿本车道的目标，相邻车道的静止车辆不再被误判为
    碰撞风险。
    """
    ego = msg.pose_gnss
    yaw = ego_yaw_rad(msg)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    ego_r = _circle_radius(msg.main_vehicle.length, msg.main_vehicle.width)
    if ego_speed_override is None:
        evx, evy = ego.vel_x, ego.vel_y
    else:
        evx = ego_speed_override * cos_y
        evy = ego_speed_override * sin_y
    horizon = (cfg.LEFT_TURN_COLLISION_HORIZON
               if horizon is None else horizon)

    best_ob, best_ttc = None, float("inf")
    for ob in msg.obstacles:
        if ob.type not in VEHICLE_TYPES:
            continue
        rx = ob.pos_x - ego.pos_x
        ry = ob.pos_y - ego.pos_y
        dist = math.hypot(rx, ry)
        # 只处理前方/侧方目标；正后方的追尾无法用刹车规避
        if rx * cos_y + ry * sin_y < -2.0:
            continue
        if dist > 60.0:             # 远处目标不参与预测
            continue

        if tight:
            r = (0.5 * msg.main_vehicle.width + 0.5 * ob.width
                 + 0.5 * cfg.LEFT_TURN_SAFETY_MARGIN)
        else:
            r = (ego_r + _circle_radius(ob.length, ob.width)
                 + cfg.LEFT_TURN_SAFETY_MARGIN)
        vx = ob.vel_x - evx        # 相对速度
        vy = ob.vel_y - evy
        vv = vx * vx + vy * vy
        if vv < 1e-4:
            continue               # 同速同向/都静止：交给跟车逻辑，不算碰撞

        # 最近接近点时间；小于 0 说明正在远离
        t_closest = -(rx * vx + ry * vy) / vv
        if t_closest < 0 or t_closest > horizon:
            continue
        d_min_sq = dist * dist - (rx * vx + ry * vy) ** 2 / vv
        if d_min_sq >= r * r:
            continue               # 最近点也不会碰上

        # 解 |r + v·t| = r_circle，取最早的正根
        b = rx * vx + ry * vy
        c = dist * dist - r * r
        disc = b * b - vv * c
        if disc < 0:
            continue
        ttc = (-b - math.sqrt(disc)) / vv
        ttc = max(0.0, ttc)
        if ttc < best_ttc:
            best_ob, best_ttc = ob, ttc
    return best_ob, best_ttc


# [通用] 停止线 | 任务：返回最近停止线点、距离与前进方向
def nearest_stop_line_info(static: SceneStaticData, pos: Vector3, yaw: float,
                           road_id: str | None = None,
                           lateral_tol: float | None = None,
                           forward_only: bool = False
                           ) -> tuple[float, float]:
    """返回 (到最近停止线点的距离, 该点相对车辆中心的纵向距离)。

    指定 road_id 时只考虑该道路的停止线，避免把路口横向道路的停止线
    当成自己的；该道路没有停止线时退回遍历全图。纵向距离 < 0 表示
    停止线已经在车后（此时不应再为红灯停车）。

    lateral_tol / forward_only 用于「绿灯禁行」：路口附近车道匹配会在
    相邻道路间跳变，road_id 跟着变会让停止线参考点从路口近侧一路跳到
    远侧，误把已越过的停止线当成前方停止线。改为只取本车道横向范围内、
    且位于车头前方的停止线点，参考点就固定了。
    """
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    roads = [r for r in static.roads if r.stop_line]
    if road_id is not None:
        own = [r for r in roads if r.id == road_id]
        if own:
            roads = own

    best_dist, best_forward = float("inf"), float("inf")
    for road in roads:
        for pt in road.stop_line:
            dx = pt.x - pos.x
            dy = pt.y - pos.y
            fwd = dx * cos_y + dy * sin_y
            if forward_only and fwd <= 0.0:
                continue
            if lateral_tol is not None:
                lat = -dx * sin_y + dy * cos_y
                if abs(lat) > lateral_tol:
                    continue
            d = math.hypot(dx, dy)
            if d < best_dist:
                best_dist = d
                best_forward = fwd
    return best_dist, best_forward


# [通用] 车道工具 | 任务：沿车道中心线取前瞻点（历史接口，当前未调用）
def lane_lookahead_point(pts, seg_idx: int, t: float, lookahead: float):
    """沿车道中心线向前取 lookahead 米处的点。"""
    ax, ay = pts[seg_idx]
    bx, by = pts[seg_idx + 1]
    seg_len = math.hypot(bx - ax, by - ay)
    remain = lookahead
    dist_to_end = seg_len * (1.0 - t)
    if seg_len > 1e-9 and dist_to_end >= remain:
        r = t + remain / seg_len
        return (ax + (bx - ax) * r, ay + (by - ay) * r)

    remain -= dist_to_end
    for i in range(seg_idx + 1, len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len > 1e-9 and seg_len >= remain:
            r = remain / seg_len
            return (ax + (bx - ax) * r, ay + (by - ay) * r)
        remain -= seg_len
    return pts[-1]


# [通用] 车道匹配 | 任务：按位置和航向匹配最近车道中心线
def nearest_lane_match(pos: Vector3, yaw: float, lanes):
    """找自车所在车道中心线。

    lanes 为 [(path_points[(x, y), ...], width, road_id, lane_id), ...]。
    返回 (pts, width, seg_idx, t, lateral_offset, road_id, lane_id) 或 None。

    只匹配与自车前进方向基本一致的车道，避免在路口/相邻道路上把横向或
    对向车道误当成本车道；距中心线超过 0.75 个车道宽时视为不在车道上。
    """
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    best = None
    best_d2 = float("inf")
    for pts, width, road_id, lane_id in lanes:
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy
            if l2 < 1e-9:
                continue
            seg_len = math.sqrt(l2)
            # 车道方向与自车航向夹角需小于约 45°
            if (dx * cos_y + dy * sin_y) / seg_len < 0.7:
                continue
            t = ((pos.x - ax) * dx + (pos.y - ay) * dy) / l2
            t = max(0.0, min(1.0, t))
            px = ax + t * dx
            py = ay + t * dy
            d2 = (pos.x - px) ** 2 + (pos.y - py) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best = (pts, width, i, t, math.sqrt(d2), road_id, lane_id)
    if best is None:
        return None
    if best[4] > best[1] * 0.75:
        return None
    return best


# [十字路口通行] 信号灯 | 任务：筛选与本车道路方向匹配的信号灯
def relevant_light(msg: SimCarMsg, pos: Vector3, yaw: float,
                   cfg: Config, ego_road_id: str | None = None,
                   require_road: bool = False,
                   max_dist: float | None = None,
                   state: TrafficLightState | None = None,
                   lateral_tol: float | None = None):
    """找「本车所在道路、前方、且在探测距离内」的交通灯。

    state 为 None 时返回任意状态，否则只返回该状态的灯。
    返回 TrafficLightInfo 或 None。require_road=True 时必须能确定自车
    所在道路，否则不认为有灯——避免把路口横向道路的灯误当成自己的。

    lateral_tol 不为 None 时改按横向距离筛选（忽略 road_id）：路口附近
    车道匹配会跳变，且场景里的灯可能挂在出口侧/对向道路名下，用 road_id
    匹配会永远找不到。
    """
    if require_road and ego_road_id is None:
        return None
    limit = cfg.LIGHT_DETECT_DIST if max_dist is None else max_dist
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    best, best_dist = None, float("inf")
    for group in msg.traffic_light_groups:
        for light in group.traffic_lights:
            if state is not None and light.straight_state != state:
                continue
            if require_road and light.road_id != ego_road_id:
                continue
            dx = light.position.x - pos.x
            dy = light.position.y - pos.y
            forward = dx * cos_y + dy * sin_y
            if forward <= 0:
                continue
            if lateral_tol is not None:
                lateral = -dx * sin_y + dy * cos_y
                if abs(lateral) > lateral_tol:
                    continue
            d = math.hypot(dx, dy)
            if d < limit and d < best_dist:
                best, best_dist = light, d
    return best


# [无保护左转] 备用路径 | 任务：三次 Bézier 生成推荐轨迹缺失时的左转路径
def cubic_bezier_path(p0, p1, p2, p3, steps: int = 36):
    """三次贝塞尔曲线采样点（无保护左转备用路径）。"""
    out = []
    for k in range(steps + 1):
        t = k / steps
        u = 1.0 - t
        x = (u * u * u * p0[0] + 3 * u * u * t * p1[0]
             + 3 * u * t * t * p2[0] + t * t * t * p3[0])
        y = (u * u * u * p0[1] + 3 * u * u * t * p1[1]
             + 3 * u * t * t * p2[1] + t * t * t * p3[1])
        out.append((x, y))
    return out


# [通用] 路径工具 | 任务：计算折线累计弧长
def path_arc_lengths(pts):
    """折线各采样点的累计弧长。"""
    lengths = [0.0]
    for i in range(1, len(pts)):
        lengths.append(lengths[-1] + math.hypot(
            pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
    return lengths


# ---------- 左侧车道超车辅助（移植自 controller5） ----------
# [左侧车道超车] 路径工具 | 任务：计算超车参考线累计弧长
def arc_lengths5(traj: list[Vector3]) -> list[float]:
    """Vector3 轨迹每个点的累计弧长。"""
    cum = [0.0]
    for i in range(1, len(traj)):
        cum.append(cum[-1] + math.hypot(
            traj[i].x - traj[i - 1].x, traj[i].y - traj[i - 1].y))
    return cum


# [无保护左转] 路径工具 | 任务：把归一化进度映射为平滑加减速曲线
def smootherstep01(t: float) -> float:
    """0~1 五次平滑过渡，两端一、二阶导为 0。"""
    t = max(0.0, min(1.0, t))
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


# ---------- 车辆变道辅助（移植自 li.py） ----------
# [车辆变道] 静态避障 | 任务：找出路径上的锥桶/水马/施工物等静态障碍
def find_static_blockers(
    msg: SimCarMsg, cfg: Config
) -> list[tuple]:
    """前方挡路的静态障碍（锥桶、水马、施工物、静止自行车）。

    返回 ``[(obstacle, forward, side)]``，按 forward 排序；side>0 表示
    在自车左侧。车辆变道题里这些障碍常在起步 10~24m 处，只检测车辆
    类型会完全忽略它们（移植自 li.py）。
    """
    static_types = {
        ObstacleType.STATIC,
        ObstacleType.ROAD_OBSTACLE,
        ObstacleType.BICYCLE_STATIC,
    }
    pos = ego_pos(msg)
    yaw = ego_yaw_rad(msg)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    result: list[tuple] = []
    for ob in msg.obstacles:
        if ob.type not in static_types:
            continue
        dx = float(ob.pos_x) - pos.x
        dy = float(ob.pos_y) - pos.y
        forward = dx * cos_y + dy * sin_y
        side = -dx * sin_y + dy * cos_y
        if forward < 0.0 or forward > cfg.STATIC_OBSTACLE_RANGE:
            continue
        if abs(side) > cfg.STATIC_OBSTACLE_SIDE:
            continue
        result.append((ob, forward, side))
    result.sort(key=lambda item: item[1])
    return result


# [车辆变道] 轨迹偏移 | 任务：把参考轨迹整体横向平移，生成绕障/变道参考线
def offset_trajectory_lateral(
    traj: list[Vector3], start_s: float, end_s: float,
    offset: float, ramp: float = 10.0,
) -> list[Vector3]:
    """把轨迹在 [start_s, end_s] 段沿左法向平滑偏移 offset 米。

    移植自 li.py 的 ``Path.offset_path``：两端各用 ``ramp`` 米按
    smoothstep 过渡，区内按 0.75m 重采样；offset>0 向左偏移。
    """
    if len(traj) < 2 or abs(offset) < 0.05:
        return traj
    cum = arc_lengths5(traj)
    total = cum[-1]
    if total < 1.0:
        return traj
    start = max(0.0, start_s - ramp)
    end = min(total, end_s + ramp)
    if end - start < 0.5:
        return traj

    # [车辆变道] 轨迹偏移 | 任务：按累计弧长在偏移参考线上插值取点
    def point_at(s: float) -> Vector3:
        if s <= 0.0:
            return traj[0]
        if s >= total:
            return traj[-1]
        for i in range(len(traj) - 1):
            if cum[i + 1] >= s:
                seg = cum[i + 1] - cum[i]
                if seg < 1e-9:
                    return traj[i + 1]
                r = (s - cum[i]) / seg
                a, b = traj[i], traj[i + 1]
                return Vector3(a.x + (b.x - a.x) * r,
                               a.y + (b.y - a.y) * r, a.z)
        return traj[-1]

    # [车辆变道] 轨迹偏移 | 任务：取偏移参考线在给定弧长处的切向角
    def heading_at(s: float) -> float:
        p0 = point_at(max(0.0, s - 0.5))
        p1 = point_at(min(total, s + 0.5))
        if abs(p1.x - p0.x) < 1e-9 and abs(p1.y - p0.y) < 1e-9:
            return 0.0
        return math.atan2(p1.y - p0.y, p1.x - p0.x)

    samples: list[tuple[float, float, float, float]] = []
    for i, p in enumerate(traj):
        if cum[i] < start - 1e-6 or cum[i] > end + 1e-6:
            samples.append((cum[i], p.x, p.y, p.z))
    count = max(1, int(math.ceil((end - start) / 0.75)))
    for k in range(count + 1):
        s = start + (end - start) * k / count
        if s <= start_s - ramp:
            weight = 0.0
        elif s < start_s:
            u = clamp((s - (start_s - ramp)) / max(ramp, 1e-6), 0.0, 1.0)
            weight = u * u * (3.0 - 2.0 * u)
        elif s <= end_s:
            weight = 1.0
        else:
            u = clamp(((end_s + ramp) - s) / max(ramp, 1e-6), 0.0, 1.0)
            weight = u * u * (3.0 - 2.0 * u)
        p = point_at(s)
        heading = heading_at(s)
        nx, ny = -math.sin(heading), math.cos(heading)
        samples.append((
            s,
            p.x + nx * offset * weight,
            p.y + ny * offset * weight,
            p.z,
        ))
    samples.sort(key=lambda item: item[0])
    return [Vector3(x, y, z) for _, x, y, z in samples]


# ---------- 复杂路况超车辅助（移植自 li.py） ----------
# [复杂路况超车] 前车数据 | 任务：描述投影到自车路径上的前车及其间距
class LiLead:
    """li.py 跟车/超车使用的前车信息。"""

    __slots__ = ("obstacle", "ds", "d", "gap", "speed")

    # [复杂路况超车] 前车数据 | 任务：记录前车障碍物、弧长、横向偏移与间距
    def __init__(self, obstacle, ds: float, d: float, gap: float,
                 speed: float):
        self.obstacle = obstacle
        self.ds = ds          # 沿参考航向的前向距离 m
        self.d = d            # 横向距离，左正右负 m
        self.gap = gap        # 中心点间距 m
        self.speed = speed    # 前车速度 m/s


# [复杂路况超车] 安全速度 | 任务：按跟车间距和减速度计算接近限速
def li_approach_speed(distance: float, decel: float,
                      floor: float = 0.0) -> float:
    """按 v=sqrt(2·a·d) 计算能在距离内停住的速度上限（li.py）。"""
    return max(floor, math.sqrt(2.0 * max(decel, 0.1) * max(distance, 0.0)))


# [复杂路况超车] 前车搜索 | 任务：在推荐轨迹上找同路径前车与行人
def find_li_leads(msg: SimCarMsg, cfg: Config,
                  ref_yaw: float | None = None,
                  route: list[Vector3] | None = None,
                  cum: list[float] | None = None,
                  ego_s: float | None = None,
                  ego_d: float = 0.0) -> list[LiLead]:
    """找正前方同车道车辆（移植自 li.py find_leads）。

    优先用道路弧长坐标（route/cum/ego_s/ego_d）判断「前方 / 同车道」：
    弯道上按车头方向的直线投影会把同车道前车算到侧向，导致漏检或
    误判；没有路线数据时退回按参考航向的直线投影。

    ref_yaw 用静态路线切线（车道方向）时，车头偏摆也不会把正前方
    前车算到侧向。
    """
    x0 = float(msg.pose_gnss.pos_x)
    y0 = float(msg.pose_gnss.pos_y)
    use_route = (route is not None and cum is not None
                 and ego_s is not None and len(route) >= 2)
    if not use_route:
        yaw = ego_yaw_rad(msg) if ref_yaw is None else ref_yaw
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    leads: list[LiLead] = []
    for ob in msg.obstacles:
        if ob.type not in VEHICLE_TYPES and ob.type != ObstacleType.DYNAMIC:
            continue
        dx = float(ob.pos_x) - x0
        dy = float(ob.pos_y) - y0
        if use_route:
            os_, od_ = project_signed_on_polyline(
                route, cum,
                Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
            forward = os_ - ego_s
            side = od_ - ego_d
        else:
            forward = dx * cos_y + dy * sin_y
            side = -dx * sin_y + dy * cos_y
        if forward < 0.2 or forward > cfg.LI_FOLLOW_HORIZON:
            continue
        if abs(side) > cfg.LI_FOLLOW_LATERAL:
            continue
        raw_speed = math.hypot(float(ob.vel_x), float(ob.vel_y))
        # 障碍速度偶发跳变，这种数据不可信，不能拿来做速度前馈
        if raw_speed > cfg.LI_OVERTAKE_MAX_SPEED + 5.0:
            continue
        leads.append(LiLead(ob, forward, side,
                            math.hypot(dx, dy), raw_speed))
    leads.sort(key=lambda item: item.ds)
    return leads


# [复杂路况超车] 轨迹投影 | 任务：把点投影到折线并返回有符号弧长
def project_signed_on_polyline(traj: list[Vector3], cum: list[float],
                               point: Vector3) -> tuple[float, float]:
    """点投影到折线，返回 (弧长 s, 带符号横向 d)；d 左正右负。"""
    if len(traj) < 2:
        return 0.0, 0.0
    i, t, _, cross, _ = closest_segment_projection(traj, point)
    i = min(i, len(cum) - 2)
    s = cum[i] + t * (cum[i + 1] - cum[i])
    return s, cross


# [复杂路况超车] 横向误差 | 任务：计算相对参考路径的横向偏差
def cross_track_error(traj: list[Vector3],
                      pos: Vector3) -> tuple[float, int]:
    """自车相对轨迹的带符号横向偏差（正值=轨迹左侧）及最近点下标。"""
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


# [复杂路况超车] 轨迹投影 | 任务：返回自车在推荐轨迹上的弧长与横向误差
def project_on_trajectory(traj: list[Vector3], cum: list[float],
                          p: Vector3) -> tuple[float, float]:
    """把点投影到轨迹折线，返回 (最近点弧长, 横向距离)。"""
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


# [左侧车道超车] 横向控制 | 任务：曲率式纯追踪 κ=2·sin(-e)/d，按车速自适应当前视距离
def steering_control5(pos: Vector3, yaw: float, speed: float,
                      trajectory: list[Vector3], cfg: Config,
                      steer_gain: float | None = None,
                      lookahead: float | None = None) -> float:
    """曲率式纯追踪（controller5）：κ = gain·2·sin(-e)/d。"""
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
        arc += math.hypot(
            trajectory[i + 1].x - trajectory[i].x,
            trajectory[i + 1].y - trajectory[i].y,
        )
        if arc >= lookahead:
            target = trajectory[i + 1]
            reached_end = False
            break
    if reached_end and len(trajectory) >= 2:
        remain = max(lookahead - arc, 0.0)
        a = b = trajectory[-1]
        dx = dy = 0.0
        for k in range(len(trajectory) - 1, 0, -1):
            a, b = trajectory[k - 1], trajectory[k]
            dx, dy = b.x - a.x, b.y - a.y
            if math.hypot(dx, dy) > 1e-6:
                break
        n = math.hypot(dx, dy)
        if n > 1e-6:
            target = Vector3(
                b.x + dx / n * remain, b.y + dy / n * remain, b.z,
            )
    dx = target.x - pos.x
    dy = target.y - pos.y
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return 0.0
    err = norm_angle(math.atan2(dy, dx) - yaw)
    if abs(err) > math.pi / 2:
        return -1.0 if err > 0 else 1.0
    gain = cfg.PP_STEERING_GAIN if steer_gain is None else steer_gain
    steering = gain * 2.0 * math.sin(-err) / dist
    return max(-1.0, min(1.0, steering))


# [左侧车道超车] 纵向控制 | 任务：无前馈精确速度环 P 控制
def tracking_speed_control5(current: float, target: float,
                            cfg: Config) -> tuple[float, float]:
    """精确速度环（超车控制器接口）：直接复用通用实现，行为完全一致。"""
    return tracking_speed_control(current, target, cfg)


# [泊车] 路径校核 | 任务：计算折线最大曲率，用于倒车路径可行性筛选
def polyline_max_curvature(pts, closed: bool = False) -> float:
    """折线的最大曲率 1/m（三点外接圆曲率）。"""
    n = len(pts)
    if n < 3:
        return 0.0
    kmax = 0.0
    rng = range(n) if closed else range(1, n - 1)
    for i in rng:
        ax, ay = pts[i - 1]
        bx, by = pts[i]
        cx, cy = pts[(i + 1) % n]
        ab = math.hypot(bx - ax, by - ay)
        bc = math.hypot(cx - bx, cy - by)
        ca = math.hypot(ax - cx, ay - cy)
        if min(ab, bc, ca) < 1e-6:
            continue
        cross = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
        k = 2.0 * cross / (ab * bc * ca)
        kmax = max(kmax, k)
    return kmax


# [泊车] 路径投影 | 任务：返回点在路径上的最近弧长 s 与距离
def closest_s_on_path(pts, lengths, pos):
    """点在路径上的最近点弧长 s 及距离。"""
    best_s, best_d2 = 0.0, float("inf")
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        if l2 < 1e-9:
            continue
        t = ((pos.x - ax) * dx + (pos.y - ay) * dy) / l2
        t = max(0.0, min(1.0, t))
        px, py = ax + t * dx, ay + t * dy
        d2 = (pos.x - px) ** 2 + (pos.y - py) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_s = lengths[i] + t * math.sqrt(l2)
    return best_s, math.sqrt(best_d2)


# [泊车] 路径取点 | 任务：按累计弧长在折线路径上插值取点
def point_at_s(pts, lengths, s):
    """按累计弧长取路径上的点。"""
    if s <= 0.0:
        return pts[0]
    if s >= lengths[-1]:
        return pts[-1]
    for i in range(len(lengths) - 1):
        if lengths[i + 1] >= s:
            seg = lengths[i + 1] - lengths[i]
            if seg < 1e-9:
                return pts[i + 1]
            r = (s - lengths[i]) / seg
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            return (ax + (bx - ax) * r, ay + (by - ay) * r)
    return pts[-1]


# [通用] 禁压线类型 | 任务：定义参与压线判定的实线/边线类别
FORBIDDEN_LINE_TYPES = {
    LineType.SOLID_LINE,   # 单实线 / 双黄实线
    LineType.SIDE_LINE,    # 道路边沿线
    LineType.MIDDLE_LINE,  # 中线（含双黄线）
}


# [泊车] 几何工具 | 任务：点到线段的平方距离
def point_segment_distance_sq(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    """点到线段的距离平方。"""
    return point_segment_closest(px, py, ax, ay, bx, by)[0]


# [泊车] 几何工具 | 任务：求点到线段的最近点
def point_segment_closest(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> tuple[float, float, float]:
    """点到线段的最近点，返回 ``(距离平方, 最近点x, 最近点y)``。"""
    dx, dy = bx - ax, by - ay
    seg2 = dx * dx + dy * dy
    if seg2 <= 1e-12:
        return (px - ax) ** 2 + (py - ay) ** 2, ax, ay
    t = ((px - ax) * dx + (py - ay) * dy) / seg2
    t = clamp(t, 0.0, 1.0)
    qx, qy = ax + t * dx, ay + t * dy
    return (px - qx) ** 2 + (py - qy) ** 2, qx, qy


# [泊车] 车身矩形 | 任务：按中心位姿和半长半宽计算车身四角
def rect_corners(cx: float, cy: float, hx: float, hy: float,
                 half_len: float, half_wid: float):
    """返回以 (cx,cy) 为中心、朝向 (hx,hy) 的矩形四个角点。"""
    # 右法向
    nx, ny = -hy, hx
    out = []
    for sl in (-1.0, 1.0):
        for sw in (-1.0, 1.0):
            out.append((
                cx + hx * sl * half_len + nx * sw * half_wid,
                cy + hy * sl * half_len + ny * sw * half_wid,
            ))
    return out


# ---------- 通用/异形泊车辅助（移植自 controller1） ----------
# [泊车] 车位感知 | 任务：从场景数据读取可用停车位
def parking_slots(msg: SimCarMsg):
    """当前帧可用的停车位（ObstacleType.PARKING_SLOT）。"""
    return [ob for ob in msg.obstacles if ob.type == ObstacleType.PARKING_SLOT]


# [泊车] 路径投影 | 任务：把点投影到折线并返回参数化坐标
def polyline_project(point, pts):
    """把点投影到折线上。

    返回 (px, py, seg_idx, t, dist, dir_x, dir_y) 或 None。
    dir_x/dir_y 为投影所在线段的方向单位向量。
    """
    best, best_d2 = None, float("inf")
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        if l2 < 1e-9:
            continue
        t = ((point[0] - ax) * dx + (point[1] - ay) * dy) / l2
        t = max(0.0, min(1.0, t))
        px, py = ax + t * dx, ay + t * dy
        d2 = (point[0] - px) ** 2 + (point[1] - py) ** 2
        if d2 < best_d2:
            best_d2 = d2
            seg_len = math.sqrt(l2)
            best = (px, py, i, t, math.sqrt(d2),
                    dx / seg_len, dy / seg_len)
    return best


# [泊车] 碰撞检测 | 任务：点到车身矩形的距离
def point_rect_distance(point, cx: float, cy: float, hx: float, hy: float,
                        half_len: float, half_wid: float) -> float:
    """点到矩形的最近距离（点在矩形内时为 0）。"""
    dx, dy = point[0] - cx, point[1] - cy
    along = dx * hx + dy * hy
    lat = -dx * hy + dy * hx
    ex = max(abs(along) - half_len, 0.0)
    ey = max(abs(lat) - half_wid, 0.0)
    return math.hypot(ex, ey)


# [泊车] 碰撞检测 | 任务：两个车身矩形之间的最近距离
def rect_distance(c1, h1, half_len1: float, half_wid1: float,
                  c2, h2, half_len2: float, half_wid2: float) -> float:
    """两个（凸）矩形之间的最近距离；相交时返回 0。

    互不相交时，最近距离等于「一个矩形的角点到另一个矩形」的最近距离，
    因此取 8 个角点的最小值即可。
    """
    corners1 = rect_corners(c1[0], c1[1], h1[0], h1[1],
                            half_len1, half_wid1)
    corners2 = rect_corners(c2[0], c2[1], h2[0], h2[1],
                            half_len2, half_wid2)
    best = float("inf")
    for p in corners1:
        best = min(best, point_rect_distance(
            p, c2[0], c2[1], h2[0], h2[1], half_len2, half_wid2))
        if best <= 0.0:
            return 0.0
    for p in corners2:
        best = min(best, point_rect_distance(
            p, c1[0], c1[1], h1[0], h1[1], half_len1, half_wid1))
        if best <= 0.0:
            return 0.0
    return best


# [通用] 车道线匹配 | 任务：按位置和航向匹配最近车道边界线
def nearest_border_match(pos: Vector3, yaw: float, borders,
                         max_dist: float = 8.0):
    """找自车附近、与行驶方向基本一致的实线边界（如中间黄实线）。

    borders 为折线列表 [[(x, y), ...], ...]（来自 LaneInfo.left_border /
    right_border 中类型为道路中线或实线的边界）。

    返回 (pts, seg_idx, t, signed_side, border_yaw) 或 None。
    signed_side 以「与自车航向同向」的线段方向计算：
        正值 = 自车在线段左侧；负值 = 自车在线段右侧。
    border_yaw 为线段航向角（rad，已统一到自车行驶方向）。
    """
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    best = None
    best_d = float("inf")
    for pts in borders:
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            ox, oy = bx - ax, by - ay
            seg_len = math.hypot(ox, oy)
            if seg_len < 1e-6:
                continue
            dot = (ox * cos_y + oy * sin_y) / seg_len
            if abs(dot) < 0.7:
                continue
            t = ((pos.x - ax) * ox + (pos.y - ay) * oy) / (seg_len * seg_len)
            t = max(0.0, min(1.0, t))
            px = ax + t * ox
            py = ay + t * oy
            d = math.hypot(pos.x - px, pos.y - py)
            if d < best_d:
                dx, dy = (ox, oy) if dot >= 0.0 else (-ox, -oy)
                # 左法向 (-dy, dx)：正值表示自车在线的左侧
                side = (-dy * (pos.x - px) + dx * (pos.y - py)) / seg_len
                best_d = d
                best = (pts, i, t, side, math.atan2(dy, dx))
    if best is None or best_d > max_dist:
        return None
    return best


# [通用] 禁压线索引 | 任务：网格索引单实线/双黄线/边线，实时查询车身边缘余量
class LineIndex:
    """禁压线线段的空间网格索引。

    只索引单实线、道路边沿线、中线；虚线/停止线/斑马线不限制。
    用网格把每帧的最近线查询限制在自车附近，避免遍历整张地图。
    """

    # [通用] 禁压线索引 | 任务：抽取单实线/双黄线/边线段并建立空间网格
    def __init__(self, static: SceneStaticData | None, cell_size: float = 8.0):
        self.cell_size = max(1.0, cell_size)
        self.segments: list[tuple[float, float, float, float]] = []
        self.grid: dict[tuple[int, int], list[int]] = {}
        if static is None:
            return

        seen: set[tuple[float, float, float, float]] = set()
        for road in static.roads:
            for lane in road.lanes:
                for border in (lane.left_border, lane.right_border):
                    if border.type not in FORBIDDEN_LINE_TYPES:
                        continue
                    pts = border.path_points
                    for a, b in zip(pts, pts[1:]):
                        key = (round(a.x, 2), round(a.y, 2),
                               round(b.x, 2), round(b.y, 2))
                        rev = (key[2], key[3], key[0], key[1])
                        if key in seen or rev in seen:
                            continue
                        seen.add(key)
                        idx = len(self.segments)
                        self.segments.append((a.x, a.y, b.x, b.y))
                        self._insert(idx, a.x, a.y, b.x, b.y)

    # [通用] 禁压线索引 | 任务：把线段登记到覆盖的所有网格单元
    def _insert(self, idx: int, ax: float, ay: float, bx: float, by: float):
        cs = self.cell_size
        x0 = int(math.floor(min(ax, bx) / cs))
        x1 = int(math.floor(max(ax, bx) / cs))
        y0 = int(math.floor(min(ay, by) / cs))
        y1 = int(math.floor(max(ay, by) / cs))
        for gx in range(x0, x1 + 1):
            for gy in range(y0, y1 + 1):
                self.grid.setdefault((gx, gy), []).append(idx)

    # [通用] 禁压线索引 | 任务：查询最近禁压线段，返回距离与最近点
    def nearest_with_point(
        self, pos: Vector3, max_dist: float = 12.0
    ) -> tuple[float, float, float]:
        """返回 ``(最近距离, 最近点x, 最近点y)``；附近没有线时距离为 inf。"""
        if not self.segments:
            return float("inf"), pos.x, pos.y

        cs = self.cell_size
        r = max(1, int(math.ceil(max_dist / cs)))
        gx0 = int(math.floor(pos.x / cs))
        gy0 = int(math.floor(pos.y / cs))
        best_d2 = float("inf")
        best_qx, best_qy = pos.x, pos.y
        seen: set[int] = set()
        for gx in range(gx0 - r, gx0 + r + 1):
            for gy in range(gy0 - r, gy0 + r + 1):
                for idx in self.grid.get((gx, gy), ()):
                    if idx in seen:
                        continue
                    seen.add(idx)
                    ax, ay, bx, by = self.segments[idx]
                    d2, qx, qy = point_segment_closest(
                        pos.x, pos.y, ax, ay, bx, by
                    )
                    if d2 < best_d2:
                        best_d2 = d2
                        best_qx, best_qy = qx, qy
        if best_d2 == float("inf"):
            return float("inf"), pos.x, pos.y
        return math.sqrt(best_d2), best_qx, best_qy

    # [通用] 禁压线索引 | 任务：返回自车到最近禁压线线段的距离
    def nearest(self, pos: Vector3, max_dist: float = 12.0) -> float:
        """返回自车中心到最近禁压线线段的距离；附近没有线时返回 inf。"""
        return self.nearest_with_point(pos, max_dist)[0]


# [通用] 信号灯 | 任务：返回前方可能要求停车的红灯/黄灯
def relevant_red_light(msg: SimCarMsg, pos: Vector3, yaw: float,
                       cfg: Config):
    """找「前方、且在减速距离内、直行为红灯」的交通灯。返回 TrafficLightInfo 或 None。

    TODO: 当前简化成按距离判断，未精确匹配自车所在 road_id / 车道。路口题需
          结合道路拓扑，把红灯关联到自车即将进入的方向。
    """
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    best, best_dist = None, float("inf")
    for group in msg.traffic_light_groups:
        for light in group.traffic_lights:
            if light.straight_state != TrafficLightState.RED:
                continue
            dx = light.position.x - pos.x
            dy = light.position.y - pos.y
            forward = dx * cos_y + dy * sin_y
            if forward <= 0:
                continue
            d = math.hypot(dx, dy)
            if d < cfg.LIGHT_STOP_DIST and d < best_dist:
                best, best_dist = light, d
    return best


# [绿灯禁行] 出口检测 | 任务：判断路口出口是否被排队车辆阻塞
def downstream_blocked(msg: SimCarMsg, pos: Vector3, yaw: float,
                       stop_line_front_dist: float, half_len: float,
                       cfg: Config) -> bool:
    """判断路口出口（停止线之后）是否被静止/低速车辆占用。

    绿灯禁行场景要求：绿灯状态下驶入路口但不能造成路口阻塞，因此只在
    出口有足够空间时才驶入。这里沿自车航向把障碍物投影到纵向/横向：

        past = 障碍物纵向距离 - (车头到停止线 + 半车长)   # 相对停止线
        lateral = |障碍物相对自车的横向偏移|

    past 在 [0, GREEN_HOLD_DIST] 内且横向在自车路径上、速度低于
    GREEN_HOLD_SPEED 的车辆即视为阻塞。横向道路上的车会被 lateral
    过滤掉；场景为直行通过路口，所以用自车航向近似出口方向。
    """
    if not math.isfinite(stop_line_front_dist):
        return False
    stop_line_ahead = stop_line_front_dist + half_len  # 车辆中心 → 停止线
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    for ob in msg.obstacles:
        # 只统计车辆：路边静态物（标线/路障等）不会像排队车那样驶离，
        # 若也算作阻塞会永远等下去。
        if ob.type not in VEHICLE_TYPES:
            continue
        dx = ob.pos_x - pos.x
        dy = ob.pos_y - pos.y
        forward = dx * cos_y + dy * sin_y
        past = forward - stop_line_ahead
        if past < 0.0 or past > cfg.GREEN_HOLD_DIST:
            continue
        lateral = abs(-dx * sin_y + dy * cos_y)
        if lateral > cfg.GREEN_HOLD_LATERAL:
            continue
        if math.hypot(ob.vel_x, ob.vel_y) > cfg.GREEN_HOLD_SPEED:
            continue
        return True
    return False


# ============================ 控制器 ============================
# [泊车] 障碍物类型 | 任务：定义泊车碰撞检测需要纳入的车辆/静态/动态障碍物
PARK_VEHICLE_TYPES = {
    ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
    ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
    ObstacleType.DYNAMIC, ObstacleType.STATIC, ObstacleType.ROAD_OBSTACLE,
}


# [通用] 横向控制（历史版本）| 任务：与 steering_control5 等价的曲率纯追踪
def steering_control7(pos: Vector3, yaw: float, speed: float,
                     trajectory: list[Vector3], cfg: Config,
                     steer_gain: float | None = None,
                     lookahead: float | None = None) -> float:
    """曲率纯追踪（historical 接口）：与 steering_control5 完全等价。

    保留该名字供旧调用点使用，避免两处曲率纯追踪实现各自漂移。
    """
    return steering_control5(pos, yaw, speed, trajectory, cfg,
                             steer_gain=steer_gain, lookahead=lookahead)


# [通用] 加速度保护 | 任务：把常规刹车行程限制在 |a|≤MAX_ACCEL 对应范围内
def limit_brake(brake: float, cfg: Config) -> float:
    """把常规刹车行程限制在 |a| ≤ MAX_ACCEL 对应的范围内。

    评分规则：每个场景元素「加速度绝对值不超过 5 m/s²」加 10 分。常规跟踪
    用这个上限保加分；碰撞/刹不住的安全兜底分支仍然直接用满刹，不经过这里。
    A_FULL_BRAKE 是满刹对应的减速度估计（7.5 m/s²），满刹行程 ≈ 0.67。
    """
    return min(brake, cfg.MAX_ACCEL / cfg.A_FULL_BRAKE)


# [通用] 纵向控制 | 任务：无前馈精确速度环，带 |a|≤5 刹车限幅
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


# [泊车] 车位工具 | 任务：取车位中心点
def parking_slot_center(slot) -> Vector3:
    """车位中心点。"""
    return Vector3(slot.pos_x, slot.pos_y, 0.0)


# [泊车] 车位工具 | 任务：判断点是否落在车位范围内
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


# [泊车] 车位筛选 | 任务：过滤被占用/超距的车位，返回可用车位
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


# [泊车] 后车感知 | 任务：倒车时搜索正后方同车道车辆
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


# [泊车] 碰撞检测 | 任务：计算矩形在指定方向上的半投影长度
def _rect_half_proj(yaw: float, length: float, width: float,
                    ax: float, ay: float) -> float:
    """矩形在方向 (ax, ay) 上的半投影长度。"""
    return (abs(math.cos(yaw) * ax + math.sin(yaw) * ay) * length / 2.0
            + abs(-math.sin(yaw) * ax + math.cos(yaw) * ay) * width / 2.0)


# [泊车] 碰撞检测 | 任务：两个有向包围盒（OBB）之间的间距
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


# [泊车] 轨迹取点 | 任务：按弧长从指定下标取泊车轨迹前瞻点
def trajectory_lookahead_point(traj: list[Vector3], idx: int,
                               lookahead: float) -> Vector3:
    """轨迹上从 idx 沿弧长前进 lookahead 米处的点（到末端则返回末端）。"""
    arc = 0.0
    for i in range(max(0, idx), len(traj) - 1):
        arc += distance_2d(traj[i], traj[i + 1])
        if arc >= lookahead:
            return traj[i + 1]
    return traj[-1]


# [总控] 场景状态机 | 任务：每帧识别场景类别并分派到 27 个赛题控制器
class SingleCarController:
    # [总控] 初始化 | 任务：建立全部场景的锁存状态、遥测统计与自适应踏板限幅
    def __init__(self, cfg: Config | None = None):
        self.cfg = cfg or Config()
        self.state = DriveState.CRUISE
        self.scene_kind = SceneKind.DRIVE
        self._static: SceneStaticData | None = None
        # 十字路口/无保护左转：li.py 路口管线（init_scene 时创建）
        self._li_intersection: LiIntersectionController | None = None
        self._stop_enter_used = 0.0     # 进入 STOP 态时的场景已用时间
        self._log_counter = 0

        # U 型弯纵向/横向状态
        self._last_time: float | None = None
        self._last_speed: float | None = None
        self._dt = 1.0 / 30.0
        self._accel_f = 0.0             # 滤波后的纵向加速度估计
        self._a_raw = 0.0               # 最近一帧的原始加速度估计
        self._target_speed_f: float | None = None
        self._steer_f = 0.0
        self._steer_cmd = 0.0
        self._last_target_speed = 0.0
        self._last_cross_track = 0.0
        # 车辆直线速度曲线：进入减速段后锁存，到点后锁存保持
        self._straight_braking = False
        self._straight_done = False
        # 车辆停止场景：到停止线/前车后方并停稳后锁存保持，避免末端
        # 因 a_req 变小而再次起步
        self._stop_hold = False
        self._saw_stop = False
        # 车辆停止场景的实测加速度自适应踏板上限（从很小值起步，
        # 命令顶到上限才缓慢放大，实测 |a|>4 立即收缩）
        self._stop_throttle_cap = 0.0005
        self._stop_brake_cap = 0.005
        # 车辆停止场景的踏板→加速度增益估计（m/s² 每单位踏板）。
        # 日志实测这个仿真低油门响应约 200~300，先按 50 保守起步，
        # 再用「实测加速度/踏板」快速修正，把实际 |a| 卡在 3.5m/s²。
        self._stop_last_throttle = 0.0
        self._stop_last_brake = 0.0
        self._stop_throttle_gain = 300.0
        self._stop_brake_gain = 50.0

        # 车辆紧急停止：前车减速度前馈（前车一减速，自车同步制动）
        self._emergency_front_speed = 0.0
        self._emergency_front_time = -1.0
        self._emergency_front_decel = 0.0

        # 车辆跟随场景：限速后的目标速度 + 自适应油门/刹车限幅。
        # 该仿真低油门响应很强（实测油门 0.003 就能到 3~4m/s²），
        # 所以跟车也像停车场景一样从极小踏板起步，实测安全后再放大。
        self._follow_target_f: float | None = None
        self._follow_throttle_cap = 0.0002
        self._follow_brake_cap = 0.02
        self._follow_last_throttle = 0.0
        self._follow_used_time = 0.0

        # 自适应油门/刹车上限：从很小值起步，根据实测加速度慢慢放大/收缩
        self._throttle_cap = self.cfg.U_TURN_START_THROTTLE
        self._brake_cap = self.cfg.U_TURN_START_BRAKE

        # 禁压线安全层
        self._line_index: LineIndex | None = None
        self._min_line_clearance = float("inf")
        self._min_body_margin = float("inf")
        self._last_line_clearance = float("inf")
        self._last_body_margin = float("inf")

        # 限速行驶状态
        self._saw_speed_limit = False
        self._control_limit_kmh = self.cfg.SPEED_LIMIT_DEFAULT_KMH
        self._scoring_limit_kmh = self.cfg.SPEED_LIMIT_DEFAULT_KMH
        self._last_limit_kmh = self.cfg.SPEED_LIMIT_DEFAULT_KMH
        self._last_sign_id: int | None = None
        self._max_over_limit_kmh = 0.0

        # 车辆变道（移植自 li.py）：锁存式静态避让状态
        self._static_avoid_dir = 0.0
        self._static_avoid_scale = 0.0
        self._static_avoid_last = 0.0
        # 复杂路况超车（移植自 li.py 的 OVERTAKE 分支）状态
        self._li_ot_active = False
        self._li_ot_scale = 0.0
        self._li_ot_last = 0.0
        self._li_ot_waiting = False
        self._li_ot_ramp = self.cfg.LI_OVERTAKE_RAMP
        self._li_ot_speed_cap = self.cfg.LI_OVERTAKE_SPEED
        self._li_ot_clear_gap = self.cfg.LI_OVERTAKE_CLEAR_GAP
        self._li_ot_route_start = 0.0
        self._li_ot_route_end = 0.0
        self._li_log_t = -1e9
        self._li_block_reason = "idle"
        self._li_gap_f: float | None = None
        self._li_lead_speed_f: float | None = None
        self._li_gap_raw: float | None = None
        self._li_gap_raw_t: float | None = None
        # 环岛 / 超车状态
        self._saw_roundabout = False
        self._saw_overtake = False
        self._saw_auxiliary = False
        self._saw_merge = False
        self._saw_cutout = False
        self._cutout_max_over_kmh = 0.0
        self._saw_hill_park = False
        self._overtake_stop_at_end = True

        # 车辆汇入状态
        self._merge_start_road_id: str | None = None
        self._merge_end_road_id: str | None = None
        self._merge_joined = False          # 是否已驶入目标道路
        self._merge_min_front_gap = float("inf")
        self._merge_max_over_kmh = 0.0
        self._last_used_time = 0.0

        # 上下坡驻车状态
        self._hill_hold_start: float | None = None
        self._hill_hold_pos: Vector3 | None = None
        self._hill_hold_time = 0.0
        self._hill_stop_distance = float("inf")
        self._hill_stopped = False
        # 起步变道（仅当驻车点在相邻同向虚线车道时启用）
        self._hill_lane_planned = False
        self._hill_lane_offset: float | None = None
        self._hill_lane_s0 = 0.0

        # 垂直车道泊车状态
        self._saw_vertical_park = False
        # 垂直泊车评分遥测（controller6 流程 _control_park_vertical 使用）
        self._park_hold_start: float | None = None
        self._park_hold_time = 0.0
        self._park_stop_distance = float("inf")
        self._park_stopped = False
        self._park_stop_heading_err = float("inf")
        self._park_stop_lateral_err = float("inf")
        self._park_stop_along_err = float("inf")
        self._park_lateral_tol = self.cfg.VERTICAL_PARK_LATERAL_TOL
        self._park_min_obstacle = float("inf")
        self._park_min_clearance = float("inf")
        self._park_min_left_clearance = float("inf")
        self._park_max_reverse_speed = 0.0
        self._park_max_pos_accel = 0.0
        # 旧 _vp_* 垂直实现的状态（已停用，仅保留定义供参考）
        self._vp_hold_start: float | None = None
        self._vp_hold_time = 0.0
        self._vp_stop_distance = float("inf")
        self._vp_stopped = False
        self._vp_heading_error = float("inf")
        self._vp_lateral_error = float("inf")
        self._vp_lateral_tol = self.cfg.VERTICAL_PARK_LATERAL_TOL
        self._vp_min_obstacle_distance = float("inf")
        self._vp_min_clearance = float("inf")
        self._vp_start_pos: Vector3 | None = None
        self._vp_start_yaw = 0.0
        self._vp_phase = "FWD"
        self._vp_rev_path: list[Vector3] = []
        self._vp_rear_path: list[tuple[float, float]] = []
        self._vp_rear_len: list[float] = []
        self._vp_rev_target_f: float | None = None
        self._vp_adjust_count = 0
        self._vp_adjust_fwd_time = 0.0
        self._vp_adjust_start_dc = float("inf")
        self._vp_stuck_time = 0.0
        # 垂直泊车几何规划结果（按赛题示意图一次性规划）
        self._vp_planned = False
        self._vp_C: Vector3 | None = None
        self._vp_D: Vector3 | None = None
        self._vp_into: Vector3 | None = None
        self._vp_A0: Vector3 | None = None
        self._vp_S: Vector3 | None = None
        self._vp_slot = None
        self._vp_ego_len = 4.5
        self._vp_ego_wid = 1.8
        self._vp_R = 0.0
        self._vp_depth = 0.0
        self._vp_final_yaw = 0.0
        self._vp_best_dist = float("inf")
        self._vp_lane_offset = 0.0
        self._vp_left_line_pts: list[tuple[float, float]] = []
        self._vp_left_clearance = float("inf")
        self._vp_max_reverse_speed = 0.0
        self._vp_max_pos_accel = 0.0
        self._vp_log_t = -1e9

        # 平行车道泊车状态
        self._saw_parallel_park = False
        self._saw_slope_park = False
        self._reset_pp_state()

        # 丁字路口状态
        self._saw_t_junction = False
        self._junctions: list[Vector3] = []
        self._tj_conflict = False
        self._tj_yielded = False
        self._tj_min_other_distance = float("inf")
        self._tj_min_junction_distance = float("inf")

        # 十字路口状态
        self._saw_crossroads = False
        # 无保护左转（复用十字路口信号/停止线统计）
        self._saw_unprotected_left = False
        self._left_red_detected = False
        self._left_committed = False
        self._left_log_t = -1e9
        # 有行人右转
        self._saw_ped_right = False
        self._right_red_detected = False
        self._right_committed = False
        self._right_ped_min_distance = float("inf")
        self._right_ped_yielded = False
        self._right_ped_waiting = False
        self._right_clear_hold = 0.0
        self._right_end_stopped = False
        self._right_end_stopping = False
        self._right_stop_reason = ""
        self._right_log_t = -1e9
        self._lane_road_ids: dict[str, str] = {}
        self._cross_signal_state = None
        # 进入路口前锁存的信号灯（防止接近停止线时切到别的方向的灯）
        self._cross_signal_latch = None
        self._cross_red_stops = 0
        self._cross_red_stopped = False
        self._cross_red_violation = False
        self._cross_red_violation_speed = 0.0
        # 闯红灯按「车头越过停止线瞬间」的灯态/车速判定：
        # 记录越线快照，越线后灯态变化不再影响本次判定。
        self._line_cross_light_id = ""
        self._line_cross_state = None
        self._line_cross_speed = 0.0
        self._line_cross_time = -1.0
        self._line_cross_head_gap = float("inf")
        self._line_cross_recorded = False
        self._cross_stop_distance = float("inf")
        self._cross_head_gap = float("inf")
        self._cross_conflict = False
        self._cross_yielded = False
        self._cross_min_other_distance = float("inf")
        # 十字路口起步变道：进入元素后只规划一次，锁存目标横向偏移
        self._cross_start_lane_planned = False
        self._cross_start_lane_offset: float | None = None
        self._cross_start_lane_side = 0.0
        self._cross_start_lane_s0 = 0.0
        self._cross_start_lane_id = ""
        self._min_end_distance = float("inf")
        self._last_end_distance = float("inf")
        self._last_front_gap = float("inf")
        self._min_front_gap = float("inf")

        # 无保护左转专用状态（从 single_car_controller3.py 移植）
        self._lanes: list[tuple[list[tuple[float, float]], float,
                                str, str]] = []
        self._lane_match = None         # 本帧匹配到的车道（含 road_id）
        self._stop_line_front_dist = float("inf")  # 车头到停止线的纵向距离

        # 绿灯禁行（规则 2.25）状态
        self._saw_green_hold = False
        self._stop_line_dist = float("inf")   # 本车道停止线距离 m
        self._stop_line_ahead = float("inf")  # 停止线相对车辆中心纵向距离 m
        self._downstream_blocked = False      # 路口出口是否被阻塞
        self._green_committed = False         # 已决定驶入：坚持通过
        self._green_crossed = False           # 放行后是否已越过停止线
        self._green_commit_anchor = None      # 放行时刻位置/航向/到停止线距离
        self._green_launch_armed = False      # 红灯刚转绿：本次绿灯必须起步
        self._last_light_state = None
        self._start_conflict = False
        self._reset_left_turn()

        # 主动超车横向偏移状态
        self._overtake_phase = "IDLE"       # IDLE / LEFT / RETURN
        self._overtake_target_id: int | None = None
        self._overtake_offset_cmd = 0.0     # 当前横向偏移（正=向左）
        self._overtake_offset_target = 0.0
        self._overtake_lane_offset = self.cfg.OVERTAKE_LANE_OFFSET
        self._overtake_overtaken_ids: set[int] = set()
        self._overtake_current_lane_id: str | None = None
        self._overtake_front_lane_id: str | None = None
        self._max_overtake_offset = 0.0
        self._min_target_lateral = float("inf")
        self._overtake_return_done = False
        self._overtake_stop_armed = False
        self._overtake_stopped = False
        self._overtake_left_steer_time = 0.0
        self._overtake_steer_hold_until = 0.0
        self._overtake_steer_reset_count = 0

        # 左侧车道超车（controller5 移植）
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
        self._lane_index: list = []
        self._lane_by_id: dict = {}
        self._ot_geometry_done = False
        self._ot_ref_path: list[Vector3] = []
        self._ot_ref_cum: list[float] = []
        self._ot_base_lane = None
        self._ot_left_lane = None
        self._ot_base_offset = 0.0
        self._ot_left_offset: float | None = None
        self._ot_left_target: float | None = None
        self._ot_final_offset = 0.0
        self._ot_left_border: float | None = None
        self._ot_right_border: float | None = None
        self._ot_use_lane_path = False
        self._ot_finish_arc: float | None = None
        self._steer_gain = self.cfg.PP_STEERING_GAIN
        self._lane_last_throttle = 0.0
        self._lane_last_brake = 0.0

        # 通用/异形（斜列）泊车（controller1 移植）
        self._middle_borders: list[list[tuple[float, float]]] = []
        self._solid_borders: list[list[tuple[float, float]]] = []
        self._reset_park()

        # 车道中心点索引：用于检查起点/终点是否同一车道
        self._lane_points: list[tuple[str, float, float]] = []
        self._lane_widths: dict[str, float] = {}
        self._lane_left_ids: dict[str, str] = {}
        self._start_lane_id: str | None = None
        self._end_lane_id: str | None = None

        # 评分自检统计
        self._saw_u_turn = False
        self._max_speed = 0.0
        self._max_abs_accel = 0.0
        self._max_abs_cross = 0.0

    # ---------- 场景初始化与分类 ----------
    # [总控] 场景初始化 | 任务：解析静态地图、车道/禁压线索引、车位与路口
    def init_scene(self, static: SceneStaticData, msg: SimCarMsg | None = None):
        self._static = static
        reset_speed_pid()   # 场景切换：清空 PID 积分/微分，避免残留影响新场景
        # 超车车道索引按场景静态数据重建，避免跨场景复用旧地图。
        self._lane_index = []
        self._lane_by_id = {}
        self._build_lane_index5(static)
        names = [s.name for s in static.sub_scenes]
        self.scene_kind = self.classify_scene(names[0] if names else "")
        # li.py 车辆变道的锁存式静态避让状态按场景复位
        self._static_avoid_dir = 0.0
        self._static_avoid_scale = 0.0
        self._static_avoid_last = 0.0
        # li.py 复杂路况超车状态同样按场景复位
        self._reset_li_overtake()
        # 场景进入标志：先按映射表统一清零，再按本次静态分类置位。
        self._overtake_stop_at_end = True
        for attr in SCENE_SAW_ATTR.values():
            setattr(self, attr, False)
        self._mark_scene_seen(self.scene_kind)
        if self.cfg.USE_LINE_INDEX:
            self._line_index = LineIndex(static, self.cfg.LINE_INDEX_CELL)

        # 车道中心点索引（用于超车终点车道检查）
        self._lane_points = []
        self._lane_widths = {}
        self._lane_left_ids = {}
        self._lane_road_ids = {}
        # 车道中心线折线：无保护左转的光灯道路匹配和备用左转路径使用
        self._lanes = []
        for road in static.roads:
            road_id = getattr(road, "id", "") or ""
            for lane in road.lanes:
                lane_id = getattr(lane, "id", "") or ""
                if not lane_id:
                    continue
                self._lane_widths[lane_id] = (
                    getattr(lane, "width", 0.0) or 0.0
                )
                self._lane_left_ids[lane_id] = (
                    getattr(lane, "left_lane_id", "") or ""
                )
                self._lane_road_ids[lane_id] = road_id
                for p in lane.path_points:
                    self._lane_points.append((lane_id, p.x, p.y))
        # 同时缓存道路边界：异形/垂直泊车时必须避开道路中间的黄实线
        self._middle_borders: list[list[tuple[float, float]]] = []
        self._solid_borders: list[list[tuple[float, float]]] = []
        for road in static.roads:
            road_id = getattr(road, "id", "") or ""
            for lane in road.lanes:
                pts_lane = [(p.x, p.y) for p in lane.path_points]
                if len(pts_lane) >= 2:
                    self._lanes.append((
                        pts_lane,
                        getattr(lane, "width", 0.0) or 0.0,
                        road_id,
                        getattr(lane, "id", "") or "",
                    ))
                for border in (lane.left_border, lane.right_border):
                    if border is None:
                        continue
                    bpts = [(p.x, p.y) for p in border.path_points]
                    if len(bpts) < 2:
                        continue
                    if border.type == LineType.MIDDLE_LINE:
                        self._middle_borders.append(bpts)
                    elif border.type == LineType.SOLID_LINE:
                        self._solid_borders.append(bpts)
        self._lane_match = None
        self._reset_park()
        self._stop_line_front_dist = float("inf")
        self._reset_left_turn()
        self._reset_line_crossing()
        start_point = (getattr(static.sub_scenes[0], "start_point", None)
                       if names else None)
        if start_point is not None:
            self._start_lane_id = self._nearest_lane_id(start_point)
            self._merge_start_road_id = self._nearest_road_id(start_point)
        end_point = (getattr(static.sub_scenes[0], "end_point", None)
                     if names else None)
        if end_point is not None:
            self._merge_end_road_id = self._nearest_road_id(end_point)

        self._junctions = self._build_junctions(static)
        # 十字路口/无保护左转交给 li.py 路口管线
        self._li_intersection = LiIntersectionController(static)

        print(f"[init] 子场景: {names}")
        print(f"[init] 场景类别: {self.scene_kind.name}")
        if self._line_index is not None:
            print(f"[init] 禁压线线段: {len(self._line_index.segments)}")
        if self.scene_kind == SceneKind.T_JUNCTION:
            print(f"[init] 路口点: {len(self._junctions)}")

    @staticmethod
    # [总控] 场景分类 | 任务：按子场景名关键词把 27 个赛题归类为 SceneKind
    def classify_scene(name: str) -> SceneKind:
        # 「绿灯禁行/绿灯禁停」：绿灯时若路口出口阻塞则不得驶入，需要停在
        # 停止线前等待。名字含「停」不能误判成到点停车的 STOP。
        if ("绿灯" in name or "禁行" in name or "禁停" in name
                or "阻塞" in name):
            return SceneKind.HOLD_GAP
        lower = name.lower()
        # 斜坡泊车（规则 2.24）：车位与坡道车道平行，复用平行泊车流程。
        # 必须放在「停」/「slope park」等通用关键词之前，否则
        # 「斜坡停车」会被误判为到点停车、「slope parking」会被误判为
        # 上下坡驻车。
        if ("斜坡泊车" in name or "斜坡车位" in name
                or "斜坡停车" in name or "坡道泊车" in name
                or "slope parking" in lower):
            return SceneKind.SLOPE_PARK

        for key, kind in SCENE_HINTS.items():
            if key.lower() in lower:
                return kind
        return SceneKind.DRIVE

    # [总控] 地图索引 | 任务：查询离给定点最近的车道 id
    def _nearest_lane_id(self, point) -> str | None:
        """返回离给定点最近的车道中心线 id；没有车道数据时返回 None。"""
        if not self._lane_points:
            return None
        best_id = None
        best_d2 = float("inf")
        for lane_id, x, y in self._lane_points:
            d2 = (x - point.x) ** 2 + (y - point.y) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_id = lane_id
        return best_id

    # [总控] 地图索引 | 任务：查询离给定点最近的道路 id
    def _nearest_road_id(self, point) -> str | None:
        """返回离给定点最近道路的 id；没有道路数据时返回 None。"""
        lane_id = self._nearest_lane_id(point)
        if lane_id is None:
            return None
        return self._lane_road_ids.get(lane_id) or None

    # [丁字路口通行] 路口识别 | 任务：聚类道路端点，找出 ≥3 条道路交汇的路口
    def _build_junctions(self, static: SceneStaticData) -> list[Vector3]:
        """从道路 begin/end 端点聚类，找出 >=3 条道路交汇的路口。"""
        clusters = []
        cluster_dist = self.cfg.T_JUNCTION_JUNCTION_CLUSTER
        for road_idx, road in enumerate(static.roads):
            road_id = getattr(road, "id", None) or f"road_{road_idx}"
            begin_pos = getattr(road, "begin_pos", None)
            end_pos = getattr(road, "end_pos", None)
            for p in (begin_pos, end_pos):
                if p is None:
                    continue
                placed = False
                for c in clusters:
                    if distance_2d(c["pos"], p) <= cluster_dist:
                        c["roads"].add(road_id)
                        c["pos"] = Vector3(
                            (c["pos"].x * c["n"] + p.x) / (c["n"] + 1),
                            (c["pos"].y * c["n"] + p.y) / (c["n"] + 1),
                            p.z,
                        )
                        c["n"] += 1
                        placed = True
                        break
                if not placed:
                    clusters.append(
                        {"pos": p, "roads": {road_id}, "n": 1}
                    )
        junctions = [
            c["pos"] for c in clusters if len(c["roads"]) >= 3
        ]

        # 地图没有把路口拆成端点时，用路线最大曲率点兜底
        if not junctions:
            route = getattr(static, "route", [])
            best_curv = 0.0
            best_point = None
            for i in range(len(route) - 2):
                a, b, c = route[i], route[i + 1], route[i + 2]
                ab = math.hypot(b.x - a.x, b.y - a.y)
                bc = math.hypot(c.x - b.x, c.y - b.y)
                ac = math.hypot(c.x - a.x, c.y - a.y)
                if ab * bc * ac <= 1e-9:
                    continue
                cross = abs(
                    (b.x - a.x) * (c.y - a.y)
                    - (b.y - a.y) * (c.x - a.x)
                )
                curv = 2.0 * cross / (ab * bc * ac)
                if curv > best_curv:
                    best_curv = curv
                    best_point = b
            if best_point is not None and best_curv > 0.01:
                junctions.append(best_point)
        return junctions

    # [丁字路口通行] 路口识别 | 任务：返回离自车最近的路口中心
    def _nearest_junction(self, pos: Vector3) -> Vector3 | None:
        if not self._junctions:
            return None
        return min(
            self._junctions,
            key=lambda j: distance_2d(pos, j),
        )

    # [总控] 动态分类 | 任务：按实时子场景名刷新类别，并记录已进入的场景
    def _refresh_scene_kind(self, msg: SimCarMsg):
        """按当前元素名刷新类别；未匹配到关键词时保留静态分类。

        这样即使动态层只给通用场景名，也不会把静态数据里识别出的
        U 型弯/停车/跟车模式覆盖掉。
        """
        name = msg.scene_status.sub_scene_name
        if not name:
            return
        kind = self.classify_scene(name)
        if kind == SceneKind.HOLD_GAP and self.scene_kind != SceneKind.HOLD_GAP:
            self._reset_green_state()
        # 无保护左转的动态名称可能只给“十字路口通行”；左转专用
        # 模式（含左转箭头/行人让行）不能被通用十字路口模式覆盖。
        if (self.scene_kind in (
                SceneKind.UNPROTECTED_LEFT,
                SceneKind.PEDESTRIAN_RIGHT_TURN)
                and kind == SceneKind.CROSSROADS):
            return
        # 动态层有时只给通用“泊车”，不能把静态数据里已识别出的
        # 垂直/平行泊车覆盖成未实现的通用泊车骨架。
        if (self.scene_kind in (
                SceneKind.VERTICAL_PARK, SceneKind.PARALLEL_PARK,
                SceneKind.SLOPE_PARK)
                and kind == SceneKind.PARK):
            return
        if kind != SceneKind.DRIVE:
            if (kind in (
                    SceneKind.CROSSROADS,
                    SceneKind.PEDESTRIAN_RIGHT_TURN,
                    SceneKind.UNPROTECTED_LEFT)
                    and self.scene_kind != kind):
                # 换路口元素：清掉上一个路口锁存的信号灯和越线快照
                self._cross_signal_latch = None
                self._reset_line_crossing()
                if kind == SceneKind.CROSSROADS:
                    # 连续场景里再次进入十字路口时重新规划起步变道
                    self._reset_cross_start_lane()
            self.scene_kind = kind
            if kind == SceneKind.OVERTAKE:
                self._overtake_stop_at_end = True
            self._mark_scene_seen(kind)

    # [总控] 场景标志 | 任务：按 SCENE_SAW_ATTR 记录本场已进入的场景类别
    def _mark_scene_seen(self, kind: SceneKind):
        """记录已进入的场景类别；报告按 SCENE_SAW_ATTR 里的标志输出自检。"""
        attr = SCENE_SAW_ATTR.get(kind)
        if attr is not None:
            setattr(self, attr, True)

    # ---------- 每帧决策入口 ----------
    # [总控] 每帧决策 | 任务：更新状态→分派控制→输出 VehicleControl，并周期打印遥测
    def decide(self, msg: SimCarMsg) -> VehicleControl:
        self._last_used_time = msg.scene_status.used_time
        self._update_state(msg)
        vc = self._dispatch(msg)

        # 每 20 帧打印一次状态；字段表驱动，避免逐状态重复分支
        self._log_counter += 1
        if self._log_counter % 20 == 0:
            line = self._telemetry_line(msg, vc)
            print(line)
            logging.getLogger(__name__).info(line)
        return vc

    # [总控] 遥测格式化 | 任务：表驱动生成一行状态日志，集中管理 27 场景的调试字段
    def _telemetry_line(self, msg: SimCarMsg, vc: VehicleControl) -> str:
        kmh = msg.main_vehicle.speed * 3.6
        over = max(0.0, kmh - self._scoring_limit_kmh)

        # [总控] 遥测 | 任务：各场景共用的加速度/峰值速度字段
        def common() -> dict:
            return {
                "a_f": f"{self._accel_f:+.2f}",
                "max|a|": f"{self._max_abs_accel:.2f}",
                "maxv": f"{self._max_speed * 3.6:.1f}km/h",
            }

        # [限速行驶] 遥测 | 任务：目标速度、限速与超速量（km/h）
        def kmh_fields() -> dict:
            d = {
                "target": f"{self._last_target_speed * 3.6:.1f}km/h",
                "limit": f"{self._control_limit_kmh:.0f}km/h",
                "over": f"{over:.1f}",
            }
            d.update(common())
            return d

        # [泊车] 遥测 | 任务：低速目标速度字段（m/s）
        def mps_fields() -> dict:
            d = {"target": f"{self._last_target_speed:.2f}m/s"}
            d.update(common())
            return d

        # [垂直车道泊车] 遥测 | 任务：泊车阶段、保持时间、航向误差与压线余量
        def park_fields() -> dict:
            d = mps_fields()
            d.update({
                "d": f"{self._last_end_distance:.2f}m",
                "phase": self._park_phase.name,
                "hold": f"{self._park_hold_time:.1f}s",
                "stopped": self._park_stopped,
                "hdg": f"{math.degrees(self._park_stop_heading_err):.1f}deg",
                "margin": f"{self._last_body_margin:+.2f}m",
            })
            return d

        # [车辆停止] 遥测 | 任务：目标点距离与踏板开度
        def stop_fields() -> dict:
            t = self._target_point(msg)
            if t is None:
                return {"target": None}
            d = {
                "target": f"({t.x:.2f},{t.y:.2f})",
                "d": f"{distance_2d(ego_pos(msg), t):.2f}m",
                "thr": f"{vc.throttle:.2f}",
                "brk": f"{vc.brake:.2f}",
            }
            d.update(common())
            return d

        # [车辆跟随] 遥测 | 任务：前车编号与跟车间距
        def follow_fields() -> dict:
            front = find_front_vehicle(msg, ego_pos(msg),
                                       ego_yaw_rad(msg), self.cfg)
            if front is None:
                return {"front": None}
            gap = math.hypot(front.pos_x - msg.pose_gnss.pos_x,
                             front.pos_y - msg.pose_gnss.pos_y)
            return {"front": f"#{front.id} gap={gap:.1f}m"}

        # [U 型弯] 遥测 | 任务：目标速度、横向误差与压线余量
        def u_turn_fields() -> dict:
            d = {"target": f"{self._last_target_speed:.1f}m/s",
                 "cross": f"{self._last_cross_track:+.2f}m",
                 "clr": f"{self._last_line_clearance:.2f}m",
                 "margin": f"{self._last_body_margin:+.2f}m"}
            d.update(common())
            return d

        # [环形转弯 / 匝道行驶] 遥测 | 任务：横向误差、压线余量与终点距离
        def line_fields() -> dict:
            d = kmh_fields()
            d.update({
                "cross": f"{self._last_cross_track:+.2f}m",
                "clr": f"{self._last_line_clearance:.2f}m",
                "margin": f"{self._last_body_margin:+.2f}m",
                "end_d": f"{self._last_end_distance:.1f}m",
            })
            return d

        # [有行人右转] 遥测 | 任务：灯态、停止线距离与行人让行状态
        def right_turn_fields() -> dict:
            d = kmh_fields()
            sig = (self._cross_signal_state.name
                   if self._cross_signal_state is not None else "None")
            d.update({
                "signal": sig,
                "d_line": f"{self._cross_stop_distance:.1f}m",
                "end_d": f"{self._last_end_distance:.1f}m",
                "stop": self._right_stop_reason or "-",
                "conflict": self._cross_conflict,
                "yielded": self._cross_yielded,
                "other_d": f"{self._cross_min_other_distance:.1f}m",
                "margin": f"{self._last_body_margin:+.2f}m",
            })
            return d

        # [丁字路口通行] 遥测 | 任务：路口与冲突车距离、让行状态
        def t_junction_fields() -> dict:
            d = kmh_fields()
            d.update({
                "jd": f"{self._tj_min_junction_distance:.1f}m",
                "other_d": f"{self._tj_min_other_distance:.1f}m",
                "conflict": self._tj_conflict,
                "yielded": self._tj_yielded,
                "margin": f"{self._last_body_margin:+.2f}m",
            })
            return d

        # [斜坡泊车] 遥测 | 任务：泊车状态叠加横向误差
        def slope_park_fields() -> dict:
            d = park_fields()
            d["lat"] = f"{self._park_stop_lateral_err:.2f}m"
            return d

        # [平行车道泊车] 遥测 | 任务：S 弯泊车阶段、航向与横向误差
        def parallel_park_fields() -> dict:
            d = mps_fields()
            d.update({
                "d": f"{self._last_end_distance:.2f}m",
                "phase": self._park_lane_phase,
                "hold": f"{self._park_hold_time:.1f}s",
                "stopped": self._park_stopped,
                "hdg": f"{math.degrees(self._park_stop_heading_err):.1f}deg",
                "lat": f"{self._park_stop_lateral_err:.2f}m",
                "margin": f"{self._last_body_margin:+.2f}m",
            })
            d.update(common())
            return d

        # [上下坡驻车] 遥测 | 任务：驻车保持时间与停车状态
        def hill_park_fields() -> dict:
            d = mps_fields()
            d.update({
                "d": f"{self._last_end_distance:.2f}m",
                "hold": f"{self._hill_hold_time:.1f}s",
                "stopped": self._hill_stopped,
                "margin": f"{self._last_body_margin:+.2f}m",
            })
            return d

        # [左侧车道超车] 遥测 | 任务：前车间距、横移偏移与超车阶段
        def overtake_fields() -> dict:
            d = kmh_fields()
            d.update({
                "gap": f"{self._last_front_gap:.1f}m",
                "offset": f"{self._overtake_offset_cmd:+.2f}m",
                "phase": self._overtake_phase,
                "clr": f"{self._last_line_clearance:.2f}m",
                "margin": f"{self._last_body_margin:+.2f}m",
                "end_d": f"{self._last_end_distance:.1f}m",
                "max_over": f"{self._max_over_limit_kmh:.1f}",
            })
            return d

        # [车辆汇入] 遥测 | 任务：通用路径字段叠加前车间距与汇入完成标志
        def merge_fields() -> dict:
            d = line_fields()
            d.update({
                "gap": f"{self._last_front_gap:.1f}m",
                "joined": self._merge_joined,
            })
            return d

        # [绿灯禁行] 遥测 | 任务：出口阻塞、驶入许可与越线状态
        def wait_gap_fields() -> dict:
            return {
                "blocked": self._downstream_blocked,
                "d_line": f"{self._stop_line_front_dist:.1f}m",
                "committed": self._green_committed,
                "crossed": self._green_crossed,
                "start_conflict": self._start_conflict,
            }

        specs = {
            DriveState.WAIT_GAP: wait_gap_fields,
            DriveState.STOP: stop_fields,
            DriveState.FOLLOW: follow_fields,
            DriveState.U_TURN: u_turn_fields,
            DriveState.SPEED_LIMIT: kmh_fields,
            DriveState.ROUNDABOUT: line_fields,
            DriveState.OVERTAKE: overtake_fields,
            DriveState.AUXILIARY: line_fields,
            DriveState.MERGE: merge_fields,
            DriveState.CUTOUT: line_fields,
            DriveState.VERTICAL_PARK: park_fields,
            DriveState.SLOPE_PARK: slope_park_fields,
            DriveState.PARALLEL_PARK: parallel_park_fields,
            DriveState.HILL_PARK: hill_park_fields,
            DriveState.T_JUNCTION: t_junction_fields,
            DriveState.CROSSROADS: lambda: {"controlled_by": "li_intersection"},
            DriveState.UNPROTECTED_LEFT: lambda: {"controlled_by": "li_intersection"},
            DriveState.PEDESTRIAN_RIGHT_TURN: right_turn_fields,
        }
        fields = specs.get(self.state, lambda: {})()
        extra = ""
        if fields:
            extra = " | " + " ".join(f"{k}={v}" for k, v in fields.items())
        return (f"[{self.state.name}] speed={msg.main_vehicle.speed:.2f} "
                f"used={msg.scene_status.used_time:.1f}s "
                f"scene={msg.scene_status.sub_scene_name}{extra}")

    # ---------- 状态切换 ----------
    # [总控] 状态切换 | 任务：红灯优先，其次按场景类别映射到运行状态
    def _update_state(self, msg: SimCarMsg):
        self._refresh_scene_kind(msg)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)

        # 绿灯禁行（规则 2.25）走独立状态机：出口阻塞 → WAIT_GAP；
        # 红灯 → WAIT_LIGHT；出口畅通 → CRUISE 通过路口。
        if self.scene_kind == SceneKind.HOLD_GAP:
            self._update_green_hold_state(msg, pos, yaw)
            return

        # 优先级 1：红灯 + 接近停止线 → 停车等待（U 型弯元素题无信号灯）
        if self.scene_kind not in (
                SceneKind.U_TURN, SceneKind.T_JUNCTION,
                SceneKind.CROSSROADS, SceneKind.UNPROTECTED_LEFT,
                SceneKind.PEDESTRIAN_RIGHT_TURN, SceneKind.MERGE,
                SceneKind.VERTICAL_PARK, SceneKind.PARALLEL_PARK,
                SceneKind.SLOPE_PARK):
            light = relevant_red_light(msg, pos, yaw, self.cfg)
            if light is not None:
                if nearest_stop_line_dist(self._static, pos) < self.cfg.LIGHT_STOP_DIST:
                    if self._static is not None:
                        self._stop_line_dist = nearest_stop_line_dist(
                            self._static, pos
                        )
                        self._stop_line_ahead = self._stop_line_dist
                        self._stop_line_front_dist = (
                            self._stop_line_dist
                            - msg.main_vehicle.length * 0.5
                        )
                    self.state = DriveState.WAIT_LIGHT
                    return

        # 优先级 2：场景分类 → 控制状态（映射表见 SCENE_STATE）
        self.state = SCENE_STATE.get(self.scene_kind, DriveState.CRUISE)

    # ---------- 分派 ----------
    # [总控] 状态分派 | 任务：按 STATE_HANDLERS 把运行状态映射到控制函数
    def _dispatch(self, msg: SimCarMsg) -> VehicleControl:
        """按 STATE_HANDLERS 表分派；未登记的运行状态回退到通用巡航。"""
        handler = STATE_HANDLERS.get(self.state, "_control_cruise")
        return getattr(self, handler)(msg)

    # ---------- 各状态实现 ----------
    # [总控] 目标点 | 任务：优先取子场景终点，其次取推荐轨迹末端
    def _target_point(self, msg: SimCarMsg) -> Vector3 | None:
        """停车/巡航的目标点：优先当前子场景终点，其次推荐轨迹末端。"""
        ep = msg.scene_status.end_point
        if ep is not None:
            return ep
        if msg.trajectory:
            return msg.trajectory[-1]
        return None

    # [场景] 连续转弯 / 环形转弯 / 匝道行驶 | 任务：按前方曲率动态限速并处理路口减速
    def _cruise_target_speed(self, msg: SimCarMsg) -> float:
        """根据前方轨迹曲率动态限速：弯越急目标速度越低。"""
        target, _cross = curvature_speed_limit(
            msg.trajectory, ego_pos(msg),
            self.cfg.TARGET_SPEED,
            self.cfg.LAT_ACCEL_LIMIT,
            self.cfg.CURVE_LOOKAHEAD,
            min_curv=1e-3,
        )

        # 绿灯禁行：全场景匀速行驶，目标恒定 8m/s；只在出口阻塞、
        # 需要停车让行时才按安全曲线减速（评分要求 |a|≤5 且速度平稳）。
        if self.scene_kind == SceneKind.HOLD_GAP:
            target = min(target, self.cfg.GREEN_CRUISE_SPEED)

        # 接近路口：先把速度压到路口限速，保证红灯时能停在 0-3m。
        if (0.0 < self._stop_line_front_dist
                < self.cfg.INTERSECTION_SLOW_DIST):
            target = min(target, self.cfg.INTERSECTION_SPEED)

        # 绿灯禁行：还没决定驶入时，按「随时能在停止线前停住」的速度
        # 曲线接近路口，否则到停止线附近才发现出口阻塞，来不及停。
        # 驶入点提前到 15m（该处曲线约 8m/s），正常通行时不会触发此支。
        if (self.scene_kind == SceneKind.HOLD_GAP
                and not self._green_committed
                and 0.0 < self._stop_line_front_dist < 40.0):
            safe = math.sqrt(
                2.0 * self.cfg.LIGHT_APPROACH_DECEL
                * max(0.0, self._stop_line_front_dist
                      - self.cfg.STOP_LINE_RANGE)
            )
            target = min(target, max(1.5, safe))

        # 绿灯禁行场景起步后：前方 GREEN_FOLLOW_DIST 内有车时按跟车
        # 速度限速，避免追尾还没驶离路口的排队车辆（安全优先于时限）。
        if self.scene_kind == SceneKind.HOLD_GAP:
            pos = ego_pos(msg)
            front = find_front_vehicle(
                msg, pos, ego_yaw_rad(msg), self.cfg
            )
            if front is not None:
                gap = math.hypot(front.pos_x - pos.x, front.pos_y - pos.y)
                if gap < self.cfg.GREEN_FOLLOW_DIST:
                    target = min(target, max(
                        0.0, front_speed_scalar(front)
                        + 0.5 * (gap - self.cfg.FOLLOW_GAP)))
        return target

    # [场景] 连续转弯 / 环形转弯 / 匝道行驶 | 任务：通用推荐轨迹跟踪，细分直行/直角/变道/复杂超车
    def _control_cruise(self, msg: SimCarMsg) -> VehicleControl:
        # 绿灯禁行（规则 2.25）统一走匀速 + 禁压线控制器，即使场景名里
        # 还带“直行/变道”也不改走其它分支。
        if self.scene_kind == SceneKind.HOLD_GAP:
            return self._control_green_hold_cruise(msg)

        # DRIVE 类场景的专项细分（直行/直角转弯/变道/复杂路况超车）：
        # 按 DRIVE_SCENE_TASKS 表匹配场景名，新增细分只需补一行。
        name = msg.scene_status.sub_scene_name or ""
        if (not name and self._static is not None
                and self._static.sub_scenes):
            name = self._static.sub_scenes[0].name
        lower = name.lower()
        for keys, method in DRIVE_SCENE_TASKS:
            if any(k in name or k in lower for k in keys):
                return getattr(self, method)(msg)

        # 通用巡航：统一走 _control_speed_regulated（曲率限速 + 自适应
        # 踏板 + 加速度保护 + 禁压线安全层 + 纯追踪），不再在每个通用
        # 场景里重复“速度 P 控制 + 手动加速度钳位 + 裸纯追踪”。
        target = self._cruise_target_speed(msg)
        hard_limit = None
        if (0.0 < self._stop_line_front_dist
                < self.cfg.INTERSECTION_SLOW_DIST):
            # 接近停止线先压到路口限速，保证红灯能停在 0-3m。
            target = min(target, self.cfg.INTERSECTION_SPEED)
            hard_limit = self.cfg.INTERSECTION_SPEED
        if msg.trajectory and len(msg.trajectory) >= 2:
            _, _, _, cross, _ = closest_segment_projection(
                msg.trajectory, ego_pos(msg))
            self._last_cross_track = cross
        else:
            self._last_cross_track = 0.0
        return self._control_speed_regulated(
            msg, target, u_turn=False,
            hard_speed_limit_mps=hard_limit,
            line_bias_gain=0.10,
            decel_limit=self.cfg.T_JUNCTION_DECEL,
        )

    # [场景] 绿灯禁行 | 任务：出口畅通时 8m/s 匀速通过路口，阻塞时按安全曲线停车
    def _control_green_hold_cruise(self, msg: SimCarMsg) -> VehicleControl:
        """绿灯禁行（规则 2.25）匀速巡航。

        优化点：
        - 目标速度恒定 8m/s（GREEN_CRUISE_SPEED），只在出口阻塞/让行时
          按安全曲线减速，避免“减速到 1.5m/s 再提速”的反复加减速；
        - 目标速度上涨/下降速率分别限制为 1.2/2.5m/s²，配合实测加速度
          保护，保证 |a|≤5 且车速平稳（匀速）；
        - 复用禁压线安全层 + 远离线转向偏置，贴着双黄线行驶时会主动
          回正，避免车身压到双黄线。
        """
        cfg = self.cfg
        target = self._cruise_target_speed(msg)
        traj = msg.trajectory
        if traj and len(traj) >= 2:
            _, _, _, cross, _ = closest_segment_projection(
                traj, ego_pos(msg))
            self._last_cross_track = cross
        else:
            self._last_cross_track = 0.0

        # 预放开自适应踏板限幅：U 型弯的小初始值爬升太慢，会让速度环
        # 出现“给油—收油”摆动；0.75/0.55 对应约 3.4m/s²，距 5 有裕量。
        self._throttle_cap = max(self._throttle_cap, 0.75)
        self._brake_cap = max(self._brake_cap, 0.55)

        return self._control_speed_regulated(
            msg,
            target,
            u_turn=False,
            line_bias_gain=cfg.GREEN_LINE_BIAS_GAIN,
            accel_limit=cfg.GREEN_ACCEL_RATE,
            decel_limit=cfg.GREEN_DECEL_RATE,
        )

    # [场景] 车辆直行 | 任务：起点直行到终点，按 12m/s 巡航与 v=sqrt(2ad) 停车曲线
    def _control_straight(self, msg: SimCarMsg) -> VehicleControl:
        """车辆直行（评分规则 2.1）：起点直行到终点。

        规则约束：100s 内完成（超时计 0 分）；压线扣 10 分；默认限速
        60km/h（超速扣 10 分）；行驶过程中 |a|≤5m/s² 加 10 分。

        速度曲线：
        - 巡航 12m/s（43.2km/h，比 60km/h 限速低约 17km/h），100s 可
          覆盖约 1.2km；若终点更远且剩余时间偏紧，只把巡航目标提高到
          TARGET_SPEED（15m/s=54km/h），仍不突破默认限速；
        - 起步/加速：目标速度按 a_up=2.0m/s² 缓慢爬升，到达巡航速度后保持；
        - 规则只要求到达蓝色检查点，不要求停车：终点前不做刹停规划，
          保持巡航速度通过终点，避免末段减速/停车引入大的 |a|；
        - 油门/刹车由速度误差折算成加速度命令，并硬限在 ±2m/s²
          （满油门≈4.5m/s²、满刹车≈7.5m/s² 折算），距 5m/s² 的上限
          还留 3m/s² 余量，实车纵向加速度不会超限。
        """
        cfg = self.cfg
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        v = max(0.0, msg.main_vehicle.speed)
        # 记录本场景的最高车速和实测纵向加速度，便于赛后核对
        # 「60km/h 限速」和「|a|≤5m/s² 加分项」。
        self._max_speed = max(self._max_speed, v)
        self._max_abs_accel = max(
            self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
        )
        ep = msg.scene_status.end_point
        passed_end = False
        if ep is not None:
            # 沿车头方向到终点的纵向距离（<0 表示已越过终点）
            along = ((ep.x - pos.x) * math.cos(yaw)
                     + (ep.y - pos.y) * math.sin(yaw))
            d = max(0.0, along)
            passed_end = along <= 0.0
        elif msg.trajectory:
            d = distance_2d(pos, msg.trajectory[-1])
        else:
            d = float("inf")

        v_cruise = 12.0       # 巡航目标 m/s（43.2km/h，低于 60km/h 限速）
        a_up = 2.0            # 起步/加速时目标速度的变化率 m/s²
        a_down = 1.2          # 需要收油降速时的减速度 m/s²
        a_cmd_cap = 2.0       # 踏板命令折算的纵向加速度硬上限 m/s²
                              # （远低于 5m/s²，给车辆动力学留 3m/s² 余量）

        # 时限兜底：按「剩余距离 / 剩余时间」估算需要的平均速度，
        # 预留 8s 给起步/加速，并加 5% 余量；只有可能超过 100s 时
        # 才提速，最高仍受默认限速
        # （TARGET_SPEED=15m/s=54km/h < 60km/h）约束。
        if math.isfinite(d):
            usable = max(100.0 - msg.scene_status.used_time - 8.0, 1.0)
            need = 1.05 * d / usable
            if need > v_cruise:
                v_cruise = min(cfg.TARGET_SPEED, need)
        dt = self._dt if 1e-3 < self._dt < 0.5 else 1.0 / 30.0
        brake_gain = max(cfg.A_FULL_BRAKE, 1e-3)       # 满刹车≈7.5m/s²
        throttle_gain = max(cfg.A_FULL_THROTTLE, 1e-3)  # 满油门≈4.5m/s²
        brake_cap = min(1.0, a_cmd_cap / brake_gain)
        throttle_cap = min(1.0, a_cmd_cap / throttle_gain)

        # 车辆直行只要求到达终点，不要求停车：不做终点刹停规划，
        # 保持巡航速度通过检查点，避免末段减速/停车出现大的 |a|。
        v_target = v_cruise
        # 目标速度变化率限制：升速 a_up、降速 a_down，保证平稳过渡
        if v_target > v:
            v_target = min(v_target, v + a_up * dt)
        else:
            v_target = max(v_target, v - a_down * dt)
        self._straight_braking = v_target < v - 1e-3
        self._last_target_speed = v_target
        self._last_end_distance = d

        # 温和速度环：速度误差折算为加速度命令，幅值限制在 ±a_cmd_cap
        err = v_target - v
        a_cmd = clamp(err / max(dt, 1e-3), -a_cmd_cap, a_cmd_cap)
        if a_cmd >= 0.0:
            vc.throttle = min(throttle_cap, a_cmd / throttle_gain)
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = min(brake_cap, -a_cmd / brake_gain)

        # 实测加速度兜底：命令本身已限在 ±2m/s²，正常情况下不会触发；
        # 若仿真车辆响应与标定偏差导致实测 |a| 超过 4m/s²，立即减半
        # 油门/刹车，保证「|a|≤5m/s²」的加分项不被突破。
        if max(abs(self._a_raw), abs(self._accel_f)) > 4.0:
            vc.throttle *= 0.5
            vc.brake *= 0.5

        if passed_end:
            # 已越过终点（场景通常在此结束）：保持当前朝向直行，
            # 避免纯追踪把目标点选到车后而猛打方向。
            vc.steering = 0.0
        else:
            vc.steering = steering_control(
                pos, yaw, v, msg.trajectory, cfg)
        return vc

    # [场景] 直角转弯 | 任务：3m 半径低速短前瞻过弯，抑制切内角与横向加速度
    def _control_right_angle(self, msg: SimCarMsg) -> VehicleControl:
        """直角转弯（评分规则 2.5）：3m 转弯半径，100s 内到达终点。

        规则约束：超过 100s 任务失败计 0 分；压线扣 10 分；默认限速
        60km/h；行驶过程中 |a|≤5m/s² 加 10 分。

        3m 半径非常紧（κ=1/3≈0.333），车速稍高横向加速度就会迅速增大，
        纯追踪也容易切内角压线。因此本分支：
        - 直线段目标 4.5m/s（16.2km/h），弯道按 v=sqrt(a_lat/κ) 限速，
          横向加速度取 1.5m/s²，3m 半径对应约 2.1m/s；
        - 曲率预瞄 15m，提前把速度降下来，弯中不允许停住；
        - 目标速度升 1.0 / 降 1.5m/s²，踏板命令折算的纵向加速度硬限
          ±1.5m/s²，离规则线 5m/s² 还有 3.5m/s² 余量；
        - 全程油门硬限 0.02（低速再按车速线性收紧到 0.002），避开这个
          仿真「小油门就大加速度」的单帧冲高；实测 |a| 超过 3.5m/s²
          再减半油门/刹车；
        - 纯追踪使用 2.0~3.5m 短前瞻，低速过弯跟线更准，减少切内角。
        """
        cfg = self.cfg
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        v = max(0.0, msg.main_vehicle.speed)
        # 记录本场景最高车速和实测纵向加速度，便于赛后核对加分项。
        self._max_speed = max(self._max_speed, v)
        self._max_abs_accel = max(
            self._max_abs_accel, abs(self._a_raw), abs(self._accel_f))

        ep = msg.scene_status.end_point
        passed_end = False
        if ep is not None:
            # 沿车头方向到终点的纵向距离（<0 表示已越过终点）
            along = ((ep.x - pos.x) * math.cos(yaw)
                     + (ep.y - pos.y) * math.sin(yaw))
            d = max(0.0, along)
            passed_end = along <= 0.0
        elif msg.trajectory:
            d = distance_2d(pos, msg.trajectory[-1])
        else:
            d = float("inf")

        # ---- 目标速度：直线段 4.5m/s，弯道按横向加速度 1.5m/s² 限速 ----
        v_straight = 4.5
        traj = msg.trajectory
        curv = 0.0
        cte = 0.0
        if traj and len(traj) >= 3:
            idx = closest_point_index(traj, pos)
            curv = max_curvature_ahead(traj, idx, 15.0)
            cte = cross_track_error(traj, pos)[0]
        # 时限兜底：按剩余距离/剩余时间估算所需平均速度；只提高直线段
        # 目标，最高 6m/s（21.6km/h），仍远低于默认 60km/h 限速。
        if math.isfinite(d):
            usable = max(100.0 - msg.scene_status.used_time - 10.0, 1.0)
            need = 1.05 * d / usable
            if need > v_straight:
                v_straight = min(6.0, need)
        if curv > 1e-3:
            # 3m 半径 κ=0.333 → v≈2.1m/s；横向 1.5m/s² 加纵向
            # 1.5m/s²，合成加速度仍约 2.1m/s²，远低于规则 5m/s²。
            v_target = min(v_straight, math.sqrt(1.5 / curv))
        else:
            v_target = v_straight
        # 横向偏差偏大（可能正在切内角）时进一步降速，优先保证不压线。
        if abs(cte) > 1.0:
            v_target = min(v_target, 2.0)
        if abs(cte) > 1.5:
            v_target = min(v_target, 1.2)
        v_target = max(v_target, 1.2)   # 弯中不允许完全停住

        # ---- 目标速度变化率限制（升 1.0 / 降 1.5m/s²） ----
        dt = self._dt if 1e-3 < self._dt < 0.5 else 1.0 / 30.0
        if v_target > v:
            v_target = min(v_target, v + 1.0 * dt)
        else:
            v_target = max(v_target, v - 1.5 * dt)
        self._last_target_speed = v_target
        self._last_end_distance = d

        # ---- 温和速度环：命令加速度硬限 ±1.5m/s² ----
        a_cmd_cap = 1.5
        err = v_target - v
        a_cmd = clamp(err / max(dt, 1e-3), -a_cmd_cap, a_cmd_cap)
        throttle_gain = max(cfg.A_FULL_THROTTLE, 1e-3)  # 满油门≈4.5m/s²
        brake_gain = max(cfg.A_FULL_BRAKE, 1e-3)        # 满刹车≈7.5m/s²
        if a_cmd >= 0.0:
            vc.throttle = min(1.0, a_cmd / throttle_gain)
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = min(1.0, -a_cmd / brake_gain)

        # 防冲高：这个仿真用小油门也会出现大的单帧加速度，油门全程
        # 硬限 0.02；低速（<1.5m/s）再按车速线性收紧，避免起步第一脚
        # 就把实测 |a| 顶过 5m/s²。实测约 0.01 油门就能维持 4.8m/s，
        # 0.02 的余量足够走完本场景。
        vc.throttle = min(vc.throttle, 0.02, 0.002 + 0.012 * v)

        # 实测加速度兜底：阈值 3.5m/s²，给规则线 5m/s² 留 1.5m/s²。
        if max(abs(self._a_raw), abs(self._accel_f)) > 3.5:
            vc.throttle *= 0.5
            vc.brake *= 0.5

        # ---- 转向：短前瞻纯追踪，低速过弯不切内角 ----
        if passed_end:
            vc.steering = 0.0
        else:
            lookahead = clamp(0.45 * max(v, 1.0), 2.0, 3.5)
            vc.steering = steering_control(
                pos, yaw, v, msg.trajectory, cfg, lookahead=lookahead)
        return vc

    # ---------- U 型弯专项控制 ----------
    # [场景] U 型弯 | 任务：估计纵向加速度并自适应放大/收缩油门刹车限幅
    def _update_longitudinal_state(self, msg: SimCarMsg):
        """用仿真 used_time 估算纵向加速度，供加速度保护使用。"""
        t = msg.scene_status.used_time
        v = msg.main_vehicle.speed
        if self._last_time is not None:
            dt = t - self._last_time
            if 1e-3 < dt < 0.5:
                self._dt = dt
                a = (v - self._last_speed) / dt
                self._a_raw = a
                # 一阶滤波，抑制速度量化噪声；系数偏大以尽快发现超限
                self._accel_f = 0.65 * self._accel_f + 0.35 * a
            elif dt < -1e-6:
                # 重开/切换场景，计时重置
                self._dt = 1.0 / 30.0
                self._accel_f = 0.0
                self._a_raw = 0.0
                self._target_speed_f = None
                self._straight_braking = False
                self._straight_done = False
                self._stop_hold = False
                self._stop_throttle_cap = 0.0005
                self._stop_brake_cap = 0.005
                self._stop_last_throttle = 0.0
                self._stop_last_brake = 0.0
                self._stop_throttle_gain = 300.0
                self._stop_brake_gain = 50.0
                # 超车状态随机时重置，避免重开后续用上一次的左转/回并状态
                self._overtake_phase = "IDLE"
                self._reset_overtake5()
                self._reset_park()
                # 车辆变道（移植自 li.py）的锁存式静态避让状态
                self._static_avoid_dir = 0.0
                self._static_avoid_scale = 0.0
                self._static_avoid_last = 0.0
                # 复杂路况超车（移植自 li.py）状态
                self._reset_li_overtake()
                self._overtake_target_id = None
                self._overtake_front_lane_id = None
                self._overtake_offset_cmd = 0.0
                self._overtake_offset_target = 0.0
                self._overtake_return_done = False
                self._overtake_stop_armed = False
                self._overtake_stopped = False
                self._overtake_left_steer_time = 0.0
                self._overtake_steer_hold_until = 0.0
                self._overtake_overtaken_ids.clear()
                self._steer_f = 0.0
                self._steer_cmd = 0.0
                self._hill_hold_start = None
                self._hill_hold_pos = None
                self._hill_hold_time = 0.0
                self._hill_stop_distance = float("inf")
                self._hill_stopped = False
                self._hill_lane_planned = False
                self._hill_lane_offset = None
                self._hill_lane_s0 = 0.0
                self._vp_hold_start = None
                self._vp_hold_time = 0.0
                self._vp_stop_distance = float("inf")
                self._vp_stopped = False
                self._vp_heading_error = float("inf")
                self._vp_lateral_error = float("inf")
                self._vp_lateral_tol = self.cfg.VERTICAL_PARK_LATERAL_TOL
                self._vp_min_obstacle_distance = float("inf")
                self._vp_min_clearance = float("inf")
                self._vp_start_pos = None
                self._vp_start_yaw = 0.0
                self._vp_phase = "FWD"
                self._vp_rev_path = []
                self._vp_rear_path = []
                self._vp_rear_len = []
                self._vp_rev_target_f = None
                self._vp_adjust_count = 0
                self._vp_adjust_fwd_time = 0.0
                self._vp_adjust_start_dc = float("inf")
                self._vp_stuck_time = 0.0
                self._vp_planned = False
                self._vp_C = None
                self._vp_D = None
                self._vp_into = None
                self._vp_A0 = None
                self._vp_S = None
                self._vp_slot = None
                self._vp_ego_len = 4.5
                self._vp_ego_wid = 1.8
                self._vp_R = 0.0
                self._vp_depth = 0.0
                self._vp_final_yaw = 0.0
                self._vp_best_dist = float("inf")
                self._vp_lane_offset = 0.0
                self._vp_left_line_pts = []
                self._vp_left_clearance = float("inf")
                self._vp_max_reverse_speed = 0.0
                self._vp_max_pos_accel = 0.0
                self._vp_log_t = -1e9
                self._reset_pp_state()
                self._tj_conflict = False
                self._tj_yielded = False
                self._tj_min_other_distance = float("inf")
                self._tj_min_junction_distance = float("inf")
                self._cross_signal_state = None
                self._cross_signal_latch = None
                self._cross_red_stops = 0
                self._cross_red_stopped = False
                self._cross_red_violation = False
                self._cross_red_violation_speed = 0.0
                self._reset_line_crossing()
                self._cross_stop_distance = float("inf")
                self._cross_head_gap = float("inf")
                self._cross_conflict = False
                self._cross_yielded = False
                self._cross_min_other_distance = float("inf")
                self._reset_cross_start_lane()
                self._left_red_detected = False
                self._left_committed = False
                self._reset_left_turn()
                self._lane_match = None
                self._stop_line_front_dist = float("inf")
                self._stop_line_dist = float("inf")
                self._stop_line_ahead = float("inf")
                self._reset_green_state()
                self._right_red_detected = False
                self._right_committed = False
                self._right_ped_min_distance = float("inf")
                self._right_ped_yielded = False
                self._right_ped_waiting = False
                self._right_clear_hold = 0.0
                self._right_end_stopped = False
                self._right_end_stopping = False
                self._right_stop_reason = ""
                self._merge_joined = False
                self._merge_min_front_gap = float("inf")
                self._merge_max_over_kmh = 0.0
            # dt≈0：同一帧重复调用，保持上一状态
        self._last_time = t
        self._last_speed = v

    # [场景] U 型弯 | 任务：按 40m 预瞄曲率把目标速度压到 sqrt(a_lat/κ)
    def _u_turn_target_speed(self, msg: SimCarMsg) -> float:
        """U 型弯目标速度：曲率限速 + 全局上限。

        50m 半径对应 κ=0.02；取 U_TURN_LAT_ACCEL=2.0 时 v=sqrt(2/0.02)=10m/s，
        再叠加 U_TURN_SPEED=9m/s 的上限，保证弯中横向加速度约 1.6m/s²，
        给轨迹跟踪留足余量，避免切内角/甩外压线。
        """
        traj = msg.trajectory
        if not traj or len(traj) < 3:
            return self.cfg.U_TURN_SPEED

        i, _, _, cross, _ = closest_segment_projection(traj, ego_pos(msg))
        self._last_cross_track = cross

        # 预瞄 40m：提前把速度降下来，避免进弯后再急刹
        horizon = max(self.cfg.U_TURN_CURVE_LOOKAHEAD,
                      max(msg.main_vehicle.speed, 1.0) * 2.0)
        curv = max_curvature_ahead(traj, i, horizon)
        if curv > 1e-4:
            v_curve = math.sqrt(self.cfg.U_TURN_LAT_ACCEL / curv)
        else:
            v_curve = self.cfg.U_TURN_SPEED
        return min(self.cfg.U_TURN_SPEED, self.cfg.TARGET_SPEED, v_curve)

    # [场景] U 型弯 | 任务：曲率限速+短前瞻纯追踪+加速度与转向变化率保护
    def _control_u_turn(self, msg: SimCarMsg) -> VehicleControl:
        raw_target = self._u_turn_target_speed(msg)
        return self._control_speed_regulated(msg, raw_target, u_turn=True)

    # ---------- 车辆变道控制（移植自 li.py） ----------
    # [场景] 车辆变道 | 任务：按曲率、静态障碍与跟车间距计算变道目标速度
    def _lane_change_target_speed(self, msg: SimCarMsg,
                                  traj: list[Vector3]) -> float:
        """变道目标速度：曲率限速 + 静态障碍限速（移植自 li.py）。

        li.py 的变道场景本质是 DRIVE：按推荐轨迹 13m/s 巡航，前方
        锥桶/水马/施工物挡路时降到 6m/s（很近时 4m/s），留出横向移动
        时间；弯道按 1.5m/s² 横向加速度把速度压到 sqrt(a/κ)。
        """
        cfg = self.cfg
        pos = ego_pos(msg)
        target = cfg.LANE_CHANGE_SPEED
        if traj and len(traj) >= 3:
            i, _, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            curv = max_curvature_ahead(traj, i, 45.0)
            if curv > 1e-4:
                target = min(
                    target, math.sqrt(cfg.LANE_CHANGE_LAT_ACCEL / curv))
        else:
            self._last_cross_track = 0.0

        # 前方有锥桶/水马/施工物挡路时提前减速（li.py _base_speed）。
        blockers = find_static_blockers(msg, cfg)
        if blockers:
            target = min(target, cfg.STATIC_OBSTACLE_SPEED)
            nearest_forward = blockers[0][1]
            nearest_side = blockers[0][2]
            if nearest_forward < 8.0 and abs(nearest_side) < 1.8:
                target = min(target, 4.0)

        ep = msg.scene_status.end_point
        if ep is not None:
            d = distance_2d(pos, ep)
            self._last_end_distance = d
            self._min_end_distance = min(self._min_end_distance, d)
        else:
            self._last_end_distance = float("inf")

        return max(0.0, min(target, cfg.TARGET_SPEED))

    # [场景] 车辆变道 | 任务：锁存静态障碍绕行方向与横向偏移
    def _lane_static_avoid(self, msg: SimCarMsg, traj: list[Vector3],
                           ego_s: float, total: float) -> list[Vector3] | None:
        """锁存式静态避让（移植自 li.py）：起步时一次性决定向右/向左 1.6m。

        与逐帧避障不同，ramp 和偏移终点锁定后不再逐帧变化，否则车一
        让开路径形状又变，会出现左右大幅摆动；障碍全部通过后 1s 内淡出。
        """
        now = msg.scene_status.used_time
        blockers = find_static_blockers(msg, self.cfg)
        if blockers:
            self._static_avoid_scale = 1.0
        elif self._static_avoid_dir != 0.0:
            dt = clamp(now - self._static_avoid_last, 1.0 / 120.0, 0.2)
            self._static_avoid_scale = max(
                0.0, self._static_avoid_scale - dt / 1.0)
            if self._static_avoid_scale <= 0.01:
                self._static_avoid_dir = 0.0
                self._static_avoid_scale = 0.0
                return None

        self._static_avoid_last = now
        if self._static_avoid_dir == 0.0:
            if not blockers:
                return None
            first_forward, first_side = blockers[0][1], blockers[0][2]
            if first_forward > 25.0:
                return None
            # 障碍在左(side>0) -> 向右让(offset 负)；在右 -> 向左让
            self._static_avoid_dir = -1.0 if first_side >= 0.0 else 1.0
            self._static_avoid_scale = 1.0

        offset = self._static_avoid_dir * 1.6 * self._static_avoid_scale
        ramp = 6.0
        start = ego_s + ramp
        if total - start < 2.0:
            return None
        return offset_trajectory_lateral(
            traj, start, total, offset, ramp=ramp)

    # [场景] 车辆变道 | 任务：终点在相邻车道时生成平滑横向偏移
    def _lane_change_goal_offset(
        self, msg: SimCarMsg, traj: list[Vector3],
        ego_s: float, total: float,
    ) -> list[Vector3] | None:
        """终点在相邻车道时平滑偏移参考路径（移植自 li.py 的变道处理）。

        平台推荐轨迹临近终点只会给本车道直线；先把终点投影到轨迹上，
        横向偏差 2~8m（相邻车道）且沿轨迹还有 16m 以上时，从
        max(ego_s+14, goal_s-25) 到 goal_s+2 平滑横移到目标车道。
        """
        if self._static_avoid_dir != 0.0:
            return None
        ep = msg.scene_status.end_point
        if ep is None:
            return None
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        dx, dy = ep.x - pos.x, ep.y - pos.y
        goal_dist = math.hypot(dx, dy)
        if dx * math.cos(yaw) + dy * math.sin(yaw) < -0.5:
            goal_dist = -goal_dist
        if not (0.0 < goal_dist < 35.0):
            return None

        gi, gt, _, goal_d, _ = closest_segment_projection(traj, ep)
        cum = arc_lengths5(traj)
        idx = min(gi, len(cum) - 1)
        seg = cum[min(idx + 1, len(cum) - 1)] - cum[idx]
        goal_s = cum[idx] + gt * seg
        if not (2.0 <= abs(goal_d) <= 8.0):
            return None
        if goal_s - ego_s <= 16.0:
            return None
        start = max(ego_s + 14.0, goal_s - 25.0)
        end = min(total, goal_s + 2.0)
        if end - start < 1.0:
            return None
        return offset_trajectory_lateral(
            traj, start, end, goal_d, ramp=10.0)

    # [场景] 车辆变道 | 任务：绕障偏移+终点车道偏移后按推荐轨迹纯追踪
    def _control_lane_change(self, msg: SimCarMsg) -> VehicleControl:
        """车辆变道（移植自 li.py）：静态避让 + 终点相邻车道平滑偏移。

        li.py 不把变道做成独立状态机：先把参考轨迹按锁存的横向偏移
        让开锥桶/水马，终点在相邻车道时再把末段平滑偏移过去，然后用
        纯追踪跟踪偏移后的轨迹；速度按曲率与静态障碍限幅。
        """
        # 场景重开（计时回退）时复位锁存状态，避免沿用上一场景的让行方向
        now = msg.scene_status.used_time
        if (self._last_time is not None
                and now < self._last_time - 1e-6):
            self._static_avoid_dir = 0.0
            self._static_avoid_scale = 0.0
            self._static_avoid_last = 0.0

        traj = msg.trajectory
        pos = ego_pos(msg)
        override = None
        if traj and len(traj) >= 2:
            i, t, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            cum = arc_lengths5(traj)
            idx = min(i, len(cum) - 1)
            seg = cum[min(idx + 1, len(cum) - 1)] - cum[idx]
            ego_s = cum[idx] + t * seg
            total = cum[-1]
            override = self._lane_static_avoid(msg, traj, ego_s, total)
            if override is None:
                override = self._lane_change_goal_offset(
                    msg, traj, ego_s, total)

        target = self._lane_change_target_speed(msg, traj)
        speed = abs(msg.main_vehicle.speed)
        lookahead = clamp(
            self.cfg.LANE_CHANGE_LOOKAHEAD_MIN
            + self.cfg.LANE_CHANGE_LOOKAHEAD_GAIN * speed,
            self.cfg.LANE_CHANGE_LOOKAHEAD_MIN,
            self.cfg.LANE_CHANGE_LOOKAHEAD_MAX,
        )
        return self._control_speed_regulated(
            msg,
            target,
            u_turn=False,
            trajectory_override=override,
            lookahead_override=lookahead,
        )

    # ---------- 复杂路况超车（移植自 li.py 的 OVERTAKE 分支） ----------
    # [场景] 复杂路况超车 | 任务：复位超车横向偏移、前车锁定与间距滤波状态
    def _reset_li_overtake(self):
        """复位复杂路况超车状态（初始化 / 场景重开时调用）。"""
        self._li_ot_active = False
        self._li_ot_scale = 0.0
        self._li_ot_last = 0.0
        self._li_ot_waiting = False
        self._li_ot_ramp = self.cfg.LI_OVERTAKE_RAMP
        self._li_ot_speed_cap = self.cfg.LI_OVERTAKE_SPEED
        self._li_ot_clear_gap = self.cfg.LI_OVERTAKE_CLEAR_GAP
        self._li_ot_route_start = 0.0
        self._li_ot_route_end = 0.0
        self._li_log_t = -1e9
        self._li_block_reason = "idle"
        self._li_gap_f = None
        self._li_lead_speed_f = None
        self._li_gap_raw = None
        self._li_gap_raw_t = None

    # [场景] 复杂路况超车 | 任务：按曲率、限速牌与超车阶段计算基础速度
    def _li_base_speed(self, msg: SimCarMsg,
                       route: list[Vector3]) -> float:
        """li.py _base_speed 的巡航运：13m/s 巡航 + 限速牌 + 曲率。"""
        cfg = self.cfg
        target = min(cfg.LI_OVERTAKE_CRUISE_SPEED, cfg.LI_OVERTAKE_MAX_SPEED)
        limit = self._control_limit_kmh
        margin = max(
            cfg.SPEED_LIMIT_MIN_MARGIN_KMH,
            limit * cfg.SPEED_LIMIT_MARGIN_RATIO,
        )
        target = min(target, max(0.0, (limit - margin) / 3.6))
        if len(route) >= 3:
            i, _, _, cross, _ = closest_segment_projection(
                route, ego_pos(msg))
            self._last_cross_track = cross
            curv = max_curvature_ahead(route, i, 45.0)
            if curv > 1e-4:
                target = min(
                    target,
                    math.sqrt(cfg.LANE_CHANGE_LAT_ACCEL / curv),
                )
        else:
            self._last_cross_track = 0.0
        return max(0.0, target)

    # [场景] 复杂路况超车 | 任务：按同路径前车间距收敛目标速度，避免追尾
    def _li_follow_constraint(
        self, msg: SimCarMsg, route: list[Vector3], cum: list[float],
        ego_s: float, ego_d: float, speed: float, target: float,
        now: float,
    ) -> tuple[float, bool]:
        """li.py _follow_constraint 的 OVERTAKE 分支：跟车 + 超车防撞。"""
        cfg = self.cfg
        ref_yaw = None
        if len(route) >= 2:
            ref_yaw = closest_segment_projection(
                route, ego_pos(msg))[4]
        leads = find_li_leads(
            msg, cfg, ref_yaw=ref_yaw, route=route, cum=cum,
            ego_s=ego_s, ego_d=ego_d)
        if not leads:
            self._li_gap_f = None
            self._li_lead_speed_f = None
            self._li_gap_raw = None
            self._li_gap_raw_t = None
            if not self._li_ot_active:
                return target, False
            # 超车中：被超车辆已经离开 ±2.2m 搜索带（横移接近完成或已
            # 并行），但目标车道前方仍可能有车，必须继续做超车防撞保护，
            # 不能在这里直接放行。
            return self._li_overtake_guard(
                msg, route, cum, ego_s, ego_d, target)

        lead = leads[0]
        raw_gap = float(lead.gap)
        reported = clamp(float(lead.speed), 0.0,
                         cfg.LI_OVERTAKE_MAX_SPEED + 2.0)
        lead_speed_est = None
        if (self._li_gap_raw is not None
                and self._li_gap_raw_t is not None):
            dt = now - self._li_gap_raw_t
            if 1e-3 < dt < 1.0:
                lead_speed_est = clamp(
                    speed + (raw_gap - self._li_gap_raw) / dt,
                    0.0, cfg.LI_OVERTAKE_MAX_SPEED + 2.0,
                )
        self._li_gap_raw = raw_gap
        self._li_gap_raw_t = now
        meas_speed = (
            reported if lead_speed_est is None
            else min(reported, lead_speed_est + 1.0)
        )
        if self._li_gap_f is None:
            self._li_gap_f = raw_gap
            self._li_lead_speed_f = meas_speed
        else:
            self._li_gap_f += 0.25 * (raw_gap - self._li_gap_f)
            self._li_lead_speed_f += 0.25 * (
                meas_speed - (self._li_lead_speed_f or 0.0))

        lead_speed = self._li_lead_speed_f or 0.0
        if not self._li_ot_active:
            if self._li_ot_waiting:
                # 左道有空隙但离前车太近：比前车慢 1.5m/s，主动拉开距离。
                # 这里不能返回 hold=True（会把目标速度直接压到 0 刹停，
                # 既拖慢流程又容易被后车追尾），只降速不刹停。
                return min(target, max(0.0, lead_speed - 1.5)), False
            gap_target = cfg.LI_FOLLOW_GAP
            gap_err = self._li_gap_f - gap_target
            rel_speed = lead_speed - speed
            v_cmd = lead_speed + 0.35 * gap_err + 0.5 * rel_speed
            v_cmd = clamp(v_cmd, 0.0, target)
            if self._li_gap_f < gap_target - 0.2 and lead_speed < 0.5:
                return 0.0, True
            return v_cmd, lead_speed < 0.3

        return self._li_overtake_guard(msg, route, cum, ego_s, ego_d, target)

    # [场景] 复杂路况超车 | 任务：超车中按实际横移进度做纵向防撞保护
    def _li_overtake_guard(
        self, msg: SimCarMsg, route: list[Vector3], cum: list[float],
        ego_s: float, ego_d: float, target: float,
    ) -> tuple[float, bool]:
        """超车过程中的两级防撞约束。

        ① 横移保护：自车**实际**横向位置仍与被超车辆同一走廊
           （|ego_d| < MIN_CLEAR_OFFSET）时，按 v=前车速度 + sqrt(2ad)
           收敛目标速度，始终保持 CLEAR_GAP 以上的纵向间距；横移完成后
           才允许加速超越。
        ② 目标车道兜底：参考线正前方 7m 内的车直接硬制动。
        """
        cfg = self.cfg
        clear_off = abs(ego_d) >= cfg.LI_OVERTAKE_MIN_CLEAR_OFFSET
        ref_off = max(ego_d, cfg.LI_OVERTAKE_OFFSET * self._li_ot_scale)
        for ob in msg.obstacles:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            os_, od_ = project_signed_on_polyline(
                route, cum,
                Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
            ds = os_ - ego_s
            if (not clear_off and 0.0 < ds < 30.0
                    and abs(od_ - ego_d) < 2.6):
                ob_speed = clamp(
                    math.hypot(float(ob.vel_x), float(ob.vel_y)),
                    0.0, cfg.LI_OVERTAKE_MAX_SPEED + 2.0)
                room = max(0.0, ds - self._li_ot_clear_gap)
                v_allow = ob_speed + li_approach_speed(
                    room, cfg.LI_OVERTAKE_FOLLOW_DECEL)
                target = min(target, max(0.0, v_allow))
            rel = od_ - ref_off
            if 0.0 < ds < 7.0 and abs(rel) < 2.0:
                if self._li_ot_scale < 0.99:
                    return min(target, 1.0), True
                return 0.0, True
        return target, False

    # [场景] 复杂路况超车 | 任务：生成向左绕行超车的横向偏移参考线
    def _li_overtake_path(
        self, msg: SimCarMsg, route: list[Vector3], cum: list[float],
        ego_s: float, ego_d: float, pos: Vector3, speed: float,
        now: float,
    ) -> tuple[list[Vector3] | None, bool]:
        """li.py _overtake_path 的移植：锁存式左侧超车。

        - 30m 内判定是否可以超车，最小中心间距 7m；
        - 左侧车道有车（含 20m 内后方来车）就不超；
        - 锁定 +3.3m 左偏，自车位置开始横移、前方 ramp 米达到满偏移；
          过渡长度 12m，贴车时按间距自适应缩短；
        - 超车全程限速 8m/s（贴车时 2.5m/s）；
        - 横移完成前保持纵向安全间距，不允许贴近被超车辆；
        - 被超车辆完全落后 10m 后才平滑回正，避免切车头。
        """
        cfg = self.cfg
        self._li_ot_waiting = False
        leads = find_li_leads(
            msg, cfg, route=route, cum=cum,
            ego_s=ego_s, ego_d=ego_d)
        lead = leads[0] if leads else None

        ref_yaw = (
            closest_segment_projection(route, pos)[4]
            if len(route) >= 2 else ego_yaw_rad(msg)
        )
        cos_y, sin_y = math.cos(ref_yaw), math.sin(ref_yaw)

        # 原车道前后 40m 内是否还有车：决定保持左偏还是回正
        nearby = False
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES and ob.type != ObstacleType.DYNAMIC:
                continue
            os_, od_ = project_signed_on_polyline(
                route, cum,
                Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
            ds = os_ - ego_s
            # 回并前必须确认被超车辆已经落后足够距离：原来后边界只到 -2m，
            # 刚超过车身就判「附近无车」并立即并线，会切到对方车头侧碰。
            if (-cfg.LI_OVERTAKE_RETURN_BACK <= ds <= 40.0
                    and abs(od_) < 1.8):
                nearby = True
                break

        if not self._li_ot_active:
            if lead is None:
                self._li_block_reason = "no-lead"
                return None, False
            if lead.ds > cfg.LI_OVERTAKE_TRIGGER:
                self._li_block_reason = f"lead-far(ds={lead.ds:.1f})"
                return None, False
            if lead.gap < cfg.LI_OVERTAKE_MIN_TRIGGER_GAP:
                self._li_block_reason = f"too-close(gap={lead.gap:.1f})"
                return None, False
            # 用巡航速度判断前车是否慢，而不是已经跟车后的 target。
            # 障碍速度偶发跳变，取「上报速度」与「间距变化估计速度」的
            # 较小值，避免一辆实际很慢的车因为瞬时速度噪声被判成快车。
            lead_v = float(lead.speed)
            if self._li_lead_speed_f is not None:
                lead_v = min(lead_v, self._li_lead_speed_f)
            if lead_v > cfg.LI_OVERTAKE_CRUISE_SPEED - 1.0:
                self._li_block_reason = f"lead-fast(v={lead_v:.1f})"
                return None, False

            # 左侧车道必须整段空出来（含后方来车，避免别车）。
            # 用道路弧长坐标判断车道，而不是按车头方向的直线投影：
            # 弯道上同车道前车按车头投影会落到 side>1.2m，被误判成
            # “左道有车”，结果永远不超车。
            occupied = False
            blocker = ""
            for ob in msg.obstacles:
                if (ob.type not in VEHICLE_TYPES
                        and ob.type != ObstacleType.DYNAMIC):
                    continue
                os_, od_ = project_signed_on_polyline(
                    route, cum,
                    Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
                ds = os_ - ego_s
                rel_lat = od_ - ego_d
                if not (1.2 < rel_lat < 5.5):
                    continue
                rv = (float(ob.vel_x) * cos_y
                      + float(ob.vel_y) * sin_y)
                # 正前方：32m 内直接判占位；更远处按 3s 内是否会
                # 接近到 32m 内判断（含对向来车，避免并线后迎面撞）。
                if 0.0 <= ds <= 60.0:
                    closing = speed - rv
                    if (ds <= 32.0
                            or (closing > 0.5 and closing * 3.0 > ds)):
                        occupied = True
                        blocker = (f"left-ahead(id={getattr(ob, 'id', '?')},"
                                   f"ds={ds:.1f},lat={rel_lat:.1f})")
                        break
                # 左后方来车：检查范围 20m，相对速度更快就放弃。
                if -cfg.LI_OVERTAKE_LEFT_REAR_CLEAR <= ds < 0.0:
                    if rv > speed + 0.5:
                        occupied = True
                        blocker = (f"left-rear(id={getattr(ob, 'id', '?')},"
                                   f"ds={ds:.1f})")
                        break
            if occupied:
                self._li_block_reason = blocker
                return None, False

            # 左道有空隙但离前车太近：先减速拉开，等 gap 拉大再横移
            if (lead.gap < 12.0 and lead_v > 0.5
                    and speed > lead_v + 1.5):
                self._li_ot_waiting = True
                self._li_block_reason = f"waiting(gap={lead.gap:.1f})"
                return None, False

            # 过渡长度按触发间距自适应：间距大用 12m 平滑过渡；贴车
            # （间距 < 16m 且前车几乎静止）用更短的过渡，保证在剩余
            # 间距内完成横移，而不是等横移完成时已经贴上去了。
            tight = lead.gap < 16.0 and lead_v < 1.0
            if tight:
                self._li_ot_ramp = clamp(
                    lead.gap * 0.35,
                    cfg.LI_OVERTAKE_TIGHT_RAMP,
                    cfg.LI_OVERTAKE_RAMP,
                )
                self._li_ot_speed_cap = cfg.LI_OVERTAKE_TIGHT_SPEED
            else:
                self._li_ot_ramp = cfg.LI_OVERTAKE_RAMP
                self._li_ot_speed_cap = cfg.LI_OVERTAKE_SPEED
            # 横移完成前保留的纵向间距：给横移留出空间，同时不小于 5m
            # 中心距（再小两车车身已经重叠）。
            self._li_ot_clear_gap = clamp(
                lead.gap - self._li_ot_ramp, 5.0,
                cfg.LI_OVERTAKE_CLEAR_GAP)
            # 偏移段从当前位置开始：offset_trajectory_lateral 会在
            # [start-ramp, start] 内从 0 平滑过渡到满偏移，即自车位置
            # 权重为 0、前方 ramp 米处达到满偏移。
            self._li_ot_active = True
            self._li_ot_scale = 1.0
            self._li_ot_last = now
            self._li_ot_route_start = ego_s + self._li_ot_ramp
            self._li_ot_route_end = min(cum[-1], ego_s + 130.0)
            self._li_block_reason = (
                f"overtaking(gap={lead.gap:.1f},ramp={self._li_ot_ramp:.1f})")
            print(f"[复杂路况超车] 前车 "
                  f"#{getattr(lead.obstacle, 'id', '?')} "
                  f"gap={lead.gap:.1f}m speed={lead.speed:.1f} "
                  f"ramp={self._li_ot_ramp:.1f}m "
                  f"cap={self._li_ot_speed_cap:.1f}m/s")

        if self._li_ot_active:
            if nearby:
                self._li_ot_scale = 1.0
            else:
                dt = clamp(now - self._li_ot_last, 1.0 / 120.0, 0.2)
                fast_return = False
                for ob2 in msg.obstacles:
                    if (ob2.type not in VEHICLE_TYPES
                            and ob2.type != ObstacleType.DYNAMIC):
                        continue
                    os2, od2 = project_signed_on_polyline(
                        route, cum,
                        Vector3(float(ob2.pos_x), float(ob2.pos_y), 0.0))
                    ds2 = os2 - ego_s
                    if 0.0 < ds2 < 12.0 and abs(od2 - ego_d) < 2.0:
                        fast_return = True
                        break
                fade_time = 0.6 if fast_return else 2.0
                self._li_ot_scale = max(
                    0.0, self._li_ot_scale - dt / fade_time)
                if self._li_ot_scale <= 0.01:
                    self._li_ot_scale = 0.0
                    # 回正期间继续保持限速，直到横向误差 <0.6m
                    if abs(ego_d) > 0.6:
                        self._li_ot_last = now
                        return self._li_build_offset(route), True
                    self._li_ot_active = False
                    return None, False
            self._li_ot_last = now

        return self._li_build_offset(route), self._li_ot_active

    # [场景] 复杂路况超车 | 任务：按触发距离/回并条件生成横向偏移量
    def _li_build_offset(
        self, route: list[Vector3],
    ) -> list[Vector3] | None:
        """按锁存的区段生成左偏参考路径（li.py offset_path）。"""
        start = self._li_ot_route_start
        end = self._li_ot_route_end
        if end - start < 2.0:
            return None
        offset = self.cfg.LI_OVERTAKE_OFFSET * self._li_ot_scale
        return offset_trajectory_lateral(
            route, start, end, offset, ramp=self._li_ot_ramp)

    # [场景] 复杂路况超车 | 任务：用车身矩形间距做最后一层防碰撞保护
    def _li_body_guard(self, msg: SimCarMsg, route: list[Vector3],
                       cum: list[float], ego_s: float,
                       ego_d: float) -> float:
        """返回自车实际走廊内前向车辆的最近车身矩形间距 m。

        只统计自车**实际**横向位置 ±2.2m 内的障碍物：已经并到左道时，
        被超车辆横向相差 3m 以上，不会被误判成障碍；横移没完成时它仍
        在走廊内，用它做最后一道刹停保护。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        best = float("inf")
        for ob in msg.obstacles:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            os_, od_ = project_signed_on_polyline(
                route, cum,
                Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
            ds = os_ - ego_s
            # 走廊取 2.0m（≈两车半宽之和）：相邻车道并行的车横向通常
            # ≥2.5m，不会被误判成碰撞风险而触发幽灵刹车。
            if not (-2.0 < ds < 12.0 and abs(od_ - ego_d) < 2.0):
                continue
            best = min(best, self._oriented_rect_gap(msg, pos, yaw, ob))
        return best

    # [场景] 复杂路况超车 | 任务：偏移参考线跟踪+跟车约束+终点车道自检
    def _control_li_overtake(self, msg: SimCarMsg) -> VehicleControl:
        """复杂路况超车（移植自 li.py 的 OVERTAKE 分支）。

        与 li.py 一致，不建独立状态机：按静态路线 13m/s 巡航；前方
        同车道慢车且左侧有空隙时锁存 +3.3m 左偏超车，超车限速 8m/s；
        未超车时按 6m 跟车。

        防碰撞分四层：
        ① 触发前检查左道（含 20m 内后方来车）是否真的空；
        ② 从当前位置立即开始横移，过渡长度随间距自适应；
        ③ 横移未完成前按实际横向位置保持纵向安全间距，并叠加横移
           进度转向反馈；横移完成后才允许加速超越；
        ④ 车身矩形间距 < 1.0m 立即降速、< 0.3m 全力制动。
        """
        route: list[Vector3] = []
        if self._static is not None and len(self._static.route) >= 2:
            route = list(self._static.route)
        if len(route) < 2 and msg.trajectory:
            route = list(msg.trajectory)
        if len(route) < 2:
            return self._control_speed_regulated(msg, 0.0, u_turn=False)

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        now = msg.scene_status.used_time
        self._detect_speed_limit(msg, pos, yaw)

        cum = arc_lengths5(route)
        ego_s, ego_d = project_signed_on_polyline(route, cum, pos)

        target = self._li_base_speed(msg, route)
        override, overtaking = self._li_overtake_path(
            msg, route, cum, ego_s, ego_d, pos, speed, now)
        if overtaking:
            target = min(target, self._li_ot_speed_cap)
        target, hold = self._li_follow_constraint(
            msg, route, cum, ego_s, ego_d, speed, target, now)
        if hold:
            target = 0.0
        # 最后一层防碰撞：按车身矩形间距判断，横移没完成时被超车辆仍在
        # 自车走廊内；间距过小立即刹停，避免贴车/追尾。
        body_gap = self._li_body_guard(msg, route, cum, ego_s, ego_d)

        # 每 0.5s 输出一次超车遥测：横向进度、跟车间距、目标速度、
        # 车身间距，便于赛后定位「碰撞前横移是否完成」。
        if now - self._li_log_t >= 0.5:
            self._li_log_t = now
            gap_txt = ("-" if self._li_gap_f is None
                       else f"{self._li_gap_f:.1f}")
            print(f"[复杂路况超车] active={self._li_ot_active} "
                  f"scale={self._li_ot_scale:.2f} "
                  f"ego_d={ego_d:+.2f}m gap={gap_txt}m "
                  f"target={target:.1f} body_gap={body_gap:.2f}m "
                  f"reason={self._li_block_reason}")

        steer_traj = override
        if steer_traj is None:
            steer_traj = (
                list(msg.trajectory) if len(msg.trajectory) >= 2
                else route
            )
        lookahead = clamp(1.2 + 0.4 * speed, 1.2, 8.0)

        # 跟车/超车需要及时加减速：自适应踏板限幅从 U 型弯的小初始值
        # 慢慢爬升会错过制动时机，这里按需预先放开。
        self._throttle_cap = max(self._throttle_cap, 0.60)
        if hold or target < speed - 0.5:
            self._brake_cap = max(self._brake_cap, 0.55)
        else:
            self._brake_cap = max(self._brake_cap, 0.20)

        ep = msg.scene_status.end_point
        if ep is not None:
            d = distance_2d(pos, ep)
            self._last_end_distance = d
            self._min_end_distance = min(self._min_end_distance, d)
        else:
            self._last_end_distance = float("inf")

        vc = self._control_speed_regulated(
            msg,
            target,
            u_turn=False,
            trajectory_override=steer_traj,
            lookahead_override=lookahead,
            decel_limit=self.cfg.LI_TARGET_DECEL_RATE,
            # 左偏超车时贴近双黄线/实线会触发降速，并给一点远离线的
            # 转向偏置，避免超车过程压线。
            line_bias_gain=0.15,
        )

        # 横移进度反馈：纯追踪在长过渡段会切内角，实际横移常落后参考线；
        # 按「目标偏移 - 实际偏移」补一点左转（负值 = 左转），保证追上
        # 被超车辆之前横向已经让出足够空间。
        if overtaking and self._li_ot_scale > 0.5:
            # 参考线在当前弧长处应有的横向偏移：从触发点(权重 0) 沿
            # ramp 平滑升到满偏移，与实际位置比较才是正确的滞后量。
            trigger_s = self._li_ot_route_start - self._li_ot_ramp
            u = clamp((ego_s - trigger_s) / max(self._li_ot_ramp, 1e-6),
                      0.0, 1.0)
            weight = u * u * (3.0 - 2.0 * u)
            desired = (self.cfg.LI_OVERTAKE_OFFSET
                       * self._li_ot_scale * weight)
            err_lat = desired - max(0.0, ego_d)
            if err_lat > 0.05:
                corr = min(
                    self.cfg.LI_OVERTAKE_LAT_FB_MAX,
                    self.cfg.LI_OVERTAKE_LAT_FB_GAIN * err_lat,
                )
                vc.steering = clamp(vc.steering - corr, -1.0, 1.0)

        # 车身间距硬保护：接触前全力制动（安全优先于完成时间）。
        if body_gap < self.cfg.LI_OVERTAKE_BODY_STOP_GAP:
            vc.throttle = 0.0
            vc.brake = 1.0
        elif body_gap < self.cfg.LI_OVERTAKE_BODY_SLOW_GAP:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, 0.40)
        return vc

    # ---------- 环岛驶入、驶出专项控制 ----------
    # [场景] 环岛驶入、驶出 | 任务：按环道曲率限速并在出环后加速
    def _roundabout_target_speed(self, msg: SimCarMsg) -> float:
        """环岛目标速度：环道曲率限速 + 限速牌 + 上限 8m/s。

        环岛半径通常较小，v=sqrt(1.5/κ) 会把环道速度压到 5–7m/s，
        减少切内圈/甩外圈压线；出环后再按直道速度加速。若场景里
        还有限速牌，也把标志限速纳入目标（取更小值）。
        """
        traj = msg.trajectory
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._detect_speed_limit(msg, pos, yaw)

        horizon = max(
            self.cfg.ROUNDABOUT_CURVE_LOOKAHEAD,
            max(msg.main_vehicle.speed, 1.0) * 2.0,
        )
        v_curve, cross = curvature_speed_limit(
            traj, pos, self.cfg.ROUNDABOUT_SPEED,
            self.cfg.ROUNDABOUT_LAT_ACCEL, horizon)
        self._last_cross_track = cross

        limit = self._control_limit_kmh
        margin = max(
            self.cfg.SPEED_LIMIT_MIN_MARGIN_KMH,
            limit * self.cfg.SPEED_LIMIT_MARGIN_RATIO,
        )
        v_sign = max(0.0, (limit - margin) / 3.6)

        ep = msg.scene_status.end_point
        if ep is not None:
            d = distance_2d(pos, ep)
            self._last_end_distance = d
            self._min_end_distance = min(self._min_end_distance, d)
        else:
            self._last_end_distance = float("inf")

        return min(
            self.cfg.ROUNDABOUT_SPEED,
            self.cfg.TARGET_SPEED,
            v_curve,
            v_sign,
        )

    # [场景] 环岛驶入、驶出 | 任务：曲率限速+禁压线偏置+硬速度上限
    def _control_roundabout(self, msg: SimCarMsg) -> VehicleControl:
        raw_target = self._roundabout_target_speed(msg)
        sign_hard = max(
            0.0,
            (self._control_limit_kmh
             - self.cfg.SPEED_LIMIT_HARD_MARGIN_KMH) / 3.6,
        )
        hard_limit = min(self.cfg.ROUNDABOUT_HARD_SPEED_MPS, sign_hard)
        vc = self._control_speed_regulated(
            msg, raw_target, u_turn=False,
            hard_speed_limit_mps=hard_limit,
            line_warn=self.cfg.ROUNDABOUT_LINE_WARN_DIST,
            line_critical=self.cfg.ROUNDABOUT_LINE_CRITICAL_DIST,
            line_bias_gain=self.cfg.ROUNDABOUT_LINE_BIAS_GAIN,
        )
        over = max(
            0.0, msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        return vc

    # ---------- 辅路驶入、驶出专项控制 ----------
    # [场景] 辅路驶入、驶出 | 任务：按辅路轨迹曲率限速并保留限速牌约束
    def _auxiliary_target_speed(self, msg: SimCarMsg) -> float:
        """辅路目标速度：弯道曲率限速 + 10m/s 上限。

        辅路通常较窄、入口/出口带弯，降到 10m/s（36km/h）可以减小
        压线和切角风险；终点不在主路时继续沿推荐轨迹到 end_point。
        """
        traj = msg.trajectory
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._detect_speed_limit(msg, pos, yaw)
        if self._start_lane_id is None:
            self._start_lane_id = self._nearest_lane_id(pos)
        ep = msg.scene_status.end_point
        if ep is not None and self._end_lane_id is None:
            self._end_lane_id = self._nearest_lane_id(ep)

        horizon = max(
            self.cfg.AUXILIARY_CURVE_LOOKAHEAD,
            max(msg.main_vehicle.speed, 1.0) * 2.0,
        )
        v_curve, cross = curvature_speed_limit(
            traj, pos, self.cfg.AUXILIARY_SPEED,
            self.cfg.AUXILIARY_LAT_ACCEL, horizon)
        self._last_cross_track = cross

        if ep is not None:
            d = distance_2d(pos, ep)
            self._last_end_distance = d
            self._min_end_distance = min(self._min_end_distance, d)
        else:
            self._last_end_distance = float("inf")

        limit = self._control_limit_kmh
        margin = max(
            self.cfg.SPEED_LIMIT_MIN_MARGIN_KMH,
            limit * self.cfg.SPEED_LIMIT_MARGIN_RATIO,
        )
        v_sign = max(0.0, (limit - margin) / 3.6)

        return min(
            self.cfg.AUXILIARY_SPEED,
            self.cfg.TARGET_SPEED,
            v_curve,
            v_sign,
        )

    # [场景] 辅路驶入、驶出 | 任务：低速通过辅路+禁压线安全层+终点自检
    def _control_auxiliary(self, msg: SimCarMsg) -> VehicleControl:
        raw_target = self._auxiliary_target_speed(msg)
        sign_hard = max(
            0.0,
            (self._control_limit_kmh
             - self.cfg.SPEED_LIMIT_HARD_MARGIN_KMH) / 3.6,
        )
        hard_limit = min(self.cfg.AUXILIARY_HARD_SPEED_MPS, sign_hard)
        vc = self._control_speed_regulated(
            msg, raw_target, u_turn=False,
            hard_speed_limit_mps=hard_limit,
            line_warn=self.cfg.AUXILIARY_LINE_WARN_DIST,
            line_critical=self.cfg.AUXILIARY_LINE_CRITICAL_DIST,
            line_bias_gain=self.cfg.AUXILIARY_LINE_BIAS_GAIN,
        )
        over = max(
            0.0, msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        return vc

    # ---------- 车辆汇入专项控制 ----------
    # [场景] 车辆汇入 | 任务：把周围车辆投影成同路径前车并收敛汇入速度
    def _merge_traffic_speed(self, msg: SimCarMsg, pos: Vector3) -> float:
        """把周围车辆投影到推荐轨迹上，返回汇入/跟车的目标速度上限。

        汇入场景的关键风险是加速车道并入主路时与主路车辆抢道。
        这里不依赖精确车道拓扑，而是以推荐轨迹为唯一参考：把每辆
        车投影到轨迹，横向误差在 ``MERGE_FOLLOW_LATERAL`` 内、且
        在自车前方的车辆视为“同路径前车”，用沿轨迹弧长计算间距，
        按 ``v = v_front + K*(gap - target_gap)`` 收敛目标速度。
        间距小于 ``MERGE_MIN_GAP`` 时目标速度归零，避免追尾。
        """
        vehicle_types = {
            ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
            ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
        }
        traj = msg.trajectory
        if not traj or len(traj) < 2:
            self._last_front_gap = float("inf")
            return float("inf")

        # 轨迹累计弧长，便于用弧长差衡量真实前车间距
        cum = [0.0]
        for a, b in zip(traj, traj[1:]):
            cum.append(cum[-1] + math.hypot(b.x - a.x, b.y - a.y))

        gi, gt, _, _, _ = closest_segment_projection(traj, pos)
        gi = int(clamp(gi, 0, len(traj) - 2))
        seg_len = math.hypot(
            traj[gi + 1].x - traj[gi].x,
            traj[gi + 1].y - traj[gi].y,
        )
        ego_s = cum[gi] + gt * seg_len

        cap = float("inf")
        min_gap = float("inf")
        for ob in msg.obstacles:
            if ob.type not in vehicle_types:
                continue
            ob_pos = Vector3(ob.pos_x, ob.pos_y, ob.pos_z)
            if distance_2d(pos, ob_pos) > self.cfg.MERGE_DETECT_RANGE:
                continue

            bi, bt, _, cross, path_yaw = closest_segment_projection(
                traj, ob_pos
            )
            if abs(cross) > self.cfg.MERGE_FOLLOW_LATERAL:
                continue
            bi = int(clamp(bi, 0, len(traj) - 2))
            seg_len = math.hypot(
                traj[bi + 1].x - traj[bi].x,
                traj[bi + 1].y - traj[bi].y,
            )
            ob_s = cum[bi] + bt * seg_len
            gap = ob_s - ego_s
            if gap <= 0.0 or gap > self.cfg.MERGE_DETECT_RANGE:
                continue

            min_gap = min(min_gap, gap)
            # 前车沿轨迹方向的速度分量；横向车辆按 0 处理更保守
            v_front = max(
                0.0,
                ob.vel_x * math.cos(path_yaw)
                + ob.vel_y * math.sin(path_yaw),
            )
            if gap <= self.cfg.MERGE_MIN_GAP:
                allowed = 0.0
            else:
                allowed = v_front + self.cfg.MERGE_FOLLOW_GAIN * (
                    gap - self.cfg.MERGE_FOLLOW_GAP
                )
            cap = min(cap, max(0.0, allowed))

        self._last_front_gap = min_gap
        self._merge_min_front_gap = min(self._merge_min_front_gap, min_gap)
        return cap

    # [场景] 车辆汇入 | 任务：合并曲率、限速牌、主路车流约束得到目标速度
    def _merge_target_speed(self, msg: SimCarMsg) -> float:
        """汇入目标速度：曲率限速 + 限速牌 + 前车/主路车辆间距约束。

        推荐轨迹从加速车道一直延伸到主路终点，因此不需要额外的
        变道逻辑；控制重点是“不要太快导致汇入前追尾”和“压线”。
        """
        traj = msg.trajectory
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._detect_speed_limit(msg, pos, yaw)

        # 起止道路自检：静态数据没给时用运行时最近道路补上
        if self._merge_start_road_id is None:
            self._merge_start_road_id = self._nearest_road_id(pos)
        ep = msg.scene_status.end_point
        if ep is not None and self._merge_end_road_id is None:
            self._merge_end_road_id = self._nearest_road_id(ep)
        ego_road = self._road_id_near(pos)
        if (self._merge_end_road_id is not None
                and ego_road == self._merge_end_road_id):
            self._merge_joined = True

        horizon = max(
            self.cfg.MERGE_CURVE_LOOKAHEAD,
            max(msg.main_vehicle.speed, 1.0) * 2.0,
        )
        v_curve, cross = curvature_speed_limit(
            traj, pos, self.cfg.MERGE_SPEED,
            self.cfg.MERGE_LAT_ACCEL, horizon)
        self._last_cross_track = cross

        # 默认 60km/h：目标速度低于限速，硬上限再留 3km/h 余量
        limit = self._control_limit_kmh
        margin = max(
            self.cfg.SPEED_LIMIT_MIN_MARGIN_KMH,
            limit * self.cfg.SPEED_LIMIT_MARGIN_RATIO,
        )
        v_sign = max(0.0, (limit - margin) / 3.6)

        v_traffic = self._merge_traffic_speed(msg, pos)

        if ep is not None:
            d = distance_2d(pos, ep)
            self._last_end_distance = d
            self._min_end_distance = min(self._min_end_distance, d)
        else:
            self._last_end_distance = float("inf")

        return min(
            self.cfg.MERGE_SPEED,
            self.cfg.TARGET_SPEED,
            v_curve,
            v_sign,
            v_traffic,
        )

    # [场景] 车辆汇入 | 任务：沿推荐轨迹完成加速车道→主路汇入并自检终点道路
    def _control_merge(self, msg: SimCarMsg) -> VehicleControl:
        raw_target = self._merge_target_speed(msg)
        sign_hard = max(
            0.0,
            (self._control_limit_kmh
             - self.cfg.SPEED_LIMIT_HARD_MARGIN_KMH) / 3.6,
        )
        hard_limit = min(self.cfg.MERGE_HARD_SPEED_MPS, sign_hard)
        vc = self._control_speed_regulated(
            msg, raw_target, u_turn=False,
            hard_speed_limit_mps=hard_limit,
            line_warn=self.cfg.MERGE_LINE_WARN_DIST,
            line_critical=self.cfg.MERGE_LINE_CRITICAL_DIST,
            line_bias_gain=self.cfg.MERGE_LINE_BIAS_GAIN,
        )
        over = max(
            0.0, msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        self._merge_max_over_kmh = max(self._merge_max_over_kmh, over)
        return vc

    # ---------- 车辆切出专项控制 ----------
    # [场景] 车辆切出 | 任务：判断前方路径偏转方向，用于提前打转向灯
    def _path_turn_direction(self, msg: SimCarMsg,
                             horizon: float = 15.0) -> int:
        """推荐轨迹前方 horizon 米内的偏转方向：+1 左 / -1 右 / 0 直行。

        用前后切向夹角判断，而不是某一段的横向位移：切出段通常先是
        直线、在分岔口才开始偏转，提前打灯即可，不影响评分。
        """
        traj = msg.trajectory
        if len(traj) < 3:
            return 0
        cum = [0.0]
        for a, b in zip(traj, traj[1:]):
            cum.append(cum[-1] + math.hypot(b.x - a.x, b.y - a.y))
        idx = closest_point_index(traj, ego_pos(msg))
        j = idx
        while j + 1 < len(traj) and cum[j] - cum[idx] < horizon:
            j += 1
        a = traj[max(idx - 1, 0)]
        b = traj[min(idx + 1, len(traj) - 1)]
        c = traj[max(j - 1, 0)]
        e = traj[min(j + 1, len(traj) - 1)]
        t1x, t1y = b.x - a.x, b.y - a.y
        t2x, t2y = e.x - c.x, e.y - c.y
        if math.hypot(t1x, t1y) < 1e-6 or math.hypot(t2x, t2y) < 1e-6:
            return 0
        delta = norm_angle(math.atan2(t2y, t2x) - math.atan2(t1y, t1x))
        if delta > 0.04:
            return 1
        if delta < -0.04:
            return -1
        return 0

    # [场景] 车辆切出 | 任务：横向偏差大时主动降速回正，按曲率限速切出
    def _cutout_target_speed(self, msg: SimCarMsg) -> float:
        """车辆切出目标速度：曲率限速 + 限速牌 + 横向偏差降速。

        切出段通常贴着实线/导流线，用比普通弯道更低的横向加速度
        （``CUTOUT_LAT_ACCEL``）提前减速；相对推荐轨迹横向偏差偏大时
        进一步降速，给纯追踪留出回正距离，避免压线（每次 -20）。
        """
        traj = msg.trajectory
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._detect_speed_limit(msg, pos, yaw)

        horizon = max(
            self.cfg.CUTOUT_CURVE_LOOKAHEAD,
            max(msg.main_vehicle.speed, 1.0) * 2.0,
        )
        v_curve, cross = curvature_speed_limit(
            traj, pos, self.cfg.CUTOUT_SPEED,
            self.cfg.CUTOUT_LAT_ACCEL, horizon)
        self._last_cross_track = cross

        limit = self._control_limit_kmh
        margin = max(
            self.cfg.SPEED_LIMIT_MIN_MARGIN_KMH,
            limit * self.cfg.SPEED_LIMIT_MARGIN_RATIO,
        )
        v_sign = max(0.0, (limit - margin) / 3.6)

        ep = msg.scene_status.end_point
        if ep is not None:
            d = distance_2d(pos, ep)
            self._last_end_distance = d
            self._min_end_distance = min(self._min_end_distance, d)
        else:
            self._last_end_distance = float("inf")

        target = min(
            self.cfg.CUTOUT_SPEED,
            self.cfg.TARGET_SPEED,
            v_curve,
            v_sign,
        )
        # 横向偏差大 → 降速回正：切出段贴着实线/导流线，宁可慢一点
        if abs(self._last_cross_track) > self.cfg.CUTOUT_LAT_SLOW:
            target = min(target, self.cfg.CUTOUT_SLOW_SPEED)
        return target

    # [场景] 车辆切出 | 任务：沿推荐轨迹驶离原道路，低横向加速度+终点自检
    def _control_cutout(self, msg: SimCarMsg) -> VehicleControl:
        """车辆切出：沿推荐轨迹驶离原道路，进入另一条道路。

        评分只有压线 -20，所以策略是「稳、准、提前减速」：
        - 切出段用更低的横向加速度，避免高速外抛压线；
        - 相对推荐轨迹的横向偏差偏大时主动降速，给纯追踪留出回正距离；
        - 复用禁压线安全层（降速 + 远离线的转向偏置）；
        - 按前方路径的偏转方向打转向灯（规范动作，不影响评分）；
        - 「到达同一车道终点」不视为完成，必须沿推荐轨迹切到目标道路的
          蓝色检查点，场景由平台判定结束，这里不提前停车。
        """
        raw_target = self._cutout_target_speed(msg)
        sign_hard = max(
            0.0,
            (self._control_limit_kmh
             - self.cfg.SPEED_LIMIT_HARD_MARGIN_KMH) / 3.6,
        )
        hard_limit = min(self.cfg.CUTOUT_HARD_SPEED_MPS, sign_hard)
        vc = self._control_speed_regulated(
            msg, raw_target, u_turn=False,
            hard_speed_limit_mps=hard_limit,
            line_warn=self.cfg.CUTOUT_LINE_WARN_DIST,
            line_critical=self.cfg.CUTOUT_LINE_CRITICAL_DIST,
            line_bias_gain=self.cfg.CUTOUT_LINE_BIAS_GAIN,
        )

        over = max(
            0.0, msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        self._cutout_max_over_kmh = max(self._cutout_max_over_kmh, over)

        direction = self._path_turn_direction(msg, self.cfg.CUTOUT_BLINK_DIST)
        vc.left_blinker_on = direction > 0
        vc.right_blinker_on = direction < 0
        return vc

    # ---------- 上下坡驻车专项控制 ----------
    # [场景] 上下坡驻车 | 任务：v=sqrt(2ad) 停车曲线接近驻车点，末段蠕行
    def _hill_park_target_speed(self, msg: SimCarMsg) -> float:
        """按剩余距离生成停车曲线 v=sqrt(2*a*d)，上限 8m/s。"""
        ep = self._target_point(msg)
        if ep is None:
            return 0.0
        d = distance_2d(ego_pos(msg), ep)
        v_stop = math.sqrt(max(
            0.0,
            2.0 * self.cfg.HILL_PARK_DECEL
            * max(d - self.cfg.HILL_PARK_STOP_REACH, 0.0),
        ))
        return min(
            self.cfg.TARGET_SPEED,
            self.cfg.HILL_PARK_SPEED,
            v_stop,
        )

    # [场景] 上下坡驻车 | 任务：驻车点在相邻车道时改写目标点位置
    def _hill_start_lane_override(self, msg: SimCarMsg, pos: Vector3,
                                  yaw: float,
                                  traj: list[Vector3]):
        """驻车点在相邻同向虚线车道时，起步平滑变道过去。

        规则示意图里上下坡驻车通常是单车道，此时不会触发；只有地图
        确实存在相邻同向虚线车道、且驻车点落在该车道时才换道。
        """
        if not self._hill_lane_planned:
            self._hill_lane_planned = True
            self._plan_hill_start_lane(msg, pos, yaw, traj)
        offset = self._hill_lane_offset
        if offset is None or not traj or len(traj) < 3:
            return None
        ramp = max(6.0, self.cfg.HILL_PARK_LANE_RAMP)
        cum = arc_lengths5(traj)
        total = cum[-1]
        start = self._hill_lane_s0 + ramp
        if total - start < 1.0:
            return None
        return offset_trajectory_lateral(
            traj, start, total, offset, ramp=ramp)

    # [场景] 上下坡驻车 | 任务：规划起步变道到驻车点所在车道
    def _plan_hill_start_lane(self, msg: SimCarMsg, pos: Vector3,
                              yaw: float, traj: list[Vector3]):
        self._hill_lane_offset = None
        ep = self._target_point(msg)
        if ep is None:
            return
        base = self._nearest_lane5(pos, yaw)
        if base is None:
            return
        lane, base_pts, _ = base
        candidates = [
            self._cross_start_lane_candidate(
                msg, lane, base_pts, pos, yaw,
                "left_lane_id", "left_border"),
            self._cross_start_lane_candidate(
                msg, lane, base_pts, pos, yaw,
                "right_lane_id", "right_border"),
        ]
        best = None
        best_d = float("inf")
        for cand in candidates:
            if cand is None:
                continue
            _target_lane, target_pts = cand
            idx = closest_point_index(target_pts, ep)
            d = distance_2d(ep, target_pts[idx])
            if d < best_d:
                best_d = d
                best = (_target_lane, target_pts)
        if best is None or best_d > 1.8:
            print("[上下坡驻车变道] 驻车点不在相邻车道，保持原车道")
            return
        target_lane, target_pts = best
        idx = closest_point_index(traj, pos)
        target_off = self._offset_of5(target_pts, traj, idx)
        if not (1.5 < abs(target_off) < 8.0):
            return
        inset = min(self.cfg.HILL_PARK_LANE_INSET,
                    abs(target_off) * 0.3)
        target_off -= math.copysign(inset, target_off)
        cum = arc_lengths5(traj)
        self._hill_lane_offset = target_off
        self._hill_lane_s0 = cum[min(idx, len(cum) - 1)]
        print(f"[上下坡驻车变道] 目标车道="
              f"{getattr(target_lane, 'id', '') or '-'} "
              f"横向偏移={target_off:+.2f}m "
              f"过渡={self.cfg.HILL_PARK_LANE_RAMP:.0f}m")

    # [场景] 上下坡驻车 | 任务：低速接近驻车点，停稳后锁存刹车保持 5s
    def _control_hill_park(self, msg: SimCarMsg) -> VehicleControl:
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ep = self._target_point(msg)
        if ep is None:
            vc.throttle = 0.0
            vc.brake = 1.0
            return vc

        d = distance_2d(pos, ep)
        now = msg.scene_status.used_time
        self._last_end_distance = d
        self._min_end_distance = min(self._min_end_distance, d)
        speed = abs(msg.main_vehicle.speed)
        traj = msg.trajectory
        override = self._hill_start_lane_override(
            msg, pos, yaw, traj)
        ref_traj = override or traj

        # 前方小车安全间距：按「保险杠间距」而不是中心间距刹停。
        # 用中心间距 5.2m 时，遇到较长前车或目标点贴近前车，会提前
        # 1m 以上停住（表现为停止位靠后）；改按车身长度折算。
        front_gap = float("inf")
        front_ob = None
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            dx = float(ob.pos_x) - pos.x
            dy = float(ob.pos_y) - pos.y
            forward = dx * cos_y + dy * sin_y
            lateral = abs(-dx * sin_y + dy * cos_y)
            if forward <= 0.0 or forward > 40.0:
                continue
            if lateral > self.cfg.HILL_PARK_FRONT_LATERAL:
                continue
            gap = math.hypot(dx, dy)
            if gap < front_gap:
                front_gap = gap
                front_ob = ob
        front_bumper = float("inf")
        if front_ob is not None:
            front_bumper = (
                front_gap
                - msg.main_vehicle.length * 0.5
                - max(float(getattr(front_ob, "length", 0.0) or 4.5),
                      0.0) * 0.5
            )
        front_blocked = (
            front_bumper <= self.cfg.HILL_PARK_FRONT_BUMPER_GAP)

        # 已在驻车点：按位置锁存保持。坡道停车后速度传感器噪声常在
        # 0.1~0.2m/s，不能再用瞬时速度反复打断 5s 保持。
        if self._hill_hold_start is not None:
            drift = (
                distance_2d(pos, self._hill_hold_pos)
                if self._hill_hold_pos is not None else 0.0
            )
            if drift <= self.cfg.HILL_PARK_HOLD_DRIFT:
                self._hill_hold_time = now - self._hill_hold_start
                self._hill_stopped = True
                vc.throttle = 0.0
                vc.brake = 1.0
                vc.steering = 0.0
                return vc
            # 坡道溜车/漂移超过容差：重新接近驻车点
            self._hill_hold_start = None
            self._hill_hold_pos = None
            self._hill_hold_time = 0.0
            self._hill_stopped = False

        # 到点停稳，或前方小车已压到安全间距而被迫停住，都开始计
        # 5s 保持：位置误差交给评分，不能让车辆因为前车一直不满足
        # 到达条件而卡到 200s 超时。
        if (speed <= self.cfg.HILL_PARK_HOLD_SPEED
                and (d <= self.cfg.HILL_PARK_STOP_REACH + 0.05
                     or front_blocked)):
            self._hill_hold_start = now
            self._hill_hold_pos = Vector3(pos.x, pos.y, pos.z)
            self._hill_stop_distance = d
            self._hill_hold_time = 0.0
            self._hill_stopped = True
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            return vc

        # 前方小车太近：先停住，不计入驻车保持
        if front_blocked:
            self._hill_hold_start = None
            self._hill_hold_pos = None
            self._hill_hold_time = 0.0
            self._hill_stopped = False
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = steering_control(
                pos, yaw, speed, ref_traj, self.cfg)
            return vc

        raw_target = self._hill_park_target_speed(msg)

        # 前方有车：按剩余保险杠间距限速，保证不碰撞
        if math.isfinite(front_bumper):
            raw_target = min(
                raw_target,
                max(0.0, (front_bumper
                          - self.cfg.HILL_PARK_FRONT_BUMPER_GAP) * 0.8),
            )

        # 禁压线：最后一段也做降速保护，避免贴双黄线
        if self._line_index is not None:
            clearance, _, _ = self._line_index.nearest_with_point(
                pos, self.cfg.LINE_INDEX_MAX_DIST)
            body_margin = clearance - msg.main_vehicle.width * 0.5
            self._last_line_clearance = clearance
            self._last_body_margin = body_margin
            self._min_line_clearance = min(
                self._min_line_clearance, clearance)
            self._min_body_margin = min(
                self._min_body_margin, body_margin)
            if body_margin < self.cfg.HILL_PARK_LINE_CRITICAL_DIST:
                raw_target = 0.0
            elif body_margin < self.cfg.HILL_PARK_LINE_WARN_DIST:
                raw_target = min(raw_target, 3.0)

        # 最后 8m 改用直接制动，避免速度控制前馈在低速时仍给油门
        if d <= self.cfg.HILL_PARK_FINAL_DIST:
            # 末段线性蠕行曲线：越接近目标越慢，避免最后 1~2m 还保持
            # 2m/s 以上速度，制动滞后会冲过驻车点。
            raw_target = min(
                raw_target,
                0.35 + 1.2 * max(
                    d - self.cfg.HILL_PARK_STOP_REACH, 0.0),
            )
            self._last_target_speed = raw_target
            # 按当前车速的制动距离提前触发最终制动，避免执行滞后冲过
            # 驻车点；触发距离按约 4.0m/s² 估计（上限约 4.1~4.7m/s²）。
            brake_dist = speed * speed / (2.0 * 4.0)
            if d <= (self.cfg.HILL_PARK_STOP_REACH
                     + max(0.08, brake_dist)):
                vc.throttle = 0.0
                vc.brake = self.cfg.HILL_PARK_BRAKE_CAP
            else:
                err = speed - raw_target
                if err > 0.05:
                    vc.throttle = 0.0
                    vc.brake = clamp(
                        0.15 + 0.35 * err,
                        0.0,
                        self.cfg.HILL_PARK_BRAKE_CAP,
                    )
                elif raw_target > 0.05 and speed < raw_target - 0.05:
                    # 上坡需要足够油门克服重力；坡道上 0.30 有时起不来，
                    # 会停在目标点前（表现为停止位靠后）。上限提到 0.40，
                    # 仍然由下面的实测 |a| 保护兜底。
                    thr = clamp(
                        0.14 + 0.25 * (raw_target - speed),
                        0.12, self.cfg.HILL_PARK_CREEP_THROTTLE
                    )
                    if (speed < 0.05
                            and d > self.cfg.HILL_PARK_STOP_REACH + 0.10):
                        # 已停住但还没到点：给一脚明确的坡道起步油门，
                        # 防止小油门抵不过重力、车一直停不进来。
                        thr = max(thr, 0.30)
                    vc.throttle = thr
                    vc.brake = 0.0
                else:
                    vc.throttle = 0.0
                    vc.brake = 0.0
            # 加速度保护：实测 |a| 接近 5m/s² 才收油/松刹。这里不能
            # 复用巡航的 3.2m/s² 阈值，否则最后一段会被提前松刹，
            # 车辆反而冲过驻车点。
            if (vc.throttle > 0.0
                    and self._accel_f > 4.5):
                vc.throttle = 0.0
            if (vc.brake > 0.0
                    and self._accel_f < -4.5):
                vc.brake = 0.0
            vc.steering = steering_control(
                pos, yaw, speed, ref_traj, self.cfg)
            self._max_speed = max(self._max_speed, speed)
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
            )
            over = max(
                0.0, speed * 3.6 - self._scoring_limit_kmh
            )
            self._max_over_limit_kmh = max(
                self._max_over_limit_kmh, over
            )
            return vc

        # 硬速度上限跟随停车曲线，避免终点前速度控制前馈把车带过头
        hard_limit = min(
            self.cfg.TARGET_SPEED, raw_target + 0.15,
        )
        vc = self._control_speed_regulated(
            msg, raw_target, u_turn=False,
            hard_speed_limit_mps=hard_limit,
            line_warn=self.cfg.HILL_PARK_LINE_WARN_DIST,
            line_critical=self.cfg.HILL_PARK_LINE_CRITICAL_DIST,
            line_bias_gain=self.cfg.HILL_PARK_LINE_BIAS_GAIN,
            decel_limit=self.cfg.HILL_PARK_DECEL,
            trajectory_override=override,
        )
        over = max(
            0.0, msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        return vc

    # ---------- 泊车/超车通用辅助 ----------
    # [通用] 禁压线遥测 | 任务：记录车身边缘到禁压线的最小余量
    def _record_line_margin(self, msg: SimCarMsg, pos: Vector3):
        """记录最近禁压线余量（低速泊车段手动控制时使用）。"""
        if self._line_index is None:
            return
        clearance, _, _ = self._line_index.nearest_with_point(
            pos, self.cfg.LINE_INDEX_MAX_DIST
        )
        body_margin = clearance - msg.main_vehicle.width * 0.5
        self._last_line_clearance = clearance
        self._last_body_margin = body_margin
        self._min_line_clearance = min(self._min_line_clearance, clearance)
        self._min_body_margin = min(self._min_body_margin, body_margin)

    # [泊车] 碰撞检测 | 任务：计算自车与有向矩形障碍物的间距
    def _oriented_rect_gap(self, msg: SimCarMsg, pos: Vector3,
                           yaw: float, ob) -> float:
        """自车与障碍物两个有向矩形之间的最小车身边缘距离。"""
        ego_l = max(1.0, msg.main_vehicle.length)
        ego_w = max(1.0, msg.main_vehicle.width)
        ob_l = getattr(ob, "length", 0.0) or 4.5
        ob_w = getattr(ob, "width", 0.0) or 1.8
        ob_yaw = -math.radians(getattr(ob, "ori_z", 0.0))

        # [泊车] 碰撞检测 | 任务：判断采样点是否落在障碍物车身矩形内
        def point_rect(px, py, cx, cy, cyaw, half_l, half_w):
            dx = px - cx
            dy = py - cy
            c, s = math.cos(cyaw), math.sin(cyaw)
            lx = dx * c + dy * s
            ly = -dx * s + dy * c
            ox = max(abs(lx) - half_l, 0.0)
            oy = max(abs(ly) - half_w, 0.0)
            return math.hypot(ox, oy)

        best = float("inf")
        c_e, s_e = math.cos(yaw), math.sin(yaw)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                px = (pos.x + c_e * sx * ego_l * 0.5
                      - s_e * sy * ego_w * 0.5)
                py = (pos.y + s_e * sx * ego_l * 0.5
                      + c_e * sy * ego_w * 0.5)
                best = min(best, point_rect(
                    px, py, ob.pos_x, ob.pos_y, ob_yaw,
                    ob_l * 0.5, ob_w * 0.5,
                ))
        c_o, s_o = math.cos(ob_yaw), math.sin(ob_yaw)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                px = (ob.pos_x + c_o * sx * ob_l * 0.5
                      - s_o * sy * ob_w * 0.5)
                py = (ob.pos_y + s_o * sx * ob_l * 0.5
                      + c_o * sy * ob_w * 0.5)
                best = min(best, point_rect(
                    px, py, pos.x, pos.y, yaw,
                    ego_l * 0.5, ego_w * 0.5,
                ))
        return best

    # ---------- 旧垂直车道泊车实现（已停用，仅保留供平行泊车复用） ----------
    # 垂直车道泊车场景现在走 controller6 的 _control_park_vertical 流程
    # （_park_vertical_*，见文件末尾）。以下 _vp_* 方法不再被分派，
    # 只有 _vp_lane_direction 仍被平行泊车 _pp_lane_frame 调用。
    # [场景] 平行车道泊车（旧管线复用） | 任务：取车道前进方向，优先推荐轨迹切向
    def _vp_lane_direction(self, msg: SimCarMsg, pos: Vector3,
                           yaw: float) -> Vector3:
        """取自车所在车道的前进方向：优先推荐轨迹切向，其次车头方向。"""
        traj = msg.trajectory
        if traj and len(traj) >= 2:
            i, _, _, _, path_yaw = closest_segment_projection(traj, pos)
            i = int(clamp(i, 0, len(traj) - 2))
            seg = math.hypot(
                traj[i + 1].x - traj[i].x,
                traj[i + 1].y - traj[i].y,
            )
            if seg > 1e-3:
                dx, dy = math.cos(path_yaw), math.sin(path_yaw)
                # 推荐轨迹的存储顺序可能与自车行驶方向相反，按车头定向。
                if dx * math.cos(yaw) + dy * math.sin(yaw) < 0.0:
                    dx, dy = -dx, -dy
                return Vector3(dx, dy, 0.0)
        return Vector3(math.cos(yaw), math.sin(yaw), 0.0)

    # [泊车] 碰撞检测 | 任务：返回车身与周围障碍物的最小安全余量
    def _parking_clearance(self, msg: SimCarMsg, pos: Vector3,
                           yaw: float) -> tuple[float, float]:
        """返回自车与周围车辆/行人的 (最小车身边缘余量, 最小中心距)。"""
        ego_w = max(1.0, msg.main_vehicle.width)
        min_clear = float("inf")
        min_ob = float("inf")
        for ob in msg.obstacles:
            d_ob = math.hypot(ob.pos_x - pos.x, ob.pos_y - pos.y)
            if ob.type in (
                    ObstacleType.CAR, ObstacleType.TRUCK,
                    ObstacleType.BUS, ObstacleType.SPECIAL_VEHICLE,
                    ObstacleType.MOTORCYCLE):
                gap = self._oriented_rect_gap(msg, pos, yaw, ob)
            elif ob.type == ObstacleType.PEDESTRIAN:
                gap = max(0.0, d_ob - 0.5 * ego_w - 0.25)
            else:
                continue
            min_ob = min(min_ob, d_ob)
            min_clear = min(min_clear, gap)
        return min_clear, min_ob

    # ---------- 平行车道泊车专项控制（赛题 2.22） ----------
    # 赛题示意：直车道一侧是三连平行车位，左右车位各停一辆绿车，中间
    # 为空位。自车从车道一端驶来，先沿车道驶过空位、停在空位前方的
    # 倒车起始点，再用「起始直段 + 两段等半径圆弧 + 入库直段」组成的
    # S 弯倒车进入空位，车头与车道方向一致。
    #
    # 关键点：
    #   1) 倒车路径只用车辆能执行的等半径圆弧，曲率有上界；路径末端
    #      沿车位轴线延伸，纯追踪始终有前瞻目标，天然收敛到与车道平行。
    #   2) 圆弧半径优先取 4.6m 左右的舒适值；只有在纵向空间不够时才
    #      收紧到 3.4m，避免小半径路径跟踪时车尾甩进邻车。
    #   3) 倒车起点按“空位前方一个车位长度”确定，倒车过程中车尾先
    #      越过前车车尾，再摆入空位，避免扫到前车。
    #   4) 停稳后挂 PARKING 档保持 5s，满足“速度、加速度均为 0”。
    # [场景] 平行车道泊车 | 任务：返回当前平行泊车子流程名，用于日志
    def _pp_name(self) -> str:
        """日志/报告使用的场景名（平行泊车复用同一套控制）。"""
        return (
            "斜坡泊车" if self.scene_kind == SceneKind.SLOPE_PARK
            else "平行车道泊车"
        )

    # [场景] 平行车道泊车 | 任务：复位车位选择、规划路径与揉库状态
    def _reset_pp_state(self):
        """重置平行泊车状态（场景重开时调用）。"""
        self._pp_hold_start: float | None = None
        self._pp_hold_time = 0.0
        self._pp_stop_distance = float("inf")
        self._pp_stop_along = float("inf")
        self._pp_stop_lat = float("inf")
        self._pp_stopped = False
        self._pp_heading_error = float("inf")
        self._pp_lateral_error = float("inf")
        self._pp_along_error = float("inf")
        self._pp_min_obstacle_distance = float("inf")
        self._pp_min_clearance = float("inf")
        self._pp_corridor_clearance = float("inf")
        self._pp_planned = False
        self._pp_plan_clearance = float("inf")
        self._pp_plan_line_clear = float("inf")
        self._pp_phase = "FWD"
        self._pp_stop_next = "REV"
        self._pp_C: Vector3 | None = None
        self._pp_Ct: Vector3 | None = None
        self._pp_U: Vector3 | None = None
        self._pp_V: Vector3 | None = None
        self._pp_A0: Vector3 | None = None
        self._pp_S: Vector3 | None = None
        self._pp_slot = None
        self._pp_R = 0.0
        self._pp_theta = 0.0
        self._pp_span = 0.0
        self._pp_final_yaw = 0.0
        self._pp_path: list[Vector3] = []
        self._pp_body_end = 0
        self._pp_hu = 3.0
        self._pp_hv = 1.25
        self._pp_lane_width = 0.0
        self._pp_rev_target_f: float | None = None
        self._pp_stuck_time = 0.0
        self._pp_adjust_count = 0
        self._pp_adjust_time = 0.0
        self._pp_adjust_start_pos: Vector3 | None = None
        self._pp_adjust_cooldown = 0.0
        self._pp_max_reverse_speed = 0.0
        self._pp_log_t = -1e9
        self._pp_slope_thr = 0.0
        self._pp_slope_brk = 0.0
        self._pp_slope_steer = 0.0

    # [场景] 平行车道泊车 | 任务：计算车位沿长轴/短轴的范围
    def _pp_slot_extents(self, slot, U: Vector3,
                         V: Vector3) -> tuple[float, float]:
        """把车位矩形投影到 (沿车道 U, 横向 V) 坐标系，返回半长/半宽。

        车位 ori 的坐标系约定在不同场景里可能不一致，因此不直接用
        length/width，而是把矩形两条边投影到 U/V 上求和；若投影结果
        沿车道反而更窄，说明 ori 缺失或 length/width 被交换，退回
        用长边沿车道、短边横向。
        """
        sl = max(float(getattr(slot, "length", 0.0) or 0.0), 0.0)
        sw = max(float(getattr(slot, "width", 0.0) or 0.0), 0.0)
        if sl <= 0.0 or sw <= 0.0:
            return 3.0, 1.25
        yaw = -math.radians(float(getattr(slot, "ori_z", 0.0) or 0.0))
        ax, ay = math.cos(yaw), math.sin(yaw)
        bx, by = -math.sin(yaw), math.cos(yaw)
        hu = 0.5 * (
            sl * abs(ax * U.x + ay * U.y)
            + sw * abs(bx * U.x + by * U.y)
        )
        hv = 0.5 * (
            sl * abs(ax * V.x + ay * V.y)
            + sw * abs(bx * V.x + by * V.y)
        )
        if hu < hv:
            hu, hv = 0.5 * max(sl, sw), 0.5 * min(sl, sw)
        return hu, hv

    # [场景] 平行车道泊车 | 任务：选择距离最近且可用的平行车位
    def _pp_pick_slot(self, msg: SimCarMsg, ep: Vector3 | None):
        """选择离场景终点最近、且未被占用的平行车位。"""
        slots = [
            ob for ob in msg.obstacles
            if ob.type == ObstacleType.PARKING_SLOT
        ]
        if not slots:
            return None
        vehicle_types = {
            ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
            ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
        }
        ref = ep if ep is not None else ego_pos(msg)
        best = None
        best_d = float("inf")
        fallback = None
        fallback_d = float("inf")
        for slot in slots:
            center = Vector3(slot.pos_x, slot.pos_y, 0.0)
            d = distance_2d(ref, center)
            if d < fallback_d:
                fallback, fallback_d = slot, d
            occupied = False
            for ob in msg.obstacles:
                if ob.type not in vehicle_types:
                    continue
                if math.hypot(
                        ob.pos_x - slot.pos_x,
                        ob.pos_y - slot.pos_y,
                ) <= self.cfg.PARALLEL_PARK_SLOT_OCCUPIED_DIST:
                    occupied = True
                    break
            if occupied:
                continue
            if d < best_d:
                best, best_d = slot, d
        return best if best is not None else fallback

    # [场景] 平行车道泊车 | 任务：建立车道坐标系（切向/法向/车道中心）
    def _pp_lane_frame(self, msg: SimCarMsg, pos: Vector3, yaw: float,
                       C: Vector3):
        """确定自车行驶线：推荐轨迹 → 自车/车位同时最近的静态车道。

        返回 ``(A0, U, width)``：A0 为车位中心 C 在行驶线上的垂足，
        U 为行驶线前进方向（已按自车车头方向定向），width 为车道宽度。
        """
        ego_fwd = Vector3(math.cos(yaw), math.sin(yaw), 0.0)
        D0 = self._vp_lane_direction(msg, pos, yaw)
        if D0.x * ego_fwd.x + D0.y * ego_fwd.y < 0.0:
            D0 = Vector3(-D0.x, -D0.y, 0.0)

        best = None
        best_score = float("inf")
        ego_lane_id = self._nearest_lane_id(pos)
        if self._static is not None:
            for road in self._static.roads:
                for lane in road.lanes:
                    lane_id = getattr(lane, "id", "") or ""
                    pts = getattr(lane, "path_points", []) or []
                    for i in range(len(pts) - 1):
                        a, b = pts[i], pts[i + 1]
                        seg = math.hypot(b.x - a.x, b.y - a.y)
                        if seg <= 1e-6:
                            continue
                        d2c, qx, qy = point_segment_closest(
                            C.x, C.y, a.x, a.y, b.x, b.y
                        )
                        if d2c < 1.2 * 1.2 or d2c > 7.0 * 7.0:
                            continue
                        # 自车所在车道的中心线可能很长，离车位最近的那段
                        # 不一定同时靠近自车；同一条车道直接认为是行驶线。
                        if ego_lane_id and lane_id == ego_lane_id:
                            d2e = 0.0
                        else:
                            d2e, _, _ = point_segment_closest(
                                pos.x, pos.y, a.x, a.y, b.x, b.y
                            )
                        if d2e > 3.5 * 3.5:
                            continue
                        score = math.sqrt(d2c) + 2.0 * math.sqrt(d2e)
                        if ego_lane_id and lane_id == ego_lane_id:
                            score -= 2.0
                        if score >= best_score:
                            continue
                        dx, dy = (b.x - a.x) / seg, (b.y - a.y) / seg
                        if dx * ego_fwd.x + dy * ego_fwd.y < 0.0:
                            dx, dy = -dx, -dy
                        best_score = score
                        best = (
                            Vector3(qx, qy, 0.0),
                            Vector3(dx, dy, 0.0),
                            float(getattr(lane, "width", 0.0) or 0.0),
                        )
        if best is not None:
            return best

        # 没有静态车道数据：用推荐轨迹切向/车头方向，在 C 上做垂足。
        along = (
            (C.x - pos.x) * D0.x + (C.y - pos.y) * D0.y
        )
        A0 = Vector3(
            pos.x + D0.x * along, pos.y + D0.y * along, 0.0,
        )
        return A0, D0, 0.0

    # [场景] 平行车道泊车 | 任务：生成倒车入库候选路径点列
    def _pp_build_path(self, start: Vector3, Ct: Vector3, U: Vector3,
                       V: Vector3, R: float, theta: float,
                       straight0: float, fs: float):
        """生成倒车 S 弯路径，返回 ``(path, body_end_idx)``。

        路径沿自车倒车行进方向排列：
            起点 start → 起始直段 → 圆弧 1 → 圆弧 2 → 入库直段 → Ct
            末尾再沿 -U 延伸 1.5m，仅作为纯追踪的前瞻目标。
        两段圆弧等半径、等转角，方向相反；起始/结束切向均为 -U。
        """
        t0 = math.atan2(-U.y, -U.x)
        sigma = 1.0 if (U.x * V.y - U.y * V.x) >= 0.0 else -1.0
        path = [Vector3(start.x, start.y, 0.0)]
        if straight0 > 1e-3:
            n = max(1, int(straight0 / 0.25) + 1)
            for k in range(1, n + 1):
                f = straight0 * k / n
                path.append(Vector3(
                    start.x - U.x * f, start.y - U.y * f, 0.0,
                ))
        p = path[-1]

        n_arc = max(8, int(abs(theta) / math.radians(2.0)) + 1)
        nx, ny = -math.sin(t0), math.cos(t0)
        O1 = Vector3(p.x + sigma * R * nx, p.y + sigma * R * ny, 0.0)
        a0 = math.atan2(p.y - O1.y, p.x - O1.x)
        for k in range(1, n_arc + 1):
            a = a0 + sigma * theta * k / n_arc
            path.append(Vector3(
                O1.x + R * math.cos(a), O1.y + R * math.sin(a), 0.0,
            ))
        p = path[-1]

        t1 = t0 + sigma * theta
        nx, ny = -math.sin(t1), math.cos(t1)
        O2 = Vector3(p.x - sigma * R * nx, p.y - sigma * R * ny, 0.0)
        a0 = math.atan2(p.y - O2.y, p.x - O2.x)
        for k in range(1, n_arc + 1):
            a = a0 - sigma * theta * k / n_arc
            path.append(Vector3(
                O2.x + R * math.cos(a), O2.y + R * math.sin(a), 0.0,
            ))
        p = path[-1]

        # 圆弧终点到 Ct 用直线收尾（正常应恰好是 fs 长、沿 -U）。
        rem = math.hypot(Ct.x - p.x, Ct.y - p.y)
        if rem > 1e-6:
            n = max(2, int(rem / 0.15) + 1)
            for k in range(1, n + 1):
                f = k / n
                path.append(Vector3(
                    p.x + (Ct.x - p.x) * f,
                    p.y + (Ct.y - p.y) * f, 0.0,
                ))
        else:
            path.append(Vector3(Ct.x, Ct.y, 0.0))
        body_end = len(path) - 1

        # 沿车位轴线向车位后方延伸，保证末端始终有前瞻目标。
        for k in range(1, 7):
            path.append(Vector3(
                Ct.x - U.x * (0.25 * k),
                Ct.y - U.y * (0.25 * k), 0.0,
            ))
        return path, body_end

    # [场景] 平行车道泊车 | 任务：计算带符号的矩形间距，用于路径碰撞校核
    def _pp_signed_rect_gap(self, msg: SimCarMsg, pos: Vector3,
                            yaw: float, ob) -> float:
        """自车与障碍物有向矩形的带符号余量：正值=间隙，负值=重叠深度。"""
        ego_l = max(1.0, msg.main_vehicle.length)
        ego_w = max(1.0, msg.main_vehicle.width)
        ob_l = getattr(ob, "length", 0.0) or 4.5
        ob_w = getattr(ob, "width", 0.0) or 1.8
        ob_yaw = -math.radians(getattr(ob, "ori_z", 0.0) or 0.0)

        # [平行车道泊车] 碰撞检测 | 任务：计算点到车身矩形的有符号间距，负值表示侵入
        def point_signed(px, py, cx, cy, cyaw, half_l, half_w):
            dx, dy = px - cx, py - cy
            c, s = math.cos(cyaw), math.sin(cyaw)
            lx = dx * c + dy * s
            ly = -dx * s + dy * c
            ox = abs(lx) - half_l
            oy = abs(ly) - half_w
            if ox <= 0.0 and oy <= 0.0:
                return max(ox, oy)
            return math.hypot(max(ox, 0.0), max(oy, 0.0))

        best = float("inf")
        c_e, s_e = math.cos(yaw), math.sin(yaw)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                px = (pos.x + c_e * sx * ego_l * 0.5
                      - s_e * sy * ego_w * 0.5)
                py = (pos.y + s_e * sx * ego_l * 0.5
                      + c_e * sy * ego_w * 0.5)
                best = min(best, point_signed(
                    px, py, ob.pos_x, ob.pos_y, ob_yaw,
                    ob_l * 0.5, ob_w * 0.5,
                ))
        c_o, s_o = math.cos(ob_yaw), math.sin(ob_yaw)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                px = (ob.pos_x + c_o * sx * ob_l * 0.5
                      - s_o * sy * ob_w * 0.5)
                py = (ob.pos_y + s_o * sx * ob_l * 0.5
                      + c_o * sy * ob_w * 0.5)
                best = min(best, point_signed(
                    px, py, pos.x, pos.y, yaw,
                    ego_l * 0.5, ego_w * 0.5,
                ))
        return best

    # [场景] 平行车道泊车 | 任务：评估候选路径与邻车/车位线的最小余量
    def _pp_path_clearance(self, msg: SimCarMsg,
                           path: list[Vector3]) -> float:
        """路径上车身与已停车辆的最小带符号矩形余量 m。"""
        vehicle_types = {
            ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
            ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
        }
        vehicles = [
            ob for ob in msg.obstacles if ob.type in vehicle_types
        ]
        if not vehicles or len(path) < 2:
            return float("inf")
        best = float("inf")
        stride = 2 if len(path) > 24 else 1
        for i in range(0, len(path) - 1, stride):
            p, q = path[i], path[i + 1]
            if math.hypot(q.x - p.x, q.y - p.y) < 1e-6:
                continue
            yaw_i = math.atan2(q.y - p.y, q.x - p.x)
            for ob in vehicles:
                best = min(
                    best,
                    self._pp_signed_rect_gap(msg, p, yaw_i, ob),
                )
        return best

    # [场景] 平行车道泊车 | 任务：判断车身是否完全进入车位框线
    def _pp_inside(self, msg: SimCarMsg, pos: Vector3, yaw: float,
                   C: Vector3, U: Vector3, V: Vector3,
                   hu: float, hv: float, margin: float) -> bool:
        """检查自车四角是否完整落在平行车位框线内。"""
        ego_l = max(1.0, msg.main_vehicle.length)
        ego_w = max(1.0, msg.main_vehicle.width)
        c, s = math.cos(yaw), math.sin(yaw)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                px = pos.x + c * sx * ego_l * 0.5 - s * sy * ego_w * 0.5
                py = pos.y + s * sx * ego_l * 0.5 + c * sy * ego_w * 0.5
                dx, dy = px - C.x, py - C.y
                along = dx * U.x + dy * U.y
                lat = dx * V.x + dy * V.y
                if (abs(along) > hu - margin
                        or abs(lat) > hv - margin):
                    return False
        return True

    # [场景] 平行车道泊车 | 任务：计算倒车走廊内最小障碍物余量
    def _pp_corridor_min_clearance(self, msg: SimCarMsg, pos: Vector3,
                                   yaw: float, path: list[Vector3],
                                   i: int, t: float,
                                   ahead: float = 4.0) -> float:
        """倒车方向走廊内（当前点到前方 4m）的最小车身余量 m。

        只检查即将经过的路径段，避免把车道一侧的邻车当成倒车障碍，
        导致起步阶段被误判为“贴车”而卡死。
        """
        if len(path) < 2:
            return float("inf")
        vehicle_types = {
            ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
            ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
        }
        vehicles = [
            ob for ob in msg.obstacles if ob.type in vehicle_types
        ]
        if not vehicles:
            return float("inf")
        best = float("inf")
        d = 0.0
        while d <= ahead + 1e-6:
            p = point_along_trajectory(path, i, t, d)
            q = point_along_trajectory(path, i, t, d + 0.4)
            if math.hypot(q.x - p.x, q.y - p.y) > 1e-6:
                yaw_i = math.atan2(q.y - p.y, q.x - p.x)
            else:
                yaw_i = yaw
            for ob in vehicles:
                best = min(
                    best,
                    self._pp_signed_rect_gap(msg, p, yaw_i, ob),
                )
            d += 0.5
        return best

    # [场景] 平行车道泊车 | 任务：逐条试算候选路径，保留最安全方案
    def _pp_try_path(self, msg: SimCarMsg, start: Vector3, Ct: Vector3,
                     U: Vector3, V: Vector3, R: float, fs: float,
                     dlon: float):
        """按给定半径尝试生成路径，返回 (score_key, path, body, theta...)."""
        dlat = (start.x - Ct.x) * V.x + (start.y - Ct.y) * V.y
        if dlat <= 0.20:
            return None
        c = 1.0 - dlat / (2.0 * max(R, 1e-6))
        if c < -1.0 or c > 1.0:
            return None
        theta = math.acos(c)
        larc = 2.0 * R * math.sin(theta)
        if larc > dlon + 1e-6:
            return None
        fs_use = min(fs, max(0.0, dlon - larc))
        straight0 = max(0.0, dlon - larc - fs_use)
        path, body_end = self._pp_build_path(
            start, Ct, U, V, R, theta, straight0, fs_use,
        )
        clear = self._pp_path_clearance(msg, path[:body_end + 1])
        # 倒车时车头会向车道另一侧外摆。斜坡泊车必须把整条路径的
        # 车身矩形到双黄线的余量纳入选路，否则会选到“避开邻车但
        # 车头压线”的路径；平行泊车（2.22）保持原选路逻辑不变。
        if self.scene_kind == SceneKind.SLOPE_PARK:
            line_clear = self._park_vertical_path_line_clearance(
                path[:body_end + 1], msg)
        else:
            line_clear = float("inf")
        if (clear >= self.cfg.PARALLEL_PARK_PLAN_CLEAR_MIN
                and line_clear >= 0.15):
            tier = 0
            # 余量达到 0.20m 后再追求更舒服的半径/入库直段，
            # 避免为了毫米级余量选到最难跟踪的紧凑路径。
            key = (
                tier, -min(clear, 0.20), -min(line_clear, 0.20),
                abs(R - 4.2), abs(fs_use - 0.40),
                abs(straight0), R,
            )
        elif clear >= 0.02 and line_clear >= 0.05:
            tier = 1
            key = (
                tier, -clear, -line_clear, abs(R - 3.8),
                abs(fs_use - 0.35), abs(straight0), R,
            )
        else:
            tier = 2
            key = (
                tier, -clear, -line_clear, abs(R - 3.5),
                abs(fs_use - 0.30), abs(straight0), R,
            )
        return (key, path, body_end, R, theta, straight0, fs_use,
                clear, line_clear)

    # [场景] 平行车道泊车 | 任务：完成车位选择→路径生成→安全校核的整体规划
    def _pp_plan(self, msg: SimCarMsg, pos: Vector3, yaw: float) -> bool:
        """第一次规划：选空位、定车道线与倒车起点，生成名义 S 弯路径。"""
        if self._pp_planned:
            return True

        ep = self._target_point(msg)
        slot = self._pp_pick_slot(msg, ep)
        if slot is not None:
            C = Vector3(slot.pos_x, slot.pos_y, 0.0)
        elif ep is not None:
            C = Vector3(ep.x, ep.y, 0.0)
        else:
            return False

        geom = self._pp_lane_frame(msg, pos, yaw, C)
        if geom is None:
            return False
        A0, U, width = geom
        vx, vy = A0.x - C.x, A0.y - C.y
        dlat_full = math.hypot(vx, vy)
        if dlat_full < 1.0 or dlat_full > 7.0:
            return False
        V = Vector3(vx / dlat_full, vy / dlat_full, 0.0)
        self._pp_lane_width = width

        hu, hv = (3.0, 1.25) if slot is None else self._pp_slot_extents(
            slot, U, V,
        )
        ego_w = max(1.0, msg.main_vehicle.width)
        bias_cap = max(0.0, hv - 0.5 * ego_w
                       - self.cfg.PARALLEL_PARK_SLOT_MARGIN - 0.02)
        bias_candidates = []
        for b in (
            self.cfg.PARALLEL_PARK_LANE_BIAS, 0.10, 0.18, 0.30,
            bias_cap,
        ):
            b = round(min(b, bias_cap), 3)
            if b >= 0.0 and b not in bias_candidates:
                bias_candidates.append(b)
        r_candidates = [
            self.cfg.PARALLEL_PARK_ARC_RADIUS_PREF,
            self.cfg.PARALLEL_PARK_ARC_RADIUS_MAX,
            5.2, 4.8, 4.4, 4.2, 4.0, 3.8, 3.6, 3.4, 3.2, 3.0,
            self.cfg.PARALLEL_PARK_ARC_RADIUS_MIN,
        ]
        fs_candidates = [0.20, 0.35, 0.50, 0.70, 0.90]
        best = None
        for bias in bias_candidates:
            Ct = Vector3(
                C.x + V.x * bias, C.y + V.y * bias, 0.0,
            )
            dlat = dlat_full - bias
            if dlat < 0.40:
                continue
            # 半径下限由“单段圆弧最大转角”决定；再叠加车辆可执行的
            # 舒适下限。
            theta_max = math.radians(
                self.cfg.PARALLEL_PARK_ARC_MAX_ANGLE
            )
            r_min_angle = dlat / max(
                2.0 * (1.0 - math.cos(theta_max)), 1e-6,
            )
            r_lo = max(
                self.cfg.PARALLEL_PARK_ARC_RADIUS_MIN, r_min_angle,
            )
            r_hi = max(
                r_lo, self.cfg.PARALLEL_PARK_ARC_RADIUS_MAX,
            )
            seen = set()
            for R in r_candidates:
                if (R < self.cfg.PARALLEL_PARK_ARC_RADIUS_MIN - 1e-6
                        or R > r_hi + 1e-6):
                    continue
                R = round(R, 3)
                if R in seen:
                    continue
                seen.add(R)
                c = 1.0 - dlat / (2.0 * R)
                if c < -1.0 or c > 1.0:
                    continue
                theta = math.acos(c)
                larc = 2.0 * R * math.sin(theta)
                for fs in fs_candidates:
                    span = max(
                        larc + fs,
                        self.cfg.PARALLEL_PARK_MIN_SPAN,
                    )
                    if span > self.cfg.PARALLEL_PARK_MAX_SPAN + 1e-6:
                        continue
                    S = Vector3(
                        A0.x + U.x * span, A0.y + U.y * span, 0.0,
                    )
                    trial = self._pp_try_path(
                        msg, S, Ct, U, V, R, fs, span,
                    )
                    if trial is None:
                        continue
                    if best is None or trial[0] < best[0]:
                        best = trial + (
                            S, span, A0, C, U, V, hu, hv, bias, Ct,
                        )

        if best is None:
            return False

        (_key, path, body_end, R, theta, straight0, fs_use, clear,
         line_clear, S, span, A0, C, U, V, hu, hv, bias, Ct) = best
        self._pp_C = C
        self._pp_Ct = Ct
        self._pp_U = U
        self._pp_V = V
        self._pp_A0 = A0
        self._pp_S = S
        self._pp_slot = slot
        self._pp_R = R
        self._pp_theta = math.degrees(theta)
        self._pp_span = span
        self._pp_final_yaw = math.atan2(U.y, U.x)
        self._pp_path = path
        self._pp_body_end = body_end
        self._pp_hu = hu
        self._pp_hv = hv
        self._pp_plan_clearance = clear
        self._pp_plan_line_clear = line_clear
        self._pp_phase = "FWD"
        self._pp_planned = True

        print(
            f"[{self._pp_name()}] 路径规划: "
            f"slot=({C.x:.1f},{C.y:.1f}) "
            f"Ct=({Ct.x:.1f},{Ct.y:.1f}) "
            f"lat={dlat_full:.2f}m bias={bias:.2f}m "
            f"U=({U.x:.2f},{U.y:.2f}) "
            f"R={R:.2f}m theta={self._pp_theta:.1f}deg "
            f"span={span:.2f}m fs={fs_use:.2f}m straight0={straight0:.2f}m "
            f"plan_clear={clear:.2f}m line_clear={line_clear:.2f}m "
            f"start=({S.x:.1f},{S.y:.1f})"
        )
        if clear < self.cfg.PARALLEL_PARK_PLAN_CLEAR_MIN:
            print(
                f"[{self._pp_name()}] 警告：没有找到完全避开邻车的倒车路径，"
                f"最大余量 {clear:.2f}m，倒车将保持低速"
            )
        if line_clear < 0.15:
            print(
                f"[{self._pp_name()}] 警告：倒车路径车头距双黄线仅 "
                f"{line_clear:.2f}m，运行时将回正方向并降速"
            )
        return True

    # [场景] 平行车道泊车 | 任务：卡滞或偏差过大时从当前位姿重规划
    def _pp_replan_from_pose(self, msg: SimCarMsg, pos: Vector3,
                             yaw: float) -> bool:
        """换倒挡时按实际位姿重新生成路径，消除停车误差。"""
        if (not self._pp_planned or self._pp_Ct is None
                or self._pp_U is None or self._pp_V is None):
            return False
        Ct = self._pp_Ct
        U = self._pp_U
        V = self._pp_V
        dlat = (pos.x - Ct.x) * V.x + (pos.y - Ct.y) * V.y
        dlon = (pos.x - Ct.x) * U.x + (pos.y - Ct.y) * U.y
        if dlat <= 0.20 or dlon <= 1.0:
            return False
        r_min = self.cfg.PARALLEL_PARK_ARC_RADIUS_MIN
        r_candidates = [
            self._pp_R,
            self.cfg.PARALLEL_PARK_ARC_RADIUS_MAX,
            self.cfg.PARALLEL_PARK_ARC_RADIUS_PREF,
            5.2, 4.8, 4.4, 4.0, 3.6, 3.2, 3.0, r_min,
        ]
        seen = set()
        best = None
        for R in r_candidates:
            if R < 2.8:
                continue
            R = round(R, 3)
            if R in seen:
                continue
            seen.add(R)
            c = 1.0 - dlat / (2.0 * R)
            if c < -1.0 or c > 1.0:
                continue
            theta = math.acos(c)
            larc = 2.0 * R * math.sin(theta)
            if larc > dlon + 1e-6:
                continue
            fs = min(
                self.cfg.PARALLEL_PARK_FINAL_STRAIGHT,
                max(0.0, dlon - larc),
            )
            trial = self._pp_try_path(
                msg, pos, Ct, U, V, R, fs, dlon,
            )
            if trial is None:
                continue
            if best is None or trial[0] < best[0]:
                best = trial

        if best is None:
            return False
        (_key, path, body_end, R, theta, straight0, fs_use, clear,
         line_clear) = best
        # 名义路径本来就避开了邻车时，不因为几十厘米的停车误差换成
        # 一条更贴车的路径。
        if (math.isfinite(self._pp_plan_clearance)
                and self._pp_plan_clearance
                >= self.cfg.PARALLEL_PARK_PLAN_CLEAR_MIN
                and clear < self._pp_plan_clearance - 0.05):
            return False
        # 名义路径车头离黄线够远时，不要换成会让车头扫线的路径。
        if (math.isfinite(self._pp_plan_line_clear)
                and self._pp_plan_line_clear >= 0.15
                and line_clear < 0.10):
            return False
        self._pp_R = R
        self._pp_theta = math.degrees(theta)
        self._pp_path = path
        self._pp_body_end = body_end
        self._pp_plan_clearance = clear
        self._pp_plan_line_clear = line_clear
        logging.info(
            f"[{self._pp_name()}] 按实际位姿规划倒车路径: "
            f"R={R:.2f}m theta={self._pp_theta:.1f}deg "
            f"straight0={straight0:.2f}m fs={fs_use:.2f}m "
            f"clear={clear:.2f}m line_clear={line_clear:.2f}m"
        )
        return True

    # [场景] 平行车道泊车 | 任务：周期输出泊车阶段、余量与误差日志
    def _pp_log(self, msg: SimCarMsg, pos: Vector3, yaw: float,
                dC: float, aligned: bool, inside: bool) -> None:
        """每秒写一次泊车过程日志，便于回放和调参。"""
        t = msg.scene_status.used_time
        if t - self._pp_log_t < 1.0:
            return
        self._pp_log_t = t
        slot_text = (
            f"({self._pp_C.x:.1f},{self._pp_C.y:.1f})"
            if self._pp_C is not None else "none"
        )
        logging.info(
            f"[{self._pp_name()}调试] t=%.1f x=%.2f y=%.2f yaw=%.1f "
            "v=%.2f a=%+.2f max|a|=%.2f phase=%s planned=%s slot=%s "
            "dC=%.2f dlon=%+.2f dlat=%+.2f hdg=%.1f "
            "corridor=%.2f clear=%.2f rev_max=%.2f holds=%.1f "
            "adj=%d inside=%s aligned=%s",
            t, pos.x, pos.y, math.degrees(yaw),
            msg.main_vehicle.speed, self._accel_f,
            self._max_abs_accel, self._pp_phase, self._pp_planned,
            slot_text, dC,
            (pos.x - self._pp_Ct.x) * self._pp_U.x
            + (pos.y - self._pp_Ct.y) * self._pp_U.y
            if self._pp_Ct is not None and self._pp_U is not None else 0.0,
            (pos.x - self._pp_Ct.x) * self._pp_V.x
            + (pos.y - self._pp_Ct.y) * self._pp_V.y
            if self._pp_Ct is not None and self._pp_V is not None else 0.0,
            math.degrees(self._pp_heading_error),
            self._pp_corridor_clearance, self._pp_min_clearance,
            self._pp_max_reverse_speed * 3.6, self._pp_hold_time,
            self._pp_adjust_count, inside, aligned,
        )

    # [场景] 平行车道泊车 | 任务：进入揉库调整阶段
    def _pp_begin_adjust(self, pos: Vector3, now: float):
        """进入揉库：先停稳，再沿车道向前拉出一小段。"""
        self._pp_adjust_count += 1
        self._pp_adjust_start_pos = Vector3(pos.x, pos.y, 0.0)
        self._pp_adjust_time = 0.0
        self._pp_stuck_time = 0.0
        self._pp_stop_next = "ADJ"
        self._pp_phase = "ADJ_STOP"
        self._pp_rev_target_f = None
        self._target_speed_f = None
        logging.info(
            f"[{self._pp_name()}] 揉库: count=%d dC=%.2fm t=%.1fs",
            self._pp_adjust_count, self._pp_stop_distance, now,
        )

    # [场景] 平行车道泊车 | 任务：揉库前进前先停稳
    def _pp_adjust_stop_step(self, msg: SimCarMsg) -> VehicleControl:
        """揉库前后先刹停，避免直接切换前进/倒车造成加速度尖峰。"""
        vc = VehicleControl()
        vc.gear = (
            GearMode.REVERSE
            if msg.main_vehicle.speed < -0.01 else GearMode.DRIVE
        )
        vc.throttle = 0.0
        vc.brake = (
            max(self.cfg.PARALLEL_PARK_BRAKE, 0.55)
            if self.scene_kind == SceneKind.SLOPE_PARK
            else self.cfg.PARALLEL_PARK_BRAKE
        )
        vc.steering = 0.0
        self._last_target_speed = 0.0
        if abs(msg.main_vehicle.speed) <= 0.06:
            if self._pp_stop_next == "REV":
                self._pp_phase = "REV"
                self._pp_rev_target_f = None
                self._target_speed_f = None
                self._pp_replan_from_pose(
                    msg, ego_pos(msg), ego_yaw_rad(msg),
                )
                self._pp_adjust_cooldown = (
                    msg.scene_status.used_time
                    + self.cfg.PARALLEL_PARK_ADJUST_COOLDOWN
                )
            else:
                self._pp_phase = "ADJ"
                self._pp_adjust_time = 0.0
                self._pp_adjust_start_pos = ego_pos(msg)
                self._target_speed_f = None
        self._max_speed = max(
            self._max_speed, abs(msg.main_vehicle.speed)
        )
        self._max_abs_accel = max(
            self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
        )
        return vc

    # [场景] 平行车道泊车 | 任务：低速前进/后退微调车位内姿态
    def _pp_adjust_step(self, msg: SimCarMsg, D: Vector3) -> VehicleControl:
        """揉库前进：沿车道方向拉出一小段，重新获得倒车角度。"""
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        pos = ego_pos(msg)
        speed = abs(msg.main_vehicle.speed)
        if speed < 0.6:
            start_throttle = (
                self.cfg.SLOPE_PARK_START_THROTTLE
                if self.scene_kind == SceneKind.SLOPE_PARK
                else self.cfg.PARALLEL_PARK_START_THROTTLE
            )
            self._throttle_cap = max(
                self._throttle_cap, start_throttle,
            )
        traj = [
            Vector3(pos.x - D.x * 2.0, pos.y - D.y * 2.0, 0.0),
            Vector3(pos.x + D.x * 6.0, pos.y + D.y * 6.0, 0.0),
        ]
        if self.scene_kind == SceneKind.SLOPE_PARK:
            err_v = (
                self.cfg.PARALLEL_PARK_ADJUST_SPEED
                - msg.main_vehicle.speed
            )
            # 揉库也是匀速小油门，避免大油门造成加速度尖峰。
            if err_v > 0.03:
                vc.throttle = min(0.20, 0.04 + 0.15 * err_v)
                vc.brake = 0.0
            elif err_v < -0.03:
                vc.throttle = 0.0
                vc.brake = min(0.50, 0.05 + 0.25 * (-err_v))
            else:
                vc.throttle = 0.05
                vc.brake = 0.0
            vc.steering = steering_control(
                pos, ego_yaw_rad(msg), speed, traj, self.cfg,
            )
            # 揉库拉出时同样守双黄线。
            self._park_line_guard(msg, vc)
            self._park_vertical_line_guard(msg, vc)
            self._max_speed = max(self._max_speed, speed)
            self._max_abs_accel = max(
                self._max_abs_accel,
                abs(self._a_raw), abs(self._accel_f),
            )
        else:
            vc = self._control_speed_regulated(
                msg,
                self.cfg.PARALLEL_PARK_ADJUST_SPEED,
                u_turn=False,
                trajectory_override=traj,
                decel_limit=self.cfg.PARALLEL_PARK_DECEL,
                accel_limit=self.cfg.PARALLEL_PARK_ACCEL,
            )
        vc.gear = GearMode.DRIVE
        self._pp_adjust_time += self._dt
        moved = 0.0
        if self._pp_adjust_start_pos is not None:
            moved = distance_2d(pos, self._pp_adjust_start_pos)
        if (moved >= self.cfg.PARALLEL_PARK_ADJUST_DIST
                or self._pp_adjust_time
                >= self.cfg.PARALLEL_PARK_ADJUST_TIME
                or (speed < 0.03 and self._pp_adjust_time > 0.8)):
            self._pp_stop_next = "REV"
            self._pp_phase = "ADJ_STOP"
            self._pp_rev_target_f = None
            self._target_speed_f = None
        self._last_target_speed = self.cfg.PARALLEL_PARK_ADJUST_SPEED
        return vc

    # [场景] 平行车道泊车 | 任务：沿车道驶到空位前方准备点并停稳
    def _pp_approach_step(self, msg: SimCarMsg, pos: Vector3,
                          D: Vector3, A0: Vector3,
                          S: Vector3) -> VehicleControl:
        """沿车道前进到空位前方的倒车起始点 S，并停稳换倒挡。"""
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        slope = self.scene_kind == SceneKind.SLOPE_PARK
        speed = msg.main_vehicle.speed
        remain = (S.x - pos.x) * D.x + (S.y - pos.y) * D.y
        self._last_target_speed = 0.0

        # 已到/越过起点（允许少量过冲）：先停稳，再按实际位姿重规划。
        # 制动距离按当前车速动态计算，避免高速冲过 S 点后再急刹。
        stop_dist = (
            speed * speed / max(2.0 * self.cfg.PARALLEL_PARK_DECEL, 1e-3)
            + 0.15
        )
        if remain <= max(0.20, stop_dist):
            vc.throttle = 0.0
            vc.brake = (
                max(self.cfg.PARALLEL_PARK_BRAKE, 0.55) if slope
                else self.cfg.PARALLEL_PARK_BRAKE
            )
            vc.steering = 0.0
            self._max_speed = max(self._max_speed, abs(speed))
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
            )
            if abs(speed) <= 0.10:
                self._pp_phase = "REV"
                self._pp_rev_target_f = None
                self._target_speed_f = None
                self._pp_stuck_time = 0.0
                if not self._pp_replan_from_pose(msg, pos, ego_yaw_rad(msg)):
                    logging.info(
                        f"[{self._pp_name()}] 实际位姿重规划失败，沿用名义路径"
                    )
            return vc

        # 车道中心线上的虚拟直线轨迹，纯追踪只做轻微回中。
        along = (pos.x - A0.x) * D.x + (pos.y - A0.y) * D.y
        start = Vector3(
            A0.x + D.x * min(along - 8.0, -5.0),
            A0.y + D.y * min(along - 8.0, -5.0), 0.0,
        )
        end = Vector3(S.x + D.x * 2.0, S.y + D.y * 2.0, 0.0)
        if ((end.x - start.x) * D.x
                + (end.y - start.y) * D.y) <= 1.0:
            start = Vector3(
                pos.x - D.x * 8.0, pos.y - D.y * 8.0, 0.0,
            )
        approach_max = (
            self.cfg.SLOPE_PARK_APPROACH_SPEED if slope
            else self.cfg.PARALLEL_PARK_APPROACH_SPEED
        )
        target = clamp(
            0.9 * remain,
            self.cfg.PARALLEL_PARK_APPROACH_MIN_SPEED,
            approach_max,
        )
        # 距离收敛曲线，保证在 S 点前能平稳停住。
        stop_profile = math.sqrt(
            2.0 * self.cfg.PARALLEL_PARK_DECEL * max(remain - 0.2, 0.0)
        ) + 0.10
        target = min(target, stop_profile)
        if speed < 0.6:
            start_throttle = (
                self.cfg.SLOPE_PARK_START_THROTTLE if slope
                else self.cfg.PARALLEL_PARK_START_THROTTLE
            )
            self._throttle_cap = max(
                self._throttle_cap, start_throttle,
            )
        if slope:
            # 下坡时重力会推着车走，刹车能力也要提前放开。
            self._brake_cap = max(self._brake_cap, 0.45)
            # 匀速爬坡：小增益 + 低上限 + 踏板变化率限制。
            # 原来的 0.18+1.8*err（最高 0.45）在这个仿真里会让车速
            # 单帧冲到 4m/s（a_f>10），这里改成缓慢爬升的小油门。
            err_v = target - speed
            if err_v > 0.03:
                thr = min(0.30, 0.05 + 0.25 * err_v)
                brk = 0.0
            elif err_v < -0.03:
                thr = 0.0
                brk = min(0.50, 0.05 + 0.30 * (-err_v))
            else:
                # 保持小油门抵消坡道重力，维持匀速。
                thr = 0.06
                brk = 0.0
            prev_thr = getattr(self, "_pp_slope_thr", 0.0)
            prev_brk = getattr(self, "_pp_slope_brk", 0.0)
            thr = max(prev_thr - 0.02, min(prev_thr + 0.02, thr))
            brk = max(prev_brk - 0.03, min(prev_brk + 0.03, brk))
            self._pp_slope_thr = thr
            self._pp_slope_brk = brk
            vc.throttle, vc.brake = thr, brk
            if self._accel_f > self.cfg.ACCEL_GUARD:
                vc.throttle = 0.0
            elif self._accel_f < -self.cfg.DECEL_GUARD:
                vc.brake = 0.0
            vc.steering = steering_control(
                pos, ego_yaw_rad(msg), speed, [start, end], self.cfg,
            )
            # 斜坡接近段同样守住双黄线：先向安全侧修正，再按余量限速。
            if self.scene_kind == SceneKind.SLOPE_PARK:
                self._park_line_guard(msg, vc)
                self._park_vertical_line_guard(msg, vc)
            vc.gear = GearMode.DRIVE
            self._last_target_speed = target
            self._max_speed = max(self._max_speed, abs(speed))
            self._max_abs_accel = max(
                self._max_abs_accel,
                abs(self._a_raw), abs(self._accel_f),
            )
            over = max(0.0, abs(speed) * 3.6 - self._scoring_limit_kmh)
            self._max_over_limit_kmh = max(
                self._max_over_limit_kmh, over,
            )
            return vc
        vc = self._control_speed_regulated(
            msg, target, u_turn=False,
            trajectory_override=[start, end],
            decel_limit=self.cfg.PARALLEL_PARK_DECEL,
            accel_limit=self.cfg.PARALLEL_PARK_ACCEL,
        )
        vc.gear = GearMode.DRIVE
        self._last_target_speed = target
        over = max(0.0, abs(speed) * 3.6 - self._scoring_limit_kmh)
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        return vc

    # [场景] 平行车道泊车 | 任务：后轴纯追踪 S 形倒车入库，末端降速蠕行
    def _pp_reverse_step(self, msg: SimCarMsg, pos: Vector3,
                         yaw: float, speed: float, dC: float,
                         corridor_clear: float) -> VehicleControl:
        """倒车跟踪 S 弯：纯追踪 + 横向误差反馈 + 末端轴向对准。"""
        vc = VehicleControl()
        slope = self.scene_kind == SceneKind.SLOPE_PARK
        path = self._pp_path
        i, t, _, cross, _ = closest_segment_projection(path, pos)
        i = int(clamp(i, 0, max(0, len(path) - 2)))
        if dC < 0.8:
            look = self.cfg.PARALLEL_PARK_MIN_STEER_LOOKAHEAD
        elif dC < 1.6:
            look = 0.5 * (
                self.cfg.PARALLEL_PARK_STEER_LOOKAHEAD
                + self.cfg.PARALLEL_PARK_MIN_STEER_LOOKAHEAD
            )
        else:
            look = self.cfg.PARALLEL_PARK_STEER_LOOKAHEAD
        target_pt = point_along_trajectory(path, i, t, look)
        rev_yaw = norm_angle(yaw + math.pi)
        theta = math.atan2(target_pt.y - pos.y, target_pt.x - pos.x)
        err = norm_angle(theta - rev_yaw)
        steer_pp = clamp(
            math.degrees(err) / 45.0
            * self.cfg.PARALLEL_PARK_STEER_GAIN,
            -1.0, 1.0,
        )
        steer = clamp(
            steer_pp - self.cfg.PARALLEL_PARK_CROSS_GAIN * cross,
            -1.0, 1.0,
        )

        final_yaw = self._pp_final_yaw
        Ct = self._pp_Ct
        V = self._pp_V
        lateral_axis = 0.0
        if Ct is not None and V is not None:
            lateral_axis = (
                (pos.x - Ct.x) * V.x + (pos.y - Ct.y) * V.y
            )
        heading_err = abs(norm_angle(final_yaw - yaw))

        # 末端逐渐从纯追踪切换到“沿车位轴线摆正”。
        if dC <= self.cfg.PARALLEL_PARK_ALIGN_DIST:
            e_theta = norm_angle(final_yaw - yaw)
            steer_axis = clamp(
                math.degrees(e_theta) / 45.0
                * self.cfg.PARALLEL_PARK_ALIGN_HEADING_GAIN
                + self.cfg.PARALLEL_PARK_ALIGN_CROSS_GAIN * lateral_axis,
                -1.0, 1.0,
            )
            w = clamp(
                1.0 - dC / max(self.cfg.PARALLEL_PARK_ALIGN_DIST, 1e-3),
                0.0, 1.0,
            )
            steer = clamp(
                (1.0 - w) * steer + w * steer_axis, -1.0, 1.0,
            )
        if (dC <= 0.55
                and heading_err <= math.radians(
                    self.cfg.PARALLEL_PARK_HEADING_TOL
                )
                and abs(lateral_axis) <= 0.20):
            steer = 0.0

        spd = abs(speed)
        self._pp_max_reverse_speed = max(
            self._pp_max_reverse_speed, spd,
        )
        raw_target = (
            self.cfg.SLOPE_PARK_REVERSE_SPEED if slope
            else self.cfg.PARALLEL_PARK_REVERSE_SPEED
        )
        if dC <= self.cfg.PARALLEL_PARK_ENTRY_DIST:
            raw_target = min(
                raw_target,
                self.cfg.PARALLEL_PARK_REVERSE_ENTRY_SPEED,
            )
        if dC <= self.cfg.PARALLEL_PARK_CREEP_DIST:
            raw_target = min(
                raw_target,
                self.cfg.PARALLEL_PARK_REVERSE_CREEP_SPEED,
            )
        if corridor_clear <= self.cfg.PARALLEL_PARK_CLEAR_SLOW:
            raw_target = min(
                raw_target, self.cfg.PARALLEL_PARK_CLEAR_SPEED,
            )
        # 车位/邻车几何很紧时，规划路径可能只有很小的余量甚至轻微
        # 重叠。此时不要原地卡死：允许以约 0.10m/s 蠕行通过，同时仍由
        # 揉库逻辑寻找重新对位的机会。
        # 斜坡场景路面/邻车几何通常更紧，且重力会让车持续贴向一侧：
        # 即使规划余量略大，也允许低速蠕行，由揉库逻辑兜底，避免原地卡死。
        unsafe_plan = (
            slope or self._pp_plan_clearance
            < self.cfg.PARALLEL_PARK_PLAN_CLEAR_MIN
        )
        if unsafe_plan and corridor_clear <= self.cfg.PARALLEL_PARK_CLEAR_STOP:
            raw_target = min(raw_target, 0.10)
            if slope:
                # 坡道上 0.10m/s 的油门不足以克服重力，保留一点爬坡速度。
                raw_target = max(raw_target, 0.16)
        raw_target = min(
            raw_target,
            self.cfg.PARALLEL_PARK_REVERSE_MAX_KMH / 3.6,
        )
        up_rate = (
            self.cfg.SLOPE_PARK_REVERSE_TARGET_UP if slope
            else self.cfg.PARALLEL_PARK_REVERSE_TARGET_UP
        )
        down_rate = (
            self.cfg.SLOPE_PARK_REVERSE_TARGET_DOWN if slope
            else self.cfg.PARALLEL_PARK_REVERSE_TARGET_DOWN
        )
        if self._pp_rev_target_f is None:
            # 不能直接用 min(spd, target)：倒车起步时 spd=0，会把目标
            # 永久锁在 0。先给一个很小的初值，再由下面的速率限制爬升。
            # 同时清零上一阶段留下的坡道油门/刹车/方向，避免起步跳变。
            self._pp_slope_thr = 0.0
            self._pp_slope_brk = 0.0
            self._pp_slope_steer = 0.0
            self._pp_rev_target_f = min(
                spd + up_rate * self._dt,
                raw_target,
            )
        else:
            self._pp_rev_target_f = clamp(
                raw_target,
                self._pp_rev_target_f - down_rate * self._dt,
                self._pp_rev_target_f + up_rate * self._dt,
            )
        target = self._pp_rev_target_f

        along_err = 0.0
        if Ct is not None and self._pp_U is not None:
            along_err = (
                (pos.x - Ct.x) * self._pp_U.x
                + (pos.y - Ct.y) * self._pp_U.y
            )

        if (dC <= self.cfg.PARALLEL_PARK_STOP_GAP
                or along_err < -0.06
                or (corridor_clear <= self.cfg.PARALLEL_PARK_CLEAR_STOP
                    and not unsafe_plan)):
            vc.throttle = 0.0
            vc.brake = (
                self.cfg.SLOPE_PARK_REVERSE_BRAKE_MAX if slope
                else self.cfg.PARALLEL_PARK_REVERSE_BRAKE_MAX
            )
            vc.steering = steer
            vc.gear = GearMode.REVERSE
            self._last_target_speed = 0.0
            self._record_line_margin(msg, pos)
            self._max_speed = max(self._max_speed, spd)
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
            )
            return vc

        if slope:
            # 匀速倒车：小增益 + 低上限 + 踏板变化率限制。
            # 原来 0.15+1.8*err / 0.12+3.0*err 会让车速在 0.1~1.2m/s
            # 之间来回跳（实测 a_f 超过 5），这里改成缓慢调节。
            err_v = target - spd
            if err_v > 0.02:
                thr = min(0.26, 0.04 + 0.22 * err_v)
                brk = 0.0
            elif err_v < -0.02:
                thr = 0.0
                brk = min(0.50, 0.05 + 0.30 * (-err_v))
            else:
                # 保持小油门，抵消坡道重力造成的溜车趋势。
                thr = 0.05
                brk = 0.0
            prev_thr = getattr(self, "_pp_slope_thr", 0.0)
            prev_brk = getattr(self, "_pp_slope_brk", 0.0)
            thr = max(prev_thr - 0.02, min(prev_thr + 0.02, thr))
            brk = max(prev_brk - 0.03, min(prev_brk + 0.03, brk))
            self._pp_slope_thr = thr
            self._pp_slope_brk = brk
            vc.throttle, vc.brake = thr, brk
        else:
            e = spd - target
            if e > 0.03:
                vc.throttle = 0.0
                vc.brake = clamp(
                    0.08 + 0.30 * e, 0.0,
                    self.cfg.PARALLEL_PARK_REVERSE_BRAKE_MAX,
                )
            elif e < -0.03:
                vc.throttle = clamp(
                    0.10 + 0.20 * (-e), 0.0,
                    self.cfg.PARALLEL_PARK_REVERSE_THROTTLE_MAX,
                )
                vc.brake = 0.0
            else:
                vc.throttle = 0.0
                vc.brake = 0.0
        if self._accel_f > self.cfg.ACCEL_GUARD:
            vc.throttle = 0.0
        elif self._accel_f < -self.cfg.DECEL_GUARD:
            vc.brake = 0.0
        vc.steering = steer
        if slope:
            # 方向盘幅度收小：窄坡道上纯追踪容易打大方向，车头和外摆
            # 都太大。先按 0.80 缩放，再限幅到 ±0.65，并限制每帧变化
            # 量，让倒车入库的方向更平顺。
            vc.steering = clamp(vc.steering * 0.80, -0.65, 0.65)
            prev_steer = getattr(self, "_pp_slope_steer", 0.0)
            vc.steering = clamp(
                vc.steering, prev_steer - 0.10, prev_steer + 0.10)
            self._pp_slope_steer = vc.steering
            # 斜坡倒车守双黄线：车头外摆接近黄线时回正方向并降速，
            # 贴住则刹停，避免车身扫线扣 20 分。
            line_clear = self._park_vertical_pose_line_clearance(
                msg, pos, yaw)
            if line_clear < 0.20:
                fade = clamp((line_clear - 0.05) / 0.15, 0.0, 1.0)
                vc.steering *= fade
                vc.throttle = min(vc.throttle, 0.08)
                vc.brake = max(
                    vc.brake, min(0.3, (0.20 - line_clear) * 2.0))
            if line_clear < 0.05:
                vc.throttle = 0.0
                vc.brake = max(vc.brake, 0.6)
        vc.gear = GearMode.REVERSE
        self._last_target_speed = target
        self._record_line_margin(msg, pos)
        self._max_speed = max(self._max_speed, spd)
        self._max_abs_accel = max(
            self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
        )
        return vc

    # [场景] 平行车道泊车 | 任务：接近准备点→倒车入库→保持 5s 的完整状态机
    def _control_parallel_park(self, msg: SimCarMsg) -> VehicleControl:
        """平行车道泊车（赛题 2.22）。

        赛题示意：直车道旁三连平行车位，左右车位停有绿车、中间为空位。
        流程：
            FWD       沿车道前进到空位前方的倒车起始点并停稳；
            REV       沿 S 弯倒车进入平行车位；
            ADJ       贴车/卡滞时向前拉出一小段重新对位；
            HOLD      车身进入车位、停稳后挂 PARKING 保持 5s。
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = msg.main_vehicle.speed
        spd = abs(speed)
        now = msg.scene_status.used_time
        slope = self.scene_kind == SceneKind.SLOPE_PARK
        # 斜坡泊车需要避让双黄线：先记录自车所在的线侧，供
        # _park_line_guard/_park_vertical_line_guard 使用。
        if slope and self._park_line_border is None:
            self._park_line_border, self._park_line_side = \
                self._select_park_border(pos, yaw)
        hold_brake = (
            self.cfg.SLOPE_PARK_HOLD_BRAKE if slope
            else self.cfg.PARALLEL_PARK_HOLD_BRAKE
        )
        hold_speed = (
            self.cfg.SLOPE_PARK_HOLD_SPEED if slope
            else self.cfg.PARALLEL_PARK_HOLD_SPEED
        )

        ep = self._target_point(msg)
        if ep is None:
            vc.throttle = 0.0
            vc.brake = self.cfg.PARALLEL_PARK_BRAKE
            vc.steering = 0.0
            return vc

        if not self._pp_plan(msg, pos, yaw):
            # 规划失败：若车已经在车位里，直接停住保持；否则安全停车。
            slot = self._pp_pick_slot(msg, ep)
            if (slot is not None
                    and distance_2d(
                        pos, Vector3(slot.pos_x, slot.pos_y, 0.0)
                    ) <= self.cfg.PARALLEL_PARK_HOLD_GAP
                    and spd <= hold_speed):
                self._pp_phase = "HOLD"
                self._pp_hold_time = 0.0
                self._pp_hold_start = now
                self._pp_stopped = True
                vc.throttle = 0.0
                vc.brake = hold_brake
                vc.steering = 0.0
                vc.gear = GearMode.PARKING
                return vc
            self._record_line_margin(msg, pos)
            self._last_target_speed = 0.0
            vc.throttle = 0.0
            vc.brake = self.cfg.PARALLEL_PARK_BRAKE
            vc.steering = 0.0
            return vc

        Ct = self._pp_Ct
        U = self._pp_U
        V = self._pp_V
        D = U
        dC = distance_2d(pos, Ct)
        self._last_end_distance = dC
        self._min_end_distance = min(self._min_end_distance, dC)

        along_err = (pos.x - Ct.x) * U.x + (pos.y - Ct.y) * U.y
        lateral_err = (pos.x - Ct.x) * V.x + (pos.y - Ct.y) * V.y
        heading_err = abs(norm_angle(self._pp_final_yaw - yaw))
        self._pp_heading_error = heading_err
        self._pp_lateral_error = abs(lateral_err)
        self._pp_along_error = along_err

        min_clear, min_ob = self._parking_clearance(msg, pos, yaw)
        self._pp_min_clearance = min(self._pp_min_clearance, min_clear)
        self._pp_min_obstacle_distance = min(
            self._pp_min_obstacle_distance, min_ob
        )

        inside = True
        if self._pp_slot is not None:
            inside = self._pp_inside(
                msg, pos, yaw, self._pp_C, U, V,
                self._pp_hu, self._pp_hv,
                self.cfg.PARALLEL_PARK_SLOT_MARGIN,
            )

        # 倒车方向走廊余量（只关心即将经过的路径，避免误判旁边邻车）。
        i, t, _, _, _ = closest_segment_projection(self._pp_path, pos)
        i = int(clamp(i, 0, max(0, len(self._pp_path) - 2)))
        corridor = self._pp_corridor_min_clearance(
            msg, pos, yaw, self._pp_path, i, t,
        )
        self._pp_corridor_clearance = min(
            self._pp_corridor_clearance, corridor,
        )

        lat_tol = max(
            0.10,
            min(
                self.cfg.PARALLEL_PARK_LATERAL_TOL,
                self._pp_hv - 0.5 * max(1.0, msg.main_vehicle.width)
                - self.cfg.PARALLEL_PARK_SLOT_MARGIN,
            ),
        )
        along_tol = max(
            0.15,
            min(
                self.cfg.PARALLEL_PARK_ALONG_TOL,
                self._pp_hu - 0.5 * max(1.0, msg.main_vehicle.length)
                - self.cfg.PARALLEL_PARK_SLOT_MARGIN,
            ),
        )
        aligned = (
            heading_err <= math.radians(
                self.cfg.PARALLEL_PARK_HEADING_TOL
            )
            and abs(lateral_err) <= lat_tol
            and abs(along_err) <= along_tol
        )
        self._pp_log(msg, pos, yaw, dC, aligned, inside)

        # ---------- 泊入判定 + 保持 5s ----------
        near = dC <= self.cfg.PARALLEL_PARK_HOLD_GAP
        fallback_ok = (
            dC <= 0.18
            and heading_err <= math.radians(
                self.cfg.PARALLEL_PARK_HEADING_TOL * 1.25
            )
        )
        parked_ok = (
            spd <= hold_speed
            and near
            and (inside or fallback_ok)
            and (aligned or dC <= 0.45)
        )

        # 已经锁存保持：一直踩住刹车，确保 5s 内速度/加速度为 0。
        if self._pp_hold_start is not None:
            self._pp_hold_time = now - self._pp_hold_start
            self._pp_stopped = True
            self._record_line_margin(msg, pos)
            self._last_target_speed = 0.0
            self._max_speed = max(self._max_speed, spd)
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
            )
            vc.throttle = 0.0
            vc.brake = hold_brake
            vc.steering = 0.0
            vc.gear = GearMode.PARKING
            return vc

        # 满足泊入条件：先按当前运动方向刹停，再挂 P 档。若直接
        # 在低速移动中切 P 档，部分仿真会产生很大的瞬时加速度，
        # 丢掉 |a|≤5 的 10 分加分。
        if parked_ok or self._pp_phase == "HOLD_STOP":
            self._pp_phase = "HOLD_STOP"
            if spd > 0.04:
                vc.throttle = 0.0
                vc.brake = (
                    max(self.cfg.PARALLEL_PARK_BRAKE, 0.60)
                    if slope else self.cfg.PARALLEL_PARK_BRAKE
                )
                vc.steering = 0.0
                vc.gear = (
                    GearMode.REVERSE if speed < -0.01
                    else GearMode.DRIVE
                )
                self._last_target_speed = 0.0
                self._max_speed = max(self._max_speed, spd)
                self._max_abs_accel = max(
                    self._max_abs_accel,
                    abs(self._a_raw), abs(self._accel_f),
                )
                return vc
            self._pp_hold_start = now
            self._pp_stop_distance = dC
            self._pp_stop_along = along_err
            self._pp_stop_lat = lateral_err
            self._pp_phase = "HOLD"
            print(
                f"[{self._pp_name()}] 已驶入车位，开始保持: "
                f"d={dC:.2f}m hdg={math.degrees(heading_err):.1f}deg "
                f"lat={lateral_err:+.2f}m along={along_err:+.2f}m "
                f"inside={inside} aligned={aligned} "
                f"hold_start={now:.1f}s"
            )
            self._pp_hold_time = 0.0
            self._pp_stopped = True
            vc.throttle = 0.0
            vc.brake = hold_brake
            vc.steering = 0.0
            vc.gear = GearMode.PARKING
            return vc

        # ---------- 揉库触发 ----------
        can_adjust = (
            self._pp_adjust_count
            < self.cfg.PARALLEL_PARK_ADJUST_MAX
            and now >= self._pp_adjust_cooldown
        )
        if self._pp_phase == "REV":
            stall = spd < 0.03 and dC > 0.30
            if stall:
                self._pp_stuck_time += self._dt
            else:
                self._pp_stuck_time = 0.0
            arrived_but_off = (
                spd <= 0.15
                and dC <= self.cfg.PARALLEL_PARK_STOP_GAP + 0.20
                and not aligned
            )
            if can_adjust and (
                self._pp_stuck_time >= self.cfg.PARALLEL_PARK_STUCK_TIME
                or arrived_but_off
            ):
                self._pp_begin_adjust(pos, now)
        elif self._pp_phase == "FWD":
            self._pp_stuck_time = 0.0

        if self._pp_phase == "ADJ_STOP":
            return self._pp_adjust_stop_step(msg)
        if self._pp_phase == "ADJ":
            return self._pp_adjust_step(msg, D)
        if self._pp_phase == "FWD":
            return self._pp_approach_step(
                msg, pos, D, self._pp_A0, self._pp_S,
            )
        return self._pp_reverse_step(
            msg, pos, yaw, speed, dC, corridor,
        )

    # ---------- 丁字路口通行专项控制 ----------
    # [场景] 丁字路口通行 | 任务：检测路口冲突区内的横向/对向来车
    def _tj_conflict_vehicle(self, msg: SimCarMsg, pos: Vector3,
                             yaw: float, junction: Vector3,
                             require_moving: bool = False,
                             include_pedestrians: bool = False,
                             radius: float | None = None):
        """检查路口冲突车辆/行人，返回 (是否有冲突, 最近他车距离)。

        ``include_pedestrians=True`` 时把路口范围内行人也视为冲突：
        无保护左转必须让行对向直行车辆和正在过街的行人。
        ``radius`` 可覆盖默认冲突半径（车辆）。
        """
        vehicle_types = {
            ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
            ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
            ObstacleType.RIDER, ObstacleType.BICYCLE,
        }
        conflict_radius = (
            radius if radius is not None
            else self.cfg.T_JUNCTION_CONFLICT_RADIUS
        )
        conflict = False
        min_other = float("inf")
        for ob in msg.obstacles:
            is_pedestrian = ob.type == ObstacleType.PEDESTRIAN
            if is_pedestrian and not include_pedestrians:
                continue
            if not is_pedestrian and ob.type not in vehicle_types:
                continue
            d_ego = math.hypot(ob.pos_x - pos.x, ob.pos_y - pos.y)
            min_other = min(min_other, d_ego)
            d_junction = math.hypot(
                ob.pos_x - junction.x, ob.pos_y - junction.y
            )
            if is_pedestrian:
                if d_junction > self.cfg.UNPROTECTED_LEFT_PEDESTRIAN_RADIUS:
                    continue
                # 行人速度慢，不按 require_moving 过滤；但远离自车且静止
                # 的行人（如站在路口远角）不算冲突，避免无谓等待超时。
                if (front_speed_scalar(ob) < 0.1
                        and d_ego > 8.0):
                    continue
                conflict = True
                continue
            if require_moving and front_speed_scalar(ob) < 0.5:
                # 有信号灯时，停在自己停止线后的车辆由信号灯控制，不误判
                continue
            if d_junction > conflict_radius:
                continue
            ob_yaw = -math.radians(getattr(ob, "ori_z", 0.0))
            heading_diff = abs(norm_angle(ob_yaw - yaw))
            # 同向车辆按跟车处理，只有横向/对向车才进入让行判断
            if heading_diff < math.radians(45.0):
                continue
            conflict = True
        return conflict, min_other

    # [场景] 丁字路口通行 | 任务：计算自车前方路径上的障碍物余量
    def _path_ahead_gap(self, traj: list[Vector3], ego_i: int,
                        ego_t: float, point: Vector3):
        """障碍物投影到自车轨迹后的 (是否在前方, 前方弧长, 横向偏移)。"""
        if not traj or len(traj) < 2:
            return False, 0.0, float("inf")
        i, t, _, cross, _ = closest_segment_projection(traj, point)
        if i < ego_i or (i == ego_i and t < ego_t):
            return False, 0.0, abs(cross)

        # [有行人右转] 路径工具 | 任务：返回推荐轨迹第 k 段的长度
        def seg_len(k: int) -> float:
            k = int(clamp(k, 0, len(traj) - 2))
            return math.hypot(
                traj[k + 1].x - traj[k].x, traj[k + 1].y - traj[k].y
            )

        if i == ego_i:
            ahead = (t - ego_t) * seg_len(ego_i)
        else:
            ahead = (1.0 - ego_t) * seg_len(ego_i)
            for k in range(ego_i + 1, i):
                ahead += seg_len(k)
            ahead += t * seg_len(i)
        return True, max(0.0, ahead), abs(cross)

    # [场景] 有行人右转 | 任务：按距停止线距离选择右转信号灯相位
    def _right_signal_state(self, light, d_line: float):
        """返回 ``(当前信号状态, 是否需要停车)``。

        本赛题示意图为普通三色圆灯，没有独立右转箭头，因此以直行
        相位为准；右转箭头字段在无箭头场景下可能是无效值，若优先
        采信会把绿灯误判成红灯导致场景卡死。黄灯时若距停止线足够
        远则按红灯处理，否则继续通过，避免急刹。
        """
        if light is None:
            return None, False
        state = light.straight_state
        signal_red = state == TrafficLightState.RED
        if (state == TrafficLightState.YELLOW
                and d_line > self.cfg.CROSSROADS_YELLOW_STOP_DIST):
            signal_red = True
        return state, signal_red

    # [场景] 有行人右转 | 任务：判断行人是否位于可行驶区域/斑马线
    def _ped_on_drivable_area(self, x: float, y: float) -> bool:
        """判断行人是否在可行驶车道范围内。

        静止在路边/人行道上的行人不应让右转车永久等待；只有位于车道
        宽度范围内（含少量余量）的静止行人才算阻挡。车道数据缺失时
        保守返回 True。
        """
        if not self._lane_points:
            return True
        best_d = float("inf")
        best_lane = ""
        for lane_id, px, py in self._lane_points:
            d = math.hypot(x - px, y - py)
            if d < best_d:
                best_d = d
                best_lane = lane_id
        half_w = 0.5 * (self._lane_widths.get(best_lane, 0.0) or 0.0)
        return best_d <= half_w + 0.3

    # [场景] 有行人右转 | 任务：预测行人运动并判断是否必须让行
    def _right_ped_situation(self, msg: SimCarMsg, pos: Vector3,
                             yaw: float, junction: Vector3 | None,
                             max_arc: float | None = None):
        """评估右转路径上的行人。

        返回 ``(轨迹前方最近行人弧长, 是否紧急, 路口附近是否有行人)``。
        行人不只按当前距离判断，还投影到推荐轨迹上，并把未来 0~2.5s
        的预测位置一并检查；这样行人刚踏入车身走廊时也能提前制动。
        路边静止、身后或已经让过的行人不阻塞右转。

        ``max_arc`` 为本次任务关心的最远弧长（通常取到终点的距离）：
        终点之后的行人不影响“到达终点”，不应让车停在终点前等待。
        """
        traj = msg.trajectory
        ego_i = ego_t = 0
        if traj and len(traj) >= 2:
            ego_i, ego_t, _, _, _ = closest_segment_projection(traj, pos)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        half_len = msg.main_vehicle.length * 0.5
        half_w = msg.main_vehicle.width * 0.5
        corridor = self.cfg.PED_RIGHT_PED_CORRIDOR
        horizon = self.cfg.PED_RIGHT_PED_AHEAD
        if max_arc is not None and math.isfinite(max_arc):
            horizon = min(horizon, max(0.0, max_arc))
        emerg_gap = self.cfg.PED_RIGHT_EMERGENCY_GAP
        ped_ahead = float("inf")
        emergency = False
        near_junction = False
        steps = max(1, int(round(
            self.cfg.PED_RIGHT_PREDICT_HORIZON
            / self.cfg.PED_RIGHT_PREDICT_STEP
        )))
        for ob in msg.obstacles:
            if ob.type != ObstacleType.PEDESTRIAN:
                continue
            dx = ob.pos_x - pos.x
            dy = ob.pos_y - pos.y
            d_ego = math.hypot(dx, dy)
            if d_ego > self.cfg.PED_RIGHT_PED_RADIUS:
                continue
            self._right_ped_min_distance = min(
                self._right_ped_min_distance, d_ego
            )
            forward = dx * cos_y + dy * sin_y
            lateral = abs(-dx * sin_y + dy * cos_y)
            # 静止行人不会主动靠近，走廊按车身+行人半径+余量收窄；
            # 运动行人（尤其可能横穿）使用更宽的走廊提前让行。
            ped_speed = math.hypot(ob.vel_x, ob.vel_y)
            use_corridor = (
                corridor if ped_speed > 0.2
                else self.cfg.PED_RIGHT_PED_STATIC_CORRIDOR
            )
            # 行人已贴近车身矩形：立即紧急制动（只有碰撞才判 0 分）
            if (forward > 0.0
                    and forward <= half_len + emerg_gap
                    and lateral <= half_w + emerg_gap):
                emergency = True
            if junction is not None:
                d_junction = math.hypot(
                    ob.pos_x - junction.x, ob.pos_y - junction.y
                )
                if d_junction <= self.cfg.PED_RIGHT_CROSSWALK_RADIUS:
                    near_junction = True
            # 静止在路边/人行道上的行人不在可行驶区域内，不应卡住右转；
            # 运动行人仍按预测轨迹判断，防止其突然走入车道。
            if (ped_speed <= 0.2
                    and not self._ped_on_drivable_area(ob.pos_x, ob.pos_y)):
                continue
            for k in range(steps + 1):
                t = k * self.cfg.PED_RIGHT_PREDICT_STEP
                px = ob.pos_x + ob.vel_x * t
                py = ob.pos_y + ob.vel_y * t
                fx = px - pos.x
                fy = py - pos.y
                fwd = fx * cos_y + fy * sin_y
                if traj and len(traj) >= 2:
                    ahead, arc, lat = self._path_ahead_gap(
                        traj, ego_i, ego_t, Vector3(px, py, 0.0)
                    )
                    # 轨迹起点可能略在自车后方，投影会把身后行人算成
                    # “前方 arc=0”；再加一层自车坐标系前方判定。
                    ahead = ahead and fwd > -1.0
                else:
                    ahead = fwd > -1.0
                    arc = max(0.0, fwd)
                    lat = abs(-fx * sin_y + fy * cos_y)
                if ahead and arc <= horizon and lat <= use_corridor:
                    ped_ahead = min(ped_ahead, arc)
                    break
        return ped_ahead, emergency, near_junction

    # [场景] 有行人右转 | 任务：周期输出信号灯、行人距离与停车原因
    def _log_right_turn(self, msg: SimCarMsg, pos: Vector3, light,
                        d_line: float, signal_state, signal_red: bool,
                        ped_ahead: float):
        """每秒记录右转关键决策：信号、停止线、行人弧长与让行状态。"""
        t = getattr(msg.scene_status, "used_time", 0.0)
        if t - self._right_log_t < 1.0:
            return
        self._right_log_t = t
        if light is not None:
            light_text = (
                f"id={getattr(light, 'id', '?')} "
                f"road={getattr(light, 'road_id', '?')} "
                f"S={light.straight_state.name} "
                f"R={light.right_state.name}"
            )
        else:
            light_text = "none"
        sig_text = signal_state.name if signal_state is not None else "none"
        ped_text = "none" if math.isinf(ped_ahead) else f"{ped_ahead:.1f}m"
        logging.info(
            "[右转调试] t=%.1f x=%.1f y=%.1f yaw=%.0f v=%.1f "
            "ego_road=%s light=%s sig=%s d_line=%.1f red=%s "
            "ped_ahead=%s ped_min=%.1f yielded=%s waiting=%s "
            "committed=%s end_d=%.1f stop=%s",
            t, pos.x, pos.y, math.degrees(ego_yaw_rad(msg)),
            msg.main_vehicle.speed, self._road_id_near(pos),
            light_text, sig_text, d_line, signal_red, ped_text,
            self._right_ped_min_distance, self._right_ped_yielded,
            self._right_ped_waiting, self._right_committed,
            self._last_end_distance, self._right_stop_reason or "-",
        )

    # [场景] 有行人右转 | 任务：右转+红灯停车+行人避让+终点停车
    def _control_ped_right_turn(self, msg: SimCarMsg) -> VehicleControl:
        """有行人右转：路口右转、遵守信号并礼让过街行人。

        规则要点：
        - 200s 内到达终点；
        - 压线每次扣 20 分，路口内关闭压线偏置，出口按轨迹低速通过；
        - 触碰行人直接判 0 分，因此采用“轨迹投影 + 运动预测 + 停车
          让行 + 贴身紧急制动”的多层防护；
        - 红灯时车头进入停止线前 10m 检测区，须停在停止线前 0-3m；
        - 闯红灯按 5*v 扣分，越过停止线后不在路口内停车。
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = msg.main_vehicle.speed
        half_len = msg.main_vehicle.length * 0.5

        ep = self._target_point(msg)
        if ep is not None:
            d_end = distance_2d(pos, ep)
            self._last_end_distance = d_end
            self._min_end_distance = min(self._min_end_distance, d_end)
        else:
            d_end = float("inf")
            self._last_end_distance = float("inf")

        junction = self._nearest_junction(pos)
        forward_junction = float("inf")
        if junction is not None:
            forward_junction = (
                (junction.x - pos.x) * math.cos(yaw)
                + (junction.y - pos.y) * math.sin(yaw)
            )

        # ---- 信号灯与停止线 ----
        light = self._select_signal(msg, pos, yaw)
        d_line = float("inf")
        forward_line = float("inf")
        if light is not None:
            nearest_pt = None
            for p in self._stop_line_points_for_light(light, pos, yaw):
                d = math.hypot(p.x - pos.x, p.y - pos.y)
                if d < d_line:
                    d_line = d
                    nearest_pt = p
            if nearest_pt is not None:
                forward_line = (
                    (nearest_pt.x - pos.x) * math.cos(yaw)
                    + (nearest_pt.y - pos.y) * math.sin(yaw)
                )
        self._cross_stop_distance = d_line
        signal_state, signal_red = self._right_signal_state(light, d_line)
        self._cross_signal_state = signal_state

        if (signal_state == TrafficLightState.RED
                and not self._right_committed
                and d_line - half_len
                <= self.cfg.PED_RIGHT_RED_DETECT_DIST):
            self._right_red_detected = True

        # 闯红灯按“车头越过停止线瞬间”的灯态/车速判定
        line_head_gap = (forward_line - half_len
                         if math.isfinite(forward_line)
                         else float("inf"))
        if light is not None:
            self._record_head_crossing(
                light, signal_state, line_head_gap, speed,
                msg.scene_status.used_time,
            )
        # 车头已越过停止线：进入路口后不再按红灯停车
        if line_head_gap < 0.0:
            signal_red = False
            self._right_committed = True
        if forward_junction <= 2.0:
            self._right_committed = True
        if self._right_committed:
            signal_red = False

        ped_ahead, ped_emergency, ped_near_junction = (
            self._right_ped_situation(msg, pos, yaw, junction, d_end)
        )
        self._log_right_turn(
            msg, pos, light, d_line, signal_state, signal_red, ped_ahead,
        )

        # ---- 红灯停车：车头停在停止线前约 1m（规则要求 0-3m） ----
        v_signal = self.cfg.CROSSROADS_SPEED
        if signal_red:
            stop_center = half_len + self.cfg.CROSSROADS_STOP_GAP
            if d_line > stop_center:
                v_signal = math.sqrt(max(
                    0.0,
                    2.0 * self.cfg.CROSSROADS_SIGNAL_DECEL
                    * (d_line - stop_center),
                ))
            else:
                v_signal = 0.0
            if d_line < self.cfg.CROSSROADS_RED_APPROACH_DIST:
                v_signal = min(
                    v_signal, self.cfg.CROSSROADS_RED_APPROACH_SPEED
                )
            if d_line <= stop_center + 0.5:
                if not self._cross_red_stopped:
                    self._cross_red_stopped = True
                    self._cross_red_stops += 1
                if speed <= 0.3:
                    self._cross_head_gap = d_line - half_len
                self._right_stop_reason = "red"
                self._last_target_speed = 0.0
                self._max_speed = max(self._max_speed, speed)
                self._max_abs_accel = max(
                    self._max_abs_accel,
                    abs(self._a_raw),
                    abs(self._accel_f),
                )
                vc.throttle = 0.0
                vc.brake = (
                    self.cfg.CROSSROADS_YIELD_BRAKE
                    if speed <= 1.5
                    else self.cfg.PED_RIGHT_EMERGENCY_BRAKE
                )
                vc.steering = steering_control(
                    pos, yaw, speed, msg.trajectory, self.cfg,
                )
                return vc
        else:
            self._cross_red_stopped = False

        # ---- 行人贴身：任何情况下先保住“不触碰行人” ----
        if ped_emergency:
            self._right_ped_yielded = True
            self._right_ped_waiting = True
            self._right_clear_hold = 0.0
            self._right_stop_reason = "ped_emergency"
            self._last_target_speed = 0.0
            self._max_speed = max(self._max_speed, speed)
            self._max_abs_accel = max(
                self._max_abs_accel,
                abs(self._a_raw),
                abs(self._accel_f),
            )
            vc.throttle = 0.0
            vc.brake = self.cfg.PED_RIGHT_EMERGENCY_BRAKE
            vc.steering = steering_control(
                pos, yaw, speed, msg.trajectory, self.cfg,
            )
            return vc

        # ---- 行人让行：投影到轨迹走廊，必要时停在行人前 ----
        stop_gap = half_len + self.cfg.PED_RIGHT_STOP_GAP
        v_ped = self.cfg.CROSSROADS_SPEED
        hold_for_ped = False
        if math.isfinite(ped_ahead):
            self._right_ped_yielded = True
            self._right_ped_waiting = True
            self._right_clear_hold = 0.0
            gap = ped_ahead - stop_gap
            if gap <= self.cfg.PED_RIGHT_STOP_TOLERANCE:
                hold_for_ped = True
            else:
                v_ped = math.sqrt(
                    2.0 * self.cfg.PED_RIGHT_PED_DECEL * gap
                )
        elif self._right_ped_waiting:
            # 行人刚离开路径：停稳确认净空后再起步，避免其折返
            self._right_clear_hold += self._dt
            if self._right_clear_hold < self.cfg.PED_RIGHT_CLEAR_TIME:
                hold_for_ped = True
            else:
                self._right_ped_waiting = False
        if hold_for_ped:
            self._right_stop_reason = "ped"
            self._last_target_speed = 0.0
            self._max_speed = max(self._max_speed, speed)
            self._max_abs_accel = max(
                self._max_abs_accel,
                abs(self._a_raw),
                abs(self._accel_f),
            )
            vc.throttle = 0.0
            vc.brake = (
                self.cfg.CROSSROADS_YIELD_BRAKE
                if speed <= 1.0
                else self.cfg.PED_RIGHT_EMERGENCY_BRAKE
            )
            vc.steering = steering_control(
                pos, yaw, speed, msg.trajectory, self.cfg,
            )
            return vc

        # ---- 终点停车 ----
        # 中远距离用目标速度曲线继续靠近，只有最后一小段才主动刹停；
        # 否则中途被行人顶停后 speed≈0、制动力也≈0，会永远停在半路。
        if ep is not None:
            if d_end <= self.cfg.PED_RIGHT_END_STOP_DIST:
                self._right_end_stopping = True
            if d_end <= self.cfg.PED_RIGHT_END_GAP + 0.4:
                if speed <= 0.3:
                    self._right_end_stopped = True
                self._right_stop_reason = "end"
                self._last_target_speed = 0.0
                self._max_speed = max(self._max_speed, speed)
                self._max_abs_accel = max(
                    self._max_abs_accel,
                    abs(self._a_raw),
                    abs(self._accel_f),
                )
                vc.throttle = 0.0
                vc.brake = self.cfg.PED_RIGHT_END_BRAKE
                vc.steering = steering_control(
                    pos, yaw, speed, msg.trajectory, self.cfg,
                )
                return vc

        # ---- 同向前车跟车 ----
        v_front = self.cfg.TARGET_SPEED
        front_info = self._find_overtake_front(msg, pos, yaw)
        if front_info is not None:
            front, forward, _ = front_info
            front_v = front_speed_scalar(front)
            if forward < self.cfg.OVERTAKE_SAFE_GAP:
                v_front = max(
                    0.0,
                    front_v
                    + max(0.0, forward - self.cfg.OVERTAKE_MIN_GAP) * 0.5,
                )

        # ---- 弯道限速 ----
        traj = msg.trajectory
        horizon = max(
            self.cfg.CROSSROADS_CURVE_LOOKAHEAD,
            max(speed, 1.0) * 2.0,
        )
        v_curve, cross = curvature_speed_limit(
            traj, pos, self.cfg.CROSSROADS_SPEED,
            self.cfg.CROSSROADS_LAT_ACCEL, horizon)
        self._last_cross_track = cross

        # ---- 路口/出口斑马线限速，给突发行人留制动余量 ----
        v_crosswalk = self.cfg.CROSSROADS_SPEED
        if junction is not None:
            d_junction = distance_2d(pos, junction)
            if (self._right_committed
                    and d_junction <= self.cfg.PED_RIGHT_JUNCTION_CLEAR):
                v_crosswalk = self.cfg.PED_RIGHT_CROSSWALK_SPEED
                if ped_near_junction:
                    v_crosswalk = min(
                        v_crosswalk,
                        self.cfg.PED_RIGHT_CROSSWALK_CAUTION_SPEED,
                    )

        v_end = self.cfg.CROSSROADS_SPEED
        if ep is not None and math.isfinite(d_end):
            v_end = math.sqrt(max(
                0.0,
                2.0 * self.cfg.PED_RIGHT_END_DECEL
                * max(0.0, d_end - self.cfg.PED_RIGHT_END_GAP),
            ))

        target = min(
            self.cfg.CROSSROADS_SPEED,
            self.cfg.TARGET_SPEED,
            v_curve,
            v_front,
            v_signal,
            v_ped,
            v_crosswalk,
            v_end,
        )
        self._last_target_speed = target
        line_warn = self.cfg.CROSSROADS_LINE_WARN_DIST
        line_critical = self.cfg.CROSSROADS_LINE_CRITICAL_DIST
        line_bias = self.cfg.CROSSROADS_LINE_BIAS_GAIN
        if (junction is not None and self._right_committed
                and distance_2d(pos, junction)
                <= self.cfg.PED_RIGHT_JUNCTION_CLEAR):
            # 右转贴右侧边线/斑马线，路口内禁用“远离最近线”的偏置
            line_warn = -1.0
            line_critical = -1.0
            line_bias = 0.0
        # 终点前一小段直接朝 end_point 行驶：推荐轨迹可能比终点短，
        # 若继续沿轨迹纯追踪，末端目标点会落到车后导致原地打方向盘。
        steer_path = None
        if ep is not None and d_end <= self.cfg.PED_RIGHT_END_STOP_DIST:
            to_end_fwd = (
                (ep.x - pos.x) * math.cos(yaw)
                + (ep.y - pos.y) * math.sin(yaw)
            )
            if to_end_fwd > 0.0:
                steer_path = [pos, ep]
        self._right_stop_reason = "drive"
        vc = self._control_speed_regulated(
            msg, target, u_turn=False,
            line_warn=line_warn,
            line_critical=line_critical,
            line_bias_gain=line_bias,
            decel_limit=self.cfg.CROSSROADS_SIGNAL_DECEL,
            trajectory_override=steer_path,
        )
        over = max(
            0.0, msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        return vc

    # [场景] 丁字路口通行 | 任务：无信号让行，冲突时锁存制动，清空后通过
    def _control_t_junction(self, msg: SimCarMsg) -> VehicleControl:
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = msg.main_vehicle.speed

        ep = self._target_point(msg)
        if ep is not None:
            d_end = distance_2d(pos, ep)
            self._last_end_distance = d_end
            self._min_end_distance = min(self._min_end_distance, d_end)
        else:
            self._last_end_distance = float("inf")

        junction = self._nearest_junction(pos)
        v_yield = self.cfg.T_JUNCTION_SPEED
        conflict = False
        if junction is not None:
            d_junction = distance_2d(pos, junction)
            self._tj_min_junction_distance = min(
                self._tj_min_junction_distance, d_junction
            )
            forward = (
                (junction.x - pos.x) * math.cos(yaw)
                + (junction.y - pos.y) * math.sin(yaw)
            )
            # 已通过路口后不再让行
            if forward > -self.cfg.T_JUNCTION_YIELD_DIST:
                conflict, min_other = self._tj_conflict_vehicle(
                    msg, pos, yaw, junction
                )
                self._tj_min_other_distance = min(
                    self._tj_min_other_distance, min_other
                )
                self._tj_conflict = conflict
                if conflict:
                    self._tj_yielded = True
                    if forward > self.cfg.T_JUNCTION_YIELD_DIST:
                        v_yield = math.sqrt(max(
                            0.0,
                            2.0 * self.cfg.T_JUNCTION_DECEL
                            * (forward - self.cfg.T_JUNCTION_YIELD_DIST),
                        ))
                    else:
                        v_yield = 0.0
                    # 让行点锁存制动，防止低速前馈把车带进冲突区
                    if forward <= self.cfg.T_JUNCTION_YIELD_DIST + 0.5:
                        self._last_target_speed = 0.0
                        self._max_speed = max(self._max_speed, speed)
                        self._max_abs_accel = max(
                            self._max_abs_accel,
                            abs(self._a_raw),
                            abs(self._accel_f),
                        )
                        vc.throttle = 0.0
                        vc.brake = self.cfg.T_JUNCTION_YIELD_BRAKE
                        vc.steering = 0.0
                        return vc

        # 跟车保护：同向前车按间距收敛
        v_front = self.cfg.TARGET_SPEED
        front_info = self._find_overtake_front(msg, pos, yaw)
        if front_info is not None:
            front, forward, _ = front_info
            front_v = front_speed_scalar(front)
            if forward < self.cfg.OVERTAKE_SAFE_GAP:
                v_front = max(
                    0.0,
                    front_v
                    + max(0.0, forward - self.cfg.OVERTAKE_MIN_GAP) * 0.5,
                )

        # 弯道限速
        traj = msg.trajectory
        horizon = max(
            self.cfg.T_JUNCTION_CURVE_LOOKAHEAD,
            max(speed, 1.0) * 2.0,
        )
        v_curve, cross = curvature_speed_limit(
            traj, pos, self.cfg.T_JUNCTION_SPEED,
            self.cfg.T_JUNCTION_LAT_ACCEL, horizon)
        self._last_cross_track = cross

        target = min(
            self.cfg.T_JUNCTION_SPEED,
            self.cfg.TARGET_SPEED,
            v_curve,
            v_front,
            v_yield,
        )
        self._last_target_speed = target
        vc = self._control_speed_regulated(
            msg, target, u_turn=False,
            line_warn=self.cfg.T_JUNCTION_LINE_WARN_DIST,
            line_critical=self.cfg.T_JUNCTION_LINE_CRITICAL_DIST,
            line_bias_gain=self.cfg.T_JUNCTION_LINE_BIAS_GAIN,
            decel_limit=self.cfg.T_JUNCTION_DECEL,
        )
        over = max(
            0.0, msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        return vc

    # ---------- 绿灯禁行专项控制（规则 2.25，移植自 controller0） ----------
    # [场景] 绿灯禁行 | 任务：复位出口阻塞判断、驶入许可与绿灯起步状态
    def _reset_green_state(self):
        """清空绿灯禁行状态（初始化 / 场景重开时调用）。"""
        self._downstream_blocked = False
        self._green_committed = False
        self._green_crossed = False
        self._green_commit_anchor = None
        self._green_launch_armed = False
        self._last_light_state = None
        self._start_conflict = False

    # [场景] 绿灯禁行 | 任务：刷新本车道停止线距离与前方信号灯状态
    def _update_stop_line_context(self, msg: SimCarMsg, green: bool):
        """更新本车道停止线信息。

        green=True 时只取本车道横向范围内、车头前方的停止线点，避免
        路口附近车道匹配跳变导致参考点从近侧跳到远侧。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._lane_match = (nearest_lane_match(pos, yaw, self._lanes)
                            if self._lanes else None)
        ego_road_id = (
            self._lane_match[5] if self._lane_match is not None else None
        )
        half_len = msg.main_vehicle.length * 0.5
        if self._static is not None:
            if green:
                self._stop_line_dist, self._stop_line_ahead = (
                    nearest_stop_line_info(
                        self._static, pos, yaw, ego_road_id,
                        lateral_tol=4.0, forward_only=True,
                    )
                )
            else:
                self._stop_line_dist, self._stop_line_ahead = (
                    nearest_stop_line_info(
                        self._static, pos, yaw, ego_road_id,
                    )
                )
        else:
            self._stop_line_dist = float("inf")
            self._stop_line_ahead = float("inf")
        self._stop_line_front_dist = (
            self._stop_line_ahead - half_len
            if math.isfinite(self._stop_line_ahead)
            else float("inf")
        )

    # [场景] 绿灯禁行 | 任务：出口阻塞→WAIT_GAP、红灯→WAIT_LIGHT、畅通→CRUISE
    def _update_green_hold_state(self, msg: SimCarMsg, pos: Vector3,
                                 yaw: float):
        """绿灯禁行（规则 2.25）状态切换。

        规则禁止的是「绿灯驶入路口后造成路口阻塞」，并不要求等下一次
        绿灯。判据是「出口是否畅通 + 信号是否允许」：
          1. 出口被静止/低速车辆占用 → 停在停止线前等待；
          2. 出口畅通且绿灯剩余足够 → 立即起步；
          3. 绿灯剩余不足 → 本周期不驶入；
          4. 起步前会碰撞 → 继续等；
          5. 一旦决定驶入就坚持通过，不再在停止线前重新停车。
        """
        self._update_stop_line_context(msg, green=True)
        half_len = msg.main_vehicle.length * 0.5
        speed = msg.main_vehicle.speed
        brake_dist = speed * speed / (2.0 * self.cfg.LIGHT_APPROACH_DECEL)
        light_range = max(
            self.cfg.LIGHT_DETECT_DIST,
            self.cfg.LIGHT_LOOKAHEAD_DIST,
            brake_dist + 5.0,
        )
        # 按横向位置选灯：本车道的灯可能挂在出口侧/对向道路名下，
        # 用 road_id 匹配会永远找不到。
        light = relevant_light(
            msg, pos, yaw, self.cfg,
            require_road=False,
            max_dist=light_range + half_len,
            lateral_tol=6.0,
        )
        light_state = (
            light.straight_state if light is not None else None
        )

        # 灯色变化跟踪：红灯结束、绿灯亮起的那一帧标记「本次绿灯必须
        # 起步」。车停在停止线前等红灯时，绿灯一亮就要走，不能因为出口
        # 判据继续停在原地。
        if light_state is not None:
            prev = self._last_light_state
            if light_state != TrafficLightState.GREEN:
                self._green_launch_armed = False
            elif (prev is not None
                  and prev != TrafficLightState.GREEN
                  and 0.0 < self._stop_line_front_dist
                  <= self.cfg.INTERSECTION_SLOW_DIST):
                if not self._green_launch_armed:
                    print("[green] 红灯结束、绿灯亮起，本次绿灯立即起步")
                self._green_launch_armed = True
            self._last_light_state = light_state

        # 出口阻塞判定：绿灯驶入路口前，必须确认停止线之后没有静止/
        # 低速车辆，否则驶入后会卡在路口中间阻塞交通。阻塞判据与灯色
        # 无关——红灯期间也要知道出口是否畅通。
        self._downstream_blocked = downstream_blocked(
            msg, pos, yaw, self._stop_line_front_dist, half_len, self.cfg,
        )
        # 记录是否已驶过放行时的那条停止线：驶入后即使灯变红也不再
        # 停车（停在路口中间会阻塞交通）。
        if (self._green_committed and not self._green_crossed
                and self._green_commit_anchor is not None):
            ax, ay, hx, hy, need = self._green_commit_anchor
            travel = (pos.x - ax) * hx + (pos.y - ay) * hy
            if travel > need:
                self._green_crossed = True

        # 红灯：还没越过停止线就必须重新停下等灯；已驶入的继续通过。
        if light_state == TrafficLightState.RED:
            if (0.0 < self._stop_line_front_dist
                    and not self._green_crossed):
                self._green_committed = False
            if (0.0 < self._stop_line_front_dist <= light_range
                    and not self._green_crossed):
                self.state = DriveState.WAIT_LIGHT
                return

        self._start_conflict = False
        if self._stop_line_front_dist <= 0.0:
            self._green_launch_armed = False

        if (0.0 < self._stop_line_front_dist
                <= self.cfg.INTERSECTION_SLOW_DIST):
            # 刚转绿：必须起步；起步后的跟车限速保证不追尾出口排队车。
            if self._green_launch_armed:
                self._green_launch_armed = False
                self._green_committed = True
                self._green_crossed = False
                self._green_commit_anchor = (
                    pos.x, pos.y, math.cos(yaw), math.sin(yaw),
                    self._stop_line_ahead + 0.5,
                )
                print("[green] 绿灯亮起，起步通过路口")
                self.state = DriveState.CRUISE
                return

            # 已决定驶入：坚持通过，不再重新停在停止线前。
            if self._green_committed:
                self.state = DriveState.CRUISE
                return

            # 1) 出口被占用：停在停止线前等待
            if self._downstream_blocked:
                self.state = DriveState.WAIT_GAP
                return

            # 2) 绿灯/黄灯剩余时间不足：等下一次绿灯，避免走到路口
            #    中间灯就变红（违反信号 + 阻塞路口）。
            if (light_state in (
                    TrafficLightState.GREEN, TrafficLightState.YELLOW)
                    and light is not None
                    and 0.0 < light.straight_remaining_time
                    < self.cfg.GREEN_MIN_CLEAR_TIME):
                self.state = DriveState.WAIT_GAP
                return

            # 3) 起步前碰撞预判：假设现在以路口限速前进，若时间窗内会
            #    撞上车辆（横向来车、正在驶离的前车等）则继续等。
            conflict, _ttc = predict_collision(
                msg, self.cfg,
                horizon=self.cfg.GREEN_CONFLICT_HORIZON,
                ego_speed_override=self.cfg.INTERSECTION_SPEED,
                tight=True,
            )
            if conflict is not None:
                self._start_conflict = True
                self.state = DriveState.WAIT_GAP
                return

            # 4) 出口畅通且信号允许：接近停止线时才最终决定驶入。
            if (not self._green_committed
                    and self._stop_line_front_dist
                    <= self.cfg.GREEN_COMMIT_DIST):
                self._green_committed = True
                self._green_crossed = False
                self._green_commit_anchor = (
                    pos.x, pos.y, math.cos(yaw), math.sin(yaw),
                    self._stop_line_ahead + 0.5,
                )
                print("[green] 路口出口畅通，驶入并通过路口")

        # 绿灯禁行场景的默认状态仍是巡航（接近/通过路口）。
        self.state = DriveState.CRUISE

    # ---------- 无保护左转专项控制（规则 2.19，移植自 controller3） ----------
    # [场景] 无保护左转 | 任务：复位左转信号锁存、越线判定与转向状态
    def _reset_left_turn(self):
        """清空无保护左转状态（初始化 / 场景重开时调用）。"""
        self._left_turn_committed = False  # 车头已越过停止线，必须通过路口
        self._left_turn_signal = None      # 最近一帧的左转许可（日志用）
        self._left_turn_waiting = False    # 最近一帧是否在停止线前等待
        self._left_turn_checked = False    # 是否已检查推荐轨迹是否左转
        self._left_turn_path = None        # 推荐轨迹不左转时的备用左转路径
        self._left_turn_path_len = None
        self._left_turn_wait_since = None  # 开始等灯/等空隙的时刻 s
        self._left_turn_forced = False     # 等灯/让行超时，强制完成左转
        self._lt_light_id = None           # 多帧校验：当前信号灯 id
        self._lt_left_hist = []            # 多帧校验：最近左转灯状态
        self._lt_verified_left = None      # 多帧校验后的左转灯状态
        self._lt_prev_throttle = 0.0       # 上一帧油门（命令限幅用）
        self._lt_prev_brake = 0.0          # 上一帧刹车（命令限幅用）

    # [场景] 无保护左转 | 任务：旧流程兼容入口，实际控制已交给 li.py 路口管线
    def _control_left_turn(self, msg: SimCarMsg) -> VehicleControl:
        """无保护左转：旧实现已移除，统一走 li.py 路口管线。"""
        return self._li_control(msg)

    # [场景] 十字路口通行 | 任务：查询自车附近道路 id，用于信号灯道路匹配
    def _road_id_near(self, pos: Vector3, yaw: float | None = None) -> str:
        """自车所在道路 ID：优先车道索引，缺失时按道路中心线几何匹配。

        传入 yaw 时用带方向的最近车道匹配，避免在路口附近把横向/对向
        道路的车道误判成自车道路，进而选错信号灯。
        """
        if yaw is not None:
            lane = self._nearest_lane5(pos, yaw)
            if lane is not None:
                lane_id = getattr(lane[0], "id", "") or ""
                road = self._lane_road_ids.get(lane_id, "")
                if road:
                    return road
        ego_lane = self._nearest_lane_id(pos)
        road = self._lane_road_ids.get(ego_lane or "", "")
        if road:
            return road
        if self._static is None:
            return ""
        best = ""
        best_d2 = float("inf")
        for road_info in self._static.roads:
            a = getattr(road_info, "begin_pos", None)
            b = getattr(road_info, "end_pos", None)
            if a is None or b is None:
                continue
            d2, _, _ = point_segment_closest(
                pos.x, pos.y, a.x, a.y, b.x, b.y
            )
            if d2 < best_d2:
                best_d2 = d2
                best = getattr(road_info, "id", "") or ""
        return best

    # [场景] 十字路口通行 | 任务：选出本车道路前方信号灯并做多帧一致性校验
    def _select_signal(self, msg: SimCarMsg, pos: Vector3, yaw: float):
        """选择自车道路对应的交通信号灯；进入路口前锁存同一个灯。

        之前每帧都按“前方最近的灯”重选，接近停止线时本车道的灯一
        落到车后就会被横向道路/对向的灯顶替，表现为 d_line 来回跳、
        行进中红灯忽然变成绿灯，车辆因此闯红灯。现在第一次选中后
        一直沿用，直到完全越过它的停止线。
        """
        cfg = self.cfg
        ego_road = self._road_id_near(pos, yaw)

        # [十字路口通行 / 无保护左转] 信号灯 | 任务：按对象或 ID 找回当前帧同一盏灯
        def find_light(light):
            """按对象/ID 在当前帧的灯列表里找到同一个灯。"""
            if light is None:
                return None
            lid = getattr(light, "id", None)
            for group in msg.traffic_light_groups:
                for other in group.traffic_lights:
                    if other is light:
                        return other
                    if (lid is not None
                            and getattr(other, "id", None) == lid):
                        return other
            return None

        # 1) 沿用锁存灯：只要它还在灯列表里，且自车还没完全越过它的
        #    停止线，就不再重新选择。完全越过（12m）后才允许为下一个
        #    路口重新选灯。
        latched = find_light(self._cross_signal_latch)
        if latched is not None:
            fwd_line = self._light_stop_line_forward(latched, pos, yaw)
            if fwd_line > -12.0:
                self._cross_signal_latch = latched
                return latched
            self._cross_signal_latch = None

        # 2) 重新选择：按“前方最近的停止线”选灯，而不是按灯杆位置
        #    或道路 id 优先。同一条路可能有多盏灯，远处那盏会把近侧
        #    停止线的红灯顶掉（实测开局锁到了 64m 外的灯，车辆经过
        #    25m 处红灯时以为远处灯是绿灯，被按闯红灯 5*v 扣分）。
        chosen = None
        best_score = None
        for group in msg.traffic_light_groups:
            for light in group.traffic_lights:
                metrics = self._light_stop_line_metrics(light, pos, yaw)
                if metrics is None:
                    continue
                _dist, forward, lateral = metrics
                if forward < -1.0:
                    continue
                if forward > cfg.CROSSROADS_SIGNAL_AHEAD:
                    continue
                # 横向过大的停止线属于横向道路，不能当成自车停止线
                if abs(lateral) > 8.0:
                    continue
                own_road = bool(
                    ego_road and getattr(light, "road_id", "") == ego_road)
                # 以停止线距离为主；本道路的灯只在 3m 以内略微优先，
                # 不能压过明显更近的停止线（远处同道路的灯会把近侧
                # 红灯顶掉）。
                score = forward - (3.0 if own_road else 0.0)
                if best_score is None or score < best_score:
                    best_score = score
                    chosen = light
        self._cross_signal_latch = chosen
        return chosen

    # [场景] 十字路口通行 | 任务：计算信号灯停止线的纵向距离
    def _light_stop_line_metrics(self, light, pos: Vector3,
                                 yaw: float):
        """信号灯对应停止线最近点的 ``(距离, 纵向, 横向)``。

        纵向 > 0 表示停止线在车前；横向的绝对值用于排除横向道路的
        停止线。找不到停止线时返回 None。
        """
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        best = None
        for p in self._stop_line_points_for_light(light, pos, yaw):
            dx = p.x - pos.x
            dy = p.y - pos.y
            d = math.hypot(dx, dy)
            if best is None or d < best[0]:
                best = (d, dx * cos_y + dy * sin_y,
                        -dx * sin_y + dy * cos_y)
        return best

    # [场景] 十字路口通行 | 任务：计算车头到停止线的前向距离
    def _light_stop_line_forward(self, light, pos: Vector3,
                                 yaw: float) -> float:
        """信号灯对应停止线相对自车的纵向距离（负值表示已在车后）。"""
        metrics = self._light_stop_line_metrics(light, pos, yaw)
        if metrics is None:
            return float("inf")
        return metrics[1]

    # [场景] 十字路口通行 | 任务：提取指定信号灯对应的停止线点
    def _stop_line_points_for_light(self, light, pos: Vector3 | None = None,
                                    yaw: float | None = None):
        """信号灯对应的停止线点。

        优先取灯所属道路的停止线；road_id 对不上时，只退回自车所在
        道路的停止线，最后才取“前方最近的停止线点”。不能像以前那样
        把全图停止线混在一起返回，否则选错灯时 d_line 会跳到别的路口。
        """
        if self._static is None:
            return []
        for road in self._static.roads:
            if getattr(road, "id", "") == getattr(light, "road_id", ""):
                pts = getattr(road, "stop_line", []) or []
                if pts:
                    return pts
        if pos is not None:
            road_id = self._road_id_near(pos, yaw)
            if road_id:
                for road in self._static.roads:
                    if getattr(road, "id", "") == road_id:
                        pts = getattr(road, "stop_line", []) or []
                        if pts:
                            return pts
            # 最后兜底：只取自车前方、横向范围内的最近一点，避免把
            # 路口其它方向的停止线混进来。
            if yaw is not None:
                cos_y, sin_y = math.cos(yaw), math.sin(yaw)
                best_pt = None
                best_fwd = float("inf")
                for road in self._static.roads:
                    for p in getattr(road, "stop_line", []) or []:
                        dx = p.x - pos.x
                        dy = p.y - pos.y
                        fwd = dx * cos_y + dy * sin_y
                        lateral = abs(-dx * sin_y + dy * cos_y)
                        if fwd < -2.0 or lateral > 12.0:
                            continue
                        if fwd < best_fwd:
                            best_fwd = fwd
                            best_pt = p
                if best_pt is not None:
                    return [best_pt]
        return []

    # ---------- 闯红灯判定（车头越线瞬间快照） ----------
    # [场景] 十字路口通行 | 任务：复位闯红灯越线快照
    def _reset_line_crossing(self):
        """复位车头越线快照（场景重开/切换路口元素时调用）。"""
        self._line_cross_light_id = ""
        self._line_cross_state = None
        self._line_cross_speed = 0.0
        self._line_cross_time = -1.0
        self._line_cross_head_gap = float("inf")
        self._line_cross_recorded = False

    # [场景] 十字路口通行 | 任务：车头越线瞬间记录灯态与车速快照
    def _record_head_crossing(self, light, state, head_gap: float,
                              speed: float, used_time: float):
        """记录车头越过停止线瞬间的灯态和车速，并判定闯红灯。

        评分只看“车头越过停止线那一刻”的灯态和车速：越线后灯再变
        红不算闯红灯；越线瞬间是红灯，则按该瞬间车速 5*v 扣分。
        ``head_gap`` 为车头到停止线的纵向距离，正值表示尚未越线。
        """
        if self._cross_red_violation:
            # 已经判定过闯红灯：保留越线瞬间快照，避免被后面路口的
            # 绿灯越线覆盖，报告里的灯态/车速始终对应违规那一次。
            return
        light_id = getattr(light, "id", "") or ""
        if light_id != self._line_cross_light_id:
            self._line_cross_light_id = light_id
            self._line_cross_recorded = False
        if not math.isfinite(head_gap):
            return
        if head_gap > 3.0:
            # 又回到停止线前较远处：允许下一次越线重新记录
            self._line_cross_recorded = False
            return
        if self._line_cross_recorded or head_gap > 0.05:
            return
        # 本帧车头越过停止线：锁存瞬时灯态/车速（只记一次）
        self._line_cross_recorded = True
        self._line_cross_state = state
        self._line_cross_speed = abs(float(speed))
        self._line_cross_time = used_time
        self._line_cross_head_gap = head_gap
        if (state == TrafficLightState.RED
                and self._line_cross_speed > 0.05):
            self._cross_red_violation = True
            self._cross_red_violation_speed = self._line_cross_speed
            print(f"[红灯判定] 车头越线瞬间为红灯 "
                  f"v={self._line_cross_speed:.2f}m/s，"
                  f"预计扣 {5.0 * self._line_cross_speed:.1f} 分")

    # ---------- 十字路口起步变道 ----------
    # [场景] 十字路口通行 | 任务：复位进入路口时的起步变道规划
    def _reset_cross_start_lane(self):
        """复位起步变道状态（场景重开时调用）。"""
        self._cross_start_lane_planned = False
        self._cross_start_lane_offset = None
        self._cross_start_lane_side = 0.0
        self._cross_start_lane_s0 = 0.0
        self._cross_start_lane_id = ""

    # [场景] 十字路口通行 | 任务：检查目标车道前后方是否净空
    def _cross_start_lane_clear(self, msg: SimCarMsg,
                                lane_pts: list[Vector3], width: float,
                                pos: Vector3, yaw: float) -> bool:
        """目标车道起步段是否有车：有车就不变道，避免碰撞扣分。"""
        cfg = self.cfg
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        half = width * 0.5
        ego_id = getattr(msg.main_vehicle, "id", None)
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            if ego_id is not None and getattr(ob, "id", None) == ego_id:
                continue
            dx = float(ob.pos_x) - pos.x
            dy = float(ob.pos_y) - pos.y
            forward = dx * cos_y + dy * sin_y
            if (forward < -cfg.CROSSROADS_START_LANE_CLEAR_REAR
                    or forward > cfg.CROSSROADS_START_LANE_CLEAR_AHEAD):
                continue
            idx = closest_point_index(
                lane_pts, Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
            lat = math.hypot(
                float(ob.pos_x) - lane_pts[idx].x,
                float(ob.pos_y) - lane_pts[idx].y,
            )
            ob_half = max(
                0.8, float(getattr(ob, "width", 0.0) or 1.8) * 0.5)
            if lat < half + ob_half + 0.3:
                return False
        return True

    # [场景] 十字路口通行 | 任务：在相邻同向车道中挑选可换道的目标车道
    def _cross_start_lane_candidate(self, msg: SimCarMsg, lane,
                                    base_pts: list[Vector3], pos: Vector3,
                                    yaw: float, lane_attr: str,
                                    border_attr: str):
        """检查 ``lane_attr`` 方向的相邻同向车道是否可换。

        返回 ``(target_lane, target_pts)`` 或 None。只允许跨虚线换道，
        实线/边线/双黄线一侧不允许；对向车道（路径方向相反）排除。
        """
        cfg = self.cfg
        lid = getattr(lane, lane_attr, "") or ""
        item = self._lane_by_id.get(lid)
        if item is None:
            return None
        border = getattr(lane, border_attr, None)
        if self._cx_border_type(border) != LineType.DASH_LINE.value:
            return None
        target_lane, target_pts, _ = item
        if len(target_pts) < 2:
            return None
        width = float(getattr(target_lane, "width", 0.0) or 0.0)
        if width < cfg.CROSSROADS_START_LANE_WIDTH_MIN:
            return None
        bi = closest_point_index(base_pts, pos)
        bx, by = self._path_tangent5(base_pts, bi)
        ti = closest_point_index(target_pts, pos)
        tx, ty = self._path_tangent5(target_pts, ti)
        if tx * bx + ty * by < 0.5:      # 对向车道不换
            return None
        if not self._cross_start_lane_clear(
                msg, target_pts, width, pos, yaw):
            print(f"[十字路口起步变道] 目标车道 {lid} 起步段有车，"
                  f"保持原车道")
            return None
        return target_lane, target_pts

    # [场景] 十字路口通行 / 无保护左转 | 任务：交给 li.py 路口管线完成选灯、停车、让行与转向
    def _li_control(self, msg: SimCarMsg) -> VehicleControl:
        """十字路口 / 无保护左转：交给 li.py 路口管线。"""
        if self._li_intersection is None:
            # init_scene 之前不应走到这里；兜底保持原巡航
            return self._control_cruise(msg)
        return self._li_intersection.step(msg)

    # [场景] 十字路口通行 | 任务：兼容入口，实际控制已走 _li_control
    def _control_crossroads(self, msg: SimCarMsg,
                            left_turn: bool = False) -> VehicleControl:
        """十字路口：旧实现已移除，统一走 li.py 路口管线。"""
        return self._li_control(msg)

    # [场景] 左侧车道超车 | 任务：找本车道前方需要超越的车辆
    def _find_overtake_front(self, msg: SimCarMsg, pos: Vector3, yaw: float):
        """找前方尚未横向错开的前车，返回 ``(ob, 纵向距离, 横向距离)``。

        只有横向中心距小于 ``(自车宽+前车宽)/2 + 横向余量`` 时才认为
        仍可能碰到；一旦横向错开，就允许高速通过，不再按跟车间距限速。
        """
        front_types = {
            ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
            ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
        }
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        ego_w = max(1.0, msg.main_vehicle.width)
        best = None
        for ob in msg.obstacles:
            if ob.type not in front_types:
                continue
            dx = ob.pos_x - pos.x
            dy = ob.pos_y - pos.y
            forward = dx * cos_y + dy * sin_y
            if forward <= 0:
                continue
            lateral = abs(-dx * sin_y + dy * cos_y)
            ob_w = getattr(ob, "width", 0.0) or 1.8
            clear_lateral = (
                (ego_w + ob_w) * 0.5 + self.cfg.OVERTAKE_LATERAL_MARGIN
            )
            if lateral >= clear_lateral:
                # 已经横向错开，车身边缘有安全余量，可以高速超越
                continue
            if best is None or forward < best[1]:
                best = (ob, forward, lateral)
        return best

    # ---------- 左侧车道超车（规则 2.14，移植自 controller5） ----------
    # [泊车] 状态复位 | 任务：复位车位、阶段、规划路径与揉库计数
    def _reset_park(self):
        """清空通用/异形泊车规划状态（初始化 / 切换场景时调用）。"""
        self._park_phase = ParkPhase.APPROACH
        self._park_phase_start = 0.0
        self._park_slot = None        # 选中的停车位障碍物
        self._park_target = None      # 目标车位中心 Vector3
        self._park_nose = None        # 停入后车头朝向单位向量 (x, y)
        self._park_axis = None        # 车位长轴单位向量
        self._park_entry = None       # 车位中心 → 车道（入口）方向单位向量
        self._park_lane_dir = None    # 接近车道的行驶方向单位向量
        self._park_staging = None     # 倒车准备点（车位旁）Vector3
        self._park_stage_edge = None  # 车位前方第一辆车迎车侧边缘（车尾对齐处）
        self._park_turn_point = None  # 前进入库转弯点（车道投影点之前）Vector3
        self._park_lateral = 0.0      # 车道到车位中心的横向距离 m
        self._park_reverse_in = True  # True=倒车入库；False=前进驶入
        self._park_path = []          # 入库路径点
        self._park_path_len = []      # 入库路径累计弧长
        self._park_best_dist = float("inf")  # 入库时距车位中心的最小距离
        self._park_hold_reported = False
        # ---- 黄实线防护 ----
        self._park_line_border = None  # 本次泊车需要避让的实线折线
        self._park_line_side = None    # 进入泊车时自车所在的安全侧：+1 左 / -1 右
        self._park_line_seg = None     # 黄实线最近线段 (ax, ay, dx, dy)
        # ---- 入位后姿态调整 ----
        self._park_final_target = None  # 与周围车辆对齐后的最终位置 Vector3
        self._park_final_yaw = None     # 最终车头朝向 rad
        self._park_lateral_target = None  # 停在两车中间时的横向偏移 m
        self._park_adjust_dir = 1       # 调整方向：+1 前进 / -1 倒车
        self._park_adjust_pull = False  # 本段调整是否为「退出车位」
        self._park_adjust_shuttles = 0  # 已换向次数
        self._park_adjust_anchor = None  # 本段调整的起点 Vector3
        # ---- 垂直车道泊车专用（规则 2.21） ----
        self._park_vertical = False     # 本次车位是否按垂直泊车流程处理
        # ---- 异形/斜列车位专用（规则 2.23） ----
        self._park_angled = False       # 本次车位是否斜列（长轴与入口成夹角）
        # ---- 平行/斜坡泊车专用（规则 2.22 / 2.24） ----
        self._park_parallel = False     # 本次车位是否按平行泊车流程处理
        # ---- 平行车道泊车专用（规则 2.22，controller6） ----
        self._park_lane_phase = None    # None/APPROACH/REVERSE/HOLD
        self._park_lane_start = 0.0     # 当前阶段开始时刻 s
        self._park_lane_best = float("inf")  # 倒车距车位中心的最小距离 m
        self._park_vertical_clear = None  # 规划路径与邻车的最小间隙 m
        self._park_vertical_curv = None   # 规划路径最大曲率 1/m
        self._park_plan_line_clear = float("inf")  # 规划路径距黄实线余量 m
        self._park_shift_time = 0.0      # 进入 SHIFT 的时刻 s
        self._park_vertical_blocked = False  # 倒车间隙过小，已报告过
        self._park_line_blocked = False      # 倒车贴近黄实线，已报告过
        self._park_prev_throttle = 0.0       # 上一帧油门（命令限幅用）
        self._park_replan_tries = 0          # 规划失败后回退补进的次数
        self._park_prev_brake = 0.0          # 上一帧刹车（命令限幅用）
        self._park_cmd_frames = 0            # 垂直泊车命令帧计数
                                             # （起步几帧软油门，防 |a|>5）
        self._park_throttle_cap = 0.004      # 垂直泊车自适应油门上限定
                                             # （从极小值按实测加速度放大）
        self._park_last_phase = None         # 上一个泊车阶段（换向重软起步）
        self._park_rev_speed_f = None        # 倒车速度低通（匀速更稳）
        # 解析倒车路径的圆弧段信息 (s0, 弧长, 带符号曲率)，供前馈直接使用
        self._park_v_arc = None
        self._park_v_rear_path = None   # 后轴轨迹（中心轨迹沿行进方向平移得到）
        self._park_v_rear_len = None
        # ---- 垂直泊车评分遥测（规则 2.21） ----
        self._park_hold_start = None
        self._park_hold_time = 0.0
        self._park_stop_distance = float("inf")
        self._park_stopped = False
        self._park_stop_heading_err = float("inf")
        self._park_stop_lateral_err = float("inf")
        self._park_stop_along_err = float("inf")
        self._park_lateral_tol = self.cfg.VERTICAL_PARK_LATERAL_TOL
        self._park_min_obstacle = float("inf")
        self._park_min_clearance = float("inf")
        self._park_min_left_clearance = float("inf")
        self._park_max_reverse_speed = 0.0
        self._park_max_pos_accel = 0.0
        # controller7 垂直泊车流程状态（规则 2.21）
        self._reset_park7_state()

    # [场景] 左侧车道超车 | 任务：复位超车阶段、变道进度与终点车道统计
    def _reset_overtake5(self):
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
        self._ot_geometry_done = False
        self._ot_ref_path = []
        self._ot_ref_cum = []
        self._ot_base_lane = None
        self._ot_left_lane = None
        self._ot_base_offset = 0.0
        self._ot_left_offset = None
        self._ot_left_target = None
        self._ot_final_offset = 0.0
        self._ot_left_border = None
        self._ot_right_border = None
        self._ot_use_lane_path = False
        self._ot_finish_arc = None
        self._lane_last_throttle = 0.0
        self._lane_last_brake = 0.0
        self._steer_gain = self.cfg.PP_STEERING_GAIN
        if not self._lane_index:
            self._build_lane_index5(self._static)

    # [场景] 左侧车道超车 | 任务：建立车道中心线/边界索引
    def _build_lane_index5(self, static: SceneStaticData | None):
        self._lane_index = []
        self._lane_by_id = {}
        if static is None:
            return
        for road in static.roads:
            for lane in road.lanes:
                pts = [Vector3(p.x, p.y, 0.0) for p in lane.path_points]
                if len(pts) < 2:
                    continue
                item = (lane, pts, arc_lengths5(pts))
                self._lane_index.append(item)
                self._lane_by_id[lane.id] = item

    @staticmethod
    # [场景] 左侧车道超车 | 任务：取路径指定下标处的切向角
    def _path_tangent5(path: list[Vector3], idx: int) -> tuple[float, float]:
        a = path[max(idx - 1, 0)]
        b = path[min(idx + 1, len(path) - 1)]
        dx, dy = b.x - a.x, b.y - a.y
        n = math.hypot(dx, dy)
        if n < 1e-9:
            return 1.0, 0.0
        return dx / n, dy / n

    # [场景] 左侧车道超车 | 任务：按位置和航向匹配最近车道
    def _nearest_lane5(self, pos: Vector3, yaw: float | None = None):
        best = None
        best_lat = float("inf")
        fx, fy = (
            (math.cos(yaw), math.sin(yaw))
            if yaw is not None else (0.0, 0.0)
        )
        for lane, pts, cum in self._lane_index:
            _, lat = project_on_trajectory(pts, cum, pos)
            if yaw is not None:
                idx = closest_point_index(pts, pos)
                tx, ty = self._path_tangent5(pts, idx)
                if tx * fx + ty * fy < 0.5:
                    continue
            if lat < best_lat:
                best_lat = lat
                best = (lane, pts, cum)
        return best

    @staticmethod
    # [场景] 左侧车道超车 | 任务：提取车道左右边界点列
    def _border_points5(lane, attr: str) -> list[Vector3]:
        border = getattr(lane, attr, None)
        points = getattr(border, "path_points", None) or []
        return [Vector3(p.x, p.y, 0.0) for p in points]

    @staticmethod
    # [场景] 左侧车道超车 | 任务：计算两条折线之间的横向偏移量
    def _offset_of5(path_pts: list[Vector3], ref_pts: list[Vector3],
                    ref_idx: int) -> float:
        p = ref_pts[min(ref_idx, len(ref_pts) - 1)]
        cte, _ = cross_track_error(path_pts, p)
        return -cte

    # [场景] 左侧车道超车 | 任务：判断推荐轨迹是否已驶出本车道
    def _trajectory_leaves_lane5(self, traj: list[Vector3],
                                 lane_pts: list[Vector3],
                                 lane_cum: list[float],
                                 ego_idx: int) -> bool:
        if len(traj) < 2 or len(lane_pts) < 2:
            return False
        n = len(traj)
        for frac in (0.4, 0.6, 0.8):
            idx = min(
                ego_idx + max(int((n - ego_idx) * frac), 1), n - 1,
            )
            _, lat = project_on_trajectory(lane_pts, lane_cum, traj[idx])
            if lat > 1.5:
                return True
        return False

    # [场景] 左侧车道超车 | 任务：寻找可用的高速（左）车道
    def _find_left_lane5(self, base_lane, base_pts: list[Vector3],
                         pos: Vector3):
        base_idx = closest_point_index(base_pts, pos)
        bx, by = self._path_tangent5(base_pts, base_idx)
        best = None
        best_off = float("inf")
        for lane, pts, cum in self._lane_index:
            if lane is base_lane or len(pts) < 2:
                continue
            if (float(getattr(lane, "width", None) or 0.0)
                    < self.cfg.OVERTAKE_LANE_MIN_WIDTH):
                continue
            cand_idx = closest_point_index(pts, pos)
            tx, ty = self._path_tangent5(pts, cand_idx)
            if tx * bx + ty * by < 0.5:
                continue
            off = self._offset_of5(pts, base_pts, base_idx)
            if 0.5 < off < 8.0 and off < best_off:
                best_off = off
                best = (lane, pts, cum)
        return best

    # [场景] 左侧车道超车 | 任务：确定回到终点车道的最终横向偏移
    def _resolve_final_offset5(self, msg: SimCarMsg,
                               ref_pts: list[Vector3]) -> float:
        ep = msg.scene_status.end_point
        if ep is None:
            return self._ot_base_offset
        idx = closest_point_index(ref_pts, ep)
        tx, ty = self._path_tangent5(ref_pts, idx)
        lane = self._nearest_lane5(ep, math.atan2(ty, tx))
        if lane is not None:
            if (self._ot_left_lane is not None
                    and lane[0] is self._ot_left_lane):
                return (self._ot_left_target
                        if self._ot_left_target is not None
                        else self._ot_base_offset)
            if (self._ot_base_lane is not None
                    and lane[0] is self._ot_base_lane):
                return self._ot_base_offset
        cte_end, _ = cross_track_error(ref_pts, ep)
        if (self._ot_left_target is not None
                and abs(cte_end - self._ot_left_target)
                < abs(cte_end - self._ot_base_offset)):
            return self._ot_left_target
        return self._ot_base_offset

    @staticmethod
    # [场景] 左侧车道超车 | 任务：计算终点检查点在参考线上的弧长
    def _resolve_finish_arc5(msg: SimCarMsg, ref_pts: list[Vector3],
                             ref_cum: list[float]) -> float:
        ep = msg.scene_status.end_point
        if ep is not None:
            arc, _ = project_on_trajectory(ref_pts, ref_cum, ep)
            return arc
        return ref_cum[-1]

    # [场景] 左侧车道超车 | 任务：测量车道宽度、可横移量与变道纵向距离
    def _measure_overtake_geometry5(self, msg: SimCarMsg,
                                    traj: list[Vector3],
                                    pos: Vector3, yaw: float):
        cfg = self.cfg
        if not self._lane_index:
            self._build_lane_index5(self._static)
        ego_idx = closest_point_index(traj, pos)
        ego_width = float(
            getattr(msg.main_vehicle, "width", None) or 1.8
        )
        base = self._nearest_lane5(pos, yaw)
        if base is None:
            self._ot_use_lane_path = False
            self._ot_ref_path = traj
            self._ot_ref_cum = arc_lengths5(traj)
            self._ot_base_lane = None
            self._ot_left_lane = None
            self._ot_base_offset = 0.0
            self._ot_left_offset = cfg.OVERTAKE_DEFAULT_LANE_WIDTH
            self._ot_left_target = (
                self._ot_left_offset - cfg.OVERTAKE_SHIFT_INSET
            )
            self._ot_final_offset = 0.0
            ep = msg.scene_status.end_point
            if ep is not None:
                cte_end, _ = cross_track_error(traj, ep)
                if (abs(cte_end - self._ot_left_target)
                        < abs(cte_end - self._ot_base_offset)):
                    self._ot_final_offset = self._ot_left_target
            self._ot_left_border = None
            self._ot_right_border = None
            self._ot_finish_arc = self._resolve_finish_arc5(
                msg, traj, self._ot_ref_cum,
            )
            self._ot_geometry_done = True
            print(
                "[超车几何] 无车道数据，按默认车道宽 "
                f"{cfg.OVERTAKE_DEFAULT_LANE_WIDTH:.2f}m 兜底"
            )
            return

        base_lane, base_pts, base_cum = base
        self._ot_use_lane_path = self._trajectory_leaves_lane5(
            traj, base_pts, base_cum, ego_idx,
        )
        if self._ot_use_lane_path:
            ref_pts, ref_cum = base_pts, base_cum
        else:
            ref_pts, ref_cum = traj, arc_lengths5(traj)
        ref_idx = closest_point_index(ref_pts, pos)
        self._ot_ref_path = ref_pts
        self._ot_ref_cum = ref_cum
        self._ot_base_lane = base_lane
        self._ot_base_offset = (
            0.0 if self._ot_use_lane_path
            else self._offset_of5(base_pts, ref_pts, ref_idx)
        )

        self._ot_left_lane = None
        left = self._lane_by_id.get(
            getattr(base_lane, "left_lane_id", "") or ""
        )
        if left is not None:
            cand_lane, cand_pts, _ = left
            cand_idx = closest_point_index(cand_pts, pos)
            tx, ty = self._path_tangent5(cand_pts, cand_idx)
            bx, by = self._path_tangent5(
                base_pts, closest_point_index(base_pts, pos),
            )
            width = float(getattr(cand_lane, "width", None) or 0.0)
            if (width < cfg.OVERTAKE_LANE_MIN_WIDTH
                    or tx * bx + ty * by < 0.5):
                left = None
        if left is None:
            left = self._find_left_lane5(base_lane, base_pts, pos)
        if left is not None:
            self._ot_left_lane = left[0]
            self._ot_left_offset = self._offset_of5(
                left[1], ref_pts, ref_idx,
            )
        else:
            lane_w = float(
                getattr(base_lane, "width", None)
                or cfg.OVERTAKE_DEFAULT_LANE_WIDTH
            )
            self._ot_left_offset = self._ot_base_offset + lane_w
        self._ot_left_target = (
            self._ot_left_offset - cfg.OVERTAKE_SHIFT_INSET
        )

        left_lane = self._ot_left_lane
        left_border_pts = (
            self._border_points5(left_lane, "left_border")
            if left_lane is not None else []
        )
        if len(left_border_pts) < 2:
            left_border_pts = self._border_points5(
                base_lane, "left_border",
            )
        self._ot_left_border = (
            self._offset_of5(left_border_pts, ref_pts, ref_idx)
            if len(left_border_pts) >= 2 else None
        )
        right_border_pts = self._border_points5(
            base_lane, "right_border",
        )
        self._ot_right_border = (
            self._offset_of5(right_border_pts, ref_pts, ref_idx)
            if len(right_border_pts) >= 2 else None
        )

        if self._ot_left_border is not None:
            max_target = (
                self._ot_left_border - ego_width / 2.0
                - cfg.OVERTAKE_EDGE_MARGIN
            )
            self._ot_left_target = min(
                self._ot_left_target, max_target,
            )
        if self._ot_right_border is not None:
            min_base = (
                self._ot_right_border + ego_width / 2.0
                + cfg.OVERTAKE_EDGE_MARGIN
            )
            self._ot_base_offset = max(
                self._ot_base_offset, min_base,
            )

        self._ot_final_offset = self._resolve_final_offset5(
            msg, ref_pts,
        )
        self._ot_finish_arc = self._resolve_finish_arc5(
            msg, ref_pts, ref_cum,
        )
        self._ot_geometry_done = True
        print(
            f"[超车几何] base={self._ot_base_offset:+.2f} "
            f"left={self._ot_left_offset:+.2f} "
            f"target={self._ot_left_target:+.2f} "
            f"final={self._ot_final_offset:+.2f} "
            f"左边界={self._ot_left_border} "
            f"右边界={self._ot_right_border} "
            f"finish_arc={self._ot_finish_arc:.1f}m "
            f"use_lane_path={self._ot_use_lane_path}"
        )

    # [场景] 左侧车道超车 | 任务：抑制超车过程中车角压线
    def _overtake_corner_protection5(self, msg: SimCarMsg,
                                     ref_pts: list[Vector3],
                                     steer: float) -> float:
        if (self._ot_left_border is None
                and self._ot_right_border is None):
            return steer
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ego_len = float(
            getattr(msg.main_vehicle, "length", None) or 4.5
        )
        ego_w = float(
            getattr(msg.main_vehicle, "width", None) or 1.8
        )
        margin = self.cfg.OVERTAKE_EDGE_MARGIN
        cy, sy = math.cos(yaw), math.sin(yaw)
        for along in (ego_len / 2.0, -ego_len / 2.0):
            for lat in (ego_w / 2.0, -ego_w / 2.0):
                cx = pos.x + along * cy - lat * sy
                ccy = pos.y + along * sy + lat * cy
                cte, _ = cross_track_error(
                    ref_pts, Vector3(cx, ccy, 0.0),
                )
                if (self._ot_left_border is not None
                        and cte > self._ot_left_border - margin):
                    excess = cte - (self._ot_left_border - margin)
                    corr = max(0.15, min(0.8, 1.0 * excess + 0.15))
                    return max(steer, corr)
                if (self._ot_right_border is not None
                        and cte < self._ot_right_border + margin):
                    excess = (
                        self._ot_right_border + margin
                    ) - cte
                    corr = max(0.15, min(0.8, 1.0 * excess + 0.15))
                    return min(steer, -corr)
        return steer

    @staticmethod
    # [场景] 左侧车道超车 | 任务：按障碍物 id 查找目标前车
    def _ot_find_obstacle5(msg: SimCarMsg, ob_id: int):
        for ob in msg.obstacles:
            if ob.id == ob_id:
                return ob
        return None

    # [场景] 左侧车道超车 | 任务：跟踪本车道前车的位置与速度
    def _ot_track_front5(self, msg: SimCarMsg, ref_pts: list[Vector3],
                         ref_cum: list[float], ego_arc: float):
        cfg = self.cfg
        ob = None
        if self._ot_front_id is not None:
            ob = self._ot_find_obstacle5(msg, self._ot_front_id)
            if ob is None:
                self._ot_front_id = None
        if ob is None:
            best = None
            best_d = float("inf")
            for cand in msg.obstacles:
                if (cand.id == msg.main_vehicle.id
                        or cand.type not in VEHICLE_TYPES):
                    continue
                ob_pos = Vector3(cand.pos_x, cand.pos_y, 0.0)
                arc, _ = project_on_trajectory(
                    ref_pts, ref_cum, ob_pos,
                )
                d = arc - ego_arc
                if not (0.5 <= d <= cfg.FOLLOW_RANGE):
                    continue
                cte, _ = cross_track_error(ref_pts, ob_pos)
                if abs(cte - self._ot_base_offset) > cfg.OVERTAKE_LANE_HALF:
                    continue
                if d < best_d:
                    best_d, best = d, cand
            if best is not None:
                self._ot_front_id = best.id
            ob = best
        if ob is None:
            return None, None, None
        ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
        arc, _ = project_on_trajectory(ref_pts, ref_cum, ob_pos)
        tx, ty = self._path_tangent5(
            ref_pts, closest_point_index(ref_pts, ob_pos),
        )
        v_along = max(0.0, ob.vel_x * tx + ob.vel_y * ty)
        return ob, arc, v_along

    # [场景] 左侧车道超车 | 任务：检查左车道前后方是否允许变道
    def _ot_left_clear5(self, msg: SimCarMsg, ref_pts: list[Vector3],
                        ref_cum: list[float], ego_arc: float) -> bool:
        target = self._ot_left_target
        if target is None:
            return False
        cfg = self.cfg
        for ob in msg.obstacles:
            if (ob.id == msg.main_vehicle.id
                    or ob.type not in VEHICLE_TYPES):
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

    # [场景] 左侧车道超车 | 任务：按回并后剩余距离限制车速
    def _ot_return_speed_cap5(self, remaining_after: float) -> float:
        cfg = self.cfg
        left = self._ot_left_target
        if left is None:
            return cfg.OVERTAKE_MAX_SPEED
        delta = abs(self._ot_final_offset - left)
        if delta < 0.5:
            return cfg.OVERTAKE_MAX_SPEED
        available = max(
            remaining_after - cfg.OVERTAKE_RETURN_RESERVE, 1.0,
        )
        min_len = cfg.OVERTAKE_RETURN_MIN_SHIFT_DIST
        if available <= min_len:
            return 4.0
        k = math.sqrt(
            6.0 * max(delta, 1.0) / cfg.OVERTAKE_LAT_ACCEL
        )
        if not cfg.OVERTAKE_STOP_AT_END:
            v = available / k
            return max(4.0, min(cfg.OVERTAKE_MAX_SPEED, v))
        a_coef = 1.0 / (2.0 * cfg.OVERTAKE_END_DECEL)
        disc = k * k + 4.0 * a_coef * available
        v = (-k + math.sqrt(disc)) / (2.0 * a_coef)
        if k * v < min_len:
            v = math.sqrt(
                2.0 * cfg.OVERTAKE_END_DECEL * (available - min_len)
            )
        return max(4.0, min(cfg.OVERTAKE_MAX_SPEED, v))

    # [场景] 左侧车道超车 | 任务：规划 S 形左变道的纵向距离与横向目标
    def _ot_plan_shift5(self, speed: float, delta: float) -> float:
        cfg = self.cfg
        v = max(min(speed, cfg.OVERTAKE_SHIFT_SPEED), 4.0)
        lat = max(abs(delta), 1.0)
        length = v * math.sqrt(6.0 * lat / cfg.OVERTAKE_LAT_ACCEL)
        return max(cfg.OVERTAKE_SHIFT_MIN_DIST,
                   min(cfg.OVERTAKE_SHIFT_MAX_DIST, length))

    # [场景] 左侧车道超车 | 任务：规划回原车道的横向过渡
    def _ot_plan_return_shift5(self, speed: float, delta: float) -> float:
        cfg = self.cfg
        v = max(min(speed, cfg.OVERTAKE_MAX_SPEED), 4.0)
        lat = max(abs(delta), 1.0)
        length = v * math.sqrt(6.0 * lat / cfg.OVERTAKE_LAT_ACCEL)
        return max(cfg.OVERTAKE_RETURN_MIN_SHIFT_DIST,
                   min(cfg.OVERTAKE_SHIFT_MAX_DIST, length))

    # [场景] 左侧车道超车 | 任务：启动一次变道并记录起始弧长与目标偏移
    def _ot_begin_shift5(self, ego_arc: float, speed: float,
                         cte_from: float, cte_to: float,
                         phase: OvertakePhase):
        self._ot_phase = phase
        self._ot_shift_start_arc = ego_arc
        self._ot_shift_from = cte_from
        self._ot_shift_to = cte_to
        if phase == OvertakePhase.SHIFT_RIGHT:
            self._ot_shift_dist = self._ot_plan_return_shift5(
                speed, cte_to - cte_from,
            )
        else:
            self._ot_shift_dist = self._ot_plan_shift5(
                speed, cte_to - cte_from,
            )

    # [场景] 左侧车道超车 | 任务：按已行驶弧长插值当前横向偏移
    def _ot_offset_at5(self, arc: float) -> float:
        phase = self._ot_phase
        base = self._ot_base_offset
        left = (self._ot_left_target
                if self._ot_left_target is not None else base)
        final = self._ot_final_offset
        if phase in (OvertakePhase.FOLLOW, OvertakePhase.STOPPED):
            return base
        if phase in (OvertakePhase.WAIT_LEFT,
                     OvertakePhase.WAIT_RIGHT):
            return self._ot_shift_to
        if phase == OvertakePhase.OVERTAKE:
            return left
        if phase in (OvertakePhase.SHIFT_LEFT,
                     OvertakePhase.SHIFT_RIGHT):
            shift = max(self._ot_shift_dist, 1.0)
            u = smootherstep01(
                (arc - self._ot_shift_start_arc) / shift
            )
            return self._ot_shift_from + (
                self._ot_shift_to - self._ot_shift_from
            ) * u
        return final

    # [场景] 左侧车道超车 | 任务：按当前偏移重建参考路径点列
    def _ot_build_reference5(self) -> list[Vector3]:
        ref: list[Vector3] = []
        for i, p in enumerate(self._ot_ref_path):
            tx, ty = self._path_tangent5(self._ot_ref_path, i)
            off = self._ot_offset_at5(self._ot_ref_cum[i])
            ref.append(Vector3(p.x - ty * off, p.y + tx * off, p.z))
        return ref

    # [场景] 左侧车道超车 | 任务：判断前车是否仍在自车目标车道内
    def _ot_front_in_lane5(self, msg: SimCarMsg, ref_pts: list[Vector3],
                           ref_cum: list[float], ego_arc: float,
                           lane_off: float):
        cfg = self.cfg
        ego_len = float(
            getattr(msg.main_vehicle, "length", None) or 4.5
        )
        pos = ego_pos(msg)
        best = None
        best_d = float("inf")
        for ob in msg.obstacles:
            if (ob.id == msg.main_vehicle.id
                    or ob.type not in VEHICLE_TYPES):
                continue
            ob_pos = Vector3(ob.pos_x, ob.pos_y, 0.0)
            if distance_2d(ob_pos, pos) > 60.0:
                continue
            cte, _ = cross_track_error(ref_pts, ob_pos)
            if abs(cte - lane_off) > cfg.OVERTAKE_LEFT_BAND:
                continue
            arc, _ = project_on_trajectory(ref_pts, ref_cum, ob_pos)
            d = arc - ego_arc
            if not (0.0 < d <= 45.0):
                continue
            flen = float(getattr(ob, "length", None) or 4.5)
            bumper = d - (ego_len + flen) / 2.0
            if bumper < best_d:
                best_d = bumper
                tx, ty = self._path_tangent5(
                    ref_pts, closest_point_index(ref_pts, ob_pos),
                )
                v_along = max(
                    0.0, ob.vel_x * tx + ob.vel_y * ty,
                )
                best = (bumper, v_along)
        return best

    # [场景] 左侧车道超车 | 任务：计算自车与前车的保险杠间距
    def _ot_obstacle_gap5(self, msg: SimCarMsg, pos: Vector3,
                          yaw: float) -> float:
        best = float("inf")
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            best = min(
                best, self._oriented_rect_gap(msg, pos, yaw, ob),
            )
        return best

    # [场景] 左侧车道超车 | 任务：踏板限幅/斜率限制，保证 |a|≤5
    def _ot_pedals5(self, throttle: float, brake: float):
        cfg = self.cfg
        if self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                              OvertakePhase.SHIFT_RIGHT):
            throttle_cap = cfg.OVERTAKE_SHIFT_THROTTLE_CAP
            brake_cap = cfg.OVERTAKE_SHIFT_BRAKE_CAP
        elif self._ot_phase == OvertakePhase.FOLLOW:
            throttle_cap = cfg.OVERTAKE_FOLLOW_THROTTLE_CAP
            brake_cap = cfg.OVERTAKE_BRAKE_CAP
        else:
            throttle_cap = cfg.OVERTAKE_THROTTLE_CAP
            brake_cap = cfg.OVERTAKE_BRAKE_CAP
        throttle = max(0.0, min(throttle_cap, throttle))
        brake = max(0.0, min(brake_cap, brake))
        slew = cfg.LANE_PEDAL_SLEW
        throttle = max(
            self._lane_last_throttle - slew,
            min(self._lane_last_throttle + slew, throttle),
        )
        brake = max(
            self._lane_last_brake - slew,
            min(self._lane_last_brake + slew, brake),
        )
        self._lane_last_throttle = throttle
        self._lane_last_brake = brake
        return throttle, brake

    # [场景] 左侧车道超车 | 任务：跟车→左变道→超越→回原车道→终点停车的状态机
    def _control_overtake5(self, msg: SimCarMsg) -> VehicleControl:
        """左侧车道超车（规则 2.14，controller5 移植）。

        复杂路况超车（规则 2.15）不是同一条流程：它用 li.py 的
        OVERTAKE 分支（按静态路线跟车 + 锁存左偏超车）。之前这里
        无条件走 controller5 的左车道超车逻辑，复杂路况场景里
        找不到左车道/被邻车 OBB 判成碰撞时会一直 hard_stop，
        表现为「一开始就不动」。
        """
        name = (msg.scene_status.sub_scene_name or "").lower()
        if "复杂路况" in name or "complex" in name:
            return self._control_li_overtake(msg)
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = max(0.0, msg.main_vehicle.speed)
        traj = msg.trajectory
        if self._static is not None and len(self._static.route) >= 2:
            traj = self._static.route
        if len(traj) < 2:
            return self._control_cruise(msg)
        if not self._ot_geometry_done:
            self._measure_overtake_geometry5(msg, traj, pos, yaw)
        ref_pts = self._ot_ref_path
        ref_cum = self._ot_ref_cum
        if len(ref_pts) < 2:
            return self._control_cruise(msg)
        ego_idx = closest_point_index(ref_pts, pos)
        ego_arc, _ = project_on_trajectory(ref_pts, ref_cum, pos)
        cte, _ = cross_track_error(ref_pts, pos)
        cfg = self.cfg
        base_off = self._ot_base_offset
        left_target = (
            self._ot_left_target
            if self._ot_left_target is not None
            else base_off + cfg.OVERTAKE_DEFAULT_LANE_WIDTH
        )
        final_off = self._ot_final_offset
        ego_len = float(
            getattr(msg.main_vehicle, "length", None) or 4.5
        )
        ego_w = float(
            getattr(msg.main_vehicle, "width", None) or 1.8
        )

        front, front_arc, front_v = self._ot_track_front5(
            msg, ref_pts, ref_cum, ego_arc,
        )
        front_gap = None
        need_lead = 0.0
        if front is not None and front_arc is not None:
            flen = float(getattr(front, "length", None) or 4.5)
            front_gap = (
                front_arc - ego_arc - (ego_len + flen) / 2.0
            )
            need_lead = (
                (ego_len + flen) / 2.0 + cfg.OVERTAKE_PASS_CLEARANCE
            )
        remaining = (
            self._ot_finish_arc - ego_arc
            if self._ot_finish_arc is not None else float("inf")
        )
        remaining_after = (
            self._ot_finish_arc - (front_arc + need_lead)
            if (self._ot_finish_arc is not None
                and front_arc is not None)
            else remaining
        )
        speed_cap = self._ot_return_speed_cap5(remaining_after)
        if front_v is not None:
            speed_cap = max(speed_cap, front_v + 3.0)
        speed_cap = min(speed_cap, cfg.OVERTAKE_MAX_SPEED)

        ep = msg.scene_status.end_point
        d_end = distance_2d(pos, ep) if ep is not None else None
        if cfg.OVERTAKE_STOP_AT_END:
            at_end = (
                d_end <= cfg.OVERTAKE_END_STOP_DIST
                if d_end is not None
                else remaining <= cfg.OVERTAKE_END_STOP_DIST
            )
            if at_end:
                self._ot_phase = OvertakePhase.STOPPED

        # ---------------- 相位切换 ----------------
        if self._ot_phase == OvertakePhase.FOLLOW:
            has_left_lane = (
                left_target - base_off >= cfg.OVERTAKE_MIN_LANE_SHIFT
            )
            slow_enough = (
                front_gap is not None
                and (speed <= cfg.OVERTAKE_SHIFT_ENTRY_SPEED + 1.5
                     or front_gap <= cfg.OVERTAKE_TRIGGER_GAP - 8.0)
            )
            fv = front_v if front_v is not None else 0.0
            left_clear = self._ot_left_clear5(
                msg, ref_pts, ref_cum, ego_arc,
            )
            if (front_gap is not None
                    and front_gap <= cfg.OVERTAKE_TRIGGER_GAP
                    and fv + 1.0 < cfg.OVERTAKE_CRUISE_SPEED
                    and has_left_lane
                    and slow_enough
                    and left_clear):
                self._ot_begin_shift5(
                    ego_arc, speed, cte, left_target,
                    OvertakePhase.SHIFT_LEFT,
                )
                print(
                    f"[超车] 开始向左变道: 前车保险杠间距 "
                    f"{front_gap:.1f}m, 左移 "
                    f"{left_target - base_off:+.2f}m, "
                    f"变道距离 {self._ot_shift_dist:.1f}m"
                )

        elif self._ot_phase == OvertakePhase.SHIFT_LEFT:
            traveled = ego_arc - self._ot_shift_start_arc
            if (traveled >= self._ot_shift_dist
                    and abs(cte - left_target) <= 0.45):
                if abs(final_off - left_target) < 1e-6:
                    self._ot_phase = OvertakePhase.FINISH
                else:
                    self._ot_phase = OvertakePhase.OVERTAKE
            elif traveled >= self._ot_shift_dist + 25.0:
                self._ot_phase = OvertakePhase.OVERTAKE

        elif self._ot_phase == OvertakePhase.OVERTAKE:
            if abs(final_off - left_target) < 1e-6:
                self._ot_phase = OvertakePhase.FINISH
            else:
                flen = float(getattr(front, "length", None) or 4.5)
                need_lead = (
                    (ego_len + flen) / 2.0
                    + cfg.OVERTAKE_PASS_CLEARANCE
                )
                passed = (
                    front_arc is not None
                    and ego_arc - front_arc >= need_lead
                )
                if front_arc is None:
                    passed = (
                        ego_arc - self._ot_shift_start_arc
                        >= self._ot_shift_dist + 12.0
                    )
                almost = (
                    front_arc is not None
                    and ego_arc > front_arc + 2.0
                    and remaining <= self._ot_plan_return_shift5(
                        speed, final_off - left_target,
                    ) + cfg.OVERTAKE_RETURN_RESERVE
                )
                if passed or almost:
                    self._ot_begin_shift5(
                        ego_arc, speed, cte, final_off,
                        OvertakePhase.SHIFT_RIGHT,
                    )

        elif self._ot_phase == OvertakePhase.SHIFT_RIGHT:
            traveled = ego_arc - self._ot_shift_start_arc
            if (traveled >= self._ot_shift_dist
                    and abs(cte - final_off) <= 0.5):
                self._ot_phase = OvertakePhase.FINISH
            elif traveled >= self._ot_shift_dist + 25.0:
                self._ot_phase = OvertakePhase.FINISH

        ref = self._ot_build_reference5()

        # ---------------- 速度决策 ----------------
        target = cfg.OVERTAKE_CRUISE_SPEED
        hard_stop = False
        if self._ot_phase == OvertakePhase.STOPPED:
            target = 0.0
        elif self._ot_phase == OvertakePhase.OVERTAKE:
            target = min(cfg.OVERTAKE_MAX_SPEED, speed_cap)
            if front_v is not None:
                target = min(
                    target,
                    max(cfg.OVERTAKE_CRUISE_SPEED + 0.3,
                        front_v + 4.0),
                )
        if self._ot_phase == OvertakePhase.SHIFT_LEFT:
            target = min(target, cfg.OVERTAKE_SHIFT_SPEED)
        elif self._ot_phase == OvertakePhase.SHIFT_RIGHT:
            target = min(
                target, cfg.OVERTAKE_SHIFT_SPEED, speed_cap,
            )
        if (self._ot_phase == OvertakePhase.FOLLOW
                and front is not None):
            if (front_gap is not None and 0.0 < front_gap
                    < cfg.OVERTAKE_TRIGGER_GAP + 10.0):
                target = min(target, cfg.OVERTAKE_SHIFT_ENTRY_SPEED)
        if cfg.OVERTAKE_STOP_AT_END:
            approach = d_end if d_end is not None else remaining
            if math.isfinite(approach):
                stop_speed = math.sqrt(
                    2.0 * cfg.OVERTAKE_END_DECEL
                    * max(approach - cfg.OVERTAKE_END_STOP_DIST, 0.0)
                )
                target = min(target, stop_speed)

        if self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                              OvertakePhase.SHIFT_RIGHT):
            lane_off = self._ot_shift_to
        else:
            lane_off = self._ot_offset_at5(ego_arc)
        path_front = self._ot_front_in_lane5(
            msg, ref_pts, ref_cum, ego_arc, lane_off,
        )
        if path_front is not None:
            bumper, vf = path_front
            if bumper <= cfg.OVERTAKE_HARD_GAP:
                target = 0.0
                hard_stop = True
            else:
                desired = vf + 0.5 * max(
                    bumper - cfg.OVERTAKE_APPROACH_GAP, 0.0,
                )
                v_safe = math.sqrt(
                    vf * vf + 2.0 * cfg.OVERTAKE_END_DECEL
                    * max(bumper - cfg.OVERTAKE_HARD_GAP, 0.0)
                )
                target = min(target, max(0.0, desired), v_safe)

        obb_gap_now = self._ot_obstacle_gap5(msg, pos, yaw)
        if obb_gap_now < cfg.OVERTAKE_COLLISION_GAP:
            target = 0.0
            hard_stop = True
        elif obb_gap_now < cfg.OVERTAKE_CAUTION_GAP:
            target = min(target, cfg.OVERTAKE_NEAR_SPEED)

        if front is not None and front_gap is not None:
            front_cte, _ = cross_track_error(
                ref_pts,
                Vector3(front.pos_x, front.pos_y, 0.0),
            )
            fw = float(getattr(front, "width", None) or 1.8)
            lateral_clear = (
                abs(cte - front_cte)
                > (ego_w + fw) / 2.0 + 0.3
            )
            if (0.0 < front_gap <= cfg.OVERTAKE_HARD_GAP
                    and not lateral_clear):
                target = 0.0
                hard_stop = True

        if self._ot_smooth_target is None:
            self._ot_smooth_target = target
        self._ot_smooth_target += cfg.OVERTAKE_TARGET_ALPHA * (
            target - self._ot_smooth_target
        )
        target = self._ot_smooth_target
        if hard_stop:
            target = 0.0

        throttle, brake = tracking_speed_control5(
            speed, target, cfg,
        )
        if hard_stop:
            vc.throttle, vc.brake = 0.0, 1.0
        elif self._ot_phase == OvertakePhase.STOPPED:
            vc.throttle, vc.brake = 0.0, cfg.OVERTAKE_BRAKE_CAP
        else:
            vc.throttle, vc.brake = self._ot_pedals5(
                throttle, brake,
            )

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

        if self._ot_phase == OvertakePhase.STOPPED:
            self._ot_smooth_steer += 0.3 * (0.0 - self._ot_smooth_steer)
            vc.steering = self._ot_smooth_steer
        else:
            lookahead = min(
                cfg.OVERTAKE_LOOKAHEAD_MAX,
                cfg.OVERTAKE_LOOKAHEAD_BASE
                + cfg.OVERTAKE_LOOKAHEAD_K * speed,
            )
            steer = steering_control5(
                pos, yaw, speed, ref, cfg,
                self._steer_gain, lookahead=lookahead,
            )
            cte_ref, _ = cross_track_error(ref, pos)
            corr = max(
                -cfg.OVERTAKE_CTE_MAX,
                min(cfg.OVERTAKE_CTE_MAX,
                    cfg.OVERTAKE_CTE_GAIN * cte_ref),
            )
            steer = max(-1.0, min(1.0, steer + corr))
            tx0, ty0 = self._path_tangent5(ref_pts, ego_idx)
            v_lat = (
                msg.pose_gnss.vel_x * (-ty0)
                + msg.pose_gnss.vel_y * tx0
            )
            steer += max(
                -cfg.OVERTAKE_LAT_DAMP_MAX,
                min(cfg.OVERTAKE_LAT_DAMP_MAX,
                    cfg.OVERTAKE_LAT_DAMP * v_lat),
            )
            if self._ot_phase in (OvertakePhase.SHIFT_LEFT,
                                  OvertakePhase.SHIFT_RIGHT):
                shift = max(self._ot_shift_dist, 1.0)
                frac = max(0.0, min(
                    1.0,
                    (ego_arc - self._ot_shift_start_arc) / shift,
                ))
                delta = self._ot_shift_to - self._ot_shift_from
                if (frac >= cfg.OVERTAKE_ADAPT_MIN_FRAC
                        and abs(delta) > 0.3):
                    expected = smootherstep01(frac)
                    progress = (cte - self._ot_shift_from) / delta
                    if progress < cfg.OVERTAKE_ADAPT_PROGRESS * expected:
                        kick = min(
                            cfg.OVERTAKE_ADAPT_KICK_MAX,
                            cfg.OVERTAKE_ADAPT_KICK
                            * (expected - progress),
                        )
                        steer += -kick if delta > 0.0 else kick
            steer = self._overtake_corner_protection5(
                msg, ref_pts, steer,
            )
            self._ot_smooth_steer += cfg.OVERTAKE_STEER_ALPHA * (
                steer - self._ot_smooth_steer
            )
            vc.steering = self._ot_smooth_steer

        vc.left_blinker_on = self._ot_phase in (
            OvertakePhase.SHIFT_LEFT, OvertakePhase.OVERTAKE,
        )
        vc.right_blinker_on = (
            self._ot_phase == OvertakePhase.SHIFT_RIGHT
        )
        self._overtake_phase = self._ot_phase.name
        self._last_target_speed = target
        self._max_speed = max(self._max_speed, speed)
        self._max_abs_accel = max(
            self._max_abs_accel, abs(self._a_raw), abs(self._accel_f),
        )
        over = max(0.0, speed * 3.6 - self._scoring_limit_kmh)
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        if ep is not None:
            self._last_end_distance = d_end
            self._min_end_distance = min(
                self._min_end_distance, d_end,
            )
        self._record_line_margin(msg, pos)
        return vc

    # ---------- 限速行驶专项控制 ----------
    # [场景] 限速行驶 | 任务：解析 SpeedLimit|xx 标志中的限速值
    def _parse_speed_limit_kmh(self, ob) -> float | None:
        """解析限速牌 ObstacleInfo.extra_info，格式如 ``SpeedLimit|30``（km/h）。"""
        text = getattr(ob, "extra_info", None) or ""
        if ob.type == ObstacleType.SPEED_LIMIT_SIGN:
            pass
        elif (ob.type == ObstacleType.TRAFFIC_SIGN
              and "speed" in text.lower()):
            pass
        else:
            return None

        part = text.split("|", 1)[1] if "|" in text else text
        match = re.search(r"\d+(?:\.\d+)?", part)
        if match is None:
            match = re.search(r"\d+(?:\.\d+)?", text)
        if match is None:
            return None
        value = float(match.group(0))
        return value if 0.0 < value <= 200.0 else None

    # [场景] 限速行驶 | 任务：在自车前方搜索并锁定当前生效的限速牌
    def _detect_speed_limit(self, msg: SimCarMsg, pos: Vector3, yaw: float):
        """识别自车附近/前方的限速牌，更新当前限速与预瞄限速。

        - ``_scoring_limit_kmh``：已经进入的限速区，用于超速自检；
        - ``_control_limit_kmh``：控制用限速，取「当前区限速」和「前方限速牌」
          中较低者，保证进入更低限速区前提前减速，但不会因为前方出现更高
          限速牌而提前加速。
        """
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        best_ahead = None    # (forward, limit, id)
        best_passed = None   # (forward, limit, id)

        for ob in msg.obstacles:
            limit = self._parse_speed_limit_kmh(ob)
            if limit is None:
                continue
            dx = ob.pos_x - pos.x
            dy = ob.pos_y - pos.y
            forward = dx * cos_y + dy * sin_y
            lateral = abs(-dx * sin_y + dy * cos_y)
            distance = math.hypot(dx, dy)
            if lateral > self.cfg.SPEED_LIMIT_SIGN_LATERAL_M:
                continue
            if distance > self.cfg.SPEED_LIMIT_SIGN_AHEAD_M:
                continue
            if forward < -self.cfg.SPEED_LIMIT_SIGN_BACK_M:
                continue
            if forward >= -1.0:
                if best_ahead is None or forward < best_ahead[0]:
                    best_ahead = (forward, limit, ob.id)
            else:
                if best_passed is None or forward > best_passed[0]:
                    best_passed = (forward, limit, ob.id)

        scoring = self._scoring_limit_kmh
        if best_passed is not None:
            scoring = best_passed[1]
            self._last_sign_id = best_passed[2]

        if best_ahead is not None:
            self._last_sign_id = best_ahead[2]
            if best_ahead[0] <= 1.0:
                # 已到达/越过牌面，正式进入该限速区
                scoring = best_ahead[1]
                control = scoring
            else:
                # 前方限速牌只用于提前减速，不能覆盖当前区已生效的限速
                control = min(scoring, best_ahead[1])
        else:
            control = scoring

        self._scoring_limit_kmh = scoring
        self._control_limit_kmh = control
        self._last_limit_kmh = control

    # [场景] 限速行驶 | 任务：取限速的 88%（至少低 3km/h）作为目标速度
    def _speed_limit_target_speed(self, msg: SimCarMsg) -> float:
        """限速行驶目标速度 = min(限速目标, 弯道限速, 默认巡航上限)。"""
        traj = msg.trajectory
        pos = ego_pos(msg)
        if not traj or len(traj) < 3:
            self._last_cross_track = 0.0
            v_curve = self.cfg.TARGET_SPEED
        else:
            i, _, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            horizon = max(
                self.cfg.SPEED_LIMIT_CURVE_LOOKAHEAD,
                max(msg.main_vehicle.speed, 1.0) * 2.0,
            )
            curv = max_curvature_ahead(traj, i, horizon)
            if curv > 1e-4:
                v_curve = math.sqrt(self.cfg.SPEED_LIMIT_LAT_ACCEL / curv)
            else:
                v_curve = self.cfg.TARGET_SPEED

        limit = self._control_limit_kmh
        margin = max(
            self.cfg.SPEED_LIMIT_MIN_MARGIN_KMH,
            limit * self.cfg.SPEED_LIMIT_MARGIN_RATIO,
        )
        v_limit = max(0.0, (limit - margin) / 3.6)
        return min(self.cfg.TARGET_SPEED, v_limit, v_curve)

    # [场景] 限速行驶 | 任务：限速牌识别+弯道限速+硬超速保护
    def _control_speed_limit(self, msg: SimCarMsg) -> VehicleControl:
        # 重开场景时 used_time 会回退，限速状态回到默认值再重新识别
        if (self._last_time is not None
                and msg.scene_status.used_time < self._last_time - 1e-6):
            self._scoring_limit_kmh = self.cfg.SPEED_LIMIT_DEFAULT_KMH
            self._control_limit_kmh = self.cfg.SPEED_LIMIT_DEFAULT_KMH
            self._last_sign_id = None
            self._sl_throttle = 0.0

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._detect_speed_limit(msg, pos, yaw)
        raw_target = self._speed_limit_target_speed(msg)
        # 记录需要避让的中线（双黄线），供贴线修正使用。
        if self._park_line_border is None:
            self._park_line_border, self._park_line_side = \
                self._select_park_border(pos, yaw)

        hard_limit_mps = max(
            0.0,
            (self._control_limit_kmh
             - self.cfg.SPEED_LIMIT_HARD_MARGIN_KMH) / 3.6,
        )
        vc = self._control_speed_regulated(
            msg, raw_target, u_turn=False,
            hard_speed_limit_mps=hard_limit_mps,
        )

        # 起步防冲高：这个仿真在静止/极低速时给小油门也会出现单帧
        # 速度跳变（日志里 max|a|≈19）。按车速逐帧放开油门，起步后
        # 再恢复正常变化率，保证 |a|≤5 的加分项。
        spd = abs(msg.main_vehicle.speed)
        prev_thr = getattr(self, "_sl_throttle", 0.0)
        if spd < 0.5:
            step = 0.002
        elif spd < 2.0:
            step = 0.005
        else:
            step = 0.02
        vc.throttle = min(vc.throttle, prev_thr + step)
        self._sl_throttle = vc.throttle

        # 双黄线防护：车身贴近中线时向安全侧小幅修正，避免轨迹把车
        # 带到线上；修正幅度和制动都限幅，防止高速时猛打方向/急刹。
        line_clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        if math.isfinite(line_clear) and line_clear < 0.35:
            steer0 = vc.steering
            brake0 = vc.brake
            self._park_line_guard(msg, vc)
            delta = clamp(vc.steering - steer0, -0.20, 0.20)
            vc.steering = clamp(steer0 + delta, -1.0, 1.0)
            vc.brake = clamp(max(vc.brake, brake0), 0.0, 0.35)
            if line_clear < 0.10:
                vc.throttle = min(vc.throttle, 0.40)
                vc.brake = max(vc.brake, 0.05)

        over = max(
            0.0, msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        return vc

    # ---------- U 型弯 / 限速行驶共用的纵向 + 横向控制 ----------
    # 通用轨迹跟踪核心：车辆直行/转弯/路口/匝道等共用
    # [通用] 受控巡航内核 | 任务：曲率限速+自适应踏板+加速度保护+禁压线，供多场景复用
    def _control_speed_regulated(
        self,
        msg: SimCarMsg,
        raw_target: float,
        u_turn: bool,
        hard_speed_limit_mps: float | None = None,
        line_warn: float | None = None,
        line_critical: float | None = None,
        line_bias_gain: float = 0.0,
        lateral_offset: float = 0.0,
        decel_limit: float | None = None,
        accel_limit: float | None = None,
        trajectory_override: list[Vector3] | None = None,
        lookahead_override: float | None = None,
    ) -> VehicleControl:
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)

        pos = ego_pos(msg)
        v = msg.main_vehicle.speed
        yaw = ego_yaw_rad(msg)
        line_bias = 0.0
        warn_dist = (line_warn if line_warn is not None
                     else self.cfg.LINE_WARN_DIST)
        critical_dist = (line_critical if line_critical is not None
                         else self.cfg.LINE_CRITICAL_DIST)

        # ---- 禁压线安全层：车身边缘距禁压线过近时先降速 ----
        if self._line_index is not None:
            clearance, qx, qy = self._line_index.nearest_with_point(
                pos, self.cfg.LINE_INDEX_MAX_DIST
            )
            half_w = msg.main_vehicle.width * 0.5
            body_margin = clearance - half_w
            self._last_line_clearance = clearance
            self._last_body_margin = body_margin
            self._min_line_clearance = min(self._min_line_clearance, clearance)
            self._min_body_margin = min(self._min_body_margin, body_margin)
            if body_margin < critical_dist:
                raw_target = min(raw_target, 3.0)
            elif body_margin < warn_dist:
                raw_target = min(raw_target, max(3.0, raw_target * 0.6))

            # 靠近线时给一个很小的“远离最近线”转向偏置，补纯追踪的滞后
            if (line_bias_gain > 0.0 and body_margin < warn_dist
                    and math.isfinite(clearance) and clearance > 1e-6):
                away_x = pos.x - qx
                away_y = pos.y - qy
                norm = math.hypot(away_x, away_y)
                # 最近点明显在车后时不参与转向偏置，避免刚过线时反向修正
                forward_to_line = (
                    (qx - pos.x) * math.cos(yaw)
                    + (qy - pos.y) * math.sin(yaw)
                )
                if norm > 1e-6 and forward_to_line > -1.0:
                    away_left = (away_x * (-math.sin(yaw))
                                 + away_y * math.cos(yaw))
                    severity = clamp(
                        (warn_dist - body_margin) / max(warn_dist, 1e-3),
                        0.0, 1.0,
                    )
                    line_bias = clamp(
                        -line_bias_gain * severity
                        * clamp(away_left / norm, -1.0, 1.0),
                        -0.15, 0.15,
                    )
        else:
            self._last_line_clearance = float("inf")
            self._last_body_margin = float("inf")

        # 目标速度 rate-limit：加速不超过 2.2m/s²，减速不超过 1.8m/s²
        up_rate = (accel_limit if accel_limit is not None
                   else self.cfg.ACCEL_TARGET)
        if self._target_speed_f is None:
            self._target_speed_f = min(v, raw_target)
        else:
            up = up_rate * self._dt
            down_rate = (decel_limit if decel_limit is not None
                         else self.cfg.DECEL_TARGET)
            down = down_rate * self._dt
            self._target_speed_f = clamp(
                raw_target,
                self._target_speed_f - down,
                self._target_speed_f + up,
            )
        target = self._target_speed_f
        self._last_target_speed = target

        # 自适应油门/刹车上限：安全则缓慢放大，超限则收缩
        if self._accel_f > self.cfg.ACCEL_GUARD:
            self._throttle_cap = max(
                0.05, self._throttle_cap * self.cfg.CAP_STEP_DOWN
            )
        elif v < target - 0.2 and self._accel_f < up_rate:
            self._throttle_cap = min(
                self.cfg.U_TURN_MAX_THROTTLE,
                self._throttle_cap + self.cfg.CAP_STEP_UP,
            )

        if self._accel_f < -self.cfg.DECEL_GUARD:
            self._brake_cap = max(
                0.05, self._brake_cap * self.cfg.CAP_STEP_DOWN
            )
        elif v > target + 0.2 and self._accel_f > -self.cfg.DECEL_TARGET:
            self._brake_cap = min(
                self.cfg.U_TURN_MAX_BRAKE,
                self._brake_cap + self.cfg.CAP_STEP_UP,
            )

        throttle, brake = speed_control(v, target, self.cfg)
        # 用自适应上限限幅：避免起步/进弯时油门或刹车过猛
        throttle = min(throttle, self._throttle_cap)
        brake = min(brake, self._brake_cap)

        # 硬保护：滤波加速度超过 3.5 立即收油门/松刹车，距评分线 5 留 1.5 余量
        if self._accel_f > self.cfg.ACCEL_GUARD:
            throttle = 0.0
        elif self._accel_f < -self.cfg.DECEL_GUARD:
            brake = 0.0

        # 限速行驶：超过硬限速时强制收油，必要时轻刹
        if hard_speed_limit_mps is not None and v >= hard_speed_limit_mps:
            throttle = 0.0
            if v > hard_speed_limit_mps + 0.15:
                brake = max(brake, min(self._brake_cap, 0.12))

        # 前瞻：U 型弯短前瞻；限速行驶用常规速度前瞻
        if lookahead_override is not None:
            # 变道等需要尽早开始横向移动的场景：显式指定短前瞻，
            # 车头一开始就跟着推荐轨迹往目标车道偏，而不是等车头
            # 进入新车道后才开始打方向。
            lookahead = max(0.5, lookahead_override)
        elif u_turn:
            lookahead = clamp(
                self.cfg.U_TURN_LOOKAHEAD_K * max(target, 1.0),
                self.cfg.U_TURN_MIN_LOOKAHEAD,
                self.cfg.U_TURN_MAX_LOOKAHEAD,
            )
        else:
            lookahead = clamp(
                self.cfg.LOOKAHEAD_K * max(target, 1.0),
                self.cfg.MIN_LOOKAHEAD,
                self.cfg.SPEED_LIMIT_MAX_LOOKAHEAD,
            )

        # 横向误差大时进一步收短前瞻，增强回中
        cross_abs = abs(self._last_cross_track)
        if cross_abs > 0.30:
            lookahead = max(
                2.5, lookahead - min(2.0, (cross_abs - 0.30) * 4.0)
            )

        steer_raw = steering_control(
            ego_pos(msg), ego_yaw_rad(msg), v,
            trajectory_override or msg.trajectory, self.cfg,
            lookahead=lookahead, lateral_offset=lateral_offset,
        )
        # 靠近禁压线时叠加一个很小的远离线转向偏置
        if line_bias != 0.0:
            steer_raw = clamp(steer_raw + line_bias, -1.0, 1.0)
        # 一阶平滑 + 每帧限幅，避免方向盘抖动压线
        self._steer_f += self.cfg.STEER_FILTER * (steer_raw - self._steer_f)
        self._steer_cmd = clamp(
            self._steer_f,
            self._steer_cmd - self.cfg.STEER_RATE_LIMIT,
            self._steer_cmd + self.cfg.STEER_RATE_LIMIT,
        )

        vc.throttle = clamp(throttle, 0.0, 1.0)
        vc.brake = clamp(brake, 0.0, 1.0)
        vc.steering = clamp(self._steer_cmd, -1.0, 1.0)

        # 评分自检：最高速、|a|、横向误差（压线风险代理指标）
        self._max_speed = max(self._max_speed, v)
        self._max_abs_accel = max(
            self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
        )
        self._max_abs_cross = max(self._max_abs_cross, abs(self._last_cross_track))
        return vc

    # [总控] 场景报告 | 任务：场景结束时汇总用时、压线、超速、加速度与各场景自检
    def report(self):
        """场景结束后打印评分自检结果。"""
        if self._saw_stop:
            print(
                "[车辆停止评分自检] "
                f"used_time={self._last_used_time:.1f}s（要求≤100）| "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"stop_d={self._last_end_distance:.2f}m | "
                f"hold={self._stop_hold} | "
                f"max_speed={self._max_speed * 3.6:.1f}km/h"
            )
            logging.getLogger(__name__).info(
                "[STOP-SUMMARY] used=%.1f max|a|=%.2f stop_d=%.2f "
                "hold=%s max_speed=%.2f",
                self._last_used_time, self._max_abs_accel,
                self._last_end_distance, self._stop_hold,
                self._max_speed)
        if self._saw_green_hold:
            print(
                "[绿灯禁行评分自检] "
                f"used_time={self._last_used_time:.1f}s（要求≤200）| "
                f"state={self.state.name} | "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"downstream_blocked={self._downstream_blocked} | "
                f"committed={self._green_committed} | "
                f"crossed={self._green_crossed} | "
                f"stop_line_front={self._stop_line_front_dist:.2f}m"
            )
            if self._last_used_time > 200.0:
                print(
                    "[绿灯禁行评分自检] 警告：场景用时超过 200s，"
                    "按规则任务失败计 0 分"
                )
            if self._max_abs_accel > 5.0:
                print(
                    "[绿灯禁行评分自检] 警告：加速度绝对值超过 5m/s²，"
                    "会失去 10 分加分"
                )

        if self._saw_u_turn:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            print(
                "[U型弯评分自检] "
                f"max_speed={self._max_speed:.2f}m/s "
                f"({self._max_speed * 3.6:.1f}km/h，限速60) | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"max|cross|={self._max_abs_cross:.2f}m | "
                f"min_body_margin={margin_text} | "
                f"thr_cap={self._throttle_cap:.2f} "
                f"brake_cap={self._brake_cap:.2f}"
            )
            if self._min_body_margin < 0.0:
                print("[U型弯评分自检] 警告：检测到车身越过禁压线，需要降低车速或收紧跟踪")

        if self._saw_speed_limit:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            print(
                "[限速行驶评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"limit={self._scoring_limit_kmh:.0f}km/h | "
                f"max_over_limit={self._max_over_limit_kmh:.2f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"min_body_margin={margin_text} | "
                f"thr_cap={self._throttle_cap:.2f} "
                f"brake_cap={self._brake_cap:.2f}"
            )
            if self._max_over_limit_kmh > 0.05:
                print(
                    "[限速行驶评分自检] 警告：检测到超速 "
                    f"{self._max_over_limit_kmh:.2f}km/h，检查目标速度/硬限速"
                )
            if self._min_body_margin < 0.0:
                print("[限速行驶评分自检] 警告：检测到车身越过禁压线，需要降低车速或收紧跟踪")

        if self._saw_crossroads:
            print("[十字路口通行评分自检] 控制已切换为 li.py 路口管线"
                  "（状态见 [LI路口]/[信号灯] 日志）")
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._cross_head_gap):
                head_text = "inf（未红灯停车）"
            else:
                head_text = f"{self._cross_head_gap:.2f}m"
            if math.isinf(self._cross_min_other_distance):
                other_text = "inf（未检测到其他车辆）"
            else:
                other_text = f"{self._cross_min_other_distance:.2f}m"
            if math.isinf(self._min_end_distance):
                end_text = "inf（未提供终点）"
            else:
                end_text = f"{self._min_end_distance:.2f}m"
            print(
                "[十字路口通行评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"min_body_margin={margin_text} | "
                f"red_stops={self._cross_red_stops} | "
                f"red_stop_head_gap={head_text} | "
                f"min_other_distance={other_text} | "
                f"min_end_distance={end_text} | "
                f"yielded={'是' if self._cross_yielded else '否'} | "
                f"line_cross_state="
                f"{self._line_cross_state.name
                   if self._line_cross_state is not None else '-'} | "
                f"line_cross_speed={self._line_cross_speed:.2f}m/s | "
                f"red_violation={'是' if self._cross_red_violation else '否'}"
            )
            if self._min_body_margin < 0.0:
                print("[十字路口通行评分自检] 警告：检测到车身越过禁压线，需要降低车速或收紧跟踪")
            if self._cross_red_violation:
                print(
                    "[十字路口通行评分自检] 警告：车头越线瞬间为红灯 "
                    f"v={self._cross_red_violation_speed:.2f}m/s，"
                    f"预计扣 "
                    f"{5.0 * self._cross_red_violation_speed:.1f} 分"
                )
            if (not math.isinf(self._cross_head_gap)
                    and not (0.0 <= self._cross_head_gap <= 3.0)):
                print(
                    "[十字路口通行评分自检] 警告：红灯停车位置不在"
                    "停止线前 0-3m，会被扣 20 分"
                )
            if (not math.isinf(self._cross_min_other_distance)
                    and self._cross_min_other_distance < 2.0):
                print(
                    "[十字路口通行评分自检] 警告：与其他车辆距离过近，"
                    "存在碰撞风险"
                )
            if self._min_end_distance > 3.0:
                print(
                    "[十字路口通行评分自检] 警告：离终点仍较远，"
                    "可能没有完成十字路口通行"
                )

        if self._saw_unprotected_left:
            print("[无保护左转评分自检] 控制已切换为 li.py 路口管线"
                  "（状态见 [LI路口]/[信号灯] 日志）")
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._cross_head_gap):
                head_text = "inf（未红灯停车）"
            else:
                head_text = f"{self._cross_head_gap:.2f}m"
            if math.isinf(self._cross_min_other_distance):
                other_text = "inf（未检测到其他车辆/行人）"
            else:
                other_text = f"{self._cross_min_other_distance:.2f}m"
            if math.isinf(self._min_end_distance):
                end_text = "inf（未提供终点）"
            else:
                end_text = f"{self._min_end_distance:.2f}m"
            print(
                "[无保护左转评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"min_body_margin={margin_text} | "
                f"red_stops={self._cross_red_stops} | "
                f"red_zone_10m={'是' if self._left_red_detected else '否'} | "
                f"red_stop_head_gap={head_text} | "
                f"min_other_distance={other_text} | "
                f"min_end_distance={end_text} | "
                f"yielded={'是' if self._cross_yielded else '否'} | "
                f"committed={'是' if self._left_committed else '否'} | "
                f"line_cross_state="
                f"{self._line_cross_state.name
                   if self._line_cross_state is not None else '-'} | "
                f"line_cross_speed={self._line_cross_speed:.2f}m/s | "
                f"red_violation={'是' if self._cross_red_violation else '否'}"
            )
            if self._min_body_margin < 0.0:
                print(
                    "[无保护左转评分自检] 警告：检测到车身越过禁压线，"
                    "需要降低车速或收紧跟踪"
                )
            if self._cross_red_violation:
                print(
                    "[无保护左转评分自检] 警告：车头越线瞬间为红灯 "
                    f"v={self._cross_red_violation_speed:.2f}m/s，"
                    f"预计扣 {5.0 * self._cross_red_violation_speed:.1f} 分"
                )
            if self._left_red_detected and self._cross_red_stops == 0:
                print(
                    "[无保护左转评分自检] 警告：进入红灯 10m 检测区后"
                    "未在停止线前停车，会被扣 20 分"
                )
            elif (self._left_red_detected
                    and not (0.0 <= self._cross_head_gap <= 3.0)):
                print(
                    "[无保护左转评分自检] 警告：红灯停车位置不在"
                    "停止线前 0-3m，会被扣 20 分"
                )
            if (not math.isinf(self._cross_min_other_distance)
                    and self._cross_min_other_distance < 2.0):
                print(
                    "[无保护左转评分自检] 警告：与其他车辆/行人距离过近，"
                    "存在碰撞风险"
                )
            if self._min_end_distance > 3.0:
                print(
                    "[无保护左转评分自检] 警告：离终点仍较远，"
                    "可能没有完成左转"
                )

        if self._saw_ped_right:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._cross_head_gap):
                head_text = "inf（未红灯停车）"
            else:
                head_text = f"{self._cross_head_gap:.2f}m"
            if math.isinf(self._right_ped_min_distance):
                ped_text = "inf（未检测到轨迹内行人）"
            else:
                ped_text = f"{self._right_ped_min_distance:.2f}m"
            if math.isinf(self._min_end_distance):
                end_text = "inf（未提供终点）"
            else:
                end_text = f"{self._min_end_distance:.2f}m"
            print(
                "[有行人右转评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"min_body_margin={margin_text} | "
                f"red_stops={self._cross_red_stops} | "
                f"red_zone_10m={'是' if self._right_red_detected else '否'} | "
                f"red_stop_head_gap={head_text} | "
                f"min_ped_distance={ped_text} | "
                f"ped_yielded={'是' if self._right_ped_yielded else '否'} | "
                f"ped_waiting={'是' if self._right_ped_waiting else '否'} | "
                f"committed={'是' if self._right_committed else '否'} | "
                f"end_stopped={'是' if self._right_end_stopped else '否'} | "
                f"min_end_distance={end_text} | "
                f"line_cross_state="
                f"{self._line_cross_state.name
                   if self._line_cross_state is not None else '-'} | "
                f"line_cross_speed={self._line_cross_speed:.2f}m/s | "
                f"red_violation={'是' if self._cross_red_violation else '否'}"
            )
            if self._min_body_margin < 0.0:
                print(
                    "[有行人右转评分自检] 警告：检测到车身越过禁压线，"
                    "每次压线扣 20 分"
                )
            if self._cross_red_violation:
                print(
                    "[有行人右转评分自检] 警告：车头越线瞬间为红灯 "
                    f"v={self._cross_red_violation_speed:.2f}m/s，"
                    f"预计扣 {5.0 * self._cross_red_violation_speed:.1f} 分"
                )
            if self._right_red_detected and self._cross_red_stops == 0:
                print(
                    "[有行人右转评分自检] 警告：进入红灯 10m 检测区后"
                    "未在停止线前停车，会被扣 20 分"
                )
            elif (self._right_red_detected
                    and not (0.0 <= self._cross_head_gap <= 3.0)):
                print(
                    "[有行人右转评分自检] 警告：红灯停车位置不在"
                    "停止线前 0-3m，会被扣 20 分"
                )
            if (not math.isinf(self._right_ped_min_distance)
                    and self._right_ped_min_distance < 2.0):
                print(
                    "[有行人右转评分自检] 警告：与行人距离过近，"
                    "触碰行人将直接判 0 分"
                )
            if self._min_end_distance > 3.0:
                print(
                    "[有行人右转评分自检] 警告：离终点仍较远，"
                    "可能没有完成右转"
                )

        if self._saw_t_junction:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._tj_min_other_distance):
                other_text = "inf（未检测到其他车辆）"
            else:
                other_text = f"{self._tj_min_other_distance:.2f}m"
            if math.isinf(self._min_end_distance):
                end_text = "inf（未提供终点）"
            else:
                end_text = f"{self._min_end_distance:.2f}m"
            print(
                "[丁字路口通行评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"min_body_margin={margin_text} | "
                f"min_other_distance={other_text} | "
                f"min_end_distance={end_text} | "
                f"yielded={'是' if self._tj_yielded else '否'}"
            )
            if self._min_body_margin < 0.0:
                print("[丁字路口通行评分自检] 警告：检测到车身越过禁压线，需要降低车速或收紧跟踪")
            if (not math.isinf(self._tj_min_other_distance)
                    and self._tj_min_other_distance < 2.0):
                print(
                    "[丁字路口通行评分自检] 警告：与其他车辆距离过近，"
                    "存在碰撞风险"
                )
            if self._min_end_distance > 3.0:
                print(
                    "[丁字路口通行评分自检] 警告：离终点仍较远，"
                    "可能没有完成丁字路口通行"
                )

        if self._saw_hill_park:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._hill_stop_distance):
                stop_text = "inf（未停稳）"
                penalty_text = "无法计算"
            else:
                e = self._hill_stop_distance
                stop_text = f"{e:.2f}m"
                penalty_text = f"{20.0 * max(e - 0.2, 0.0):.1f}分"
            print(
                "[上下坡驻车评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"min_body_margin={margin_text} | "
                f"stop_distance={stop_text} | "
                f"position_penalty≈{penalty_text} | "
                f"hold_time={self._hill_hold_time:.1f}s | "
                f"stopped={'是' if self._hill_stopped else '否'}"
            )
            if self._min_body_margin < 0.0:
                print("[上下坡驻车评分自检] 警告：检测到车身越过禁压线，需要降低车速或收紧跟踪")
            if self._hill_stop_distance > 0.2:
                print(
                    "[上下坡驻车评分自检] 警告：驻车位置误差超过 0.2m，"
                    "会按 20*(e-0.2) 扣分"
                )
            if self._hill_hold_time < self.cfg.HILL_PARK_HOLD_TIME:
                print(
                    "[上下坡驻车评分自检] 警告：停稳保持时间不足 5s，"
                    "检查坡道溜车/制动保持"
                )

        if self._saw_vertical_park:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._park_stop_distance):
                stop_text = "inf（未停稳/未到车位）"
            else:
                stop_text = f"{self._park_stop_distance:.2f}m"
            if math.isinf(self._park_stop_heading_err):
                hdg_text = "inf（无轨迹）"
            else:
                hdg_text = f"{math.degrees(self._park_stop_heading_err):.1f}deg"
            if math.isinf(self._park_stop_lateral_err):
                lat_text = "inf（无车位轴线）"
            else:
                lat_text = f"{self._park_stop_lateral_err:.2f}m"
            if math.isinf(self._park_min_obstacle):
                other_text = "inf（未检测到其他车辆）"
            else:
                other_text = f"{self._park_min_obstacle:.2f}m"
            if math.isinf(self._park_min_clearance):
                clear_text = "inf（无碰撞风险）"
            else:
                clear_text = f"{self._park_min_clearance:.2f}m"
            if math.isinf(self._park_min_left_clearance):
                left_line_text = "inf（无双实线数据）"
            else:
                left_line_text = f"{self._park_min_left_clearance:.2f}m"
            print(
                "[垂直车道泊车评分自检] "
                f"used_time={self._last_used_time:.1f}s（要求≤200）| "
                f"phase={self._park_phase.name} "
                f"planned={bool(self._park_path)} | "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"max_over_limit={self._max_over_limit_kmh:.2f}km/h | "
                f"max_reverse_speed="
                f"{self._park_max_reverse_speed * 3.6:.1f}km/h（要求<10）| "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"max_pos_a={self._park_max_pos_accel:.2f}m/s^2 | "
                f"min_body_margin={margin_text} | "
                f"min_left_line_clearance={left_line_text} | "
                f"stop_distance={stop_text} | "
                f"stop_lateral_error={lat_text} | "
                f"stop_heading_error={hdg_text} | "
                f"hold_time={self._park_hold_time:.1f}s | "
                f"stopped={'是' if self._park_stopped else '否'} | "
                f"min_other_distance={other_text} | "
                f"min_body_clearance={clear_text}"
            )
            if self._last_used_time > 200.0:
                print(
                    "[垂直车道泊车评分自检] 警告：场景用时超过 200s，"
                    "按规则任务失败计 0 分"
                )
            if self._max_over_limit_kmh > 0.05:
                print(
                    "[垂直车道泊车评分自检] 警告：检测到超速 "
                    f"{self._max_over_limit_kmh:.2f}km/h，默认限速 60km/h"
                )
            if self._max_abs_accel > 5.0:
                print(
                    "[垂直车道泊车评分自检] 警告：加速度绝对值超过 5m/s²，"
                    "会失去 10 分加分"
                )
            elif self._max_abs_accel < 0.20:
                print(
                    "[垂直车道泊车评分自检] 警告：车辆几乎没有加速度，"
                    "请检查油门/速度控制是否一直在蠕行"
                )
            if self._min_body_margin < 0.0:
                print(
                    "[垂直车道泊车评分自检] 警告：检测到车身越过禁压线，"
                    "每次压线扣 20 分"
                )
            if (not math.isinf(self._park_min_left_clearance)
                    and self._park_min_left_clearance
                    <= self.cfg.VERTICAL_PARK_LEFT_LINE_WARN):
                print(
                    "[垂直车道泊车评分自检] 警告：车角距双实线过近 "
                    f"{self._park_min_left_clearance:.2f}m，有压线风险"
                )
            if (self._park_max_reverse_speed * 3.6
                    >= self.cfg.VERTICAL_PARK_REVERSE_MAX_KMH):
                print(
                    "[垂直车道泊车评分自检] 警告：倒车速度 "
                    f"{self._park_max_reverse_speed * 3.6:.1f}km/h "
                    "不满足 <10km/h 要求"
                )
            if (not math.isinf(self._park_stop_distance)
                    and self._park_stop_distance > 0.6):
                print(
                    "[垂直车道泊车评分自检] 警告：停车点误差较大，"
                    "可能未停在指定车位检查点"
                )
            if (not math.isinf(self._park_stop_lateral_err)
                    and self._park_stop_lateral_err > self._park_lateral_tol):
                print(
                    "[垂直车道泊车评分自检] 警告：停车横向偏差超过"
                    f" {self._park_lateral_tol:.2f}m，可能压车位边线"
                )
            if (not math.isinf(self._park_stop_heading_err)
                    and self._park_stop_heading_err
                    > math.radians(self.cfg.VERTICAL_PARK_HEADING_TOL)):
                print(
                    "[垂直车道泊车评分自检] 警告：停车航向偏差超过"
                    f" {self.cfg.VERTICAL_PARK_HEADING_TOL:.0f}°，"
                    "垂直车位姿态可能不合格"
                )
            if self._park_hold_time < self.cfg.VERTICAL_PARK_HOLD_TIME:
                print(
                    "[垂直车道泊车评分自检] 警告：停稳保持时间不足 5s"
                )
            if (not math.isinf(self._park_min_clearance)
                    and self._park_min_clearance
                    <= self.cfg.VERTICAL_PARK_COLLISION_WARN):
                print(
                    "[垂直车道泊车评分自检] 警告：车身距障碍物过近，"
                    "碰撞会按 5×v 扣分"
                )

        if self._saw_slope_park:
            label = "斜坡泊车"
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._park_stop_distance):
                stop_text = "inf（未停稳/未到车位）"
            else:
                stop_text = f"{self._park_stop_distance:.2f}m"
            if math.isinf(self._park_stop_heading_err):
                hdg_text = "inf（无路径）"
            else:
                hdg_text = f"{math.degrees(self._park_stop_heading_err):.1f}deg"
            if math.isinf(self._park_stop_lateral_err):
                lat_text = "inf（未到车位）"
            else:
                lat_text = f"{self._park_stop_lateral_err:.2f}m"
            if math.isinf(self._park_min_obstacle):
                other_text = "inf（未检测到其他车辆）"
            else:
                other_text = f"{self._park_min_obstacle:.2f}m"
            if math.isinf(self._park_min_clearance):
                clear_text = "inf（无碰撞风险）"
            else:
                clear_text = f"{self._park_min_clearance:.2f}m"
            if math.isinf(self._park_min_left_clearance):
                left_line_text = "inf（无双实线数据）"
            else:
                left_line_text = f"{self._park_min_left_clearance:.2f}m"
            print(
                f"[{label}评分自检] "
                f"used_time={self._last_used_time:.1f}s（要求≤200）| "
                f"phase={self._park_phase.name} "
                f"planned={bool(self._park_path)} | "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"max_over_limit={self._max_over_limit_kmh:.2f}km/h | "
                f"max_reverse_speed="
                f"{self._park_max_reverse_speed * 3.6:.1f}km/h（要求<10）| "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"max_pos_a={self._park_max_pos_accel:.2f}m/s^2 | "
                f"min_body_margin={margin_text} | "
                f"min_left_line_clearance={left_line_text} | "
                f"stop_distance={stop_text} | "
                f"stop_lateral_error={lat_text} | "
                f"stop_heading_error={hdg_text} | "
                f"hold_time={self._park_hold_time:.1f}s | "
                f"stopped={'是' if self._park_stopped else '否'} | "
                f"min_other_distance={other_text} | "
                f"min_body_clearance={clear_text}"
            )
            if self._last_used_time > 200.0:
                print(
                    f"[{label}评分自检] 警告：场景用时超过 200s，"
                    "按规则任务失败计 0 分"
                )
            if self._max_over_limit_kmh > 0.05:
                print(
                    f"[{label}评分自检] 警告：检测到超速 "
                    f"{self._max_over_limit_kmh:.2f}km/h，默认限速 60km/h"
                )
            if self._max_abs_accel > 5.0:
                print(
                    f"[{label}评分自检] 警告：加速度绝对值超过 5m/s²，"
                    "会失去 10 分加分"
                )
            if self._min_body_margin < 0.0:
                print(
                    f"[{label}评分自检] 警告：检测到车身越过禁压线，"
                    "每次压线扣 20 分"
                )
            if (self._park_max_reverse_speed * 3.6
                    >= self.cfg.PARALLEL_PARK_REVERSE_MAX_KMH):
                print(
                    f"[{label}评分自检] 警告：倒车速度 "
                    f"{self._park_max_reverse_speed * 3.6:.1f}km/h "
                    "不满足 <10km/h 要求"
                )
            if not self._park_stopped:
                print(
                    f"[{label}评分自检] 警告：没有驶入车位并停稳，"
                    "请检查车位识别和倒车路径"
                )
            if self._park_hold_time < self.cfg.SLOPE_PARK_HOLD_TIME:
                print(
                    f"[{label}评分自检] 警告：停稳保持时间不足 5s"
                )
            if (not math.isinf(self._park_min_clearance)
                    and self._park_min_clearance
                    <= self.cfg.PARALLEL_PARK_COLLISION_WARN):
                print(
                    f"[{label}评分自检] 警告：车身距障碍物过近，"
                    "碰撞会按 5×v 扣分"
                )

        if self._saw_parallel_park:
            label = "平行车道泊车"
            hold_req = self.cfg.PARALLEL_PARK_HOLD_TIME
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._park_stop_distance):
                stop_text = "inf（未停稳/未到车位）"
            else:
                stop_text = f"{self._park_stop_distance:.2f}m"
            if math.isinf(self._park_stop_heading_err):
                hdg_text = "inf（无路径）"
            else:
                hdg_text = f"{math.degrees(self._park_stop_heading_err):.1f}deg"
            if math.isinf(self._park_stop_lateral_err):
                lat_text = "inf（未到车位）"
            else:
                lat_text = f"{self._park_stop_lateral_err:+.2f}m"
            if math.isinf(self._park_stop_along_err):
                along_text = "inf（未到车位）"
            else:
                along_text = f"{self._park_stop_along_err:+.2f}m"
            if math.isinf(self._park_min_obstacle):
                other_text = "inf（未检测到其他车辆）"
            else:
                other_text = f"{self._park_min_obstacle:.2f}m"
            if math.isinf(self._park_min_clearance):
                clear_text = "inf（无碰撞风险）"
            else:
                clear_text = f"{self._park_min_clearance:.2f}m"
            if math.isinf(self._park_min_left_clearance):
                left_line_text = "inf（无双实线数据）"
            else:
                left_line_text = f"{self._park_min_left_clearance:.2f}m"
            print(
                f"[{label}评分自检] "
                f"used_time={self._last_used_time:.1f}s（要求≤200）| "
                f"phase={self._park_lane_phase} "
                f"planned={bool(self._park_path)} | "
                f"curv={self._park_vertical_curv or 0.0:.3f}/m | "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"max_over_limit={self._max_over_limit_kmh:.2f}km/h | "
                f"max_reverse_speed="
                f"{self._park_max_reverse_speed * 3.6:.1f}km/h（要求<10）| "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"max_pos_a={self._park_max_pos_accel:.2f}m/s^2 | "
                f"min_body_margin={margin_text} | "
                f"min_left_line_clearance={left_line_text} | "
                f"stop_distance={stop_text} | "
                f"stop_along_error={along_text} | "
                f"stop_lateral_error={lat_text} | "
                f"stop_heading_error={hdg_text} | "
                f"hold_time={self._park_hold_time:.1f}s | "
                f"stopped={'是' if self._park_stopped else '否'} | "
                f"min_other_distance={other_text} | "
                f"min_body_clearance={clear_text}"
            )
            if self._last_used_time > 200.0:
                print(
                    f"[{label}评分自检] 警告：场景用时超过 200s，"
                    "按规则任务失败计 0 分"
                )
            if self._max_over_limit_kmh > 0.05:
                print(
                    f"[{label}评分自检] 警告：检测到超速 "
                    f"{self._max_over_limit_kmh:.2f}km/h，默认限速 60km/h"
                )
            if self._max_abs_accel > 5.0:
                print(
                    f"[{label}评分自检] 警告：加速度绝对值超过 5m/s²，"
                    "会失去 10 分加分"
                )
            if self._min_body_margin < 0.0:
                print(
                    f"[{label}评分自检] 警告：检测到车身越过禁压线，"
                    "每次压线扣 20 分"
                )
            if (self._park_max_reverse_speed * 3.6
                    >= self.cfg.PARALLEL_PARK_REVERSE_MAX_KMH):
                print(
                    f"[{label}评分自检] 警告：倒车速度 "
                    f"{self._park_max_reverse_speed * 3.6:.1f}km/h "
                    "不满足 <10km/h 要求"
                )
            if not self._park_stopped:
                print(
                    f"[{label}评分自检] 警告：没有驶入车位并停稳，"
                    "请检查车位识别和倒车路径"
                )
            if self._park_hold_time < hold_req:
                print(
                    f"[{label}评分自检] 警告：停稳保持时间不足 5s"
                )
            if (not math.isinf(self._park_min_clearance)
                    and self._park_min_clearance
                    <= self.cfg.PARALLEL_PARK_COLLISION_WARN):
                print(
                    f"[{label}评分自检] 警告：车身距障碍物过近，"
                    "碰撞会按 5×v 扣分"
                )

        if self._saw_auxiliary:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._min_end_distance):
                end_text = "inf（未提供终点）"
            else:
                end_text = f"{self._min_end_distance:.2f}m"
            start_lane_text = self._start_lane_id or "未知"
            end_lane_text = self._end_lane_id or "未知"
            print(
                "[辅路驶入、驶出评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"limit={self._scoring_limit_kmh:.0f}km/h | "
                f"max_over_limit={self._max_over_limit_kmh:.2f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"max|cross|={self._max_abs_cross:.2f}m | "
                f"min_body_margin={margin_text} | "
                f"min_end_distance={end_text} | "
                f"start_lane={start_lane_text} end_lane={end_lane_text} | "
                f"thr_cap={self._throttle_cap:.2f} "
                f"brake_cap={self._brake_cap:.2f}"
            )
            if self._min_body_margin < 0.0:
                print("[辅路驶入、驶出评分自检] 警告：检测到车身越过禁压线，需要降低车速或收紧跟踪")
            if self._max_over_limit_kmh > 0.05:
                print(
                    "[辅路驶入、驶出评分自检] 警告：检测到超速 "
                    f"{self._max_over_limit_kmh:.2f}km/h"
                )
            if self._min_end_distance > 3.0:
                print(
                    "[辅路驶入、驶出评分自检] 警告：离终点较远，"
                    "可能停在主路终点（该情况不计完成）或未完整驶出辅路"
                )

        if self._saw_merge:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._min_end_distance):
                end_text = "inf（未提供终点）"
            else:
                end_text = f"{self._min_end_distance:.2f}m"
            if math.isinf(self._merge_min_front_gap):
                gap_text = "inf（未检测到前车）"
            else:
                gap_text = f"{self._merge_min_front_gap:.2f}m"
            start_road_text = self._merge_start_road_id or "未知"
            end_road_text = self._merge_end_road_id or "未知"
            roads_known = (
                self._merge_start_road_id is not None
                and self._merge_end_road_id is not None
            )
            same_road = (
                roads_known
                and self._merge_start_road_id == self._merge_end_road_id
            )
            print(
                "[车辆汇入评分自检] "
                f"used_time={self._last_used_time:.1f}s（要求≤200）| "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"limit={self._scoring_limit_kmh:.0f}km/h | "
                f"max_over_limit={self._merge_max_over_kmh:.2f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"max|cross|={self._max_abs_cross:.2f}m | "
                f"min_body_margin={margin_text} | "
                f"min_front_gap={gap_text} | "
                f"min_end_distance={end_text} | "
                f"start_road={start_road_text} "
                f"end_road={end_road_text} | "
                f"joined={self._merge_joined} | "
                f"thr_cap={self._throttle_cap:.2f} "
                f"brake_cap={self._brake_cap:.2f}"
            )
            if self._last_used_time > 200.0:
                print(
                    "[车辆汇入评分自检] 警告：场景用时超过 200s，"
                    "按规则任务失败计 0 分"
                )
            if self._min_body_margin < 0.0:
                print("[车辆汇入评分自检] 警告：检测到车身越过禁压线，需要降低车速或收紧跟踪")
            if self._merge_max_over_kmh > 0.05:
                print(
                    "[车辆汇入评分自检] 警告：检测到超速 "
                    f"{self._merge_max_over_kmh:.2f}km/h，默认限速 60km/h"
                )
            if self._max_abs_accel > 5.0:
                print(
                    "[车辆汇入评分自检] 警告：加速度绝对值超过 5m/s²，"
                    "会失去 10 分加分"
                )
            if same_road:
                print(
                    "[车辆汇入评分自检] 警告：终点与起点在同一条道路上，"
                    "不满足“终点与起点不在一条道路”的汇入要求"
                )
            if roads_known and not self._merge_joined:
                print(
                    "[车辆汇入评分自检] 警告：全程未驶入终点所在道路，"
                    "可能没有完成汇入；检查推荐轨迹/道路匹配"
                )
            if self._min_end_distance > self.cfg.MERGE_END_WARN_DIST:
                print(
                    "[车辆汇入评分自检] 警告：离终点仍较远，"
                    "可能没有完成汇入或停在加速车道末端"
                )

        if self._saw_cutout:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._min_end_distance):
                end_text = "inf（未提供终点）"
            else:
                end_text = f"{self._min_end_distance:.2f}m"
            start_road_text = self._merge_start_road_id or "未知"
            end_road_text = self._merge_end_road_id or "未知"
            roads_known = (
                self._merge_start_road_id is not None
                and self._merge_end_road_id is not None
            )
            same_road = (
                roads_known
                and self._merge_start_road_id == self._merge_end_road_id
            )
            print(
                "[车辆切出评分自检] "
                f"used_time={self._last_used_time:.1f}s（要求≤200）| "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"limit={self._scoring_limit_kmh:.0f}km/h | "
                f"max_over_limit={self._cutout_max_over_kmh:.2f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"max|cross|={self._max_abs_cross:.2f}m | "
                f"min_body_margin={margin_text} | "
                f"min_end_distance={end_text} | "
                f"start_road={start_road_text} "
                f"end_road={end_road_text} | "
                f"thr_cap={self._throttle_cap:.2f} "
                f"brake_cap={self._brake_cap:.2f}"
            )
            if self._last_used_time > 200.0:
                print(
                    "[车辆切出评分自检] 警告：场景用时超过 200s，"
                    "按规则任务失败计 0 分"
                )
            if self._min_body_margin < 0.0:
                print(
                    "[车辆切出评分自检] 警告：检测到车身越过禁压线，"
                    "每次压线扣 20 分"
                )
            if self._cutout_max_over_kmh > 0.05:
                print(
                    "[车辆切出评分自检] 警告：检测到超速 "
                    f"{self._cutout_max_over_kmh:.2f}km/h，默认限速 60km/h"
                )
            if self._max_abs_accel > 5.0:
                print(
                    "[车辆切出评分自检] 警告：加速度绝对值超过 5m/s²，"
                    "会失去 10 分加分"
                )
            if same_road:
                print(
                    "[车辆切出评分自检] 警告：终点与起点在同一条道路上，"
                    "可能没有真正切出原道路"
                )
            if self._min_end_distance > self.cfg.CUTOUT_END_WARN_DIST:
                print(
                    "[车辆切出评分自检] 警告：离终点仍较远，"
                    "可能没有完成切出或停在了原道路上（该情况不计完成）"
                )

        if self._saw_roundabout:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._min_end_distance):
                end_text = "inf（未提供终点）"
            else:
                end_text = f"{self._min_end_distance:.2f}m"
            print(
                "[环岛驶入、驶出评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"limit={self._scoring_limit_kmh:.0f}km/h | "
                f"max_over_limit={self._max_over_limit_kmh:.2f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"max|cross|={self._max_abs_cross:.2f}m | "
                f"min_body_margin={margin_text} | "
                f"min_end_distance={end_text} | "
                f"thr_cap={self._throttle_cap:.2f} "
                f"brake_cap={self._brake_cap:.2f}"
            )
            if self._min_body_margin < 0.0:
                print("[环岛驶入、驶出评分自检] 警告：检测到车身越过禁压线，需要降低车速或收紧跟踪")
            if self._max_over_limit_kmh > 0.05:
                print(
                    "[环岛驶入、驶出评分自检] 警告：检测到超速 "
                    f"{self._max_over_limit_kmh:.2f}km/h"
                )
            if self._min_end_distance > 5.0:
                print(
                    "[环岛驶入、驶出评分自检] 警告：离终点仍较远，"
                    "检查推荐轨迹是否完整驶出环岛"
                )

        if self._saw_overtake:
            if math.isinf(self._min_body_margin):
                margin_text = "inf（未检测到禁压线）"
            else:
                margin_text = f"{self._min_body_margin:+.2f}m"
            if math.isinf(self._min_end_distance):
                end_text = "inf（未提供终点）"
            else:
                end_text = f"{self._min_end_distance:.2f}m"
            if math.isinf(self._min_front_gap):
                gap_text = "inf（未检测到前车）"
            else:
                gap_text = f"{self._min_front_gap:.2f}m"
            if math.isinf(self._min_target_lateral):
                lateral_text = "inf（未检测到前车）"
            else:
                lateral_text = f"{self._min_target_lateral:.2f}m"
            start_lane_text = self._start_lane_id or "未知"
            end_lane_text = self._end_lane_id or "未知"
            front_lane_text = self._overtake_front_lane_id or "未知"
            lanes_known = (
                self._start_lane_id is not None
                and self._end_lane_id is not None
            )
            same_lane = (
                lanes_known and self._start_lane_id == self._end_lane_id
            )
            print(
                "[左侧车道超车评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h | "
                f"limit={self._scoring_limit_kmh:.0f}km/h | "
                f"max_over_limit={self._max_over_limit_kmh:.2f}km/h | "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"max_lane_offset={self._max_overtake_offset:.2f}m | "
                f"min_body_margin={margin_text} | "
                f"min_front_gap={gap_text} | "
                f"min_target_lateral={lateral_text} | "
                f"min_end_distance={end_text} | "
                f"start_lane={start_lane_text} end_lane={end_lane_text} "
                f"front_lane={front_lane_text} | "
                f"stopped={'是' if self._overtake_stopped else '否'} | "
                f"thr_cap={self._throttle_cap:.2f} "
                f"brake_cap={self._brake_cap:.2f}"
            )
            if self._min_body_margin < 0.0:
                print("[左侧车道超车评分自检] 警告：检测到车身越过禁压线，需要降低车速或收紧跟踪")
            if self._max_over_limit_kmh > 0.05:
                print(
                    "[左侧车道超车评分自检] 警告：检测到超速 "
                    f"{self._max_over_limit_kmh:.2f}km/h"
                )
            if self._max_overtake_offset < 1.0:
                print(
                    "[左侧车道超车评分自检] 警告：几乎没有向左变道，"
                    "可能没有从高速车道完成超车；检查前车检测/触发距离"
                )
            if lanes_known and not same_lane:
                print(
                    "[左侧车道超车评分自检] 警告：终点与起点不在同一车道，"
                    "不满足“最后回到原车道”的要求；检查 end_point/场景数据"
                )
            if (self._overtake_front_lane_id is not None
                    and self._end_lane_id is not None
                    and self._end_lane_id != self._overtake_front_lane_id):
                print(
                    "[左侧车道超车评分自检] 警告：终点不在前车所在车道，"
                    "未能并到前车车道"
                )
            if self._min_end_distance > 3.0:
                print(
                    "[左侧车道超车评分自检] 警告：离终点仍较远，"
                    "可能没有完成超车并回到原车道"
                )
            if self._overtake_return_done and not self._overtake_stopped:
                print(
                    "[左侧车道超车评分自检] 警告：超车并回原车道后没有停稳，"
                    "检查 OVERTAKE_STOP_DIST / 终点距离"
                )

    # [场景] 车辆停止 / 车辆紧急停止 | 任务：按 v=sqrt(2ad) 到点刹停并锁存保持
    def _control_stop(self, msg: SimCarMsg) -> VehicleControl:
        """车辆停止（2.2）/ 车辆紧急停止（2.4）。

        车辆停止：直行到停止线，中心点停稳并保持 5s。
        车辆紧急停止：前车以不定速度行驶，自车跟车后停在距前车中心点
        5m 处，速度/加速度为 0 并保持 5s。

        规则约束：100s 内完成；停车 5s 后与指定点误差 e 扣
        10*max(e-0.2,0)；压线扣 10；碰撞按 5×v 扣；默认限速 60km/h；
        行驶过程中 |a|≤5m/s² 加 10 分。

        控制：
        - 巡航 8m/s（28.8km/h），100s 时限兜底最高只提到 10m/s；
        - 停车速度曲线 v_safe = sqrt(2·a_plan·d)，
          a_plan=1.0m/s²；v_safe 降到巡航速度以下就开始减速，并用
          kp=1.5 的速度反馈把实际车速压回曲线，刹车硬上限 2.0m/s²；
        - 实测加速度增益估计：用「实测加速度/踏板」估计油门、刹车增益
          （该仿真低油门响应约 200~300），把期望加速度直接除以估计
          增益得到踏板；再用自适应上限和 3.5m/s² 限幅兜底，保证 |a|<5；
        - 全程方向盘固定 0（直线停车），末端蠕行和保持阶段都不打方向；
        - 速度曲线直接收敛到停止点（无系统偏移）；距目标 0.5m 内、
          车速 ≤0.12m/s 时进入低速蠕行，按剩余距离把车精确挪到点；
        - 车辆停止题若前方有车，用「中心距 - 两车半长 - 1.0m」作为
          停车距离；车辆紧急停止题改用「中心距 - 5m」，前车在动时按
          前车速度 + 间距闭环跟车，前车停后再用停车曲线收敛到 5m；
        - 紧急停止题起步先挂 D 挡、0 油门 0 刹车保持 0.8s，让挡位/
          动力系统接合，避开接合瞬间的速度跳变；油门上限放宽到 0.40
          以便跟上不定速前车；
        - 紧急停止题用前车速度变化估计前车减速度并前馈到自车制动，
          前车一刹车自车同步减速；停到 5m 附近后固定中等制动钉住，
          避免低速增益估计失真导致溜车、停不准；
        - 前车风险时按相对速度/剩余距离反解所需减速度，最高 4.0m/s²，
          优先避免触碰对手车（5×v 扣分）；
        - 距目标（或前车车尾）≤0.18m 且车速 ≤0.10m/s 后锁存保持，
          停车误差 <0.2m（不扣位置分），平台可判定速度/加速度为 0
          并保持 5s。
        """
        cfg = self.cfg
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._saw_stop = True
        self._update_longitudinal_state(msg)

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        v = max(0.0, msg.main_vehicle.speed)
        # 记录本场景的最高车速和实测纵向加速度，便于赛后核对
        # 「60km/h 限速」和「|a|≤5m/s² 加分项」。
        self._max_speed = max(self._max_speed, v)
        self._max_abs_accel = max(
            self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
        )

        # 车辆紧急停止（规则 2.4）：前车以不定速度行驶，自车跟车后停在
        # 距前车中心点 5m 处并保持 5s。与「车辆停止」共用本函数，但前车
        # 边界改用「中心点 5m」。名称不含「紧急」时保持原逻辑不变。
        name = msg.scene_status.sub_scene_name or ""
        if (not name and self._static is not None
                and self._static.sub_scenes):
            name = self._static.sub_scenes[0].name
        emergency_stop = "紧急" in name

        # 紧急停止题起步稳压：先挂 D 挡、油门刹车都保持 0 约 0.8s，
        # 让挡位/动力系统完成接合，避开接合瞬间的单帧速度跳变。
        if emergency_stop and msg.scene_status.used_time < 0.8:
            vc.throttle = 0.0
            vc.brake = 0.0
            vc.steering = steering_control(
                pos, yaw, v, msg.trajectory, cfg)
            return vc

        target = self._target_point(msg)
        if target is None and not emergency_stop:
            vc.throttle = 0.0
            vc.brake = 1.0
            return vc

        if target is not None:
            d = distance_2d(pos, target)
            # 目标点相对车头的纵向投影：<0 表示已经越过停止线
            along = ((target.x - pos.x) * math.cos(yaw)
                     + (target.y - pos.y) * math.sin(yaw))
        else:
            # 紧急停止题没有终点数据时，仍然以前车为唯一目标
            d = float("inf")
            along = float("inf")

        # 前方有车时，前车也是停车边界。
        # 车辆停止题：用「中心距 - 两车半长 - 1.0m」作为车尾净距；
        # 车辆紧急停止题：规则明确以中心点计，目标中心距 5m。
        front = find_front_vehicle(msg, pos, yaw, cfg)
        front_gap = float("inf")
        front_clear = float("inf")
        v_front = 0.0
        if front is not None:
            front_gap = distance_2d(
                pos, Vector3(front.pos_x, front.pos_y, pos.z))
            v_front = front_speed_scalar(front)
            if emergency_stop:
                front_clear = max(0.0, front_gap - cfg.FOLLOW_GAP)
            else:
                front_clear = max(
                    0.0,
                    front_gap
                    - (msg.main_vehicle.length + front.length) * 0.5
                    - 1.0,
                )
        # 紧急停止题：由前车速度变化估计前车减速度，作为自车制动前馈。
        # 前车一踩刹车，自车不等间距误差变大就开始同步减速。
        front_decel = 0.0
        if emergency_stop and front is not None:
            t_now = msg.scene_status.used_time
            if t_now < self._emergency_front_time - 1e-6:
                # 场景重开：清掉上一次的前馈状态
                self._emergency_front_decel = 0.0
            dt_ff = t_now - self._emergency_front_time
            if self._emergency_front_time >= 0.0 and 1e-3 < dt_ff < 0.5:
                raw_decel = max(
                    0.0,
                    (self._emergency_front_speed - v_front) / dt_ff)
                self._emergency_front_decel = (
                    0.7 * self._emergency_front_decel
                    + 0.3 * min(raw_decel, 6.0))
            self._emergency_front_speed = v_front
            self._emergency_front_time = t_now
            front_decel = self._emergency_front_decel

        # 前车比终点更近时，以「停在前车后方」为主要目标；
        # 紧急停止题前车就是唯一目标。
        if emergency_stop:
            front_limited = front is not None
        else:
            front_limited = front_clear < d
        stop_d = front_clear if front_limited else d

        v_cruise = 8.0        # 巡航目标 m/s（28.8km/h，停车场景取低速）
        a_up = 1.5            # 起步/巡航加速的加速度上限 m/s²
        a_plan = 1.0          # 停车曲线前馈减速度 m/s²（开始减速更早）
        a_stop_cap = 2.0      # 刹车命令硬上限 m/s²（远低于 5）
        kp_stop = 1.5         # 停车速度误差反馈增益 1/s
        d_offset = 0.0        # 速度曲线直接收敛到起点，消除系统性停车误差
        # 距目标 18cm 内且低速就锁存保持（<0.2 不扣分）；
        # 紧急停止题目标中心距 5m，收得更紧，误差更小。
        stop_reach = 0.10 if emergency_stop else 0.18
        stop_speed = 0.08     # 停稳车速阈值 m/s
        a_hold = 1.2          # 停稳后的驻车制动力等效减速度 m/s²

        # 时限兜底：按「剩余距离 / 剩余时间」估算需要的平均速度，
        # 预留 18s 给起步/减速/停车，并加 5% 余量；只有可能超过 100s 时
        # 才提速，最高只到 10m/s（36km/h），避免停车线附近车速过高。
        if math.isfinite(d):
            usable = max(100.0 - msg.scene_status.used_time - 18.0, 1.0)
            need = 1.05 * d / usable
            if need > v_cruise:
                v_cruise = min(10.0, need)

        # 前车碰撞保护：按剩余距离反解所需减速度。
        # 碰撞扣分是 5×v，优先级高于 |a|≤5 的加分；需要时允许刹车
        # 命令放宽到 4.0m/s²（约等于规则上限，留 1m/s² 余量）。
        front_need = 0.0
        front_emergency = False
        if front is not None and math.isfinite(front_clear):
            if emergency_stop:
                # 跟车题按「闭速」和「到 5m 点的剩余距离」反解：
                # 需要把与前车的相对速度降到 0，且不越过 5m。
                closing = max(0.0, v - v_front)
                front_need = closing * closing / (
                    2.0 * max(front_clear, 0.10))
                front_emergency = (
                    front_need > 1.0 and front_gap < 20.0)
            else:
                front_need = v * v / (
                    2.0 * max(front_clear - 0.5, 0.30))
                front_emergency = (
                    front_need > 0.5 and front_clear < 15.0)
        front_brk_need = (min(front_need, 4.0) / self._stop_brake_gain
                          if front_emergency else 0.0)

        # 离目标很远时解除保持锁存（用于重开场景/前车驶离）
        if stop_d > 2.0:
            self._stop_hold = False

        # 车辆停止题要求直线停车：全程方向盘固定 0，不做横向修正。
        # 这样末端不会再打方向，既不会产生横向加速度，也不会把车带偏
        # 造成停车位置误差。紧急停止题要跟住前车，沿推荐轨迹保持车道。
        if emergency_stop:
            steer = steering_control(pos, yaw, v, msg.trajectory, cfg)
        else:
            steer = 0.0

        # 先算出期望油门/刹车，再统一过实测加速度自适应上限
        des_thr = 0.0
        des_brk = 0.0

        if emergency_stop and front is not None and v_front > 0.5:
            # 紧急停止题：前车还在动 → 跟车。移动阶段留出时距缓冲
            # （5m + 1m + 0.6s×前车速度），前车突然减速时有足够余量；
            # 前车停稳后再用停车曲线/蠕行收敛到中心点 5m。
            self._stop_hold = False
            gap_run = cfg.FOLLOW_GAP + 1.0 + 1.0 * v_front
            v_des = v_front + 0.8 * (front_gap - gap_run)
            v_safe = math.sqrt(
                v_front * v_front
                + 2.0 * 2.5 * max(front_gap - cfg.FOLLOW_GAP, 0.0))
            v_des = clamp(min(v_des, v_safe, cfg.TARGET_SPEED),
                          0.0, cfg.TARGET_SPEED)
            # 前车减速度前馈叠加间距误差反馈；制动命令最多 3.5m/s²
            # （距 5m/s² 留 1.5 余量），前车急刹时自车同步减速。
            a_cmd = clamp(
                1.2 * (v_des - v) - front_decel, -3.5, a_up)
            if a_cmd >= 0.0:
                des_thr = a_cmd / self._stop_throttle_gain
            else:
                des_brk = -a_cmd / self._stop_brake_gain
            self._last_target_speed = v_des
            self._last_end_distance = stop_d
        elif (emergency_stop and front is not None and v_front <= 0.5
                and front_gap <= cfg.FOLLOW_GAP + 0.18 and v <= 0.08):
            # 规则 2.4：必须在前车中心点 5m 处停稳后再锁存保持。
            # 原条件在车速仍有 0.60m/s 时就锁存，容易提前停车或滑过
            # 目标点；收紧到位置误差 <0.2m、车速 ≤0.08m/s，随后持续
            # 制动，由平台判定速度/加速度为 0 并保持 5s。
            self._stop_hold = True
            des_thr = 0.0
            # 还在溜就中等制动停住；已经停稳则用较小制动力保持，
            # 让平台测到的加速度尽量接近 0。
            des_brk = max(des_brk, 0.10 if v > 0.05 else 0.06)
            self._last_target_speed = 0.0
            self._last_end_distance = stop_d
        elif self._stop_hold or (stop_d <= stop_reach and v <= stop_speed):
            # 已停在目标附近：锁存制动力保持
            self._stop_hold = True
            des_brk = a_hold / self._stop_brake_gain
            if emergency_stop and front is not None:
                # 低速增益估计可能偏大，保底给一个能钉住车的制动力
                des_brk = max(des_brk, 0.06)
            self._last_target_speed = 0.0
            self._last_end_distance = stop_d
        elif along < 0.0 and not emergency_stop:
            # 已经越过停止线：立即刹停，不再把目标切到前车继续往前。
            # 日志显示越过终点后以前车为目标会把车带出 0.79m 并撞上前车。
            # 紧急停止题的前车目标不受停止线影响，继续按下面的曲线跟停。
            a_stop = clamp(max(1.0, v / 0.5), 1.0, a_plan)
            des_brk = a_stop / self._stop_brake_gain
            self._last_target_speed = 0.0
            self._last_end_distance = d
        elif stop_d <= 0.60:
            # 末端低速修正：用估计增益把很小的加速度折算成踏板，
            # 慢慢挪进 0.20m 锁存区；距离太近时不再给油门。
            v_cmd = clamp(0.4 * stop_d, 0.03, 0.12)
            a_cmd = clamp((v_cmd - v) / 0.8, -0.4, 0.4)
            if a_cmd >= 0.0:
                des_thr = a_cmd / self._stop_throttle_gain
            else:
                des_brk = -a_cmd / self._stop_brake_gain
            self._last_target_speed = v_cmd
            self._last_end_distance = stop_d
        else:
            # 停车速度曲线（前馈 + 反馈）：
            #     v_safe = sqrt(2·a_plan·max(stop_d - d_offset, 0))
            # v_safe 降到巡航速度以下就按 a_plan=1.0m/s² 开始减速；
            # 实测车速高于 v_safe 时用 kp_stop 加大刹车（≤2.0m/s²）。
            v_safe = math.sqrt(
                2.0 * a_plan * max(stop_d - d_offset, 0.0))
            a_cmd = -(a_plan + kp_stop * (v - v_safe))
            if stop_d <= 0.5:
                a_cmd = min(0.0, a_cmd)
            a_cmd = clamp(a_cmd, -a_stop_cap, a_up)
            if v >= v_cruise and a_cmd > 0.0:
                a_cmd = 0.0
            if a_cmd >= 0.0:
                des_thr = a_cmd / self._stop_throttle_gain
            else:
                des_brk = -a_cmd / self._stop_brake_gain
            self._last_target_speed = v_safe
            self._last_end_distance = stop_d

        # 实测加速度自适应踏板上限：
        #   从 0.0005/0.005 极小值起步，只有期望命令顶到上限时才慢慢
        #   放大；实测 |a|>4m/s² 立即收缩。日志实测这个仿真低油门响应
        #   约 200~300，必须从极小油门起步，否则第一脚就超 5m/s²。
        # 前车风险：刹车至少达到按净间距反解的所需值，并临时放宽
        # 自适应上限；前车风险期间不因实测 |a| 收缩/减半，优先防碰撞。
        if front_emergency:
            des_thr = 0.0
            des_brk = max(des_brk, front_brk_need)
            self._stop_brake_cap = max(
                self._stop_brake_cap,
                min(front_brk_need, 0.45),
            )

        a_meas = max(abs(self._a_raw), abs(self._accel_f))
        # 紧急停止题要跟上前车，油门上限放宽（原停车场景保持 0.05）。
        thr_cap_max = 0.40 if emergency_stop else 0.05
        if a_meas > 4.0 and not front_emergency:
            self._stop_throttle_cap = max(
                0.0005, self._stop_throttle_cap * 0.6)
            self._stop_brake_cap = max(
                0.002, self._stop_brake_cap * 0.6)
        elif a_meas < 3.0:
            if des_thr >= self._stop_throttle_cap - 1e-9:
                self._stop_throttle_cap = min(
                    thr_cap_max, self._stop_throttle_cap + 0.001)
            if des_brk >= self._stop_brake_cap - 1e-9:
                step = 0.03 if front_emergency else 0.01
                cap_max = 0.45 if front_emergency else 0.20
                self._stop_brake_cap = min(
                    cap_max, self._stop_brake_cap + step)

        vc.throttle = min(des_thr, self._stop_throttle_cap)
        vc.brake = min(des_brk, self._stop_brake_cap)

        # 用上一帧「实测加速度 / 踏板行程」估计本车的踏板→加速度增益，
        # 再把本帧踏板限制到 3.5m/s² 以内（距 5 留 1.5 余量）。这一步
        # 直接对实测值负责，不管仿真标定与 A_FULL_* 差多少。
        a_now = max(abs(self._a_raw), abs(self._accel_f))
        if self._stop_last_brake > 0.002 and a_now > 0.3:
            ratio = clamp(a_now / self._stop_last_brake, 5.0, 200.0)
            self._stop_brake_gain = clamp(
                0.6 * self._stop_brake_gain + 0.4 * ratio, 5.0, 200.0)
        if self._stop_last_throttle > 0.0005 and a_now > 0.3:
            # 起步瞬间速度跳变会让 a/踏板 变成几千，必须限幅，否则
            # 增益估计被污染、期望油门被压成 0，车会滑行到停不下来。
            ratio = clamp(
                a_now / self._stop_last_throttle, 5.0, 400.0)
            self._stop_throttle_gain = clamp(
                0.6 * self._stop_throttle_gain + 0.4 * ratio, 5.0, 400.0)
        vc.brake = min(
            vc.brake, 3.5 / max(self._stop_brake_gain, 1e-3))
        vc.throttle = min(
            vc.throttle, 3.5 / max(self._stop_throttle_gain, 1e-3))
        self._stop_last_brake = vc.brake
        self._stop_last_throttle = vc.throttle

        vc.steering = steer
        # 每 5 帧把停车关键量写入 single_car_controller.log，便于赛后
        # 核对位置误差、实测加速度和踏板输出。
        if self._log_counter % 5 == 0:
            tx = target.x if target is not None else pos.x
            ty = target.y if target is not None else pos.y
            logging.getLogger(__name__).info(
                "[STOP-DBG] t=%.2f d=%.3f sd=%.3f v=%.3f a=%.2f "
                "thr=%.3f brk=%.3f tg=%.0f bg=%.0f front=%s fc=%.2f "
                "gap=%.2f vf=%.2f hold=%s tgt=(%.2f,%.2f) pos=(%.2f,%.2f)",
                msg.scene_status.used_time, d, stop_d, v,
                self._accel_f, vc.throttle, vc.brake,
                self._stop_throttle_gain, self._stop_brake_gain,
                front.id if front is not None else "-", front_clear,
                front_gap, v_front,
                self._stop_hold, tx, ty, pos.x, pos.y)
        return vc

    # [场景] 车辆跟随 / 车辆紧急停止 | 任务：保持目标中心间距跟车，前车急减速时同步制动
    def _control_follow(self, msg: SimCarMsg) -> VehicleControl:
        """车辆跟随（评分规则 2.3）：保持 5m 间隔，全程 |a| ≤ 5m/s²。

        规则约束：100s 内到达终点；跟车过程中「中心点间距」小于 5m
        扣 20 分；压线扣 10 分；触碰对手车按 5×v 扣分；默认限速
        60km/h；行驶过程中 |a|≤5m/s² 加 10 分。

        起步阶段先挂 D 挡、油门刹车保持 0 约 0.8s，让挡位/动力系统
        完成接合，再开始给极小油门，避开接合瞬间的单帧速度跳变。

        控制分三层（优先级从高到低）：
            1. 5m 硬线保护 —— 间距已到 5m，或已进入 5.5m 安全包络且
               仍在以较大闭速靠近时，直接制动（踏板按 4.0m/s² 限幅，
               给规则 5m/s² 留 1m/s² 余量）；
            2. 运动学安全限速 —— 用前车速度 + 3.0m/s² 规划减速度反解
               当前间距下允许的最高车速，保证任何时候都能在到达 5m
               硬线之前降到前车速度；
            3. 间距 P 闭环 —— 目标间距取 6.5m（比规则线多 1.5m 缓冲），
               间距误差折算成目标速度，再跟踪该限速目标。

        目标速度按 1.5m/s² 升、3.0m/s² 降做变化率限制；所有制动指令
        （常规跟车、安全包络超速、5m 硬线）都折算到不超过 4.0m/s²，
        给「|a|≤5m/s²」加分项留 1m/s² 测量余量。

        油门/刹车用「自适应上限 + 油门变化率限制 + 实测加速度保护」
        限幅：上限从 0.0002 起步，原地时每帧只放大 0.00005，起步后
        逐档加快；油门每帧最多只增加 0.0001（原地）~0.002（>2m/s）。
        实测 |a| 超过 3.2m/s² 收缩上限，超过 3.8m/s² 立即断油；低于
        目标爬升加速度（1.5m/s²）时才继续放大上限——门限不能压到
        1.0m/s²：仿真速度信号的单帧跳变会让实测加速度噪声长期高于
        1.0，上限被永久卡死，车速停在 4.8m/s 左右不再爬升（实测）。
        从静止起步时这个仿真会出现单帧速度跳变，以上措施把第一脚油
        压到尽可能小，同时保证能正常跟上前车。
        """
        cfg = self.cfg
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        v = max(0.0, msg.main_vehicle.speed)
        # 新场景第一帧（或刚重新接管前车）：上一场景的车速与当前场景
        # 车速之差会被 dv/dt 放大成很大的假加速度，这里先清零，避免
        # 起步瞬间误触发加速度保护。
        if self._follow_target_f is None:
            self._accel_f = 0.0
            self._a_raw = 0.0
        self._max_speed = max(self._max_speed, v)
        self._max_abs_accel = max(
            self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
        )

        # 场景重开（计时回退）时重置跟车状态，避免沿用上一次的踏板上限
        t = msg.scene_status.used_time
        if t < self._follow_used_time - 1e-6:
            self._follow_target_f = None
        self._follow_used_time = t

        # 起步稳压：场景开始后先挂 D 挡、油门和刹车都保持 0，等
        # 挡位/动力系统完成接合。日志显示这个仿真在带油起步时，接合
        # 瞬间（约 0.5s）会出现单帧速度跳变，被算成 >5m/s² 的加速度
        # 尖峰；先空挡接合再给油可以避开这次跳变。
        if t < 0.8:
            vc.throttle = 0.0
            vc.brake = 0.0
            vc.steering = steering_control(pos, yaw, v, msg.trajectory, cfg)
            self._follow_last_throttle = 0.0
            if self._log_counter % 5 == 0:
                logging.getLogger(__name__).info(
                    "[FOLLOW-DBG] t=%.2f v=%.3f HOLD a_raw=%+.2f "
                    "a_f=%+.2f", t, v, self._a_raw, self._accel_f)
            return vc

        front = find_front_vehicle(msg, pos, yaw, cfg)

        # 无前车 → 按巡航处理（巡航分支自带 |a|≤5 的踏板限幅）。
        # 同时清空跟车目标，前车重新出现时从当前车速平滑接管。
        if front is None:
            self._follow_target_f = None
            return self._control_cruise(msg)

        # 规则以「中心点间距」为准（参考紧急停止「距前车中心点 5 米」）
        gap = math.hypot(front.pos_x - pos.x, front.pos_y - pos.y)
        front_speed = front_speed_scalar(front)

        gap_line = cfg.FOLLOW_GAP                # 5m 红线（小于扣 20 分）
        gap_floor = gap_line + 0.5               # 5.5m 安全包络地板
        # 目标间距 6.5m（比 5m 红线多 1.5m 缓冲）；速度高于 5m/s 后
        # 再留一点时距缓冲。规则只罚「小于 5m」，所以宁可比 5m 略宽。
        gap_target = gap_line + 1.5 + 0.2 * max(v - 5.0, 0.0)

        # 运动学安全限速：以 3.0m/s² 规划减速度从当前间距减到前车速度
        # 后，仍不越过 5m 红线。
        FOLLOW_SAFETY_DECEL = 3.0
        FOLLOW_MAX_DECEL = 4.0       # 制动指令硬上限（规则 5，留 1m/s² 余量）
        FOLLOW_ACCEL_UP = 1.5        # 目标速度上升率 m/s²（远低于 5）
        FOLLOW_ACCEL_DOWN = 3.0      # 目标速度下降率 m/s²
        FOLLOW_GAIN = 0.9
        margin = max(gap - gap_line, 0.0)
        v_safe = math.sqrt(
            front_speed * front_speed
            + 2.0 * FOLLOW_SAFETY_DECEL * margin
        )

        # 间距 P 闭环：间距收敛到 gap_target 时与前车同速
        v_des = front_speed + FOLLOW_GAIN * (gap - gap_target)
        v_des = min(v_des, v_safe, cfg.TARGET_SPEED)
        v_des = clamp(v_des, 0.0, cfg.TARGET_SPEED)

        # 目标速度变化率限制：升速 1.5m/s²、降速 3.0m/s²，避免阶跃
        if self._follow_target_f is None:
            self._follow_target_f = min(v, v_des)
            self._follow_throttle_cap = 0.0002
            self._follow_brake_cap = 0.02
            self._follow_last_throttle = 0.0
        dt = self._dt if 1e-3 < self._dt < 0.5 else 1.0 / 30.0
        self._follow_target_f = clamp(
            v_des,
            self._follow_target_f - FOLLOW_ACCEL_DOWN * dt,
            self._follow_target_f + FOLLOW_ACCEL_UP * dt,
        )
        target = self._follow_target_f
        self._last_target_speed = target

        # 自适应油门/刹车上限：实测超限立即收缩，实测加速度低于目标
        # 爬升加速度时才放大，避免这个仿真里「小油门就大加速度」的冲高。
        # 门限用 FOLLOW_ACCEL_UP（1.5m/s²）而不是 1.0：仿真速度信号
        # 存在单帧跳变，实测加速度长期带约 1m/s² 噪声，1.0 门限会让
        # 上限永久卡在千分之几、车速停在 4.8m/s 左右不再爬升（实测
        # 日志）；1.5 既能让上限继续放大，又把稳态加速度压在 1.5m/s²，
        # 离规则线 5m/s² 还有 3.5m/s² 余量。若车速远离目标（落后 2m/s
        # 以上），允许在加速度噪声更大（<2.5m/s²）时继续放大，防止
        # 噪声把上限再次卡死、车永远追不上前车。
        if self._accel_f > cfg.ACCEL_GUARD:              # 实测 >3.2m/s²
            self._follow_throttle_cap = max(
                0.0002, self._follow_throttle_cap * 0.6)
        elif v < target - 0.2 and (
                self._accel_f < FOLLOW_ACCEL_UP
                or (v < target - 2.0 and self._accel_f < 2.5)):
            # 原地时这个仿真踏板增益极大，上限爬升必须很慢；起步那
            # 一瞬间过去后（车速 >0.1m/s）再逐档加快。
            if v < 0.1:
                step = 0.00005
            elif v < 1.0:
                step = 0.0002
            elif v < 2.0:
                step = 0.0005
            else:
                step = 0.001
            # 已经接近目标加速度时放慢放大速度，留出响应延迟余量。
            if self._accel_f > 0.8 * FOLLOW_ACCEL_UP:
                step *= 0.35
            self._follow_throttle_cap = min(
                0.6, self._follow_throttle_cap + step)
        if self._accel_f < -cfg.DECEL_GUARD:             # 实测 <-3.2m/s²
            self._follow_brake_cap = max(
                0.004, self._follow_brake_cap * 0.6)
        elif v > target + 0.2 and self._accel_f > -2.0:
            # 刹车同样按 4.0m/s² 以内折算（0.5×7.5），不逼近规则线。
            self._follow_brake_cap = min(
                0.5, self._follow_brake_cap + 0.005)

        vc.throttle, vc.brake = tracking_speed_control(v, target, cfg)
        vc.throttle = min(vc.throttle, self._follow_throttle_cap)
        vc.brake = min(vc.brake, self._follow_brake_cap)

        # 起步油门变化率限制：油门只允许逐帧小步增加，不允许一次跳变。
        # 静止（<0.1m/s）每帧最多 +0.0001（约 0.003/s），起步后
        # 逐档放宽：<1m/s +0.0003、<2m/s +0.0005、再快 +0.002。
        if v < 0.1:
            throttle_slew = 0.0001
        elif v < 1.0:
            throttle_slew = 0.0003
        elif v < 2.0:
            throttle_slew = 0.0005
        else:
            throttle_slew = 0.002
        vc.throttle = min(
            vc.throttle, self._follow_last_throttle + throttle_slew)

        # 安全包络超速保护：实际车速一旦高于运动学安全限速 v_safe，
        # 立即按超出量加制动（最多 4.0m/s²）。自适应刹车上限在
        # 高速接近已停车前车时爬升不够快，这一层保证不会冲过 5m 线。
        over_safe = v - v_safe
        if over_safe > 0.05:
            vc.throttle = 0.0
            a_need = min(FOLLOW_MAX_DECEL, 1.0 + 1.5 * over_safe)
            vc.brake = max(
                vc.brake,
                min(0.6, a_need / max(cfg.A_FULL_BRAKE, 1e-3)),
            )

        # 5m 硬线保护：已到红线，或已进入安全包络且仍在以较大闭速
        # 靠近，无条件制动。踏板折算按 4.0m/s²（满刹 7.5），给规则
        # 5m/s² 留 1m/s² 余量。
        if gap <= gap_line or (
                gap <= gap_floor and v > front_speed + 0.3):
            vc.throttle = 0.0
            vc.brake = max(
                vc.brake,
                min(0.6, FOLLOW_MAX_DECEL
                    / max(cfg.A_FULL_BRAKE, 1e-3)),
            )

        # 实测加速度硬保护：>3.8m/s² 立即断油；< -3.8m/s² 制动减半。
        # 阈值比规则线 5m/s² 低 1.2m/s²，吸收仿真速度信号的单帧跳变。
        if self._accel_f > 3.8:
            vc.throttle = 0.0
        elif self._accel_f < -3.8:
            vc.brake *= 0.5

        # 起步瞬间实测加速度冲高：立即断油。这个仿真从静止起步时速度
        # 会出现单帧跳变（油门 0.3 时甚至约 12m/s²），油门越小跳变越小；
        # 发现冲高先停油，等实测回落再重新爬升。阈值留到 3.8，既避免
        # 把正常的起步爬升也打断，又确保冲高不会碰到 5m/s² 规则线。
        if v < 1.5 and max(abs(self._a_raw), abs(self._accel_f)) > 3.8:
            vc.throttle = 0.0
            self._follow_throttle_cap = max(
                0.0002, self._follow_throttle_cap * 0.8)

        # 记录本帧最终油门，供下一帧的油门变化率限制使用
        self._follow_last_throttle = vc.throttle

        # 起步前 5 秒写诊断日志：可据此判断加速度尖峰是油门给大了，
        # 还是仿真速度信号本身的单帧跳变。
        if (msg.scene_status.used_time < 5.0
                and self._log_counter % 5 == 0):
            logging.getLogger(__name__).info(
                "[FOLLOW-DBG] t=%.2f v=%.3f gap=%.2f a_raw=%+.2f "
                "a_f=%+.2f target=%.2f thr=%.4f brk=%.3f cap=%.4f",
                msg.scene_status.used_time, v, gap,
                self._a_raw, self._accel_f, target,
                vc.throttle, vc.brake, self._follow_throttle_cap,
            )

        vc.steering = steering_control(pos, yaw, v, msg.trajectory, cfg)
        return vc

    # [场景] 绿灯禁行 | 任务：靠近双黄线/实线时生成回中转向偏置
    def _green_line_bias(self, msg: SimCarMsg, pos: Vector3,
                         yaw: float) -> float:
        """绿灯禁行：车身接近禁压线（含双黄线）时给出远离该线的转向偏置。"""
        if self._line_index is None:
            return 0.0
        clearance, qx, qy = self._line_index.nearest_with_point(
            pos, self.cfg.LINE_INDEX_MAX_DIST)
        if not (math.isfinite(clearance) and clearance > 1e-6):
            return 0.0
        body_margin = clearance - msg.main_vehicle.width * 0.5
        if body_margin >= self.cfg.LINE_WARN_DIST:
            return 0.0
        away_x, away_y = pos.x - qx, pos.y - qy
        norm = math.hypot(away_x, away_y)
        if norm <= 1e-6:
            return 0.0
        forward_to_line = ((qx - pos.x) * math.cos(yaw)
                           + (qy - pos.y) * math.sin(yaw))
        if forward_to_line <= -1.0:
            return 0.0
        away_left = away_x * (-math.sin(yaw)) + away_y * math.cos(yaw)
        severity = clamp(
            (self.cfg.LINE_WARN_DIST - body_margin)
            / max(self.cfg.LINE_WARN_DIST, 1e-3), 0.0, 1.0)
        return clamp(
            -self.cfg.GREEN_LINE_BIAS_GAIN * severity
            * clamp(away_left / norm, -1.0, 1.0),
            -0.20, 0.20)

    # [场景] 车辆停止 / 绿灯禁行 | 任务：红灯或出口阻塞时停在停止线前 0-3m
    def _control_wait_light(self, msg: SimCarMsg) -> VehicleControl:
        """停止线前等待（红灯 / 绿灯禁行）：车头停在 0-3m（目标 2m）。

        控制上跟踪「安全停车速度曲线」
            v_t = sqrt(2·a·s)
        其中 s 是车头到目标停车点（停止线前 STOP_LINE_RANGE 米）的剩余
        距离。速度高于曲线就刹车，低于曲线就轻补油门，因此无论进入检测区
        时速度多大，都会沿曲线收敛到目标停车点，而不是冲过停止线。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        half_len = msg.main_vehicle.length * 0.5

        if self._stop_line_front_dist <= 0.0:
            # 停止线已在车后：不再为红灯急刹，按正常巡航通过路口
            return self._control_cruise(msg)
        d = self._stop_line_front_dist
        if not math.isfinite(d) and self._static is not None:
            d = (nearest_stop_line_dist(self._static, pos) - half_len)
        if not math.isfinite(d) or d <= 0.0:
            return self._control_cruise(msg)

        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        if self.scene_kind == SceneKind.HOLD_GAP:
            # 更新实测加速度，供下面的 |a|≤5 保护使用（只影响本场景）
            self._update_longitudinal_state(msg)

        s = max(d - self.cfg.STOP_LINE_RANGE, 0.0)
        if s <= 0.05:
            # 已到达目标停车点：全力保持，确保车头停在 0-3m 区间内。
            # 绿灯禁行还带速度到点时把刹车限到约 5m/s²（0.67 行程），
            # 避免最后一脚重刹让 |a| 超 5 丢掉加分；停稳后仍用满刹保持。
            vc.throttle = 0.0
            if (self.scene_kind == SceneKind.HOLD_GAP
                    and abs(msg.main_vehicle.speed) > 0.3):
                vc.brake = min(
                    1.0,
                    self.cfg.MAX_ACCEL / max(self.cfg.A_FULL_BRAKE, 1e-3))
            else:
                vc.brake = 1.0
            vc.steering = 0.0
            return vc

        v_profile = min(
            self.cfg.INTERSECTION_SPEED,
            math.sqrt(2.0 * self.cfg.LIGHT_APPROACH_DECEL * s),
        )
        v = msg.main_vehicle.speed
        if v > v_profile + 0.15:
            # 高于安全曲线：按速度差分级刹车（限幅保证 |a| 不超 5）
            vc.throttle = 0.0
            vc.brake = min(0.62, (v - v_profile) * 0.8)
            if (self.scene_kind == SceneKind.HOLD_GAP
                    and self._accel_f < -4.5):
                # 实测减速度已逼近 5：略松刹车，保住 |a|≤5 加分项
                vc.brake = max(0.0, vc.brake - 0.12)
        elif v < v_profile - 0.15:
            # 低于曲线：轻油门贴住曲线，避免停车点离停止线过远
            vc.throttle = min(0.4, (v_profile - v) * 0.5)
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = 0.0
        steer = steering_control(
            pos, yaw, v, msg.trajectory, self.cfg,
        )
        if self.scene_kind == SceneKind.HOLD_GAP:
            # 车身边缘贴近双黄线/实线时主动回正，避免压线
            steer = clamp(
                steer + self._green_line_bias(msg, pos, yaw), -1.0, 1.0)
        vc.steering = steer
        return vc

    # ==================== 通用 / 异形（斜列）泊车（移植自 controller1） ====================
    # 规则 2.23 异形/斜列车位：车位长轴与入口方向成明显夹角（既不是垂直
    # 也不是平行）。目标是车头对齐车位长轴（与邻车一致）倒车入位；若仍
    # 按垂直流程用入口方向当车头，车身会斜着停在车位里、蹭到邻车。
    #
    # 流程与规则 2.21 垂直泊车共用：
    #   APPROACH 沿车道直行到准备点 → 停稳
    #   ALIGN    车尾还差一点到第二辆车前缘时低速补进对齐
    #   SHIFT    挂倒挡并规划倒车曲线（直线→圆弧→直线，斜列末段沿长轴）
    #   REVERSE  后轴纯追踪低速倒入车位中心
    #   HOLD     速度、加速度为 0 保持 5s
    # 规划阶段对每条候选路径校核曲率、邻车间隙和黄实线余量，取最安全方案。

    # [场景] 泊车总入口 | 任务：识别垂直/异形/平行/斜坡车位并分派到对应流程
    def _control_park(self, msg: SimCarMsg) -> VehicleControl:
        """泊车入口：识别车位类型并分派到对应流程。"""
        if not self._prepare_park_target(msg):
            # 既没有车位、也没有终点：安全刹停等待
            vc = VehicleControl()
            vc.gear = GearMode.DRIVE
            vc.brake = 1.0
            return vc

        # 没有车位数据（只有终点）：沿推荐轨迹驶到终点，停稳后保持 5s。
        if self._park_slot is None:
            if self._park_phase == ParkPhase.HOLD:
                return self._park_hold(msg)
            pos = ego_pos(msg)
            if (self._park_target is not None
                    and distance_2d(pos, self._park_target)
                    <= self.cfg.STOP_REACH_DIST
                    and abs(msg.main_vehicle.speed) <= 0.10):
                return self._park_enter_hold(msg)
            return self._control_stop(msg)

        # 垂直车位（2.21）与异形/斜列车位（2.23）共用同一套流程：
        # 直线接近停止线 → 停稳挂倒挡 → 规划一条与邻车保留安全间隙的
        # 倒车曲线 → 停进车位中心 → 保持 5s；区别只在最终车头朝向
        # （垂直车位朝入口方向，斜列车位朝车位长轴）。
        if self._park_vertical or self._park_angled:
            return self._control_park_vertical(msg)
        # 斜坡泊车（2.24）走 controller6 的平行/斜坡专用流程。
        if self.scene_kind == SceneKind.SLOPE_PARK:
            return self._control_park_parallel(msg)
        # 平行车位（2.22）复用本文件的平行泊车实现，其余按垂直泊车兜底
        if self._park_parallel:
            return self._control_parallel_park(msg)
        return self._control_park_vertical(msg)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：选定车位并计算目标位姿、准备点与倒车方向
    def _prepare_park_target(self, msg: SimCarMsg) -> bool:
        """首次进入 PARK 时选定车位，计算目标位姿、准备点和倒车方向。"""
        if self._park_target is not None:
            return True

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        # 泊车几何与压线防护都要用到当前车道匹配，这里按最新位姿刷新
        self._lane_match = nearest_lane_match(pos, yaw, self._lanes)
        slots = [s for s in parking_slots(msg)
                 if math.hypot(s.pos_x - pos.x, s.pos_y - pos.y)
                 <= self.cfg.PARK_SLOT_MAX_DIST]
        if not slots:
            end = self._target_point(msg)
            if end is None:
                return False
            want_vertical = (
                self.scene_kind == SceneKind.VERTICAL_PARK
                or "垂直" in (msg.scene_status.sub_scene_name or ""))
            if want_vertical:
                # 平台上没有下发 PARKING_SLOT 时，仍必须按「车尾先入」
                # 倒车入库；不能直接朝终点前进，否则就是车头先进车位。
                # 用车位中心=终点、长轴=车位→车道方向，合成一个标准
                # 垂直车位（深 5.5m × 宽 2.5m）。
                dx, dy = end.x - pos.x, end.y - pos.y
                lat = -dx * math.sin(yaw) + dy * math.cos(yaw)
                side = -1.0 if lat > 0.0 else 1.0
                entry = (-math.sin(yaw) * side,
                         math.cos(yaw) * side)
                ori_z = -math.degrees(math.atan2(entry[1], entry[0]))
                virtual_slot = SimpleNamespace(
                    id=-1, pos_x=end.x, pos_y=end.y, pos_z=0.0,
                    length=5.5, width=2.5, ori_z=ori_z)
                self._park_slot = virtual_slot
                self._park_geometry(msg, virtual_slot)
                if self._park_vertical:
                    self._park_phase = ParkPhase.APPROACH
                    self._park_phase_start = msg.scene_status.used_time
                    print("[park-v] 未检测到车位数据：按终点合成垂直"
                          "车位，车尾先入倒车")
                    return True
                # 合成失败：清掉几何判定，退回终点停车
                self._park_slot = None
                self._park_angled = False
                self._park_parallel = False
            # 无车位信息：按终点直接停车兜底（至少满足「到点停车」）
            self._park_slot = None
            self._park_target = end
            self._park_staging = end
            self._park_turn_point = None
            self._park_nose = None
            self._park_reverse_in = False
            self._park_phase = ParkPhase.APPROACH
            self._park_phase_start = msg.scene_status.used_time
            print("[park] 未检测到停车位，按终点直接停车兜底")
            return True

        ref = msg.scene_status.end_point or self._target_point(msg) or pos
        print("[park] 候选车位: " + "; ".join(
            f"#{s.id}({s.pos_x:.1f},{s.pos_y:.1f})" for s in slots))
        slot = min(slots, key=lambda s: math.hypot(
            s.pos_x - ref.x, s.pos_y - ref.y))
        self._park_geometry(msg, slot)
        self._park_phase = ParkPhase.APPROACH
        self._park_phase_start = msg.scene_status.used_time
        print(f"[park] 选中车位 #{slot.id} 中心=({slot.pos_x:.2f},"
              f"{slot.pos_y:.2f}) 尺寸={slot.length:.1f}x{slot.width:.1f} "
              f"车道横向距离={self._park_lateral:.2f}m "
              f"{'倒车入库' if self._park_reverse_in else '前进入库'}")
        return True

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：解析车位长轴、入口方向与可用倒车空间
    def _park_geometry(self, msg: SimCarMsg, slot):
        """由车位位姿推导：入口方向、目标车头朝向、车道方向和准备点。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        center = (slot.pos_x, slot.pos_y)

        # 车道行驶方向 + 车位中心在参考线上的投影点 Q
        lane_dir = (cos_y, sin_y)
        qx = qy = None
        # 在「地图车道中心线」和「推荐轨迹」两种参考线里，取离车位中心
        # 最近（且 <25m）的投影。某些场景车位旁没有车道折线，最近的投影
        # 会落到很远的端点上，导致横向距离虚大、准备点错位、倒车不可行。
        best_proj = None
        if self._lane_match is not None:
            p = polyline_project(center, self._lane_match[0])
            if p is not None and p[4] < 25.0:
                best_proj = p
        if len(msg.trajectory) >= 2:
            traj_pts = [(p.x, p.y) for p in msg.trajectory]
            p = polyline_project(center, traj_pts)
            if p is not None and p[4] < 25.0 and (
                    best_proj is None or p[4] < best_proj[4]):
                best_proj = p
        if best_proj is not None and best_proj[4] <= 8.0:
            qx, qy = best_proj[0], best_proj[1]
            dx, dy = best_proj[5], best_proj[6]
            if dx * cos_y + dy * sin_y < 0.0:   # 与自车行驶方向同向
                dx, dy = -dx, -dy
            lane_dir = (dx, dy)
        else:
            # 车位旁边没有近处参考线（车道/轨迹在车位前方就结束了），
            # 投影会落到很远的位置，导致横向距离虚大、准备点错位。
            # 此时沿自车行驶方向外推一条虚拟车道线，取车位在线上垂足。
            s = ((center[0] - pos.x) * cos_y + (center[1] - pos.y) * sin_y)
            qx = pos.x + cos_y * s
            qy = pos.y + sin_y * s
            lane_dir = (cos_y, sin_y)

        # 入口方向 = 车位中心 → 自车车道，即车辆驶出车位的方向
        if qx is not None:
            ex, ey = qx - center[0], qy - center[1]
            lateral = math.hypot(ex, ey)
            if lateral > 1e-3:
                entry = (ex / lateral, ey / lateral)
            else:
                entry = (-sin_y, cos_y)
                lateral = 4.0
                qx = center[0] + entry[0] * lateral
                qy = center[1] + entry[1] * lateral
        else:
            # 没有可用车道：以车位中心指向自车位置的方向作为入口方向
            # （自车此时就在车位入口外的车道上）。车已在车位里时退回左侧
            # 法向并给一个固定的横向距离，保证准备点在车位外。
            ex, ey = pos.x - center[0], pos.y - center[1]
            lateral = math.hypot(ex, ey)
            if lateral > 1.0:
                entry = (ex / lateral, ey / lateral)
            else:
                entry = (-sin_y, cos_y)
                lateral = 4.0
            qx = center[0] + entry[0] * lateral
            qy = center[1] + entry[1] * lateral

        # 车位长轴（与自车 ori_z 同一套欧拉角约定）；车位尺寸能区分长
        # 短边时以长边为停车方向，避免 ori_z 表示宽度方向时判错。
        axis_yaw = -math.radians(slot.ori_z)
        axis = (math.cos(axis_yaw), math.sin(axis_yaw))
        if slot.length > 0.0 and slot.width > 0.0 and slot.width > slot.length:
            axis = (-axis[1], axis[0])
        along = axis[0] * entry[0] + axis[1] * entry[1]

        # ---- 规则 2.23 异形/斜列车位：专用流程 ----
        # 车位长轴与入口方向成明显夹角（约 15°~65°，既不是垂直也不是
        # 平行）。目标是车头对齐车位长轴（与邻车一致）倒车入位；若仍按
        # 垂直流程用入口方向当车头，车身会斜着停在车位里、蹭到邻车。
        self._park_angled = (0.40 <= abs(along) < 0.97 and lateral > 1.0)
        if self._park_angled:
            self._park_vertical = False
            self._park_parallel = False
            # 车头朝向：沿车位长轴，优先与邻车一致；无法识别邻车时取
            # 「指向车道」的一侧（倒车入位后车头朝车位外）。
            nb = self._park_neighbor_nose(msg, slot, axis)
            sign = nb if nb is not None else (
                1.0 if (axis[0] * entry[0] + axis[1] * entry[1]) >= 0.0
                else -1.0)
            nose = (axis[0] * sign, axis[1] * sign)

            half_len = msg.main_vehicle.length * 0.5
            far_edge = self._park_far_neighbor_edge(
                msg, center, lane_dir, entry, axis, slot)
            self._park_stage_edge = far_edge
            if far_edge is not None:
                staging_s = far_edge + half_len
            else:
                # 纵向准备点：车位半长 + 0.8m 余量。配合「圆弧先到车位口
                # 外、再直线倒入」的尾部直线，保证车身在进框前完全摆正。
                staging_s = half_len + max(1.0, slot.length * 0.5) + 0.8

            # 准备点横向位置：必须明显偏向「远离车位」一侧。斜列停放的
            # 邻车车头会伸进车道（实测车头角伸入本车道约 1.3m），若只偏
            # 0.45m，自车会卡在邻车车头角上（2.23 实测在距车位 5.7m 处
            # 停死）。取 3.0m，同时保证倒车圆弧（R=4.0）在车位口前摆正。
            stage_off = 3.0
            staging = Vector3(
                qx + lane_dir[0] * staging_s + entry[0] * stage_off,
                qy + lane_dir[1] * staging_s + entry[1] * stage_off, 0.0)

            self._park_slot = slot
            self._park_target = Vector3(center[0], center[1], 0.0)
            self._park_nose = nose
            self._park_axis = axis
            self._park_entry = entry
            self._park_lane_dir = lane_dir
            self._park_lateral = lateral
            self._park_staging = staging
            self._park_turn_point = None
            # 车头朝车位外（对着车道）→ 倒车入库；车头朝车位内 → 前进入库。
            self._park_reverse_in = (nose[0] * entry[0]
                                     + nose[1] * entry[1]) >= 0.0
            self._park_line_border, self._park_line_side = \
                self._select_park_border(pos, yaw)
            print(f"[park-a] 斜列车位: 横向={lateral:.2f}m "
                  f"Q=({qx:.2f},{qy:.2f}) "
                  f"车位ori={slot.ori_z:.1f}° "
                  f"长轴=({axis[0]:.2f},{axis[1]:.2f}) "
                  f"入口=({entry[0]:.2f},{entry[1]:.2f}) "
                  f"车头=({nose[0]:.2f},{nose[1]:.2f}) "
                  f"尺寸={slot.length:.1f}x{slot.width:.1f} "
                  f"准备点=({staging.x:.2f},{staging.y:.2f}) "
                  f"横向偏移={stage_off:.2f}m 对齐边={far_edge} "
                  f"{'倒车入库' if self._park_reverse_in else '前进入库'}")
            near = [ob for ob in msg.obstacles
                    if ob.type in VEHICLE_TYPES
                    and math.hypot(ob.pos_x - center[0],
                                   ob.pos_y - center[1]) < 12.0]
            print("[park-a] 邻车: " + "; ".join(
                f"{ob.type.name}({ob.pos_x:.1f},{ob.pos_y:.1f},"
                f"ori={ob.ori_z:.0f}°,L={ob.length:.1f},W={ob.width:.1f})"
                for ob in near[:8]))
            return

        # ---- 规则 2.21 垂直车道泊车：专用流程 ----
        # 车位长轴与入口方向平行（|along|≈1）且自车还在车道里 → 垂直车位。
        # 统一采用倒车入库：先沿车道驶过空位，车尾与空位前方第一辆车的
        # 车头平齐时停稳（停止线/准备点），再挂倒挡倒入两车中间。
        self._park_vertical = (abs(along) >= 0.5 and lateral > 1.2)
        if self._park_vertical:
            nose = (entry[0], entry[1])
            half_len = msg.main_vehicle.length * 0.5
            far_edge = self._park_far_neighbor_edge(
                msg, center, lane_dir, entry, axis, slot)
            self._park_stage_edge = far_edge
            if far_edge is not None:
                # 自车中心越过车位中心「第一辆车迎车侧边缘 + 半个车长」，
                # 停稳时车尾正好与该车车头平齐。
                staging_s = far_edge + half_len
            else:
                # 没有参考车：按最小转弯半径需要的纵向余量取准备点。
                staging_s = (max(lateral,
                                 half_len + self.cfg.PARK_STAGING_EXTRA)
                             + self.cfg.PARK_REVERSE_STRAIGHT_EXTRA)
            # 规则要求「车尾先行驶过停车位再倒车」：无论前方有没有
            # 参考车，准备点都要保证车尾越过车位沿车道方向的远边，
            # 否则倒车起点太靠前，需要大转角，车头容易扫到双黄线。
            lane_extent = slot.width
            if slot.length > 0.0 and slot.width > slot.length:
                lane_extent = slot.length
            min_staging_s = (
                0.5 * max(lane_extent, 2.0)
                + half_len
                + self.cfg.VERTICAL_PARK_STAGE_REAR_MARGIN
            )
            staging_s = max(staging_s, min_staging_s)
            # 准备点向车位一侧偏移一点（远离可能的黄色实线）。倒车时车头
            # 会向车道另一侧摆动，停在车道正中容易让车头扫到黄实线。
            # 偏移量同时受车道右边界约束，窄车道也不会因为靠右而压右边线。
            stage_off = self.cfg.PARK_VERTICAL_STAGE_OFFSET
            if self._lane_match is not None:
                lane_half = self._lane_match[1] * 0.5
                stage_off = min(
                    stage_off,
                    lane_half - msg.main_vehicle.width * 0.5
                    - self.cfg.LINE_MARGIN)
            stage_off = max(
                0.0,
                min(stage_off, lateral - msg.main_vehicle.width * 0.5
                    - self.cfg.LINE_MARGIN))
            staging = Vector3(
                qx + lane_dir[0] * staging_s - entry[0] * stage_off,
                qy + lane_dir[1] * staging_s - entry[1] * stage_off, 0.0)

            self._park_slot = slot
            self._park_target = Vector3(center[0], center[1], 0.0)
            self._park_nose = nose
            self._park_axis = axis
            self._park_entry = entry
            self._park_lane_dir = lane_dir
            self._park_lateral = lateral
            self._park_staging = staging
            self._park_turn_point = None
            self._park_reverse_in = True
            self._park_line_border, self._park_line_side = \
                self._select_park_border(pos, yaw)
            print(f"[park-v] 几何: 横向={lateral:.2f}m "
                  f"Q=({qx:.2f},{qy:.2f}) "
                  f"入口=({entry[0]:.2f},{entry[1]:.2f}) "
                  f"车位ori={slot.ori_z:.1f}° "
                  f"长轴=({axis[0]:.2f},{axis[1]:.2f}) "
                  f"准备点=({staging.x:.2f},{staging.y:.2f}) "
                  f"对齐边={self._park_stage_edge} "
                  f"车头={math.degrees(yaw):.1f}°")
            near = [ob for ob in msg.obstacles
                    if ob.type != ObstacleType.PARKING_SLOT
                    and math.hypot(ob.pos_x - center[0],
                                   ob.pos_y - center[1]) < 15.0]
            print("[park-v] 邻车: " + "; ".join(
                f"{ob.type.name}({ob.pos_x:.1f},{ob.pos_y:.1f})"
                for ob in near[:8]))
            # 诊断：车道宽度、参考轨迹端点、最近黄线点
            if self._lane_match is not None:
                print(f"[park-v] 车道宽={self._lane_match[1]:.2f}m "
                      f"顶点数={len(self._lane_match[0])}")
            traj = [(p.x, p.y) for p in msg.trajectory]
            if traj:
                tp = polyline_project(center, traj)
                tail = (f" 距车位最近={tp[4]:.2f}m@({tp[0]:.2f},{tp[1]:.2f})"
                        if tp is not None else "")
                print(f"[park-v] 轨迹{len(traj)}点 "
                      f"首=({traj[0][0]:.1f},{traj[0][1]:.1f}) "
                      f"末=({traj[-1][0]:.1f},{traj[-1][1]:.1f}){tail}")
            if self._middle_borders:
                mb = nearest_border_match(pos, yaw, self._middle_borders,
                                          max_dist=40.0)
                if mb is not None:
                    mpts, mi, mt, mside, _mbyaw = mb
                    bxp = mpts[mi][0] + (mpts[mi + 1][0] - mpts[mi][0]) * mt
                    byp = mpts[mi][1] + (mpts[mi + 1][1] - mpts[mi][1]) * mt
                    print(f"[park-v] 最近黄线点=({bxp:.2f},{byp:.2f}) "
                          f"距自车={math.hypot(bxp - pos.x, byp - pos.y):.2f}m "
                          f"自车侧={mside:.2f}")
            return

        # ---- 规则 2.22 / 2.24 平行（斜坡）车位：专用流程 ----
        # 车位长轴与入口方向近乎垂直（|along|≈0）→ 车位与车道平行。
        # 三个车位相邻、左右已停车，目标是驶进中间空位并与邻车摆正对齐。
        self._park_parallel = (abs(along) < 0.5 and lateral > 1.0)
        if self._park_parallel:
            half_len = msg.main_vehicle.length * 0.5
            far_edge = self._park_far_neighbor_edge(
                msg, center, lane_dir, entry, axis, slot)
            self._park_stage_edge = far_edge
            if far_edge is not None:
                staging_s = far_edge + half_len
            else:
                staging_s = half_len + max(1.0, slot.length * 0.5)
            # 起点保持在车道中心线上：离停放车辆更远，避免车头扫到前车。
            start_lat = lateral
            staging = Vector3(
                qx + lane_dir[0] * staging_s
                - entry[0] * (lateral - start_lat),
                qy + lane_dir[1] * staging_s
                - entry[1] * (lateral - start_lat), 0.0)

            self._park_slot = slot
            self._park_target = Vector3(center[0], center[1], 0.0)
            self._park_nose = lane_dir
            self._park_axis = axis
            self._park_entry = entry
            self._park_lane_dir = lane_dir
            self._park_lateral = lateral
            self._park_staging = staging
            self._park_turn_point = None
            self._park_reverse_in = True
            self._park_line_border, self._park_line_side = \
                self._select_park_border(pos, yaw)
            nbr = self._park_neighbor_nose(msg, slot, axis)
            print(f"[park-p] 平行车位: 横向={lateral:.2f}m "
                  f"Q=({qx:.2f},{qy:.2f}) "
                  f"车道方向=({lane_dir[0]:.2f},{lane_dir[1]:.2f}) "
                  f"车位ori={slot.ori_z:.1f}° "
                  f"尺寸={slot.length:.1f}x{slot.width:.1f} "
                  f"起点=({staging.x:.2f},{staging.y:.2f}) "
                  f"起点横向={start_lat:.2f}m "
                  f"对齐边={self._park_stage_edge} 邻车车头={nbr} "
                  f"车身俯仰=({msg.pose_gnss.ori_x:.1f},"
                  f"{msg.pose_gnss.ori_y:.1f})°")
            near = [ob for ob in msg.obstacles
                    if ob.type != ObstacleType.PARKING_SLOT
                    and math.hypot(ob.pos_x - center[0],
                                   ob.pos_y - center[1]) < 15.0]
            print("[park-p] 邻车: " + "; ".join(
                f"{ob.type.name}({ob.pos_x:.1f},{ob.pos_y:.1f},"
                f"ori={ob.ori_z:.0f}°,L={ob.length:.1f},W={ob.width:.1f})"
                for ob in near[:8]))
            return

        # 目标车头朝向（决定前进驶入还是倒车入库）：
        # 1) 优先与旁边车位里停着的车保持一致（「和旁边车一样」）；
        # 2) 垂直车位没有参考车辆时，默认车头朝车位内（车头在前、车尾在
        #    后），即从车道右转直接驶入；
        # 3) 自车已经正对车位入口时直接驶入；
        # 4) 平行/斜列车位车头顺车道方向，车尾摆入车位（倒车入库）。
        facing = abs(norm_angle(yaw - math.atan2(-entry[1], -entry[0])))
        neighbor_sign = None
        if abs(along) >= 0.5:
            neighbor_sign = self._park_neighbor_nose(msg, slot, axis)

        direct_forward = False
        if abs(along) >= 0.5 and neighbor_sign is not None:
            # 与旁边车辆车头朝向一致
            nose = (axis[0] * neighbor_sign, axis[1] * neighbor_sign)
            self._park_reverse_in = (nose[0] * -entry[0]
                                     + nose[1] * -entry[1]) <= 0.0
        elif abs(along) >= 0.5:
            # 垂直车位、无参考车辆：车头朝车位深处（车头在前）
            nose = (-entry[0], -entry[1])
            self._park_reverse_in = False
        elif facing < math.radians(50.0) and lateral > 1.0:
            # 自车已经正对车位入口：直接驶入
            nose = (-entry[0], -entry[1])
            self._park_reverse_in = False
            direct_forward = True
        else:
            # 平行/斜列车位：车头顺车道方向，车尾摆入车位
            nose = lane_dir
            self._park_reverse_in = True

        half_len = msg.main_vehicle.length * 0.5
        staging = None
        turn_point = None
        self._park_stage_edge = None
        if self._park_reverse_in:
            # 车位前方同排第一辆停放车（越过空位后遇到的第一辆车）面向
            # 自车一侧的边缘，也就是「第一辆车的车头」所在的位置。
            far_edge = self._park_far_neighbor_edge(
                msg, center, lane_dir, entry, axis, slot)
            if far_edge is not None:
                # 车尾与第一辆车车头平齐时再倒车：自车中心沿车道位于
                # 该边缘前方半个车长处，停稳后车尾正好与之平齐。
                staging_y = far_edge + half_len
                self._park_stage_edge = far_edge
            else:
                # 无参考车：垂直车位从 (L, L) 出发按 1/4 圆弧正好倒到
                # 车位中心，纵向越过量取 max(横向距离, 半车长+余量)。
                staging_y = (max(lateral,
                                 half_len + self.cfg.PARK_STAGING_EXTRA)
                             + self.cfg.PARK_REVERSE_STRAIGHT_EXTRA)
            staging = Vector3(qx + lane_dir[0] * staging_y,
                              qy + lane_dir[1] * staging_y, 0.0)
        elif not direct_forward:
            # 前进入库：先沿车道低速对位，侧后视镜与空位入口线平齐时
            # 再打方向。空位入口线在车道投影点 Q 后方「车位半宽」处，
            # 后视镜在车身中心前方 PARK_MIRROR_OFFSET，因此后视镜平齐
            # 时车身中心距 Q 为「车位半宽 + 后视镜偏移」。
            # 但垂直车位转弯半径有限：横向距离大时一把方向进不去，
            # 必须在后视镜平齐之前就开始转弯，两者取更早的位置。
            la = axis[0] * lane_dir[0] + axis[1] * lane_dir[1]
            la_perp = math.sqrt(max(0.0, 1.0 - la * la))
            slot_half_lane = 0.5 * (max(slot.length, 0.0) * abs(la)
                                    + max(slot.width, 0.0) * la_perp)
            mirror_back = slot_half_lane + self.cfg.PARK_MIRROR_OFFSET
            back = max(lateral, self.cfg.PARK_TURN_IN_MIN, mirror_back)
            turn_point = Vector3(qx - lane_dir[0] * back,
                                 qy - lane_dir[1] * back, 0.0)

        self._park_slot = slot
        self._park_target = Vector3(center[0], center[1], 0.0)
        self._park_nose = nose
        self._park_axis = axis
        self._park_entry = entry
        self._park_lane_dir = lane_dir
        self._park_lateral = lateral
        self._park_staging = staging
        self._park_turn_point = turn_point
        # 记录本次泊车需要避让的黄实线，以及自车在线哪一侧（保持这一侧）
        self._park_line_border, self._park_line_side = \
            self._select_park_border(pos, yaw)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：选择车位附近的禁压线参考边界
    def _select_park_border(self, pos: Vector3, yaw: float):
        """选择本次泊车需要守住的道路中线（黄实线）。

        优先用静态地图里的道路中线（LineType.MIDDLE_LINE）。没有中线数据
        时退而使用自车左侧的实线：右侧实线是道路边线，驶入车位时本来
        就要越过，不能拿来限制转向。

        返回 (折线, 安全侧符号) 或 (None, None)。安全侧符号 +1 表示自车
        在线的左侧，-1 表示在右侧。
        """
        if self._middle_borders:
            match = nearest_border_match(pos, yaw, self._middle_borders)
            if match is not None:
                side = 1.0 if match[3] >= 0.0 else -1.0
                self._store_park_line_seg(match, yaw)
                return match[0], side

        best = None
        for pts in self._solid_borders:
            match = nearest_border_match(pos, yaw, [pts])
            if match is None or match[3] >= 0.0:
                continue        # 只取自车左侧的实线（对向车道分界）
            if best is None or match[3] > best[1]:
                best = (pts, match[3], match)
        if best is None:
            return None, None
        self._store_park_line_seg(best[2], yaw)
        return best[0], -1.0

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：缓存泊车路径附近的实线段
    def _store_park_line_seg(self, match, yaw: float):
        """记录黄实线最近线段，方向统一到与自车航向同向。"""
        pts, i, _t, _side, _byaw = match
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        if dx * math.cos(yaw) + dy * math.sin(yaw) < 0.0:
            dx, dy = -dx, -dy
        self._park_line_seg = (ax, ay, dx, dy)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：车身边缘过近实线时降速/回正
    def _park_line_guard(self, msg: SimCarMsg, vc: VehicleControl):
        """泊车接近/驶入时守住黄实线：余量不足就把转向拉向安全侧。

        以进入泊车时自车所在的一侧为安全侧（黄实线在自车左侧时，安全侧
        在右）。车身按航向投影计算半宽，要求车身边缘距实线至少 LINE_MARGIN；
        不足时按缺口大小向远离实线的方向修正转向，缺口较大时同时减速。
        """
        if self._park_line_border is None or self._park_line_side is None:
            return
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        match = nearest_border_match(pos, yaw, [self._park_line_border])
        if match is None:
            return
        _pts, _i, _t, side, border_yaw = match
        room = self._park_line_side * side   # 自车中心到实线的安全侧余量
        hdg = abs(norm_angle(yaw - border_yaw))
        half_eff = (msg.main_vehicle.width * 0.5 * math.cos(hdg)
                    + msg.main_vehicle.length * 0.5 * math.sin(hdg))
        need = half_eff + self.cfg.LINE_MARGIN
        deficit = need - room
        if deficit <= 0.0:
            return

        span = max(self.cfg.PARK_LINE_GUARD_SPAN, 1e-3)
        push = min(1.0, deficit / span)
        # 安全侧在右侧（符号 -1）→ 向右打方向（steering 正方向）
        away = -self._park_line_side
        correction = away * (0.35 + 0.65 * push)
        if away > 0.0:
            vc.steering = max(vc.steering, correction)
        else:
            vc.steering = min(vc.steering, correction)
        # 已经贴线/越线：先减速，给转向留出回正时间
        if deficit > 0.5 * span:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, min(1.0, deficit * 1.2))

    @staticmethod
    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：估计邻车车头位置，用于准备点对齐
    def _park_neighbor_nose(msg: SimCarMsg, slot, axis):
        """参考相邻车位停放车辆的朝向，返回车头签名 +1/-1/None。

        相邻车位里的车与车位中心相距约一个车位宽度，取 10m 内的车辆；
        在车道里行驶/排队的车辆朝向与车位长轴近乎垂直，会被一致性过滤。
        没有可用参考（或正反票数相同）时返回 None，由默认规则决定朝向。
        """
        votes = 0.0
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            if math.hypot(ob.pos_x - slot.pos_x,
                          ob.pos_y - slot.pos_y) > 10.0:
                continue
            head = -math.radians(ob.ori_z)
            hx, hy = math.cos(head), math.sin(head)
            al = hx * axis[0] + hy * axis[1]
            if abs(al) < 0.8:
                continue
            votes += 1.0 if al > 0.0 else -1.0
        if abs(votes) < 0.5:
            return None
        return 1.0 if votes > 0.0 else -1.0

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：取远端邻车靠车位一侧的边缘
    def _park_far_neighbor_edge(self, msg: SimCarMsg, center, lane_dir,
                                entry, axis, slot):
        """目标车位前方、同排第一辆停放车的迎车侧边缘（其车头一侧）。

        倒车入库时自车先沿车道直行越过空位，直到车尾与这辆车的车头
        平齐，再挂倒挡倒进两车中间的车位。返回该边缘相对车位中心的
        纵向坐标（沿车道向前为正），没有参考车时返回 None。
        """
        la = axis[0] * lane_dir[0] + axis[1] * lane_dir[1]
        la_perp = math.sqrt(max(0.0, 1.0 - la * la))
        slot_half_lane = 0.5 * (max(slot.length, 0.0) * abs(la)
                                + max(slot.width, 0.0) * la_perp)
        best = None
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            dx = ob.pos_x - center[0]
            dy = ob.pos_y - center[1]
            if math.hypot(dx, dy) > self.cfg.PARK_NEIGHBOR_MAX_DIST:
                continue
            s = dx * lane_dir[0] + dy * lane_dir[1]
            if s <= 0.0:
                continue                      # 只在车位前方找
            row = dx * entry[0] + dy * entry[1]
            if abs(row) > 1.6:
                continue                      # 不同排 / 车道里的车
            head = -math.radians(ob.ori_z)
            hx, hy = math.cos(head), math.sin(head)
            if abs(hx * axis[0] + hy * axis[1]) < 0.8:
                continue                      # 不是停在车位里的车
            rel = math.atan2(hy, hx) - math.atan2(lane_dir[1], lane_dir[0])
            half = 0.5 * (max(ob.length, 0.0) * abs(math.cos(rel))
                          + max(ob.width, 0.0) * abs(math.sin(rel)))
            edge = s - half                    # 面向自车的一侧
            if edge <= slot_half_lane + 0.10:
                continue                      # 还在目标车位范围内
            if best is None or edge < best:
                best = edge
        return best

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：判断车尾是否已越过车位后沿
    def _park_rear_at_stage(self, msg: SimCarMsg, pos: Vector3,
                            yaw: float) -> bool:
        """车尾是否已与车位前方第一辆车的车头（迎车侧边缘）平齐。

        按车尾实际位置沿车道方向的投影判断，避免只看与准备点的距离时
        受横向偏差影响而错过对齐位置。提前 0.3m 触发，留出刹停距离。
        """
        if (self._park_stage_edge is None or self._park_lane_dir is None
                or self._park_target is None):
            return False
        half_len = msg.main_vehicle.length * 0.5
        rear_x = pos.x - math.cos(yaw) * half_len
        rear_y = pos.y - math.sin(yaw) * half_len
        lane = self._park_lane_dir
        rear_s = ((rear_x - self._park_target.x) * lane[0]
                  + (rear_y - self._park_target.y) * lane[1])
        return rear_s >= self._park_stage_edge - 0.30

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：对泊车踏板做幅值/斜率限幅
    def _park_vertical_limit(self, vc: VehicleControl,
                             speed: float) -> VehicleControl:
        """限制垂直泊车的油门/刹车幅值和每帧变化率，避免加速度超标。"""
        thr_max = self.cfg.PARK_VERTICAL_THROTTLE_MAX
        brake_max = self.cfg.PARK_VERTICAL_BRAKE_MAX
        if not self._park_angled:
            # 垂直泊车（2.21）全程匀速：油门/刹车再收紧到
            # 0.15 / 0.53（约 0.7 / 4.0m/s²），给 |a|≤5 加分项留余量，
            # 也抑制这个仿真「小油门就冲高」的单帧速度跳变。
            # 斜列车位（2.23）保持原参数不变。
            thr_max = min(thr_max, 0.15)
            brake_max = min(brake_max, 0.53)
        thr = max(0.0, min(thr_max, vc.throttle))
        # 行驶中限制刹车幅值；停稳后用 0.9 的刹车保持，避免满刹车的
        # 冲击被加速度检测误判（车辆静止时实际加速度仍为 0）。
        brk = max(0.0, min(0.9, vc.brake))
        if speed > 0.05:
            brk = min(brk, brake_max)
        step = self.cfg.PARK_VERTICAL_CMD_SLEW
        thr = max(self._park_prev_throttle - step,
                  min(self._park_prev_throttle + step, thr))
        brk = max(self._park_prev_brake - step,
                  min(self._park_prev_brake + step, brk))
        if not self._park_angled:
            # 垂直泊车（2.21）：起步前 0.4s 只给极小油门，避开这个
            # 仿真「第一脚油门响应极强」造成的加速度尖峰。
            self._park_cmd_frames += 1
            if self._park_cmd_frames <= 12:
                thr = min(thr, 0.03)
            if thr > 0.0:
                # 自适应油门上限定：从 0.004 起，实测加速度安全时缓慢
                # 放大，逼近上限时立即收缩。这个仿真「小油门响应很强」
                # 且非线性，固定 0.15 起步很容易出现 |a|>5。
                if (self._accel_f > 3.0 or self._a_raw > 4.5):
                    self._park_throttle_cap = max(
                        0.002, self._park_throttle_cap * 0.5)
                elif (self._accel_f < 2.0 and speed < 1.8
                      and self._park_throttle_cap < 0.15):
                    self._park_throttle_cap = min(
                        0.15,
                        self._park_throttle_cap * 1.08 + 0.001)
                thr = min(thr, self._park_throttle_cap)
            # 实测加速度保护放在斜率限幅之后：一旦实测 |a| 逼近 5，
            # 这一帧就必须立刻削减，不能被「每帧最多变化 0.06」拖住。
            if thr > 0.0:
                acc = max(self._accel_f, self._a_raw)
                if acc > 2.8:
                    thr = min(thr, max(0.0, (4.3 - acc) * 0.12))
            if brk > 0.0:
                dec = max(-self._accel_f, -self._a_raw)
                if dec > 2.8:
                    brk = min(brk, max(0.0, (4.3 - dec) * 0.30))
        self._park_prev_throttle = thr
        self._park_prev_brake = brk
        vc.throttle = thr
        vc.brake = brk
        return vc

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：接近→停稳→倒车入库→对齐→保持 5s
    def _control_park_vertical(self, msg: SimCarMsg) -> VehicleControl:
        """垂直/斜列泊车阶段分派。"""
        phase = self._park_phase
        used = msg.scene_status.used_time
        # 垂直泊车每次换向/换阶段都重新软起步，避免前进油门沿用到倒车
        if not self._park_angled and phase != self._park_last_phase:
            self._park_last_phase = phase
            self._park_throttle_cap = 0.004
            self._park_cmd_frames = 0
            self._park_rev_speed_f = None
        # 更新纵向加速度估计和评分遥测（原 _vp_* 流程里由
        # _update_longitudinal_state/_record_line_margin 完成）。
        self._update_longitudinal_state(msg)
        self._park_max_pos_accel = max(
            self._park_max_pos_accel, self._accel_f
        )
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._record_line_margin(msg, pos)
        if self._park_target is not None:
            self._last_end_distance = distance_2d(pos, self._park_target)
        min_clear, min_ob = self._parking_clearance(msg, pos, yaw)
        self._park_min_clearance = min(self._park_min_clearance, min_clear)
        self._park_min_obstacle = min(self._park_min_obstacle, min_ob)
        line_clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        self._park_min_left_clearance = min(
            self._park_min_left_clearance, line_clear
        )
        if phase == ParkPhase.APPROACH:
            vc = self._park_vertical_approach(msg, used)
            # 接近段仍守住左侧实线/道路中线，避免压线扣 20 分。
            self._park_line_guard(msg, vc)
            if not self._park_angled:
                self._park_vertical_line_guard(msg, vc)
            return vc
        if phase == ParkPhase.ALIGN:
            vc = self._park_vertical_align(msg, used)
            self._park_line_guard(msg, vc)
            if not self._park_angled:
                self._park_vertical_line_guard(msg, vc)
            return vc
        if phase == ParkPhase.SHIFT:
            return self._park_vertical_shift(msg, used)
        if phase == ParkPhase.REVERSE:
            return self._park_vertical_reverse(msg, used)
        if phase == ParkPhase.ADJUST:
            return self._park_vertical_adjust(msg, used)
        return self._park_hold(msg)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：沿车道低速驶到准备点并停稳
    def _park_vertical_approach(self, msg: SimCarMsg,
                                used: float) -> VehicleControl:
        """沿车道直行到准备点，按制动距离提前减速，停稳后进入 SHIFT。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE

        staging = self._park_staging
        lane = self._park_lane_dir
        if staging is None or lane is None:
            return self._park_enter_hold(msg)

        d_stage = distance_2d(pos, staging)
        ahead = ((staging.x - pos.x) * lane[0]
                 + (staging.y - pos.y) * lane[1])
        aligned = self._park_rear_at_stage(msg, pos, yaw)
        elapsed = used - self._park_phase_start
        # 「已越过车位中心」不等于「已到准备点」：垂直泊车时自车在车位
        # 侧方，车身中心沿车道方向略过车位中心是正常的。是否该停只由
        # 「距准备点/是否越过准备点」判断（stop_zone 里的 ahead<=0.05）。
        timeout = ((elapsed > self.cfg.PARK_VERTICAL_APPROACH_TIMEOUT
                    and d_stage < 0.8)
                   or elapsed > 25.0)
        stop_zone = (d_stage <= self.cfg.PARK_VERTICAL_STAGE_STOP_DIST
                     or (aligned and d_stage <= 0.80)
                     or (ahead <= 0.05 and d_stage <= 0.80)
                     or timeout
                     # 卡在准备点附近（被邻车/边界挡住或仿真低速停住）
                     # 超过 3s 也直接进入倒车，不能一直停在 APPROACH。
                     # 6s 后即使离准备点还远也强制按当前位置规划倒车，
                     # 避免车辆在车道里原地等到 200s 超时。
                     or (not self._park_angled and speed <= 0.05
                         and elapsed > 3.0
                         and (d_stage <= 4.0 or elapsed > 6.0)))

        if stop_zone:
            # 先刹停，再挂倒挡；不允许带着前进速度换向。
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return self._park_vertical_limit(vc, speed)
            if timeout and d_stage > 0.7:
                print(f"[park-v] 接近准备点超时（距 {d_stage:.2f}m），"
                      f"从当前位置停稳倒车")
            # 车尾还差一点到第二辆车前缘 → 先低速补进，精准对齐后倒车。
            short = -1.0
            if self._park_stage_edge is not None:
                half_len = msg.main_vehicle.length * 0.5
                rear_x = pos.x - math.cos(yaw) * half_len
                rear_y = pos.y - math.sin(yaw) * half_len
                rear_s = ((rear_x - self._park_target.x) * lane[0]
                          + (rear_y - self._park_target.y) * lane[1])
                short = self._park_stage_edge - rear_s
            if (self.cfg.PARK_VERTICAL_CREEP_TOL < short
                    <= self.cfg.PARK_VERTICAL_CREEP_MAX
                    and ahead > 0.05):
                self._park_phase = ParkPhase.ALIGN
                print(f"[park-v] 车尾距第二辆车前缘 {short:.2f}m，"
                      f"低速补进对齐")
            else:
                self._park_phase = ParkPhase.SHIFT
            self._park_phase_start = used
            self._park_shift_time = used
            print(f"[park-v] 到达停止线/准备点：距准备点 {d_stage:.2f}m，"
                  f"车尾对齐={'是' if aligned else '否'}，停稳挂倒挡")
            vc.gear = GearMode.DRIVE
            vc.throttle = 0.0
            vc.brake = 1.0
            return self._park_vertical_limit(vc, speed)

        # 越接近停止线目标车速越低：v = sqrt(2·a·s)。接近段不用通用
        # speed_control 的弱制动（它的前馈会让车贴着目标速度滑行），
        # 而用「超速即按误差比例制动」，保证在停止线前停准。
        remain = max(0.0, d_stage - 0.05)
        v_stop = math.sqrt(2.0 * self.cfg.PARK_VERTICAL_APPROACH_DECEL * remain)
        target_v = min(self.cfg.PARK_VERTICAL_APPROACH_SPEED,
                       max(0.35, v_stop))
        vc.throttle, vc.brake = self._park_vertical_speed(speed, target_v)
        vc.steering = self._park_vertical_approach_steer(
            pos, yaw, speed, staging, lane)
        return self._park_vertical_limit(vc, speed)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：接近段朝准备点转向
    def _park_vertical_approach_steer(self, pos: Vector3, yaw: float,
                                      speed: float, staging: Vector3,
                                      lane) -> float:
        """沿「经过准备点、与车道平行」的偏移线接近，避免到点时斜着停。

        直接瞄准准备点会让车头在到达时略朝车位一侧偏转（准备点相对
        车道中心有横向偏移），倒车起点姿态变差；沿偏移线跟踪则车到点
        时自然与车道平行。偏移线由准备点和车道方向确定。
        """
        dx = pos.x - staging.x
        dy = pos.y - staging.y
        along = dx * lane[0] + dy * lane[1]      # 自车在准备点后方为负
        px = staging.x + lane[0] * along
        py = staging.y + lane[1] * along
        ahead = max(0.0, -along)
        look = min(max(2.5, 0.8 * speed + 1.5), max(1.0, ahead))
        tx = px + lane[0] * look
        ty = py + lane[1] * look
        theta = math.atan2(ty - pos.y, tx - pos.x)
        err = norm_angle(theta - yaw)
        steering = math.degrees(-err) / 45.0 * self.cfg.STEERING_GAIN
        return max(-1.0, min(1.0, steering))

    @staticmethod
    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：按剩余距离生成接近速度曲线
    def _park_vertical_speed(speed: float,
                             target_v: float) -> tuple[float, float]:
        """垂直泊车低速段的 (throttle, brake)：超速时强制动，避免冲过停止线。"""
        err = target_v - speed
        if err > 0.05:
            return min(0.50, max(0.08, err * 0.5)), 0.0
        if err < -0.08:
            return 0.0, min(1.0, -err * 1.5)
        return 0.0, 0.0

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：低速补进，让车尾与第二辆车前缘对齐
    def _park_vertical_align(self, msg: SimCarMsg,
                             used: float) -> VehicleControl:
        """低速补进：车尾还差一点到第二辆车前缘时，向前微调对齐。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        staging = self._park_staging
        lane = self._park_lane_dir
        if (staging is None or lane is None or self._park_stage_edge is None
                or self._park_target is None):
            self._park_phase = ParkPhase.SHIFT
            self._park_phase_start = used
            self._park_shift_time = used
            vc.brake = 1.0
            return self._park_vertical_limit(vc, speed)

        half_len = msg.main_vehicle.length * 0.5
        rear_x = pos.x - math.cos(yaw) * half_len
        rear_y = pos.y - math.sin(yaw) * half_len
        rear_s = ((rear_x - self._park_target.x) * lane[0]
                  + (rear_y - self._park_target.y) * lane[1])
        short = self._park_stage_edge - rear_s
        elapsed = used - self._park_phase_start

        if short <= self.cfg.PARK_VERTICAL_CREEP_TOL:
            if speed > 0.05:
                vc.brake = 1.0
                return self._park_vertical_limit(vc, speed)
            print(f"[park-v] 车尾已与第二辆车前缘对齐"
                  f"（误差 {max(0.0, short):.2f}m），停稳挂倒挡")
            self._park_phase = ParkPhase.SHIFT
            self._park_phase_start = used
            self._park_shift_time = used
            vc.brake = 1.0
            return self._park_vertical_limit(vc, speed)

        if (short > self.cfg.PARK_VERTICAL_CREEP_MAX
                or elapsed > self.cfg.PARK_VERTICAL_CREEP_TIMEOUT):
            print(f"[park-v] 低速补进结束（剩余 {short:.2f}m），开始倒车")
            self._park_phase = ParkPhase.SHIFT
            self._park_phase_start = used
            self._park_shift_time = used
            vc.brake = 1.0
            return self._park_vertical_limit(vc, speed)

        target_v = min(self.cfg.PARK_VERTICAL_CREEP_SPEED,
                       max(0.12, short * 0.8))
        vc.throttle, vc.brake = self._park_vertical_speed(speed, target_v)
        vc.steering = self._park_vertical_approach_steer(
            pos, yaw, speed, staging, lane)
        return self._park_vertical_limit(vc, speed)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：停稳后挂 R 挡并等待起步
    def _park_vertical_shift(self, msg: SimCarMsg,
                             used: float) -> VehicleControl:
        """刹停后挂倒挡，并规划倒车曲线。"""
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        vc.throttle = 0.0
        vc.brake = 1.0
        vc.steering = 0.0
        speed = abs(msg.main_vehicle.speed)
        waited = used - self._park_shift_time
        # 正常要求完全停稳再挂倒挡；但如果仿真里低速残差一直降不到
        # 0.05，等 2s 后允许在 ≤0.15m/s 的极低速下开始倒车，避免永远
        # 卡在 SHIFT 不挂倒挡。
        if speed > 0.05 and not (waited > 2.0 and speed <= 0.15):
            return self._park_vertical_limit(vc, speed)
        if waited < self.cfg.PARK_VERTICAL_SHIFT_TIME:
            return self._park_vertical_limit(vc, speed)
        if not self._park_vertical_plan(msg):
            # 规划失败多半是没停到准备点：若准备点还在前方，回到接近
            # 阶段低速补进后再试，避免原地卡死直到场景超时。
            staging = self._park_staging
            lane = self._park_lane_dir
            ahead = 0.0
            if staging is not None and lane is not None:
                pos = ego_pos(msg)
                ahead = ((staging.x - pos.x) * lane[0]
                         + (staging.y - pos.y) * lane[1])
            if ahead > 0.3 and self._park_replan_tries < 3:
                self._park_replan_tries += 1
                print(f"[park-v] 倒车路径规划失败，准备点在前方 "
                      f"{ahead:.2f}m，回到接近阶段补进"
                      f"（第 {self._park_replan_tries} 次）")
                self._park_phase = ParkPhase.APPROACH
                self._park_phase_start = used
                return self._park_vertical_limit(vc, speed)
            # 垂直车位：规划失败且当前不在正确车位里时，先向前拉出
            # 换个起点再规划，而不是直接原地保持。
            if not self._park_angled:
                ok, why = self._park_vertical_pose_ok(msg)
                if (not ok and self._park_adjust_shuttles
                        < self.cfg.VERTICAL_PARK_ADJUST_MAX
                        and used < 160.0):
                    return self._park_vertical_begin_adjust(
                        msg, used, f"倒车路径规划失败（{why}）")
            print("[park-v] 倒车路径规划失败，原地保持")
            return self._park_enter_hold(msg)
        # 规划成功但路径会压双黄线：把准备点沿车道前移 0.6m 再试，
        # 换一个倒车起点，给车头外摆留出空间，避免扫过双黄线。
        if (not self._park_angled
                and self._park_plan_line_clear < 0.02
                and self._park_replan_tries < 2
                and self._park_adjust_shuttles == 0
                and self._park_staging is not None
                and self._park_lane_dir is not None):
            self._park_staging = Vector3(
                self._park_staging.x + self._park_lane_dir[0] * 0.6,
                self._park_staging.y + self._park_lane_dir[1] * 0.6, 0.0)
            if self._park_stage_edge is not None:
                self._park_stage_edge += 0.6
            self._park_replan_tries += 1
            print(f"[park-v] 规划路径距黄实线仅 "
                  f"{self._park_plan_line_clear:.2f}m（会压线），准备点"
                  f"前移 0.6m 重新接近（第 {self._park_replan_tries} 次）")
            self._park_phase = ParkPhase.APPROACH
            self._park_phase_start = used
            vc.throttle = 0.0
            vc.brake = 1.0
            return self._park_vertical_limit(vc, speed)
        self._park_replan_tries = 0
        self._park_phase = ParkPhase.REVERSE
        self._park_phase_start = used
        self._park_best_dist = float("inf")
        return self._park_vertical_reverse(msg, used)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：规划“直线→圆弧→直线”倒车路径
    def _park_vertical_plan(self, msg: SimCarMsg) -> bool:
        """从当前位姿规划倒车曲线，返回是否得到可用路径。

        优先按「直线→圆弧→直线」解析生成路径：车身先从当前位姿直行到
        圆弧起点，沿半径 R 转 90° 把车头从车道方向转到车位轴线方向，
        最后沿车位轴线直着倒入车位中心。圆弧曲率就是 1/R，只要 R 不小于
        车辆最小转弯半径，路径一定可跟踪。三次贝塞尔在「纵向余量大、
        横向余量小」时会被迫把曲率压到 0.7 以上（方向盘打满都跟不上），
        那样就会斜着蹭向邻车车位，因此只作为解析路径不可用时的兜底。
        """
        if self._park_target is None or self._park_nose is None:
            return False
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        p0 = (pos.x, pos.y)
        p3 = (self._park_target.x, self._park_target.y)
        span = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
        if span < 0.35:
            # 已经基本到位：给一条短直线，倒车控制会直接进入保持。
            pts = [p0, p3]
            self._park_path = pts
            self._park_path_len = path_arc_lengths(pts)
            self._park_vertical_clear = float("inf")
            self._park_vertical_curv = 0.0
            self._park_plan_line_clear = float("inf")
            self._park_v_arc = None
            self._park_v_rear_path = self._park_shift_rear_path(pts)
            self._park_v_rear_len = path_arc_lengths(self._park_v_rear_path)
            return True

        vehicles = self._park_vertical_neighbors(msg)
        print(f"[park-v] 自车尺寸 长={msg.main_vehicle.length:.2f} "
              f"宽={msg.main_vehicle.width:.2f}")
        if self._park_angled:
            # 斜列车位：圆弧先到车位口外，再沿车位长轴倒进中心。末段直线
            # 取 2.5m（实测 2.5m 时圆弧+末段直线可在车位口前摆正，且
            # 4.0~4.2m 半径下方程有解）。
            tail = 2.5
            goal_eff = Vector3(
                p3[0] + self._park_nose[0] * tail,
                p3[1] + self._park_nose[1] * tail, 0.0)
            best = self._park_vertical_arc_path(
                msg, pos, yaw, vehicles, goal=goal_eff, tail=tail)
        else:
            best = self._park_vertical_arc_path(msg, pos, yaw, vehicles)
        if best is None:
            best = self._park_vertical_bezier_path(msg, pos, yaw, vehicles)
        if best is None:
            return False
        (_key, pts, length, curv, clear, line_clear, slot_clear,
         feasible, tag, arc_info) = best
        self._park_path = pts
        self._park_path_len = path_arc_lengths(pts)
        self._park_vertical_clear = clear
        self._park_vertical_curv = curv
        self._park_plan_line_clear = line_clear
        self._park_v_arc = arc_info
        # 后轴轨迹 = 中心轨迹沿行进方向平移「中心到后轴距离」。仿真车是
        # 单车模型，后轴速度方向与车头一致，用它做纯追踪才能贴合规划路径。
        self._park_v_rear_path = self._park_shift_rear_path(pts)
        self._park_v_rear_len = path_arc_lengths(self._park_v_rear_path)
        line_txt = (f"{line_clear:.2f}m" if math.isfinite(line_clear)
                    else "无限远（无黄实线数据）")
        if feasible:
            print(f"[park-v] 倒车路径：{length:.1f}m，最大曲率 {curv:.3f}/m"
                  f"（约 {math.degrees(math.atan(self.cfg.PARK_WHEELBASE * curv)):.1f}°），"
                  f"邻车间隙 {clear:.2f}m，黄实线间隙 {line_txt}，"
                  f"车位侧线余量 {slot_clear:.2f}m，{tag}，"
                  f"起点=({pos.x:.2f},{pos.y:.2f},{math.degrees(yaw):.1f}°)")
        else:
            print(f"[park-v] 警告：没有同时满足曲率/间隙要求的路径，"
                  f"取最安全方案：邻车间隙 {clear:.2f}m，黄实线间隙 "
                  f"{line_txt}，车位侧线余量 {slot_clear:.2f}m"
                  f"（曲率 {curv:.3f}），{tag}，"
                  f"起点=({pos.x:.2f},{pos.y:.2f},{math.degrees(yaw):.1f}°)，低速倒车")
        return True

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：生成车尾参考轨迹点列
    def _park_shift_rear_path(self, pts):
        """把车辆中心路径沿行进方向平移「中心到后轴距离」，得到后轴轨迹。

        单车模型里后轴速度严格沿车头方向，中心点速度则带侧偏角；用后轴
        轨迹做纯追踪，才能让车身中心贴住规划曲线。
        """
        out = []
        n = len(pts)
        off = self.cfg.PARK_REAR_AXLE_OFFSET
        for i, (x, y) in enumerate(pts):
            j, k = max(0, i - 1), min(n - 1, i + 1)
            dx, dy = pts[k][0] - pts[j][0], pts[k][1] - pts[j][1]
            m = math.hypot(dx, dy)
            if m < 1e-9:
                out.append((x, y))
            else:
                out.append((x + dx / m * off, y + dy / m * off))
        return out

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：按最小转弯半径生成圆弧倒车路径
    def _park_vertical_arc_path(self, msg: SimCarMsg, pos: Vector3,
                                yaw: float, vehicles,
                                goal: Vector3 | None = None,
                                tail: float = 0.0):
        """解析法生成「直线→圆弧→直线」倒车路径。

        在车位坐标系（u 指向车道/车位开口，v 为车位横向，右手系）中：
            P0 + s0·e0 → 半径 R、转角 Δ 的圆弧 → 沿车位轴线直行 s1 到中心。
        e0/e1 分别是倒车起始/终止行进方向。对每个候选半径 R 解出 s0、s1，
        要求均为非负；这样圆弧曲率恰为 1/R，路径一定在车辆转弯能力内。

        goal/tail：斜列车位用。圆弧先到 goal（车位中心沿车头方向外移
        tail），再沿车位长轴倒 tail 距离进中心。这样能在车位口之前就把
        车身摆正，避免圆弧贴着邻车扫进车位（2.23 实测间隙 0.00m）。
        """
        target = self._park_target
        if goal is not None:
            cx, cy = goal.x, goal.y
        else:
            cx, cy = target.x, target.y
        ux, uy = self._park_nose
        nu = math.hypot(ux, uy)
        if nu < 1e-6:
            return None
        ux, uy = ux / nu, uy / nu
        vx, vy = -uy, ux                       # 车位横向（左法向）
        du = (pos.x - cx) * ux + (pos.y - cy) * uy
        dv = (pos.x - cx) * vx + (pos.y - cy) * vy
        # 倒车起始行进方向（车头反方向）投影到车位坐标系
        rx, ry = -math.cos(yaw), -math.sin(yaw)
        e0 = (rx * ux + ry * uy, rx * vx + ry * vy)
        ne = math.hypot(*e0)
        if ne < 1e-6:
            return None
        e0 = (e0[0] / ne, e0[1] / ne)
        e1 = (-1.0, 0.0)                       # 终点沿车位轴线倒入
        delta = norm_angle(math.atan2(e1[1], e1[0])
                           - math.atan2(e0[1], e0[0]))
        if not (math.radians(25.0) <= abs(delta) <= math.radians(155.0)):
            return None                        # 起始姿态不接近垂直，交给兜底
        sign = 1.0 if delta >= 0.0 else -1.0
        l0 = (-e0[1], e0[0])                   # 行进方向左法向
        ca, sa = math.cos(delta), math.sin(delta)
        ld = (l0[0] * ca - l0[1] * sa, l0[0] * sa + l0[1] * ca)
        det = e0[0] * e1[1] - e1[0] * e0[1]
        if abs(det) < 1e-6:
            return None

        curv_max = max(self.cfg.PARK_VERTICAL_MAX_CURV, 1e-6)
        r_min = max(2.8, 1.0 / curv_max)
        # 半径上限压到 4.2m：曲率不小于 0.24，倒车转向不用打到极限；
        # 同时保留足够长的末段直线（s1）在车位口把车身彻底摆正。
        r_max = min(4.2, max(r_min, max(du, -dv) + 0.4))
        if goal is not None:
            # 斜列车位（圆弧终点外移到车位口外）：几何关系与垂直车位不同，
            # 上式会把半径压到 2.8m（超出车辆实际最小转弯半径约 4m）。
            # 固定用可跟踪的 4.0~4.6m。
            r_min, r_max = 4.0, 4.6
        steps = max(1, int(round((r_max - r_min) / 0.15)))
        best = None
        for k in range(steps + 1):
            R = r_min + (r_max - r_min) * k / steps
            # 圆弧位移（在起点切向坐标系内，sign 处理顺/逆时针）
            adx = sign * R * (l0[0] - ld[0])
            ady = sign * R * (l0[1] - ld[1])
            Dx, Dy = -du - adx, -dv - ady
            # 解 s0·e0 + s1·e1 = D
            s0 = (Dx * e1[1] - e1[0] * Dy) / det
            s1 = (e0[0] * Dy - Dx * e0[1]) / det
            if s0 < -0.02 or s1 < -0.02:
                continue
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
                local.append((icx + bx * c - by * s,
                              icy + bx * s + by * c))
            p2 = local[-1]
            n1 = max(1, int(math.ceil(s1 / 0.10)))
            for i in range(1, n1 + 1):
                t = s1 * i / n1
                local.append((p2[0] + e1[0] * t, p2[1] + e1[1] * t))
            # 斜列车位：再沿车位长轴倒 tail 距离，从车位口外进到中心。
            if tail > 1e-6:
                n_t = max(1, int(math.ceil(tail / 0.10)))
                lx, ly = local[-1]
                for i in range(1, n_t + 1):
                    t = tail * i / n_t
                    local.append((lx + e1[0] * t, ly + e1[1] * t))
            pts = [(cx + ux * p[0] + vx * p[1],
                    cy + uy * p[0] + vy * p[1]) for p in local]
            length = sum(math.hypot(pts[i][0] - pts[i - 1][0],
                                    pts[i][1] - pts[i - 1][1])
                         for i in range(1, len(pts)))
            if length > self.cfg.PARK_MAX_PATH_DIST:
                continue
            curv = 1.0 / R
            clear = self._park_vertical_path_clearance(pts, vehicles, msg)
            line_clear = self._park_vertical_path_line_clearance(pts, msg)
            slot_clear = self._park_vertical_slot_clearance(pts, msg)
            feasible = (curv <= self.cfg.PARK_VERTICAL_MAX_CURV
                        and clear >= self.cfg.PARK_VERTICAL_MIN_CLEAR
                        and line_clear >= self.cfg.PARK_VERTICAL_LINE_CLEAR
                        and slot_clear >= 0.05)
            key = ((1 if feasible else 0),
                   min(clear, line_clear, slot_clear), clear,
                   line_clear, slot_clear, -curv)
            if best is None or key > best[0]:
                best = (key, pts, length, curv, clear, line_clear, slot_clear,
                        feasible, f"圆弧R={R:.2f}m s0={s0:.2f} s1={s1:.2f}",
                        (s0, abs(delta) * R, sign / R))
        return best

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：用 Bézier 曲线生成平滑倒车路径
    def _park_vertical_bezier_path(self, msg: SimCarMsg, pos: Vector3,
                                   yaw: float, vehicles):
        """三次贝塞尔兜底路径（解析圆弧路径不可用时）。"""
        p0 = (pos.x, pos.y)
        p3 = (self._park_target.x, self._park_target.y)
        span = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
        bx, by = -math.cos(yaw), -math.sin(yaw)      # 起点倒车方向
        ex, ey = -self._park_nose[0], -self._park_nose[1]  # 终点倒车方向
        # 末段直线：把「摆正车身」放在车位口之前完成，最后一段沿车位
        # 轴线直着倒进去（与邻车姿态一致），避免带着角度进框、蹭到邻车。
        tail = min(2.75, max(1.0, 0.35 * span))
        p3c = (p3[0] + self._park_nose[0] * tail,
               p3[1] + self._park_nose[1] * tail)
        tail_steps = max(1, int(math.ceil(tail / 0.10)))
        best = None
        # 控制点距离随跨度缩放：横向距离大时（车位离车道远）固定 2~3.6m
        # 的控制点会让曲线过紧、曲率超限，必须按 span 放大。
        scale = max(1.0, span / 8.0)
        d0_list = tuple(round(2.0 * scale * f, 2)
                        for f in (1.0, 1.2, 1.4, 1.6, 1.8))
        d3_list = tuple(round(1.6 * scale * f, 2)
                        for f in (1.0, 1.25, 1.5, 1.75, 2.0))
        for d0 in d0_list:
            for d3 in d3_list:
                p1 = (p0[0] + bx * d0, p0[1] + by * d0)
                p2 = (p3c[0] - ex * d3, p3c[1] - ey * d3)
                pts = cubic_bezier_path(p0, p1, p2, p3c, steps=64)
                for k in range(1, tail_steps + 1):
                    r = k / tail_steps
                    pts.append((p3c[0] + ex * tail * r,
                                p3c[1] + ey * tail * r))
                length = sum(math.hypot(pts[i][0] - pts[i - 1][0],
                                        pts[i][1] - pts[i - 1][1])
                             for i in range(1, len(pts)))
                if length > self.cfg.PARK_MAX_PATH_DIST:
                    continue
                curv = polyline_max_curvature(pts)
                clear = self._park_vertical_path_clearance(pts, vehicles, msg)
                line_clear = self._park_vertical_path_line_clearance(pts, msg)
                slot_clear = self._park_vertical_slot_clearance(pts, msg)
                feasible = (curv <= self.cfg.PARK_VERTICAL_MAX_CURV
                            and clear >= self.cfg.PARK_VERTICAL_MIN_CLEAR
                            and line_clear >= self.cfg.PARK_VERTICAL_LINE_CLEAR
                            and slot_clear >= 0.05)
                key = ((1 if feasible else 0),
                       min(clear, line_clear, slot_clear), clear,
                       line_clear, slot_clear, -curv)
                if best is None or key > best[0]:
                    best = (key, pts, length, curv, clear, line_clear,
                            slot_clear, feasible,
                            f"贝塞尔d0={d0:.1f} d3={d3:.1f}", None)
        return best

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：评估路径与车位线/邻车的余量
    def _park_vertical_slot_clearance(self, pts, msg: SimCarMsg) -> float:
        """路径上车身四角到目标车位两侧标线的最小余量（m）。

        只检查已经进入车位入口（越过车位口）的角点；负值表示车身压到
        车位侧线。用于保证入位过程中不压车位标线。
        """
        if (self._park_slot is None or self._park_target is None
                or self._park_entry is None):
            return float("inf")
        entry = self._park_entry
        target = self._park_target
        half_w = max(self._park_slot.width, 0.0) * 0.5
        half_l = max(self._park_slot.length, 0.0) * 0.5
        ego_half_len = msg.main_vehicle.length * 0.5
        ego_half_wid = msg.main_vehicle.width * 0.5
        best = float("inf")
        n = len(pts)
        for i, (x, y) in enumerate(pts):
            j, k = max(0, i - 1), min(n - 1, i + 1)
            hx, hy = pts[k][0] - pts[j][0], pts[k][1] - pts[j][1]
            norm = math.hypot(hx, hy)
            if norm < 1e-9:
                continue
            corners = rect_corners(x, y, hx / norm, hy / norm,
                                   ego_half_len, ego_half_wid)
            for cx, cy in corners:
                rx, ry = cx - target.x, cy - target.y
                depth = rx * entry[0] + ry * entry[1]   # + 朝车道，- 入车位
                if depth >= half_l - 0.02:
                    continue        # 还在车位口外，不检查侧线
                lat = -rx * entry[1] + ry * entry[0]
                best = min(best, half_w - abs(lat))
        return best

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：收集车位左右邻车障碍物
    def _park_vertical_neighbors(self, msg: SimCarMsg):
        """目标车位同一排的停放车辆（用于间隙校核）。"""
        out = []
        if self._park_target is None or self._park_axis is None:
            return out
        center = self._park_target
        axis = self._park_axis
        cos_tol = math.cos(math.radians(25.0))
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            if math.hypot(ob.pos_x - center.x,
                          ob.pos_y - center.y) > self.cfg.PARK_NEIGHBOR_MAX_DIST:
                continue
            head = -math.radians(ob.ori_z)
            hx, hy = math.cos(head), math.sin(head)
            if abs(hx * axis[0] + hy * axis[1]) < cos_tol:
                continue        # 车头与车位长轴不一致：不是同排停放车
            out.append(ob)
        return out

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：计算倒车路径与邻车的最小间隙
    def _park_vertical_path_clearance(self, pts, vehicles,
                                      msg: SimCarMsg) -> float:
        """采样检查整条路径上车身矩形与同排停放车的最小间隙（m）。"""
        half_len = msg.main_vehicle.length * 0.5
        half_wid = msg.main_vehicle.width * 0.5
        best = float("inf")
        n = len(pts)
        for i, (x, y) in enumerate(pts):
            j, k = max(0, i - 1), min(n - 1, i + 1)
            hx, hy = pts[k][0] - pts[j][0], pts[k][1] - pts[j][1]
            norm = math.hypot(hx, hy)
            if norm < 1e-9:
                continue
            hx, hy = hx / norm, hy / norm
            for ob in vehicles:
                head = -math.radians(ob.ori_z)
                d = rect_distance(
                    (x, y), (hx, hy), half_len, half_wid,
                    (ob.pos_x, ob.pos_y), (math.cos(head), math.sin(head)),
                    max(ob.length, 0.0) * 0.5, max(ob.width, 0.0) * 0.5)
                best = min(best, d)
        return best

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：计算车身四角到黄实线的余量点
    def _park_vertical_line_clearance_points(self, ref_pos: Vector3,
                                             ref_yaw: float,
                                             points) -> float:
        """一组车身点到黄实线安全侧的最小带符号距离（m）。

        正值为安全侧余量，负值表示该点已越过黄实线。黄实线按直线处理，
        方向统一到与参考航向同向；安全侧沿用进入泊车时记录的一侧。
        """
        if self._park_line_side is None and not self._middle_borders:
            return float("inf")

        # 收集所有需要避让的实线线段（双黄线会有两条），每段都按自车
        # 当前所在的一侧计算带符号余量，取最小值。
        segs = []
        if self._park_line_seg is not None:
            ax, ay, dx, dy = self._park_line_seg
            segs.append((ax, ay, dx, dy, self._park_line_side or 1.0))
        for border in self._middle_borders:
            match = nearest_border_match(ref_pos, ref_yaw, [border],
                                         max_dist=40.0)
            if match is None:
                continue
            pts, i, _t, ego_side, _byaw = match
            ax, ay = pts[i]
            dx = pts[i + 1][0] - ax
            dy = pts[i + 1][1] - ay
            if dx * math.cos(ref_yaw) + dy * math.sin(ref_yaw) < 0.0:
                dx, dy = -dx, -dy
            segs.append((ax, ay, dx, dy,
                         1.0 if ego_side >= 0.0 else -1.0))
        if not segs:
            return float("inf")

        best = float("inf")
        for px, py in points:
            for ax, ay, dx, dy, sign in segs:
                seg = math.hypot(dx, dy)
                if seg < 1e-9:
                    continue
                side = (-dy * (px - ax) + dx * (py - ay)) / seg
                best = min(best, sign * side)
        return best

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：沿整条路径校核压线余量
    def _park_vertical_path_line_clearance(self, pts, msg: SimCarMsg) -> float:
        """倒车路径上每个车身矩形与黄实线的最小安全间隙（m）。"""
        if self._park_line_border is None and not self._middle_borders:
            return float("inf")
        half_len = msg.main_vehicle.length * 0.5
        half_wid = msg.main_vehicle.width * 0.5
        ref_pos = ego_pos(msg)
        ref_yaw = ego_yaw_rad(msg)
        best = float("inf")
        n = len(pts)
        for i, (x, y) in enumerate(pts):
            j, k = max(0, i - 1), min(n - 1, i + 1)
            hx, hy = pts[k][0] - pts[j][0], pts[k][1] - pts[j][1]
            norm = math.hypot(hx, hy)
            if norm < 1e-9:
                continue
            corners = rect_corners(x, y, hx / norm, hy / norm,
                                   half_len, half_wid)
            best = min(best, self._park_vertical_line_clearance_points(
                ref_pos, ref_yaw, corners))
        return best

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：按位姿估算车身到实线的最小余量
    def _park_vertical_pose_line_clearance(self, msg: SimCarMsg,
                                            pos: Vector3,
                                            yaw: float) -> float:
        """当前车身矩形与黄实线的最小安全间隙（m）。"""
        corners = rect_corners(pos.x, pos.y, math.cos(yaw), math.sin(yaw),
                               msg.main_vehicle.length * 0.5,
                               msg.main_vehicle.width * 0.5)
        return self._park_vertical_line_clearance_points(pos, yaw, corners)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：倒车时监控车头与双黄线距离
    def _park_vertical_front_line_clearance(self, msg: SimCarMsg,
                                            pos: Vector3,
                                            yaw: float) -> float:
        """车头两个前角到双黄线的最小安全余量（m）。

        倒车入库时车尾向车位里摆，车头会向车道另一侧外摆；车头扫过
        双黄线是垂直泊车最常见的压线方式，所以单独看两个前角。
        """
        hx, hy = math.cos(yaw), math.sin(yaw)
        half_len = msg.main_vehicle.length * 0.5
        half_wid = msg.main_vehicle.width * 0.5
        corners = rect_corners(pos.x, pos.y, hx, hy, half_len, half_wid)
        front = [
            p for p in corners
            if (p[0] - pos.x) * hx + (p[1] - pos.y) * hy > 0.0
        ]
        return self._park_vertical_line_clearance_points(pos, yaw, front)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：按位姿估算与障碍物的最小余量
    def _park_vertical_pose_clearance(self, msg: SimCarMsg, pos: Vector3,
                                      yaw: float) -> float:
        """当前位姿与同排停放车的真实矩形间隙（m）。"""
        half_len = msg.main_vehicle.length * 0.5
        half_wid = msg.main_vehicle.width * 0.5
        hx, hy = math.cos(yaw), math.sin(yaw)
        best = float("inf")
        for ob in self._park_vertical_neighbors(msg):
            head = -math.radians(ob.ori_z)
            d = rect_distance(
                (pos.x, pos.y), (hx, hy), half_len, half_wid,
                (ob.pos_x, ob.pos_y), (math.cos(head), math.sin(head)),
                max(ob.length, 0.0) * 0.5, max(ob.width, 0.0) * 0.5)
            best = min(best, d)
        return best

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：后轴纯追踪倒车，末端蠕行并防碰撞
    def _park_vertical_reverse(self, msg: SimCarMsg,
                               used: float) -> VehicleControl:
        """沿规划曲线低速倒车，到位后进入 5s 保持。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        vc = VehicleControl()
        vc.gear = GearMode.REVERSE

        if used - self._park_phase_start > self.cfg.PARK_VERTICAL_TIMEOUT:
            ok, why = self._park_vertical_pose_ok(msg)
            if (not self._park_angled and not ok
                    and self._park_adjust_shuttles
                    < self.cfg.VERTICAL_PARK_ADJUST_MAX and used < 160.0):
                return self._park_vertical_begin_adjust(
                    msg, used, f"倒车超时（{why}）")
            print("[park-v] 倒车超时，原地保持")
            return self._park_enter_hold(msg)

        # 真实间隙防护：路径规划已保证 ≥0.18m，这里兜底防止跟踪误差/邻车
        # 移动造成触碰（规则按碰撞速度 5×v 扣分）。
        clear = self._park_vertical_pose_clearance(msg, pos, yaw)
        if clear < self.cfg.PARK_VERTICAL_STOP_CLEAR:
            if not self._park_vertical_blocked:
                self._park_vertical_blocked = True
                d_now = distance_2d(pos, self._park_target)
                print(f"[park-v] 与邻车间隙仅 {clear:.2f}m，立即刹停 "
                      f"pos=({pos.x:.2f},{pos.y:.2f}) "
                      f"yaw={math.degrees(yaw):.1f}° d={d_now:.2f}m")
                half_len = msg.main_vehicle.length * 0.5
                half_wid = msg.main_vehicle.width * 0.5
                hx, hy = math.cos(yaw), math.sin(yaw)
                for ob in self._park_vertical_neighbors(msg):
                    hd = -math.radians(ob.ori_z)
                    dd = rect_distance(
                        (pos.x, pos.y), (hx, hy), half_len, half_wid,
                        (ob.pos_x, ob.pos_y), (math.cos(hd), math.sin(hd)),
                        max(ob.length, 0.0) * 0.5, max(ob.width, 0.0) * 0.5)
                    print(f"[park-v]   vs {ob.type.name}"
                          f"({ob.pos_x:.1f},{ob.pos_y:.1f}) "
                          f"ori={ob.ori_z:.0f}° L={ob.length:.1f} "
                          f"W={ob.width:.1f} → {dd:.2f}m")
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            # 已经停稳但没进车位：不要原地卡死，开始揉库调整。
            if (not self._park_angled and speed <= 0.08
                    and self._park_adjust_shuttles
                    < self.cfg.VERTICAL_PARK_ADJUST_MAX and used < 160.0):
                ok, _why = self._park_vertical_pose_ok(msg)
                if ok:
                    return self._park_enter_hold(msg)
                return self._park_vertical_begin_adjust(
                    msg, used, f"邻车间隙 {clear:.2f}m")
            return self._park_vertical_limit(vc, speed)
        self._park_vertical_blocked = False

        # 倒车起步时车身本来就贴近另一侧的黄实线（本场景约 0.15m），
        # 规划器已对整条曲线校核过（最小约 0.90m）。运行时只做「即将压线」
        # 的兜底，阈值取 1/4 安全余量，否则一挂倒挡就刹停、永远倒不了车。
        line_clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        front_clear = self._park_vertical_front_line_clearance(
            msg, pos, yaw)
        # 倒车评分遥测：最高倒车速度、最小邻车间隙/中心距、最小黄线余量。
        self._park_max_reverse_speed = max(
            self._park_max_reverse_speed, speed
        )
        min_clear, min_ob = self._parking_clearance(msg, pos, yaw)
        self._park_min_clearance = min(self._park_min_clearance, min_clear)
        self._park_min_obstacle = min(self._park_min_obstacle, min_ob)
        self._park_min_left_clearance = min(
            self._park_min_left_clearance, line_clear
        )
        # 车头前角单独兜底：车尾往车位里摆时，车头最容易扫到双黄线。
        if front_clear < self.cfg.VERTICAL_PARK_FRONT_LINE_STOP:
            if not self._park_line_blocked:
                self._park_line_blocked = True
                print(f"[park-v] 车头距双黄线仅 {front_clear:.2f}m，"
                      f"立即刹停")
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            if (not self._park_angled and speed <= 0.08
                    and self._park_adjust_shuttles
                    < self.cfg.VERTICAL_PARK_ADJUST_MAX
                    and used < 160.0):
                ok, _why = self._park_vertical_pose_ok(msg)
                if ok:
                    return self._park_enter_hold(msg)
                return self._park_vertical_begin_adjust(
                    msg, used, f"车头黄线余量 {front_clear:.2f}m")
            return self._park_vertical_limit(vc, speed)
        if line_clear < 0.10:
            if not self._park_line_blocked:
                self._park_line_blocked = True
                print(f"[park-v] 车身距黄实线仅 {line_clear:.2f}m，立即刹停")
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            # 贴线停车后：若位姿已合格就保持，否则向前拉出揉库，
            # 换一个起点重新倒车，避免继续外摆扫过双黄线。
            if (not self._park_angled and speed <= 0.08
                    and self._park_adjust_shuttles
                    < self.cfg.VERTICAL_PARK_ADJUST_MAX and used < 160.0):
                ok, _why = self._park_vertical_pose_ok(msg)
                if ok:
                    return self._park_enter_hold(msg)
                return self._park_vertical_begin_adjust(
                    msg, used, f"黄线余量 {line_clear:.2f}m")
            return self._park_vertical_limit(vc, speed)
        self._park_line_blocked = False

        # 车位白线连续保护：车尾快越过车位深处的白线就提前刹停；
        # 车身在车位横向的投影已经压到侧白线（入口处斜着进）就停下
        # 揉库，避免「进去时压白线」。
        side_clear, rear_clear, near_slot = \
            self._park_vertical_slot_clearances(msg, pos, yaw)
        if near_slot:
            brake_dist = speed * speed / (2.0 * 3.5)
            if rear_clear <= 0.12 + brake_dist:
                vc.throttle = 0.0
                vc.brake = 1.0
                vc.steering = 0.0
                if speed <= 0.08:
                    ok, _why = self._park_vertical_pose_ok(msg)
                    if ok:
                        return self._park_enter_hold(msg)
                    if (not self._park_angled
                            and self._park_adjust_shuttles
                            < self.cfg.VERTICAL_PARK_ADJUST_MAX
                            and used < 160.0):
                        return self._park_vertical_begin_adjust(
                            msg, used,
                            f"车尾距后白线 {rear_clear:.2f}m")
                return self._park_vertical_limit(vc, speed)
            # 侧白线不做「行驶中直接刹停」：入场时车身还斜着，整车
            # 投影很容易被算成压侧线，一停就再也进不去。这里只保留
            # 遥测；最终是否压线由 _park_vertical_pose_ok 严格判定，
            # 不满足会揉库重倒。车尾深处的白线仍由上面的 rear_clear
            # 提前刹停保护。
            _ = side_clear

        # 用户要求：不强制停在正中央，车身完整进入车位、不压车位白线、
        # 航向基本摆正即可驻车。低速时一旦满足就不再往深处倒。
        if speed <= 0.10 and self._park_vertical_pose_ok(msg)[0]:
            return self._park_enter_hold(msg)

        d_target = distance_2d(pos, self._park_target)
        nose_yaw = math.atan2(self._park_nose[1], self._park_nose[0])
        heading_err = abs(norm_angle(yaw - nose_yaw))

        if (d_target <= self.cfg.PARK_VERTICAL_REACH_DIST
                and heading_err <= self.cfg.PARK_VERTICAL_ALIGN_TOL):
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return self._park_vertical_limit(vc, speed)
            ok, why = self._park_vertical_pose_ok(msg)
            print(f"[park-v] 已倒入车位中心：距中心 {d_target:.2f}m，"
                  f"航向误差 {math.degrees(heading_err):.1f}°，"
                  f"入位判定={'合格' if ok else why}")
            if (not self._park_angled and not ok
                    and self._park_adjust_shuttles
                    < self.cfg.VERTICAL_PARK_ADJUST_MAX and used < 160.0):
                return self._park_vertical_begin_adjust(msg, used, why)
            return self._park_enter_hold(msg)

        # 距离先减小后增大 → 已越过车位中心，停住检查后决定保持/揉库。
        if (self._park_best_dist <= 0.8
                and d_target > self._park_best_dist + 0.30):
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return self._park_vertical_limit(vc, speed)
            ok, why = self._park_vertical_pose_ok(msg)
            print(f"[park-v] 越过车位中心（最近 {self._park_best_dist:.2f}m），"
                  f"入位判定={'合格' if ok else why}")
            if (not self._park_angled and not ok
                    and self._park_adjust_shuttles
                    < self.cfg.VERTICAL_PARK_ADJUST_MAX and used < 160.0):
                return self._park_vertical_begin_adjust(msg, used, why)
            return self._park_enter_hold(msg)
        self._park_best_dist = min(self._park_best_dist, d_target)

        path = self._park_path
        if not path:
            return self._park_enter_hold(msg)
        # 用后轴轨迹跟踪：仿真车中心点的速度带侧偏角，直接按中心点跟踪
        # 会持续切到圆弧外侧；后轴点沿车头方向运动，才能贴合规划曲线。
        rear_path = self._park_v_rear_path or path
        rear_len = self._park_v_rear_len or self._park_path_len
        off = self.cfg.PARK_REAR_AXLE_OFFSET
        rear = (pos.x - math.cos(yaw) * off, pos.y - math.sin(yaw) * off)
        s, _ = closest_s_on_path(rear_path, rear_len,
                                 Vector3(rear[0], rear[1], 0.0))
        total = rear_len[-1]

        # 转向：倒车纯追踪。从后轴沿后轴轨迹取前方 look 米的追踪点，按
        #   δ = atan(2·L·sin(α) / look)
        # 计算前轮转角（α 为追踪点相对倒车行进方向的夹角）。纯追踪是
        # 位置反馈，出现偏移会自动多打/少打方向，不依赖仿真车转向比。
        look = min(2.0, max(1.0, 0.9 + 0.8 * speed))
        if s + look >= total:
            # 末段瞄准后轴轨迹终点（= 车位中心再向车位深处退后轴距），
            # 而不是车位中心本身，否则从后轴看目标点会落在身后。
            tx, ty = rear_path[-1]
        else:
            tx, ty = point_at_s(rear_path, rear_len, s + look)
        travel_yaw = yaw + math.pi
        theta = math.atan2(ty - rear[1], tx - rear[0])
        alpha = norm_angle(theta - travel_yaw)
        delta = math.atan2(2.0 * self.cfg.PARK_WHEELBASE * math.sin(alpha),
                           max(look, 0.5))
        steer_cmd = math.degrees(delta) / 45.0
        vc.steering = max(-1.0, min(1.0, steer_cmd))
        if (not self._park_angled
                and front_clear < self.cfg.VERTICAL_PARK_FRONT_LINE_WARN):
            # 车头前角外摆快贴近双黄线：按前角余量把方向回正，宁可先
            # 倒直线，也不要继续外摆压线；余量恢复后再沿规划曲线倒车。
            fade = clamp(
                (front_clear - self.cfg.VERTICAL_PARK_FRONT_LINE_STOP)
                / max(self.cfg.VERTICAL_PARK_FRONT_LINE_WARN
                      - self.cfg.VERTICAL_PARK_FRONT_LINE_STOP, 1e-3),
                0.0, 1.0,
            )
            vc.steering *= fade

        # 调试：每 0.5s 打印一次倒车跟踪状态，便于核对实际轨迹与规划偏差。
        if used - getattr(self, "_park_dbg_t", -9.0) >= 0.5:
            self._park_dbg_t = used
            print(f"[park-dbg] pos=({pos.x:.2f},{pos.y:.2f}) "
                  f"rear=({rear[0]:.2f},{rear[1]:.2f}) "
                  f"yaw={math.degrees(yaw):.0f}° v={speed:.2f} "
                  f"s={s:.2f}/{total:.2f} look={look:.2f} "
                  f"alpha={math.degrees(alpha):+.0f}° "
                  f"steer={vc.steering:+.2f} "
                  f"d={d_target:.2f} clear={clear:.2f}")

        if self._park_angled:
            # 斜列车位（2.23）保持原有的「按剩余距离递减」变速策略，
            # 不改动该场景行为。
            remaining = max(0.0, total - s)
            target_v = min(self.cfg.PARK_VERTICAL_REVERSE_SPEED,
                           max(0.22, remaining * 0.6))
            if d_target < 1.2:
                target_v = min(target_v, max(0.22, d_target * 0.5))
            if clear < self.cfg.PARK_VERTICAL_MIN_CLEAR:
                target_v = min(target_v, 0.35)
            if speed < target_v - 0.05:
                vc.throttle = min(0.18, max(0.06, (target_v - speed) * 0.5))
                vc.brake = 0.0
            elif speed > target_v + 0.10:
                vc.throttle = 0.0
                vc.brake = min(1.0, (speed - target_v) * 1.2)
            else:
                vc.throttle = 0.0
                vc.brake = 0.0
        else:
            # 垂直车位（2.21）匀速倒车：全程保持
            # PARK_VERTICAL_REVERSE_SPEED，不再按剩余距离递减
            # （规则只要求倒入车位后停稳，不要求中途变速）。
            # 目标速度恒定后，加速度只出现在起步和到点制动，稳定在
            # 5m/s² 以内；与邻车间隙过小时仍会自动降速。
            target_v = self.cfg.PARK_VERTICAL_REVERSE_SPEED
            if clear < self.cfg.PARK_VERTICAL_MIN_CLEAR:
                target_v = min(target_v, 0.30)
            # 车头前角离双黄线越近，倒车越慢，给转向回正留时间
            if front_clear < self.cfg.VERTICAL_PARK_FRONT_LINE_WARN:
                target_v = min(target_v, 0.20)
            if front_clear < 0.20:
                target_v = min(target_v, 0.12)
            elif line_clear < 0.20:
                target_v = min(target_v, 0.25)
            # 匀速速度环：先对实测速度做低通，再接小增益 P 控制。
            # 这个仿真「小油门 → 大加速度」且速度读数有跳变，直接
            # 用瞬时速度会出现 0↔0.7m/s 的来回摆，加速度也逼近 5。
            if self._park_rev_speed_f is None:
                self._park_rev_speed_f = speed
            else:
                self._park_rev_speed_f += 0.25 * (
                    speed - self._park_rev_speed_f)
            err = target_v - self._park_rev_speed_f
            if err > 0.05:
                vc.throttle = min(0.03, max(0.006, err * 0.06))
                vc.brake = 0.0
            elif err < -0.05:
                vc.throttle = 0.0
                vc.brake = min(0.30, -err * 0.5)
            else:
                # 死区内给极小油门抵消滚阻，保持匀速（比原来的
                # 0.015 更小，避免小油门在强响应仿真里冲高）。
                vc.throttle = 0.006
                vc.brake = 0.0
        return self._park_vertical_limit(vc, speed)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：批量计算多个候选位姿的车位内余量
    def _park_vertical_slot_clearances(self, msg: SimCarMsg,
                                       pos: Vector3, yaw: float):
        """当前车身相对车位白线框的 (侧线余量, 后线余量, 是否在车位附近)。

        正值表示在车位框内。侧线余量 = 车位半宽 - 车身在车位横向的
        投影半宽；后线余量 = 车尾到车位深处白线的距离。倒车过程中用
        这两个量提前刹停，避免车尾越过车位深处的白线或车身扫到侧白线。
        """
        slot = self._park_slot
        if slot is None:
            return float("inf"), float("inf"), False
        if self._park_nose is not None:
            axis = math.atan2(self._park_nose[1], self._park_nose[0])
        elif self._park_axis is not None:
            axis = math.atan2(self._park_axis[1], self._park_axis[0])
        else:
            return float("inf"), float("inf"), False
        half_l = max(getattr(slot, "length", 0.0) or 0.0, 0.0) * 0.5
        half_w = max(getattr(slot, "width", 0.0) or 0.0, 0.0) * 0.5
        if half_l <= 0.1 or half_w <= 0.1:
            return float("inf"), float("inf"), False
        c, s = math.cos(axis), math.sin(axis)
        half_len = msg.main_vehicle.length * 0.5
        half_wid = msg.main_vehicle.width * 0.5
        fx, fy = math.cos(yaw), math.sin(yaw)
        nx, ny = -fy, fx
        # 只检查“已经进入车位深度范围”的车身部分。车身还在车道里时，
        # 用整车的横向投影会误判成压侧白线，把车永远挡在车位外。
        local = [
            (-half_len, -half_wid), (-half_len, half_wid),
            (half_len, -half_wid), (half_len, half_wid),
            (-half_len, 0.0), (half_len, 0.0),
            (0.0, -half_wid), (0.0, half_wid),
            (0.0, 0.0),
        ]
        min_along = float("inf")
        lats: list[float] = []
        for al, la in local:
            px = pos.x + fx * al + nx * la
            py = pos.y + fy * al + ny * la
            rx, ry = px - slot.pos_x, py - slot.pos_y
            along_p = rx * c + ry * s
            lat_p = -rx * s + ry * c
            min_along = min(min_along, along_p)
            # 只有落在车位深度范围内的点才参与侧白线判断；入口线外
            # 是车道，车头/车身还在车道里时不能据此判“压侧线”。
            if -half_l - 0.20 <= along_p <= half_l + 0.05:
                lats.append(lat_p)
        # 车中心还没进车位（还在入口/车道里）时，只保留后白线保护，
        # 不做侧白线判断：此时车身斜着探入入口，整段车身投影会误判
        # 成压侧线，把车永远挡在车位外。侧线保护从车中心进入车位后
        # 才开始，最终姿态再由 _park_vertical_pose_ok 严格校验。
        rx0 = pos.x - slot.pos_x
        ry0 = pos.y - slot.pos_y
        center_along = rx0 * c + ry0 * s
        rear_clear = min_along + half_l
        if center_along > half_l - 0.20:
            return float("inf"), rear_clear, False
        # 车身在车位侧向的区间：如果整车都在车位某一侧（例如车还
        # 横在车道里、只把车尾探到入口附近），不算压侧白线。
        side_clear = float("inf")
        any_inside = False
        if lats:
            lo, hi = min(lats), max(lats)
            if not (lo > half_w or hi < -half_w):
                any_inside = True
                side_clear = half_w - max(abs(lo), abs(hi))
        rear_clear = min_along + half_l
        return side_clear, rear_clear, any_inside

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：检查位置/航向/压线是否满足入库成功条件
    def _park_vertical_pose_ok(self, msg: SimCarMsg) -> tuple[bool, str]:
        """判断车辆是否已经停进车位且不压车位白线。

        评分口径：倒车入库时车尾第一次越过车位最前面（入口）的线
        属于进入车位的必经过程，不算压线。因此：
          - 车位左右侧白线：车身四角必须留 0.03m 余量；
          - 车位深处（后）白线：不能越过；
          - 入口一侧：允许车身最多伸出 0.15m（首次压前口线不计）；
          - 车中心必须已进入车位长度范围；
          - 不压双黄线。
        不再检查居中距离和航向误差，进车位后不再反复调整。
        """
        if self._park_target is None:
            return True, "no_target"
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        d = distance_2d(pos, self._park_target)
        if self._park_nose is not None:
            axis = math.atan2(self._park_nose[1], self._park_nose[0])
        elif self._park_axis is not None:
            axis = math.atan2(self._park_axis[1], self._park_axis[0])
        else:
            axis = yaw
        hdg = min(abs(norm_angle(yaw - axis)),
                  abs(norm_angle(yaw - axis - math.pi)))
        # 航向不再作为失败条件：进车位后不再为了摆正反复揉库。
        slot = self._park_slot
        if slot is not None:
            half_l = max(getattr(slot, "length", 0.0) or 0.0, 0.0) * 0.5
            half_w = max(getattr(slot, "width", 0.0) or 0.0, 0.0) * 0.5
            if half_l > 0.1 and half_w > 0.1:
                ego_l = msg.main_vehicle.length * 0.5
                ego_w = msg.main_vehicle.width * 0.5
                c, s = math.cos(axis), math.sin(axis)
                cx0, cy0 = slot.pos_x, slot.pos_y
                c_along = ((pos.x - cx0) * c + (pos.y - cy0) * s)
                if abs(c_along) > half_l:
                    return False, "车身未进入车位"
                margin = self.cfg.VERTICAL_PARK_SLOT_MARGIN
                for al in (ego_l, -ego_l):
                    for la in (ego_w, -ego_w):
                        wx = pos.x + al * c - la * s
                        wy = pos.y + al * s + la * c
                        rx, ry = wx - cx0, wy - cy0
                        along = rx * c + ry * s
                        lat = -rx * s + ry * c
                        if abs(lat) > half_w - margin:
                            return False, "压车位侧白线"
                        if along < -half_l + margin:
                            return False, "压车位后白线"
                        # 入口一侧只允许极小伸出：车尾第一次越过入口线
                        # 不计压线，但最终停车必须整车在车位框内。
                        if (along
                                > half_l
                                + self.cfg.VERTICAL_PARK_ENTRY_OVERHANG):
                            return False, "车身未进入车位"
        line_clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        if line_clear < 0.05:
            return False, f"黄线余量 {line_clear:.2f}m"
        return True, f"d={d:.2f}m hdg={math.degrees(hdg):.1f}°"

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：进入车位内低速揉库精修
    def _park_vertical_begin_adjust(self, msg: SimCarMsg, used: float,
                                    why: str) -> VehicleControl:
        """开始一次揉库：先刹停，下一帧向前拉出后重新倒车。"""
        self._park_phase = ParkPhase.ADJUST
        self._park_phase_start = used
        self._park_adjust_shuttles += 1
        self._park_adjust_anchor = ego_pos(msg)
        print(f"[park-v] 未停在正确位置（{why}），开始第 "
              f"{self._park_adjust_shuttles} 次揉库：向前拉出后重新倒车")
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        vc.throttle = 0.0
        vc.brake = 1.0
        vc.steering = 0.0
        return self._park_vertical_limit(
            vc, abs(msg.main_vehicle.speed))

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：倒车中车角过近实线时刹停保护
    def _park_vertical_line_guard(self, msg: SimCarMsg,
                                  vc: VehicleControl) -> None:
        """垂直泊车前进/揉库时守住双黄线：余量不足先降速、再制动。"""
        if self._park_line_side is None and not self._middle_borders:
            return
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        if not math.isfinite(clear):
            return
        warn = max(0.20, self.cfg.PARK_VERTICAL_LINE_CLEAR)
        # 前进/揉库时保留速度用于打方向回正；断油制动会让车贴死在
        # 黄线边（实测在通道里以 0.05m/s 蠕动）。转向回正由
        # _park_line_guard 负责。
        if clear < warn:
            vc.throttle = min(vc.throttle, 0.30)
        if clear < 0.10:
            vc.throttle = min(vc.throttle, 0.15)
        if clear < 0.03:
            vc.throttle = min(vc.throttle, 0.08)
        if clear < 0.01:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, 0.6)

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：小幅前进/倒车修正车位内姿态
    def _park_vertical_adjust(self, msg: SimCarMsg,
                              used: float) -> VehicleControl:
        """揉库：沿车位轴线向前拉出一小段，再由 SHIFT 重新规划倒车。

        每次调整的拉出距离随次数略增大，给下一次倒车更大的调整空间；
        拉出过程中把车头摆回车位轴线方向，并守住双黄线。调整次数或
        时间用完仍不合格时，返回 HOLD 至少完成「停稳保持 5s」。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        if self._park_nose is None:
            self._park_phase = ParkPhase.SHIFT
            self._park_phase_start = used
            self._park_shift_time = used
            vc.brake = 1.0
            return self._park_vertical_limit(vc, speed)

        nose = (self._park_nose[0], self._park_nose[1])
        if self._park_target is not None:
            # 揉库拉出时主动左右打方向：瞄准车位中心轴线上前方 2m 的
            # 点，把横向偏差在拉出/倒回过程中消掉，最后才能停在正中央。
            s_proj = ((pos.x - self._park_target.x) * nose[0]
                      + (pos.y - self._park_target.y) * nose[1])
            aim_s = s_proj + 2.0
            ax = self._park_target.x + nose[0] * aim_s
            ay = self._park_target.y + nose[1] * aim_s
            theta = math.atan2(ay - pos.y, ax - pos.x)
            err = norm_angle(theta - yaw)
            vc.steering = clamp(
                math.degrees(-err) / 45.0 * self.cfg.STEERING_GAIN,
                -0.8, 0.8)
        else:
            nose_yaw = math.atan2(nose[1], nose[0])
            err = norm_angle(nose_yaw - yaw)
            vc.steering = clamp(
                math.degrees(-err) / 45.0 * self.cfg.STEERING_GAIN,
                -0.6, 0.6)
        # 拉出速度 0.30m/s，同样走小油门/小刹车限幅。
        vc.throttle, vc.brake = self._park_vertical_speed(speed, 0.30)
        # 拉出时也要向安全侧修正，避免揉库过程扫到双黄线。
        self._park_line_guard(msg, vc)
        self._park_vertical_line_guard(msg, vc)

        moved = (distance_2d(pos, self._park_adjust_anchor)
                 if self._park_adjust_anchor is not None else 0.0)
        pull = min(2.0, 0.9 + 0.35 * self._park_adjust_shuttles)
        elapsed = used - self._park_phase_start
        line_clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        done = (moved >= pull or elapsed > 5.0 or line_clear < 0.05)
        if done:
            self._park_phase = ParkPhase.SHIFT
            self._park_phase_start = used
            self._park_shift_time = used
            self._park_replan_tries = 0
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            print(f"[park-v] 揉库第 {self._park_adjust_shuttles} 次拉出 "
                  f"{moved:.2f}m，重新规划倒车")
        return self._park_vertical_limit(vc, speed)

    # ============================================================
    # 平行 / 斜坡泊车（规则 2.22 / 2.24，移植自 single_car_controller6）
    #
    # 流程：APPROACH 沿车道驶到「车尾与前方车辆车尾平齐」的准备点 → 停稳
    #       → SHIFT 挂倒挡并规划 S 形倒车路径 → REVERSE 后轴纯追踪倒入
    #       两车中间 → HOLD 速度/加速度为 0 保持 5s。
    # 路径由「圆弧-直线-反圆弧-直线」解析生成，曲率恒为 1/R，一定在车辆
    # 转向能力内；对每条候选路径校核与邻车的间隙，取最安全的一条。斜坡
    # 上保持阶段用刹车 + P 挡，防止溜车。
    # ============================================================

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：挂倒挡并锁存倒车起点时间
    def _park_start_reverse(self, msg: SimCarMsg):
        """从当前位姿规划倒车入库曲线（三次贝塞尔），进入 REVERSE 阶段。

        起点切线取车头反方向（倒车行进方向），终点切线取目标车头反方向，
        因此曲线两端姿态与车辆实际运动方向一致，路径结束位置正好是车位
        中心、车头朝向道路。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        p0 = (pos.x, pos.y)
        bx, by = -math.cos(yaw), -math.sin(yaw)
        p3 = (self._park_target.x, self._park_target.y)
        tx, ty = -self._park_nose[0], -self._park_nose[1]

        dist = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
        d0 = max(2.0, 0.55 * dist)
        d3 = max(1.2, 0.35 * dist)
        p1 = (p0[0] + bx * d0, p0[1] + by * d0)
        p2 = (p3[0] - tx * d3, p3[1] - ty * d3)
        path = cubic_bezier_path(p0, p1, p2, p3)

        self._park_path = path
        self._park_path_len = path_arc_lengths(path)
        self._park_phase = ParkPhase.REVERSE
        self._park_phase_start = msg.scene_status.used_time
        self._park_best_dist = float("inf")
        print(f"[park] 开始倒车入库：路径 {self._park_path_len[-1]:.1f}m，"
              f"目标=({p3[0]:.2f},{p3[1]:.2f})")

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：参考邻车停放深度与角度校准入库姿态
    def _park_neighbor_ref(self, msg: SimCarMsg):
        """参考相邻车位里停放车辆的平均深度、平均车头朝向和两车中点。

        只统计车位长轴方向基本一致（±20°）、位于左右邻位（沿车道方向
        偏开 1.2m 以上）的车辆，车道里行驶/排队的车会被排除。
        返回 (平均停放深度 m 或 None, 平均车头方向 (x, y) 或 None,
        两车中点横向偏移 m 或 None, 横向允许区间 (lo, hi) 或 None)。
        """
        if (self._park_slot is None or self._park_target is None
                or self._park_axis is None or self._park_lane_dir is None
                or self._park_nose is None):
            return None, None, None, None
        center = self._park_target
        axis = self._park_axis
        lane = self._park_lane_dir
        entry = self._park_entry
        depths: list[float] = []
        hx_sum = hy_sum = 0.0
        count = 0
        cos_tol = math.cos(math.radians(20.0))
        lane_yaw = math.atan2(lane[1], lane[0])
        left_side: list[tuple[float, float]] = []   # (沿车道坐标, 半宽)
        right_side: list[tuple[float, float]] = []
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            dx = ob.pos_x - center.x
            dy = ob.pos_y - center.y
            if math.hypot(dx, dy) > self.cfg.PARK_NEIGHBOR_MAX_DIST:
                continue
            lat = dx * lane[0] + dy * lane[1]
            if abs(lat) < 1.2:
                continue        # 正前方/本车位内，不是左右邻位
            if abs(dx * axis[0] + dy * axis[1]) > 4.0:
                continue        # 不同排
            head = -math.radians(ob.ori_z)
            hx, hy = math.cos(head), math.sin(head)
            if abs(hx * axis[0] + hy * axis[1]) < cos_tol:
                continue        # 朝向与车位不一致
            if hx * self._park_nose[0] + hy * self._park_nose[1] < 0.0:
                hx, hy = -hx, -hy     # 统一到与自车相同的车头方向
            hx_sum += hx
            hy_sum += hy
            count += 1
            if entry is not None:
                depths.append(dx * entry[0] + dy * entry[1])
            # 邻车沿车道方向占用的半宽（车头与车道夹角决定）
            rel = math.atan2(hy, hx) - lane_yaw
            half_ext = 0.5 * (max(ob.length, 0.0) * abs(math.cos(rel))
                              + max(ob.width, 0.0) * abs(math.sin(rel)))
            (left_side if lat > 0.0 else right_side).append((lat, half_ext))
        head_ref = None
        if count:
            norm = math.hypot(hx_sum, hy_sum)
            if norm > 1e-3:
                head_ref = (hx_sum / norm, hy_sum / norm)
        depth = None
        if depths:
            depths.sort()
            depth = depths[len(depths) // 2]

        # 停在两车中间：左右两侧各取最近的一辆车，目标横向坐标取两车
        # 中点，并限制在不与两车碰撞的区间内（按两车车身宽度计算）。
        lateral = None
        lat_range = None
        if left_side and right_side:
            hi_lat, hi_half = min(left_side)
            lo_lat, lo_half = max(right_side)
            rel_ego = math.atan2(self._park_nose[1], self._park_nose[0]) - lane_yaw
            ego = msg.main_vehicle
            ego_half = 0.5 * (max(ego.length, 0.0) * abs(math.cos(rel_ego))
                              + max(ego.width, 0.0) * abs(math.sin(rel_ego)))
            clear = self.cfg.PARK_NEIGHBOR_SIDE_CLEAR
            lo = lo_lat + lo_half + ego_half + clear
            hi = hi_lat - hi_half - ego_half - clear
            if lo <= hi:
                lateral = max(lo, min(hi, 0.5 * (lo_lat + hi_lat)))
                lat_range = (lo, hi)
        return depth, head_ref, lateral, lat_range

    # [场景] 斜坡泊车 | 任务：坡道准备点停稳→S 形倒车→大刹车 P 挡保持 5s
    def _control_park_parallel(self, msg: SimCarMsg) -> VehicleControl:
        """平行/斜坡泊车阶段分派。"""
        phase = self._park_phase
        used = msg.scene_status.used_time
        # 更新纵向加速度估计和评分遥测（斜率泊车与垂直泊车共用 _park_*）。
        self._update_longitudinal_state(msg)
        self._park_max_pos_accel = max(
            self._park_max_pos_accel, self._accel_f
        )
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._record_line_margin(msg, pos)
        if self._park_target is not None:
            self._last_end_distance = distance_2d(pos, self._park_target)
        min_clear, min_ob = self._parking_clearance(msg, pos, yaw)
        self._park_min_clearance = min(self._park_min_clearance, min_clear)
        self._park_min_obstacle = min(self._park_min_obstacle, min_ob)
        line_clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        self._park_min_left_clearance = min(
            self._park_min_left_clearance, line_clear
        )
        if phase == ParkPhase.APPROACH:
            vc = self._park_parallel_approach(msg, used)
            self._park_line_guard(msg, vc)
            return vc
        if phase == ParkPhase.SHIFT:
            return self._park_parallel_shift(msg, used)
        if phase == ParkPhase.REVERSE:
            return self._park_parallel_reverse(msg, used)
        return self._park_hold(msg)

    # [场景] 斜坡泊车 | 任务：对坡道踏板做幅值/斜率限幅
    def _park_parallel_limit(self, vc: VehicleControl,
                             speed: float) -> VehicleControl:
        """限制平行泊车的油门/刹车幅值和每帧变化率，避免加速度超标。"""
        thr = max(0.0, min(self.cfg.PARK_PARALLEL_THROTTLE_MAX, vc.throttle))
        brk = max(0.0, min(0.9, vc.brake))
        if speed > 0.05:
            brk = min(brk, self.cfg.PARK_PARALLEL_BRAKE_MAX)
        step = self.cfg.PARK_PARALLEL_CMD_SLEW
        thr = max(self._park_prev_throttle - step,
                  min(self._park_prev_throttle + step, thr))
        brk = max(self._park_prev_brake - step,
                  min(self._park_prev_brake + step, brk))
        self._park_prev_throttle = thr
        self._park_prev_brake = brk
        vc.throttle = thr
        vc.brake = brk
        return vc

    # [场景] 斜坡泊车 | 任务：沿坡道低速驶到准备点并停稳
    def _park_parallel_approach(self, msg: SimCarMsg,
                                used: float) -> VehicleControl:
        """沿车道驶到准备点（车尾与前方车辆车尾平齐），停稳后转倒车。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE

        staging = self._park_staging
        lane = self._park_lane_dir
        if staging is None or lane is None:
            return self._park_enter_hold(msg)

        d_stage = distance_2d(pos, staging)
        ahead = ((staging.x - pos.x) * lane[0]
                 + (staging.y - pos.y) * lane[1])
        aligned = self._park_rear_at_stage(msg, pos, yaw)
        elapsed = used - self._park_phase_start
        timeout = elapsed > self.cfg.PARK_PARALLEL_APPROACH_TIMEOUT
        stop_zone = (d_stage <= self.cfg.PARK_PARALLEL_STAGE_STOP_DIST
                     or (aligned and d_stage <= 0.80)
                     or (ahead <= 0.05 and d_stage <= 0.80)
                     or timeout)

        if stop_zone:
            # 先刹停，再挂倒挡；不允许带着前进速度换向。
            if speed > 0.08:
                vc.throttle = 0.0
                vc.brake = 1.0
                return self._park_parallel_limit(vc, speed)
            if timeout and d_stage > 0.7:
                print(f"[park-p] 接近准备点超时（距 {d_stage:.2f}m），"
                      f"从当前位置停稳倒车")
            self._park_phase = ParkPhase.SHIFT
            self._park_phase_start = used
            self._park_shift_time = used
            print(f"[park-p] 到达准备点：距准备点 {d_stage:.2f}m，"
                  f"车尾对齐={'是' if aligned else '否'}，停稳挂倒挡")
            vc.throttle = 0.0
            vc.brake = 1.0
            return self._park_parallel_limit(vc, speed)

        # 越接近准备点目标车速越低：v = sqrt(2·a·s)。
        remain = max(0.0, d_stage - 0.05)
        v_stop = math.sqrt(2.0 * self.cfg.PARK_PARALLEL_APPROACH_DECEL * remain)
        target_v = min(self.cfg.PARK_PARALLEL_APPROACH_SPEED,
                       max(0.30, v_stop))
        vc.throttle, vc.brake = self._park_vertical_speed(speed, target_v)
        vc.steering = self._park_vertical_approach_steer(
            pos, yaw, speed, staging, lane)
        return self._park_parallel_limit(vc, speed)

    # [场景] 斜坡泊车 | 任务：停稳挂倒挡并锁存倒车起点
    def _park_parallel_shift(self, msg: SimCarMsg,
                             used: float) -> VehicleControl:
        """刹停后挂倒挡，并规划 S 形倒车路径。"""
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        vc.throttle = 0.0
        vc.brake = 1.0
        vc.steering = 0.0
        speed = abs(msg.main_vehicle.speed)
        waited = used - self._park_shift_time
        if speed > 0.05 and not (waited > 2.0 and speed <= 0.15):
            return self._park_parallel_limit(vc, speed)
        if waited < self.cfg.PARK_PARALLEL_SHIFT_TIME:
            return self._park_parallel_limit(vc, speed)
        if not self._park_parallel_plan(msg):
            # 规划失败（多为车位/邻车数据不足）：退回通用倒车曲线，
            # 仍以后轴纯追踪倒车，尽量完成泊车。
            print("[park-p] S 形路径规划失败，退回通用倒车曲线")
            self._park_start_reverse(msg)
            if self._park_path:
                self._park_v_rear_path = \
                    self._park_shift_rear_path(self._park_path)
                self._park_v_rear_len = \
                    path_arc_lengths(self._park_v_rear_path)
            self._park_final_target = self._park_target
            self._park_final_yaw = math.atan2(self._park_nose[1],
                                              self._park_nose[0])
        self._park_phase = ParkPhase.REVERSE
        self._park_phase_start = used
        self._park_best_dist = float("inf")
        return self._park_parallel_reverse(msg, used)

    # [场景] 斜坡泊车 | 任务：生成斜坡平行车位倒车候选路径
    def _park_parallel_plan(self, msg: SimCarMsg) -> bool:
        """规划「圆弧-直线-反圆弧-直线」S 形倒车路径。

        直接对**后轴**规划：仿真车是单车模型，后轴沿车头方向运动，用它
        做纯追踪才不会因为车身中心的侧偏角而切到路径外侧。
        """
        if (self._park_target is None or self._park_nose is None
                or self._park_lane_dir is None):
            return False
        pos = ego_pos(msg)
        yaw0 = ego_yaw_rad(msg)
        lane = self._park_lane_dir
        entry = self._park_entry
        goal = Vector3(self._park_target.x, self._park_target.y, 0.0)

        # 与邻车停放深度对齐（沿入口方向微调，限幅）。
        depth, _head, _lat, _rng = self._park_neighbor_ref(msg)
        aligned_depth = 0.0
        if depth is not None and entry is not None:
            aligned_depth = max(-self.cfg.PARK_NEIGHBOR_DEPTH_LIMIT,
                                min(self.cfg.PARK_NEIGHBOR_DEPTH_LIMIT, depth))
            goal = Vector3(goal.x + entry[0] * aligned_depth,
                           goal.y + entry[1] * aligned_depth, 0.0)

        h0 = math.atan2(lane[1], lane[0])
        # 异形/斜列车位：终点车头朝向 = 车位长轴，而不是车道方向。
        hg = (math.atan2(self._park_nose[1], self._park_nose[0])
              if self._park_angled else h0)
        off = self.cfg.PARK_REAR_AXLE_OFFSET
        # 后轴起点/终点：车头方向后移「中心到后轴距离」。
        start_r = Vector3(pos.x - math.cos(yaw0) * off,
                          pos.y - math.sin(yaw0) * off, 0.0)
        goal_r = Vector3(goal.x - math.cos(hg) * off,
                         goal.y - math.sin(hg) * off, 0.0)
        vehicles = self._park_vertical_neighbors(msg)
        print(f"[park-p] 规划: 自车尺寸 长={msg.main_vehicle.length:.2f} "
              f"宽={msg.main_vehicle.width:.2f} "
              f"起点=({pos.x:.2f},{pos.y:.2f},{math.degrees(yaw0):.1f}°) "
              f"目标=({goal.x:.2f},{goal.y:.2f},{math.degrees(h0):.1f}°) "
              f"深度对齐={aligned_depth:+.2f}m "
              f"后轴起点=({start_r.x:.2f},{start_r.y:.2f}) "
              f"后轴终点=({goal_r.x:.2f},{goal_r.y:.2f})")

        # 第一段圆弧必须向车位一侧转：用小幅位移的横向分量确定旋向。
        probe = 0.20
        toward_best = -float("inf")
        sign = 1.0
        for s in (1.0, -1.0):
            h = h0 + s * probe / self.cfg.PARK_PARALLEL_R_MIN
            dx = -math.cos(h) * probe
            dy = -math.sin(h) * probe
            toward = dx * -entry[0] + dy * -entry[1]
            if toward > toward_best:
                toward_best = toward
                sign = s

        best = None
        delta = norm_angle(hg - h0)
        r_values = []
        r = self.cfg.PARK_PARALLEL_R_MIN
        while r <= self.cfg.PARK_PARALLEL_R_MAX + 1e-6:
            r_values.append(round(r, 2))
            r += 0.5
        if self._park_angled:
            # 斜列车位：圆弧半径必须不小于车辆实际最小转弯半径（约 4m），
            # 且第一段圆弧要转过「车位倾角」后还能回正。
            r_values = [v for v in r_values if v >= 4.0]
            a_lo = max(self.cfg.PARK_PARALLEL_MIN_ANGLE, abs(delta) + 0.10)
            a_hi = math.radians(115.0)
        else:
            a_lo, a_hi = (self.cfg.PARK_PARALLEL_MIN_ANGLE,
                          self.cfg.PARK_PARALLEL_MAX_ANGLE)
        for R in r_values:
            for i in range(15):
                theta = a_lo + (a_hi - a_lo) * i / 14.0
                theta2 = theta - delta * sign
                if theta2 < 0.08:
                    continue
                cand = self._park_parallel_s_path(
                    start_r, h0, goal_r, R, theta, sign,
                    hg=hg, theta2=theta2)
                if cand is None:
                    continue
                rear_pts, straight, tail = cand
                length = path_arc_lengths(rear_pts)[-1]
                if length > self.cfg.PARK_MAX_PATH_DIST:
                    continue
                # 车身中心轨迹 = 后轴轨迹向车头方向（-行进方向）平移。
                body_pts = self._park_parallel_body_path(rear_pts)
                curv = 1.0 / R
                clear = self._park_vertical_path_clearance(
                    body_pts, vehicles, msg)
                line_clear = self._park_vertical_path_line_clearance(
                    body_pts, msg)
                feasible = (curv <= self.cfg.PARK_PARALLEL_MAX_CURV
                            and clear >= self.cfg.PARK_PARALLEL_MIN_CLEAR
                            and line_clear >= self.cfg.PARK_VERTICAL_LINE_CLEAR)
                key = ((1 if feasible else 0), min(clear, line_clear),
                       clear, -length, -curv)
                if best is None or key > best[0]:
                    best = (key, rear_pts, body_pts, length, curv, clear,
                            line_clear, feasible, straight, tail, R,
                            math.degrees(theta))
        if best is None:
            return False

        (_key, rear_pts, body_pts, length, curv, clear, line_clear,
         feasible, straight, tail, R, deg) = best
        self._park_path = body_pts
        self._park_path_len = path_arc_lengths(body_pts)
        self._park_vertical_clear = clear
        self._park_vertical_curv = curv
        self._park_v_arc = None
        self._park_v_rear_path = rear_pts
        self._park_v_rear_len = path_arc_lengths(rear_pts)
        self._park_final_target = goal
        self._park_final_yaw = hg
        line_txt = (f"{line_clear:.2f}m" if math.isfinite(line_clear)
                    else "无限远（无黄实线数据）")
        tag = "可行" if feasible else "警告：间隙/曲率不满足，低速倒车"
        print(f"[park-p] 倒车路径：后轴 {length:.1f}m R={R:.1f}m "
              f"摆角={deg:.0f}° 中段直线={straight:.2f}m "
              f"末段直线={tail:.2f}m 最大曲率={curv:.3f}/m "
              f"邻车间隙={clear:.2f}m 黄实线间隙={line_txt} {tag}")
        return True

    @staticmethod
    # [场景] 斜坡泊车 | 任务：把后轴路径换算成车身参考轨迹
    def _park_parallel_body_path(rear_pts):
        """由后轴轨迹反推车身中心轨迹。

        倒车行进方向即路径切线方向，后轴在车身中心后方（行进方向前方）
        offset 处，因此车身中心 = 后轴点 - 切线方向 × offset。
        """
        out = []
        n = len(rear_pts)
        off = Config.PARK_REAR_AXLE_OFFSET
        for i, (x, y) in enumerate(rear_pts):
            j, k = max(0, i - 1), min(n - 1, i + 1)
            dx = rear_pts[k][0] - rear_pts[j][0]
            dy = rear_pts[k][1] - rear_pts[j][1]
            m = math.hypot(dx, dy)
            if m < 1e-9:
                out.append((x, y))
                continue
            out.append((x - dx / m * off, y - dy / m * off))
        return out

    # [场景] 斜坡泊车 | 任务：解析生成圆弧-直线-反圆弧-直线 S 形路径
    def _park_parallel_s_path(self, p0: Vector3, h0: float, goal: Vector3,
                              R: float, theta: float, sign: float,
                              hg: float | None = None,
                              theta2: float | None = None):
        """生成一条精确到达目标位姿的 S 形倒车路径。

        倒车行进方向为 -车头方向：先以曲率 sign/R 转 theta（向车位一侧）、
        沿当前方向倒直线 L、再以 -sign/R 回转 theta2、最后沿终点车头方向
        倒直线 S4 到目标点。给定 (R, theta, theta2) 解出唯一的 (L, S4)。

        平行车位时 hg=h0、theta2=theta（两段圆弧抵消，进出都与车道平行）；
        异形/斜列车位时 hg=车位长轴方向，theta2 = theta - Δ，Δ=hg-h0，
        两段圆弧净转 Δ，最终车身与车位线平行。
        返回 (路径点, L, S4) 或 None。
        """
        if hg is None:
            hg = h0
        if theta2 is None:
            theta2 = theta
        step = 0.10
        arc_len = R * theta
        n_arc = max(2, int(math.ceil(arc_len / step)))
        ds = arc_len / n_arc
        pts = [(p0.x, p0.y)]
        x, y, h = p0.x, p0.y, h0
        # 第一段圆弧（倒车）
        for _ in range(n_arc):
            x -= math.cos(h) * ds
            y -= math.sin(h) * ds
            h += sign * ds / R
            pts.append((x, y))
        p1 = (x, y)
        h1 = h
        # 第二段圆弧（反向，把车身摆到目标朝向），先只算相对位移
        arc_len2 = R * theta2
        n_arc2 = max(2, int(math.ceil(arc_len2 / step)))
        ds2 = arc_len2 / n_arc2
        x2, y2, h2 = x, y, h
        arc2 = []
        for _ in range(n_arc2):
            x2 -= math.cos(h2) * ds2
            y2 -= math.sin(h2) * ds2
            h2 -= sign * ds2 / R
            arc2.append((x2 - p1[0], y2 - p1[1]))
        a2 = arc2[-1]
        # 解两段直线长度：v1·L + v2·S4 = D
        v1 = (-math.cos(h1), -math.sin(h1))
        v2 = (-math.cos(hg), -math.sin(hg))
        Dx = goal.x - p0.x - ((p1[0] - p0.x) + a2[0])
        Dy = goal.y - p0.y - ((p1[1] - p0.y) + a2[1])
        det = v1[0] * v2[1] - v1[1] * v2[0]
        if abs(det) < 1e-6:
            return None
        L = (Dx * v2[1] - Dy * v2[0]) / det
        S4 = (v1[0] * Dy - v1[1] * Dx) / det
        if L < -0.05 or S4 < -0.05:
            return None
        L, S4 = max(0.0, L), max(0.0, S4)
        # 中段直线
        if L > 1e-6:
            n_l = max(1, int(math.ceil(L / step)))
            for i in range(1, n_l + 1):
                t = L * i / n_l
                pts.append((p1[0] + v1[0] * t, p1[1] + v1[1] * t))
        # 第二段圆弧（平移到中段直线终点）
        qx = p1[0] + v1[0] * L
        qy = p1[1] + v1[1] * L
        for ox, oy in arc2:
            pts.append((qx + ox, qy + oy))
        # 末段直线（沿车位长轴）
        tail0 = (qx + a2[0], qy + a2[1])
        if S4 > 1e-6:
            n_t = max(1, int(math.ceil(S4 / step)))
            for i in range(1, n_t + 1):
                t = S4 * i / n_t
                pts.append((tail0[0] + v2[0] * t,
                            tail0[1] + v2[1] * t))
        return pts, L, S4

    # [场景] 斜坡泊车 | 任务：坡道后轴纯追踪倒车，防溜车与碰撞
    def _park_parallel_reverse(self, msg: SimCarMsg,
                               used: float) -> VehicleControl:
        """沿 S 形路径低速倒车入位，到位后进入 5s 保持。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        vc = VehicleControl()
        vc.gear = GearMode.REVERSE
        goal = self._park_final_target or self._park_target
        if goal is None:
            return self._park_enter_hold(msg)

        if used - self._park_phase_start > self.cfg.PARK_PARALLEL_TIMEOUT:
            print("[park-p] 倒车超时，原地保持")
            return self._park_enter_hold(msg)

        # 真实间隙防护：路径规划已保证 ≥0.18m，这里兜底防止跟踪误差造成
        # 触碰（规则按碰撞速度 5×v 扣分）。
        clear = self._park_vertical_pose_clearance(msg, pos, yaw)
        # 倒车评分遥测：最高倒车速度、最小邻车间隙/中心距、最小黄线余量。
        self._park_max_reverse_speed = max(
            self._park_max_reverse_speed, speed
        )
        min_clear, min_ob = self._parking_clearance(msg, pos, yaw)
        self._park_min_clearance = min(self._park_min_clearance, min_clear)
        self._park_min_obstacle = min(self._park_min_obstacle, min_ob)
        self._park_min_left_clearance = min(
            self._park_min_left_clearance,
            self._park_vertical_pose_line_clearance(msg, pos, yaw),
        )
        if clear < self.cfg.PARK_PARALLEL_STOP_CLEAR:
            if not self._park_vertical_blocked:
                self._park_vertical_blocked = True
                print(f"[park-p] 与邻车间隙仅 {clear:.2f}m，立即刹停")
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            return self._park_parallel_limit(vc, speed)
        self._park_vertical_blocked = False

        d = distance_2d(pos, goal)
        goal_yaw = (self._park_final_yaw
                    if self._park_final_yaw is not None
                    else math.atan2(self._park_nose[1], self._park_nose[0]))
        heading_err = abs(norm_angle(yaw - goal_yaw))
        if (d <= self.cfg.PARK_PARALLEL_REACH_DIST
                and heading_err <= self.cfg.PARK_PARALLEL_ALIGN_TOL):
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return self._park_parallel_limit(vc, speed)
            print(f"[park-p] 已倒入车位：距目标 {d:.2f}m，"
                  f"航向误差 {math.degrees(heading_err):.1f}°")
            return self._park_enter_hold(msg)

        # 距离先减小后增大 → 已越过目标点，停住进入保持。
        if self._park_best_dist <= 0.8 and d > self._park_best_dist + 0.30:
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return self._park_parallel_limit(vc, speed)
            print(f"[park-p] 越过目标点（最近 {self._park_best_dist:.2f}m），"
                  f"停止倒车")
            return self._park_enter_hold(msg)
        self._park_best_dist = min(self._park_best_dist, d)

        path = self._park_path
        if not path:
            return self._park_enter_hold(msg)
        rear_path = self._park_v_rear_path or path
        rear_len = self._park_v_rear_len or self._park_path_len
        off = self.cfg.PARK_REAR_AXLE_OFFSET
        rear = (pos.x - math.cos(yaw) * off, pos.y - math.sin(yaw) * off)
        s, _ = closest_s_on_path(rear_path, rear_len,
                                 Vector3(rear[0], rear[1], 0.0))
        total = rear_len[-1]

        # 后轴纯追踪：δ = atan(2·L·sin(α) / look)
        look = min(1.6, max(0.9, 0.9 + 0.6 * speed))
        if s + look >= total:
            tx, ty = rear_path[-1]
        else:
            tx, ty = point_at_s(rear_path, rear_len, s + look)
        travel_yaw = yaw + math.pi
        theta = math.atan2(ty - rear[1], tx - rear[0])
        alpha = norm_angle(theta - travel_yaw)
        delta = math.atan2(2.0 * self.cfg.PARK_WHEELBASE * math.sin(alpha),
                           max(look, 0.5))
        steer_cmd = math.degrees(delta) / 45.0
        vc.steering = max(-1.0, min(1.0, steer_cmd))

        if used - getattr(self, "_park_p_dbg_t", -9.0) >= 0.5:
            self._park_p_dbg_t = used
            print(f"[park-p-dbg] pos=({pos.x:.2f},{pos.y:.2f}) "
                  f"yaw={math.degrees(yaw):.0f}° v={speed:.2f} "
                  f"s={s:.2f}/{total:.2f} d={d:.2f} clear={clear:.2f} "
                  f"steer={vc.steering:+.2f}")

        target_v = self.cfg.PARK_PARALLEL_REVERSE_SPEED
        if d < 2.0:
            target_v = min(target_v, max(0.16, d * 0.4))
        if clear < self.cfg.PARK_PARALLEL_MIN_CLEAR:
            target_v = min(target_v, 0.22)
        # 斜坡上重力会让车速持续漂移，速度环要更硬：低速时给足油门，
        # 超速立即加大刹车，避免车速冲到 1m/s 以上导致路径跟踪失稳。
        err = target_v - speed
        if err > 0.03:
            vc.throttle = min(0.45, max(0.10, 0.12 + err * 1.8))
            vc.brake = 0.0
        elif err < -0.02:
            vc.throttle = 0.0
            vc.brake = min(0.90, 0.10 + (-err) * 3.0)
        else:
            vc.throttle = 0.12
            vc.brake = 0.0
        return self._park_parallel_limit(vc, speed)

    # ============================================================
    # 平行车道泊车（规则 2.22，移植自 single_car_controller6）
    #
    # 流程：APPROACH 沿车道驶过空位到准备点（车位前端外侧）停稳 →
    #       REVERSE 后轴纯追踪沿「圆弧-直线-反圆弧-直线」S 形路径倒入
    #       两车中间 → HOLD 速度/加速度为 0 保持 5s。平地无溜车，
    #       倒车速度更低、末段车头与车道平行。
    # ============================================================

    # [场景] 平行车道泊车 | 任务：接近准备点→后轴 S 形倒车入位→保持 5s
    def _control_park_lane(self, msg: SimCarMsg) -> VehicleControl:
        """平行车道泊车专用控制。

        规则 2.22：平地、车位与车道平行，两侧已停车，目标是倒入中间
        空位并保持 5s。流程：沿车道驶过空位到准备点停稳 → 后轴 S 形
        倒车入位（车头与车道平行）→ 保持 5s。
        """
        # 本流程不经过 _prepare_park_target，每帧按最新位姿刷新车道匹配。
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._lane_match = nearest_lane_match(pos, yaw, self._lanes)
        # 更新纵向加速度估计和评分遥测（与垂直/斜坡泊车共用 _park_*）。
        self._update_longitudinal_state(msg)
        self._park_max_pos_accel = max(
            self._park_max_pos_accel, self._accel_f
        )
        self._record_line_margin(msg, pos)
        if self._park_target is not None:
            self._last_end_distance = distance_2d(pos, self._park_target)
        min_clear, min_ob = self._parking_clearance(msg, pos, yaw)
        self._park_min_clearance = min(self._park_min_clearance, min_clear)
        self._park_min_obstacle = min(self._park_min_obstacle, min_ob)
        line_clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        self._park_min_left_clearance = min(
            self._park_min_left_clearance, line_clear
        )
        if self._park_lane_phase is None:
            if not self._park_lane_geometry(msg):
                vc = VehicleControl()
                vc.gear = GearMode.DRIVE
                vc.brake = 1.0
                return vc
        if self._park_lane_phase == "APPROACH":
            return self._park_lane_approach(msg)
        if self._park_lane_phase == "REVERSE":
            return self._park_lane_reverse(msg)
        return self._park_hold(msg)

    # [场景] 平行车道泊车 | 任务：解析平行车位长轴、入口方向与倒车起点
    def _park_lane_geometry(self, msg: SimCarMsg) -> bool:
        """选定空车位，计算目标位姿与准备点（车道上的车位前端外侧）。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        slots = [s for s in parking_slots(msg)
                 if math.hypot(s.pos_x - pos.x, s.pos_y - pos.y)
                 <= self.cfg.PARK_SLOT_MAX_DIST]
        if not slots:
            print("[park-l] 未检测到车位")
            return False
        ref = msg.scene_status.end_point or self._target_point(msg) or pos
        slot = min(slots, key=lambda s: math.hypot(
            s.pos_x - ref.x, s.pos_y - ref.y))
        center = (slot.pos_x, slot.pos_y)

        # 车道方向 = 自车行驶方向；车位中心投影到车道得到 Q。
        lane = (math.cos(yaw), math.sin(yaw))
        qx = qy = None
        if self._lane_match is not None:
            p = polyline_project(center, self._lane_match[0])
            if p is not None and p[4] < 25.0:
                qx, qy = p[0], p[1]
                dx, dy = p[5], p[6]
                if dx * math.cos(yaw) + dy * math.sin(yaw) < 0.0:
                    dx, dy = -dx, -dy
                lane = (dx, dy)
        if qx is None:
            # 车道折线太短/投影落到端点外：沿自车行驶方向外推一条线与
            # 车位中心求垂足，避免横向距离被固定值（4m）放大。
            s = ((center[0] - pos.x) * lane[0]
                 + (center[1] - pos.y) * lane[1])
            qx, qy = pos.x + lane[0] * s, pos.y + lane[1] * s

        ex, ey = qx - center[0], qy - center[1]
        lateral = math.hypot(ex, ey)
        if lateral > 1e-3:
            entry = (ex / lateral, ey / lateral)
        else:
            entry = (-lane[1], lane[0])
            lateral = 4.0
            qx, qy = center[0] + entry[0] * lateral, \
                center[1] + entry[1] * lateral

        # 准备点：越过车位中心 7.65m（车位半长+半车长+2.5m），并偏向车位
        # 一侧到车道西边界内（约 0.46m），把横向距离压到约 3m——平行泊车
        # 的 S 形圆弧需要这个横向/纵向比例才有解。
        half_len = msg.main_vehicle.length * 0.5
        half_wid = msg.main_vehicle.width * 0.5
        staging_s = (half_len + max(1.0, slot.length * 0.5) + 2.5)
        stage_off = 0.45
        if self._lane_match is not None:
            stage_off = min(
                stage_off,
                max(0.0, self._lane_match[1] * 0.5 - half_wid
                    - self.cfg.LINE_MARGIN))
        staging = Vector3(
            qx + lane[0] * staging_s - entry[0] * stage_off,
            qy + lane[1] * staging_s - entry[1] * stage_off, 0.0)

        self._park_slot = slot
        self._park_target = Vector3(center[0], center[1], 0.0)
        self._park_nose = lane
        self._park_axis = lane   # 平行车位长轴 = 车道方向（邻车校核用）
        self._park_entry = entry
        self._park_lane_dir = lane
        self._park_lateral = lateral
        self._park_staging = staging
        self._park_reverse_in = True
        self._park_final_target = self._park_target
        self._park_final_yaw = math.atan2(lane[1], lane[0])
        self._park_line_border, self._park_line_side = \
            self._select_park_border(pos, yaw)
        self._park_lane_phase = "APPROACH"
        self._park_lane_start = msg.scene_status.used_time
        self._park_lane_best = float("inf")
        print(f"[park-l] 平行车道车位: 中心=({center[0]:.2f},"
              f"{center[1]:.2f}) 尺寸={slot.length:.1f}x{slot.width:.1f} "
              f"ori={slot.ori_z:.1f}° 横向距离={lateral:.2f}m "
              f"准备点=({staging.x:.2f},{staging.y:.2f}) "
              f"车道方向=({lane[0]:.2f},{lane[1]:.2f})")
        near = [ob for ob in msg.obstacles
                if ob.type != ObstacleType.PARKING_SLOT
                and math.hypot(ob.pos_x - center[0],
                               ob.pos_y - center[1]) < 15.0]
        print("[park-l] 邻车/障碍: " + "; ".join(
            f"{ob.type.name}({ob.pos_x:.1f},{ob.pos_y:.1f},"
            f"ori={ob.ori_z:.0f}°,L={ob.length:.1f},W={ob.width:.1f})"
            for ob in near[:10]))
        return True

    # [场景] 平行车道泊车 | 任务：沿车道低速驶到空位前方准备点
    def _park_lane_approach(self, msg: SimCarMsg) -> VehicleControl:
        """沿车道低速驶到准备点，停稳后规划并开始倒车。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        used = msg.scene_status.used_time
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        staging = self._park_staging
        if staging is None:
            self._park_lane_phase = "HOLD"
            return self._park_hold(msg)

        d = distance_2d(pos, staging)
        timed_out = used - self._park_lane_start > 30.0
        if d <= 0.25 or timed_out:
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return vc
            if timed_out and d > 0.25:
                print(f"[park-l] 接近超时（距准备点 {d:.2f}m），就地倒车")
            print(f"[park-l] 到达准备点（{d:.2f}m），停稳挂倒挡")
            if not self._park_lane_plan(msg):
                print("[park-l] S 形路径规划失败，原地保持")
                self._park_lane_phase = "HOLD"
                return self._park_enter_hold(msg)
            return vc

        target_v = min(self.cfg.PARK_LANE_APPROACH_SPEED,
                       max(0.5, d * 0.8))
        vc.throttle, vc.brake = speed_control(speed, target_v, self.cfg)
        vc.steering = self._park_steer_toward(pos, yaw, speed, staging)
        return vc

    # [场景] 平行车道泊车 | 任务：生成“起始直段+圆弧+圆弧+入库直段”S 形路径
    def _park_lane_plan(self, msg: SimCarMsg) -> bool:
        """规划「圆弧-直线-反圆弧-直线」S 形倒车路径（后轴）。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        lane = self._park_lane_dir
        target = self._park_target
        if lane is None or target is None:
            return False
        h0 = math.atan2(lane[1], lane[0])
        off = self.cfg.PARK_REAR_AXLE_OFFSET
        start_r = Vector3(pos.x - math.cos(yaw) * off,
                          pos.y - math.sin(yaw) * off, 0.0)
        goal_r = Vector3(target.x - math.cos(h0) * off,
                         target.y - math.sin(h0) * off, 0.0)
        vehicles = self._park_vertical_neighbors(msg)

        # 第一段圆弧向车位一侧转
        probe = 0.20
        sign, toward_best = 1.0, -float("inf")
        for s in (1.0, -1.0):
            h = h0 + s * probe / 4.0
            dx, dy = -math.cos(h) * probe, -math.sin(h) * probe
            toward = dx * -self._park_entry[0] + dy * -self._park_entry[1]
            if toward > toward_best:
                toward_best, sign = toward, s

        best = None
        for R in (4.0, 4.5, 5.0, 5.5, 6.0, 6.5):
            for i in range(15):
                theta = math.radians(15.0 + 55.0 * i / 14.0)
                cand = self._park_parallel_s_path(
                    start_r, h0, goal_r, R, theta, sign)
                if cand is None:
                    continue
                rear_pts, straight, tail = cand
                length = path_arc_lengths(rear_pts)[-1]
                if length > self.cfg.PARK_MAX_PATH_DIST:
                    continue
                body = self._park_parallel_body_path(rear_pts)
                clear = self._park_vertical_path_clearance(
                    body, vehicles, msg)
                line_clear = self._park_vertical_path_line_clearance(body, msg)
                feasible = (1.0 / R <= self.cfg.PARK_PARALLEL_MAX_CURV
                            and clear >= self.cfg.PARK_LANE_MIN_CLEAR)
                key = ((1 if feasible else 0), min(clear, line_clear),
                       clear, -length)
                if best is None or key > best[0]:
                    best = (key, rear_pts, body, length, 1.0 / R, clear)
        if best is None:
            return False
        (_key, rear_pts, body, length, curv, clear) = best
        self._park_path = body
        self._park_path_len = path_arc_lengths(body)
        self._park_vertical_curv = curv
        self._park_vertical_clear = clear
        self._park_v_rear_path = rear_pts
        self._park_v_rear_len = path_arc_lengths(rear_pts)
        self._park_lane_phase = "REVERSE"
        self._park_lane_start = msg.scene_status.used_time
        self._park_lane_best = float("inf")
        print(f"[park-l] S 形路径：后轴 {length:.1f}m 曲率 {curv:.3f}/m "
              f"邻车间隙 {clear:.2f}m")
        return True

    # [场景] 平行车道泊车 | 任务：后轴纯追踪倒车入库，保持与车道平行
    def _park_lane_reverse(self, msg: SimCarMsg) -> VehicleControl:
        """沿后轴 S 形路径低速倒车入位，到位后保持 5s。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        used = msg.scene_status.used_time
        vc = VehicleControl()
        vc.gear = GearMode.REVERSE

        if used - self._park_lane_start > self.cfg.PARK_LANE_TIMEOUT:
            print("[park-l] 倒车超时，原地保持")
            self._park_lane_phase = "HOLD"
            return self._park_enter_hold(msg)

        clear = self._park_vertical_pose_clearance(msg, pos, yaw)
        # 倒车评分遥测：最高倒车速度、最小邻车间隙/中心距、最小黄线余量。
        self._park_max_reverse_speed = max(
            self._park_max_reverse_speed, speed
        )
        min_clear, min_ob = self._parking_clearance(msg, pos, yaw)
        self._park_min_clearance = min(self._park_min_clearance, min_clear)
        self._park_min_obstacle = min(self._park_min_obstacle, min_ob)
        self._park_min_left_clearance = min(
            self._park_min_left_clearance,
            self._park_vertical_pose_line_clearance(msg, pos, yaw),
        )
        if clear < 0.03:
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            return vc

        d = distance_2d(pos, self._park_target)
        herr = abs(norm_angle(yaw - self._park_final_yaw))
        if (d <= self.cfg.PARK_LANE_REACH_DIST
                and herr <= self.cfg.PARK_LANE_ALIGN_TOL):
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return vc
            print(f"[park-l] 已倒入平行车位：距中心 {d:.2f}m，"
                  f"航向误差 {math.degrees(herr):.1f}°")
            self._park_lane_phase = "HOLD"
            return self._park_enter_hold(msg)

        if self._park_lane_best <= 0.8 and d > self._park_lane_best + 0.20:
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return vc
            print(f"[park-l] 越过车位中心（最近 {self._park_lane_best:.2f}m），"
                  f"停止倒车")
            self._park_lane_phase = "HOLD"
            return self._park_enter_hold(msg)
        self._park_lane_best = min(self._park_lane_best, d)

        rear_path = self._park_v_rear_path
        rear_len = self._park_v_rear_len
        if not rear_path:
            self._park_lane_phase = "HOLD"
            return self._park_enter_hold(msg)
        off = self.cfg.PARK_REAR_AXLE_OFFSET
        rear = (pos.x - math.cos(yaw) * off, pos.y - math.sin(yaw) * off)
        s, _ = closest_s_on_path(rear_path, rear_len,
                                 Vector3(rear[0], rear[1], 0.0))
        total = rear_len[-1]
        look = min(1.1, max(0.7, 0.7 + 0.4 * speed))
        if s + look >= total:
            tx, ty = rear_path[-1]
        else:
            tx, ty = point_at_s(rear_path, rear_len, s + look)
        travel_yaw = yaw + math.pi
        theta = math.atan2(ty - rear[1], tx - rear[0])
        alpha = norm_angle(theta - travel_yaw)
        delta = math.atan2(2.0 * self.cfg.PARK_WHEELBASE * math.sin(alpha),
                           max(look, 0.5))
        vc.steering = max(-1.0, min(
            1.0, math.degrees(delta) / 45.0))

        target_v = min(self.cfg.PARK_LANE_REVERSE_SPEED, 0.30)
        if d < 2.0:
            target_v = min(target_v, max(0.12, d * 0.30))
        if clear < 0.25:
            target_v = min(target_v, 0.15)
        # 低速缓和速度环：仿真车在 0.4 以上油门就窜到 1m/s，原来的
        # 「大油门/大刹车」会让车速在 0~1.1m/s 间振荡，转向随之打满抖动。
        if speed < target_v - 0.04:
            vc.throttle = 0.18
            vc.brake = 0.0
        elif speed > target_v + 0.06:
            vc.throttle = 0.0
            vc.brake = 0.30
        else:
            vc.throttle = 0.0
            vc.brake = 0.0
        return vc

    # [场景] 垂直车道泊车 / 异形车道泊车 | 任务：朝目标点生成低速转向指令
    def _park_steer_toward(self, pos: Vector3, yaw: float, speed: float,
                           target: Vector3) -> float:
        """前进纯追踪：远处跟车道中心线，近处直接对准目标点。"""
        lookahead = max(self.cfg.MIN_LOOKAHEAD,
                        self.cfg.LOOKAHEAD_K * speed)
        if (self._lane_match is not None
                and distance_2d(pos, target) > 8.0):
            pts, _width, seg_idx, t, _lateral, _road_id, _lane_id = self._lane_match
            tx, ty = lane_lookahead_point(pts, seg_idx, t, lookahead)
        else:
            tx, ty = target.x, target.y
        theta = math.atan2(ty - pos.y, tx - pos.x)
        err = norm_angle(theta - yaw)
        steering = math.degrees(-err) / 45.0 * self.cfg.STEERING_GAIN
        return max(-1.0, min(1.0, steering))

    # ============================================================
    # 垂直车道泊车（规则 2.21，移植自 single_car_controller7）
    #
    # 以平台推荐轨迹为主：轨迹带倒车段时按切向自动挂 R 档，前进/倒车
    # 各自用纯追踪；轨迹走完或接近车位后朝车位中心点对点入位；到点后
    # 检查车角/航向是否真正入库，满足条件再满刹保持。低速、防碰撞、
    # 踏板限幅，避免纵向 |a| 超 5m/s²。
    # ============================================================

    # [场景] 垂直车道泊车 | 任务：复位 controller7 泊车流程的前馈/倒车/轨迹状态
    def _reset_park7_state(self):
        """复位 controller7 泊车流程状态（规则 2.21 垂直车道泊车）。"""
        self._park_ff = self.cfg.PARK_SLOPE_FEEDFORWARD
        self._park_stall_since = None
        self._park_traj_idx = None
        self._park_reverse = False
        self._park_slot_id = None
        self._park_parallel_slot = None
        self._park_reverse_latched = False
        self._park_traj_hint_done = False
        self._park_align_wait_since = None
        self._park_near_log_t = None
        self._park_avoid_path = None
        self._park_avoid_slot = None
        self._park_avoid_done = False
        self._park_reverse_entry = False
        self._park_reverse_path_pts = None
        self._park_reverse_path_slot = None
        self._park_last_throttle = 0.0
        self._park_last_brake = 0.0
        self._park_mode = "-"
        self._park_heading_err = 0.0
        self._park_gap = float("inf")
        self._steer_gain = self.cfg.PP_STEERING_GAIN

    @staticmethod
    # [泊车] 几何工具 | 任务：把边界线类型映射为整数编码
    def _cx_border_type(border) -> int:
        """兼容 BorderInfo.type(LineType) 与测试桩的 borderType。

        泊车借道（_park_pass_lane_point）会复用这个边界类型工具。
        """
        if border is None:
            return 0
        value = getattr(border, "type", None)
        if value is None:
            value = getattr(border, "borderType", None)
        if value is None:
            return 0
        return int(getattr(value, "value", value))


# ---------- 入位并保持 5s（规则 2.21/2.22/2.23/2.24 共用收尾） ----------

    # [泊车] 入位保持 | 任务：记录停车误差并进入 5s 保持阶段
    def _park_enter_hold(self, msg: SimCarMsg) -> VehicleControl:
        """进入保持阶段：停在车位内保持 5s。"""
        self._park_phase = ParkPhase.HOLD
        self._park_phase_start = msg.scene_status.used_time
        self._park_hold_start = msg.scene_status.used_time
        self._park_hold_reported = False
        # 记录停车点误差，供评分自检使用（等价于旧 _vp_* 流程的
        # _vp_stop_distance / _vp_heading_error / _vp_lateral_error）。
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        goal = self._park_final_target or self._park_target
        if goal is not None:
            self._park_stop_distance = distance_2d(pos, goal)
            goal_yaw = self._park_final_yaw
            if goal_yaw is None and self._park_nose is not None:
                goal_yaw = math.atan2(self._park_nose[1], self._park_nose[0])
            if goal_yaw is not None:
                self._park_stop_heading_err = abs(norm_angle(yaw - goal_yaw))
                self._park_stop_lateral_err = abs(
                    (pos.x - goal.x) * math.sin(goal_yaw)
                    - (pos.y - goal.y) * math.cos(goal_yaw)
                )
                self._park_stop_along_err = (
                    (pos.x - goal.x) * math.cos(goal_yaw)
                    + (pos.y - goal.y) * math.sin(goal_yaw)
                )
        if self._park_slot is not None:
            slot_w = getattr(self._park_slot, "width", 0.0) or 0.0
            if slot_w > msg.main_vehicle.width:
                self._park_lateral_tol = max(
                    0.10,
                    0.5 * (slot_w - msg.main_vehicle.width)
                    - self.cfg.VERTICAL_PARK_SLOT_MARGIN,
                )
        return self._park_hold(msg)

    # [泊车] 入位保持 | 任务：挂 P 挡满刹，保持速度/加速度为 0 共 5s
    def _park_hold(self, msg: SimCarMsg) -> VehicleControl:
        """车辆速度、加速度均为 0 并保持 5s（规则 2.21/2.23）。"""
        vc = VehicleControl()
        vc.gear = GearMode.PARKING
        vc.throttle = 0.0
        vc.brake = 0.9
        vc.steering = 0.0
        hold_start = self._park_hold_start
        if hold_start is None:
            hold_start = self._park_phase_start
        held = msg.scene_status.used_time - hold_start
        self._park_hold_time = held
        self._park_stopped = (
            abs(msg.main_vehicle.speed)
            <= self.cfg.VERTICAL_PARK_HOLD_SPEED
        )
        if held >= self.cfg.PARK_HOLD_TIME and not self._park_hold_reported:
            self._park_hold_reported = True
            if self._park_target is not None:
                d = distance_2d(ego_pos(msg), self._park_target)
                print(f"[park] 已保持 {self.cfg.PARK_HOLD_TIME:.0f}s，"
                      f"距车位中心 {d:.2f}m")
            else:
                print(f"[park] 已保持 {self.cfg.PARK_HOLD_TIME:.0f}s")
        return vc


# ==================== li.py 路口控制管线（移植） ====================
# 十字路口通行 / 无保护左转改为完全使用 li.py 的路口管线：
#   Path 弧长投影 → 选灯/停止线 → 红灯停车/左转超时放行 → 路口让行
#   → 跟车防撞 → 纵向级联控制 → 纯追踪转向。
# 原有 SingleCarController 中的 _control_crossroads/_control_left_turn
# 只保留薄委托入口，实际控制全部由 LiIntersectionController 完成。
# [场景] 十字路口通行 / 无保护左转 | 任务：li 管线速度、间距、信号灯与行人参数
class LiConfig:
    INTERSECTION_SPEED = 8.0     # 路口巡航速度 m/s
    MAX_SPEED = 15.8             # 硬上限
    ACCEL = 4.0                  # 规划加速度
    DECEL = 3.0                  # 停车线规划减速度
    LATERAL_ACCEL = 1.5          # 弯道横向加速度上限
    MAX_ACCEL_FEEDBACK = 4.0
    MAX_DECEL_FEEDBACK = 5.5

    LOOKAHEAD_MIN = 1.2
    LOOKAHEAD_GAIN = 0.40
    LOOKAHEAD_MAX = 8.0
    STEERING_GAIN = 2.0
    STEERING_RATE = 0.35

    FOLLOW_GAP = 6.0
    FOLLOW_MIN_GAP = 6.0
    FOLLOW_LATERAL = 2.2
    FOLLOW_HORIZON = 50.0
    SAFETY_GAP = 5.2

    # 交通灯：灯可能装在路口远侧，发现距离要明显大于停止线距离
    SIGNAL_LIGHT_HORIZON = 120.0
    STOP_LINE_MARGIN = 1.5       # 车头停在停止线前 1.5m（规则 0~3m）
    ZEBRA_STOP_GAP = 3.0         # 参考斑马线时多留的提前量
    SIGNAL_LATERAL = 12.0
    YELLOW_EXTRA_DIST = 2.0
    UNPROTECTED_LEFT_WAIT = 3.0  # 无保护左转红灯超时放行 s
    SIGNAL_STUCK_WAIT = 20.0     # 普通路口红灯长时间不变兜底 s
    SIGNAL_STUCK_SPEED = 6.0     # 强制放行后的限速 m/s

    # 路口
    INTERSECTION_HORIZON = 35.0
    CROSS_TRAFFIC_HORIZON = 20.0
    PEDESTRIAN_HORIZON = 16.0
    PEDESTRIAN_LATERAL = 5.0


# [场景] 十字路口通行 / 无保护左转 | 任务：li 管线数值限幅（复用通用 clamp）
def _li_clamp(value: float, lower: float, upper: float) -> float:
    return clamp(value, lower, upper)


# [场景] 十字路口通行 / 无保护左转 | 任务：li 管线角度归一化（复用通用实现）
def _li_wrap_angle(rad: float) -> float:
    return norm_angle(rad)


# [场景] 十字路口通行 / 无保护左转 | 任务：从点对象提取平面坐标
def _li_xy(point) -> tuple[float, float]:
    if hasattr(point, "x") and hasattr(point, "y"):
        return float(point.x), float(point.y)
    return float(point[0]), float(point[1])


# [场景] 十字路口通行 / 无保护左转 | 任务：读取自车航向（li 坐标系）
def _li_ego_yaw(msg) -> float:
    """航向角。官方示例用 -radians(ori_z) 与 msg.trajectory 对齐。"""
    return -math.radians(float(msg.pose_gnss.ori_z))


# [场景] 十字路口通行 / 无保护左转 | 任务：平滑插值
def _li_smoothstep(t: float) -> float:
    t = _li_clamp(t, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


# [场景] 十字路口通行 / 无保护左转 | 任务：去除相邻重复路径点
def _li_dedupe_points(points, min_dist: float = 0.05):
    result: list[tuple[float, float]] = []
    for point in points:
        x, y = _li_xy(point)
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if (not result
                or math.hypot(x - result[-1][0],
                              y - result[-1][1]) >= min_dist):
            result.append((x, y))
    return result


# [场景] 十字路口通行 / 无保护左转 | 任务：路径弧长投影、取点、切向与曲率限速
class LiPath:
    """离散路径 + 弧长参数化投影（Frenet 坐标 s/d）。"""

    # [场景] 十字路口通行 / 无保护左转 | 任务：构建路径点列与累计弧长表
    def __init__(self, points):
        pts = _li_dedupe_points(points)
        if len(pts) == 1:
            pts = [pts[0], pts[0]]
        self.points = pts
        self.seg_len: list[float] = []
        self.s: list[float] = [0.0]
        total = 0.0
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            length = math.hypot(x1 - x0, y1 - y0)
            self.seg_len.append(length)
            total += length
            self.s.append(total)
        self.length = total

    @property
    # [场景] 十字路口通行 / 无保护左转 | 任务：判断路径是否为空
    def is_empty(self) -> bool:
        return len(self.points) < 2 or self.length < 0.5

    @property
    # [场景] 十字路口通行 / 无保护左转 | 任务：返回路径终点坐标
    def end(self) -> tuple[float, float]:
        return self.points[-1]

    # [场景] 十字路口通行 / 无保护左转 | 任务：把点投影到路径，返回弧长/横向误差/段号
    def project(self, x: float, y: float, hint: int | None = None,
                window: int = 120) -> tuple[float, float, int]:
        n = len(self.points)
        if n < 2:
            return (0.0, math.hypot(x - self.points[0][0],
                                    y - self.points[0][1]), 0)
        if hint is None:
            i0, i1 = 0, n - 2
        else:
            i0 = max(0, hint - window)
            i1 = min(n - 2, hint + window)

        best_d2 = float("inf")
        best_s = best_d = 0.0
        best_i = i0
        for i in range(i0, i1 + 1):
            ax, ay = self.points[i]
            bx, by = self.points[i + 1]
            vx, vy = bx - ax, by - ay
            length2 = vx * vx + vy * vy
            if length2 < 1e-12:
                t = 0.0
            else:
                t = _li_clamp(
                    ((x - ax) * vx + (y - ay) * vy) / length2, 0.0, 1.0)
            px, py = ax + t * vx, ay + t * vy
            d2 = (x - px) ** 2 + (y - py) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_i = i
                best_s = self.s[i] + t * self.seg_len[i]
                seg_len = math.sqrt(length2)
                best_d = 0.0 if seg_len < 1e-9 else (
                    vx * (y - ay) - vy * (x - ax)) / seg_len
        if hint is not None and math.sqrt(best_d2) > 8.0:
            return self.project(x, y, hint=None)
        return best_s, best_d, best_i

    # [场景] 十字路口通行 / 无保护左转 | 任务：按弧长定位所在线段
    def _segment_index(self, s: float) -> int:
        s = _li_clamp(s, 0.0, self.length)
        lo, hi = 0, len(self.seg_len) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if self.s[mid + 1] < s:
                lo = mid + 1
            else:
                hi = mid
        return lo

    # [场景] 十字路口通行 / 无保护左转 | 任务：按弧长取路径点
    def point_at(self, s: float) -> tuple[float, float]:
        s = _li_clamp(s, 0.0, self.length)
        i = self._segment_index(s)
        seg = self.seg_len[i]
        if seg < 1e-9:
            return self.points[i]
        t = (s - self.s[i]) / seg
        ax, ay = self.points[i]
        bx, by = self.points[i + 1]
        return ax + t * (bx - ax), ay + t * (by - ay)

    # [场景] 十字路口通行 / 无保护左转 | 任务：按弧长取路径切向角
    def heading_at(self, s: float) -> float:
        s = _li_clamp(s, 0.0, self.length)
        i = self._segment_index(s)
        ax, ay = self.points[i]
        bx, by = self.points[min(i + 1, len(self.points) - 1)]
        if math.hypot(bx - ax, by - ay) < 1e-9 and i + 2 < len(self.points):
            bx, by = self.points[i + 2]
        return math.atan2(by - ay, bx - ax)

    # [场景] 十字路口通行 / 无保护左转 | 任务：取平滑后的路径切向角
    def smooth_heading(self, s: float, half: float = 2.0) -> float:
        a = self.point_at(max(0.0, s - half))
        b = self.point_at(min(self.length, s + half))
        if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-9:
            return self.heading_at(s)
        return math.atan2(b[1] - a[1], b[0] - a[0])

    # [场景] 十字路口通行 / 无保护左转 | 任务：估算前方弧长内最大曲率
    def max_curvature_ahead(self, s: float, ahead: float,
                            step: float = 3.0) -> float:
        s0 = _li_clamp(s, 0.0, self.length)
        s1 = min(self.length, s0 + ahead)
        if s1 - s0 < step:
            return 0.0
        max_curv = 0.0
        cur = s0
        prev_heading = self.smooth_heading(cur)
        while cur < s1:
            nxt = min(s1, cur + step)
            heading = self.smooth_heading(nxt)
            curv = abs(_li_wrap_angle(heading - prev_heading)) / max(
                nxt - cur, 1e-6)
            max_curv = max(max_curv, curv)
            prev_heading = heading
            cur = nxt
        return max_curv

    # [场景] 十字路口通行 / 无保护左转 | 任务：计算指定弧长处的曲率
    def curvature_at(self, s: float, half: float = 2.0) -> float:
        lo = max(0.0, s - half)
        hi = min(self.length, s + half)
        arc = hi - lo
        if arc < 0.5:
            return 0.0
        return abs(_li_wrap_angle(
            self.smooth_heading(hi) - self.smooth_heading(lo))) / arc

    # [场景] 十字路口通行 / 无保护左转 | 任务：按前方曲率给出限速
    def speed_limit_ahead(self, s: float, ahead: float,
                          lateral_accel: float, decel: float,
                          base: float) -> float:
        cap = base
        d = 0.0
        while d <= ahead:
            pos = s + d
            if pos > self.length:
                break
            curv = self.curvature_at(pos)
            if curv > 1e-3:
                v_curve = math.sqrt(lateral_accel / curv)
                allowed = math.sqrt(
                    v_curve * v_curve + 2.0 * decel * max(d, 0.0))
                cap = min(cap, allowed)
            d += 3.0
        return cap


_LI_VEHICLE_TYPES = {
    ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
    ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
    ObstacleType.DYNAMIC,
}
_LI_VULNERABLE_TYPES = {
    ObstacleType.PEDESTRIAN, ObstacleType.BICYCLE, ObstacleType.RIDER,
    ObstacleType.BICYCLE_STATIC,
}
_LI_STRAIGHT, _LI_LEFT_TURN, _LI_RIGHT_TURN = "straight", "left", "right"


@dataclass
# [场景] 十字路口通行 / 无保护左转 | 任务：路口前车/行人数据结构
class LiIntersectionLead:
    obstacle: object
    s: float
    d: float
    ds: float
    gap: float
    speed: float


@dataclass
# [场景] 十字路口通行 / 无保护左转 | 任务：信号灯决策结果数据结构
class LiSignalDecision:
    light_id: str
    road_id: str
    state: TrafficLightState
    remaining: float
    movement: str
    s_light: float
    s_stop_line: float
    distance_to_stop: float


# [场景] 十字路口通行 / 无保护左转 | 任务：判断障碍物类型是否为机动车
def _li_is_vehicle(ob) -> bool:
    return ob.type in _LI_VEHICLE_TYPES


# [场景] 十字路口通行 / 无保护左转 | 任务：判断障碍物类型是否为行人
def _li_is_pedestrian(ob) -> bool:
    return ob.type in _LI_VULNERABLE_TYPES


# [场景] 十字路口通行 / 无保护左转 | 任务：按路径走向判断直行/左转/右转
def _li_planned_movement(path: LiPath, ego_s: float) -> str:
    """按前方 20m 的航向变化判断直行/左转/右转。"""
    if path.length < 2.0:
        return _LI_STRAIGHT
    s0 = min(path.length, ego_s + 4.0)
    s1 = min(path.length, ego_s + 20.0)
    if s1 - s0 < 1.0:
        s0 = max(0.0, path.length - 20.0)
        s1 = path.length
    delta = _li_wrap_angle(
        path.smooth_heading(s1) - path.smooth_heading(s0))
    if delta > 0.35:
        return _LI_LEFT_TURN
    if delta < -0.35:
        return _LI_RIGHT_TURN
    return _LI_STRAIGHT


# [场景] 十字路口通行 / 无保护左转 | 任务：搜索路径前方同车道前车
def _li_find_leads(msg, path, ego_s, cfg, lateral=None,
                   ref_yaw=None) -> list[LiIntersectionLead]:
    lateral = cfg.FOLLOW_LATERAL if lateral is None else lateral
    x0 = float(msg.pose_gnss.pos_x)
    y0 = float(msg.pose_gnss.pos_y)
    yaw = _li_ego_yaw(msg) if ref_yaw is None else ref_yaw
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    leads: list[LiIntersectionLead] = []
    for ob in msg.obstacles:
        if not _li_is_vehicle(ob):
            continue
        dx = float(ob.pos_x) - x0
        dy = float(ob.pos_y) - y0
        forward = dx * cos_y + dy * sin_y
        side = -dx * sin_y + dy * cos_y
        if forward < 0.2 or forward > cfg.FOLLOW_HORIZON:
            continue
        if abs(side) > lateral:
            continue
        raw_speed = math.hypot(float(ob.vel_x), float(ob.vel_y))
        if raw_speed > cfg.MAX_SPEED + 5.0:
            continue
        leads.append(LiIntersectionLead(
            obstacle=ob, s=ego_s + forward, d=side, ds=forward,
            gap=math.hypot(dx, dy), speed=raw_speed,
        ))
    leads.sort(key=lambda item: item.ds)
    return leads


# [场景] 十字路口通行 / 无保护左转 / 有行人右转 | 任务：搜索路口附近可能横穿的行人
def _li_find_pedestrians(msg, path, ego_s, cfg) -> list[LiIntersectionLead]:
    x0 = float(msg.pose_gnss.pos_x)
    y0 = float(msg.pose_gnss.pos_y)
    yaw = _li_ego_yaw(msg)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    result: list[LiIntersectionLead] = []
    for ob in msg.obstacles:
        if not _li_is_pedestrian(ob):
            continue
        dx = float(ob.pos_x) - x0
        dy = float(ob.pos_y) - y0
        forward = dx * cos_y + dy * sin_y
        side = -dx * sin_y + dy * cos_y
        if forward < 0.2 or forward > cfg.PEDESTRIAN_HORIZON:
            continue
        if abs(side) > cfg.PEDESTRIAN_LATERAL:
            continue
        result.append(LiIntersectionLead(
            obstacle=ob, s=ego_s + forward, d=side, ds=forward,
            gap=math.hypot(dx, dy),
            speed=math.hypot(float(ob.vel_x), float(ob.vel_y)),
        ))
    result.sort(key=lambda item: item.ds)
    return result


# [场景] 十字路口通行 / 无保护左转 | 任务：取指定转向对应的灯态（圆盘/箭头）
def _li_state_for_movement(light, movement: str):
    if movement == _LI_LEFT_TURN:
        return light.left_state, light.left_remaining_time
    if movement == _LI_RIGHT_TURN:
        return light.right_state, light.right_remaining_time
    return light.straight_state, light.straight_remaining_time


# [场景] 十字路口通行 / 无保护左转 | 任务：求前方第一条斑马线的弧长
def _li_first_zebra_s(static, path: LiPath, ego_s: float,
                      s_light: float):
    """找自车前方、该路口附近的第一条斑马线（ZEBRA_CROSSING）弧长。"""
    if static is None:
        return None
    candidates: list[float] = []
    for road in getattr(static, "roads", []):
        for lane in getattr(road, "lanes", []) or []:
            for border in (
                    getattr(lane, "left_border", None),
                    getattr(lane, "right_border", None)):
                if border is None:
                    continue
                typ = getattr(border, "type", None)
                is_zebra = (
                    typ == LineType.ZEBRA_CROSSING
                    or getattr(typ, "value", None)
                    == LineType.ZEBRA_CROSSING.value)
                if not is_zebra:
                    continue
                for point in getattr(border, "path_points", []) or []:
                    px, py = _li_xy(point)
                    s, _, _ = path.project(px, py)
                    if s < ego_s - 1.0:
                        continue
                    if abs(s - s_light) > 45.0:
                        continue
                    candidates.append(s)
    if not candidates:
        return None
    before = [s for s in candidates if s <= s_light + 5.0]
    if before:
        return min(before)
    return min(candidates)


# [场景] 十字路口通行 / 无保护左转 | 任务：求信号灯对应停止线的弧长
def _li_stop_line_s(static, light, path: LiPath, ego_s: float,
                    s_light: float):
    """在静态道路数据中找自车前方、该灯之前、离自车最近的停止线。"""
    if static is None:
        return None
    zebra_s = _li_first_zebra_s(static, path, ego_s, s_light)
    if zebra_s is not None:
        return zebra_s
    route_heading = path.heading_at(min(ego_s + 1.0, path.length))
    candidates: list[float] = []
    for road in getattr(static, "roads", []):
        stop = getattr(road, "stop_line", []) or []
        if len(stop) < 2:
            continue
        p0 = _li_xy(stop[0])
        p1 = _li_xy(stop[-1])
        line_heading = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        if abs(math.cos(_li_wrap_angle(
                line_heading - route_heading))) > 0.6:
            continue
        begin = getattr(road, "begin_pos", None)
        end = getattr(road, "end_pos", None)
        if begin is not None and end is not None:
            bx, by = _li_xy(begin)
            ex, ey = _li_xy(end)
            road_heading = math.atan2(ey - by, ex - bx)
            if abs(math.cos(_li_wrap_angle(
                    road_heading - route_heading))) < 0.5:
                continue
        for point in stop:
            px, py = _li_xy(point)
            s, _, _ = path.project(px, py)
            if s < ego_s - 3.0:
                continue
            if s > s_light + 5.0:
                continue
            candidates.append(s)
    return min(candidates) if candidates else None


# [场景] 十字路口通行 / 无保护左转 | 任务：求指定道路前方第一条停止线的弧长
def _li_first_stop_line_s(static, road_id: str, path: LiPath,
                          ego_s: float, s_light: float, after_s: float):
    """找斑马线之后、灯附近的第一条道路停止线（第二个停车点）。"""
    if static is None:
        return None
    candidates: list[float] = []

    # [十字路口通行 / 无保护左转] 冲突检测 | 任务：收集路径附近的候选冲突车辆点
    def add_point(point) -> None:
        px, py = _li_xy(point)
        ps, _, _ = path.project(px, py)
        if ps < ego_s - 1.0:
            return
        if ps <= after_s + 0.5:
            return
        if abs(ps - s_light) > 45.0:
            return
        candidates.append(ps)

    for road in getattr(static, "roads", []):
        for point in getattr(road, "stop_line", []) or []:
            add_point(point)
        for lane in getattr(road, "lanes", []) or []:
            for border in (
                    getattr(lane, "left_border", None),
                    getattr(lane, "right_border", None)):
                if border is None:
                    continue
                typ = getattr(border, "type", None)
                is_stop = (
                    typ == LineType.STOP_LINE
                    or getattr(typ, "value", None)
                    == LineType.STOP_LINE.value)
                if not is_stop:
                    continue
                for point in getattr(border, "path_points", []) or []:
                    add_point(point)
    return min(candidates) if candidates else None


# [场景] 十字路口通行 / 无保护左转 | 任务：按坐标匹配最近道路 id
def _li_nearest_road_id(static, x: float, y: float):
    """按车道中心线（或道路首尾线段）找自车最近的道路 ID。"""
    if static is None:
        return None
    best_id = None
    best_d = float("inf")
    for road in getattr(static, "roads", []):
        points = []
        for lane in getattr(road, "lanes", []) or []:
            points.extend(getattr(lane, "path_points", []) or [])
        if points:
            for point in points:
                px, py = _li_xy(point)
                d = math.hypot(px - x, py - y)
                if d < best_d:
                    best_d = d
                    best_id = road.id
            continue
        begin = getattr(road, "begin_pos", None)
        end = getattr(road, "end_pos", None)
        if begin is None or end is None:
            continue
        ax, ay = _li_xy(begin)
        bx, by = _li_xy(end)
        vx, vy = bx - ax, by - ay
        length2 = vx * vx + vy * vy
        t = 0.0 if length2 < 1e-9 else max(
            0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / length2))
        d = math.hypot(x - (ax + t * vx), y - (ay + t * vy))
        if d < best_d:
            best_d = d
            best_id = road.id
    return best_id


# [场景] 十字路口通行 / 无保护左转 | 任务：选出本车道路前方信号灯并做状态校验
def _li_find_signal(msg, static, path: LiPath, ego_s: float,
                    cfg: LiConfig, movement: str):
    """找前方最近、且与本车规划方向相关的交通灯。"""
    best = None
    best_key = float("inf")
    ex_, ey_ = path.point_at(ego_s)
    ego_road = _li_nearest_road_id(static, ex_, ey_)
    preferred: set[str] = set()
    if ego_road is not None:
        preferred.add(ego_road)
        for road_ in getattr(static, "roads", []):
            if road_.id == ego_road:
                preferred.update(
                    getattr(road_, "predecessor_ids", []) or [])
                preferred.update(
                    getattr(road_, "successor_ids", []) or [])
    for group in getattr(msg, "traffic_light_groups", []):
        for light in group.traffic_lights:
            lx, ly = float(light.position.x), float(light.position.y)
            s_light, d_light, _ = path.project(lx, ly)
            ds = s_light - ego_s
            if ds < -2.0 or ds > cfg.SIGNAL_LIGHT_HORIZON:
                continue
            if abs(d_light) > cfg.SIGNAL_LATERAL:
                continue
            state, remaining = _li_state_for_movement(light, movement)
            s_line = _li_stop_line_s(
                static, light, path, ego_s, s_light)
            if s_line is None:
                s_line = s_light - 6.0
            if s_line < ego_s - 0.5:
                continue
            key = (s_line - ego_s) + abs(d_light) * 0.2
            if preferred and str(getattr(
                    light, "road_id", "")) not in preferred:
                key += 40.0
            road = None
            for candidate_road in getattr(static, "roads", []):
                if candidate_road.id == getattr(
                        light, "road_id", None):
                    road = candidate_road
                    break
            if road is not None:
                route_heading = path.heading_at(s_line)
                stop = getattr(road, "stop_line", []) or []
                if len(stop) >= 2:
                    p0 = _li_xy(stop[0])
                    p1 = _li_xy(stop[-1])
                    line_heading = math.atan2(
                        p1[1] - p0[1], p1[0] - p0[0])
                    if abs(math.cos(_li_wrap_angle(
                            line_heading - route_heading))) > 0.6:
                        key += 30.0
                begin = getattr(road, "begin_pos", None)
                end = getattr(road, "end_pos", None)
                if begin is not None and end is not None:
                    bx, by = _li_xy(begin)
                    ex, ey = _li_xy(end)
                    road_heading = math.atan2(ey - by, ex - bx)
                    if abs(math.cos(_li_wrap_angle(
                            road_heading - route_heading))) < 0.5:
                        key += 30.0
            if key < best_key:
                best_key = key
                best = LiSignalDecision(
                    light_id=str(getattr(light, "id", "")),
                    road_id=str(getattr(light, "road_id", "")),
                    state=state,
                    remaining=float(remaining),
                    movement=movement,
                    s_light=s_light,
                    s_stop_line=s_line,
                    distance_to_stop=s_line - ego_s,
                )
    return best


# [场景] 十字路口通行 / 无保护左转 | 任务：检测路口横向/对向冲突车流
def _li_cross_traffic_ahead(msg, path, ego_s, cfg,
                            ego_id=None) -> list[LiIntersectionLead]:
    """路口内可能与本车冲突、且正在移动的车辆。"""
    x0 = float(msg.pose_gnss.pos_x)
    y0 = float(msg.pose_gnss.pos_y)
    yaw = _li_ego_yaw(msg)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    result: list[LiIntersectionLead] = []
    for ob in msg.obstacles:
        if not _li_is_vehicle(ob):
            continue
        if ego_id is not None and int(
                getattr(ob, "id", -1)) == ego_id:
            continue
        dx = float(ob.pos_x) - x0
        dy = float(ob.pos_y) - y0
        forward = dx * cos_y + dy * sin_y
        side = -dx * sin_y + dy * cos_y
        if forward < -2.0 or forward > cfg.CROSS_TRAFFIC_HORIZON:
            continue
        if abs(side) > 6.0:
            continue
        speed = math.hypot(float(ob.vel_x), float(ob.vel_y))
        if speed < 0.8:
            continue
        result.append(LiIntersectionLead(
            obstacle=ob, s=ego_s + forward, d=side, ds=forward,
            gap=math.hypot(dx, dy), speed=speed,
        ))
    result.sort(key=lambda item: item.ds)
    return result


# [场景] 十字路口通行 / 无保护左转 | 任务：按 v=sqrt(2as) 计算接近停止线的限速
def _li_approach_speed(distance: float, decel: float,
                       floor: float = 0.0) -> float:
    return max(floor, math.sqrt(
        2.0 * max(decel, 0.1) * max(distance, 0.0)))


# [场景] 十字路口通行 / 无保护左转 | 任务：纵向级联控制（目标速度→踏板）
class LiLongitudinalController:
    """纵向级联控制：目标速度斜率前馈 + 速度误差 P + 积分。"""

    # [场景] 十字路口通行 / 无保护左转 | 任务：初始化纵向级联控制器状态
    def __init__(self, cfg: LiConfig):
        self.cfg = cfg
        self.reset()

    # [场景] 十字路口通行 / 无保护左转 | 任务：复位纵向控制积分/滤波状态
    def reset(self):
        self.last_throttle = 0.0
        self.last_brake = 0.0
        self.integral = 0.0
        self.brake_gain = 5.0
        self._v_filter = None
        self._last_speed = None
        self._last_time = None
        self._last_target = None
        self._target_slope = 0.0
        self._accel = 0.0

    # [场景] 十字路口通行 / 无保护左转 | 任务：速度误差→油门/刹车，带斜率与加速度限幅
    def command(self, speed: float, target: float,
                now: float) -> tuple[float, float]:
        cfg = self.cfg
        v = abs(speed)
        target = _li_clamp(target, 0.0, cfg.MAX_SPEED)
        if self._v_filter is None:
            self._v_filter = v
        else:
            self._v_filter += 0.35 * (v - self._v_filter)
        if self._last_time is None:
            dt = 1.0 / 30.0
        else:
            dt = _li_clamp(now - self._last_time, 1.0 / 120.0, 0.2)
        if self._last_speed is not None:
            self._accel = _li_clamp(
                (v - self._last_speed) / dt, -12.0, 12.0)
        if self._last_target is None:
            raw_slope = 0.0
        else:
            raw_slope = (target - self._last_target) / dt
        self._target_slope += 0.40 * (
            _li_clamp(raw_slope, -6.0, 6.0) - self._target_slope)
        self._last_target = target
        err = target - self._v_filter
        saturated = (
            (self.last_throttle > 0.98 and err > 0.0)
            or (self.last_brake > 0.95 and err < 0.0))
        if target < 0.1:
            self.integral *= 0.85
        elif not saturated:
            self.integral = _li_clamp(
                self.integral + err * dt, -3.0, 3.0)
        a_des = min(self._target_slope, 0.0) + 0.90 * err + 0.20 * self.integral
        feedforward = _li_clamp(0.06 + 0.011 * target, 0.05, 0.22)
        if target < 0.12:
            throttle = 0.0
            if v < 1.0:
                brake = 1.0
            else:
                brake = _li_clamp(
                    0.45 + 0.30 * min(v, 2.0), 0.45, 0.95)
        elif a_des >= 0.0:
            throttle, brake = _li_clamp(
                feedforward + a_des / 2.5, 0.0, 1.0), 0.0
        else:
            throttle = 0.0
            brake = _li_clamp(
                -a_des / max(self.brake_gain, 2.0), 0.0, 0.95)
        if self.last_brake > 0.2 and v > 1.0 and self._accel < -0.5:
            observed = _li_clamp(
                -self._accel / self.last_brake, 2.0, 12.0)
            self.brake_gain += 0.08 * (observed - self.brake_gain)
        if throttle > 0.0 and self._accel > cfg.MAX_ACCEL_FEEDBACK:
            throttle = max(
                0.03,
                throttle - (self._accel - cfg.MAX_ACCEL_FEEDBACK) * 0.12)
        if brake > 0.0 and self._accel < -cfg.MAX_DECEL_FEEDBACK:
            brake = max(
                0.05,
                brake - (-self._accel - cfg.MAX_DECEL_FEEDBACK) * 0.10)
        throttle = _li_clamp(
            throttle, max(0.0, self.last_throttle - 0.12),
            min(1.0, self.last_throttle + 0.12))
        brake = _li_clamp(
            brake, max(0.0, self.last_brake - 0.20),
            min(1.0, self.last_brake + 0.20))
        if throttle > 0.02:
            brake = 0.0
        if brake > 0.02:
            throttle = 0.0
        self.last_throttle = throttle
        self.last_brake = brake
        self._last_speed = v
        self._last_time = now
        return throttle, brake


# [场景] 十字路口通行 / 无保护左转 | 任务：横向纯追踪控制
class LiPurePursuit:
    # [场景] 十字路口通行 / 无保护左转 | 任务：初始化横向纯追踪控制器状态
    def __init__(self, cfg: LiConfig):
        self.cfg = cfg
        self.last_steering = 0.0

    # [场景] 十字路口通行 / 无保护左转 | 任务：复位转向平滑状态
    def reset(self):
        self.last_steering = 0.0

    # [场景] 十字路口通行 / 无保护左转 | 任务：按车速计算纯追踪前视距离
    def lookahead(self, speed: float) -> float:
        cfg = self.cfg
        return _li_clamp(
            cfg.LOOKAHEAD_MIN + cfg.LOOKAHEAD_GAIN * abs(speed),
            cfg.LOOKAHEAD_MIN, cfg.LOOKAHEAD_MAX)

    # [场景] 十字路口通行 / 无保护左转 | 任务：沿路径计算方向盘转角并做平滑
    def command(self, msg, path: LiPath, ego_s: float, speed: float,
                cross_track: float = 0.0,
                cross_gain: float = 0.10) -> float:
        if path.is_empty:
            self.last_steering *= 0.8
            return self.last_steering
        x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        yaw = _li_ego_yaw(msg)
        ld = self.lookahead(speed)
        s_target = min(path.length, ego_s + ld)
        tx, ty = path.point_at(s_target)
        if math.hypot(tx - x, ty - y) < 0.3:
            tx, ty = path.end
        beta = math.atan2(ty - y, tx - x)
        err = _li_wrap_angle(beta - yaw)
        steering = math.degrees(-err) / 45.0 * self.cfg.STEERING_GAIN
        limit = max(0.25, cross_gain * 2.5)
        steering += _li_clamp(cross_gain * cross_track, -limit, limit)
        steering = _li_clamp(steering, -1.0, 1.0)
        delta = _li_clamp(
            steering - self.last_steering,
            -self.cfg.STEERING_RATE, self.cfg.STEERING_RATE)
        steering = _li_clamp(
            self.last_steering + delta, -1.0, 1.0)
        self.last_steering = steering
        return steering


# [场景] 十字路口通行 / 无保护左转 | 任务：选灯/停车/让行/跟车/转向的完整路口管线
class LiIntersectionController:
    """li.py 路口管线：十字路口通行 / 无保护左转专用。"""

    # [场景] 十字路口通行 / 无保护左转 | 任务：建立路口管线、路径与控制器
    def __init__(self, static, cfg: LiConfig | None = None):
        self.static = static
        self.cfg = cfg or LiConfig()
        self.longitudinal = LiLongitudinalController(self.cfg)
        self.pursuit = LiPurePursuit(self.cfg)
        self._static_path = None
        if getattr(static, "route", None):
            self._static_path = LiPath(static.route)
        self.scene_name = ""
        self._last_used_time = 0.0
        self._last_path = None
        self._path_source = ""
        self._hint = None
        self._route_hint = None
        self._last_signal = None
        self._last_target = 0.0
        self._measure_s = None
        self._base_target = None
        self._base_time = None
        self._last_log = 0.0
        self._sig_last_d_stop = float("inf")
        self._reset_signal_state()

    # [场景] 十字路口通行 / 无保护左转 | 任务：复位信号灯多帧确认与让行状态
    def _reset_signal_state(self):
        self._red_commit = False
        self._red_stopped_since = None
        self._sig_two_stage = False
        self._sig_zebra_done = False
        self._sig_line_done = False
        self._sig_line_s = None
        self._sig_light_id = ""
        self._sig_line_stopped_since = None
        self._sig_red_since = None
        self._sig_forced_go = False
        self._sig_forced_until = 0.0
        self._sig_latch_id = ""
        self._sig_latch_line = None
        self._sig_latch_light_s = None
        self._sig_latch_passed = False
        self._sig_log_last = 0.0
        self._last_signal = None
        self._last_target = 0.0
        self._sig_last_d_stop = float("inf")

    # [场景] 十字路口通行 / 无保护左转 | 任务：刷新路口名称与路径选择所需信息
    def _refresh_scene(self, msg):
        name = str(msg.scene_status.sub_scene_name)
        used = float(msg.scene_status.used_time)
        if name != self.scene_name or used + 0.5 < self._last_used_time:
            if self.scene_name:
                print(f"[场景切换] {self.scene_name} -> {name}")
            self.scene_name = name
            self._hint = None
            self._route_hint = None
            self._base_target = None
            self._base_time = None
            self._reset_signal_state()
            self.longitudinal.reset()
            self.pursuit.reset()
        self._last_used_time = used

    # [场景] 十字路口通行 / 无保护左转 | 任务：选择推荐轨迹或备用左转路径
    def _select_path(self, msg) -> LiPath:
        traj = getattr(msg, "trajectory", None) or []
        if len(traj) >= 2:
            candidate = LiPath(traj)
            if not candidate.is_empty:
                self._path_source = "trajectory"
                return candidate
        if self._static_path is not None and not self._static_path.is_empty:
            self._path_source = "route"
            return self._static_path
        if self._last_path is not None:
            return self._last_path
        return LiPath([(0.0, 0.0), (0.0, 0.0)])

    # [场景] 十字路口通行 / 无保护左转 | 任务：按曲率/限速牌计算基础目标速度
    def _base_speed(self, msg, path: LiPath, ego_s: float,
                    sim_now: float) -> float:
        cfg = self.cfg
        target = min(cfg.INTERSECTION_SPEED, cfg.MAX_SPEED)
        curv_path = path
        s_curv = ego_s
        if (self._static_path is not None
                and not self._static_path.is_empty):
            x0 = float(msg.pose_gnss.pos_x)
            y0 = float(msg.pose_gnss.pos_y)
            rs, rd, ridx = self._static_path.project(
                x0, y0, hint=self._route_hint)
            if abs(rd) < 8.0:
                self._route_hint = ridx
                curv_path = self._static_path
                s_curv = rs
        if curv_path.length > s_curv + 2.0:
            target = curv_path.speed_limit_ahead(
                s_curv + 1.0, 45.0, cfg.LATERAL_ACCEL, 2.5, target)
        if self._base_target is None:
            self._base_target = target
            self._base_time = sim_now
        else:
            dt = (1.0 / 30.0 if self._base_time is None
                  else _li_clamp(sim_now - self._base_time,
                                 1.0 / 120.0, 0.2))
            target = _li_clamp(
                target,
                self._base_target - (4.0 * dt + 0.05),
                self._base_target + (2.5 * dt + 0.05))
            self._base_target = target
            self._base_time = sim_now
        return max(0.0, target)

    # [场景] 十字路口通行 / 无保护左转 | 任务：判断当前灯态是否必须停在线前
    def _must_stop_at_signal(self, msg, measure_path,
                             signal: LiSignalDecision, speed):
        cfg = self.cfg
        state = signal.state
        if state.name == "RED":
            return True, "red"
        if state.name == "YELLOW":
            brake_dist = (speed * speed / (2 * cfg.DECEL)
                          + cfg.YELLOW_EXTRA_DIST)
            return signal.distance_to_stop > brake_dist, "yellow"
        return False, ""

    # [场景] 十字路口通行 / 无保护左转 | 任务：红灯/黄灯停车曲线与绿灯放行约束
    def _signal_constraint(self, msg, path, measure_path, measure_s,
                           ego_s, speed, target):
        cfg = self.cfg
        movement = _li_planned_movement(path, ego_s)
        light_movement = movement
        if "无保护左转" in self.scene_name and movement == _LI_LEFT_TURN:
            light_movement = _LI_STRAIGHT
        ex_, ey_ = measure_path.point_at(measure_s)
        signal = _li_find_signal(
            msg, self.static, measure_path, measure_s, cfg,
            light_movement)
        if signal is not None:
            same_light = (
                signal.light_id == self._sig_latch_id
                and self._sig_latch_light_s is not None
                and abs(signal.s_light - self._sig_latch_light_s) < 5.0)
            if not same_light:
                self._sig_latch_id = signal.light_id
                self._sig_latch_line = signal.s_stop_line
                self._sig_latch_light_s = signal.s_light
                self._sig_latch_passed = False
            elif self._sig_latch_line is not None:
                signal.s_stop_line = self._sig_latch_line
                signal.distance_to_stop = (
                    self._sig_latch_line - measure_s)
            if (not self._sig_latch_passed
                    and self._sig_latch_line is not None
                    and measure_s + self._half_length(msg)
                    > self._sig_latch_line):
                self._sig_latch_passed = True
            if self._sig_latch_passed:
                self._last_signal = signal
                return target, False
        if signal is not None and not self._sig_two_stage:
            zebra_s = _li_first_zebra_s(
                self.static, measure_path, measure_s, signal.s_light)
            if zebra_s is not None:
                line_s = _li_first_stop_line_s(
                    self.static, signal.road_id, measure_path,
                    measure_s, signal.s_light, zebra_s)
                if line_s is not None and 2.0 < line_s - zebra_s < 25.0:
                    self._sig_two_stage = True
                    self._sig_line_s = line_s
                    self._sig_light_id = signal.light_id
        self._last_signal = signal
        if signal is None:
            return target, False
        if self._sig_forced_go:
            return target, False

        must_stop, _reason = self._must_stop_at_signal(
            msg, measure_path, signal, speed)
        gap = cfg.STOP_LINE_MARGIN
        zebra_s = _li_first_zebra_s(
            self.static, measure_path, measure_s, signal.s_light)
        if (zebra_s is not None
                and abs(zebra_s - signal.s_stop_line) < 0.6):
            gap = cfg.ZEBRA_STOP_GAP
        s_stop = signal.s_stop_line - gap - self._half_length(msg)
        d_stop = s_stop - measure_s
        self._sig_last_d_stop = d_stop

        # 无保护左转：停稳后红灯超过 UNPROTECTED_LEFT_WAIT 则按圆形
        # 绿灯放行（先让行对向/横向车流）。
        if signal.state.name == "RED":
            if speed < 0.3 and d_stop < 1.5:
                now_t = float(msg.scene_status.used_time)
                if self._sig_red_since is None:
                    self._sig_red_since = now_t
                if "无保护左转" in self.scene_name:
                    wait_limit = cfg.UNPROTECTED_LEFT_WAIT
                    reason = "无保护左转圆形绿灯"
                else:
                    wait_limit = cfg.SIGNAL_STUCK_WAIT
                    reason = "红灯长时间不变"
                if now_t - self._sig_red_since >= wait_limit:
                    peds = _li_find_pedestrians(
                        msg, measure_path, measure_s, cfg)
                    if not peds or peds[0].ds > 12.0:
                        self._sig_forced_go = True
                        self._sig_forced_until = now_t + 6.0
                        self._sig_red_since = None
                        self._red_commit = False
                        self._sig_zebra_done = True
                        print(f"[信号灯] {reason}，低速谨慎放行")
                        return target, False
                    self._sig_red_since = now_t
            else:
                self._sig_red_since = None
        else:
            self._sig_red_since = None

        # 红灯停车承诺：红灯且距停车点 <20m 时先完成这一脚刹车，
        # 即使到线前变绿也停稳后再走。
        if signal.state.name == "RED" and 0.0 < d_stop < 20.0:
            self._red_commit = True
        if (not must_stop and signal.state.name == "GREEN"
                and self._red_commit):
            d_line_now = signal.s_stop_line - measure_s
            now_t = float(msg.scene_status.used_time)
            if speed < 0.5 and d_stop < 1.0:
                if self._red_stopped_since is None:
                    self._red_stopped_since = now_t
                hold_need = 0.8 if signal.remaining > 4.0 else 0.0
                if now_t - self._red_stopped_since >= hold_need:
                    self._red_commit = False
                    self._red_stopped_since = None
                    self._sig_zebra_done = True
                    self._sig_line_stopped_since = None
                else:
                    must_stop = True
            elif d_line_now < 0.0:
                self._red_commit = False
                self._red_stopped_since = None
                self._sig_zebra_done = True
                self._sig_line_stopped_since = None
            else:
                self._red_stopped_since = None
                must_stop = True

        if not must_stop:
            return target, False

        d_line = signal.s_stop_line - measure_s
        log_now = float(msg.scene_status.used_time)
        if log_now - self._sig_log_last >= 1.0:
            self._sig_log_last = log_now
            print(
                f"[信号灯] 停车 {signal.state.name} "
                f"车头距线={d_line:+.2f}m 速度={speed:.2f}m/s "
                f"剩余={signal.remaining:.1f}s "
                f"停车点距={d_stop:.2f}m")
        if d_stop < -0.3:
            if d_line > 0.0:
                return 0.0, True
            return target, False
        if d_stop <= 0.8:
            return 0.0, True
        required = speed * speed / (2.0 * max(d_stop, 0.1))
        if required > cfg.DECEL:
            return 0.0, True
        target = min(
            target,
            _li_approach_speed(max(d_stop - 0.05, 0.0), cfg.DECEL),
            1.2 * max(d_stop, 0.0) + 0.35,
        )
        return max(0.0, target), True

    # [场景] 十字路口通行 / 无保护左转 | 任务：处理第二条停止线的二次停车
    def _second_stop_constraint(self, msg, _measure_path, measure_s,
                                speed, target):
        """斑马线停车并绿灯起步后，在真正停止线前 0~3m 再停一次。"""
        if self._sig_forced_go:
            return target, False
        if not (self._sig_two_stage and self._sig_zebra_done
                and not self._sig_line_done
                and self._sig_line_s is not None):
            return target, False
        s_stop = (self._sig_line_s - self.cfg.STOP_LINE_MARGIN
                  - self._half_length(msg))
        d_stop = s_stop - measure_s
        if d_stop < -0.5:
            self._sig_line_done = True
            return target, False
        now_t = float(msg.scene_status.used_time)
        if d_stop <= 0.8 or (speed < 0.25 and d_stop < 1.0):
            if speed < 0.25 and d_stop < 1.0:
                if self._sig_line_stopped_since is None:
                    self._sig_line_stopped_since = now_t
                if now_t - self._sig_line_stopped_since >= 0.6:
                    self._sig_line_done = True
                    light_state = self._signal_state_by_id(
                        msg, self._sig_light_id)
                    if light_state == "RED":
                        return 0.0, True
                    return target, False
            return 0.0, True
        self._sig_line_stopped_since = None
        return min(
            target,
            _li_approach_speed(max(d_stop - 0.05, 0.0),
                               self.cfg.DECEL)), True

    @staticmethod
    # [场景] 十字路口通行 / 无保护左转 | 任务：按信号灯 id 查当前灯态
    def _signal_state_by_id(msg, light_id: str):
        for group in getattr(msg, "traffic_light_groups", []):
            for light in group.traffic_lights:
                if str(getattr(light, "id", "")) == light_id:
                    return light.straight_state.name
        return None

    # [场景] 十字路口通行 / 无保护左转 / 有行人右转 | 任务：行人走廊/预测碰撞约束，必要时刹停
    def _pedestrian_constraint(self, msg, path, ego_s, target):
        peds = _li_find_pedestrians(msg, path, ego_s, self.cfg)
        if not peds:
            return target, False
        nearest = peds[0]
        if nearest.ds > self.cfg.PEDESTRIAN_HORIZON:
            return target, False
        d = max(nearest.ds - 4.0, 0.0)
        target = min(
            target, _li_approach_speed(d, self.cfg.DECEL))
        if nearest.ds < 5.0:
            return 0.0, True
        return max(0.0, target), True

    # [场景] 十字路口通行 / 无保护左转 | 任务：路口内对横向/对向车流的让行判断
    def _intersection_yield(self, msg, path, measure_s, ego_s, target):
        movement = _li_planned_movement(path, ego_s)
        signal = self._last_signal
        if (signal is not None and signal.state.name == "GREEN"
                and movement != _LI_LEFT_TURN):
            return target, False
        cross = _li_cross_traffic_ahead(msg, path, ego_s, self.cfg)
        if not cross:
            return target, False
        nearest = cross[0]
        if nearest.ds > self.cfg.INTERSECTION_HORIZON:
            return target, False
        if signal is not None:
            s_stop = (signal.s_stop_line - self.cfg.STOP_LINE_MARGIN
                      - self._half_length(msg))
            d_stop = s_stop - measure_s
            if d_stop > 0.3:
                return min(
                    target,
                    _li_approach_speed(d_stop - 0.05,
                                       self.cfg.DECEL)), True
            return 0.0, True
        return min(target, max(0.0, nearest.ds - 6.0)), True

    # [场景] 十字路口通行 / 无保护左转 | 任务：按前车间距限制目标速度
    def _follow_constraint(self, msg, path, ego_s, speed, target,
                           sim_now):
        """路口内跟车/防撞（li.py 非跟随场景分支）。"""
        leads = _li_find_leads(msg, path, ego_s, self.cfg)
        if not leads:
            return target, False
        lead = leads[0]
        raw_gap = lead.gap
        if raw_gap < self.cfg.SAFETY_GAP:
            return 0.0, True
        cap = lead.speed + _li_approach_speed(
            max(raw_gap - self.cfg.SAFETY_GAP, 0.0), self.cfg.DECEL)
        target = min(target, cap)
        return max(0.0, target), (
            lead.speed < 0.3
            and raw_gap < self.cfg.SAFETY_GAP + 2.5)

    @staticmethod
    # [场景] 十字路口通行 / 无保护左转 | 任务：返回自车半车长
    def _half_length(msg) -> float:
        return float(msg.main_vehicle.length) * 0.5

    # [场景] 十字路口通行 / 无保护左转 | 任务：输出满刹停车指令
    def _brake(self) -> VehicleControl:
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        vc.throttle = 0.0
        vc.brake = 1.0
        return vc

    # [场景] 十字路口通行 / 无保护左转 | 任务：按规划转向打左/右转向灯
    def _blinkers(self, path: LiPath, ego_s: float):
        movement = _li_planned_movement(path, ego_s)
        if movement == _LI_LEFT_TURN:
            return True, False
        if movement == _LI_RIGHT_TURN:
            return False, True
        return False, False

    # [场景] 十字路口通行 / 无保护左转 | 任务：周期输出路口管线遥测
    def _log(self, msg, path, ego_s, ego_d, speed, target, vc):
        now = float(msg.scene_status.used_time)
        if now - self._last_log < 1.0:
            return
        self._last_log = now
        sig = self._last_signal
        sig_text = sig.state.name if sig is not None else "None"
        print(
            f"[LI路口] {self.scene_name} speed={speed:.2f} "
            f"target={target:.2f} signal={sig_text} "
            f"d_stop={self._sig_last_d_stop:.1f} "
            f"cross={ego_d:+.2f} thr={vc.throttle:.2f} "
            f"brk={vc.brake:.2f} steer={vc.steering:+.2f}")

    # [场景] 十字路口通行 / 无保护左转 | 任务：每帧串联选路径→限速→约束→控制→日志
    def step(self, msg) -> VehicleControl:
        self._refresh_scene(msg)
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        speed = abs(float(msg.main_vehicle.speed))
        sim_now = float(msg.scene_status.used_time)
        path = self._select_path(msg)
        hint = self._hint if path is self._last_path else None
        ego_s, ego_d, idx = path.project(x, y, hint=hint)
        self._hint = idx
        self._last_path = path
        if path.is_empty:
            return self._brake()
        measure_path = path
        measure_s = ego_s
        if (self._static_path is not None
                and not self._static_path.is_empty):
            rs, rd, ridx = self._static_path.project(
                x, y, hint=self._route_hint)
            if abs(rd) < 8.0:
                self._route_hint = ridx
                measure_path = self._static_path
                measure_s = rs
        self._measure_s = measure_s
        target = self._base_speed(msg, path, ego_s, sim_now)
        target, _ = self._signal_constraint(
            msg, path, measure_path, measure_s, ego_s, speed, target)
        target, _ = self._second_stop_constraint(
            msg, measure_path, measure_s, speed, target)
        target, _ = self._pedestrian_constraint(
            msg, path, ego_s, target)
        target, _ = self._intersection_yield(
            msg, path, measure_s, ego_s, target)
        target, _ = self._follow_constraint(
            msg, path, ego_s, speed, target, sim_now)
        if self._sig_forced_go and sim_now < self._sig_forced_until:
            target = min(target, self.cfg.SIGNAL_STUCK_SPEED)
        self._last_target = max(0.0, target)
        if self._last_target < 0.05:
            vc = self._brake()
        else:
            vc = VehicleControl()
            vc.gear = GearMode.DRIVE
            vc.throttle, vc.brake = self.longitudinal.command(
                speed, self._last_target, sim_now)
            vc.steering = self.pursuit.command(
                msg, path, ego_s, speed,
                cross_track=ego_d, cross_gain=0.10)
            vc.left_blinker_on, vc.right_blinker_on = self._blinkers(
                path, ego_s)
        self._log(msg, path, ego_s, ego_d, speed, self._last_target, vc)
        return vc


# [通用] 感知工具 | 任务：把前车速度向量转换为标量车速
def front_speed_scalar(front) -> float:
    """前车速度标量（ObstacleInfo 只有 vel_x/vel_y/vel_z）。"""
    return math.hypot(front.vel_x, front.vel_y)


# ============================ 入口 ============================
_current_api: SceneAPI | None = None


# [入口] 热键 | 任务：空格键重开当前场景元素
def _retry_current():
    """重开当前场景元素（热键 Space）。"""
    if _current_api is not None:
        _current_api.retry_level()


# [入口] 热键 | 任务：N 键跳过当前场景元素
def _skip_current():
    """跳过当前场景元素（热键 N）。"""
    if _current_api is not None:
        _current_api.skip_level()


# [入口] 单场景运行 | 任务：连接场景→逐帧决策下发→结束时输出报告
def run_one_scene():
    """连接一个场景并运行到场景结束；结束后返回，由常驻循环重新连接。"""
    global _current_api
    api = SceneAPI()
    api.connect()
    _current_api = api
    static = api.get_scene_static_data()

    controller = SingleCarController()
    controller.init_scene(static)
    try:
        for msg, frames in api.main_loop():
            vc = controller.decide(msg)
            api.set_vehicle_control(vc)
    finally:
        try:
            controller.report()
        except Exception:
            traceback.print_exc()
        _current_api = None
        print("[结束] 场景结束，等待下一个场景")


# [入口] 主程序 | 任务：注册热键并进入常驻模式，连续运行赛题场景
def main():
    print("[controller] single_car_controller(2).py | "
          "垂直泊车=车尾先入+倒车入库+白线保护")

    if keyboard is not None:
        try:
            keyboard.add_hotkey("space", _retry_current)  # 重开
            keyboard.add_hotkey("n", _skip_current)       # 跳关
            print("[热键] 空格=重开当前元素，N=跳关")
        except Exception:
            print("[提示] 热键注册失败（可能需要管理员权限），继续运行")

    if not Config.RESIDENT_MODE:
        run_one_scene()
        return

    print("进入常驻模式：场景结束后自动等待下一个场景，Ctrl+C 退出")
    try:
        while True:
            try:
                run_one_scene()
            except KeyboardInterrupt:
                raise
            except Exception:
                print("[异常] 场景运行失败：")
                traceback.print_exc()
                time.sleep(1.0)
    except KeyboardInterrupt:
        print("收到 Ctrl+C，退出")


if __name__ == "__main__":
    main()



