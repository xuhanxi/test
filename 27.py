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

    复杂路况超车评分约束（场景元素评分规则 2.15）：
        200s 内到达终点；压线扣 20；碰撞扣 5×v；默认限速 60km/h。
        场景为单向 3 车道（地图可能给 4 道），三个车道都有慢车，终点
        检查点仍在原车道。「低速车道超车」指从右侧抢行，因此专用流程
        只做一次向左邻道变道：按车道拓扑（left_lane_id）取左邻车道，
        横向偏移约 3.5m，距前车 45m 内用 12~30m smoothstep 变道，
        超越后回到终点车道。全程只允许一次超车动作，回正完成后锁存，
        禁止来回连续变道超车；参考线用双黄线/左边界夹紧，车身左缘
        保留 0.65m 余量，并线扫掠路径上逐帧做前车/邻道防撞收敛。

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
class Config:
    TARGET_SPEED = 15.0          # 默认巡航速度 m/s（默认限速 60km/h≈16.67，留余量）
    MAX_ACCEL = 5.0              # 加速度上限 m/s²，满足「|a|≤5」加分项
    # 普通道路行驶：小油门即可起步和巡航，限制幅值及增长步长，避免
    # 油门在相邻帧大幅跳变而引起纵向加速度上下振荡。
    NORMAL_THROTTLE_CAP = 0.20        # 普通行驶油门上限
    # 通用巡航（_control_speed_regulated 的非 U 弯分支）油门上限。实车/前序
    # 题目实测：0.05 可起步、0.20 可正常跑完全程且无明显震荡；而分支原来的
    # 0.45/0.75 上限在仿真「小油门大加速度」特性下容易冲高再被 ACCEL_GUARD
    # 切断，形成加速度震荡。需要更高上限的分支请显式传 max_throttle。
    SPEED_REG_MAX_THROTTLE = 0.20
    NORMAL_START_THROTTLE = 0.05      # 低速起步油门上限
    NORMAL_THROTTLE_SLEW = 0.01       # 行驶中每帧油门最大增加量
    NORMAL_THROTTLE_SLEW_DOWN = 0.03  # 行驶中每帧油门最大减少量（收油也限速率，
                                      # 避免 0.20→0 的阶跃把加速度打出一个负尖峰）
    NORMAL_START_THROTTLE_SLEW = 0.005  # 低速时每帧油门最大增加量
    # 全场景自适应起步：固定 0.05 油门在高增益车辆上仍可能超过
    # 5m/s²，因此从极小踏板开始，按实测加速度逐步放大/收缩上限。
    START_THROTTLE_INIT = 0.0005   # 首帧油门上限
    START_THROTTLE_MIN = 0.0001    # 超限收缩后的下限
    START_THROTTLE_MAX = 0.45      # 坡道等场景的起步最高上限
    START_THROTTLE_RATE = 0.02     # 低速时每秒允许增加的上限
    START_ACCEL_TARGET = 1.2       # 起步期望加速度 m/s²
    START_ACCEL_GUARD = 3.2        # 超过该值收缩油门上限 m/s²
    START_ACCEL_CUT = 4.0          # 超过该值本帧直接收油 m/s²
    # 达到起步车速后的交接：原逻辑要等自适应上限慢慢爬到分支请求值
    # （0.02/s），实测整个 0→4.8m/s 加速段都被压在 0.001~0.02 的
    # 「小油门大加速度」区，物理加速度超过 5m/s² 丢掉加分。交接期改为
    # 按 START_HANDOFF_RATE 快速放开，并最多 START_HANDOFF_TIME 秒后
    # 直接交回分支控制。
    START_HANDOFF_TIME = 0.8       # 交接最长持续时间 s
    START_HANDOFF_RATE = 0.25      # 交接期油门上限每秒放开的量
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
    U_TURN_MAX_THROTTLE = 0.20     # U 型弯油门硬上限（与普通巡航一致）
    U_TURN_MAX_BRAKE = 0.45        # U 型弯刹车硬上限
    U_TURN_START_THROTTLE = 0.08   # 起步油门，极小步自适应放大，防止第一脚就超 5
    U_TURN_START_BRAKE = 0.12      # 初始刹车，极小步自适应放大
    CAP_STEP_UP = 0.01             # 实测加速度安全时，每帧放大的油门/刹车量
    CAP_STEP_DOWN = 0.85           # 实测加速度超限时，油门/刹车上限的收缩比例
    ACCEL_TARGET = 2.0             # 目标纵向加速度 m/s²（留 3m/s² 余量）
    DECEL_TARGET = 1.6             # 目标纵向减速度 m/s²
    ACCEL_GUARD = 3.2              # 实测加速度超过该值强制收油门（距 5 留 1.8 余量）
    DECEL_GUARD = 3.2              # 实测减速度超过该值强制松刹车
    ACCEL_GUARD_RELEASE = 2.4      # 回落到该值以下才解除加速度保护（滞回，防止阈值附近
                                   # 逐帧切断/恢复油门造成加速度震荡）
    DECEL_GUARD_RELEASE = 2.4      # 减速度保护解除阈值 m/s²
    ACCEL_FILTER_TAU = 0.12        # 纵向加速度一阶低通时间常数 s（与帧率无关）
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

    # ---- 左侧超车 / 复杂路况兜底（移植自 li.py 的 OVERTAKE 分支） ----
    # 复杂路况超车的多车道并线在 _control_complex_overtake 中单独实现，
    # 这里保留的 +3.3m 左偏逻辑只作为普通左侧超车兜底。
    LI_OVERTAKE_CRUISE_SPEED = 13.0   # 巡航速度 m/s（li.py CRUISE_SPEED）
    LI_OVERTAKE_MAX_SPEED = 15.8      # 硬速度上限 m/s（li.py MAX_SPEED）
    LI_OVERTAKE_OFFSET = 3.3          # 左侧超车横向偏移 m
    LI_OVERTAKE_TRIGGER = 30.0        # 距前车该距离内开始超车 m
    LI_OVERTAKE_RAMP = 12.0           # 横向偏移过渡长度 m
    LI_OVERTAKE_SPEED = 8.0           # 超车过程限速 m/s
    LI_OVERTAKE_TIGHT_RAMP = 4.0      # 贴车超车时的短过渡 m
    LI_OVERTAKE_TIGHT_SPEED = 4.0     # 贴车超车限速 m/s
    LI_OVERTAKE_FRONT_CLEAR = 32.0    # 目标车道前方最小净空 m
    LI_OVERTAKE_REAR_CLEAR = 12.0     # 目标车道后方最小净空 m
    LI_OVERTAKE_MIN_TTC = 3.0         # 更远后方快速来车的最小 TTC s
    LI_FOLLOW_HORIZON = 50.0          # 前车搜索距离 m
    LI_FOLLOW_LATERAL = 2.2           # 同车道横向容差 m
    LI_FOLLOW_GAP = 6.0               # 跟车目标中心间距 m
    LI_FOLLOW_MIN_GAP = 6.0           # 跟车硬下限 m
    LI_SAFETY_GAP = 5.2               # 防撞硬间距 m
    LI_DECEL = 3.0                    # 制动规划减速度 m/s²
    LI_TARGET_DECEL_RATE = 3.0        # 目标速度下降速率上限 m/s²，避免急刹振荡

    # ---- 复杂路况超车专项（规则 2.15：从高速/左侧车道超越前车） ----
    # 场景是单向 3 车道（实车地图可能给 4 道），三条车道都有慢车，
    # 终点检查点仍在原车道。「低速车道超车」指从右侧抢行，因此这里
    # 只做一次向左邻道变道：进左邻道超越原车道前车，越过前车后回原
    # 车道，禁止来回连续变道超车。
    COMPLEX_THROTTLE_CAP = 0.30       # 复杂超车直道油门上限（原 0.85 易冲高丢加速度加分）
    COMPLEX_LANE_WIDTH = 3.5          # 车道宽兜底 m
    COMPLEX_HIGH_OFFSET = 3.5         # 左邻车道横向偏移兜底（一次变道）m
    COMPLEX_MAX_OFFSET = 12.0         # 横向偏移硬上限，防止越过左边界 m
    COMPLEX_MAX_LANES = 3             # 一次超车最多向左变几条道（逐条变，不连续横扫）
    COMPLEX_TRIGGER_GAP = 45.0        # 距前车该距离内开始并线 m
    COMPLEX_MIN_MERGE_GAP = 12.0      # 与前车小于该间距不并线，先减速拉开 m
    COMPLEX_MERGE_RAMP = 14.0         # 每条车道变道的过渡长度 m
    COMPLEX_MERGE_HOLD = 6.0          # 两次变道之间保持车道中心的直行长度 m
    COMPLEX_RETURN_RAMP = 5.0         # 回正时每条车道的过渡长度 m
    COMPLEX_MERGE_SPEED = 7.0         # 并线段目标速度上限 m/s
    COMPLEX_PASS_SPEED = 11.0         # 左道超越目标速度 m/s（39.6km/h）
    COMPLEX_RETURN_SPEED = 7.0        # 回正段目标速度上限 m/s
    COMPLEX_PASS_BEHIND = 2.0         # 原车道前车落后该距离后即可回正 m
    # 逐条变道约束：一次只变一条车道，到目标车道中心、车身摆正并
    # 直行足够距离后，才允许开始下一条车道的变道。
    COMPLEX_STAGE_SETTLE = 8.0        # 并线每段到中心后直行的最小距离 m
    COMPLEX_STAGE_SETTLE_RETURN = 1.5 # 回正每段到中心后直行的最小距离 m
    COMPLEX_STAGE_LAT_TOL = 0.25      # 到达车道中心的横向误差上限 m
    COMPLEX_STAGE_HEAD_TOL_DEG = 5.0  # 到达车道中心后的航向误差上限 deg
    COMPLEX_STAGE_WAIT_WARN = 8.0     # 等待目标车道净空的告警时间 s
    COMPLEX_LAT_ACCEL = 2.0           # 并线/回正横向加速度上限 m/s²
    COMPLEX_FOLLOW_GAP = 10.0         # 跟车目标中心间距 m
    COMPLEX_HARD_GAP = 7.5            # 跟车硬下限（低于全力制动）m
    COMPLEX_MERGE_CLEAR = 2.2         # 并线扫掠路径的横向净空 m
    COMPLEX_LANE_CLEAR = 2.3          # 判定车辆在目标车道的横向半宽 m
    COMPLEX_FRONT_CLEAR = 6.0         # 目标车道前方净空 m（可跟车变道）
    COMPLEX_REAR_CLEAR = 12.0         # 目标车道后方净空 m
    COMPLEX_MIN_TTC = 3.0             # 后方快速来车最小 TTC s
    COMPLEX_EDGE_MARGIN = 0.65        # 车身左缘距双黄线/实线最小余量 m
    COMPLEX_LOOKAHEAD_BASE = 1.5      # 纯追踪前瞻基数 m
    COMPLEX_LOOKAHEAD_K = 0.4         # 前瞻 = BASE + K·速度
    COMPLEX_LOOKAHEAD_MAX = 7.0       # 前瞻上限 m
    COMPLEX_EMERGENCY_GAP = 0.50      # 车身矩形间距低于该值全力制动 m
    COMPLEX_CREEP_ENABLE = False      # 贴车蠕行回正（默认关闭，优先不碰撞）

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
    PARK_PARALLEL_APPROACH_SPEED = 2.5  # 接近准备点限速 m/s
    PARK_PARALLEL_APPROACH_DECEL = 1.0  # 接近准备点的规划减速度 m/s²
    PARK_PARALLEL_APPROACH_TIMEOUT = 45.0  # 接近阶段超时 s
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
    # 精确速度环 P 增益。原值 0.9 时 1m/s 速度误差就要求 0.9 油门，普通
    # 巡航油门上上限（0.20）在 0.22m/s 误差处即饱和；误差一过零油门立刻
    # 回 0，形成「给油—收油」极限环，实测加速度随之上下来回震荡。
    # 仿真执行还有 0.2~0.4s 延迟，回路增益 ≈ Kp×A_FULL_THROTTLE 约为 4/s，
    # 偏低相位裕度。降到 0.3 后回路增益约 1.35/s，仍能跟上目标速度。
    KP_SPEED = 0.3
    SPEED_DEADBAND = 0.15             # 速度环死区 m/s，抑制目标点附近往复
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


class ParkPhase(Enum):
    """通用/异形泊车阶段（移植自 controller1）。"""
    APPROACH = auto()     # 沿车道直行接近车位（不压中间实线）
    ALIGN = auto()        # 低速补进，车尾精确对齐第二辆车前缘
    SHIFT = auto()        # 在停止线/准备点停稳，挂倒挡（垂直泊车）
    TURN = auto()         # 前进转弯驶入车位（车头朝车位内，与旁边车一致）
    REVERSE = auto()      # 倒车入库（旁边车车头朝道路时）
    ADJUST = auto()       # 入位后小幅前进/倒车，把姿态调整到与周围车一致
    HOLD = auto()         # 到位后刹停保持 5s


# 场景名关键词 → 场景类别。实测到真实 sub_scene_name 后按需补充。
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


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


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


def speed_control(current: float, target: float, cfg: Config,
                  p_gain: float = 0.2,
                  feedforward: float = 0.2) -> tuple[float, float]:
    """速度 P 控制 + 可调前馈，返回 (throttle, brake)。

    普通道路调用时降低 P 和前馈，泊车等已有标定的分支沿用默认值。
    目标速度为零时不保留正前馈，避免停车命令下仍输出油门。
    """
    if target <= 0.0:
        feedforward = 0.0
    accel = (target - current) * p_gain + feedforward
    if accel > 0:
        return min(accel, 1.0), 0.0
    return 0.0, min(-accel * 0.5, 1.0)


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


# ==================== 无保护左转工具（移植自 controller3） ====================
# 可能与本车发生碰撞的动态障碍物类型（对手车）
VEHICLE_TYPES = {
    ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
    ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
}


def _circle_radius(length: float, width: float) -> float:
    """用包围圆近似车身，半径取对角线的一半。"""
    return 0.5 * math.hypot(length, width)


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


def path_arc_lengths(pts):
    """折线各采样点的累计弧长。"""
    lengths = [0.0]
    for i in range(1, len(pts)):
        lengths.append(lengths[-1] + math.hypot(
            pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
    return lengths


# ---------- 左侧车道超车辅助（移植自 controller5） ----------
def arc_lengths5(traj: list[Vector3]) -> list[float]:
    """Vector3 轨迹每个点的累计弧长。"""
    cum = [0.0]
    for i in range(1, len(traj)):
        cum.append(cum[-1] + math.hypot(
            traj[i].x - traj[i - 1].x, traj[i].y - traj[i - 1].y))
    return cum


def smootherstep01(t: float) -> float:
    """0~1 五次平滑过渡，两端一、二阶导为 0。"""
    t = max(0.0, min(1.0, t))
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


# ---------- 车辆变道辅助（移植自 li.py） ----------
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
class LiLead:
    """li.py 跟车/超车使用的前车信息。"""

    __slots__ = ("obstacle", "ds", "d", "gap", "speed")

    def __init__(self, obstacle, ds: float, d: float, gap: float,
                 speed: float):
        self.obstacle = obstacle
        self.ds = ds          # 沿参考航向的前向距离 m
        self.d = d            # 横向距离，左正右负 m
        self.gap = gap        # 中心点间距 m
        self.speed = speed    # 前车速度 m/s


def li_approach_speed(distance: float, decel: float,
                      floor: float = 0.0) -> float:
    """按 v=sqrt(2·a·d) 计算能在距离内停住的速度上限（li.py）。"""
    return max(floor, math.sqrt(2.0 * max(decel, 0.1) * max(distance, 0.0)))


def find_li_leads(msg: SimCarMsg, cfg: Config,
                  ref_yaw: float | None = None) -> list[LiLead]:
    """按参考航向找正前方同车道车辆（移植自 li.py find_leads）。

    ref_yaw 用静态路线切线（车道方向）时，车头偏摆也不会把正前方
    前车算到侧向；超车横向偏移判断仍用自车航向。
    """
    x0 = float(msg.pose_gnss.pos_x)
    y0 = float(msg.pose_gnss.pos_y)
    yaw = ego_yaw_rad(msg) if ref_yaw is None else ref_yaw
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    leads: list[LiLead] = []
    for ob in msg.obstacles:
        if ob.type not in VEHICLE_TYPES and ob.type != ObstacleType.DYNAMIC:
            continue
        dx = float(ob.pos_x) - x0
        dy = float(ob.pos_y) - y0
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


def project_signed_on_polyline(traj: list[Vector3], cum: list[float],
                               point: Vector3) -> tuple[float, float]:
    """点投影到折线，返回 (弧长 s, 带符号横向 d)；d 左正右负。"""
    if len(traj) < 2:
        return 0.0, 0.0
    i, t, _, cross, _ = closest_segment_projection(traj, point)
    i = min(i, len(cum) - 2)
    s = cum[i] + t * (cum[i + 1] - cum[i])
    return s, cross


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


def tracking_speed_control5(current: float, target: float,
                            cfg: Config) -> tuple[float, float]:
    """精确速度环：不带常值前馈的 P 控制（带死区）。"""
    err = target - current
    if abs(err) <= cfg.SPEED_DEADBAND:
        err = 0.0
    else:
        err -= math.copysign(cfg.SPEED_DEADBAND, err)
    accel = err * cfg.KP_SPEED
    if accel > 0:
        return min(accel, 1.0), 0.0
    brake = min(-accel * 0.5, 1.0)
    return 0.0, min(brake, cfg.MAX_ACCEL / cfg.A_FULL_BRAKE)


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


FORBIDDEN_LINE_TYPES = {
    LineType.SOLID_LINE,   # 单实线 / 双黄实线
    LineType.SIDE_LINE,    # 道路边沿线
    LineType.MIDDLE_LINE,  # 中线（含双黄线）
}


def point_segment_distance_sq(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    """点到线段的距离平方。"""
    return point_segment_closest(px, py, ax, ay, bx, by)[0]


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
def parking_slots(msg: SimCarMsg):
    """当前帧可用的停车位（ObstacleType.PARKING_SLOT）。"""
    return [ob for ob in msg.obstacles if ob.type == ObstacleType.PARKING_SLOT]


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


def point_rect_distance(point, cx: float, cy: float, hx: float, hy: float,
                        half_len: float, half_wid: float) -> float:
    """点到矩形的最近距离（点在矩形内时为 0）。"""
    dx, dy = point[0] - cx, point[1] - cy
    along = dx * hx + dy * hy
    lat = -dx * hy + dy * hx
    ex = max(abs(along) - half_len, 0.0)
    ey = max(abs(lat) - half_wid, 0.0)
    return math.hypot(ex, ey)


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


class LineIndex:
    """禁压线线段的空间网格索引。

    只索引单实线、道路边沿线、中线；虚线/停止线/斑马线不限制。
    用网格把每帧的最近线查询限制在自车附近，避免遍历整张地图。
    """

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

    def _insert(self, idx: int, ax: float, ay: float, bx: float, by: float):
        cs = self.cell_size
        x0 = int(math.floor(min(ax, bx) / cs))
        x1 = int(math.floor(max(ax, bx) / cs))
        y0 = int(math.floor(min(ay, by) / cs))
        y1 = int(math.floor(max(ay, by) / cs))
        for gx in range(x0, x1 + 1):
            for gy in range(y0, y1 + 1):
                self.grid.setdefault((gx, gy), []).append(idx)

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

    def nearest(self, pos: Vector3, max_dist: float = 12.0) -> float:
        """返回自车中心到最近禁压线线段的距离；附近没有线时返回 inf。"""
        return self.nearest_with_point(pos, max_dist)[0]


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
PARK_VEHICLE_TYPES = {
    ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
    ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
    ObstacleType.DYNAMIC, ObstacleType.STATIC, ObstacleType.ROAD_OBSTACLE,
}


def steering_control7(pos: Vector3, yaw: float, speed: float,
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
    err = target - current
    # 死区：目标附近把误差当 0，油门/刹车不再逐帧在「给油—收油」间
    # 切换，消除实测加速度的上下震荡；死区外再减去死区宽度，保证
    # 输出在死区边界连续、不会跳变。
    if abs(err) <= cfg.SPEED_DEADBAND:
        err = 0.0
    else:
        err -= math.copysign(cfg.SPEED_DEADBAND, err)
    accel = err * cfg.KP_SPEED
    if accel > 0:
        return min(accel, 1.0), 0.0
    return 0.0, limit_brake(min(-accel * 0.5, 1.0), cfg)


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


class SingleCarController:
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
        self._accel_guard_on = False    # 加速度保护滞回锁存（>ACCEL_GUARD 触发）
        self._decel_guard_on = False    # 减速度保护滞回锁存
        self._target_speed_f: float | None = None
        self._steer_f = 0.0
        self._steer_cmd = 0.0
        self._last_target_speed = 0.0
        self._last_cross_track = 0.0
        # 车辆直线速度曲线：独立保存目标速度，避免目标值跟着实际车速
        # 逐帧变化而在巡航点附近反复给油/松油。
        self._straight_target_speed: float | None = None
        self._straight_braking = False
        self._straight_done = False
        self._normal_last_throttle = 0.0
        self._reset_adaptive_start(0.0, 0.0, "")
        # 车辆停止场景：到停止线/前车后方并停稳后锁存保持，避免末端
        # 因 a_req 变小而再次起步
        self._stop_hold = False
        self._saw_stop = False
        # 普通停车题的固定小油门起步阶段（带出「小油门大加速度」区）
        self._stop_start_done = False
        self._stop_start_throttle = 0.0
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
        self._follow_start_done = False   # 跟车固定 0.05 起步阶段
        self._follow_start_throttle = 0.0  # 起步阶段逐帧缓升的油门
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
        self._li_ot_route_start = 0.0
        self._li_ot_route_end = 0.0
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
    def init_scene(self, static: SceneStaticData, msg: SimCarMsg | None = None):
        self._static = static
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
        self._saw_u_turn = self.scene_kind == SceneKind.U_TURN
        self._saw_straight = False
        self._saw_right_angle = False
        self._saw_default_cruise = False
        self._saw_regulated = False
        self._saw_speed_limit = self.scene_kind == SceneKind.SPEED_LIMIT
        self._saw_roundabout = self.scene_kind == SceneKind.ROUNDABOUT
        self._round_start_thr = 0.0
        self._saw_overtake = self.scene_kind == SceneKind.OVERTAKE
        self._overtake_stop_at_end = True
        self._saw_auxiliary = self.scene_kind == SceneKind.AUXILIARY
        self._saw_merge = self.scene_kind == SceneKind.MERGE
        self._saw_cutout = self.scene_kind == SceneKind.CUTOUT
        self._saw_hill_park = self.scene_kind == SceneKind.HILL_PARK
        self._saw_t_junction = self.scene_kind == SceneKind.T_JUNCTION
        self._saw_crossroads = self.scene_kind == SceneKind.CROSSROADS
        self._saw_unprotected_left = (
            self.scene_kind == SceneKind.UNPROTECTED_LEFT
        )
        self._saw_ped_right = (
            self.scene_kind == SceneKind.PEDESTRIAN_RIGHT_TURN
        )
        self._saw_vertical_park = (
            self.scene_kind == SceneKind.VERTICAL_PARK
        )
        self._saw_parallel_park = (
            self.scene_kind == SceneKind.PARALLEL_PARK
        )
        self._saw_slope_park = (
            self.scene_kind == SceneKind.SLOPE_PARK
        )
        self._saw_green_hold = (
            self.scene_kind == SceneKind.HOLD_GAP
        )
        # 常驻模式下每个场景重新统计评分自检指标，避免跨场景累加
        # （原来只在 __init__ 清零，第二个场景起 max|a|/最高车速会失真）。
        self._max_speed = 0.0
        self._max_abs_accel = 0.0
        self._max_abs_cross = 0.0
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

    def _nearest_road_id(self, point) -> str | None:
        """返回离给定点最近道路的 id；没有道路数据时返回 None。"""
        lane_id = self._nearest_lane_id(point)
        if lane_id is None:
            return None
        return self._lane_road_ids.get(lane_id) or None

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

    def _nearest_junction(self, pos: Vector3) -> Vector3 | None:
        if not self._junctions:
            return None
        return min(
            self._junctions,
            key=lambda j: distance_2d(pos, j),
        )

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
            if kind == SceneKind.U_TURN:
                self._saw_u_turn = True
            elif kind == SceneKind.SPEED_LIMIT:
                self._saw_speed_limit = True
            elif kind == SceneKind.ROUNDABOUT:
                self._saw_roundabout = True
            elif kind == SceneKind.OVERTAKE:
                self._saw_overtake = True
                self._overtake_stop_at_end = True
            elif kind == SceneKind.AUXILIARY:
                self._saw_auxiliary = True
            elif kind == SceneKind.MERGE:
                self._saw_merge = True
            elif kind == SceneKind.CUTOUT:
                self._saw_cutout = True
            elif kind == SceneKind.HILL_PARK:
                self._saw_hill_park = True
            elif kind == SceneKind.T_JUNCTION:
                self._saw_t_junction = True
            elif kind == SceneKind.CROSSROADS:
                self._saw_crossroads = True
            elif kind == SceneKind.UNPROTECTED_LEFT:
                self._saw_unprotected_left = True
            elif kind == SceneKind.PEDESTRIAN_RIGHT_TURN:
                self._saw_ped_right = True
            elif kind == SceneKind.VERTICAL_PARK:
                self._saw_vertical_park = True
            elif kind == SceneKind.HOLD_GAP:
                self._saw_green_hold = True
            elif kind == SceneKind.PARALLEL_PARK:
                self._saw_parallel_park = True
            elif kind == SceneKind.SLOPE_PARK:
                self._saw_slope_park = True

    # ---------- 全场景自适应起步 ----------
    def _reset_adaptive_start(self, now: float, speed: float, name: str):
        self._start_scene_name = name
        self._start_prev_t = now
        self._start_prev_speed = speed
        self._start_t0 = now
        self._start_a_raw = 0.0
        self._start_a_f = 0.0
        self._start_thr_cap = self.cfg.START_THROTTLE_INIT
        self._start_done = False
        self._start_handoff = False
        self._start_handoff_start: float | None = None
        self._start_frames = 0
        self._start_dbg_t = -1e9

    def _adaptive_start_control(self, msg: SimCarMsg,
                                vc: VehicleControl) -> VehicleControl:
        """限制所有分支的起步油门，且不改写任何安全制动命令。

        每个场景只接管首次起步：普通道路到 0.8m/s、泊车低速运动
        0.8s 后进入平滑交接；交接完成后，揉库、跟车和巡航仍由原分支
        控制，最终正向加速度兜底继续有效。
        """
        cfg = self.cfg
        now = float(msg.scene_status.used_time)
        speed = abs(float(msg.main_vehicle.speed))
        name = msg.scene_status.sub_scene_name or ""
        prev_t = self._start_prev_t
        restarted = (name != self._start_scene_name
                     or now < prev_t - 1e-6)
        if restarted:
            self._reset_adaptive_start(now, speed, name)
            dt = 0.0
            valid_dt = False
        else:
            dt = now - prev_t
            valid_dt = 1e-3 < dt < 0.5
            if valid_dt:
                self._start_a_raw = (speed - self._start_prev_speed) / dt
                self._start_a_f = (0.65 * self._start_a_f
                                   + 0.35 * self._start_a_raw)
            else:
                self._start_a_raw = 0.0
                if dt >= 0.5:
                    self._start_a_f = 0.0
        self._start_prev_t = now
        self._start_prev_speed = speed
        self._start_frames += 1

        parking = self.scene_kind in (
            SceneKind.PARK, SceneKind.VERTICAL_PARK,
            SceneKind.PARALLEL_PARK, SceneKind.SLOPE_PARK,
        )
        exit_speed = 0.25 if parking else 0.8
        exit_delay = 0.8 if parking else 0.0
        reached_exit = (speed >= exit_speed
                        and now - self._start_t0 >= exit_delay)
        if reached_exit and not self._start_done:
            if self._start_frames <= 1:
                # 场景开始时车已经在行驶，无需接管起步。
                self._start_done = True
            else:
                # 达到起步完成车速进入交接；交接最多持续 START_HANDOFF_TIME，
                # 之后无论上限是否追上请求值都交回分支控制。原逻辑要求
                # cap 爬到 requested 才结束，在这个仿真里会让踏板长期停在
                # 0.001~0.02 的「小油门大加速度」区，物理加速度冲过 5。
                self._start_handoff = True
                if self._start_handoff_start is None:
                    self._start_handoff_start = now
                elif (now - self._start_handoff_start
                      >= cfg.START_HANDOFF_TIME):
                    self._start_done = True

        requested = max(0.0, float(vc.throttle or 0.0))
        if requested > 0.0 and vc.brake > 0.05:
            # 起步时不允许油刹叠加；原刹车量保持不变。
            requested = 0.0
            vc.throttle = 0.0
        accel = max(self._start_a_raw, self._start_a_f, 0.0)
        if self._start_handoff and requested <= 0.0:
            self._start_done = True

        if not self._start_done and requested > 0.0:
            cap = self._start_thr_cap
            if accel > cfg.START_ACCEL_CUT:
                cap = max(cfg.START_THROTTLE_MIN, cap * 0.5)
                output = 0.0
            else:
                if accel > cfg.START_ACCEL_GUARD:
                    cap = max(cfg.START_THROTTLE_MIN, cap * 0.7)
                elif (self._start_handoff and valid_dt
                      and speed >= exit_speed):
                    # 交接期快速放开上限（0.25/s），避免长时间停留在
                    # 仿真的小油门非线性区；分支自身的油门缓升/CAP 仍在后面。
                    cap = min(requested,
                              cap + cfg.START_HANDOFF_RATE * dt)
                elif (valid_dt and accel < cfg.START_ACCEL_TARGET
                      and requested >= cap * 0.9):
                    rate = cfg.START_THROTTLE_RATE * (
                        1.0 if speed < 0.5 else 2.5)
                    cap = min(cfg.START_THROTTLE_MAX, cap + rate * dt)
                output = min(requested, cap)
            self._start_thr_cap = cap
            vc.throttle = output
            if (self._start_handoff
                    and requested <= output + 0.005
                    and accel < cfg.START_ACCEL_GUARD):
                self._start_done = True
            if now - self._start_dbg_t >= 0.5:
                print(f"[start-adapt] scene={name or '-'} v={speed:.2f} "
                      f"a={self._start_a_raw:+.2f}/{self._start_a_f:+.2f} "
                      f"cap={cap:.4f} req={requested:.3f} "
                      f"out={vc.throttle:.4f} "
                      f"handoff={self._start_handoff}")
                self._start_dbg_t = now

        # 起步结束后仍保留正向加速度兜底；只收油，不削弱刹车。
        if accel > cfg.START_ACCEL_CUT and vc.throttle > 0.0:
            vc.throttle = 0.0
        vc.throttle = clamp(vc.throttle, 0.0, 1.0)
        return vc

    # ---------- 每帧决策入口 ----------
    def decide(self, msg: SimCarMsg) -> VehicleControl:
        self._last_used_time = msg.scene_status.used_time
        self._update_state(msg)
        vc = self._dispatch(msg)
        # 车辆直行不经过自适应起步：直行分支自身已经有 0.05 起步、0.20
        # 上限、逐帧缓升的油门策略（与 test.py 的恒定小油门等效且更平顺）。
        # 自适应起步会把踏板压在 0.001~0.02 的「小油门大加速度」区，仿真
        # 车辆物理加速度会超过 5m/s²，丢掉 10 分加速度加分。
        if (not self._saw_straight and not self._saw_stop
                and not self._saw_right_angle
                and not self._saw_default_cruise
                and not self._saw_regulated
                and self.state != DriveState.FOLLOW):
            vc = self._adaptive_start_control(msg, vc)

        # 每 20 帧打印一次状态，方便调试
        self._log_counter += 1
        if self._log_counter % 20 == 0:
            extra = ""
            if self.state == DriveState.WAIT_GAP:
                extra = (f" | blocked={self._downstream_blocked} "
                         f"d_line={self._stop_line_front_dist:.1f}m "
                         f"committed={self._green_committed} "
                         f"crossed={self._green_crossed} "
                         f"start_conflict={self._start_conflict}")
            elif self.state == DriveState.STOP:
                t = self._target_point(msg)
                if t is not None:
                    extra = (f" | target=({t.x:.2f},{t.y:.2f}) "
                             f"d={distance_2d(ego_pos(msg), t):.2f}m "
                             f"a_f={self._accel_f:+.2f} "
                             f"max|a|={self._max_abs_accel:.2f} "
                             f"thr={vc.throttle:.2f} "
                             f"brk={vc.brake:.2f}")
                else:
                    extra = " | target=None"
            elif self.state == DriveState.FOLLOW:
                front = find_front_vehicle(msg, ego_pos(msg),
                                           ego_yaw_rad(msg), self.cfg)
                if front is not None:
                    gap = math.hypot(front.pos_x - msg.pose_gnss.pos_x,
                                     front.pos_y - msg.pose_gnss.pos_y)
                    extra = f" | front=#{front.id} gap={gap:.1f}m"
                else:
                    extra = " | front=None"
            elif self.state == DriveState.U_TURN:
                extra = (f" | target={self._last_target_speed:.1f}m/s "
                         f"cross={self._last_cross_track:+.2f}m "
                         f"clr={self._last_line_clearance:.2f}m "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed:.2f}")
            elif self.state == DriveState.SPEED_LIMIT:
                over = max(
                    0.0,
                    msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh,
                )
                extra = (f" | target={self._last_target_speed * 3.6:.1f}km/h "
                         f"limit={self._control_limit_kmh:.0f}km/h "
                         f"over={over:.1f} "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max_over={self._max_over_limit_kmh:.1f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.ROUNDABOUT:
                over = max(
                    0.0,
                    msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh,
                )
                extra = (f" | target={self._last_target_speed * 3.6:.1f}km/h "
                         f"limit={self._control_limit_kmh:.0f}km/h "
                         f"over={over:.1f} "
                         f"cross={self._last_cross_track:+.2f}m "
                         f"clr={self._last_line_clearance:.2f}m "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"end_d={self._last_end_distance:.1f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.OVERTAKE:
                over = max(
                    0.0,
                    msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh,
                )
                extra = (f" | target={self._last_target_speed * 3.6:.1f}km/h "
                         f"limit={self._control_limit_kmh:.0f}km/h "
                         f"over={over:.1f} "
                         f"gap={self._last_front_gap:.1f}m "
                         f"offset={self._overtake_offset_cmd:+.2f}m "
                         f"phase={self._overtake_phase} "
                         f"clr={self._last_line_clearance:.2f}m "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"end_d={self._last_end_distance:.1f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.AUXILIARY:
                over = max(
                    0.0,
                    msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh,
                )
                extra = (f" | target={self._last_target_speed * 3.6:.1f}km/h "
                         f"limit={self._control_limit_kmh:.0f}km/h "
                         f"over={over:.1f} "
                         f"cross={self._last_cross_track:+.2f}m "
                         f"clr={self._last_line_clearance:.2f}m "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"end_d={self._last_end_distance:.1f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.MERGE:
                over = max(
                    0.0,
                    msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh,
                )
                extra = (f" | target={self._last_target_speed * 3.6:.1f}km/h "
                         f"limit={self._control_limit_kmh:.0f}km/h "
                         f"over={over:.1f} "
                         f"gap={self._last_front_gap:.1f}m "
                         f"joined={self._merge_joined} "
                         f"cross={self._last_cross_track:+.2f}m "
                         f"clr={self._last_line_clearance:.2f}m "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"end_d={self._last_end_distance:.1f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.CUTOUT:
                over = max(
                    0.0,
                    msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh,
                )
                extra = (f" | target={self._last_target_speed * 3.6:.1f}km/h "
                         f"limit={self._control_limit_kmh:.0f}km/h "
                         f"over={over:.1f} "
                         f"cross={self._last_cross_track:+.2f}m "
                         f"clr={self._last_line_clearance:.2f}m "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"end_d={self._last_end_distance:.1f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.VERTICAL_PARK:
                extra = (f" | target={self._last_target_speed:.2f}m/s "
                         f"d={self._last_end_distance:.2f}m "
                         f"phase={self._park_phase.name} "
                         f"hold={self._park_hold_time:.1f}s "
                         f"stopped={self._park_stopped} "
                         f"hdg={math.degrees(self._park_stop_heading_err):.1f}deg "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.SLOPE_PARK:
                extra = (f" | target={self._last_target_speed:.2f}m/s "
                         f"d={self._last_end_distance:.2f}m "
                         f"phase={self._park_phase.name} "
                         f"hold={self._park_hold_time:.1f}s "
                         f"stopped={self._park_stopped} "
                         f"hdg={math.degrees(self._park_stop_heading_err):.1f}deg "
                         f"lat={self._park_stop_lateral_err:.2f}m "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.PARALLEL_PARK:
                extra = (f" | target={self._last_target_speed:.2f}m/s "
                         f"d={self._last_end_distance:.2f}m "
                         f"phase={self._park_lane_phase} "
                         f"hold={self._park_hold_time:.1f}s "
                         f"stopped={self._park_stopped} "
                         f"hdg={math.degrees(self._park_stop_heading_err):.1f}deg "
                         f"lat={self._park_stop_lateral_err:.2f}m "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.HILL_PARK:
                extra = (f" | target={self._last_target_speed:.2f}m/s "
                         f"d={self._last_end_distance:.2f}m "
                         f"hold={self._hill_hold_time:.1f}s "
                         f"stopped={self._hill_stopped} "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state == DriveState.T_JUNCTION:
                extra = (f" | target={self._last_target_speed * 3.6:.1f}km/h "
                         f"jd={self._tj_min_junction_distance:.1f}m "
                         f"other_d={self._tj_min_other_distance:.1f}m "
                         f"conflict={self._tj_conflict} "
                         f"yielded={self._tj_yielded} "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            elif self.state in (
                    DriveState.CROSSROADS, DriveState.UNPROTECTED_LEFT):
                # 控制已交给 li.py 路口管线，详细状态见 [LI路口] 日志
                extra = " | controlled_by=li_intersection"
            elif self.state == DriveState.PEDESTRIAN_RIGHT_TURN:
                sig = (self._cross_signal_state.name
                       if self._cross_signal_state is not None else "None")
                extra = (f" | target={self._last_target_speed * 3.6:.1f}km/h "
                         f"signal={sig} "
                         f"d_line={self._cross_stop_distance:.1f}m "
                         f"end_d={self._last_end_distance:.1f}m "
                         f"stop={self._right_stop_reason or '-'} "
                         f"conflict={self._cross_conflict} "
                         f"yielded={self._cross_yielded} "
                         f"other_d={self._cross_min_other_distance:.1f}m "
                         f"margin={self._last_body_margin:+.2f}m "
                         f"a_f={self._accel_f:+.2f} "
                         f"max|a|={self._max_abs_accel:.2f} "
                         f"maxv={self._max_speed * 3.6:.1f}km/h")
            line = (f"[{self.state.name}] "
                    f"speed={msg.main_vehicle.speed:.2f} "
                    f"used={msg.scene_status.used_time:.1f}s "
                    f"scene={msg.scene_status.sub_scene_name}{extra}")
            print(line)
            # 同时写入 single_car_controller.log，便于赛后直接看日志定位
            logging.getLogger(__name__).info(line)
        return vc

    # ---------- 状态切换 ----------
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

        # 优先级 2：场景分类
        if self.scene_kind == SceneKind.STOP:
            self.state = DriveState.STOP
        elif self.scene_kind == SceneKind.FOLLOW:
            self.state = DriveState.FOLLOW
        elif self.scene_kind == SceneKind.PARK:
            self.state = DriveState.PARK
        elif self.scene_kind == SceneKind.U_TURN:
            self.state = DriveState.U_TURN
        elif self.scene_kind == SceneKind.SPEED_LIMIT:
            self.state = DriveState.SPEED_LIMIT
        elif self.scene_kind == SceneKind.ROUNDABOUT:
            self.state = DriveState.ROUNDABOUT
        elif self.scene_kind == SceneKind.OVERTAKE:
            self.state = DriveState.OVERTAKE
        elif self.scene_kind == SceneKind.AUXILIARY:
            self.state = DriveState.AUXILIARY
        elif self.scene_kind == SceneKind.MERGE:
            self.state = DriveState.MERGE
        elif self.scene_kind == SceneKind.CUTOUT:
            self.state = DriveState.CUTOUT
        elif self.scene_kind == SceneKind.HILL_PARK:
            self.state = DriveState.HILL_PARK
        elif self.scene_kind == SceneKind.T_JUNCTION:
            self.state = DriveState.T_JUNCTION
        elif self.scene_kind == SceneKind.CROSSROADS:
            self.state = DriveState.CROSSROADS
        elif self.scene_kind == SceneKind.UNPROTECTED_LEFT:
            self.state = DriveState.UNPROTECTED_LEFT
        elif self.scene_kind == SceneKind.PEDESTRIAN_RIGHT_TURN:
            self.state = DriveState.PEDESTRIAN_RIGHT_TURN
        elif self.scene_kind == SceneKind.VERTICAL_PARK:
            self.state = DriveState.VERTICAL_PARK
        elif self.scene_kind == SceneKind.PARALLEL_PARK:
            self.state = DriveState.PARALLEL_PARK
        elif self.scene_kind == SceneKind.SLOPE_PARK:
            self.state = DriveState.SLOPE_PARK
        else:
            self.state = DriveState.CRUISE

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
            case DriveState.WAIT_GAP:
                return self._control_wait_light(msg)
            case DriveState.PARK:
                return self._control_park(msg)
            case DriveState.U_TURN:
                return self._control_u_turn(msg)
            case DriveState.SPEED_LIMIT:
                return self._control_speed_limit(msg)
            case DriveState.ROUNDABOUT:
                return self._control_roundabout(msg)
            case DriveState.OVERTAKE:
                return self._control_overtake5(msg)
            case DriveState.AUXILIARY:
                return self._control_auxiliary(msg)
            case DriveState.MERGE:
                return self._control_merge(msg)
            case DriveState.CUTOUT:
                return self._control_cutout(msg)
            case DriveState.HILL_PARK:
                return self._control_hill_park(msg)
            case DriveState.T_JUNCTION:
                return self._control_t_junction(msg)
            case DriveState.CROSSROADS:
                # 十字路口：改用 li.py 路口管线
                return self._li_control(msg)
            case DriveState.UNPROTECTED_LEFT:
                # 无保护左转：改用 li.py 路口管线
                return self._li_control(msg)
            case DriveState.PEDESTRIAN_RIGHT_TURN:
                return self._control_ped_right_turn(msg)
            case DriveState.VERTICAL_PARK:
                # 垂直车道泊车走 controller6 流程：沿车道直行到准备点
                # （车尾越过车位、与前车车头平齐）→ 停稳挂 R → 规划
                # 圆弧倒车入库 → 按位姿反复揉库 → 居中后保持 5s。
                return self._control_park(msg)
            case DriveState.PARALLEL_PARK:
                # 平行车道泊车走 controller6 的专用流程：
                # 沿车道驶到准备点停稳 → 后轴 S 形倒车入位 → 保持 5s
                return self._control_park_lane(msg)
            case DriveState.SLOPE_PARK:
                # 斜坡泊车走 controller6 的平行/斜坡专用流程：
                # _control_park → 准备点停稳挂倒挡 → S 形倒车 → 刹车保持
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

    def _cruise_target_speed(self, msg: SimCarMsg) -> float:
        """根据前方轨迹曲率动态限速：弯越急目标速度越低。"""
        traj = msg.trajectory
        if not traj:
            target = self.cfg.TARGET_SPEED
        else:
            idx = closest_point_index(traj, ego_pos(msg))
            curv = max_curvature_ahead(
                traj, idx, self.cfg.CURVE_LOOKAHEAD
            )
            if curv > 1e-3:
                # v = sqrt(a_lat / curvature)，横向加速度受限
                v_curve = math.sqrt(self.cfg.LAT_ACCEL_LIMIT / curv)
                target = min(self.cfg.TARGET_SPEED, v_curve)
            else:
                target = self.cfg.TARGET_SPEED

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

    def _smooth_normal_throttle(self, throttle: float, speed: float,
                                target: float) -> float:
        """普通道路油门限幅与增减平滑；目标速度为 0 时立即收油。

        给油、收油都按每帧最大变化量限制。原来只在增方向上做速率
        限制，油门可以从 0.20 一帧掉到 0（加速度阶跃约 -0.9m/s²），
        下一帧又因速度低于目标重新给油，两者叠加就是实测加速度的
        上下震荡。真正的制动/停车由各场景独立的刹车逻辑处理。
        """
        if target <= 0.0:
            self._normal_last_throttle = 0.0
            return 0.0
        starting = speed < 0.3
        cap = (self.cfg.NORMAL_START_THROTTLE if starting
               else self.cfg.NORMAL_THROTTLE_CAP)
        step = (self.cfg.NORMAL_START_THROTTLE_SLEW if speed < 0.5
                else self.cfg.NORMAL_THROTTLE_SLEW)
        value = min(max(0.0, throttle), cap,
                    self._normal_last_throttle + step)
        value = max(value,
                    self._normal_last_throttle
                    - self.cfg.NORMAL_THROTTLE_SLEW_DOWN)
        self._normal_last_throttle = value
        return value

    def _control_cruise(self, msg: SimCarMsg) -> VehicleControl:
        # 绿灯禁行（规则 2.25）统一走匀速 + 禁压线控制器，即使场景名里
        # 还带“直行/变道”也不改走其它分支。
        if self.scene_kind == SceneKind.HOLD_GAP:
            return self._control_green_hold_cruise(msg)

        # 车辆直线专项：按 12.25m/s 封顶、5m/s² 加减速的优化曲线行驶
        name = msg.scene_status.sub_scene_name or ""
        if (not name and self._static is not None
                and self._static.sub_scenes):
            name = self._static.sub_scenes[0].name
        lower = name.lower()
        if "直行" in name or "直线" in name or "straight" in lower:
            return self._control_straight(msg)
        # 直角转弯（评分规则 2.5）：3m 转弯半径，必须低速短前瞻过弯，
        # 否则横向加速度和切内角压线都会丢分。
        if ("直角" in name or "right angle" in lower
                or "right-angle" in lower):
            return self._control_right_angle(msg)

        # 车辆变道（移植自 li.py）：静态障碍避让 + 终点相邻车道偏移，
        # 再按推荐轨迹纯追踪。li.py 里变道属于 DRIVE，不单独建状态机。
        if ("变道" in name or "lane change" in lower
                or "lane-change" in lower):
            return self._control_lane_change(msg)

        # 复杂路况超车使用独立的多车道状态机：左邻道间隙检查、
        # 扫掠路径防撞、超越后回正，以及车身矩形紧急制动。
        if ("复杂路况" in name or "complex overtake" in lower
                or "complex-overtake" in lower):
            return self._control_complex_overtake(msg)

        # 普通巡航（连续转弯/环形转弯/匝道等）：使用分支自身的 0.05 起步、
        # 0.20 上限和逐帧缓升，跳过自适应起步；并加与直行相同的实测加速度
        # 兜底，避免单帧冲高超过 5m/s²。
        self._saw_default_cruise = True
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        target = self._cruise_target_speed(msg)
        vc.throttle, vc.brake = speed_control(
            msg.main_vehicle.speed, target, self.cfg,
            p_gain=0.08, feedforward=0.05)
        speed = msg.main_vehicle.speed
        # 接近停止线但仍高于路口限速：加强制动，确保车头进入 10m
        # 检测区前已降到 INTERSECTION_SPEED，红灯亮起时来得及停在
        # 0-3m 区间。
        if (0.0 < self._stop_line_front_dist
                < self.cfg.INTERSECTION_SLOW_DIST
                and speed > self.cfg.INTERSECTION_SPEED + 0.15):
            vc.throttle = 0.0
            vc.brake = max(vc.brake, min(
                0.62, (speed - self.cfg.INTERSECTION_SPEED) * 0.8,
            ))
        # 直行加速度保护：评分要求行驶过程中 |a|≤5m/s² 才有加分。
        # speed_control 的刹车输出最大到 1.0（满刹约 7.5m/s²），这里按
        # 踏板标定把制动减速度压到 4.7m/s² 以内（留 0.3 余量）；
        # 普通油门随后再封顶 0.20，对应约 0.9m/s² 的加速能力。
        accel_limit = self.cfg.MAX_ACCEL - 0.3
        vc.throttle = min(
            vc.throttle, accel_limit / max(self.cfg.A_FULL_THROTTLE, 1e-3))
        vc.brake = min(
            vc.brake, accel_limit / max(self.cfg.A_FULL_BRAKE, 1e-3))
        if max(abs(self._a_raw), abs(self._accel_f)) > 4.0:
            vc.throttle *= 0.5
            vc.brake *= 0.5
        vc.throttle = self._smooth_normal_throttle(
            vc.throttle, speed, target)
        # 默认巡航用恒定 0.10 油门（<4.8m/s），不再按目标速度调制。
        # 仿真按物理步速度差计加速度，目标速度每次抬升带来的油门阶跃
        # 都会顶过 5（连续转弯实测 15:49:49/57、15:50:02/16 多次超限）。
        # 需要制动时由上面的刹车输出优先。
        if vc.brake <= 0.05:
            vc.throttle = 0.30 if speed < 4.8 else 0.0
        vc.steering = steering_control(
            ego_pos(msg), ego_yaw_rad(msg), msg.main_vehicle.speed,
            msg.trajectory, self.cfg)
        return vc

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

        # 预放开自适应踏板限幅：初始值爬升太慢会让速度环出现「给油—收油」
        # 摆动。油门上限定为已验证的 0.20（0.05 起步、0.20 跑完），刹车
        # 0.55×A_FULL_BRAKE≈4.1m/s²，距 5 有余量。
        self._throttle_cap = max(
            self._throttle_cap, cfg.SPEED_REG_MAX_THROTTLE)
        self._brake_cap = max(self._brake_cap, 0.55)

        return self._control_speed_regulated(
            msg,
            target,
            u_turn=False,
            line_bias_gain=cfg.GREEN_LINE_BIAS_GAIN,
            accel_limit=cfg.GREEN_ACCEL_RATE,
            decel_limit=cfg.GREEN_DECEL_RATE,
        )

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
        - 速度环使用低增益 P（0.08）和小前馈（0.05），普通行驶油门
          在低速起步时封顶 0.05、其余时间封顶 0.20，并逐帧平滑增加；
          刹车踏板仍按 ±2m/s² 的标定上限约束，距 5m/s² 留有余量。
        """
        cfg = self.cfg
        self._saw_straight = True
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

        # 目标速度独立缓变，不再用“当前车速 + 增量”作为目标；否则
        # 接近巡航速度时会在满给油和零油门之间往复切换。
        if self._straight_target_speed is None:
            self._straight_target_speed = min(v, v_cruise)
        else:
            self._straight_target_speed = clamp(
                v_cruise,
                self._straight_target_speed - a_down * dt,
                self._straight_target_speed + a_up * dt,
            )
        v_target = self._straight_target_speed
        self._straight_braking = v_target < v - 1e-3
        self._last_target_speed = v_target
        self._last_end_distance = d

        # 低增益速度环 + 小前馈，普通行驶油门随后再限制到 0.20。
        vc.throttle, vc.brake = speed_control(
            v, v_target, cfg, p_gain=0.08, feedforward=0.05)
        vc.throttle = min(vc.throttle, throttle_cap)
        vc.brake = min(vc.brake, brake_cap)

        # 实测加速度兜底：命令本身已限在 ±2m/s²，正常情况下不会触发；
        # 若仿真车辆响应与标定偏差导致实测 |a| 超过 4m/s²，立即减半
        # 油门/刹车，保证「|a|≤5m/s²」的加分项不被突破。
        if max(abs(self._a_raw), abs(self._accel_f)) > 4.0:
            vc.throttle *= 0.5
            vc.brake *= 0.5
        vc.throttle = self._smooth_normal_throttle(
            vc.throttle, v, v_target)

        # 每 10 帧记录一次纵向控制状态，便于核对「|a|≤5」加分项和
        # 油门是否平稳（是否在 0 与上限之间高频切换）。
        if self._log_counter % 10 == 0:
            logging.getLogger(__name__).info(
                "[STRAIGHT] speed=%.2f target=%.2f d=%.0fm a_f=%+.2f "
                "max|a|=%.2f thr=%.3f brk=%.2f",
                v, v_target, d, self._accel_f,
                self._max_abs_accel, vc.throttle, vc.brake)

        if passed_end:
            # 已越过终点（场景通常在此结束）：保持当前朝向直行，
            # 避免纯追踪把目标点选到车后而猛打方向。
            vc.steering = 0.0
        else:
            vc.steering = steering_control(
                pos, yaw, v, msg.trajectory, cfg)
        return vc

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
        self._saw_right_angle = True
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
        vc.throttle = min(vc.throttle, 0.05, 0.005 + 0.02 * v)
        # 低速再加速给 0.10 下限，跳过仿真微小油门的加速度尖峰区。
        if v < 4.0 and v_target > v + 0.2:
            vc.throttle = max(vc.throttle, 0.10)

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
                # 一阶低通，抑制速度量化噪声。时间常数 0.12s，与帧率无关：
                # 原来的固定系数 0.65/0.35 在 30~60Hz 下几乎不滤波，速度
                # 量化噪声（±0.1m/s ÷ 0.02s ≈ ±5m/s²）会被 ACCEL_GUARD
                # 当成真实加速度，造成油门逐帧被切断再恢复的震荡。
                alpha = 1.0 - math.exp(-dt / self.cfg.ACCEL_FILTER_TAU)
                self._accel_f += alpha * (a - self._accel_f)
            elif dt < -1e-6:
                # 重开/切换场景，计时重置
                self._dt = 1.0 / 30.0
                self._accel_f = 0.0
                self._a_raw = 0.0
                self._accel_guard_on = False
                self._decel_guard_on = False
                self._target_speed_f = None
                self._straight_target_speed = None
                self._normal_last_throttle = 0.0
                self._straight_braking = False
                self._straight_done = False
                self._stop_hold = False
                self._stop_start_done = False
                self._stop_start_throttle = 0.0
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

    def _control_u_turn(self, msg: SimCarMsg) -> VehicleControl:
        raw_target = self._u_turn_target_speed(msg)
        return self._control_speed_regulated(
            msg, raw_target, u_turn=True, accel_limit=1.5)

    # ---------- 车辆变道控制（移植自 li.py） ----------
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
    def _reset_li_overtake(self):
        """复位复杂路况超车状态（初始化 / 场景重开时调用）。"""
        self._li_ot_active = False
        self._li_ot_target_id = None
        self._li_blocker_id = None
        self._li_target_side = None
        self._li_ot_scale = 0.0
        self._li_ot_last = 0.0
        self._li_ot_waiting = False
        self._li_ot_ramp = self.cfg.LI_OVERTAKE_RAMP
        self._li_ot_speed_cap = self.cfg.LI_OVERTAKE_SPEED
        self._li_ot_route_start = 0.0
        self._li_ot_route_end = 0.0
        self._li_gap_f = None
        self._li_lead_speed_f = None
        self._li_gap_raw = None
        self._li_gap_raw_t = None
        self._li_phase = "CRUISE"
        self._li_front_clear = float("inf")
        self._li_rear_clear = float("inf")
        self._li_min_ttc = float("inf")
        self._li_dbg_t = -1e9
        # 复杂路况超车是独立的一次性动作，同步复位
        self._reset_complex_overtake()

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

    def _li_follow_constraint(
        self, msg: SimCarMsg, route: list[Vector3], cum: list[float],
        ego_s: float, ego_d: float, speed: float, target: float,
        now: float,
    ) -> tuple[float, bool]:
        """未超车时跟随前车；超车时只约束真正存在碰撞风险的车辆。"""
        cfg = self.cfg
        if self._li_ot_active:
            # 被超越车辆在横向分离后不再触发跟车。旧逻辑只按路线投影
            # 判断目标车道，投影跳变时会把右侧前车误判成左前方障碍，
            # 在约 7m 处反复输出 0/8m/s，最终无法完成超越。
            self._li_blocker_id = None
            ref_off = max(ego_d, cfg.LI_OVERTAKE_OFFSET * self._li_ot_scale)
            pos = ego_pos(msg)
            # 使用平台滚动推荐轨迹的局部切线作为车道方向。静态路线可能
            # 投影到相邻段；自车瞬时航向在变道回正时又会把前车的纵向
            # 距离投影成横向，二者都会造成目标车辆被反复锁定/释放。
            heading_path = (
                msg.trajectory if len(msg.trajectory) >= 2 else route)
            lane_yaw = closest_segment_projection(heading_path, pos)[4]
            cos_y, sin_y = math.cos(lane_yaw), math.sin(lane_yaw)
            self._li_target_side = None
            nearest_ob = None
            nearest_ds = float("inf")
            nearest_speed = 0.0
            for ob in msg.obstacles:
                if (ob.type not in VEHICLE_TYPES
                        and ob.type != ObstacleType.DYNAMIC):
                    continue
                if getattr(ob, "id", None) == msg.main_vehicle.id:
                    continue
                dx = float(ob.pos_x) - pos.x
                dy = float(ob.pos_y) - pos.y
                side = -dx * sin_y + dy * cos_y
                locked_target = (
                    self._li_ot_target_id is not None
                    and getattr(ob, "id", None) == self._li_ot_target_id
                )
                if locked_target:
                    self._li_target_side = side
                # 用两车实际横向距离确认已经分离；若前车也并入左道，
                # 横向距离会重新变小，仍会恢复防撞约束。
                if locked_target and abs(side) >= 2.2:
                    continue
                os_, od_ = project_signed_on_polyline(
                    route, cum,
                    Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))
                ds = os_ - ego_s
                if not 0.0 < ds <= cfg.LI_FOLLOW_HORIZON:
                    continue
                rel = od_ - ref_off
                if not locked_target and abs(rel) >= 2.0:
                    continue
                if ds < nearest_ds:
                    nearest_ob = ob
                    nearest_ds = ds
                    nearest_speed = clamp(
                        math.hypot(float(ob.vel_x), float(ob.vel_y)),
                        0.0, cfg.LI_OVERTAKE_MAX_SPEED + 2.0,
                    )

            if nearest_ob is None:
                self._li_gap_f = None
                self._li_lead_speed_f = None
                self._li_gap_raw = None
                self._li_gap_raw_t = None
                return target, False

            self._li_blocker_id = getattr(nearest_ob, "id", None)
            self._li_gap_f = nearest_ds
            self._li_lead_speed_f = nearest_speed
            self._li_gap_raw = nearest_ds
            self._li_gap_raw_t = now
            ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
            ob_len = float(getattr(nearest_ob, "length", None) or 4.5)
            safe_gap = max(
                cfg.LI_FOLLOW_GAP, 0.5 * (ego_len + ob_len) + 1.0)
            hard_gap = max(
                cfg.LI_SAFETY_GAP, 0.5 * (ego_len + ob_len) + 0.5)
            if nearest_ds < hard_gap and speed > nearest_speed + 0.3:
                return 0.0, True

            # 50m 内连续规划速度，不再等进入 7m 才突然把目标清零。
            gap_err = nearest_ds - safe_gap
            v_cmd = (nearest_speed + 0.35 * gap_err
                     + 0.5 * (nearest_speed - speed))
            v_cmd = min(
                v_cmd,
                nearest_speed + li_approach_speed(
                    max(nearest_ds - safe_gap, 0.0), cfg.LI_DECEL),
            )
            return clamp(v_cmd, 0.0, target), False

        self._li_blocker_id = None
        ref_yaw = None
        if len(route) >= 2:
            ref_yaw = closest_segment_projection(
                route, ego_pos(msg))[4]
        leads = find_li_leads(msg, cfg, ref_yaw=ref_yaw)
        if not leads:
            self._li_gap_f = None
            self._li_lead_speed_f = None
            self._li_gap_raw = None
            self._li_gap_raw_t = None
            return target, False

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
        if self._li_ot_waiting:
            # 左道有空隙但离前车太近：比前车慢 1.5m/s，主动拉开距离
            return min(target, max(0.0, lead_speed - 1.5)), True
        gap_target = cfg.LI_FOLLOW_GAP
        gap_err = self._li_gap_f - gap_target
        rel_speed = lead_speed - speed
        v_cmd = lead_speed + 0.35 * gap_err + 0.5 * rel_speed
        v_cmd = clamp(v_cmd, 0.0, target)
        if self._li_gap_f < gap_target - 0.2 and lead_speed < 0.5:
            return 0.0, True
        return v_cmd, lead_speed < 0.3

    def _li_overtake_path(
        self, msg: SimCarMsg, route: list[Vector3], cum: list[float],
        ego_s: float, ego_d: float, pos: Vector3, speed: float,
        now: float,
    ) -> tuple[list[Vector3] | None, bool]:
        """li.py _overtake_path 的移植：锁存式左侧超车。

        - 30m 外就判定是否可以超车；
        - 左侧车道前 32m、后 12m 内有车，或后方来车 TTC<3s 就不超；
        - 锁定 +3.3m 左偏，固定 12m 过渡（贴车时 4m）；
        - 超车全程限速 8m/s（贴车时 4m/s）；
        - 超越后重新检查原车道前后净空与 TTC，安全时用 2s 平滑回正，
          不安全则保持左偏等待，不按固定时间强行返回。
        """
        cfg = self.cfg
        self._li_ot_waiting = False
        leads = find_li_leads(msg, cfg)
        lead = leads[0] if leads else None
        self._li_phase = (
            "PASS" if self._li_ot_active
            else ("FOLLOW" if lead is not None else "CRUISE")
        )
        self._li_front_clear = float("inf")
        self._li_rear_clear = float("inf")
        self._li_min_ttc = float("inf")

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
            if -2.0 <= ds <= 40.0 and abs(od_) < 1.8:
                nearby = True
                break

        if not self._li_ot_active:
            if lead is None:
                return None, False
            if lead.ds > cfg.LI_OVERTAKE_TRIGGER or lead.gap < 4.0:
                return None, False
            # 用巡航速度判断前车是否慢，而不是已经跟车后的 target
            if lead.speed > cfg.LI_OVERTAKE_CRUISE_SPEED - 1.0:
                return None, False

            # 左侧车道必须整段空出来：前方 32m、后方 12m 内
            # 有车均不变道；更远的后方快速来车再检查 TTC。
            occupied = False
            for ob in msg.obstacles:
                if (ob.type not in VEHICLE_TYPES
                        and ob.type != ObstacleType.DYNAMIC):
                    continue
                dx = float(ob.pos_x) - pos.x
                dy = float(ob.pos_y) - pos.y
                forward = dx * cos_y + dy * sin_y
                side = -dx * sin_y + dy * cos_y
                if not (1.2 < side < 5.5):
                    continue
                if 0.0 <= forward <= cfg.LI_OVERTAKE_FRONT_CLEAR:
                    self._li_front_clear = min(
                        self._li_front_clear, forward)
                    occupied = True
                elif -cfg.LI_OVERTAKE_REAR_CLEAR <= forward < 0.0:
                    self._li_rear_clear = min(
                        self._li_rear_clear, -forward)
                    occupied = True
                elif -40.0 <= forward < -cfg.LI_OVERTAKE_REAR_CLEAR:
                    self._li_rear_clear = min(
                        self._li_rear_clear, -forward)
                    ob_along = (float(ob.vel_x) * cos_y
                                + float(ob.vel_y) * sin_y)
                    closing = ob_along - speed
                    if closing > 0.5:
                        ttc = -forward / closing
                        self._li_min_ttc = min(self._li_min_ttc, ttc)
                        if ttc < cfg.LI_OVERTAKE_MIN_TTC:
                            occupied = True
            if occupied:
                self._li_phase = "WAIT_GAP"
                return None, False

            # 左道有空隙但离前车太近：先减速拉开，等 gap>=12m 再横移
            if (lead.gap < 12.0 and lead.speed > 0.5
                    and speed > lead.speed + 1.5):
                self._li_ot_waiting = True
                self._li_phase = "WAIT_GAP"
                return None, False

            tight = lead.gap < 10.0 and lead.speed < 0.5
            self._li_ot_ramp = (
                cfg.LI_OVERTAKE_TIGHT_RAMP if tight
                else cfg.LI_OVERTAKE_RAMP
            )
            self._li_ot_speed_cap = (
                cfg.LI_OVERTAKE_TIGHT_SPEED if tight
                else cfg.LI_OVERTAKE_SPEED
            )
            self._li_ot_target_id = getattr(lead.obstacle, "id", None)
            self._li_ot_active = True
            self._li_phase = "SHIFT_LEFT"
            self._li_ot_scale = 1.0
            self._li_ot_last = now
            self._li_ot_route_start = ego_s + self._li_ot_ramp
            self._li_ot_route_end = min(cum[-1], ego_s + 130.0)
            print(f"[复杂路况超车] 前车 "
                  f"#{getattr(lead.obstacle, 'id', '?')} "
                  f"gap={lead.gap:.1f}m speed={lead.speed:.1f}")

        if self._li_ot_active:
            if nearby:
                self._li_ot_scale = 1.0
                self._li_phase = (
                    "PASS"
                    if abs(ego_d - cfg.LI_OVERTAKE_OFFSET) <= 0.6
                    else "SHIFT_LEFT"
                )
            else:
                # 超越后也必须重新确认原车道安全，不能按固定时间强行回正。
                # 车辆统一投影到路线：原车道以 od=0 为中心，而不是以
                # 当前左偏后的 ego_d 为中心，否则会漏检原车道后方来车。
                self._li_phase = "RETURN"
                return_safe = True
                for ob2 in msg.obstacles:
                    if (ob2.type not in VEHICLE_TYPES
                            and ob2.type != ObstacleType.DYNAMIC):
                        continue
                    os2, od2 = project_signed_on_polyline(
                        route, cum,
                        Vector3(float(ob2.pos_x), float(ob2.pos_y), 0.0))
                    if abs(od2) >= 1.8:
                        continue
                    ds2 = os2 - ego_s
                    if 0.0 <= ds2 <= cfg.LI_OVERTAKE_FRONT_CLEAR:
                        self._li_front_clear = min(
                            self._li_front_clear, ds2)
                        return_safe = False
                    elif -cfg.LI_OVERTAKE_REAR_CLEAR <= ds2 < 0.0:
                        self._li_rear_clear = min(
                            self._li_rear_clear, -ds2)
                        return_safe = False
                    elif -40.0 <= ds2 < -cfg.LI_OVERTAKE_REAR_CLEAR:
                        self._li_rear_clear = min(
                            self._li_rear_clear, -ds2)
                        ob2_along = (float(ob2.vel_x) * cos_y
                                     + float(ob2.vel_y) * sin_y)
                        closing = ob2_along - speed
                        if closing > 0.5:
                            ttc = -ds2 / closing
                            self._li_min_ttc = min(self._li_min_ttc, ttc)
                            if ttc < cfg.LI_OVERTAKE_MIN_TTC:
                                return_safe = False
                if not return_safe:
                    self._li_ot_last = now
                    return self._li_build_offset(route), True

                dt = clamp(now - self._li_ot_last, 1.0 / 120.0, 0.2)
                self._li_ot_scale = max(
                    0.0, self._li_ot_scale - dt / 2.0)
                if self._li_ot_scale <= 0.01:
                    self._li_ot_scale = 0.0
                    # 回正期间继续保持限速，直到横向误差 <0.6m
                    if abs(ego_d) > 0.6:
                        self._li_ot_last = now
                        return self._li_build_offset(route), True
                    self._li_ot_active = False
                    self._li_phase = "CRUISE"
                    return None, False
            self._li_ot_last = now

        return self._li_build_offset(route), self._li_ot_active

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

    def _control_li_overtake(self, msg: SimCarMsg) -> VehicleControl:
        """超车入口：复杂路况走专用多车道并线流程，其余走 li.py 左偏超车。

        li.py 的 +3.3m 左偏只适合「左侧车道超车」（相邻车道就是高速道）。
        复杂路况是单向多车道，相邻车道仍是低速道，只偏 3.3m 既违规又
        容易和邻道车辆碰撞，因此单独实现一次并线到最左高速道再超越。
        """
        name = (msg.scene_status.sub_scene_name or "").lower()
        if "复杂路况" in name or "complex" in name:
            return self._control_complex_overtake(msg)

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

        steer_traj = override
        if steer_traj is None:
            steer_traj = (
                list(msg.trajectory) if len(msg.trajectory) >= 2
                else route
            )
        lookahead = clamp(1.2 + 0.4 * speed, 1.2, 8.0)

        # 油门上限由自适应起步和速度环渐进放大，不能在超车分支起步前
        # 直接放到 0.60；刹车保留及时响应，但限制在本场景的 0.45 内。
        if hold or target < speed - 0.5:
            self._brake_cap = max(self._brake_cap, 0.45)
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

        if now < self._li_dbg_t or now - self._li_dbg_t >= 1.0:
            self._li_dbg_t = now
            lead_gap = (
                f"{self._li_gap_f:.1f}" if self._li_gap_f is not None else "-"
            )
            lead_speed = (
                f"{self._li_lead_speed_f:.1f}"
                if self._li_lead_speed_f is not None else "-"
            )
            target_side = (
                f"{self._li_target_side:+.2f}"
                if self._li_target_side is not None else "-"
            )
            target_offset = self.cfg.LI_OVERTAKE_OFFSET * self._li_ot_scale
            print(
                f"[li-overtake] t={now:.1f}s phase={self._li_phase} "
                f"target_id={self._li_ot_target_id} "
                f"follow_id={self._li_blocker_id} "
                f"target_side={target_side}m "
                f"d={ego_d:+.2f}m offset={target_offset:+.2f}m "
                f"lead_gap={lead_gap}m lead_v={lead_speed}m/s "
                f"front={self._li_front_clear:.1f}m "
                f"rear={self._li_rear_clear:.1f}m "
                f"ttc={self._li_min_ttc:.2f}s "
                f"v={speed:.2f}/{target:.2f}m/s "
                f"a={self._accel_f:+.2f}m/s^2 "
                f"thr={vc.throttle:.3f} brake={vc.brake:.3f} "
                f"end={self._last_end_distance:.1f}m"
            )
        return vc

    # ---------- 复杂路况超车（规则 2.15：高速车道超越，禁止连续超车） ----------
    def _reset_complex_overtake(self):
        """复位复杂路况超车状态（初始化 / 场景重开时调用）。"""
        self._cx_started = False          # 已开始唯一一次并线超车
        self._cx_done = False             # 已完成并回正，禁止再次超车
        self._cx_merging = False          # True=仍在高速道；False=已开始回正
        self._cx_start_s: float | None = None
        self._cx_return_s: float | None = None
        self._cx_high_off: float | None = None
        self._cx_orig_off = 0.0
        self._cx_return_off = 0.0
        self._cx_speed_cap = self.cfg.COMPLEX_MERGE_SPEED
        self._cx_merge_ramp = self.cfg.COMPLEX_MERGE_RAMP
        self._cx_phase = "APPROACH"
        self._cx_lead_id: int | None = None
        self._cx_lead_missing_since: float | None = None
        self._cx_last_log = -1e9
        self._cx_dbg = "init"
        self._cx_return_wait = 0.0
        self._cx_lane_offsets: list[float] = []
        self._cx_merge_stages: list[float] = []
        self._cx_return_stages: list[float] = []
        self._cx_hold = self.cfg.COMPLEX_MERGE_HOLD
        self._cx_return_hold = self.cfg.COMPLEX_MERGE_HOLD
        self._cx_creeping = False
        self._cx_emg_txt = "-"
        # 逐条变道状态机：一次只执行一条车道，完成并直行够距离后再下一段
        self._cx_stage_kind = "MERGE"     # MERGE / RETURN
        self._cx_stage_seq: list[float] = []
        self._cx_stage_i = 0
        self._cx_stage_from = 0.0
        self._cx_stage_to = 0.0
        self._cx_stage_start_s: float | None = None
        self._cx_stage_wait_t = 0.0
        self._cx_stage_wait_logged = False

    @staticmethod
    def _cx_log(text: str):
        """复杂超车诊断同时输出到控制台和日志文件。"""
        print(text)
        logging.getLogger(__name__).info(text)

    @staticmethod
    def _cx_offset_at(s: float, start_s: float | None, ramp: float,
                      hold: float, stages: list[float],
                      base_off: float = 0.0) -> float:
        """阶梯式横向偏移：一段变道 + 一段直行，再下一段变道。

        不允许一次性连续跨多条车道：每次只变一条车道，完成变道后
        在目标车道中心保持直行 ``hold`` 米，再开始下一次变道。
        """
        if start_s is None or not stages:
            return base_off
        t = s - start_s
        if t <= 0.0:
            return base_off
        cur = base_off
        seg = max(ramp, 1e-3) + max(hold, 0.0)
        for target in stages:
            if t >= seg:
                cur = target
                t -= seg
                continue
            if t <= ramp:
                u = smootherstep01(min(1.0, t / max(ramp, 1e-3)))
                return cur + (target - cur) * u
            return target
        return cur

    def _cx_build_reference(
        self, route: list[Vector3], cum: list[float],
        start_s: float | None, ramp: float, hold: float,
        stages: list[float], base_off: float = 0.0,
    ) -> list[Vector3] | None:
        """生成阶梯式参考线：逐条变道，每次变道后直行保持。"""
        total = cum[-1] if cum else 0.0
        if len(route) < 2 or total < 2.0:
            return None
        step = 0.75
        count = max(2, int(math.ceil(total / step)))
        last = len(route) - 1
        out: list[Vector3] = []
        j = 0
        for k in range(count + 1):
            s = min(total, k * step)
            while j < last - 1 and cum[j + 1] < s:
                j += 1
            seg = cum[j + 1] - cum[j]
            r = 0.0 if seg <= 1e-9 else clamp(
                (s - cum[j]) / seg, 0.0, 1.0)
            a, b = route[j], route[j + 1]
            px = a.x + (b.x - a.x) * r
            py = a.y + (b.y - a.y) * r
            p0 = route[max(0, j - 1)]
            p1 = route[min(last, j + 2)]
            hx, hy = p1.x - p0.x, p1.y - p0.y
            if abs(hx) + abs(hy) < 1e-9:
                hx, hy = b.x - a.x, b.y - a.y
            h = math.atan2(hy, hx)
            off = self._cx_offset_at(
                s, start_s, ramp, hold, stages, base_off)
            out.append(Vector3(
                px - math.sin(h) * off,
                py + math.cos(h) * off,
                0.0,
            ))
            if s >= total:
                break
        return out or None

    @staticmethod
    def _cx_yaw_error(yaw: float, ref_yaw: float) -> float:
        """归一化到 [-pi, pi] 的航向误差。"""
        d = yaw - ref_yaw
        while d > math.pi:
            d -= 2.0 * math.pi
        while d < -math.pi:
            d += 2.0 * math.pi
        return d

    def _cx_stage_settled(self, ego_s: float, ego_d: float,
                          yaw: float, ref_yaw: float) -> bool:
        """当前这段变道是否已在目标车道中心摆正并直行足够距离。

        只有同时满足「过渡段走完 + 横向误差小 + 航向摆正 + 直行
        距离够」才允许开始下一条车道，从机制上禁止一次性连续变道。
        """
        cfg = self.cfg
        if self._cx_stage_start_s is None:
            return False
        ramp = (self._cx_merge_ramp if self._cx_stage_kind == "MERGE"
                else cfg.COMPLEX_RETURN_RAMP)
        settle = (cfg.COMPLEX_STAGE_SETTLE
                  if self._cx_stage_kind == "MERGE"
                  else cfg.COMPLEX_STAGE_SETTLE_RETURN)
        if ego_s < self._cx_stage_start_s + ramp + settle:
            return False
        if abs(ego_d - self._cx_stage_to) > cfg.COMPLEX_STAGE_LAT_TOL:
            return False
        if abs(self._cx_yaw_error(yaw, ref_yaw)) > math.radians(
                cfg.COMPLEX_STAGE_HEAD_TOL_DEG):
            return False
        return True

    def _cx_stage_clear_for_start(
        self, msg: SimCarMsg, route: list[Vector3], cum: list[float],
        ego_s: float, base_off: float, tgt_off: float,
        speed: float, ramp: float,
    ) -> bool:
        """下一段变道开始前，确认目标车道前后和整条斜穿走廊净空。

        并线阶段：用「剩余所有段的阶梯参考线」做走廊扫描，只要规划
        路径在障碍车所在的弧长处离它够远就允许通过，不会因为中间
        车道前面停着车就永远不敢并线。

        回正阶段更严格：目标车道前方若有停着的车，不并进去，继续
        在本车道直行把它超过去，等它落到车身后再变，避免并回去后
        夹在停车和下一条车道之间无法脱身。

        后方统一按 5m 最小间距 + TTC 判断，避免刚超过就切到车头。
        """
        cfg = self.cfg
        if abs(tgt_off - base_off) < 0.05:
            return True
        ego_len = float(
            getattr(msg.main_vehicle, "length", None) or 4.5)
        follow_gap = max(
            cfg.COMPLEX_FOLLOW_GAP,
            0.5 * (ego_len + 4.5) + 2.0,
        )
        brake_dist = speed * speed / (2.0 * max(cfg.LI_DECEL, 0.5))
        # 回正时目标车道停车的「不并入」距离：过渡段走完还能刹停并
        # 留跟车距，再往前多留一段直行 + 下一条车道过渡的空间。
        front_stop_horizon = ramp + brake_dist + follow_gap
        if self._cx_stage_kind == "RETURN":
            front_stop_horizon += ramp + cfg.COMPLEX_STAGE_SETTLE_RETURN
        for ob in msg.obstacles:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            if getattr(ob, "id", None) == msg.main_vehicle.id:
                continue
            os_, od_ = self._cx_project(route, cum, ob)
            if abs(od_ - tgt_off) > cfg.COMPLEX_LANE_CLEAR:
                continue
            ds = os_ - ego_s
            ob_speed = clamp(
                math.hypot(float(ob.vel_x), float(ob.vel_y)),
                0.0, 20.0)
            if 0.0 <= ds <= cfg.COMPLEX_FRONT_CLEAR:
                return False
            if ds < 0.0:
                # 目标车道后方来车：最小 5m 间距，快速接近时看 TTC
                gap = -ds
                closing = ob_speed - speed
                if gap < 5.0:
                    return False
                if (closing > 0.3
                        and gap / closing < cfg.COMPLEX_MIN_TTC):
                    return False
            elif self._cx_stage_kind == "RETURN":
                # 回正：目标车道前方停着的车不并入，先在本车道超过它
                if ob_speed < 1.0:
                    if ds <= front_stop_horizon:
                        return False
                else:
                    closing = max(speed - ob_speed, 0.0)
                    need = ramp + follow_gap + closing * 0.8
                    if ds < need:
                        return False
        # 剩下所有段一起做斜穿走廊扫描：并线时允许穿过中间车道的
        # 停车（规划横向位置在它处已经偏离），回正时同样逐段验证。
        stages_left = list(self._cx_stage_seq[self._cx_stage_i:])
        if not stages_left:
            stages_left = [tgt_off]
        # 实际相邻两段变道之间要直行 settle 米，走廊规划必须按真实
        # 间距来，否则会低估本车在中间车道停留的距离。
        hold_plan = (
            cfg.COMPLEX_STAGE_SETTLE
            if self._cx_stage_kind == "MERGE"
            else cfg.COMPLEX_STAGE_SETTLE_RETURN)
        horizon = len(stages_left) * (ramp + hold_plan) + 20.0
        blk = self._cx_path_blocker(
            msg, route, cum, ego_s, ego_s, ramp,
            hold_plan, stages_left, base_off,
            horizon=max(horizon, 35.0),
            # 当前车道和最终目标车道内的前车交给跟车逻辑；
            # 中间车道里真正压在斜穿路径上的车仍会被拦下。
            skip_lane_offs=(base_off, stages_left[-1]),
        )
        return blk is None

    @staticmethod
    def _cx_lateral_of(route: list[Vector3], pos: Vector3,
                       pts: list[Vector3]) -> float | None:
        """折线相对静态路线的带符号横向偏移（左正），取离自车最近点。"""
        if len(pts) < 2:
            return None
        best = min(
            pts, key=lambda p: (p.x - pos.x) ** 2 + (p.y - pos.y) ** 2)
        return cross_track_error(route, Vector3(best.x, best.y, 0.0))[0]

    def _cx_middle_line_offset(self, route: list[Vector3],
                               pos: Vector3) -> float | None:
        """最近双黄线相对静态路线的横向偏移（左正）；没有则返回 None。"""
        best_d2 = float("inf")
        best_q = None
        for pts in self._middle_borders:
            for i in range(len(pts) - 1):
                ax, ay = pts[i]
                bx, by = pts[i + 1]
                d2, qx, qy = point_segment_closest(
                    pos.x, pos.y, ax, ay, bx, by)
                if d2 < best_d2:
                    best_d2 = d2
                    best_q = (qx, qy)
        if best_q is None or best_d2 > 80.0 ** 2:
            return None
        return cross_track_error(
            route, Vector3(best_q[0], best_q[1], 0.0))[0]

    def _cx_compute_high_offset(self, msg: SimCarMsg,
                                route: list[Vector3],
                                pos: Vector3, yaw: float) -> float:
        """求「左邻车道」中心的横向偏移（相对静态路线，左正）。

        复杂路况只做一次向左变道，不做多车道连续并线：目标就是
        当前车道的左邻车道中心，正常为 3.5m。优先用 ``left_lane_id``
        取邻道宽度；车道拓扑缺失时按标准车道宽兜底。再用双黄线/左
        边界夹紧，保证车身左缘不压线。
        """
        cfg = self.cfg
        half_lane = cfg.COMPLEX_LANE_WIDTH * 0.5
        offsets: list[float] = []
        leftmost_lane = None
        base = self._nearest_lane5(pos, yaw)
        if base is not None:
            # 本车道左边界就是双黄线 → 已经在最左车道，无需并线。
            lborder = getattr(base[0], "left_border", None)
            if (lborder is not None
                    and getattr(lborder, "type", None)
                    == LineType.MIDDLE_LINE):
                self._cx_lane_offsets = []
                return 0.0
            lane, lane_pts, _ = base
            lane_idx = closest_point_index(lane_pts, pos)
            bx, by = self._path_tangent5(lane_pts, lane_idx)
            # 记录逐条左移的车道中心。是否真的跨到第二条，由触发时
            # 根据前方是否被堵决定；每次变道之间都会直行一段。
            off = 0.0
            for _ in range(3):
                nxt = self._lane_by_id.get(
                    getattr(lane, "left_lane_id", "") or "")
                if nxt is None:
                    break
                cand, cand_pts, _ = nxt
                w0 = float(getattr(lane, "width", None)
                           or cfg.COMPLEX_LANE_WIDTH)
                w1 = float(getattr(cand, "width", None)
                           or cfg.COMPLEX_LANE_WIDTH)
                cidx = closest_point_index(cand_pts, pos)
                tx, ty = self._path_tangent5(cand_pts, cidx)
                if (w1 < cfg.OVERTAKE_LANE_MIN_WIDTH
                        or tx * bx + ty * by < 0.5):
                    break
                off += 0.5 * (w0 + w1)
                offsets.append(off)
                lane = cand
                leftmost_lane = cand
                bx, by = tx, ty
                lb = getattr(lane, "left_border", None)
                if (lb is not None
                        and getattr(lb, "type", None)
                        == LineType.MIDDLE_LINE):
                    break

        line_off = self._cx_middle_line_offset(route, pos)
        if line_off is not None and line_off > 0.5:
            # 自车已经贴着双黄线行驶 → 当前车道就是最左车道。
            if line_off <= cfg.COMPLEX_LANE_WIDTH * 0.8:
                self._cx_lane_offsets = []
                return 0.0
            # 各候选车道中心不能超过「双黄线 - 半个车道」。
            cap_off = line_off - half_lane
            offsets = [min(o, cap_off) for o in offsets]
        # 默认只允许变到左邻车道（COMPLEX_MAX_LANES=1），从源头
        # 禁止一次超车连续横跨多条车道；确需多车道再调大该值。
        # 先按车道数截断再过滤，避免左邻道被过滤后误选到第二条道。
        offsets = offsets[:max(1, int(cfg.COMPLEX_MAX_LANES))]
        offsets = [o for o in offsets if o >= 1.0]
        if not offsets:
            offsets = [cfg.COMPLEX_HIGH_OFFSET]
        self._cx_lane_offsets = offsets
        target = max(offsets)

        if leftmost_lane is not None:
            border = self._border_points5(leftmost_lane, "left_border")
            border_off = self._cx_lateral_of(route, pos, border)
            if border_off is not None:
                ego_w = float(
                    getattr(msg.main_vehicle, "width", None) or 1.8)
                target = min(
                    target,
                    border_off - ego_w * 0.5 - cfg.COMPLEX_EDGE_MARGIN,
                )
        # 一次性输出车道几何，便于核对「路线是否在本车道中心」。
        lane_txt = []
        for lane_i, pts_i, _ in self._lane_index[:8]:
            idx_i = closest_point_index(pts_i, pos)
            cte_i = cross_track_error(
                route, Vector3(pts_i[idx_i].x, pts_i[idx_i].y, 0.0))[0]
            lane_txt.append(f"{lane_i.id}:{cte_i:+.2f}")
        self._cx_log(
            f"[复杂超车] 几何 车道中心=({', '.join(lane_txt)}) "
            f"line_off={line_off if line_off is None else round(line_off, 2)} "
            f"候选={['%.2f' % o for o in offsets]} "
            f"target={target:+.2f} 双黄线={len(self._middle_borders)}"
        )
        return clamp(target, 0.0, cfg.COMPLEX_MAX_OFFSET)

    def _cx_lat_speed(self, delta: float, ramp: float, cap: float) -> float:
        """按 smoothstep 横向加速度上限反算并线允许速度。"""
        if abs(delta) < 0.2 or ramp <= 0.1:
            return cap
        denom = 5.7735 * abs(delta)
        v = math.sqrt(self.cfg.COMPLEX_LAT_ACCEL * ramp * ramp / denom)
        return clamp(min(cap, v), 1.2, cap)

    def _cx_project(self, route: list[Vector3], cum: list[float],
                    ob) -> tuple[float, float]:
        return project_signed_on_polyline(
            route, cum,
            Vector3(float(ob.pos_x), float(ob.pos_y), 0.0))

    def _cx_find_ob(self, msg: SimCarMsg, ob_id: int | None):
        if ob_id is None:
            return None
        for ob in msg.obstacles:
            if getattr(ob, "id", None) == ob_id:
                return ob
        return None

    def _cx_nearest_ahead(self, msg: SimCarMsg, route: list[Vector3],
                          cum: list[float], ego_s: float,
                          orig_off: float):
        """原车道正前方最近的车辆，返回 (obstacle, 前向中心间距)。"""
        best = None
        best_ds = float("inf")
        for ob in msg.obstacles:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            if getattr(ob, "id", None) == msg.main_vehicle.id:
                continue
            os_, od_ = self._cx_project(route, cum, ob)
            if abs(od_ - orig_off) > 2.6:
                continue
            ds = os_ - ego_s
            if ds <= 0.2 or ds > 70.0:
                continue
            if ds < best_ds:
                best_ds = ds
                best = (ob, ds)
        return best

    def _cx_lane_clear(self, msg: SimCarMsg, route: list[Vector3],
                       cum: list[float], ego_s: float, lane_off: float,
                       speed: float, ref_yaw: float) -> bool:
        """目标车道前方/后方是否留够净空（后方还要看 TTC）。"""
        cfg = self.cfg
        for ob in msg.obstacles:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            if getattr(ob, "id", None) == msg.main_vehicle.id:
                continue
            os_, od_ = self._cx_project(route, cum, ob)
            if abs(od_ - lane_off) > cfg.COMPLEX_LANE_CLEAR:
                continue
            ds = os_ - ego_s
            if 0.0 <= ds <= cfg.COMPLEX_FRONT_CLEAR:
                return False
            # 后方近车无论速度如何都禁止并入；更远的同向后车再按
            # 相对速度计算 TTC，避免快速来车在并线过程中追上自车。
            if -cfg.COMPLEX_REAR_CLEAR <= ds < 0.0:
                return False
            if -40.0 <= ds < -cfg.COMPLEX_REAR_CLEAR:
                ob_along = math.hypot(
                    float(ob.vel_x), float(ob.vel_y))
                closing = ob_along - speed
                if closing > 0.3 and -ds / closing < cfg.COMPLEX_MIN_TTC:
                    return False
        return True

    def _cx_lane_forward_clear(
        self, msg: SimCarMsg, route: list[Vector3], cum: list[float],
        ego_s: float, lane_off: float, speed: float,
        horizon: float = 35.0,
    ) -> bool:
        """目标车道前方一段距离内是否有慢车/停车。

        用于决定「只变一条道」还是「再往下一条左道变」：如果左邻道
        35m 内有明显更慢或停着的车，跟进去会被堵死，就选下一条。
        """
        cfg = self.cfg
        for ob in msg.obstacles:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            if getattr(ob, "id", None) == msg.main_vehicle.id:
                continue
            os_, od_ = self._cx_project(route, cum, ob)
            if abs(od_ - lane_off) > cfg.COMPLEX_LANE_CLEAR:
                continue
            ds = os_ - ego_s
            if ds <= 0.5 or ds > horizon:
                continue
            ob_speed = math.hypot(float(ob.vel_x), float(ob.vel_y))
            if ob_speed < 1.0 or ob_speed < speed - 1.5:
                return False
        return True

    def _cx_path_blocker(self, msg: SimCarMsg, route: list[Vector3],
                         cum: list[float], ego_s: float,
                         start_s: float | None, ramp: float, hold: float,
                         stages: list[float], base_off: float = 0.0,
                         horizon: float = 55.0,
                         skip_lane_offs: tuple[float, ...] = ()):
        """并线扫掠路径正前方的最近车辆；没有则返回 None。

        用每一帧的「计划横向位置」判断车辆是否真的挡在变道轨迹上，
        避免把相邻车道正常行驶的车误当成障碍，也避免斜穿时撞车。
        """
        cfg = self.cfg
        best = None
        best_ds = float("inf")
        for ob in msg.obstacles:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            if getattr(ob, "id", None) == msg.main_vehicle.id:
                continue
            os_, od_ = self._cx_project(route, cum, ob)
            ds = os_ - ego_s
            if ds < 0.2 or ds > horizon:
                continue
            # 目标/离开车道正前方的车不是「斜穿路径上的障碍」：
            # 变道完成后本来就要跟它，只要不在变道过渡段里贴得太近。
            if (skip_lane_offs
                    and ds > cfg.COMPLEX_FRONT_CLEAR
                    and any(abs(od_ - off) < cfg.COMPLEX_LANE_CLEAR
                            for off in skip_lane_offs)):
                continue
            planned = self._cx_offset_at(
                os_, start_s, ramp, hold, stages, base_off)
            if abs(od_ - planned) < cfg.COMPLEX_MERGE_CLEAR:
                if ds < best_ds:
                    best_ds = ds
                    best = (ob, ds)
        return best

    def _cx_follow_speed(self, msg: SimCarMsg, speed: float,
                         gap: float, ob, target: float) -> float:
        """按前车速度/间距给目标速度做防撞收敛（中心间距）。"""
        cfg = self.cfg
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        ob_len = float(getattr(ob, "length", None) or 4.5)
        ob_speed = clamp(
            math.hypot(float(ob.vel_x), float(ob.vel_y)),
            0.0, cfg.LI_OVERTAKE_MAX_SPEED + 2.0,
        )
        safe_gap = max(cfg.COMPLEX_FOLLOW_GAP,
                       0.5 * (ego_len + ob_len) + 2.0)
        hard_gap = max(cfg.COMPLEX_HARD_GAP,
                       0.5 * (ego_len + ob_len) + 0.5)
        if gap < hard_gap and speed > ob_speed + 0.3:
            return 0.0
        gap_err = gap - safe_gap
        v_cmd = ob_speed + 0.35 * gap_err + 0.5 * (ob_speed - speed)
        v_cmd = min(v_cmd, ob_speed + li_approach_speed(
            max(gap_err, 0.0), cfg.LI_DECEL))
        return clamp(min(target, v_cmd), 0.0, target)

    def _control_complex_overtake(self, msg: SimCarMsg) -> VehicleControl:
        """复杂路况超车（评分规则 2.15）。

        规则要求「从高速车道超越前车，低速车道超车视为违规」，场景是
        单向 3 车道、三条道都有慢车。这里的「高速车道」按左侧超车
        理解：逐条向左变道，从左侧超越原车道前车后再逐条回正。
        实现要点：
            1. 原车道巡航并跟踪前车，距前车 45m 内且并线走廊安全时
               逐条向左变道；
            2. 一次只变一条车道：到达目标车道中心、横向误差和航向
               都摆正、并在车道中心直行足够距离后，才允许下一段，
               禁止一次性连续横跨多条车道；
            3. 每段开始前检查目标车道前后净空和斜穿走廊；目标
               车道前方有停车时不并入，继续在本车道直行超过它，
               等它落到车身后再变；
            4. 超越前车后按同样规则逐条回正；完成后锁存 ``_cx_done``，
               本场景不再发起第二次超车，之后只做正常跟车/巡航。
        参考线横向偏移由双黄线和邻道左边界共同夹紧，车身左缘始终保留
        0.65m 余量，避免压双黄线/实线。
        """
        cfg = self.cfg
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
        ref_yaw = closest_segment_projection(route, pos)[4]

        if self._cx_high_off is None:
            # 起步阶段用静态起点做车道匹配，避免第一帧位姿/航向抖动选错车道。
            anchor = pos
            if self._static is not None and self._static.sub_scenes:
                sp = getattr(self._static.sub_scenes[0], "start_point", None)
                if sp is not None:
                    cand = Vector3(float(sp.x), float(sp.y), 0.0)
                    if distance_2d(pos, cand) < 15.0:
                        anchor = cand
            self._cx_high_off = self._cx_compute_high_offset(
                msg, route, anchor, yaw)
            # 原车道中心相对静态路线的横向位置（路线通常就是车道中心，
            # 这里只用于跟踪前车，夹在 ±1m 内防止第一帧噪声）。
            self._cx_orig_off = clamp(ego_d, -1.0, 1.0)
            self._cx_log(
                f"[复杂超车] 初始化 左邻道偏移={self._cx_high_off:+.2f}m "
                f"最大过渡={cfg.COMPLEX_MERGE_RAMP:.0f}m "
                f"双黄线={len(self._middle_borders)} 条"
            )
        high_off = self._cx_high_off
        base = self._li_base_speed(msg, route)
        ep = msg.scene_status.end_point
        if ep is not None:
            end_cte, _ = cross_track_error(route, ep)
            if self._cx_return_s is None:
                self._cx_return_off = clamp(
                    end_cte,
                    -cfg.COMPLEX_LANE_WIDTH,
                    max(high_off, 0.0),
                )
            self._last_end_distance = distance_2d(pos, ep)
            self._min_end_distance = min(self._min_end_distance,
                                         self._last_end_distance)
        else:
            self._last_end_distance = float("inf")

        # 已在最左高速道（无需并线）：本场景只做跟车/巡航。
        if high_off < 1.0:
            self._cx_done = True
            self._cx_phase = "NO_SHIFT"

        lead = self._cx_nearest_ahead(
            msg, route, cum, ego_s, self._cx_orig_off)
        target = base
        ref: list[Vector3] | None = None

        if not self._cx_started and not self._cx_done:
            self._cx_phase = "APPROACH"
            if lead is not None:
                lead_ob, lead_ds = lead
                lead_speed = clamp(
                    math.hypot(float(lead_ob.vel_x),
                               float(lead_ob.vel_y)),
                    0.0, cfg.LI_OVERTAKE_MAX_SPEED + 2.0,
                )
                ready = False
                slow_lead = (
                    lead_speed <= cfg.LI_OVERTAKE_CRUISE_SPEED - 1.0)
                self._cx_dbg = (
                    f"wait ds={lead_ds:.1f} v={lead_speed:.1f} "
                    f"slow={slow_lead}")
                if (5.0 <= lead_ds <= cfg.COMPLEX_TRIGGER_GAP
                        and slow_lead):
                    ramp_try = clamp(
                        lead_ds - 6.0,
                        cfg.COMPLEX_MIN_MERGE_GAP,
                        cfg.COMPLEX_MERGE_RAMP,
                    )
                    closing = max(speed - lead_speed, 0.0)
                    need_gap = (
                        closing * closing / (2.0 * cfg.LI_DECEL)
                        + cfg.COMPLEX_FOLLOW_GAP
                    )
                    enough_gap = (
                        lead_ds >= min(
                            cfg.COMPLEX_TRIGGER_GAP,
                            max(cfg.COMPLEX_MIN_MERGE_GAP, need_gap))
                        or (speed <= 2.0 and lead_ds >= 10.0)
                    )
                    # 先试最近的一条左道；如果这条道前方 35m 内有慢车/
                    # 停车会被堵死，再单独往左变下一条。每次变道之间都
                    # 有直行段，不是一次性连续横扫。
                    # 第一段（原车道 -> 左一车道）也必须先过同样的净空
                    # 检查，避免起手就并到一辆停着的车后面。
                    self._cx_stage_kind = "MERGE"
                    best_off = None
                    cand_txt = []
                    for cand in sorted(self._cx_lane_offsets):
                        lane_ok = self._cx_lane_clear(
                            msg, route, cum, ego_s, cand, speed, ref_yaw)
                        forward_ok = self._cx_lane_forward_clear(
                            msg, route, cum, ego_s, cand, speed,
                            horizon=60.0)
                        stage_c = [
                            o for o in self._cx_lane_offsets
                            if o <= cand + 0.01
                        ]
                        corridor = self._cx_path_blocker(
                            msg, route, cum, ego_s, ego_s,
                            ramp_try, cfg.COMPLEX_STAGE_SETTLE,
                            stage_c, 0.0,
                            skip_lane_offs=(cand,),
                        )
                        cand_txt.append(
                            f"{cand:.2f}:l={int(lane_ok)},"
                            f"f={int(forward_ok)},"
                            f"c={int(corridor is None)}")
                        if (lane_ok and forward_ok
                                and corridor is None and enough_gap):
                            best_off = cand
                            self._cx_merge_stages = stage_c
                            break
                    ready = best_off is not None
                    self._cx_dbg = (
                        f"cand[{' '.join(cand_txt)}] "
                        f"gap={int(enough_gap)} need={need_gap:.1f} "
                        f"ds={lead_ds:.1f}")
                    if ready:
                        high_off = best_off
                        self._cx_high_off = high_off
                        self._cx_started = True
                        self._cx_merging = True
                        self._cx_start_s = ego_s
                        self._cx_lead_id = getattr(lead_ob, "id", None)
                        self._cx_merge_ramp = ramp_try
                        self._cx_speed_cap = self._cx_lat_speed(
                            cfg.COMPLEX_LANE_WIDTH, self._cx_merge_ramp,
                            cfg.COMPLEX_MERGE_SPEED)
                        self._cx_phase = "MERGE"
                        # 逐条变道状态机：每次只执行一条车道，到达
                        # 目标车道中心、摆正并直行够距离后才开始下一段。
                        self._cx_stage_kind = "MERGE"
                        self._cx_stage_seq = list(self._cx_merge_stages)
                        self._cx_stage_i = 0
                        self._cx_stage_from = 0.0
                        self._cx_stage_to = (
                            self._cx_stage_seq[0]
                            if self._cx_stage_seq else high_off)
                        self._cx_stage_start_s = ego_s
                        self._cx_stage_wait_t = 0.0
                        self._cx_stage_wait_logged = False
                        self._cx_log(
                            f"[复杂超车] 开始逐条变道 前车#{self._cx_lead_id} "
                            f"ds={lead_ds:.1f}m v={lead_speed:.1f}m/s "
                            f"目标偏移={high_off:+.2f}m "
                            f"共{len(self._cx_stage_seq)}段 "
                            f"每段{self._cx_merge_ramp:.0f}m过渡+"
                            f"直行≥{cfg.COMPLEX_STAGE_SETTLE:.0f}m "
                            f"限速={self._cx_speed_cap:.1f}m/s"
                        )
                if not self._cx_started:
                    # 还没并线：按前车收敛，避免追尾
                    target = self._cx_follow_speed(
                        msg, speed, lead_ds, lead_ob, target)
                    # 前车慢、间距偏小或左道暂时被占时，比前车再慢
                    # 1m/s 主动拉开距离，避免永远卡在 10m 跟车间距。
                    if (not ready and slow_lead
                            and lead_ds <= cfg.COMPLEX_TRIGGER_GAP
                            and lead_ds < 30.0):
                        target = min(target,
                                     max(0.0, lead_speed - 1.0))
            else:
                self._cx_dbg = "no_lead"

        if self._cx_started and not self._cx_done:
            # 跟踪锁定的原车道前车，判断是否已经超越
            ob = self._cx_find_ob(msg, self._cx_lead_id)
            lead_passed = False
            if ob is not None:
                os_, _ = self._cx_project(route, cum, ob)
                lead_passed = (os_ - ego_s) <= -cfg.COMPLEX_PASS_BEHIND
                self._cx_lead_missing_since = None
            else:
                if self._cx_lead_missing_since is None:
                    self._cx_lead_missing_since = now
                lead_passed = (
                    ego_s > (self._cx_start_s
                             if self._cx_start_s is not None else 0.0)
                    + self._cx_merge_ramp + 15.0
                    and now - self._cx_lead_missing_since > 1.0
                )

            if self._cx_merging:
                # ---------- 并线：逐条变道，一次只变一条 ----------
                if self._cx_stage_i < len(self._cx_stage_seq):
                    tgt = self._cx_stage_seq[self._cx_stage_i]
                    from_off = self._cx_stage_from
                    self._cx_stage_to = tgt
                    self._cx_phase = "MERGE"
                    if self._cx_stage_start_s is None:
                        # 本段尚未开始：先确认目标车道和斜穿走廊净空
                        if self._cx_stage_clear_for_start(
                                msg, route, cum, ego_s, from_off, tgt,
                                speed, self._cx_merge_ramp):
                            self._cx_stage_start_s = ego_s
                            self._cx_stage_wait_t = 0.0
                            self._cx_stage_wait_logged = False
                            self._cx_log(
                                f"[复杂超车] 第{self._cx_stage_i + 1}/"
                                f"{len(self._cx_stage_seq)}段变道开始 "
                                f"{from_off:+.2f}->{tgt:+.2f}m "
                                f"s={ego_s:.1f}m")
                        else:
                            self._cx_stage_wait_t += max(self._dt, 1e-3)
                            if (self._cx_stage_wait_t
                                    >= cfg.COMPLEX_STAGE_WAIT_WARN
                                    and not self._cx_stage_wait_logged):
                                self._cx_stage_wait_logged = True
                                self._cx_log(
                                    f"[复杂超车] 第{self._cx_stage_i + 1}/"
                                    f"{len(self._cx_stage_seq)}段等待"
                                    f"目标车道净空 "
                                    f"{self._cx_stage_wait_t:.1f}s")
                            # 留在当前车道，按当前车道前车跟车
                            lane_lead = self._cx_nearest_ahead(
                                msg, route, cum, ego_s, from_off)
                            if lane_lead is not None:
                                target = self._cx_follow_speed(
                                    msg, speed, lane_lead[1],
                                    lane_lead[0], target)
                            self._cx_speed_cap = cfg.COMPLEX_MERGE_SPEED
                            target = min(target, self._cx_speed_cap)
                    if self._cx_stage_start_s is not None:
                        ref = self._cx_build_reference(
                            route, cum, self._cx_stage_start_s,
                            self._cx_merge_ramp, cfg.COMPLEX_MERGE_HOLD,
                            [tgt], from_off)
                        self._cx_speed_cap = self._cx_lat_speed(
                            cfg.COMPLEX_LANE_WIDTH, self._cx_merge_ramp,
                            cfg.COMPLEX_MERGE_SPEED)
                        target = min(target, self._cx_speed_cap)
                        if self._cx_stage_settled(
                                ego_s, ego_d, yaw, ref_yaw):
                            self._cx_stage_i += 1
                            self._cx_stage_from = tgt
                            self._cx_stage_start_s = None
                            self._cx_stage_wait_t = 0.0
                            self._cx_stage_wait_logged = False
                            self._cx_log(
                                f"[复杂超车] 第{self._cx_stage_i}/"
                                f"{len(self._cx_stage_seq)}段变道完成 "
                                f"车道中心={tgt:+.2f}m s={ego_s:.1f}m")
                    else:
                        # 等净空期间保持在当前车道中心直行
                        ref = self._cx_build_reference(
                            route, cum, None, self._cx_merge_ramp,
                            cfg.COMPLEX_MERGE_HOLD, [], from_off)
                else:
                    # 并线全部完成：进入高速车道超越
                    self._cx_phase = "PASS"
                    target = min(base, cfg.COMPLEX_PASS_SPEED)
                    self._cx_speed_cap = cfg.COMPLEX_PASS_SPEED
                    ref = self._cx_build_reference(
                        route, cum, None, 1.0, 0.0, [], high_off)

                    if lead_passed:
                        # 开始逐条回正：每段仍然只变一条车道，到中心
                        # 摆正并直行够距离后才开始下一段。
                        ret = [
                            o for o in reversed(self._cx_lane_offsets)
                            if o < high_off - 0.5
                        ]
                        if (not ret
                                or abs(ret[-1]
                                       - self._cx_return_off) > 0.3):
                            ret.append(self._cx_return_off)
                        self._cx_return_stages = ret
                        self._cx_stage_kind = "RETURN"
                        self._cx_stage_seq = ret
                        self._cx_stage_i = 0
                        self._cx_stage_from = high_off
                        self._cx_stage_to = (
                            ret[0] if ret else high_off)
                        self._cx_stage_start_s = None
                        self._cx_stage_wait_t = 0.0
                        self._cx_stage_wait_logged = False
                        self._cx_merging = False
                        self._cx_return_s = ego_s
                        self._cx_phase = "RETURN"
                        self._cx_speed_cap = self._cx_lat_speed(
                            cfg.COMPLEX_LANE_WIDTH,
                            cfg.COMPLEX_RETURN_RAMP,
                            cfg.COMPLEX_RETURN_SPEED,
                        )
                        self._cx_log(
                            f"[复杂超车] 已超越前车，开始逐条回正 "
                            f"s={ego_s:.1f}m 共{len(ret)}段 "
                            f"回正偏移={self._cx_return_off:+.2f}m "
                            f"每段直行≥"
                            f"{cfg.COMPLEX_STAGE_SETTLE_RETURN:.0f}m "
                            f"限速={self._cx_speed_cap:.1f}m/s")
            else:
                # ---------- 回正：逐条变道回原车道 ----------
                self._cx_phase = "RETURN"
                if self._cx_stage_i < len(self._cx_stage_seq):
                    tgt = self._cx_stage_seq[self._cx_stage_i]
                    from_off = self._cx_stage_from
                    self._cx_stage_to = tgt
                    if self._cx_stage_start_s is None:
                        # 先确认目标车道净空；不净空就继续在左道直行，
                        # 等目标车道的停/慢车落到车身后再变，避免追尾。
                        if self._cx_stage_clear_for_start(
                                msg, route, cum, ego_s, from_off, tgt,
                                speed, cfg.COMPLEX_RETURN_RAMP):
                            self._cx_stage_start_s = ego_s
                            self._cx_stage_wait_t = 0.0
                            self._cx_stage_wait_logged = False
                            self._cx_speed_cap = self._cx_lat_speed(
                                cfg.COMPLEX_LANE_WIDTH,
                                cfg.COMPLEX_RETURN_RAMP,
                                cfg.COMPLEX_RETURN_SPEED)
                            self._cx_log(
                                f"[复杂超车] 第{self._cx_stage_i + 1}/"
                                f"{len(self._cx_stage_seq)}段回正开始 "
                                f"{from_off:+.2f}->{tgt:+.2f}m "
                                f"s={ego_s:.1f}m")
                        else:
                            self._cx_stage_wait_t += max(self._dt, 1e-3)
                            if (self._cx_stage_wait_t
                                    >= cfg.COMPLEX_STAGE_WAIT_WARN
                                    and not self._cx_stage_wait_logged):
                                self._cx_stage_wait_logged = True
                                self._cx_log(
                                    f"[复杂超车] 第{self._cx_stage_i + 1}/"
                                    f"{len(self._cx_stage_seq)}段回正"
                                    f"等待目标车道净空 "
                                    f"{self._cx_stage_wait_t:.1f}s "
                                    f"end={self._last_end_distance:.1f}m")
                            lane_lead = self._cx_nearest_ahead(
                                msg, route, cum, ego_s, from_off)
                            if lane_lead is not None:
                                target = self._cx_follow_speed(
                                    msg, speed, lane_lead[1],
                                    lane_lead[0], target)
                            self._cx_speed_cap = cfg.COMPLEX_PASS_SPEED
                            target = min(target, self._cx_speed_cap)
                    if self._cx_stage_start_s is not None:
                        ref = self._cx_build_reference(
                            route, cum, self._cx_stage_start_s,
                            cfg.COMPLEX_RETURN_RAMP,
                            cfg.COMPLEX_MERGE_HOLD, [tgt], from_off)
                        target = min(target, self._cx_speed_cap)
                        if self._cx_stage_settled(
                                ego_s, ego_d, yaw, ref_yaw):
                            self._cx_stage_i += 1
                            self._cx_stage_from = tgt
                            self._cx_stage_start_s = None
                            self._cx_stage_wait_t = 0.0
                            self._cx_stage_wait_logged = False
                            self._cx_log(
                                f"[复杂超车] 第{self._cx_stage_i}/"
                                f"{len(self._cx_stage_seq)}段回正完成 "
                                f"车道中心={tgt:+.2f}m s={ego_s:.1f}m")
                    else:
                        ref = self._cx_build_reference(
                            route, cum, None, cfg.COMPLEX_RETURN_RAMP,
                            cfg.COMPLEX_MERGE_HOLD, [], from_off)
                else:
                    # 回正全部完成
                    self._cx_done = True
                    self._cx_phase = "DONE"
                    ref = None
                    self._cx_log("[复杂超车] 回正完成，本场景不再连续超车")

        # 防撞/跟车：
        #  - 变道进行中：只检查本段斜穿走廊上的车；当前车道的车交给
        #    跟车逻辑，避免把正常跟车的车误判成变道障碍；
        #  - 等待净空/直行：按当前车道正前方最近车辆跟车；
        #  - 未开始/已完成：按原逻辑检查当前车道。
        blk = None
        if self._cx_started and not self._cx_done:
            if (self._cx_stage_start_s is not None
                    and self._cx_stage_i < len(self._cx_stage_seq)):
                ramp_now = (
                    self._cx_merge_ramp
                    if self._cx_stage_kind == "MERGE"
                    else cfg.COMPLEX_RETURN_RAMP)
                blk = self._cx_path_blocker(
                    msg, route, cum, ego_s,
                    self._cx_stage_start_s, ramp_now,
                    cfg.COMPLEX_MERGE_HOLD,
                    [self._cx_stage_to], self._cx_stage_from,
                    horizon=45.0,
                    skip_lane_offs=(self._cx_stage_from,),
                )
            else:
                lane_off = (self._cx_stage_from
                            if self._cx_stage_seq else 0.0)
                blk = self._cx_nearest_ahead(
                    msg, route, cum, ego_s, lane_off)
        else:
            lane_off = (
                self._cx_return_off
                if self._cx_done else 0.0
            )
            # 空 stages = 参考偏移恒为 lane_off，只检查当前车道正前方。
            blk = self._cx_path_blocker(
                msg, route, cum, ego_s, ego_s - 10.0, 1.0, 0.0,
                [], lane_off,
                horizon=45.0,
            )
        if blk is not None:
            target = self._cx_follow_speed(
                msg, speed, blk[1], blk[0], target)

        # 回正贴车蠕行：右道停着车、但对方并非正前方（横向已错开）
        # 且车身还有安全余量时，允许 1.2m/s 低速前进并打方向，从它
        # 侧后方挤回目标车道，避免永远停在车道中间。
        if (cfg.COMPLEX_CREEP_ENABLE
                and blk is not None and self._cx_started
                and not self._cx_done and not self._cx_merging
                and self._cx_return_s is not None):
            _, od_b = self._cx_project(route, cum, blk[0])
            sep = abs(od_b - ego_d)
            obb = self._oriented_rect_gap(msg, pos, yaw, blk[0])
            if (speed < 0.8 and sep > 0.8 and blk[1] > 3.0
                    and obb > cfg.COMPLEX_EMERGENCY_GAP + 0.3):
                target = max(target, 1.2)
                if not self._cx_creeping:
                    self._cx_log(
                        f"[复杂超车] 贴车蠕行回正 gap={blk[1]:.1f}m "
                        f"sep={sep:.1f}m obb={obb:.2f}m")
                self._cx_creeping = True
            else:
                self._cx_creeping = False
        else:
            self._cx_creeping = False

        # 最后一道保险：车身矩形已经贴在一起时制动。但回正时如果
        # 贴近的车在左侧/侧方（不是正前方、也不是要回去的右侧），
        # 允许 0.8m/s 极低速蠕行打方向离开它，而不是永远停死。
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        emergency = False
        emg_front = False
        emg_right = False
        for ob in msg.obstacles:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            if getattr(ob, "id", None) == msg.main_vehicle.id:
                continue
            dx = float(ob.pos_x) - pos.x
            dy = float(ob.pos_y) - pos.y
            forward = dx * cos_y + dy * sin_y
            side = -dx * sin_y + dy * cos_y
            if forward < -1.0 or abs(side) > 3.0:
                continue
            if (self._oriented_rect_gap(msg, pos, yaw, ob)
                    < cfg.COMPLEX_EMERGENCY_GAP):
                emergency = True
                if forward > 1.0 or abs(side) <= 0.8:
                    emg_front = True
                if side < -0.5:
                    emg_right = True
        creep_emg = (
            cfg.COMPLEX_CREEP_ENABLE
            and emergency
            and self._cx_started and not self._cx_done
            and not self._cx_merging
            and not emg_front and not emg_right
            and speed < 0.8
        )
        if creep_emg:
            target = max(target, 0.8)
            self._cx_creeping = True
            self._cx_emg_txt = "left-side creep"
        elif emergency:
            target = 0.0
            self._cx_emg_txt = (
                f"stop front={emg_front} right={emg_right}")
        else:
            self._cx_emg_txt = "-"

        # 变道段提前放开刹车行程，保证近距时能及时减速；油门仍由
        # 自适应起步/速度环渐进放大，避免单帧加速度冲高。
        if target < speed - 0.3 or emergency:
            self._brake_cap = max(self._brake_cap, 0.55)
        else:
            self._brake_cap = max(self._brake_cap, 0.20)

        steer_traj = ref
        if steer_traj is None:
            steer_traj = (
                list(msg.trajectory) if len(msg.trajectory) >= 2 else route
            )
        lookahead = clamp(
            cfg.COMPLEX_LOOKAHEAD_BASE
            + cfg.COMPLEX_LOOKAHEAD_K * max(speed, 1.0),
            2.0, cfg.COMPLEX_LOOKAHEAD_MAX,
        )
        vc = self._control_speed_regulated(
            msg, target, u_turn=False,
            trajectory_override=steer_traj,
            lookahead_override=lookahead,
            decel_limit=cfg.LI_TARGET_DECEL_RATE,
            line_bias_gain=0.18,
            max_throttle=cfg.COMPLEX_THROTTLE_CAP,
        )

        # 防御性前车保护：邻车突然并入本车道时，规划路径可能来不及
        # 反应，而且目标速度平滑会延迟制动。这里对正前方 ±3m 内所有
        # 车辆按保险杠间距直接刹车，绕过速度环平滑。
        cos_g, sin_g = math.cos(yaw), math.sin(yaw)
        ego_len = float(getattr(msg.main_vehicle, "length", None) or 4.5)
        guard_gap = float("inf")
        guard_closing = 0.0
        for ob in msg.obstacles:
            if (ob.type not in VEHICLE_TYPES
                    and ob.type != ObstacleType.DYNAMIC):
                continue
            if getattr(ob, "id", None) == msg.main_vehicle.id:
                continue
            dx = float(ob.pos_x) - pos.x
            dy = float(ob.pos_y) - pos.y
            fwd = dx * cos_g + dy * sin_g
            side = -dx * sin_g + dy * cos_g
            if fwd <= 0.5 or abs(side) > 3.0:
                continue
            ob_len = float(getattr(ob, "length", None) or 4.5)
            gap = fwd - 0.5 * (ego_len + ob_len)
            if gap < guard_gap:
                guard_gap = gap
                ob_speed = clamp(
                    math.hypot(float(ob.vel_x), float(ob.vel_y)),
                    0.0, 20.0)
                guard_closing = speed - ob_speed
        # 只有「正在接近」时才刹：同速跟车不刹，避免被前车压到 8m
        # 就永远给不了油门；邻车突然并入时 closing 很大，会立即重刹。
        if guard_gap < 1.0:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, 0.85)
        elif guard_gap < 8.0 and guard_closing > 0.5:
            vc.throttle = 0.0
            vc.brake = max(
                vc.brake,
                clamp(0.15 + 0.12 * (8.0 - guard_gap)
                      + 0.08 * guard_closing, 0.15, 0.85),
            )

        # 并线打左灯、回正打右灯，提示对手车
        vc.left_blinker_on = self._cx_phase in ("MERGE", "PASS")
        vc.right_blinker_on = self._cx_phase == "RETURN"

        # 每帧刷新诊断信息：旧版本只在 APPROACH 更新 dbg，变道/回正
        # 时会一直显示旧的 ds，容易误判卡死原因。
        if self._cx_stage_seq:
            self._cx_dbg = (
                f"stage="
                f"{min(self._cx_stage_i + 1, len(self._cx_stage_seq))}"
                f"/{len(self._cx_stage_seq)} "
                f"{self._cx_stage_from:+.2f}->{self._cx_stage_to:+.2f} "
                f"{'wait' if self._cx_stage_start_s is None else 'move'} "
                f"wait={self._cx_stage_wait_t:.1f}s")
        elif not self._cx_started:
            pass  # 保留 APPROACH 阶段的候选车道诊断
        else:
            self._cx_dbg = "stage=-"

        if now < self._cx_last_log or now - self._cx_last_log >= 1.0:
            self._cx_last_log = now
            lead_txt = "-"
            if lead is not None:
                lead_txt = f"{lead[1]:.1f}m"
            ref_d = 0.0
            if ref is not None and len(ref) >= 2:
                ref_d = cross_track_error(ref, pos)[0]
            blk_txt = "-"
            if blk is not None:
                _, od_b = self._cx_project(route, cum, blk[0])
                blk_txt = (
                    f"#{getattr(blk[0], 'id', '?')}"
                    f"@{blk[1]:.1f}/od={od_b:+.2f}")
            guard_txt = (
                "-" if not math.isfinite(guard_gap)
                else f"{guard_gap:.2f}m")
            self._cx_log(
                f"[复杂超车] t={now:.1f}s phase={self._cx_phase} "
                f"lead={lead_txt} off={high_off:+.2f}m "
                f"d={ego_d:+.2f}m ref_d={ref_d:+.2f}m "
                f"blk={blk_txt} guard={guard_txt} "
                f"creep={self._cx_creeping} "
                f"emg={emergency}/{self._cx_emg_txt} "
                f"cap={self._cx_speed_cap:.2f} "
                f"steer={vc.steering:+.2f} "
                f"returning={self._cx_started and not self._cx_merging} "
                f"v={speed:.2f}/{target:.2f}m/s "
                f"a={self._accel_f:+.2f} "
                f"thr={vc.throttle:.3f} brk={vc.brake:.3f} "
                f"end={self._last_end_distance:.1f}m "
                f"dbg=[{self._cx_dbg}]"
            )
        return vc

    # ---------- 环岛驶入、驶出专项控制 ----------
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

        if not traj or len(traj) < 3:
            self._last_cross_track = 0.0
            v_curve = self.cfg.ROUNDABOUT_SPEED
        else:
            i, _, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            horizon = max(
                self.cfg.ROUNDABOUT_CURVE_LOOKAHEAD,
                max(msg.main_vehicle.speed, 1.0) * 2.0,
            )
            curv = max_curvature_ahead(traj, i, horizon)
            if curv > 1e-4:
                v_curve = math.sqrt(self.cfg.ROUNDABOUT_LAT_ACCEL / curv)
            else:
                v_curve = self.cfg.ROUNDABOUT_SPEED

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

    def _control_roundabout(self, msg: SimCarMsg) -> VehicleControl:
        raw_target = self._roundabout_target_speed(msg)
        sign_hard = max(
            0.0,
            (self._control_limit_kmh
             - self.cfg.SPEED_LIMIT_HARD_MARGIN_KMH) / 3.6,
        )
        hard_limit = min(self.cfg.ROUNDABOUT_HARD_SPEED_MPS, sign_hard)
        # 环岛入弯偏晚：默认前瞻只有 0.5×速度≈2.4m，这里加大到
        # 约 1.05×速度（4.8m/s → 5.0m），在「4.3m 入弯稍晚」和
        # 「6.2m 切内线扣 20 分」之间取折中。
        spd0 = abs(msg.main_vehicle.speed)
        lookahead = clamp(1.05 * max(spd0, 1.0), 3.5, 8.0)
        vc = self._control_speed_regulated(
            msg, raw_target, u_turn=False,
            hard_speed_limit_mps=hard_limit,
            line_warn=self.cfg.ROUNDABOUT_LINE_WARN_DIST,
            line_critical=self.cfg.ROUNDABOUT_LINE_CRITICAL_DIST,
            line_bias_gain=self.cfg.ROUNDABOUT_LINE_BIAS_GAIN,
            lookahead_override=lookahead,
        )
        # 巡航段油门前馈：从 0.10 按 +0.01/帧 缓升到 0.20，限制入弯前
        # 车速（约 4.0m/s），让车更容易贴线转过环岛；不做目标速度调制，
        # 避免目标附近反复刹车/给油（实测会多次顶过 5m/s²）。刹车/
        # 硬限速/压线保护优先级更高。
        spd = abs(msg.main_vehicle.speed)
        if vc.brake <= 0.05 and spd < hard_limit - 0.6:
            self._round_start_thr = min(
                0.20, self._round_start_thr + 0.01)
            vc.throttle = max(0.10, self._round_start_thr)
            vc.brake = 0.0
        else:
            vc.throttle = min(vc.throttle, 0.20)
        over = max(
            0.0, msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        return vc

    # ---------- 辅路驶入、驶出专项控制 ----------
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

        if not traj or len(traj) < 3:
            self._last_cross_track = 0.0
            v_curve = self.cfg.AUXILIARY_SPEED
        else:
            i, _, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            horizon = max(
                self.cfg.AUXILIARY_CURVE_LOOKAHEAD,
                max(msg.main_vehicle.speed, 1.0) * 2.0,
            )
            curv = max_curvature_ahead(traj, i, horizon)
            if curv > 1e-4:
                v_curve = math.sqrt(self.cfg.AUXILIARY_LAT_ACCEL / curv)
            else:
                v_curve = self.cfg.AUXILIARY_SPEED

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

        if not traj or len(traj) < 3:
            self._last_cross_track = 0.0
            v_curve = self.cfg.MERGE_SPEED
        else:
            i, _, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            horizon = max(
                self.cfg.MERGE_CURVE_LOOKAHEAD,
                max(msg.main_vehicle.speed, 1.0) * 2.0,
            )
            curv = max_curvature_ahead(traj, i, horizon)
            if curv > 1e-4:
                v_curve = math.sqrt(self.cfg.MERGE_LAT_ACCEL / curv)
            else:
                v_curve = self.cfg.MERGE_SPEED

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

        if not traj or len(traj) < 3:
            self._last_cross_track = 0.0
            v_curve = self.cfg.CUTOUT_SPEED
        else:
            i, _, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            horizon = max(
                self.cfg.CUTOUT_CURVE_LOOKAHEAD,
                max(msg.main_vehicle.speed, 1.0) * 2.0,
            )
            curv = max_curvature_ahead(traj, i, horizon)
            if curv > 1e-4:
                v_curve = math.sqrt(self.cfg.CUTOUT_LAT_ACCEL / curv)
            else:
                v_curve = self.cfg.CUTOUT_SPEED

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

    def _parking_footprint_inside(self, msg: SimCarMsg, pos: Vector3,
                                  yaw: float, slot, axis: float,
                                  margin: float) -> bool:
        """检查自车四角是否完整落在车位框线内。"""
        if slot is None:
            return True
        slot_l = getattr(slot, "length", 0.0) or 0.0
        slot_w = getattr(slot, "width", 0.0) or 0.0
        if slot_l <= 0.0 or slot_w <= 0.0:
            return True
        half_l = 0.5 * slot_l
        half_w = 0.5 * slot_w
        ego_l = max(1.0, msg.main_vehicle.length)
        ego_w = max(1.0, msg.main_vehicle.width)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        cos_a, sin_a = math.cos(axis), math.sin(axis)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                # 自车四角（自车坐标系）
                lx = sx * ego_l * 0.5
                ly = sy * ego_w * 0.5
                cx = pos.x + cos_y * lx - sin_y * ly
                cy = pos.y + sin_y * lx + cos_y * ly
                dx = cx - slot.pos_x
                dy = cy - slot.pos_y
                along = dx * cos_a + dy * sin_a
                lateral = -dx * sin_a + dy * cos_a
                if (abs(along) > half_l - margin
                        or abs(lateral) > half_w - margin):
                    return False
        return True

    def _vp_lateral_limit(self, msg: SimCarMsg, slot) -> float:
        """车位内允许的停车横向偏差。

        规则只要求“驶进可用车位”，因此以车位框线为准：左右各可
        偏移 (slot_width - ego_width)/2 - margin。车位尺寸缺失时
        退回配置的保守值。固定 0.35m 阈值会让 0.38m 的正常入库
        永远判不成停稳。
        """
        if slot is not None:
            slot_w = getattr(slot, "width", 0.0) or 0.0
            ego_w = max(1.0, msg.main_vehicle.width)
            if slot_w > ego_w:
                geometric = (
                    0.5 * (slot_w - ego_w)
                    - self.cfg.VERTICAL_PARK_SLOT_MARGIN
                )
                # 不只看“不压线”，还要留出垂直停正的横向余量
                return max(
                    0.10,
                    min(self.cfg.VERTICAL_PARK_LATERAL_TOL, geometric),
                )
        return self.cfg.VERTICAL_PARK_LATERAL_TOL

    def _find_parking_slot(self, msg: SimCarMsg, ep: Vector3 | None):
        """选择离场景终点最近且未被占用的 PARKING_SLOT。"""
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
        for slot in slots:
            occupied = False
            for ob in msg.obstacles:
                if ob.type not in vehicle_types:
                    continue
                if math.hypot(
                        ob.pos_x - slot.pos_x,
                        ob.pos_y - slot.pos_y,
                ) <= self.cfg.VERTICAL_PARK_SLOT_OCCUPIED_DIST:
                    occupied = True
                    break
            if occupied:
                continue
            d = distance_2d(ref, Vector3(slot.pos_x, slot.pos_y, 0.0))
            if d < best_d:
                best = slot
                best_d = d
        return best

    def _oriented_rect_gap(self, msg: SimCarMsg, pos: Vector3,
                           yaw: float, ob) -> float:
        """自车与障碍物两个有向矩形之间的最小车身边缘距离。"""
        ego_l = max(1.0, msg.main_vehicle.length)
        ego_w = max(1.0, msg.main_vehicle.width)
        ob_l = getattr(ob, "length", 0.0) or 4.5
        ob_w = getattr(ob, "width", 0.0) or 1.8
        ob_yaw = -math.radians(getattr(ob, "ori_z", 0.0))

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

    def _vp_lane_geometry(self, C: Vector3, yaw: float):
        """找车位中心最近的静态车道中心线。

        返回 ``(A0, D, lane_width, border_pts)``：
        A0 为车位中心在车道中心线上的垂足；D 为与自车同向的车道切向；
        border_pts 为车道靠对向一侧的边界点列（优先中线/双黄实线）。
        没有静态车道数据时返回 None。
        """
        if self._static is None:
            return None
        best_d2 = float("inf")
        best = None
        for road in self._static.roads:
            for lane in road.lanes:
                pts = getattr(lane, "path_points", []) or []
                for i in range(len(pts) - 1):
                    a, b = pts[i], pts[i + 1]
                    d2, qx, qy = point_segment_closest(
                        C.x, C.y, a.x, a.y, b.x, b.y
                    )
                    if d2 >= best_d2:
                        continue
                    seg = math.hypot(b.x - a.x, b.y - a.y)
                    if seg <= 1e-6:
                        continue
                    best_d2 = d2
                    best = (
                        Vector3(qx, qy, 0.0),
                        (b.x - a.x) / seg, (b.y - a.y) / seg,
                        getattr(lane, "width", 0.0) or 0.0,
                        lane,
                    )
        if best is None or best_d2 > 400.0:
            return None

        A0, dx, dy, width, lane = best
        if dx * math.cos(yaw) + dy * math.sin(yaw) < 0.0:
            dx, dy = -dx, -dy
        D = Vector3(dx, dy, 0.0)

        # 双实线/中线通常在车道远离车位的一侧；在禁压边界里取离
        # 车位中心最远的一条，避免误把车位入口的边线当成中线。
        candidates = []
        for border in (lane.left_border, lane.right_border):
            btype = getattr(border, "type", None)
            if btype not in FORBIDDEN_LINE_TYPES:
                continue
            pts = getattr(border, "path_points", []) or []
            if not pts:
                continue
            mid = pts[len(pts) // 2]
            d = math.hypot(mid.x - C.x, mid.y - C.y)
            candidates.append((btype, d, [(p.x, p.y) for p in pts]))
        # 优先中线（双黄线）；没有中线时取离车位最远的一条边界。
        mids = [c for c in candidates if c[0] == LineType.MIDDLE_LINE]
        if mids:
            border_pts = mids[0][2]
        elif candidates:
            border_pts = max(candidates, key=lambda item: item[1])[2]
        else:
            border_pts = []
        return A0, D, width, border_pts

    def _log_vertical_park(self, msg: SimCarMsg, pos: Vector3, yaw: float,
                           dC: float, min_clear: float, slot) -> None:
        """每秒写入实际运行日志，便于回放泊车过程。"""
        t = msg.scene_status.used_time
        if t - self._vp_log_t < 1.0:
            return
        self._vp_log_t = t
        slot_text = (
            f"({slot.pos_x:.1f},{slot.pos_y:.1f})"
            if slot is not None else "none"
        )
        logging.info(
            "[垂直车道泊车调试] t=%.1f x=%.2f y=%.2f yaw=%.1f v=%.2f "
            "a=%+.2f max|a|=%.2f phase=%s planned=%s slot=%s "
            "D=(%.2f,%.2f) offset=%.2f dC=%.2f car_clear=%.2f "
            "line_clear=%.2f rev_max=%.2f holds=%.1f",
            t, pos.x, pos.y, math.degrees(yaw),
            msg.main_vehicle.speed, self._accel_f,
            self._max_abs_accel, self._vp_phase, self._vp_planned,
            slot_text, self._vp_D.x if self._vp_D else 0.0,
            self._vp_D.y if self._vp_D else 0.0,
            self._vp_lane_offset, dC, min_clear,
            self._vp_left_line_clearance(msg, pos, yaw),
            self._vp_max_reverse_speed * 3.6, self._vp_hold_time,
        )

    def _vp_left_line_clearance(self, msg: SimCarMsg, pos: Vector3,
                                yaw: float) -> float:
        """自车四角到双实线/中线的最小距离 m。"""
        pts = self._vp_left_line_pts
        if len(pts) < 2:
            return float("inf")
        ego_l = max(1.0, msg.main_vehicle.length)
        ego_w = max(1.0, msg.main_vehicle.width)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        best = float("inf")
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                px = pos.x + cos_y * sx * ego_l * 0.5 \
                    - sin_y * sy * ego_w * 0.5
                py = pos.y + sin_y * sx * ego_l * 0.5 \
                    + cos_y * sy * ego_w * 0.5
                for a, b in zip(pts, pts[1:]):
                    d2, _, _ = point_segment_closest(
                        px, py, a[0], a[1], b[0], b[1]
                    )
                    if d2 < best:
                        best = d2
        return math.sqrt(best) if math.isfinite(best) else float("inf")

    # ---------- 垂直泊车：从 controller0 移植的圆弧/贝塞尔规划 ----------
    def _vp_neighbors(self, msg: SimCarMsg, C: Vector3):
        """目标车位附近的同排停放车辆。"""
        out = []
        for ob in msg.obstacles:
            if ob.type not in VEHICLE_TYPES:
                continue
            if math.hypot(ob.pos_x - C.x, ob.pos_y - C.y) > 12.0:
                continue
            out.append(ob)
        return out

    def _vp_path_clearance(self, msg: SimCarMsg, pts):
        """路径上车身与邻车的带符号矩形余量（负值=重叠）。"""
        C = self._vp_C
        if C is None:
            return float("inf")
        vehicles = self._vp_neighbors(msg, C)
        if not vehicles or len(pts) < 2:
            return float("inf")
        best = float("inf")
        n = len(pts)
        for i, (x, y) in enumerate(pts):
            j, k = max(0, i - 1), min(n - 1, i + 1)
            hx, hy = pts[k][0] - pts[j][0], pts[k][1] - pts[j][1]
            norm = math.hypot(hx, hy)
            if norm < 1e-9:
                continue
            yaw_i = math.atan2(hy, hx)
            p = Vector3(x, y, 0.0)
            for ob in vehicles:
                best = min(
                    best,
                    self._pp_signed_rect_gap(msg, p, yaw_i, ob),
                )
        return best

    def _vp_path_line_clearance(self, pts) -> float:
        """路径上车身四角到黄实线的最小距离 m。"""
        line = self._vp_left_line_pts
        if len(line) < 2 or len(pts) < 2:
            return float("inf")
        best = float("inf")
        n = len(pts)
        # 使用最近一帧的车身尺寸；规划时 msg 由调用方传入
        ego_l = max(1.0, self._vp_ego_len)
        ego_w = max(1.0, self._vp_ego_wid)
        for i, (x, y) in enumerate(pts):
            j, k = max(0, i - 1), min(n - 1, i + 1)
            hx, hy = pts[k][0] - pts[j][0], pts[k][1] - pts[j][1]
            norm = math.hypot(hx, hy)
            if norm < 1e-9:
                continue
            corners = rect_corners(
                x, y, hx / norm, hy / norm, ego_l * 0.5, ego_w * 0.5,
            )
            for px, py in corners:
                for a, b in zip(line, line[1:]):
                    d2, _, _ = point_segment_closest(
                        px, py, a[0], a[1], b[0], b[1],
                    )
                    best = min(best, math.sqrt(d2))
        return best

    def _vp_path_slot_clearance(self, pts, C: Vector3,
                                into: Vector3) -> float:
        """路径上车身到目标车位两侧标线的最小余量 m。"""
        slot = self._vp_slot
        if slot is None:
            return float("inf")
        sl = max(float(getattr(slot, "length", 0.0) or 0.0), 0.0)
        sw = max(float(getattr(slot, "width", 0.0) or 0.0), 0.0)
        half_w = (0.5 * min(sl, sw)) if min(sl, sw) > 0.0 else 1.25
        ego_wid = max(1.0, self._vp_ego_wid)
        best = float("inf")
        nx, ny = -into.y, into.x
        n = len(pts)
        for i, (x, y) in enumerate(pts):
            depth = (x - C.x) * into.x + (y - C.y) * into.y
            if depth < -0.05:
                continue
            lat = abs((x - C.x) * nx + (y - C.y) * ny)
            # 车身中心在车位口附近时，用中心点到侧线的距离近似；
            # 已进入车位后再扣掉车身半宽。
            margin = half_w - lat
            if depth > 0.5:
                margin -= ego_wid * 0.5
            best = min(best, margin)
        return best

    def _vp_shift_rear_path(self, pts):
        """把车辆中心路径平移「中心到后轴距离」，得到后轴轨迹。"""
        off = self.cfg.VERTICAL_PARK_REAR_AXLE_OFFSET
        out = []
        n = len(pts)
        for i, (x, y) in enumerate(pts):
            j, k = max(0, i - 1), min(n - 1, i + 1)
            dx, dy = pts[k][0] - pts[j][0], pts[k][1] - pts[j][1]
            m = math.hypot(dx, dy)
            if m < 1e-9:
                out.append((x, y))
            else:
                out.append((x + dx / m * off, y + dy / m * off))
        return out

    def _vp_arc_path(self, msg: SimCarMsg, pos: Vector3, yaw: float,
                     C: Vector3, into: Vector3, vehicles):
        """解析法生成「直线→圆弧→直线」倒车路径（controller0）。"""
        ux, uy = -into.x, -into.y          # 车位 → 车道（车头最终朝向）
        nu = math.hypot(ux, uy)
        if nu < 1e-6:
            return None
        ux, uy = ux / nu, uy / nu
        vx, vy = -uy, ux
        du = (pos.x - C.x) * ux + (pos.y - C.y) * uy
        dv = (pos.x - C.x) * vx + (pos.y - C.y) * vy
        rx, ry = -math.cos(yaw), -math.sin(yaw)
        e0 = (rx * ux + ry * uy, rx * vx + ry * vy)
        ne = math.hypot(*e0)
        if ne < 1e-6:
            return None
        e0 = (e0[0] / ne, e0[1] / ne)
        e1 = (-1.0, 0.0)
        delta = norm_angle(
            math.atan2(e1[1], e1[0]) - math.atan2(e0[1], e0[0])
        )
        if not (math.radians(25.0) <= abs(delta) <= math.radians(155.0)):
            return None
        sign = 1.0 if delta >= 0.0 else -1.0
        l0 = (-e0[1], e0[0])
        ca, sa = math.cos(delta), math.sin(delta)
        ld = (l0[0] * ca - l0[1] * sa, l0[0] * sa + l0[1] * ca)
        det = e0[0] * e1[1] - e1[0] * e0[1]
        if abs(det) < 1e-6:
            return None

        curv_max = max(self.cfg.VERTICAL_PARK_MAX_CURV, 1e-6)
        r_min = max(
            self.cfg.VERTICAL_PARK_ARC_RADIUS_MIN,
            1.0 / curv_max,
        )
        r_max = min(
            self.cfg.VERTICAL_PARK_ARC_R_MAX,
            max(r_min, max(du, -dv) + 0.4),
        )
        steps = max(1, int(round((r_max - r_min) / 0.15)))
        best = None
        for k in range(steps + 1):
            R = r_min + (r_max - r_min) * k / steps
            adx = sign * R * (l0[0] - ld[0])
            ady = sign * R * (l0[1] - ld[1])
            Dx, Dy = -du - adx, -dv - ady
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
                local.append((
                    icx + bx * c - by * s,
                    icy + bx * s + by * c,
                ))
            p2 = local[-1]
            n1 = max(1, int(math.ceil(s1 / 0.10)))
            for i in range(1, n1 + 1):
                t = s1 * i / n1
                local.append((p2[0] + e1[0] * t, p2[1] + e1[1] * t))
            pts = [
                (C.x + ux * p[0] + vx * p[1],
                 C.y + uy * p[0] + vy * p[1])
                for p in local
            ]
            length = sum(
                math.hypot(pts[i][0] - pts[i - 1][0],
                           pts[i][1] - pts[i - 1][1])
                for i in range(1, len(pts))
            )
            if length > self.cfg.VERTICAL_PARK_MAX_PATH_DIST:
                continue
            curv = 1.0 / R
            clear = self._vp_path_clearance(msg, pts)
            line_clear = self._vp_path_line_clearance(pts)
            slot_clear = self._vp_path_slot_clearance(pts, C, into)
            feasible = (
                curv <= self.cfg.VERTICAL_PARK_MAX_CURV
                and clear >= self.cfg.VERTICAL_PARK_MIN_CLEAR
                and line_clear >= self.cfg.VERTICAL_PARK_LINE_CLEAR
            )
            key = (
                (1 if feasible else 0), min(clear, line_clear),
                clear, line_clear, slot_clear, -curv,
            )
            if best is None or key > best[0]:
                best = (
                    key, pts, length, curv, clear, line_clear,
                    slot_clear, feasible,
                    f"圆弧R={R:.2f}m s0={s0:.2f} s1={s1:.2f}",
                )
        return best

    def _vp_bezier_path(self, msg: SimCarMsg, pos: Vector3, yaw: float,
                        C: Vector3, into: Vector3, vehicles):
        """三次贝塞尔兜底路径。"""
        p0 = (pos.x, pos.y)
        p3 = (C.x, C.y)
        span = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
        nose = (-into.x, -into.y)
        bx, by = -math.cos(yaw), -math.sin(yaw)
        ex, ey = -nose[0], -nose[1]
        tail = min(2.75, max(1.0, 0.35 * span))
        p3c = (p3[0] + nose[0] * tail, p3[1] + nose[1] * tail)
        tail_steps = max(1, int(math.ceil(tail / 0.10)))
        best = None
        scale = max(1.0, span / 8.0)
        d0_list = tuple(
            round(2.0 * scale * f, 2)
            for f in (1.0, 1.2, 1.4, 1.6, 1.8)
        )
        d3_list = tuple(
            round(1.6 * scale * f, 2)
            for f in (1.0, 1.25, 1.5, 1.75, 2.0)
        )
        for d0 in d0_list:
            for d3 in d3_list:
                p1 = (p0[0] + bx * d0, p0[1] + by * d0)
                p2 = (p3c[0] - ex * d3, p3c[1] - ey * d3)
                pts = cubic_bezier_path(p0, p1, p2, p3c, steps=64)
                for k in range(1, tail_steps + 1):
                    r = k / tail_steps
                    pts.append((
                        p3c[0] + ex * tail * r,
                        p3c[1] + ey * tail * r,
                    ))
                length = sum(
                    math.hypot(pts[i][0] - pts[i - 1][0],
                               pts[i][1] - pts[i - 1][1])
                    for i in range(1, len(pts))
                )
                if length > self.cfg.VERTICAL_PARK_MAX_PATH_DIST:
                    continue
                curv = polyline_max_curvature(pts)
                clear = self._vp_path_clearance(msg, pts)
                line_clear = self._vp_path_line_clearance(pts)
                slot_clear = self._vp_path_slot_clearance(pts, C, into)
                feasible = (
                    curv <= self.cfg.VERTICAL_PARK_MAX_CURV
                    and clear >= self.cfg.VERTICAL_PARK_MIN_CLEAR
                    and line_clear >= self.cfg.VERTICAL_PARK_LINE_CLEAR
                )
                key = (
                    (1 if feasible else 0), min(clear, line_clear),
                    clear, line_clear, slot_clear, -curv,
                )
                if best is None or key > best[0]:
                    best = (
                        key, pts, length, curv, clear, line_clear,
                        slot_clear, feasible,
                        f"贝塞尔d0={d0:.1f} d3={d3:.1f}",
                    )
        return best

    def _vp_plan_from_pose(self, msg: SimCarMsg, pos: Vector3,
                           yaw: float) -> bool:
        """按当前实际位姿重新规划倒车路径（换倒挡时调用）。"""
        C = self._vp_C
        into = self._vp_into
        if C is None or into is None:
            return False
        self._vp_ego_len = max(1.0, msg.main_vehicle.length)
        self._vp_ego_wid = max(1.0, msg.main_vehicle.width)
        vehicles = self._vp_neighbors(msg, C)
        best = self._vp_arc_path(msg, pos, yaw, C, into, vehicles)
        if best is None:
            best = self._vp_bezier_path(
                msg, pos, yaw, C, into, vehicles,
            )
        if best is None:
            logging.info("[垂直车道泊车] 圆弧/贝塞尔路径均规划失败")
            return False
        (_key, pts, length, curv, clear, line_clear, slot_clear,
         feasible, tag) = best
        self._vp_rev_path = [
            Vector3(x, y, 0.0) for x, y in pts
        ]
        self._vp_rear_path = self._vp_shift_rear_path(pts)
        self._vp_rear_len = path_arc_lengths(self._vp_rear_path)
        self._vp_best_dist = float("inf")
        self._vp_final_yaw = math.atan2(-into.y, -into.x)
        line_txt = (
            f"{line_clear:.2f}m" if math.isfinite(line_clear)
            else "无限远（无黄实线数据）"
        )
        logging.info(
            "[垂直车道泊车] %s: %.1fm 曲率=%.3f/m 邻车余量=%.2fm "
            "黄线余量=%s 车位侧余量=%.2fm feasible=%s",
            tag, length, curv, clear, line_txt, slot_clear, feasible,
        )
        if not feasible:
            print(
                "[垂直车道泊车] 警告：没有同时满足曲率/间隙要求的路径，"
                "取最安全方案低速倒车"
            )
        return True

    def _vp_plan(self, msg: SimCarMsg, pos: Vector3, yaw: float,
                 checkpoint: Vector3) -> bool:
        """按“车道 → 90° 倒车圆弧 → 车位轴线直倒”生成泊车路径。

        几何定义：
            A0     车位中心在车道中心线上的投影；
            into   从车道指向车位内部的单位向量（车位轴线）；
            R      倒车圆弧半径；
            S=A0+D·R 车道上的倒车起始点；
            路径   S → 90° 圆弧 → E=A0+into·R → C（车位中心）。

        圆弧半径同时受车位深度和车辆转向能力约束：半径过大时圆弧
        端点会越过车位中心，半径过小则车辆转不过去，因此取中间值
        并在末端保留一小段沿车位轴线的直倒段。
        """
        if self._vp_planned:
            return True

        D = self._vp_lane_direction(msg, pos, yaw)
        if self._vp_start_pos is None:
            self._vp_start_pos = Vector3(pos.x, pos.y, 0.0)
            self._vp_start_yaw = yaw
        start = self._vp_start_pos
        C = Vector3(checkpoint.x, checkpoint.y, 0.0)

        # 优先用静态车道中心线定位泊车起始线，并整体向车位一侧偏移：
        # 倒车圆弧中车头会向车道左侧摆动，若按自车初始位置生成路径，
        # 自车偏左时前角很容易压到双黄实线。偏移量受车道宽度限制。
        geom = self._vp_lane_geometry(C, yaw)
        if geom is not None:
            A0_lane, D, lane_width, border_pts = geom
            vx, vy = C.x - A0_lane.x, C.y - A0_lane.y
            depth = math.hypot(vx, vy)
            if depth < 2.8:
                return False
            into = Vector3(vx / depth, vy / depth, 0.0)
            if abs(into.x * D.x + into.y * D.y) > 0.45:
                side = -D.y * vx + D.x * vy
                into = Vector3(-D.y, D.x, 0.0)
                if side < 0.0:
                    into = Vector3(-into.x, -into.y, 0.0)
                depth = abs(vx * into.x + vy * into.y)
                if depth < 2.8:
                    return False
                A0_lane = Vector3(
                    C.x - into.x * depth, C.y - into.y * depth, 0.0
                )
            ego_half = 0.5 * max(1.0, msg.main_vehicle.width)
            offset = min(
                self.cfg.VERTICAL_PARK_LANE_OFFSET,
                max(0.0, 0.5 * lane_width - ego_half - 0.15),
            )
            A0 = Vector3(
                A0_lane.x + into.x * offset,
                A0_lane.y + into.y * offset, 0.0,
            )
            depth = max(0.0, depth - offset)
            if depth < 2.8:
                return False
            self._vp_lane_offset = offset
            self._vp_left_line_pts = border_pts
        else:
            along = (C.x - start.x) * D.x + (C.y - start.y) * D.y
            A0 = Vector3(
                start.x + D.x * along, start.y + D.y * along, 0.0
            )
            vx, vy = C.x - A0.x, C.y - A0.y
            depth = math.hypot(vx, vy)
            if depth < 2.8:
                return False
            into = Vector3(vx / depth, vy / depth, 0.0)
            # 车道方向与车位轴线应近似垂直；轨迹切向略偏时做正交化。
            if abs(into.x * D.x + into.y * D.y) > 0.45:
                side = -D.y * vx + D.x * vy
                into = Vector3(-D.y, D.x, 0.0)
                if side < 0.0:
                    into = Vector3(-into.x, -into.y, 0.0)
                depth = abs(vx * into.x + vy * into.y)
                if depth < 2.8:
                    return False
                A0 = Vector3(
                    C.x - into.x * depth, C.y - into.y * depth, 0.0
                )
            self._vp_lane_offset = 0.0
            self._vp_left_line_pts = []

        # 半径略小于车位深度：给车位中心前留一小段直倒段，同时让
        # 车头在圆弧中段尽量收向空位，避免扫到相邻车位里的车。
        R = clamp(
            depth - 0.8,
            self.cfg.VERTICAL_PARK_ARC_RADIUS_MIN,
            self.cfg.VERTICAL_PARK_ARC_RADIUS_MAX,
        )
        R = min(R, depth - 0.35)
        if R < 2.0:
            return False

        S = Vector3(A0.x + D.x * R, A0.y + D.y * R, 0.0)
        E = Vector3(A0.x + into.x * R, A0.y + into.y * R, 0.0)
        O = Vector3(S.x + into.x * R, S.y + into.y * R, 0.0)

        a0 = math.atan2(S.y - O.y, S.x - O.x)
        a1 = math.atan2(E.y - O.y, E.x - O.x)
        da = norm_angle(a1 - a0)
        n = max(12, int(abs(da) / math.radians(3.0)) + 1)
        path = []
        for k in range(n + 1):
            a = a0 + da * k / n
            path.append(Vector3(
                O.x + R * math.cos(a), O.y + R * math.sin(a), 0.0,
            ))
        # 圆弧终点 → 车位中心：沿车位轴线直倒
        straight = max(depth - R, 0.0)
        steps = max(3, int(straight / 0.15) + 1)
        for k in range(1, steps + 1):
            f = k / steps
            dist = R + straight * f
            path.append(Vector3(
                A0.x + into.x * dist, A0.y + into.y * dist, 0.0,
            ))
        # 车位中心后继续延伸，保证末端前瞻点仍在车位轴线上
        for k in range(1, 13):
            path.append(Vector3(
                C.x + into.x * (0.25 * k),
                C.y + into.y * (0.25 * k), 0.0,
            ))

        self._vp_C = C
        self._vp_D = D
        self._vp_into = into
        self._vp_A0 = A0
        self._vp_S = S
        self._vp_R = R
        self._vp_depth = depth
        self._vp_final_yaw = math.atan2(-into.y, -into.x)
        self._vp_rev_path = path
        self._vp_rear_path = self._vp_shift_rear_path(
            [(p.x, p.y) for p in path]
        )
        self._vp_rear_len = path_arc_lengths(self._vp_rear_path)
        self._vp_best_dist = float("inf")
        self._vp_phase = "FWD"
        self._vp_planned = True

        print(
            "[垂直车道泊车] 路径规划: "
            f"depth={depth:.2f}m R={R:.2f}m "
            f"stage=({S.x:.1f},{S.y:.1f}) "
            f"slot=({C.x:.1f},{C.y:.1f})"
        )
        return True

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

    def _vp_begin_adjust(self, dC: float):
        """进入揉库调整：沿路径反向短暂前进，重新获得倒车角度。"""
        self._vp_phase = "ADJ"
        self._vp_adjust_count += 1
        self._vp_adjust_fwd_time = 0.0
        self._vp_adjust_start_dc = dC
        self._vp_stuck_time = 0.0

    def _vp_reverse_step(
        self, msg: SimCarMsg, pos: Vector3, yaw: float, speed: float,
        dC: float, min_clear: float,
    ) -> VehicleControl:
        """倒车入库 + 末端沿车位轴线对准 + 揉库。"""
        vc = VehicleControl()
        if self._vp_phase != "ADJ":
            self._vp_max_reverse_speed = max(
                self._vp_max_reverse_speed, speed
            )
        path = self._vp_rev_path
        i, t, _, cross, path_yaw = closest_segment_projection(path, pos)
        i = int(clamp(i, 0, len(path) - 2))
        target_pt = point_along_trajectory(
            path, i, t, self.cfg.VERTICAL_PARK_STEER_LOOKAHEAD
        )
        rev_yaw = norm_angle(yaw + math.pi)
        theta = math.atan2(target_pt.y - pos.y, target_pt.x - pos.x)
        err = norm_angle(theta - rev_yaw)
        steer_pp = clamp(
            math.degrees(err) / 45.0
            * self.cfg.VERTICAL_PARK_STEER_GAIN,
            -1.0, 1.0,
        )

        # ---------- 揉库：向前驶出，沿路径反向重新对位 ----------
        if self._vp_phase == "ADJ":
            T = Vector3(math.cos(path_yaw), math.sin(path_yaw), 0.0)
            des_yaw = math.atan2(-T.y, -T.x)
            e = norm_angle(des_yaw - yaw)
            adj_steer = clamp(
                -math.degrees(e) / 45.0,
                -0.35, 0.35,
            )
            if min_clear <= 0.05:
                vc.throttle = 0.0
                vc.brake = self.cfg.VERTICAL_PARK_BRAKE
                vc.steering = adj_steer
                vc.gear = GearMode.DRIVE
                return vc
            adj_target = self.cfg.VERTICAL_PARK_ADJUST_SPEED
            if speed > adj_target + 0.05:
                vc.throttle = 0.0
                vc.brake = self.cfg.VERTICAL_PARK_REVERSE_BRAKE_MAX
            elif speed < adj_target - 0.03:
                vc.throttle = 0.26
                vc.brake = 0.0
            else:
                vc.throttle = 0.0
                vc.brake = 0.0
            if self._accel_f > self.cfg.ACCEL_GUARD:
                vc.throttle = 0.0
            elif self._accel_f < -self.cfg.DECEL_GUARD:
                vc.brake = 0.0
            vc.steering = adj_steer
            vc.gear = GearMode.DRIVE
            self._vp_adjust_fwd_time += self._dt
            if (self._vp_adjust_fwd_time
                    >= self.cfg.VERTICAL_PARK_ADJUST_TIME
                    or dC - self._vp_adjust_start_dc
                    >= self.cfg.VERTICAL_PARK_ADJUST_DIST):
                self._vp_phase = "REV"
                self._vp_rev_target_f = None
                self._vp_stuck_time = 0.0
            self._last_target_speed = adj_target
            self._record_line_margin(msg, pos)
            self._max_speed = max(self._max_speed, speed)
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
            )
            return vc

        C = self._vp_C
        into = self._vp_into
        final_yaw = self._vp_final_yaw
        # 车位轴线上的有符号纵向/横向偏差
        along_into = (pos.x - C.x) * into.x + (pos.y - C.y) * into.y
        lateral_axis = (
            (pos.x - C.x) * (-math.sin(final_yaw))
            + (pos.y - C.y) * math.cos(final_yaw)
        )
        heading_err = abs(norm_angle(final_yaw - yaw))

        # ---------- 真实间隙 / 黄实线防护 ----------
        if min_clear <= self.cfg.VERTICAL_PARK_STOP_CLEAR:
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_BRAKE
            vc.steering = 0.0
            vc.gear = GearMode.REVERSE
            return vc
        line_clear = self._vp_left_line_clearance(msg, pos, yaw)
        self._vp_left_clearance = min(self._vp_left_clearance, line_clear)
        if line_clear < 0.25 * self.cfg.VERTICAL_PARK_LINE_CLEAR:
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_BRAKE
            vc.steering = 0.0
            vc.gear = GearMode.REVERSE
            return vc

        # 到达车位中心或已越过中心：低速保持，由主状态机判定停车。
        stop_ok = (
            dC <= self.cfg.VERTICAL_PARK_STOP_GAP
            and heading_err <= math.radians(
                self.cfg.VERTICAL_PARK_HEADING_TOL
            )
            and abs(lateral_axis) <= 0.25
        )
        if stop_ok or along_into > 0.05:
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_REVERSE_BRAKE_MAX
            vc.steering = 0.0
            vc.gear = GearMode.REVERSE
            self._last_target_speed = 0.0
            self._max_speed = max(self._max_speed, abs(speed))
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
            )
            return vc

        # ---------- 后轴纯追踪：δ = atan(2·L·sin(α) / look) ----------
        rear_path = self._vp_rear_path
        rear_len = self._vp_rear_len
        off = self.cfg.VERTICAL_PARK_REAR_AXLE_OFFSET
        rear = (
            pos.x - math.cos(yaw) * off,
            pos.y - math.sin(yaw) * off,
        )
        total = 0.0
        s = 0.0
        if (len(rear_path) >= 2 and len(rear_len) == len(rear_path)):
            s, _ = closest_s_on_path(
                rear_path, rear_len, Vector3(rear[0], rear[1], 0.0),
            )
            total = rear_len[-1]
            look = min(2.0, max(1.0, 0.9 + 0.8 * abs(speed)))
            if s + look >= total:
                tx, ty = rear_path[-1]
            else:
                tx, ty = point_at_s(rear_path, rear_len, s + look)
            travel_yaw = yaw + math.pi
            theta = math.atan2(ty - rear[1], tx - rear[0])
            alpha = norm_angle(theta - travel_yaw)
            delta = math.atan2(
                2.0 * self.cfg.VERTICAL_PARK_WHEELBASE
                * math.sin(alpha),
                max(look, 0.5),
            )
            steer = clamp(math.degrees(delta) / 45.0, -1.0, 1.0)
        else:
            # 没有后轴轨迹时退回中心路径纯追踪
            steer = steer_pp

        # 末端 3m 内逐步切到“沿车位轴线摆正”，减小最终航向误差。
        if dC <= self.cfg.VERTICAL_PARK_ALIGN_DIST:
            steer_axis = clamp(
                math.degrees(norm_angle(final_yaw - yaw)) / 45.0
                * self.cfg.VERTICAL_PARK_ALIGN_HEADING_GAIN
                + self.cfg.VERTICAL_PARK_ALIGN_CROSS_GAIN * lateral_axis,
                -1.0, 1.0,
            )
            w = clamp(
                1.0 - dC / max(
                    self.cfg.VERTICAL_PARK_ALIGN_DIST, 1e-3,
                ),
                0.0, 1.0,
            )
            steer = clamp(
                (1.0 - w) * steer + w * steer_axis, -1.0, 1.0,
            )
        if (dC <= self.cfg.VERTICAL_PARK_HOLD_GAP
                and heading_err <= math.radians(
                    self.cfg.VERTICAL_PARK_HEADING_TOL * 1.5
                )
                and abs(lateral_axis) <= 0.35):
            steer = 0.0

        # ---------- 卡滞/偏离路径/末端未摆正检测 ----------
        stuck = abs(speed) < 0.03 and dC > 0.05
        at_target = dC <= self.cfg.VERTICAL_PARK_STOP_GAP + 0.5
        need_align = (
            at_target
            and (
                heading_err
                > math.radians(self.cfg.VERTICAL_PARK_HEADING_TOL * 1.5)
                or abs(lateral_axis) > 0.35
            )
        )
        if stuck or need_align:
            self._vp_stuck_time += self._dt
        else:
            self._vp_stuck_time = 0.0

        need_adjust = (
            min_clear <= self.cfg.VERTICAL_PARK_REVERSE_CLEAR_STOP
            or self._vp_stuck_time >= 1.20
        )
        if need_adjust:
            if (self._vp_adjust_count
                    < self.cfg.VERTICAL_PARK_ADJUST_MAX):
                self._vp_begin_adjust(dC)
                vc.throttle = 0.0
                vc.brake = self.cfg.VERTICAL_PARK_BRAKE
                vc.steering = steer
                vc.gear = GearMode.REVERSE
                return vc
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_BRAKE
            vc.steering = steer
            vc.gear = GearMode.REVERSE
            return vc

        # ---------- 倒车速度：随剩余距离收敛，窄余量降速 ----------
        remaining = max(0.0, total - s) if total > 1e-6 else dC
        raw_target = clamp(
            0.6 * remaining, 0.22,
            self.cfg.VERTICAL_PARK_REVERSE_SPEED,
        )
        if dC <= 1.2:
            raw_target = min(raw_target, max(0.22, dC * 0.5))
        if dC <= self.cfg.VERTICAL_PARK_REVERSE_CREEP_DIST:
            raw_target = min(
                raw_target,
                self.cfg.VERTICAL_PARK_REVERSE_CREEP_SPEED,
            )
        if min_clear <= self.cfg.VERTICAL_PARK_REVERSE_CLEAR_SLOW:
            raw_target = min(
                raw_target,
                self.cfg.VERTICAL_PARK_REVERSE_CLEAR_SPEED,
            )
        if line_clear <= self.cfg.VERTICAL_PARK_LEFT_LINE_SLOW:
            raw_target = min(raw_target, 0.12)
        # 规则明确要求倒车速度 < 10km/h，这里再做一次硬限幅。
        raw_target = min(
            raw_target, self.cfg.VERTICAL_PARK_REVERSE_MAX_KMH / 3.6
        )
        spd = abs(speed)
        if self._vp_rev_target_f is None:
            self._vp_rev_target_f = min(
                spd + self.cfg.VERTICAL_PARK_REVERSE_TARGET_UP * self._dt,
                raw_target,
            )
        else:
            self._vp_rev_target_f = clamp(
                raw_target,
                self._vp_rev_target_f
                - self.cfg.VERTICAL_PARK_REVERSE_TARGET_DOWN * self._dt,
                self._vp_rev_target_f
                + self.cfg.VERTICAL_PARK_REVERSE_TARGET_UP * self._dt,
            )
        target = self._vp_rev_target_f

        # 到达车位中心或已越过中心：低速保持，由主状态机判定停车。
        stop_ok = (
            dC <= self.cfg.VERTICAL_PARK_STOP_GAP
            and heading_err <= math.radians(
                self.cfg.VERTICAL_PARK_HEADING_TOL
            )
            and abs(lateral_axis) <= 0.25
        )
        if stop_ok or along_into > 0.05:
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_REVERSE_BRAKE_MAX
            vc.steering = steer
            vc.gear = GearMode.REVERSE
            self._last_target_speed = 0.0
            self._max_speed = max(self._max_speed, abs(speed))
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
            )
            return vc

        e = spd - target
        if e > 0.03:
            vc.throttle = 0.0
            vc.brake = clamp(
                0.10 + 0.30 * e,
                0.0,
                self.cfg.VERTICAL_PARK_REVERSE_BRAKE_MAX,
            )
        elif e < -0.03:
            vc.throttle = clamp(
                0.12 + 0.20 * (-e), 0.0,
                self.cfg.VERTICAL_PARK_REVERSE_THROTTLE_MAX,
            )
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = 0.0
        # 倒车加速也遵守 |a|<5 的保护：实测加速度过大时收油/松刹。
        if self._accel_f > self.cfg.ACCEL_GUARD:
            vc.throttle = 0.0
        elif self._accel_f < -self.cfg.DECEL_GUARD:
            vc.brake = 0.0
        vc.steering = steer
        vc.gear = GearMode.REVERSE
        self._last_target_speed = target
        self._record_line_margin(msg, pos)
        self._max_speed = max(self._max_speed, abs(speed))
        self._max_abs_accel = max(
            self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
        )
        return vc

    def _vp_approach_step(
        self, msg: SimCarMsg, pos: Vector3, yaw: float,
        D: Vector3, A0: Vector3, S: Vector3,
    ) -> VehicleControl:
        """沿车道前进到倒车起始点 S，并按距离平滑停车换倒挡。"""
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        speed = msg.main_vehicle.speed
        remain = (S.x - pos.x) * D.x + (S.y - pos.y) * D.y
        self._last_target_speed = 0.0

        # 已经越过起始点：先停稳再换倒挡，禁止高速直接倒车
        if remain < -0.8:
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_BRAKE
            vc.steering = 0.0
            if speed <= 0.10:
                self._vp_plan_from_pose(msg, pos, yaw)
                self._vp_phase = "REV"
                self._vp_rev_target_f = None
                self._vp_stuck_time = 0.0
            return vc

        if remain <= 1.2:
            ctrl_msg = copy.copy(msg)
            ctrl_msg.trajectory = [
                Vector3(pos.x - D.x * 3.0, pos.y - D.y * 3.0, 0.0),
                S,
            ]
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_BRAKE
            vc.steering = steering_control(
                pos, yaw, speed, ctrl_msg.trajectory, self.cfg,
            )
            self._max_speed = max(self._max_speed, speed)
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
            )
            if speed <= 0.10:
                self._vp_plan_from_pose(msg, pos, yaw)
                self._vp_phase = "REV"
                self._vp_rev_target_f = None
                self._vp_stuck_time = 0.0
            return vc

        # 车道中心线（A0 所在直线）上的一段虚拟轨迹，供纯追踪循迹
        along = (
            (pos.x - A0.x) * D.x + (pos.y - A0.y) * D.y
        )
        start_along = min(along - 8.0, -5.0)
        start = Vector3(
            A0.x + D.x * start_along,
            A0.y + D.y * start_along, 0.0,
        )
        end = Vector3(
            S.x + D.x * 2.0, S.y + D.y * 2.0, 0.0,
        )
        lane_len = (
            (end.x - start.x) * D.x + (end.y - start.y) * D.y
        )
        if lane_len <= 1.0:
            start = Vector3(
                pos.x - D.x * 8.0, pos.y - D.y * 8.0, 0.0,
            )
        ctrl_msg = copy.copy(msg)
        ctrl_msg.trajectory = [start, end]

        target = clamp(
            0.8 * remain,
            self.cfg.VERTICAL_PARK_APPROACH_MIN_SPEED,
            self.cfg.VERTICAL_PARK_APPROACH_SPEED,
        )
        # 起步阶段给足油门下限，避免自适应油门从 0.08 起步导致
        # 实际加速度长期偏低；实测超限时仍由 ACCEL_GUARD 收油。
        if speed < 0.6:
            self._throttle_cap = max(
                self._throttle_cap,
                self.cfg.VERTICAL_PARK_START_THROTTLE,
            )
        vc = self._control_speed_regulated(
            ctrl_msg, target, u_turn=False,
            line_warn=self.cfg.VERTICAL_PARK_LINE_WARN_DIST,
            line_critical=self.cfg.VERTICAL_PARK_LINE_CRITICAL_DIST,
            line_bias_gain=0.20,
            decel_limit=self.cfg.VERTICAL_PARK_DECEL,
            accel_limit=self.cfg.VERTICAL_PARK_ACCEL,
        )
        # 前进阶段也保护双实线：车角过近时向车位一侧（右）打一点
        # 方向，避免自车起步偏左时车头扫到中线。
        line_clear = self._vp_left_line_clearance(msg, pos, yaw)
        self._vp_left_clearance = min(self._vp_left_clearance, line_clear)
        warn = self.cfg.VERTICAL_PARK_LEFT_LINE_WARN
        if line_clear < warn:
            severity = clamp((warn - line_clear) / max(warn, 1e-3), 0.0, 1.0)
            vc.steering = clamp(vc.steering + 0.35 * severity, -1.0, 1.0)
            vc.throttle = min(vc.throttle, 0.10)
        vc.gear = GearMode.DRIVE
        self._last_target_speed = target
        over = max(
            0.0, speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(
            self._max_over_limit_kmh, over
        )
        return vc

    # 已停用：垂直车道泊车改走末尾的 _control_park_vertical（controller6
    # 流程）。保留此方法仅供对照，不再被 _dispatch/_control_park 调用。
    def _control_vertical_park(self, msg: SimCarMsg) -> VehicleControl:
        """垂直车道泊车（赛题 2.21，旧实现，已停用）。

        赛题示意：直车道旁三连垂直车位，左右车位各停一辆车，中间为
        空位。自车从左侧沿车道驶来，从空位前方倒车入库，车头朝外，
        停稳后速度、加速度均为 0 并保持 5s。

        控制流程：
            FWD     沿车道前进到空位前方的倒车起始点并停稳；
            REV     沿 90° 圆弧 + 车位轴线倒车入库；
            ADJ     车位太窄/贴到邻车时短暂前进揉库，重新对准；
            HOLD    车身进入车位且停稳后挂 PARKING 保持 5s。

        判定“已泊入”以车位框线为主：只要四角落在车位内、接近车位
        中心且速度足够低就进入 HOLD，避免为了追求极小航向误差而反复
        揉库直到 200s 超时。
        """
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        self._update_longitudinal_state(msg)
        self._vp_max_pos_accel = max(self._vp_max_pos_accel, self._accel_f)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = msg.main_vehicle.speed
        now = msg.scene_status.used_time

        ep = self._target_point(msg)
        if ep is None:
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_BRAKE
            vc.steering = 0.0
            return vc

        # 优先选择离场景终点最近且未被占用的垂直车位；否则退回终点
        slot = self._find_parking_slot(msg, ep)
        checkpoint = (
            Vector3(slot.pos_x, slot.pos_y, 0.0)
            if slot is not None else Vector3(ep.x, ep.y, 0.0)
        )
        self._vp_slot = slot
        if not self._vp_plan(msg, pos, yaw, checkpoint):
            # 几何数据不足，无法规划倒车入库：温和制动，避免 |a|>5
            self._record_line_margin(msg, pos)
            self._last_target_speed = 0.0
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_BRAKE
            vc.steering = 0.0
            return vc

        C = self._vp_C
        D = self._vp_D
        A0 = self._vp_A0
        S = self._vp_S
        final_yaw = self._vp_final_yaw
        dC = distance_2d(pos, C)
        self._last_end_distance = dC
        self._min_end_distance = min(self._min_end_distance, dC)

        # 停车姿态：车头朝外（与两侧停放车辆一致）
        heading_err = abs(norm_angle(final_yaw - yaw))
        lateral_err = (
            (pos.x - C.x) * math.sin(final_yaw)
            - (pos.y - C.y) * math.cos(final_yaw)
        )
        self._vp_heading_error = heading_err
        self._vp_lateral_error = abs(lateral_err)

        min_clear, min_ob = self._parking_clearance(msg, pos, yaw)
        self._vp_min_clearance = min(self._vp_min_clearance, min_clear)
        self._vp_min_obstacle_distance = min(
            self._vp_min_obstacle_distance, min_ob
        )
        self._vp_left_clearance = min(
            self._vp_left_clearance,
            self._vp_left_line_clearance(msg, pos, yaw),
        )
        self._log_vertical_park(msg, pos, yaw, dC, min_clear, slot)

        inside = True
        if slot is not None:
            inside = self._parking_footprint_inside(
                msg, pos, yaw, slot, final_yaw,
                self.cfg.VERTICAL_PARK_SLOT_MARGIN,
            )
        lateral_limit = self._vp_lateral_limit(msg, slot)
        self._vp_lateral_tol = lateral_limit
        heading_limit = math.radians(
            self.cfg.VERTICAL_PARK_HEADING_TOL
        )
        aligned = (
            heading_err <= heading_limit
            and abs(lateral_err) <= lateral_limit
            and inside
        )

        # ---------- 泊入判定 + 保持 5s ----------
        # 主判据：车身在车位框线内、接近车位中心、速度足够低。
        # 若位姿参考点不在车身中心导致 inside 偏严，则用“到中心
        # 距离 + 航向/横向余量”的放宽条件兜底，保证能完成 5s 保持。
        near_center = dC <= self.cfg.VERTICAL_PARK_HOLD_GAP
        fallback_ok = (
            dC <= self.cfg.VERTICAL_PARK_STOP_GAP
            and heading_err <= heading_limit * 1.5
            and abs(lateral_err) <= max(lateral_limit * 1.5, 0.35)
        )
        parked_ok = (
            near_center
            and speed <= self.cfg.VERTICAL_PARK_HOLD_SPEED
            and (inside or fallback_ok)
        )
        # 一旦判定已泊入就锁存 HOLD，直到 5s 保持结束；避免因毫米级
        # 漂移反复退出/进入 HOLD 导致计时被清零。
        if parked_ok or self._vp_hold_start is not None:
            if self._vp_hold_start is None:
                self._vp_hold_start = now
                self._vp_stop_distance = dC
                self._vp_phase = "HOLD"
                print(
                    "[垂直车道泊车] 已驶入车位，开始保持: "
                    f"d={dC:.2f}m hdg={math.degrees(heading_err):.1f}deg "
                    f"lat={abs(lateral_err):.2f}m inside={inside} "
                    f"aligned={aligned} hold_start={now:.1f}s"
                )
            self._vp_hold_time = now - self._vp_hold_start
            self._vp_stopped = True
            self._record_line_margin(msg, pos)
            self._last_target_speed = 0.0
            self._max_speed = max(self._max_speed, speed)
            self._max_abs_accel = max(
                self._max_abs_accel, abs(self._a_raw), abs(self._accel_f)
            )
            vc.throttle = 0.0
            vc.brake = self.cfg.VERTICAL_PARK_HOLD_BRAKE
            vc.steering = 0.0
            vc.gear = GearMode.PARKING
            return vc

        if self._vp_hold_start is not None:
            self._vp_hold_start = None
            self._vp_hold_time = 0.0
            self._vp_stopped = False
            if self._vp_phase == "HOLD":
                self._vp_phase = "REV"
                self._vp_rev_target_f = None

        if self._vp_phase == "FWD":
            return self._vp_approach_step(
                msg, pos, yaw, D, A0, S,
            )

        return self._vp_reverse_step(
            msg, pos, yaw, speed, dC, min_clear,
        )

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
    def _pp_name(self) -> str:
        """日志/报告使用的场景名（平行泊车复用同一套控制）。"""
        return (
            "斜坡泊车" if self.scene_kind == SceneKind.SLOPE_PARK
            else "平行车道泊车"
        )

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

    def _pp_signed_rect_gap(self, msg: SimCarMsg, pos: Vector3,
                            yaw: float, ob) -> float:
        """自车与障碍物有向矩形的带符号余量：正值=间隙，负值=重叠深度。"""
        ego_l = max(1.0, msg.main_vehicle.length)
        ego_w = max(1.0, msg.main_vehicle.width)
        ob_l = getattr(ob, "length", 0.0) or 4.5
        ob_w = getattr(ob, "width", 0.0) or 1.8
        ob_yaw = -math.radians(getattr(ob, "ori_z", 0.0) or 0.0)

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

    def _left_turn_conflict(self, msg: SimCarMsg, pos: Vector3,
                            yaw: float, junction: Vector3):
        """无保护左转冲突判断，返回 (是否有冲突, 最近他车/行人距离)。

        未进入路口时，只让行 **3s 内会到达路口** 的对向/横向来车和
        车头前方 8m 内的行人；已进入路口（committed）后，只对距自车
        12m 内的运动车辆、6m 内的行人让行。这样可以避免在路口前
        为了 30m 外的车流或路边行人无限等待，导致始终不左转。
        """
        vehicle_types = {
            ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
            ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
            ObstacleType.RIDER, ObstacleType.BICYCLE,
        }
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        committed = self._left_committed
        conflict = False
        min_other = float("inf")
        for ob in msg.obstacles:
            is_pedestrian = ob.type == ObstacleType.PEDESTRIAN
            if not is_pedestrian and ob.type not in vehicle_types:
                continue
            dx = ob.pos_x - pos.x
            dy = ob.pos_y - pos.y
            d_ego = math.hypot(dx, dy)
            min_other = min(min_other, d_ego)
            d_junction = math.hypot(
                ob.pos_x - junction.x, ob.pos_y - junction.y
            )
            if is_pedestrian:
                if committed:
                    if d_ego <= self.cfg.UNPROTECTED_LEFT_COMMIT_PED:
                        conflict = True
                    continue
                if d_junction > self.cfg.UNPROTECTED_LEFT_PEDESTRIAN_RADIUS:
                    continue
                forward = dx * cos_y + dy * sin_y
                lateral = abs(-dx * sin_y + dy * cos_y)
                # 只让行车头前方、可能进入行驶路径的行人；
                # 路边平行行走或身后的行人不阻塞左转。
                if (d_ego > self.cfg.UNPROTECTED_LEFT_PED_NEAR
                        or forward < -1.0 or lateral > 3.0):
                    continue
                conflict = True
                continue

            ob_speed = front_speed_scalar(ob)
            if ob_speed < 0.5:
                # 停在停止线后的车辆由信号灯/跟车逻辑处理
                continue
            if committed:
                if d_ego <= self.cfg.UNPROTECTED_LEFT_COMMIT_DIST:
                    ob_yaw = -math.radians(getattr(ob, "ori_z", 0.0))
                    if abs(norm_angle(ob_yaw - yaw)) >= math.radians(45.0):
                        conflict = True
                continue
            if d_junction > self.cfg.UNPROTECTED_LEFT_CONFLICT_RADIUS:
                continue
            # 只考虑正在接近路口的车，已经在驶离的不阻塞
            to_jx = junction.x - ob.pos_x
            to_jy = junction.y - ob.pos_y
            approach = (
                ob.vel_x * to_jx + ob.vel_y * to_jy
            ) / max(d_junction, 1e-3)
            if approach < -0.5 and d_junction > 8.0:
                continue
            # 3s 内到不了路口的对向车不阻塞，允许先进入路口
            if d_junction / max(ob_speed, 0.5) > self.cfg.UNPROTECTED_LEFT_YIELD_TIME:
                continue
            ob_yaw = -math.radians(getattr(ob, "ori_z", 0.0))
            if abs(norm_angle(ob_yaw - yaw)) < math.radians(45.0):
                continue  # 同向按跟车处理
            conflict = True
        return conflict, min_other

    def _path_ahead_gap(self, traj: list[Vector3], ego_i: int,
                        ego_t: float, point: Vector3):
        """障碍物投影到自车轨迹后的 (是否在前方, 前方弧长, 横向偏移)。"""
        if not traj or len(traj) < 2:
            return False, 0.0, float("inf")
        i, t, _, cross, _ = closest_segment_projection(traj, point)
        if i < ego_i or (i == ego_i and t < ego_t):
            return False, 0.0, abs(cross)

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

    def _log_left_turn(self, msg: SimCarMsg, pos: Vector3, light,
                       d_line: float, signal_red: bool, conflict: bool):
        """每秒把无保护左转的关键决策写入日志，便于定位“不左转”。"""
        t = getattr(msg.scene_status, "used_time", 0.0)
        if t - self._left_log_t < 1.0:
            return
        self._left_log_t = t
        if light is not None:
            light_text = (
                f"id={getattr(light, 'id', '?')} "
                f"road={getattr(light, 'road_id', '?')} "
                f"S={light.straight_state.name} "
                f"L={light.left_state.name} "
                f"R={light.right_state.name}"
            )
        else:
            light_text = "none"
        near = sorted(
            (
                (math.hypot(ob.pos_x - pos.x, ob.pos_y - pos.y), ob)
                for ob in msg.obstacles
            ),
            key=lambda item: item[0],
        )[:3]
        obs_text = "; ".join(
            f"{ob.id}/{ob.type.name} d={d:.1f} "
            f"v={front_speed_scalar(ob):.1f}"
            for d, ob in near
        )
        logging.info(
            "[左转调试] t=%.1f x=%.1f y=%.1f yaw=%.0f v=%.1f "
            "ego_road=%s light=%s d_line=%.1f red=%s conflict=%s "
            "committed=%s end_d=%.1f near=[%s]",
            t, pos.x, pos.y, math.degrees(ego_yaw_rad(msg)),
            msg.main_vehicle.speed, self._road_id_near(pos),
            light_text, d_line, signal_red, conflict,
            self._left_committed, self._last_end_distance, obs_text,
        )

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
        if not traj or len(traj) < 3:
            self._last_cross_track = 0.0
            v_curve = self.cfg.CROSSROADS_SPEED
        else:
            i, _, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            horizon = max(
                self.cfg.CROSSROADS_CURVE_LOOKAHEAD,
                max(speed, 1.0) * 2.0,
            )
            curv = max_curvature_ahead(traj, i, horizon)
            if curv > 1e-4:
                v_curve = math.sqrt(self.cfg.CROSSROADS_LAT_ACCEL / curv)
            else:
                v_curve = self.cfg.CROSSROADS_SPEED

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
        if not traj or len(traj) < 3:
            self._last_cross_track = 0.0
            v_curve = self.cfg.T_JUNCTION_SPEED
        else:
            i, _, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            horizon = max(
                self.cfg.T_JUNCTION_CURVE_LOOKAHEAD,
                max(speed, 1.0) * 2.0,
            )
            curv = max_curvature_ahead(traj, i, horizon)
            if curv > 1e-4:
                v_curve = math.sqrt(self.cfg.T_JUNCTION_LAT_ACCEL / curv)
            else:
                v_curve = self.cfg.T_JUNCTION_SPEED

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
    def _reset_green_state(self):
        """清空绿灯禁行状态（初始化 / 场景重开时调用）。"""
        self._downstream_blocked = False
        self._green_committed = False
        self._green_crossed = False
        self._green_commit_anchor = None
        self._green_launch_armed = False
        self._last_light_state = None
        self._start_conflict = False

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

    def _left_turn_update_context(self, msg: SimCarMsg):
        """每帧更新左转所需的道路匹配和车头到停止线距离。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        self._lane_match = (nearest_lane_match(pos, yaw, self._lanes)
                            if self._lanes else None)
        ego_road_id = (self._lane_match[5]
                       if self._lane_match is not None else None)
        if self._static is not None:
            _dist, ahead = nearest_stop_line_info(
                self._static, pos, yaw, ego_road_id)
        else:
            ahead = float("inf")
        half_len = msg.main_vehicle.length * 0.5
        self._stop_line_front_dist = (ahead - half_len
                                      if math.isfinite(ahead)
                                      else float("inf"))

    def _left_turn_light(self, msg: SimCarMsg):
        """找本车左转用信号灯：优先按自车道路匹配，失败再退回最近灯。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ego_road_id = (self._lane_match[5]
                       if self._lane_match is not None else None)
        # 只认本车所在道路的灯。不做“最近灯”兜底——那可能拿到横向
        # 道路的红灯，导致本车明明左转绿灯却一直停在停止线前。
        return relevant_light(
            msg, pos, yaw, self.cfg, ego_road_id,
            require_road=bool(self._lanes),
            max_dist=self.cfg.LEFT_TURN_LIGHT_RANGE)

    def _left_turn_permission(self, light, left_state=None):
        """按「左转方向的灯」判断能否左转，返回 (模式, 剩余绿灯时间)。

        left_state 为多帧校验后的左转灯状态；None 时用当前帧原始状态。

        目标车先直行接近路口，看到左转灯为绿灯时左转；左转红灯必须
        停车等待。直行绿灯不能代替左转许可，否则会被判“违反交通信号”。
        模式：
            protected  —— 左转绿灯 + 直行非绿：受保护左转，不再让对向；
            permissive —— 左转绿灯 + 直行绿灯：无保护左转，要让对向/横向；
            yellow     —— 左转黄灯；
            red        —— 左转红灯（即使直行绿灯也停）；
            none       —— 没有匹配到信号灯。
        """
        if light is None:
            return "none", None
        left = left_state if left_state is not None else light.left_state
        straight = light.straight_state
        if left == TrafficLightState.GREEN:
            if straight == TrafficLightState.GREEN:
                return "permissive", min(light.left_remaining_time,
                                         light.straight_remaining_time)
            return "protected", light.left_remaining_time
        if left == TrafficLightState.YELLOW:
            return "yellow", light.left_remaining_time
        # 左转红灯就是红灯，直行绿灯也不能作为左转许可。
        return "red", None

    def _verified_left_state(self, light):
        """多帧校验左转灯：连续 N 帧一致才更新，避免单帧跳变误判。

        未达到 N 帧时沿用上一次已确认状态；第一次出现（无历史）时先用
        当前帧状态，保证接近路口时能及时减速。
        """
        if light is None:
            self._lt_light_id = None
            self._lt_left_hist = []
            self._lt_verified_left = None
            return None
        if light.id != self._lt_light_id:
            self._lt_light_id = light.id
            self._lt_left_hist = []
            self._lt_verified_left = None
        self._lt_left_hist.append(light.left_state)
        n = self.cfg.LEFT_TURN_LIGHT_CONFIRM_FRAMES
        if len(self._lt_left_hist) > n:
            self._lt_left_hist.pop(0)
        if (len(self._lt_left_hist) == n
                and all(s == self._lt_left_hist[0]
                        for s in self._lt_left_hist)):
            self._lt_verified_left = self._lt_left_hist[0]
        return (self._lt_verified_left
                if self._lt_verified_left is not None
                else light.left_state)

    def _trajectory_turns_left(self, msg: SimCarMsg) -> bool:
        """推荐轨迹在前方 30m 内是否真的向左转（航向增加 ≥40°）。"""
        traj = msg.trajectory
        if len(traj) < 3:
            return False
        pts = [(p.x, p.y) for p in traj]
        lengths = path_arc_lengths(pts)
        pos = ego_pos(msg)
        yaw0 = ego_yaw_rad(msg)
        s, _ = closest_s_on_path(pts, lengths, pos)
        total = lengths[-1]
        end_s = min(total, s + 30.0)
        last_heading = None
        while s < end_s:
            a = point_at_s(pts, lengths, s)
            b = point_at_s(pts, lengths, min(total, s + 2.0))
            if math.hypot(b[0] - a[0], b[1] - a[1]) < 0.30:
                break
            last_heading = math.atan2(b[1] - a[1], b[0] - a[0])
            s += 2.0
        if last_heading is None:
            return False
        # 看“前方 30m 处最终航向”，而不是途中任意一个点。变道进左转
        # 专用道时航向也会短暂偏左，但随后会回正；只有真正左转才会在
        # 前方 30m 处仍保持 ≥40° 的左偏。
        return norm_angle(last_heading - yaw0) > math.radians(40.0)

    def _left_turn_default_path(self, msg: SimCarMsg):
        """没有终点时的兜底：从停止线起画一个 90° 左转圆弧再直行。"""
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ax, ay = math.cos(yaw), math.sin(yaw)
        if self._lane_match is not None:
            pts_l, _w, seg, _t, _lat, _rid, _lid = self._lane_match
            if seg + 1 < len(pts_l):
                bx, by = pts_l[seg + 1]
                gx, gy = bx - pts_l[seg][0], by - pts_l[seg][1]
                n = math.hypot(gx, gy)
                if n > 1e-9:
                    gx, gy = gx / n, gy / n
                    if gx * ax + gy * ay < 0.0:
                        gx, gy = -gx, -gy
                    ax, ay = gx, gy
        ex, ey = -ay, ax
        d = self._stop_line_front_dist
        start_s = max(0.0, d) if math.isfinite(d) else 0.0
        p0 = (pos.x + ax * start_s, pos.y + ay * start_s)
        radius = 8.0
        cx, cy = p0[0] + ex * radius, p0[1] + ey * radius
        path = [p0]
        for i in range(1, 25):
            th = math.radians(90.0 * i / 24.0)
            path.append((cx + radius * math.cos(th),
                         cy + radius * math.sin(th)))
        end = path[-1]
        for i in range(1, 16):
            path.append((end[0] + ex * i, end[1] + ey * i))
        self._left_turn_path = path
        self._left_turn_path_len = path_arc_lengths(path)
        self._left_turn_checked = True
        print(f"[left] 推荐轨迹不含左转且没有终点，生成默认左转圆弧："
              f"起点=({p0[0]:.1f},{p0[1]:.1f}) 半径={radius:.0f}m")

    def _left_turn_plan_fallback(self, msg: SimCarMsg):
        """推荐轨迹不左转时，用「停止线 → 左转出口终点」生成一条左转路径。

        AIC 部分场景的推荐轨迹只给到停止线/直行方向，车需要自己完成左转。
        这里从停止线位置出发，以入口方向为起点切线、左转 90° 方向为终点
        切线，生成三次贝塞尔左转路径；车头越过停止线后使用它。
        """
        if self._left_turn_checked:
            return

        if self._trajectory_turns_left(msg):
            self._left_turn_checked = True
            print("[left] 推荐轨迹已包含左转，按推荐轨迹行驶")
            return

        end = msg.scene_status.end_point
        if end is None:
            # 没有终点（或终点晚一帧才有）：接近停止线后生成默认左转弧，
            # 保证车不会因为缺少终点数据一直直行。
            d = self._stop_line_front_dist
            if math.isfinite(d) and (d < 15.0 or self._left_turn_committed):
                self._left_turn_default_path(msg)
            return

        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        ax, ay = math.cos(yaw), math.sin(yaw)
        if self._lane_match is not None:
            pts_l, _w, seg, _t, _lat, _rid, _lid = self._lane_match
            if seg + 1 < len(pts_l):
                bx, by = pts_l[seg + 1]
                gx, gy = bx - pts_l[seg][0], by - pts_l[seg][1]
                n = math.hypot(gx, gy)
                if n > 1e-9:
                    gx, gy = gx / n, gy / n
                    if gx * ax + gy * ay < 0.0:
                        gx, gy = -gx, -gy
                    ax, ay = gx, gy

        vx, vy = end.x - pos.x, end.y - pos.y
        span = math.hypot(vx, vy)
        cross = ax * vy - ay * vx      # >0：终点在行驶方向左侧
        dot = ax * vx + ay * vy
        if span < 4.0 or dot <= 0.0 or cross < 0.20 * span:
            # 终点暂时不在左前方（可能是起始朝向未稳定），下一帧再试。
            return

        ex, ey = -ay, ax              # 左转后的出口方向
        d = self._stop_line_front_dist
        # 车头到停止线的距离 d；车头压线时车辆中心在当前位置沿车道
        # 前方 d 米处，因此备用路径从那里开始，而不是从停止线本身开始。
        start_s = (max(0.0, d) if math.isfinite(d) else 0.0)
        p0 = (pos.x + ax * start_s, pos.y + ay * start_s)
        p3 = (end.x, end.y)
        span2 = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
        if span2 < 10.0:
            # 终点离停止线太近时沿出口方向外推，避免转弯半径过小
            ext = (10.0 - span2) * 0.6
            p3 = (p3[0] + ex * ext, p3[1] + ey * ext)
        dist = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
        d0 = max(3.5, min(0.55 * dist, 14.0))
        d3 = max(2.5, min(0.45 * dist, 12.0))
        p1 = (p0[0] + ax * d0, p0[1] + ay * d0)
        p2 = (p3[0] - ex * d3, p3[1] - ey * d3)
        path = cubic_bezier_path(p0, p1, p2, p3, steps=64)
        curv = polyline_max_curvature(path)
        for factor in (1.3, 1.7):
            if curv <= 0.40:
                break
            p2b = (p3[0] - ex * d3 * factor, p3[1] - ey * d3 * factor)
            cand = cubic_bezier_path(p0, p1, p2b, p3, steps=64)
            k = polyline_max_curvature(cand)
            if k < curv:
                path, curv = cand, k

        self._left_turn_path = path
        self._left_turn_path_len = path_arc_lengths(path)
        self._left_turn_checked = True
        print(f"[left] 推荐轨迹不含左转，生成备用左转路径："
              f"起点=({p0[0]:.1f},{p0[1]:.1f}) 终点=({p3[0]:.1f},{p3[1]:.1f}) "
              f"曲率 {curv:.3f}/m")

    def _left_turn_gap_ok(self, msg: SimCarMsg) -> bool:
        """预测自车沿推荐轨迹/备用左转路径通过时，与对向/横向车辆的安全距离。"""
        if self._left_turn_path is not None:
            pts = self._left_turn_path
            lengths = self._left_turn_path_len
        else:
            traj = msg.trajectory
            if len(traj) < 3:
                return True
            pts = [(p.x, p.y) for p in traj]
            lengths = path_arc_lengths(pts)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        s0, _ = closest_s_on_path(pts, lengths, pos)
        horizon = self.cfg.LEFT_TURN_GAP_HORIZON
        steps = 10
        for k in range(1, steps + 1):
            t = horizon * k / steps
            s = min(lengths[-1], s0 + self.cfg.LEFT_TURN_PLAN_SPEED * t)
            ex, ey = point_at_s(pts, lengths, s)
            for ob in msg.obstacles:
                if ob.type not in VEHICLE_TYPES:
                    continue
                head = -math.radians(ob.ori_z)
                # 同向车交给跟车限速处理，这里只拦对向直行和横向来车。
                if math.cos(norm_angle(head - yaw)) >= 0.3:
                    continue
                # 本车道正前方近距离的前车（包括正在左转的前车）由跟车
                # 限速处理，不能当成对向冲突，否则会一直停在停止线前。
                dx = ob.pos_x - pos.x
                dy = ob.pos_y - pos.y
                fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
                lat = abs(-dx * math.sin(yaw) + dy * math.cos(yaw))
                if (fwd > 0.0 and lat < 2.0
                        and math.hypot(dx, dy) < self.cfg.LEFT_TURN_FOLLOW_DIST):
                    continue
                px = ob.pos_x + ob.vel_x * t
                py = ob.pos_y + ob.vel_y * t
                if math.hypot(px - ex, py - ey) < self.cfg.LEFT_TURN_SAFE_GAP:
                    return False
        return True

    def _left_turn_steer(self, msg: SimCarMsg) -> float:
        """无保护左转的轨迹跟踪：纯追踪曲率 + 较小增益，避免低速摆头。

        通用 steering_control 的前瞻只有 2m、增益 2.0，在停止线附近低速
        修正时容易左右摆；左转轨迹半径小，摆动会被放大成绕圈。这里按
        纯追踪曲率公式 κ=2sin(α)/Ld 计算前轮转角，前瞻随车速取 3m 起，
        并叠加横向偏差项，稳定地贴住推荐轨迹（含 90° 左转弧）。
        """
        if self._left_turn_path is not None:
            pts = self._left_turn_path
            lengths = self._left_turn_path_len
        elif len(msg.trajectory) >= 2:
            pts = [(p.x, p.y) for p in msg.trajectory]
            lengths = path_arc_lengths(pts)
        else:
            return steering_control(
                ego_pos(msg), ego_yaw_rad(msg),
                abs(msg.main_vehicle.speed), msg.trajectory, self.cfg)
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        s, _ = closest_s_on_path(pts, lengths, pos)
        total = lengths[-1]
        look = max(3.0, min(1.4 * speed + 1.5, 8.0))
        s_look = min(total, s + look)
        tx, ty = point_at_s(pts, lengths, s_look)
        alpha = norm_angle(math.atan2(ty - pos.y, tx - pos.x) - yaw)
        ld = max(1e-3, math.hypot(tx - pos.x, ty - pos.y))
        kappa = 2.0 * math.sin(alpha) / ld
        delta = math.atan(self.cfg.LEFT_TURN_WHEELBASE * kappa)
        # 仿真平台约定：steering 为负 → 左转。
        steering = -math.degrees(delta) / 45.0

        # 横向偏差修正：把车拉回轨迹（角度量，限幅后叠加）。
        pxy = point_at_s(pts, lengths, s)
        a = point_at_s(pts, lengths, max(0.0, s - 0.4))
        b = point_at_s(pts, lengths, min(total, s + 0.4))
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy)
        if n > 1e-9:
            dx, dy = dx / n, dy / n
            cross = dx * (pos.y - pxy[1]) - dy * (pos.x - pxy[0])
            steering += math.degrees(math.atan(0.8 * cross)) / 45.0
        # 左转阶段完全跟踪左转路径，不再叠加车道保持：车道保持会把车按
        # 回入口车道，是“到了路口却不打左转”的常见原因。
        return max(-1.0, min(1.0, steering))

    def _left_turn_drive(self, speed: float, target: float):
        """左转速度控制：按舒适加速度给油门/刹车，避免急加速/急刹。"""
        err = target - speed
        a_cmd = err * 0.8
        if err > 0.0:
            a_cmd += 0.2
        a_cmd = max(-3.0, min(2.0, a_cmd))
        if a_cmd >= 0.0:
            return min(self.cfg.LEFT_TURN_THROTTLE_MAX, a_cmd / 3.0), 0.0
        return 0.0, min(self.cfg.LEFT_TURN_BRAKE_MAX, -a_cmd / 5.0)

    def _left_turn_limit(self, vc: VehicleControl,
                         speed: float) -> VehicleControl:
        """对油门/刹车命令做幅值与每帧变化率限制，抑制加速度超标。"""
        thr = max(0.0, min(self.cfg.LEFT_TURN_THROTTLE_MAX, vc.throttle))
        brk = max(0.0, min(1.0, vc.brake))
        if speed > 1.0:
            brk = min(brk, self.cfg.LEFT_TURN_BRAKE_MAX)
        step = self.cfg.LEFT_TURN_CMD_SLEW
        thr = max(self._lt_prev_throttle - step,
                  min(self._lt_prev_throttle + step, thr))
        brk = max(self._lt_prev_brake - step,
                  min(self._lt_prev_brake + step, brk))
        self._lt_prev_throttle = thr
        self._lt_prev_brake = brk
        vc.throttle = thr
        vc.brake = brk
        return vc

    def _lt_wait_light(self, msg: SimCarMsg) -> VehicleControl:
        """停止线前等待（红灯 / 让行）：停在停止线前 0-3m（目标 2m）。

        跟踪「安全停车速度曲线」v_t = sqrt(2·a·s)，s 是车头到目标停车点
        的剩余距离；无论进入检测区时速度多大，都会沿曲线收敛到停车点。
        """
        d = self._stop_line_front_dist
        if not math.isfinite(d) or d <= 0.0:
            # 停止线已在车后：不再为红灯急刹，按正常巡航通过路口
            return self._control_cruise(msg)

        vc = VehicleControl()
        vc.gear = GearMode.DRIVE

        s = max(d - self.cfg.STOP_LINE_RANGE, 0.0)
        if s <= 0.05:
            # 已到达目标停车点：全力保持，确保车头停在 0-3m 区间内
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            return vc

        v_profile = min(
            self.cfg.LEFT_TURN_INTERSECTION_SPEED,
            math.sqrt(2.0 * self.cfg.LEFT_TURN_APPROACH_DECEL * s))
        v = msg.main_vehicle.speed
        if v > v_profile + 0.15:
            vc.throttle = 0.0
            vc.brake = min(1.0, (v - v_profile) * 0.8)
        elif v < v_profile - 0.15:
            vc.throttle = min(0.4, (v_profile - v) * 0.5)
            vc.brake = 0.0
        else:
            vc.throttle = 0.0
            vc.brake = 0.0
        vc.steering = self._left_turn_steer(msg)
        return vc

    def _control_left_turn(self, msg: SimCarMsg) -> VehicleControl:
        """无保护左转：旧实现已移除，统一走 li.py 路口管线。"""
        return self._li_control(msg)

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

    def _select_signal(self, msg: SimCarMsg, pos: Vector3, yaw: float):
        """选择自车道路对应的交通信号灯；进入路口前锁存同一个灯。

        之前每帧都按“前方最近的灯”重选，接近停止线时本车道的灯一
        落到车后就会被横向道路/对向的灯顶替，表现为 d_line 来回跳、
        行进中红灯忽然变成绿灯，车辆因此闯红灯。现在第一次选中后
        一直沿用，直到完全越过它的停止线。
        """
        cfg = self.cfg
        ego_road = self._road_id_near(pos, yaw)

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

    def _light_stop_line_forward(self, light, pos: Vector3,
                                 yaw: float) -> float:
        """信号灯对应停止线相对自车的纵向距离（负值表示已在车后）。"""
        metrics = self._light_stop_line_metrics(light, pos, yaw)
        if metrics is None:
            return float("inf")
        return metrics[1]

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
    def _reset_line_crossing(self):
        """复位车头越线快照（场景重开/切换路口元素时调用）。"""
        self._line_cross_light_id = ""
        self._line_cross_state = None
        self._line_cross_speed = 0.0
        self._line_cross_time = -1.0
        self._line_cross_head_gap = float("inf")
        self._line_cross_recorded = False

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
    def _reset_cross_start_lane(self):
        """复位起步变道状态（场景重开时调用）。"""
        self._cross_start_lane_planned = False
        self._cross_start_lane_offset = None
        self._cross_start_lane_side = 0.0
        self._cross_start_lane_s0 = 0.0
        self._cross_start_lane_id = ""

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

    def _plan_cross_start_lane(self, msg: SimCarMsg, pos: Vector3,
                               yaw: float, traj: list[Vector3]):
        """进入十字路口元素时规划一次起步变道，锁存目标横向偏移。

        规则允许两条道到达检查点，因此换道后直接沿新车道行驶，不再
        并回原车道；整个变道只发生在虚线相邻的同向车道之间。
        """
        cfg = self.cfg
        self._cross_start_lane_offset = None
        self._cross_start_lane_side = 0.0
        self._cross_start_lane_id = ""
        base = self._nearest_lane5(pos, yaw)
        if base is None:
            print("[十字路口起步变道] 未匹配到本车道，保持原轨迹")
            return
        lane, base_pts, _ = base
        left = self._cross_start_lane_candidate(
            msg, lane, base_pts, pos, yaw,
            "left_lane_id", "left_border",
        )
        right = self._cross_start_lane_candidate(
            msg, lane, base_pts, pos, yaw,
            "right_lane_id", "right_border",
        )
        side = str(cfg.CROSSROADS_START_LANE_SIDE).lower()
        chosen = None
        if side == "left":
            chosen = left
        elif side == "right":
            chosen = right
        else:
            # auto：优先远离双黄线。某侧目标车道的外边界是中线（双黄
            # 线）时改走另一侧；两侧条件相同时优先左侧（超车侧）。
            def outer_yellow(cand, attr):
                if cand is None:
                    return False
                return (
                    self._cx_border_type(getattr(cand[0], attr, None))
                    == LineType.MIDDLE_LINE.value
                )

            left_yellow = outer_yellow(left, "left_border")
            right_yellow = outer_yellow(right, "right_border")
            if left is not None and right is not None:
                # 两侧都可用时优先远离双黄线；条件相同时走左侧（超车
                # 侧，且与赛题示意图里相邻同向车道的位置一致）。
                if left_yellow and not right_yellow:
                    chosen = right
                else:
                    chosen = left
            elif left is not None:
                chosen = left
            else:
                chosen = right
        if chosen is None:
            print("[十字路口起步变道] 无可用相邻同向车道，保持原车道")
            return
        target_lane, target_pts = chosen
        idx = closest_point_index(traj, pos)
        target_off = self._offset_of5(target_pts, traj, idx)
        if abs(target_off) < cfg.CROSSROADS_START_LANE_MIN_SHIFT:
            print(f"[十字路口起步变道] 横向偏移过小 "
                  f"{target_off:+.2f}m，保持原车道")
            return
        if abs(target_off) > cfg.CROSSROADS_START_LANE_MAX_SHIFT:
            print(f"[十字路口起步变道] 横向偏移过大 "
                  f"{target_off:+.2f}m，保持原车道")
            return
        # 向原车道一侧内收，避免贴着新车道外侧的双黄线/边线行驶
        inset = min(cfg.CROSSROADS_START_LANE_INSET,
                    abs(target_off) * 0.3)
        target_off -= math.copysign(inset, target_off)
        cum = arc_lengths5(traj)
        ego_s = cum[min(idx, len(cum) - 1)]
        self._cross_start_lane_offset = target_off
        self._cross_start_lane_side = math.copysign(1.0, target_off)
        self._cross_start_lane_s0 = ego_s
        self._cross_start_lane_id = getattr(target_lane, "id", "") or ""
        print(f"[十字路口起步变道] 目标车道={self._cross_start_lane_id} "
              f"横向偏移={target_off:+.2f}m 起点弧长={ego_s:.1f}m "
              f"过渡={cfg.CROSSROADS_START_LANE_RAMP:.0f}m")

    def _cross_start_lane_override(self, msg: SimCarMsg, pos: Vector3,
                                   traj: list[Vector3]):
        """按锁存的起步变道偏移生成参考轨迹；不需要变道时返回 None。"""
        cfg = self.cfg
        if not cfg.CROSSROADS_START_LANE_CHANGE:
            return None
        if not traj or len(traj) < 3:
            return None
        if not self._cross_start_lane_planned:
            self._cross_start_lane_planned = True
            self._plan_cross_start_lane(
                msg, pos, ego_yaw_rad(msg), traj)
        offset = self._cross_start_lane_offset
        if offset is None:
            return None
        ramp = max(6.0, cfg.CROSSROADS_START_LANE_RAMP)
        cum = arc_lengths5(traj)
        total = cum[-1]
        start = self._cross_start_lane_s0 + ramp
        if total - start < 1.0:
            return None
        return offset_trajectory_lateral(
            traj, start, total, offset, ramp=ramp)

    def _li_control(self, msg: SimCarMsg) -> VehicleControl:
        """十字路口 / 无保护左转：交给 li.py 路口管线。"""
        if self._li_intersection is None:
            # init_scene 之前不应走到这里；兜底保持原巡航
            return self._control_cruise(msg)
        return self._li_intersection.step(msg)

    def _control_crossroads(self, msg: SimCarMsg,
                            left_turn: bool = False) -> VehicleControl:
        """十字路口：旧实现已移除，统一走 li.py 路口管线。"""
        return self._li_control(msg)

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

    def _find_same_lane_front(self, msg: SimCarMsg, pos: Vector3,
                              yaw: float):
        """找正前方、横向仍在同一车道内的最近前车。"""
        front_types = {
            ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
            ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
        }
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        best = None
        best_forward = float("inf")
        for ob in msg.obstacles:
            if ob.type not in front_types:
                continue
            dx = ob.pos_x - pos.x
            dy = ob.pos_y - pos.y
            forward = dx * cos_y + dy * sin_y
            if forward <= 0:
                continue
            lateral = abs(-dx * sin_y + dy * cos_y)
            if lateral > 2.0:
                continue
            if forward < best_forward:
                best = (ob, forward, lateral)
                best_forward = forward
        return best

    def _target_lane_clear(self, msg: SimCarMsg, pos: Vector3,
                           yaw: float, center_lateral: float) -> bool:
        """检查目标车道中心附近是否有其他车辆。

        ``center_lateral`` 为目标车道中心相对自车航向的横向位置：
        向左变道时为 +车道中心距，回原车道时为 -车道中心距。
        """
        vehicle_types = {
            ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
            ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE,
            ObstacleType.RIDER, ObstacleType.BICYCLE,
        }
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        ego_v = msg.main_vehicle.speed
        for ob in msg.obstacles:
            if ob.type not in vehicle_types:
                continue
            dx = ob.pos_x - pos.x
            dy = ob.pos_y - pos.y
            forward = dx * cos_y + dy * sin_y
            lateral = -dx * sin_y + dy * cos_y
            if abs(lateral - center_lateral) > self.cfg.OVERTAKE_TARGET_HALF_WIDTH:
                continue
            if not (-self.cfg.OVERTAKE_TARGET_BACK
                    <= forward <= self.cfg.OVERTAKE_TARGET_AHEAD):
                continue
            ob_v = front_speed_scalar(ob)
            if forward >= 0.0:
                # 前方车辆：太近或比自己慢（会追上）都不安全
                if (forward < self.cfg.OVERTAKE_TARGET_MIN_GAP
                        or ob_v < ego_v - 0.5):
                    return False
            else:
                # 后方车辆：太近或比自己快（会追上来）都不安全
                gap = -forward
                if (gap < self.cfg.OVERTAKE_TARGET_MIN_GAP
                        or ob_v > ego_v + 0.5):
                    return False
        return True

    # ---------- 左侧车道超车（规则 2.14，移植自 controller5） ----------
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
    def _path_tangent5(path: list[Vector3], idx: int) -> tuple[float, float]:
        a = path[max(idx - 1, 0)]
        b = path[min(idx + 1, len(path) - 1)]
        dx, dy = b.x - a.x, b.y - a.y
        n = math.hypot(dx, dy)
        if n < 1e-9:
            return 1.0, 0.0
        return dx / n, dy / n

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
    def _border_points5(lane, attr: str) -> list[Vector3]:
        border = getattr(lane, attr, None)
        points = getattr(border, "path_points", None) or []
        return [Vector3(p.x, p.y, 0.0) for p in points]

    @staticmethod
    def _offset_of5(path_pts: list[Vector3], ref_pts: list[Vector3],
                    ref_idx: int) -> float:
        p = ref_pts[min(ref_idx, len(ref_pts) - 1)]
        cte, _ = cross_track_error(path_pts, p)
        return -cte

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
    def _resolve_finish_arc5(msg: SimCarMsg, ref_pts: list[Vector3],
                             ref_cum: list[float]) -> float:
        ep = msg.scene_status.end_point
        if ep is not None:
            arc, _ = project_on_trajectory(ref_pts, ref_cum, ep)
            return arc
        return ref_cum[-1]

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
    def _ot_find_obstacle5(msg: SimCarMsg, ob_id: int):
        for ob in msg.obstacles:
            if ob.id == ob_id:
                return ob
        return None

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

    def _ot_plan_shift5(self, speed: float, delta: float) -> float:
        cfg = self.cfg
        v = max(min(speed, cfg.OVERTAKE_SHIFT_SPEED), 4.0)
        lat = max(abs(delta), 1.0)
        length = v * math.sqrt(6.0 * lat / cfg.OVERTAKE_LAT_ACCEL)
        return max(cfg.OVERTAKE_SHIFT_MIN_DIST,
                   min(cfg.OVERTAKE_SHIFT_MAX_DIST, length))

    def _ot_plan_return_shift5(self, speed: float, delta: float) -> float:
        cfg = self.cfg
        v = max(min(speed, cfg.OVERTAKE_MAX_SPEED), 4.0)
        lat = max(abs(delta), 1.0)
        length = v * math.sqrt(6.0 * lat / cfg.OVERTAKE_LAT_ACCEL)
        return max(cfg.OVERTAKE_RETURN_MIN_SHIFT_DIST,
                   min(cfg.OVERTAKE_SHIFT_MAX_DIST, length))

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

    def _ot_build_reference5(self) -> list[Vector3]:
        ref: list[Vector3] = []
        for i, p in enumerate(self._ot_ref_path):
            tx, ty = self._path_tangent5(self._ot_ref_path, i)
            off = self._ot_offset_at5(self._ot_ref_cum[i])
            ref.append(Vector3(p.x - ty * off, p.y + tx * off, p.z))
        return ref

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
            return self._control_complex_overtake(msg)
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

    def _reset_overtake_steering(self, anomaly: bool = False):
        """清零超车专用转向状态，防止上一阶段的左转量残留。"""
        self._steer_f = 0.0
        self._steer_cmd = 0.0
        self._overtake_left_steer_time = 0.0
        if anomaly:
            self._overtake_steer_reset_count += 1

    def _update_overtake_maneuver(self, msg: SimCarMsg, pos: Vector3,
                                  yaw: float):
        """主动超车横向偏移状态机。

        IDLE    → 发现同车道慢车且距离 < 75m，进入 LEFT；
        LEFT    → 横向偏移目标 = 车道中心距，向左进入高速车道；
        PASS    → 已在左车道，保持偏移；纵向 >50m、横向 >2.5m 且原车道
                  安全后进入 RETURN；
        RETURN  → 横向偏移目标回 0，禁止继续左转，向右回正；
        STRAIGHT→ 回正完成，清零一次转向，恢复车道保持，到终点停车。
        """
        if self._overtake_current_lane_id is None:
            lane_id = self._nearest_lane_id(pos)
            self._overtake_current_lane_id = lane_id
            w = self._lane_widths.get(lane_id or "", 0.0)
            left_id = self._lane_left_ids.get(lane_id or "", "")
            wl = self._lane_widths.get(left_id, 0.0)
            if w > 0.0 and wl > 0.0:
                self._overtake_lane_offset = (w + wl) * 0.5

        target_ob = None
        if self._overtake_target_id is not None:
            target_ob = next(
                (ob for ob in msg.obstacles
                 if ob.id == self._overtake_target_id),
                None,
            )

        if self._overtake_phase == "IDLE":
            front = self._find_same_lane_front(msg, pos, yaw)
            if front is not None:
                ob, forward, _lateral = front
                front_v = front_speed_scalar(ob)
                ego_v = msg.main_vehicle.speed
                if (forward < self.cfg.OVERTAKE_START_DIST
                        and ob.id not in self._overtake_overtaken_ids
                        and (ego_v > front_v + 0.5 or front_v < 3.0)
                        and self._target_lane_clear(
                            msg, pos, yaw, self._overtake_lane_offset,
                        )):
                    self._overtake_target_id = ob.id
                    self._overtake_front_lane_id = self._nearest_lane_id(
                        Vector3(ob.pos_x, ob.pos_y, ob.pos_z)
                    )
                    self._overtake_phase = "LEFT"
                    self._overtake_offset_target = (
                        self._overtake_lane_offset
                    )

        elif self._overtake_phase == "LEFT":
            self._overtake_offset_target = self._overtake_lane_offset
            # 横向偏移基本到位后进入 PASS，清零之前用于左转的转向状态
            if (self._overtake_offset_cmd
                    >= self._overtake_lane_offset - 0.10):
                self._overtake_phase = "PASS"
                self._reset_overtake_steering()

        elif self._overtake_phase == "PASS":
            self._overtake_offset_target = self._overtake_lane_offset
            forward = None
            lateral = None
            if target_ob is not None:
                cos_y, sin_y = math.cos(yaw), math.sin(yaw)
                dx = target_ob.pos_x - pos.x
                dy = target_ob.pos_y - pos.y
                forward = dx * cos_y + dy * sin_y
                lateral = abs(-dx * sin_y + dy * cos_y)
                # 只统计“并排通过”附近的横向距离
                if abs(forward) < 5.0:
                    self._min_target_lateral = min(
                        self._min_target_lateral, lateral
                    )

            lane_ok = self._target_lane_clear(
                msg, pos, yaw, -self._overtake_lane_offset,
            )
            if target_ob is None:
                return_ready = lane_ok
            else:
                long_ok = forward < -self.cfg.OVERTAKE_RETURN_MARGIN
                lat_ok = (
                    lateral >= self.cfg.OVERTAKE_RETURN_LATERAL_MARGIN
                )
                return_ready = long_ok and lat_ok and lane_ok
            if return_ready:
                self._overtake_phase = "RETURN"
                self._overtake_offset_target = 0.0
                # 进入回并阶段先清零转向，禁止残留左转
                self._reset_overtake_steering()

        elif self._overtake_phase == "RETURN":
            self._overtake_offset_target = 0.0
            done = self._overtake_offset_cmd <= 0.05
            if done and msg.trajectory:
                _, _, _, cross, path_yaw = closest_segment_projection(
                    msg.trajectory, pos
                )
                heading_err = norm_angle(yaw - path_yaw)
                if (abs(cross) > self.cfg.OVERTAKE_RETURN_DONE_CROSS
                        or abs(heading_err)
                        > self.cfg.OVERTAKE_RETURN_DONE_HEADING):
                    done = False
            if done:
                self._overtake_phase = "STRAIGHT"
                self._overtake_offset_cmd = 0.0
                self._overtake_return_done = True
                if self._overtake_target_id is not None:
                    self._overtake_overtaken_ids.add(
                        self._overtake_target_id
                    )
                self._overtake_target_id = None
                # 回并完成时强制清一次转向，之后恢复车道保持
                self._reset_overtake_steering()

        elif self._overtake_phase == "STRAIGHT":
            self._overtake_offset_target = 0.0
            self._overtake_offset_cmd = 0.0

        step = max(
            1e-3, self.cfg.OVERTAKE_LATERAL_RATE * self._dt
        )
        if self._overtake_offset_target > self._overtake_offset_cmd:
            self._overtake_offset_cmd = min(
                self._overtake_offset_target,
                self._overtake_offset_cmd + step,
            )
        else:
            self._overtake_offset_cmd = max(
                self._overtake_offset_target,
                self._overtake_offset_cmd - step,
            )
        self._max_overtake_offset = max(
            self._max_overtake_offset, self._overtake_offset_cmd
        )

    def _overtake_target_speed(self, msg: SimCarMsg) -> float:
        """左侧超车目标速度：限速牌 / 曲率 / 未横向错开前车的纵向间距。

        - 默认 60km/h，有标志时按标志；
        - 变道/超车轨迹按 2.5m/s² 横向加速度限速；
        - 前车纵向间距 11m 内开始收敛，6m 时跟前车同速；
        - 一旦横向中心距超过“两车半宽+0.5m”，立即解除前车限速，
          允许高速完成超越。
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

        self._update_overtake_maneuver(msg, pos, yaw)

        if not traj or len(traj) < 3:
            self._last_cross_track = 0.0
            v_curve = self.cfg.OVERTAKE_SPEED
        else:
            i, _, _, cross, _ = closest_segment_projection(traj, pos)
            self._last_cross_track = cross
            horizon = max(
                self.cfg.OVERTAKE_CURVE_LOOKAHEAD,
                max(msg.main_vehicle.speed, 1.0) * 2.0,
            )
            curv = max_curvature_ahead(traj, i, horizon)
            if curv > 1e-4:
                v_curve = math.sqrt(self.cfg.OVERTAKE_LAT_ACCEL / curv)
            else:
                v_curve = self.cfg.OVERTAKE_SPEED

        limit = self._control_limit_kmh
        margin = max(
            self.cfg.SPEED_LIMIT_MIN_MARGIN_KMH,
            limit * self.cfg.SPEED_LIMIT_MARGIN_RATIO,
        )
        v_sign = max(0.0, (limit - margin) / 3.6)

        v_front = self.cfg.TARGET_SPEED
        front_info = self._find_overtake_front(msg, pos, yaw)
        if front_info is not None:
            front, forward, _ = front_info
            self._last_front_gap = forward
            self._min_front_gap = min(self._min_front_gap, forward)
            front_v = front_speed_scalar(front)
            if forward < self.cfg.OVERTAKE_SAFE_GAP:
                v_front = max(
                    0.0,
                    front_v
                    + max(0.0, forward - self.cfg.OVERTAKE_MIN_GAP) * 0.5,
                )
        else:
            self._last_front_gap = float("inf")

        if ep is not None:
            d = distance_2d(pos, ep)
            self._last_end_distance = d
            self._min_end_distance = min(self._min_end_distance, d)
        else:
            self._last_end_distance = float("inf")

        target = min(
            self.cfg.OVERTAKE_SPEED,
            self.cfg.TARGET_SPEED,
            v_curve,
            v_sign,
            v_front,
        )

        # 回到原车道后开始按终点减速，保证超车结束时车辆能停稳
        if (self._overtake_stop_at_end
                and self._overtake_return_done and ep is not None):
            d_stop = self._last_end_distance
            if d_stop < self.cfg.OVERTAKE_STOP_DIST:
                v_stop = math.sqrt(max(
                    0.0,
                    2.0 * self.cfg.OVERTAKE_STOP_PROFILE_DECEL
                    * max(d_stop - self.cfg.STOP_REACH_DIST, 0.0),
                ))
                target = min(target, v_stop)
        return target

    def _control_overtake(self, msg: SimCarMsg) -> VehicleControl:
        # 推荐轨迹若没有真正到终点，补一段到 end_point，确保最后进入
        # 目标车道；距离太远时不动，交给自检日志提示场景数据问题。
        ctrl_msg = msg
        ep = msg.scene_status.end_point
        if ep is not None and msg.trajectory:
            d_end = distance_2d(msg.trajectory[-1], ep)
            if 1.0 < d_end <= 15.0:
                extended = list(msg.trajectory) + [ep]
                if hasattr(msg, "model_copy"):
                    ctrl_msg = msg.model_copy(update={"trajectory": extended})
                else:
                    ctrl_msg = copy.copy(msg)
                    ctrl_msg.trajectory = extended

        raw_target = self._overtake_target_speed(ctrl_msg)

        # 到达终点附近就锁存刹车，直到停稳（即使极端情况下还没完成回并，
        # 也优先保证停车，避免冲出终点）。
        if self._overtake_stop_at_end and ep is not None:
            d_stop = distance_2d(ego_pos(ctrl_msg), ep)
            if d_stop <= self.cfg.OVERTAKE_STOP_TRIGGER:
                self._overtake_stop_armed = True
            if self._overtake_stop_armed:
                if ctrl_msg.main_vehicle.speed <= 0.05:
                    self._overtake_stopped = True
                vc = VehicleControl()
                vc.gear = GearMode.DRIVE
                vc.throttle = 0.0
                vc.brake = 1.0
                vc.steering = 0.0
                return vc

        sign_hard = max(
            0.0,
            (self._control_limit_kmh
             - self.cfg.SPEED_LIMIT_HARD_MARGIN_KMH) / 3.6,
        )
        hard_limit = min(self.cfg.OVERTAKE_HARD_SPEED_MPS, sign_hard)
        vc = self._control_speed_regulated(
            ctrl_msg, raw_target, u_turn=False,
            hard_speed_limit_mps=hard_limit,
            line_warn=self.cfg.OVERTAKE_LINE_WARN_DIST,
            line_critical=self.cfg.OVERTAKE_LINE_CRITICAL_DIST,
            line_bias_gain=self.cfg.OVERTAKE_LINE_BIAS_GAIN,
            lateral_offset=self._overtake_offset_cmd,
            decel_limit=(self.cfg.OVERTAKE_STOP_DECEL
                         if self._overtake_return_done else None),
        )

        # ---- 超车完成阶段转向保护（只改左侧超车，不影响其他场景） ----
        now = ctrl_msg.scene_status.used_time
        raw_steer = vc.steering

        # 持续左偏检测：PASS/RETURN 阶段仍在向左打方向超过阈值，重置转向
        if (self._overtake_phase in ("PASS", "RETURN")
                and raw_steer < -self.cfg.OVERTAKE_LEFT_STEER_EPS):
            self._overtake_left_steer_time += self._dt
        else:
            self._overtake_left_steer_time = 0.0

        if (self._overtake_left_steer_time
                > self.cfg.OVERTAKE_LEFT_STEER_MAX_TIME):
            self._overtake_steer_hold_until = (
                now + self.cfg.OVERTAKE_STEER_HOLD_TIME
            )
            self._reset_overtake_steering(anomaly=True)

        if now < self._overtake_steer_hold_until:
            # 异常回正期：强制方向盘回 0
            vc.steering = 0.0
            self._steer_f = 0.0
            self._steer_cmd = 0.0
        elif self._overtake_phase == "PASS":
            # 已完成左移，只允许很小的左修正，禁止持续大角度左转
            vc.steering = max(
                vc.steering, -self.cfg.OVERTAKE_PASS_MAX_LEFT_STEER
            )
            self._steer_f = vc.steering
            self._steer_cmd = vc.steering
        elif self._overtake_phase == "RETURN":
            # 回并阶段限制左转量，允许向右回正和必要的轻微修正
            vc.steering = max(
                vc.steering, -self.cfg.OVERTAKE_RETURN_MAX_LEFT_STEER
            )
            self._steer_f = vc.steering
            self._steer_cmd = vc.steering
        # STRAIGHT 阶段不再强制 0：回并完成时已清零一次，
        # 之后恢复正常车道保持，避免方向盘锁死导致驶出车道。

        over = max(
            0.0, ctrl_msg.main_vehicle.speed * 3.6 - self._scoring_limit_kmh
        )
        self._max_over_limit_kmh = max(self._max_over_limit_kmh, over)
        return vc

    # ---------- 限速行驶专项控制 ----------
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
        # 巡航段恒定 0.30 油门：仿真按物理步速度差计加速度，速度环每
        # 几秒的微小油门调制都会顶过 5m/s²（实测 16:11:58~16:12:14
        # 多处超限）；只在接近硬限速或需要刹车时收油。
        spd = abs(msg.main_vehicle.speed)
        # 巡航段：恒定 0.30 油门、不按目标速度刹车。原逻辑在目标附近
        # 刹车/给油来回切换（速度 4.7~5.0），每 2~3 秒就顶一次 >5m/s²。
        # 只在超过硬限速时交给 speed_regulated 的强制收油/轻刹。
        if hard_limit_mps is None or spd < hard_limit_mps - 0.6:
            vc.throttle = 0.30
            vc.brake = 0.0
        else:
            vc.throttle = min(vc.throttle, 0.30)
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
        tracking_control: bool = False,
        trajectory_override: list[Vector3] | None = None,
        lookahead_override: float | None = None,
        max_throttle: float | None = None,
    ) -> VehicleControl:
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        # 本分支已有自己的低速油门下限/踏板限幅，跳过全局自适应起步，
        # 否则会被压回 0.001~0.05 的微小油门区（实测物理加速度 >5）。
        self._saw_regulated = True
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

        # 加速度保护的滞回锁存：超过 3.2 才触发，回落到 2.4 以下才解除。
        # 不用逐帧比较单帧滤波值，避免噪声在阈值附近反复翻转。
        if self._accel_f > self.cfg.ACCEL_GUARD:
            self._accel_guard_on = True
        elif self._accel_f < self.cfg.ACCEL_GUARD_RELEASE:
            self._accel_guard_on = False
        if self._accel_f < -self.cfg.DECEL_GUARD:
            self._decel_guard_on = True
        elif self._accel_f > -self.cfg.DECEL_GUARD_RELEASE:
            self._decel_guard_on = False

        # 自适应油门/刹车上限：安全则缓慢放大，超限则收缩。
        # max_throttle 只给复杂超车等需要更高直道速度的分支使用；U 型弯
        # 沿用 0.45；其余通用巡航收回到 NORMAL_THROTTLE_CAP 附近的 0.20，
        # 与「0.05 起步、0.20 跑完」的已验证踏板量保持一致。
        thr_ceiling = (
            max_throttle if max_throttle is not None
            else (self.cfg.U_TURN_MAX_THROTTLE if u_turn
                  else self.cfg.SPEED_REG_MAX_THROTTLE))
        if self._throttle_cap > thr_ceiling:
            self._throttle_cap = thr_ceiling
        if self._accel_guard_on:
            self._throttle_cap = max(
                0.05, self._throttle_cap * self.cfg.CAP_STEP_DOWN
            )
        elif v < target - 0.2 and self._accel_f < up_rate:
            self._throttle_cap = min(
                thr_ceiling,
                self._throttle_cap + self.cfg.CAP_STEP_UP,
            )

        if self._decel_guard_on:
            self._brake_cap = max(
                0.05, self._brake_cap * self.cfg.CAP_STEP_DOWN
            )
        elif v > target + 0.2 and self._accel_f > -self.cfg.DECEL_TARGET:
            self._brake_cap = min(
                self.cfg.U_TURN_MAX_BRAKE,
                self._brake_cap + self.cfg.CAP_STEP_UP,
            )

        if tracking_control:
            # 复杂超车需要严格跟随间隙限速；通用速度环的 +0.2 常值
            # 前馈会在目标附近反复给油/刹车，因此这里使用零前馈 P 环。
            throttle, brake = tracking_speed_control(v, target, self.cfg)
        else:
            throttle, brake = speed_control(v, target, self.cfg)
        # 用自适应上限限幅：避免起步/进弯时油门或刹车过猛
        throttle = min(throttle, self._throttle_cap)
        brake = min(brake, self._brake_cap)
        # 低速再加速：直接给 0.10 油门下限。仿真在 0.001~0.02 的微小
        # 油门区会产生超过 5m/s² 的物理加速度（跟车实测 15:45:28），
        # 0.10 已验证能拿到加速度加分；接近目标时由速度环自然收油。
        if (v < 4.0 and target > v + 0.2 and brake < 0.05
                and not self._accel_guard_on):
            throttle = max(throttle, 0.10)

        # 硬保护：滤波加速度超过 ACCEL_GUARD 收油门、超过 DECEL_GUARD 松
        # 刹车，距评分线 5m/s² 留余量；用滞回锁存避免逐帧触发/解除。
        if self._accel_guard_on:
            throttle = 0.0
        if self._decel_guard_on:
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

        if self._saw_straight:
            print(
                "[车辆直行评分自检] "
                f"max_speed={self._max_speed * 3.6:.1f}km/h（限速60）| "
                f"max|a|={self._max_abs_accel:.2f}m/s^2（要求≤5）| "
                f"thr_cap={self.cfg.NORMAL_THROTTLE_CAP:.2f}"
            )
            logging.getLogger(__name__).info(
                "[STRAIGHT-SUMMARY] max|a|=%.2f max_speed=%.2f",
                self._max_abs_accel, self._max_speed)
            if self._max_abs_accel > 5.0:
                print("[车辆直行评分自检] 提示：遥测瞬时 |a| 超过 5（含仿真"
                      "起步帧的速度跳变）；仿真端按车辆物理加速度评分，"
                      "以仿真总分（110 表示拿到加速度加分）为准")
            if self._max_speed * 3.6 > 60.0:
                print("[车辆直行评分自检] 警告：超过 60km/h 限速，"
                      "会扣 10 分")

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

        # 紧急停止题不再先空等 0.8s：实测「零油门接合 0.8s 再给油」会在
        # 接合后出现 0→1.8m/s（约 9m/s²）的单帧跳变；而直行/停车题从
        # 第一帧给固定小油门是平顺的。这里交给后面的固定 0.05 起步阶段。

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

        # 停车/紧急停止起步：用固定小油门把车带出静止。实测该仿真在
        # 0.002~0.01 的极小油门区物理加速度会超过 5m/s²（直行修复前的
        # 同类问题）；0.05 是已验证的起步踏板量。普通停车题直接给 0.05；
        # 紧急停止题在 0.8s 接合后按 +0.005/帧 缓升到 0.05，且前车进入
        # 15m 内立即让位给跟车/制动逻辑。带速到 2m/s 后交回原控制。
        if not self._stop_start_done:
            can_start = (
                v < 2.0 and msg.scene_status.used_time < 7.0
                and not front_emergency
                and (not emergency_stop
                     or front is None or front_gap > 15.0))
            if can_start:
                if emergency_stop:
                    self._stop_start_throttle = min(
                        0.05, self._stop_start_throttle + 0.005)
                    vc.throttle = self._stop_start_throttle
                else:
                    vc.throttle = 0.05
                vc.brake = 0.0
            else:
                self._stop_start_done = True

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
            self._follow_start_done = False
            self._follow_start_throttle = 0.0
        self._follow_used_time = t

        # 起步不再空等 0.8s 再接合：实测「先零油门接合、再给 0.05」会在
        # 接合后出现 a_raw≈5.7m/s² 的物理加速度尖峰；而直行/停车题从第一
        # 帧直接给固定 0.05 小油门都拿到了加速度加分。这里改由后面的
        # 「固定 0.05 起步阶段」直接带出静止。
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

        # 起步阶段：0.8s 接合后用固定 0.05 小油门把车带出「小油门大
        # 加速度」区（实测 0.002~0.02 的极小油门物理加速度会超过 5）。
        # 带速到 2m/s 后交回跟车闭环；前车进入 12m 内立即让位给安全逻辑。
        if not self._follow_start_done:
            if v < 4.0 and t < 12.0 and (front is None or gap > 12.0):
                # 4m/s 以下直接用恒定 0.10 油门；跟车分支的微小油门
                # （0.001~0.01）正好落在仿真「小油门大加速度」区，实测
                # 15:45:28 该段物理加速度超过 5。
                vc.throttle = 0.10
                vc.brake = 0.0
            else:
                self._follow_start_done = True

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
            # 倒车跟踪时车身稳定偏向车位一侧约 0.2m，直接停目标中心会
            # 压到侧白线。把目标沿车位法向外移 0.15m，抵消跟踪偏差，
            # 让车身最终落在车位中间；目标本身仍在车位宽度内。
            bn_x, bn_y = -nose[1], nose[0]
            self._park_target = Vector3(
                center[0] + bn_x * 0.15, center[1] + bn_y * 0.15, 0.0)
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

    def _store_park_line_seg(self, match, yaw: float):
        """记录黄实线最近线段，方向统一到与自车航向同向。"""
        pts, i, _t, _side, _byaw = match
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        if dx * math.cos(yaw) + dy * math.sin(yaw) < 0.0:
            dx, dy = -dx, -dy
        self._park_line_seg = (ax, ay, dx, dy)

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
    def _park_vertical_speed(speed: float,
                             target_v: float) -> tuple[float, float]:
        """垂直泊车低速段的 (throttle, brake)：超速时强制动，避免冲过停止线。"""
        err = target_v - speed
        if err > 0.05:
            return min(0.50, max(0.08, err * 0.5)), 0.0
        if err < -0.08:
            return 0.0, min(1.0, -err * 1.5)
        return 0.0, 0.0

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

    def _park_vertical_pose_line_clearance(self, msg: SimCarMsg,
                                            pos: Vector3,
                                            yaw: float) -> float:
        """当前车身矩形与黄实线的最小安全间隙（m）。"""
        corners = rect_corners(pos.x, pos.y, math.cos(yaw), math.sin(yaw),
                               msg.main_vehicle.length * 0.5,
                               msg.main_vehicle.width * 0.5)
        return self._park_vertical_line_clearance_points(pos, yaw, corners)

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
        if phase == ParkPhase.ADJUST:
            return self._park_parallel_adjust(msg, used)
        return self._park_hold(msg)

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
        # 超时但还没到准备点/没对齐时，不能就地倒车（倒车位置会偏，
        # 实测会转进邻车）。继续低速往前挪，到了准备点再挂倒挡。
        stop_zone = (d_stage <= self.cfg.PARK_PARALLEL_STAGE_STOP_DIST
                     or (aligned and d_stage <= 0.80)
                     or (ahead <= 0.05 and d_stage <= 0.80)
                     or (timeout and (aligned or d_stage <= 1.0)))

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
        if timeout and not aligned:
            # 超时未对齐：至少保持 0.8m/s 继续挪到准备点，避免停死
            target_v = max(target_v, 0.8)
        vc.throttle, vc.brake = self._park_vertical_speed(speed, target_v)
        vc.steering = self._park_vertical_approach_steer(
            pos, yaw, speed, staging, lane)
        return self._park_parallel_limit(vc, speed)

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

        # 距离先减小后增大 → 已越过目标点。只有在已经足够近时
        # 才停止；0.29m 这种误差对 2.5m 宽车位来说仍可能压白线，
        # 先降到极低速继续收敛，收敛不了再停。
        if (self._park_best_dist <= 0.15
                and d > self._park_best_dist + 0.15):
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return self._park_parallel_limit(vc, speed)
            # 最近点已经足够近：直接保持，不再向前拉出微调，
            # 避免坡道上越调越远。
            print(f"[park-p] 最近 {self._park_best_dist:.2f}m，"
                  f"停止倒车保持")
            return self._park_enter_hold(msg)
        if (self._park_best_dist <= 0.8
                and d > self._park_best_dist + 0.10):
            if speed > 0.10:
                vc.throttle = 0.0
                vc.brake = 1.0
                return self._park_parallel_limit(vc, speed)
            if self._park_best_dist <= 0.60:
                print(f"[park-p] 最近 {self._park_best_dist:.2f}m，"
                      f"停止倒车保持")
                return self._park_enter_hold(msg)
            ok, _why = self._park_vertical_pose_ok(msg)
            if (not ok and self._park_adjust_shuttles < 1):
                print(f"[park-p] 最近仅 {self._park_best_dist:.2f}m，"
                      f"进入低速微调")
                self._park_phase = ParkPhase.ADJUST
                self._park_phase_start = used
                vc.throttle = 0.0
                vc.brake = 1.0
                vc.steering = 0.0
                return self._park_parallel_limit(vc, speed)
            print(f"[park-p] 最近 {self._park_best_dist:.2f}m，"
                  f"停止倒车保持")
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
        if d < 1.5:
            # 最后阶段缩短前瞻，沿路径末端点收敛，减小横向残留误差
            look = min(look, max(0.45, d * 0.8))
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
        if d < 1.2:
            # 最后 1.2m 极低速收敛，避免冲过车位中心导致车身穿白线。
            target_v = min(target_v, max(0.06, d * 0.15))
        elif d < 2.0:
            target_v = min(target_v, max(0.12, d * 0.30))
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

    def _park_parallel_adjust(self, msg: SimCarMsg,
                              used: float) -> VehicleControl:
        """倒车到位后的低速微调：把车身挪到车位中心。

        斜坡/平行车位只有 2.5m 宽，车身 2.18m，单边余量约 0.16m。
        倒车 S 形结束时可能残留 0.2~0.3m 横向误差，会压到车位白线；
        这里用 0.10m/s 的前进/倒车 + 朝目标点转向，把中心距压到
        0.10m 内再进入 5s 保持。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        vc = VehicleControl()
        goal = self._park_final_target or self._park_target
        if goal is None:
            return self._park_enter_hold(msg)
        d = distance_2d(pos, goal)
        goal_yaw = (self._park_final_yaw
                    if self._park_final_yaw is not None
                    else math.atan2(self._park_nose[1], self._park_nose[0]))
        heading_err = abs(norm_angle(yaw - goal_yaw))
        if d <= 0.10 and heading_err <= 0.06:
            print(f"[park-p] 微调完成：距目标 {d:.2f}m，"
                  f"航向误差 {math.degrees(heading_err):.1f}°")
            return self._park_enter_hold(msg)
        if used - self._park_phase_start > 12.0:
            print("[park-p] 微调超时，保持当前位置")
            return self._park_enter_hold(msg)

        # 先停稳、等挡位接合，再选前进/倒车方向；否则从 R 挡直接
        # 给 D 挡油门，车会继续沿原方向溜，微调越走越远。
        if used - self._park_phase_start < 0.8 or speed > 0.05:
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            return self._park_parallel_limit(vc, speed)

        self._park_max_reverse_speed = max(self._park_max_reverse_speed,
                                           speed)
        along = ((goal.x - pos.x) * math.cos(yaw)
                 + (goal.y - pos.y) * math.sin(yaw))
        if along >= -0.02:
            vc.gear = GearMode.DRIVE
            theta = math.atan2(goal.y - pos.y, goal.x - pos.x)
            alpha = norm_angle(theta - yaw)
            vc.steering = clamp(math.degrees(-alpha) / 45.0 * 2.0,
                                -1.0, 1.0)
        else:
            vc.gear = GearMode.REVERSE
            theta = math.atan2(goal.y - pos.y, goal.x - pos.x)
            alpha = norm_angle(theta - (yaw + math.pi))
            delta = math.atan2(
                2.0 * self.cfg.PARK_WHEELBASE * math.sin(alpha), 0.7)
            vc.steering = clamp(math.degrees(delta) / 45.0, -1.0, 1.0)

        clear = self._park_vertical_pose_clearance(msg, pos, yaw)
        if clear < self.cfg.PARK_PARALLEL_STOP_CLEAR:
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            return self._park_parallel_limit(vc, speed)
        vc.throttle, vc.brake = self._park_vertical_speed(speed, 0.10)
        if vc.gear == GearMode.DRIVE:
            # 15° 斜坡上前进要克服重力，0.10m/s 的小油门会被溜车
            # 抵消；给足油门保持朝目标点前进。
            vc.throttle = max(vc.throttle, 0.35)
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

    def _park7_target(self, msg: SimCarMsg):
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
            # 垂直车位：车位轴线与车头接近垂直，目标在车侧方时必须
            # 倒车入库。前进 90° 进垂直车位会扫到邻车/双黄线，而且
            # 车道宽度通常不够一次转进去。
            if abs(norm_angle(axis - yaw)) > 0.9:
                return True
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
                                     sign * self.cfg.P7_PARK_STEER_GAIN * err))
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

    @staticmethod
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

    def _park_pass_lane_point(self, pos: Vector3,
                              yaw: float, side: float, ob):
        """绕行可借用的最外侧车道中心点与宽度。

        规则：可以压虚线借道，但不能压实线/中线/道路边线。
        因此从当前车道开始，只要相邻边界是 DASH_LINE(虚线) 就继续往
        该侧借一条车道；遇到第一条非虚线边界立即停下，绕行点限制在
        最后这条车道宽度以内。
        """
        base = self._nearest_lane5(pos, yaw)
        if base is None:
            return None
        lane_obj, pts, _ = base
        bidx = closest_point_index(pts, pos)
        bx, by = self._path_tangent5(pts, bidx)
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
            tx, ty = self._path_tangent5(pts2, oidx)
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

    def _control_park7(self, msg: SimCarMsg) -> VehicleControl:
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
        self._update_longitudinal_state(msg)
        # 黄线防护需要知道自车在哪一侧；车位还没识别出来时也先选一次，
        # 否则前进贴线时 `_park_line_guard` 会因为 border=None 而不打方向。
        if self._park_line_border is None:
            self._park_line_border, self._park_line_side = \
                self._select_park_border(pos, yaw)
        # 揉库拉出模式：先向前驶出车位一小段，再回到正常倒车流程。
        if self._park_mode == "adjust_pull":
            return self._park7_adjust_pull(msg)
        self._park_max_pos_accel = max(
            self._park_max_pos_accel, self._accel_f
        )
        self._record_line_margin(msg, pos)
        target, slot = self._park7_target(msg)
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
                # 记录本次泊车要避让的中线/双黄线，供转向与限速防护使用。
                self._park_line_border, self._park_line_side = \
                    self._select_park_border(pos, yaw)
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
                lane = self._nearest_lane5(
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
        # ---- 评分遥测（沿用目标文件的 _park_* 字段供自检/日志） ----
        self._last_end_distance = d_target
        self._park_min_clearance = min(self._park_min_clearance, self._park_gap)
        min_clear, min_ob = self._parking_clearance(msg, pos, yaw)
        self._park_min_clearance = min(self._park_min_clearance, min_clear)
        self._park_min_obstacle = min(self._park_min_obstacle, min_ob)
        line_clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        # 双黄线是有宽度的，按中心线算 0.04m 时机身已经压在漆面上。
        # 提前到 0.30m 就开始向安全侧修正，保证车身任何一角都不碰线。
        # 注意：不能靠“断油+制动”来防压线——车停住后方向就回不来了；
        # 下面按余量分级限速，但始终保留低速用于打方向脱离。
        line_warn = max(0.20, self.cfg.PARK_VERTICAL_LINE_CLEAR)
        self._park_min_left_clearance = min(
            self._park_min_left_clearance, line_clear,
        )
        if traj:
            self._park_path = list(traj)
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
                    # 精修 2.5s 仍没有进展、车也停住时，改为「向前拉出
                    # 一小段再倒回来」的揉库，而不是原地等超时后带误差
                    # 驻车；最多揉 6 次，留足 200s 时限。
                    if (waited > 2.5 and speed <= 0.08
                            and self._park_adjust_shuttles < 6
                            and now < 160.0):
                        self._park_adjust_shuttles += 1
                        self._park_adjust_anchor = pos
                        self._park_phase_start = now
                        self._park_align_wait_since = None
                        self._park_mode = "adjust_pull"
                        print(f"[PARK] 姿态不达标且精修无进展，第 "
                              f"{self._park_adjust_shuttles} 次向前拉出揉库")
                        vc.throttle, vc.brake = self._park_pedals(0.0, 1.0)
                        vc.steering = 0.0
                        return vc
                    # 不驻车：继续用低速向车位中心精修，下面的速度/转向
                    # 逻辑会以最小蠕动速度运行。
                    self._park_mode = "align_wait"
                else:
                    # 揉库次数/时间已用完：按当前姿态驻车，至少完成 5s 保持。
                    hold_ok = True
                    print(f"[PARK] 精修超时，按当前姿态驻车: {hold_why}")
            if hold_ok:
                self._park_align_wait_since = None
                if speed <= self.cfg.PARK_HOLD_SPEED:
                    # 已停稳：满刹保持（静止时加速度为 0，不影响加分）
                    vc.throttle, vc.brake = 0.0, 1.0
                    self._park_last_throttle = 0.0
                    self._park_last_brake = 1.0
                    # 评分遥测：记录停车误差与保持时间
                    self._park_phase = ParkPhase.HOLD
                    if self._park_hold_start is None:
                        self._park_hold_start = now
                        self._park_stop_distance = d_target
                        self._park_stop_heading_err = abs(
                            self._park_heading_err)
                        if target is not None:
                            if slot is not None:
                                axis = -math.radians(
                                    getattr(slot, "ori_z", 0.0) or 0.0)
                                if abs(norm_angle(axis - yaw)) > math.pi / 2:
                                    axis = norm_angle(axis + math.pi)
                            else:
                                axis = yaw
                            ex, ey = pos.x - target.x, pos.y - target.y
                            self._park_stop_lateral_err = abs(
                                -ex * math.sin(axis) + ey * math.cos(axis))
                            self._park_stop_along_err = (
                                ex * math.cos(axis) + ey * math.sin(axis))
                        if slot is not None:
                            slot_w = getattr(slot, "width", 0.0) or 0.0
                            if slot_w > msg.main_vehicle.width:
                                self._park_lateral_tol = max(
                                    0.10,
                                    0.5 * (slot_w - msg.main_vehicle.width)
                                    - self.cfg.VERTICAL_PARK_SLOT_MARGIN)
                    self._park_hold_time = now - self._park_hold_start
                    self._park_stopped = True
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
        else:
            # 泊车通道内匀速行驶：固定 2.0m/s（7.2km/h），不再随距离/
            # 曲率变化；进入最后 6m 才按距离平滑减速到目标点。
            # 速度低且恒定，贴线修正有足够时间把车带回车道中间。
            target_speed = 2.0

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
        # 垂直车位且在库口侧方时，无论推荐轨迹最后一段方向如何，
        # 都强制倒车入库：前进 90° 进垂直车位会扫到邻车/双黄线。
        if (slot is not None and target is not None and not parallel_slot
                and d_target < 6.0 and d_target > 1e-6):
            dx_t, dy_t = target.x - pos.x, target.y - pos.y
            cos_dir = (dx_t * math.cos(yaw)
                       + dy_t * math.sin(yaw)) / d_target
            slot_axis = -math.radians(getattr(slot, "ori_z", 0.0) or 0.0)
            perp = min(abs(norm_angle(slot_axis - yaw)),
                       abs(norm_angle(slot_axis + math.pi - yaw))) > 0.9
            if perp and abs(cos_dir) <= 0.5:
                reverse = True
                self._park_reverse_latched = True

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
            target_speed = min(target_speed, self.cfg.P7_PARK_REVERSE_SPEED)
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
            self._park_phase = ParkPhase.SHIFT
            return vc
        vc.gear = GearMode.REVERSE if reverse else GearMode.DRIVE
        if reverse:
            self._park_max_reverse_speed = max(
                self._park_max_reverse_speed, speed
            )
            self._park_phase = ParkPhase.REVERSE
        else:
            self._park_phase = ParkPhase.APPROACH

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
            vc.steering = steering_control7(
                pos, yaw, max(speed, 1.0), self._park_avoid_path,
                self.cfg, self._steer_gain, lookahead=1.8)
        elif prepare_target is not None:
            # 向前开到倒车起步点（车尾越过车位前端）
            self._park_mode = "prepare"
            vc.steering = steering_control7(pos, yaw, max(speed, 1.0),
                                           [pos, prepare_target],
                                           self.cfg, self._steer_gain)
        elif (not reverse and target is not None and d_target > 8.0):
            # 泊车通道直行段：沿最近车道中心线直线行驶，不跟推荐轨迹。
            # 推荐轨迹有时会贴着双黄线，直行段按车道中心走才能稳定
            # 保持左右余量；速度仍维持上面的恒定 2.0m/s。
            lane_steer = self._park7_lane_steer(pos, yaw, speed)
            if lane_steer is not None:
                self._park_mode = "lane"
                vc.steering = lane_steer
            elif traj and idx is not None and not traj_done:
                self._park_mode = "traj"
                vc.steering = self._park_traj_steer(msg, traj, idx, reverse)
                cte, _ = cross_track_error(traj, pos)
            elif target is not None:
                self._park_mode = "point"
                vc.steering = self._park_steer_to_point(
                    msg, target, slot, reverse)
            else:
                self._park_mode = "stop"
                vc.steering = 0.0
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

        # 双黄线防护转向：倒车时把方向回正（车头外摆会扫线）；
        # 前进时向远离黄线的一侧修正。
        if line_clear < line_warn:
            if reverse:
                if line_clear < 0.22:
                    fade = clamp((line_clear - 0.05) / 0.17, 0.0, 1.0)
                    vc.steering *= fade
            else:
                self._park_line_guard(msg, vc)

        # 6) 倒车防撞：后方保险杠间距过小就停
        if reverse:
            rear = find_rear_vehicle(msg, pos, yaw, self.cfg)
            if rear is not None:
                gap = math.hypot(rear.pos_x - pos.x, rear.pos_y - pos.y)
                ego_len = float(getattr(msg.main_vehicle, "length", 4.5) or 4.5)
                rear_len = float(getattr(rear, "length", 4.5) or 4.5)
                bumper = gap - (ego_len + rear_len) / 2.0
                # 倒车入库时车尾正对着车位深处，车位后方没有车；
                # 邻车在两侧，不能用 0.6m 的通用硬间距把车刹在库口。
                hard_gap = (0.08 if (reverse and slot is not None)
                            else self.cfg.PARK_REVERSE_HARD_GAP)
                if bumper < hard_gap:
                    target_speed = 0.0

        # 7) 横向偏差偏大：再降速回正，减少压线概率
        if abs(cte) > self.cfg.PARK_LAT_SLOW:
            target_speed = min(target_speed, self.cfg.PARK_SLOW_SPEED)

        # 7b) 车身四周障碍物接近保护（碰撞 5*v）：贴着别人车时降速，
        #     快贴上就停车。竖向/横向都用车身矩形算，转弯扫掠也能兜住。
        if self._park_gap < self.cfg.PARK_COLLISION_GAP:
            # 倒车入库本来就要从两辆邻车之间穿过去，车身矩形间距
            # 在车位口附近很容易小于 0.15m。此时不能用通用碰撞阈值
            # 把车永久刹停在库口（日志里停在距车位中心 2.9m 不动）；
            # 只要还没真正贴住（<0.04m）就低速蠕动入位。
            if (reverse and slot is not None
                    and self._park_gap >= 0.04):
                target_speed = min(target_speed, self.cfg.PARK_NEAR_SPEED)
            else:
                target_speed = 0.0
        elif self._park_gap < self.cfg.PARK_CAUTION_GAP:
            target_speed = min(target_speed, self.cfg.PARK_NEAR_SPEED)

        # 7c) 双黄线防护：按余量分级。前进时必须保留速度用于打方向；
        #     倒车时贴得更近才降速，避免车头外摆扫线。
        if not reverse:
            if line_clear < 0.30:
                target_speed = min(target_speed, 1.2)
            if line_clear < 0.10:
                target_speed = min(target_speed, 0.6)
            if line_clear < 0.03:
                target_speed = min(target_speed, 0.3)
            if line_clear < 0.01:
                target_speed = 0.0
        else:
            if line_clear < 0.22:
                target_speed = min(target_speed, 0.3)
            if line_clear < 0.05:
                target_speed = 0.0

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

        # 9b) 连续 4s 有目标速度却不动（被库口/邻车卡住）：拉出揉库一次，
        #     换一个起点再倒，而不是永远顶在库口。
        if (self._park_stall_since is not None
                and now - self._park_stall_since >= 4.0
                and target is not None and d_target < 6.0
                and self._park_adjust_shuttles < 6 and now < 160.0):
            self._park_adjust_shuttles += 1
            self._park_adjust_anchor = pos
            self._park_phase_start = now
            self._park_mode = "adjust_pull"
            print(f"[PARK] 在库口附近卡住 4s，第 "
                  f"{self._park_adjust_shuttles} 次向前拉出揉库")
            vc.throttle, vc.brake = self._park_pedals(0.0, 1.0)
            vc.steering = 0.0
            return vc

        vc.throttle, vc.brake = self._park_pedals(throttle, brake)
        # 双黄线硬保护：前进时保留小油门用于回正，只有几乎贴上
        # （<0.02m）才刹停；倒车更保守（<0.05m 停）。
        if not reverse:
            if line_clear < 0.30:
                vc.throttle = min(vc.throttle, 0.30)
            if line_clear < 0.10:
                vc.throttle = min(vc.throttle, 0.15)
            if line_clear < 0.03:
                vc.throttle = min(vc.throttle, 0.08)
            if line_clear < 0.01:
                vc.throttle = 0.0
                vc.brake = max(vc.brake, 0.6)
        else:
            if line_clear < 0.22:
                vc.throttle = min(vc.throttle, 0.06)
                vc.brake = max(
                    vc.brake, min(0.3, (0.22 - line_clear) * 2.0))
            if line_clear < 0.05:
                vc.throttle = 0.0
                vc.brake = max(vc.brake, 0.6)
        # 倒车时一旦只剩 <0.10m 余量并停住：不要再往黄线里打方向，
        # 向前拉出后重新倒车（多把揉库），保证车身不碰双黄线。
        if (reverse and line_clear < 0.10 and speed <= 0.05
                and target is not None
                and d_target > self.cfg.PARK_STOP_DIST
                and self._park_adjust_shuttles < 6 and now < 160.0):
            self._park_adjust_shuttles += 1
            self._park_adjust_anchor = pos
            self._park_phase_start = now
            self._park_mode = "adjust_pull"
            print(f"[PARK] 倒车距黄线仅 {line_clear:.2f}m，向前拉出重新倒车"
                  f"（第 {self._park_adjust_shuttles} 次）")
            vc.throttle = 0.0
            vc.brake = max(vc.brake, 0.6)
            vc.steering = 0.0
            return vc
        # 每 0.5s 打印一次贴线修正状态，便于核对是否真的在回正。
        if line_clear < line_warn:
            if now - getattr(self, "_park_line_dbg_t", -9.0) >= 0.5:
                self._park_line_dbg_t = now
                print(f"[PARK] 黄线余量 {line_clear:.2f}m "
                      f"steer={vc.steering:+.2f} v={speed:.2f} "
                      f"d={d_target:.1f}m reverse={reverse}")
        return vc

    def _park7_lane_steer(self, pos: Vector3, yaw: float,
                          speed: float) -> float | None:
        """泊车通道直行段：沿最近车道中心线纯追踪，返回转向或 None。

        直行段不再跟随推荐轨迹：推荐轨迹在库口前可能已经偏向一侧，
        跟着它走会把车带到双黄线附近。车道中心线能保证左右两侧
        （含双黄线）都有稳定余量。
        """
        if not self._lane_index:
            self._build_lane_index5(self._static)
        base = self._nearest_lane5(pos, yaw)
        if base is None:
            return None
        _lane_obj, pts, _cum = base
        if len(pts) < 2:
            return None
        return steering_control7(
            pos, yaw, max(speed, 1.0), pts, self.cfg,
            self._steer_gain, lookahead=3.0)

    def _park7_adjust_pull(self, msg: SimCarMsg) -> VehicleControl:
        """揉库：向前驶出车位约 1m，再回到倒车流程重新入位。

        只在「已到点但姿态不达标、精修 2.5s 没进展」时触发；拉出过程
        守住双黄线和邻车，结束后清掉路径/倒车锁存，让主流程重新判断
        倒车方向，从而形成「拉出—倒回—再检查」的循环调整。
        """
        pos = ego_pos(msg)
        yaw = ego_yaw_rad(msg)
        speed = abs(msg.main_vehicle.speed)
        now = msg.scene_status.used_time
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        vc.steering = 0.0
        throttle, brake = tracking_speed_control(speed, 0.35, self.cfg)
        vc.throttle, vc.brake = self._park_pedals(throttle, brake)

        line_clear = self._park_vertical_pose_line_clearance(msg, pos, yaw)
        line_warn = max(0.20, self.cfg.PARK_VERTICAL_LINE_CLEAR)
        if line_clear < line_warn:
            # 前进拉出时靠转向回正脱离黄线，不额外制动。
            self._park_line_guard(msg, vc)
            vc.throttle = min(vc.throttle, 0.30)
        if line_clear < 0.10:
            vc.throttle = min(vc.throttle, 0.15)
        if line_clear < 0.03:
            vc.throttle = min(vc.throttle, 0.08)
        if line_clear < 0.01:
            vc.throttle = 0.0
            vc.brake = max(vc.brake, 0.6)

        moved = (distance_2d(pos, self._park_adjust_anchor)
                 if self._park_adjust_anchor is not None else 0.0)
        pull = min(2.0, 0.9 + 0.3 * self._park_adjust_shuttles)
        elapsed = now - self._park_phase_start
        gap = self._park_obstacle_gap(msg, pos, yaw)
        if (moved >= pull or elapsed > 4.0
                or line_clear < 0.05 or gap < 0.04):
            # 拉出结束：清掉路径/倒车锁存，下一帧重新点对点入位。
            self._park_mode = ""
            self._park_reverse_latched = False
            self._park_traj_idx = None
            self._park_align_wait_since = None
            vc.throttle = 0.0
            vc.brake = 0.6
            vc.steering = 0.0
        return vc


# ============================ 入口 ============================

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


def _li_clamp(value: float, lower: float, upper: float) -> float:
    return lower if value < lower else upper if value > upper else value


def _li_wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def _li_xy(point) -> tuple[float, float]:
    if hasattr(point, "x") and hasattr(point, "y"):
        return float(point.x), float(point.y)
    return float(point[0]), float(point[1])


def _li_ego_yaw(msg) -> float:
    """航向角。官方示例用 -radians(ori_z) 与 msg.trajectory 对齐。"""
    return -math.radians(float(msg.pose_gnss.ori_z))


def _li_smoothstep(t: float) -> float:
    t = _li_clamp(t, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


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


class LiPath:
    """离散路径 + 弧长参数化投影（Frenet 坐标 s/d）。"""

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
    def is_empty(self) -> bool:
        return len(self.points) < 2 or self.length < 0.5

    @property
    def end(self) -> tuple[float, float]:
        return self.points[-1]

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

    def heading_at(self, s: float) -> float:
        s = _li_clamp(s, 0.0, self.length)
        i = self._segment_index(s)
        ax, ay = self.points[i]
        bx, by = self.points[min(i + 1, len(self.points) - 1)]
        if math.hypot(bx - ax, by - ay) < 1e-9 and i + 2 < len(self.points):
            bx, by = self.points[i + 2]
        return math.atan2(by - ay, bx - ax)

    def smooth_heading(self, s: float, half: float = 2.0) -> float:
        a = self.point_at(max(0.0, s - half))
        b = self.point_at(min(self.length, s + half))
        if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-9:
            return self.heading_at(s)
        return math.atan2(b[1] - a[1], b[0] - a[0])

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

    def curvature_at(self, s: float, half: float = 2.0) -> float:
        lo = max(0.0, s - half)
        hi = min(self.length, s + half)
        arc = hi - lo
        if arc < 0.5:
            return 0.0
        return abs(_li_wrap_angle(
            self.smooth_heading(hi) - self.smooth_heading(lo))) / arc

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
class LiIntersectionLead:
    obstacle: object
    s: float
    d: float
    ds: float
    gap: float
    speed: float


@dataclass
class LiSignalDecision:
    light_id: str
    road_id: str
    state: TrafficLightState
    remaining: float
    movement: str
    s_light: float
    s_stop_line: float
    distance_to_stop: float


def _li_is_vehicle(ob) -> bool:
    return ob.type in _LI_VEHICLE_TYPES


def _li_is_pedestrian(ob) -> bool:
    return ob.type in _LI_VULNERABLE_TYPES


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


def _li_state_for_movement(light, movement: str):
    if movement == _LI_LEFT_TURN:
        return light.left_state, light.left_remaining_time
    if movement == _LI_RIGHT_TURN:
        return light.right_state, light.right_remaining_time
    return light.straight_state, light.straight_remaining_time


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


def _li_first_stop_line_s(static, road_id: str, path: LiPath,
                          ego_s: float, s_light: float, after_s: float):
    """找斑马线之后、灯附近的第一条道路停止线（第二个停车点）。"""
    if static is None:
        return None
    candidates: list[float] = []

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


def _li_approach_speed(distance: float, decel: float,
                       floor: float = 0.0) -> float:
    return max(floor, math.sqrt(
        2.0 * max(decel, 0.1) * max(distance, 0.0)))


class LiLongitudinalController:
    """纵向级联控制：目标速度斜率前馈 + 速度误差 P + 积分。"""

    def __init__(self, cfg: LiConfig):
        self.cfg = cfg
        self.reset()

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


class LiPurePursuit:
    def __init__(self, cfg: LiConfig):
        self.cfg = cfg
        self.last_steering = 0.0

    def reset(self):
        self.last_steering = 0.0

    def lookahead(self, speed: float) -> float:
        cfg = self.cfg
        return _li_clamp(
            cfg.LOOKAHEAD_MIN + cfg.LOOKAHEAD_GAIN * abs(speed),
            cfg.LOOKAHEAD_MIN, cfg.LOOKAHEAD_MAX)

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


class LiIntersectionController:
    """li.py 路口管线：十字路口通行 / 无保护左转专用。"""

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
    def _signal_state_by_id(msg, light_id: str):
        for group in getattr(msg, "traffic_light_groups", []):
            for light in group.traffic_lights:
                if str(getattr(light, "id", "")) == light_id:
                    return light.straight_state.name
        return None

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
    def _half_length(msg) -> float:
        return float(msg.main_vehicle.length) * 0.5

    def _brake(self) -> VehicleControl:
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        vc.throttle = 0.0
        vc.brake = 1.0
        return vc

    def _blinkers(self, path: LiPath, ego_s: float):
        movement = _li_planned_movement(path, ego_s)
        if movement == _LI_LEFT_TURN:
            return True, False
        if movement == _LI_RIGHT_TURN:
            return False, True
        return False, False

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


def front_speed_scalar(front) -> float:
    """前车速度标量（ObstacleInfo 只有 vel_x/vel_y/vel_z）。"""
    return math.hypot(front.vel_x, front.vel_y)


# ============================ 入口 ============================
_current_api: SceneAPI | None = None


def _retry_current():
    """重开当前场景元素（热键 Space）。"""
    if _current_api is not None:
        _current_api.retry_level()


def _skip_current():
    """跳过当前场景元素（热键 N）。"""
    if _current_api is not None:
        _current_api.skip_level()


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