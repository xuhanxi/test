# 保存为 make_v8.py，与 multi_mode_task_v7.py 放在同一目录。
from pathlib import Path
import ast
import math
from types import SimpleNamespace

root = Path(__file__).resolve().parent
src = root / "multi_mode_task_v7.py"
if not src.exists():
    src = root / "multi_mode_task.py"
s = src.read_text(encoding="utf-8-sig")
if "drive_V7_" not in s or "def _startup_hold(" in s:
    raise SystemExit("请将更新脚本放在原版 V7 旁边，不要覆盖 V7。")
s = s.replace("V7","V8").replace("白线泊车 V8","全程平顺 V8")
def sub(a,b):
    global s
    if s.count(a)!=1:
        raise ValueError("V7 代码不匹配，未生成文件。请核对这一段 " + a[:75])
    s=s.replace(a,b)

s=s.replace("目标速度每秒最多增加 0.60 m/s","目标速度每秒最多增加 0.52 m/s")
for a,b in [('ACCEL_SOFT = 1.2','ACCEL_SOFT = 0.95'),('ACCEL_HARD = 2.4','ACCEL_HARD = 1.9'),
            ('ACCEL_RAMP_NAV = 0.60','ACCEL_RAMP_NAV = 0.52'),
            ('TASK1_THROTTLE_RATE = 0.030','TASK1_THROTTLE_RATE = 0.024'),
            ('TASK1_BRAKE_RATE = 0.22','TASK1_BRAKE_RATE = 0.17'),('LOW_THR_RATE = 0.009','LOW_THR_RATE = 0.0075'),
            ('LOW_RAMP = 0.32','LOW_RAMP = 0.29'),('TASK1_LATERAL_MAX = 1.5','TASK1_LATERAL_MAX = 1.32'),
            ('response = 0.95 if v < 1.4 else 1.15','response = 0.72 if v < 1.4 else 0.90'),
            ('if abs(a) >= 2.0:\n            self._feedback = a','if abs(a) >= 1.45:\n            self._feedback = a')]:
    sub(a,b)
sub('START_HOLD_SEC = 5.5','''START_PRESSURE = 0.020       # 平地轻刹
START_SHIFT_SEC = 0.45       # 空挡切入前进挡后保持制动的时长
START_QUIET_SEC = 0.35       # 读数波动后等待稳定再松刹
START_HOLD_SEC = 5.5''')
sub('        self._motion_history = deque()','''        self._initial_pos = None
        self._start_pressure = START_PRESSURE
        self._standby_gear = None
        self._in_drive_since = None
        self._quiet_after = -math.inf
        self._axis_previous = self._axis_acc = None
        self._yaw_previous = self._lat_est = None
        self._motion_history = deque()''')
sub('        if driving and not holding:\n            if v >= 0.4:', '''        waiting = (not holding and self._release_elapsed == 0.0 and
                   (self.state == "recognize" or
                    (self.state in ("navigate", "search_park") and self._launch_start is not None)))
        if waiting and self._startup_hold(msg, vc, now, dt, v):
            pass  # 独立限速与避碰仍在本帧最后执行
        elif driving and not holding:
            if v >= 0.4:''')
sub('            if self._feedback > ACCEL_SOFT:', '''            # 转弯时按航向变化率预留横向余量。
            lateral = max(self._lat_est or 0.0, v*v*abs(vc.steering)/STEER_RADIUS_GAIN)
            if lateral > TASK1_LATERAL_MAX:
                vc.throttle *= max(0.0, 1.0-(lateral-TASK1_LATERAL_MAX)/0.75)
                self._drive_events.append("弯道收油")
            if self._feedback > ACCEL_SOFT:''')
sub('            if not self._was_driving and self.state == "navigate" and v < 0.35:', '''            # V7 低速给油跨过约 0.006 后，动力可能滞后数帧才出现。
            if v < LOW_SPEED_BAND and self._last_thr_cmd >= 0.0058:
                rate = min(rate, 0.0035 + 0.0009*v)
            if not self._was_driving and self.state == "navigate" and v < 0.35:''')
sub('    def _release_start_brake(self, vc, now, dt, v):','''    def _startup_hold(self, msg, vc, now, dt, v):
        """仅用于开场。轻刹随位移增加，读数跳变时暂缓切挡。"""
        pos = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        if self._initial_pos is None:
            self._initial_pos = pos
            self._standby_gear = GearMode.DRIVE
            if max(v, self._planar_speed(msg)) < 0.05:
                for name in ("NEUTRAL", "N"):
                    gear = getattr(GearMode, name, None)
                    if gear is not None and gear not in (GearMode.DRIVE, GearMode.REVERSE):
                        self._standby_gear = gear
                        break
            if self._standby_gear == GearMode.DRIVE:
                self._in_drive_since = now
            label = "D" if self._in_drive_since is not None else "N"
            print(f"[开场] {label} 挡，初始制动={START_PRESSURE:.3f}，持续监测位移")
        drift = math.dist(self._initial_pos, pos)
        rolling = ((self._pose_rate or 0.0) > 0.065 or self._motion_span > 0.020
                   or (v > 0.35 and not self._at_rest))
        if rolling or drift > HOLD_DRIFT:
            self._start_pressure = min(TASK1_BRAKE_CAP,
                                       self._start_pressure + TASK1_BRAKE_RATE*dt)
            if not rolling and self._motion_span < 0.008:
                self._initial_pos = pos
        if rolling or v > 0.12 or abs(self._scalar_acc or 0) > 2.0 or abs(self._axis_acc or 0) > 3.0:
            self._quiet_after = now + START_QUIET_SEC
        ready = self._launch_start is not None and self.state != "recognize"
        # 避免单点传感器反复跳变导致永久不起步。仅在持续无位移时允许降级。
        stationary = (ready and now >= self._launch_start+2.0 and self._pose_rate is not None
                      and self._motion_span < 0.006 and self._pose_rate < 0.02 and v < 0.10)
        if (ready and self._in_drive_since is None and not rolling and v < 0.08
                and (now >= self._quiet_after or stationary)
                and now >= self._launch_start-START_SHIFT_SEC):
            self._in_drive_since = now
            self._drive_events.append("静止切入D挡")
        if self._in_drive_since is not None:
            if (ready and not rolling and (now >= self._quiet_after or stationary)
                    and now >= max(self._launch_start, self._in_drive_since+START_SHIFT_SEC)):
                self._release_brake = self._start_pressure
                return False
        else:
            vc.gear = self._standby_gear
        vc.throttle = vc.steering = 0.0
        vc.brake = self._start_pressure
        self._low_cap = self._drive_target = self._ramp_target = 0.0
        self._lon_vf = self._lon_int = self._traction_extra = 0.0
        self._hold_locked = not rolling and (self._at_rest or v < HOLD_SPEED)
        self._stop_trace = ("开场防溜" if rolling else "等待读数稳定" if now < self._quiet_after
                            else "读牌后轻刹" if ready else "原地读牌")
        return True

    def _release_start_brake(self, vc, now, dt, v):''')

sub('        self._last_scalar = now, v','''        # vel_x 的坐标系与 SDK 版本相关，保留有符号差分作诊断。
        vx = getattr(msg.pose_gnss, "vel_x", None)
        yaw = -math.radians(float(msg.pose_gnss.ori_z or 0.0))
        self._axis_acc = self._lat_est = None
        if self._last_scalar is not None and 0.001 <= now-t <= 0.25:
            if vx is not None and self._axis_previous is not None:
                self._axis_acc = (float(vx)-self._axis_previous)/(now-t)
                if abs(self._axis_acc)>5.0:
                    self._drive_events.append("vel_x差分超5")
            if self._yaw_previous is not None:
                rate = math.remainder(yaw-self._yaw_previous, 2*math.pi)/(now-t)
                self._lat_est = abs(rate)*(v+prev)*0.5
        self._axis_previous = float(vx) if vx is not None else None
        self._yaw_previous = yaw
        self._last_scalar = now, v''')
sub('        "端线最小余量(m)", "侧线最小余量(m)", "预留边距(m)",','''        "端线最小余量(m)", "侧线最小余量(m)", "预留边距(m)",
        "vel_x有符号差分(m/s²)", "转弯横向加速度估算(m/s²)", "合加速度估算(m/s²)", "控制阶段",''')
sub('        gear = "R" if vc.gear == GearMode.REVERSE else "D"','''        gear = "R" if vc.gear == GearMode.REVERSE else "D" if vc.gear == GearMode.DRIVE else "N"
        total = (math.hypot(ctrl._scalar_acc, ctrl._lat_est) if ctrl._scalar_acc is not None
                 and ctrl._lat_est is not None else None)
        stage = ("读牌" if ctrl.state=="recognize" else "驻车" if ctrl.state=="hold" else
                 "制停" if ctrl._stop_start is not None or ctrl._stop_trace=="末段缓刹" else
                 "静置" if ctrl._release_elapsed==0 else
                 "松刹" if ctrl._release_elapsed < LAUNCH_RELEASE_SEC else "行驶")''')
sub('            *ctrl._slot_clearance(x, y, yaw), PARK_EDGE_MARGIN if ctrl._park_rect else None,','''            *ctrl._slot_clearance(x, y, yaw), PARK_EDGE_MARGIN if ctrl._park_rect else None,
            ctrl._axis_acc, ctrl._lat_est, total, stage,''')
sub('        self.positive = self.negative = 0','''        self.positive = self.negative = 0
        self.phase_peaks = {}
        self.axis_over = self.total_over = 0''')
sub('        self.last_time = t\n        self.max_speed', '''        self.last_time = t
        if ctrl._scalar_acc is not None:
            if abs(ctrl._scalar_acc) >= abs(self.phase_peaks.get(stage, (0,0))[0]):
                self.phase_peaks[stage] = ctrl._scalar_acc, t
        self.axis_over += int(abs(ctrl._axis_acc or 0.0) > 5.0)
        self.total_over += int((total or 0.0) > 5.0)
        self.max_speed''')
sub('        if self.scalar_min is not None:', '''        print("[V8 分段主车差分峰值 m/s²] " + "，".join(
            f"{phase} {a:+.3f} @ {t:.3f}s" for phase, (a,t) in self.phase_peaks.items()))
        print(f"[辅助诊断] vel_x 差分超限 {self.axis_over} 帧，合加速度估算超限 {self.total_over} 帧")
        if self.scalar_min is not None:''')

# 检查完整脚本的语法，再单独检查带空挡和无空挡的两种起步流程。
out=root / "multi_mode_task_v8.py"
compile(s, str(out), "exec")
tree=ast.parse(s)
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=="Task1Controller")
hold=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=="_startup_hold")
env={"math":math}
for n in tree.body:
    if isinstance(n,ast.Assign) and isinstance(n.value,ast.Constant):
        for t in n.targets:
            if isinstance(t,ast.Name):
                env[t.id]=n.value.value
exec(compile(ast.Module(body=[hold],type_ignores=[]),"<startup-test>","exec"),env)
NS = SimpleNamespace
for neutral in (False,True):
    env["GearMode"]=NS(DRIVE=1,REVERSE=2)
    if neutral:
        env["GearMode"].NEUTRAL=0
    car=NS(_initial_pos=None, _start_pressure=env["START_PRESSURE"], _in_drive_since=None,
           _quiet_after=-math.inf, _pose_rate=0., _motion_span=.003, _at_rest=True,
           _drive_events=[], _planar_speed=lambda msg:0., _launch_start=None,
           _scalar_acc=0., _axis_acc=0., state="recognize")
    msg=NS(pose_gnss=NS(pos_x=637.,pos_y=-3.))
    for i in range(141):
        now=i*.05
        if i==10:
            car.state="navigate"
            car._launch_start=5.5
        vc=NS(gear=1)
        car._scalar_acc=5.309 if i==60 else 0.
        held=env["_startup_hold"](car,msg,vc,now,.05,.260 if i==60 else .004)
        if not held:
            if now<5.5 or vc.gear!=1:
                raise RuntimeError("过早松刹")
            break
        if vc.throttle!=0 or not 0<vc.brake<.1 or (i==60 and neutral and vc.gear!=0):
            raise RuntimeError("起步控制检查失败")
    else:
        raise RuntimeError("未进入渐松刹车阶段")
cmd=root/"start_v8.cmd"
launcher=r"""@echo off
setlocal
pushd "%~dp0"
set "PYEXE=%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
if not exist "%PYEXE%" set "PYEXE=python"
"%PYEXE%" -u "multi_mode_task_v8.py"
popd
pause
endlocal
"""
for dest,content in [(out,s),(cmd,launcher)]:
    if dest.exists() and dest.read_text(encoding="utf-8-sig")!=content:
        raise SystemExit("已有同名文件，请先改名保留 " + str(dest))
for dest,content in [(out,s),(cmd,launcher)]:
    if not dest.exists():
        with dest.open("x",encoding="utf-8",newline="\r\n") as f:
            f.write(content)
print("语法和开场逻辑自检通过。保留了 V7。停止旧版后双击",cmd)