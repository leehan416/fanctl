#!/usr/bin/env python3
"""
fanctld — Apple Silicon smart fan control daemon
智能风扇温控守护进程：功耗前馈 + PI 反馈（抗饱和）+ 趋势阻尼 + 稳态自学习。

Control strategy 控制策略:
  Feedforward 前馈: time-averaged system power (≈ heat output) maps to a baseline
    RPM, scaled per profile — fans react to load before temperature moves.
  PI feedback 反馈: proportional + integral on (temp - target), with back-calculation
    anti-windup covering BOTH the output clamp and the slew-rate limiter.
  Trend damping 趋势阻尼: pushes back only while temperature is actively rising.
  Learning 自学习: at steady state the integral's standing bias migrates into the
    feedforward gain (per profile, persisted).

Security 安全:
  * executables live in a root-owned directory; ownership is verified before use
  * status/history/command files live under a root-owned runtime dir, never /tmp
  * command channel is a root:admin 0770 directory + strict verb whitelist
  * all writes use O_NOFOLLOW

Fail-safe 失效保护:
  * hardware state is reconciled to system control at startup
  * every exit path restores system fan control
  * a separate boot-time restore daemon covers SIGKILL / panic / power loss
"""
import json
import os
import re
import signal
import stat
import subprocess
import sys
import time

LIBEXEC = "/usr/local/libexec/fanctl"
RUNDIR = "/usr/local/var/fanctl"
SMCFAN = LIBEXEC + "/smcfan"
MACMON = next((p for p in (LIBEXEC + "/macmon", "/opt/homebrew/bin/macmon")
               if os.path.exists(p)), LIBEXEC + "/macmon")
LOG = "/var/log/fanctl.log"
STATUS = RUNDIR + "/status.json"
CMD = RUNDIR + "/cmd/cmd"
HISTORY = RUNDIR + "/history.jsonl"
MODEL = RUNDIR + "/model.json"
IOREG = "/usr/sbin/ioreg"
PMSET = "/usr/bin/pmset"

HIST_KEEP = 2400            # 修剪后保留的样本数（约 2 小时 @3s）
HIST_TRIM_AT = 4800
# TEMP(trace): 模型预测控制调参用的分析记录。收集到足够数据、确认权重与背光/充电/合盖行为后删除
#              （连同 append_trace、read_clamshell 及其调用点，搜索 "TEMP(trace)"）。
TRACE_DIR = RUNDIR + "/trace"
TRACE_DAYS = 7
FAN_MIN_DEFAULT = 2000.0    # 探测失败时的保守回退值
FAN_MAX_DEFAULT = 7000.0

KI_BASE = 6.0
WRITE_BAND = 75.0
POWER_HOLD = 60.0           # 功耗读数失效时沿用上一有效值的时长（秒）
FF_GAIN_MIN = 60.0
FF_GAIN_MAX = 200.0
FF_GAIN_DEFAULT = 110.0
LEARN_RATE = 0.02
# 前馈平衡转速映射：单一线性增益在高功耗段必然外推过冲——整机瓦数里屏幕/外设/
# 电源损耗不进散热片、且占比随功率变化，62W 时线性外推的基线甚至超过满转。
# 改为按功率锚点学习"守住目标所需的平衡转速"：锚点间插值、末端顺斜率延伸；
# 每档独立（目标温度不同，平衡转速不可共用），锚点初值取自该档原线性增益，
# 稳态自学习逐锚点修正。
FF_KNOTS_W = (10.0, 20.0, 35.0, 55.0, 80.0)
FF_DELTA_MAX = 12000.0
# 前馈永不吃满执行器：给 PI 反馈留出下调权威。前馈一旦饱和越过满转，积分必须
# 先攒出数百转的负差才碰得到实际输出，振荡负载下永远攒不齐——表现为"温度已经
# 压住、风扇仍钉在满转"。
FF_HEADROOM = 600.0
# 扩展低转速区间（低于厂商标称最低转速，含完全停转）。
# 2026-09-19 实测（M4 Pro 14"，F0Mn 标称 2317）：固件并不强制该下限——
#   写 1300 → 实际 1300；写 1800 → 1800（精确跟随）
#   写 800 / 1000 → 均稳在 ~1050（风扇物理最低转速）
#   写 0 → 两扇完全停转，轻载下温度不升反降
# 因此 0 与 spin_floor 之间是死区：指令落在其中必须吸附到两端之一，
# 否则风扇会在"停转/起转"之间反复抖动。进出低转区带迟滞，温度一回升立即退出。
LOW_SPIN_FRAC = 0.45        # 物理最低转速估计 ≈ 标称最低 × 0.45（本机 2317→1042，实测 ~1050）
LOW_SPIN_ABS = 700.0        # 估计值的绝对下限，防某些机型标称值过低
LOW_MARGIN_ON = 5.0         # 温度低于「目标−此值」才允许进入低转区
LOW_MARGIN_OFF = 0.0        # 温度回升到「目标−此值」立即退出（迟滞）
LOW_TEMP_ALPHA = 0.2        # 低转区判定所用温度的平滑系数（每拍）：滤掉单拍尖峰，真升温数拍内即跟上
LOW_START_TICKS = 3         # 停转中需连续 N 拍要求转动才起转；真升温会退出低转区，不受此限
LOW_POWER_MAX = 30.0        # 功耗高于此值不进低转区，留足散热余量
RELEASE_HOLD = 24           # 连续 N 拍低温才交还系统（~72s）
BATT_POLL = 30
MODE_REASSERT = 20          # 每 N 拍回读一次 SMC 模式，防止被外部复位
# SMC 保护态防护：过于频繁的访问（例如守护进程崩溃循环、或与第三方风扇工具争抢）
# 会把 AppleSMC 顶进保护状态——读数全 0、写入报错，停止访问数十秒后自愈。
# 检测到即退避，指数增长，期间只做低频探活，绝不继续敲打。
SMC_BACKOFF_BASE = 20.0
SMC_BACKOFF_MAX = 180.0
# 睡眠唤醒：macOS 在唤醒时收回风扇控制权（F0Md 归 0 且短时拒绝用户写入）。
# 这是正常过渡而非故障——检测到时间跳变即判定唤醒，礼让一段时间再接管。
WAKE_GAP = 120.0            # 相邻控制拍间隔超过此值即视为刚从睡眠恢复
WAKE_GRACE = 45.0           # 唤醒后让系统自行稳定的等待时间
LOCK_ESCALATE = 600.0       # 持续这么久仍拿不到控制权，才升级为"需要重启"

# 调速性格：quiet 有噪音天花板 / balanced 压住上升徐徐落温 / cool 尽快压下再回落保持
# 目标温度是 CPU 核心平均温度（macmon cpu_temp_avg），不是最热点：
#   M3 实测满载 100°C 仍保持全频，掌托此时也只有约 33°C，压到 50 多度只换来噪音。
#   cap_frac 按本机量程（2317–6800）折算：quiet≈4000 rpm（约 34 dBA，与系统自身高温时的转速相当），
#   eco≈4500 rpm（约 37 dBA），balanced≈5000 rpm：风扇散热导随转速递减收益，
#   满转比 5000 转在持续高负载下也只多压几度，换来的是明显更大的噪音。待用户数据积累后再按实测调整。
# mpc: 模型预测控制的代价权重。wt 温度超目标，wu 转速（pu 次方：2≈噪音，3≈风扇功耗），
#      wd 转速变化。静音档重 wu/wd，冷却档重 wt，省电档按风扇功耗（三次方）计。
PROFILES = {
    # ff_margin: 前馈的温度裕度——温度低于 (目标−裕度) 时前馈完全不发力，
    #            越接近目标越放开。避免"功耗高但温度压得住"时无谓地冲高转速。
    "quiet":    dict(target=80.0, kp=45.0,  ki=4.0, kd=200.0, up=(100.0, 200.0, 350.0),
                     down=100.0, spike=25.0, ff_scale=0.70, cap_frac=0.375, ff_margin=10.0,
                     mpc=dict(wt=4.0, wu=0.6, pu=2, wd=1.5)),
    "balanced": dict(target=75.0, kp=70.0,  ki=6.0, kd=300.0, up=(150.0, 300.0, 500.0),
                     down=120.0, spike=45.0, ff_scale=1.00, cap_frac=0.60, ff_margin=8.0,
                     mpc=dict(wt=6.0, wu=0.3, pu=2, wd=0.8)),
    "cool":     dict(target=65.0, kp=130.0, ki=8.0, kd=450.0, up=(300.0, 500.0, 800.0),
                     down=150.0, spike=60.0, ff_scale=1.25, cap_frac=1.00, ff_margin=5.0,
                     mpc=dict(wt=10.0, wu=0.1, pu=2, wd=0.4)),
    # eco: 电池省电档。目标温度高，轻载时基本不接管；突增预压制关闭，以温度反馈为主。
    "eco":      dict(target=85.0, kp=45.0,  ki=4.0, kd=200.0, up=(150.0, 300.0, 500.0),
                     down=150.0, spike=0.0,  ff_scale=0.50, cap_frac=0.49, ff_margin=8.0,
                     mpc=dict(wt=3.0, wu=0.15, pu=3, wd=1.0)),
}

state = {
    "manual": False, "rpm": 0.0, "written": 0.0, "integ": 0.0, "cool": 0,
    "override": None, "temp": 0.0, "power": 0.0, "act": 0, "err": None,
    "w_slow": 0.0, "w_ff": 0.0, "temps": [], "trend": 0.0, "last_temp": None,
    "profile": "balanced", "gains": {}, "model_dirty": False, "model_saved": 0.0,
    "fan_min": FAN_MIN_DEFAULT, "fan_max": FAN_MAX_DEFAULT, "fans": 0,
    "fan_mode_key": None,
    "ticks": 0, "hist_n": 0, "watts_good": None, "pm": None, "machine": None,
    "low_range": False, "in_low": False, "t_slow": None, "start_req": 0,
    # batt_ctl: 用户是否允许电池供电时继续调速；on_batt: 当前正以该方式运行；
    # ac_profile: 电池期间暂存的插电性格，插回电源时恢复（落盘的也始终是它）
    "batt_ctl": False, "on_batt": False, "ac_profile": None,
}
macmon_proc = None


# ---------------------------------------------------------------- 基础设施

def log(msg):
    try:
        if os.path.exists(LOG) and os.path.getsize(LOG) > 1 << 20:
            os.truncate(LOG, 0)
        with open(LOG, "a") as f:
            f.write("%s %s\n" % (time.strftime("%F %T"), msg))
    except OSError:
        pass


def write_file_safe(path, data, mode=0o644):
    """O_NOFOLLOW 写入，绝不跟随符号链接（防 root 写被投毒的路径）。"""
    flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW
    fd = os.open(path, flags, mode)
    try:
        os.fchmod(fd, mode)
        os.write(fd, data.encode())
    finally:
        os.close(fd)


def append_file_safe(path, data, mode=0o644):
    flags = os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_NOFOLLOW
    fd = os.open(path, flags, mode)
    try:
        os.write(fd, data.encode())
    finally:
        os.close(fd)


def verify_executable(path):
    """执行前校验：必须是 root 拥有的普通文件，且不可被非 root 写。"""
    try:
        st = os.lstat(path)
    except OSError:
        return "missing: " + path
    if not stat.S_ISREG(st.st_mode):
        return "not a regular file: " + path
    if st.st_uid != 0:
        return "not owned by root: " + path
    if st.st_mode & (stat.S_IWGRP | stat.S_IWOTH):
        return "group/world writable: " + path
    d = os.path.dirname(path)
    try:
        dst = os.lstat(d)
    except OSError:
        return "missing dir: " + d
    if dst.st_uid != 0 or dst.st_mode & (stat.S_IWGRP | stat.S_IWOTH):
        return "insecure directory: " + d
    return None


# ---------------------------------------------------------------- SMC 访问

def smcfan(*args):
    try:
        return subprocess.run([SMCFAN, *args], capture_output=True, text=True, timeout=10)
    except Exception as e:
        log("smcfan error: %s" % e)
        return None


def probe_fans():
    """读取本机风扇数量与转速量程（机型自适应，替代硬编码）。"""
    r = smcfan("probe")
    if not r or r.returncode != 0:
        return False
    mode_key = re.search(r"fan0\b[^\n]*\bmode_key=(F0(?:Md|md))\b", r.stdout)
    if not mode_key:
        return False
    state["fan_mode_key"] = mode_key.group(1)
    m = re.search(r"fans=(\d+)", r.stdout)
    state["fans"] = int(m.group(1)) if m else 0
    lo = re.search(r"min=([0-9.]+)", r.stdout)
    hi = re.search(r"max=([0-9.]+)", r.stdout)
    if lo and hi and float(hi.group(1)) > float(lo.group(1)) > 0:
        state["fan_min"] = float(lo.group(1))
        state["fan_max"] = float(hi.group(1))
    return state["fans"] > 0


def read_fan_field(key):
    r = smcfan("get", key)
    if r and r.returncode == 0:
        m = re.search(r"value=([0-9.]+)", r.stdout)
        if m:
            return float(m.group(1))
    return None


def smc_manual_mode():
    v = read_fan_field(state["fan_mode_key"])
    return None if v is None else int(v) == 1


def set_auto(reason=""):
    smcfan("auto")
    if state["manual"]:
        log("released to system control %s" % reason)
    state.update(manual=False, rpm=0.0, written=0.0, integ=0.0, cool=0,
                 trend=0.0, last_temp=None)


def smc_backoff(reason):
    """写入失败退避。持续失败常见两类：①睡眠唤醒后 SMC 短时锁定风扇键（写入返回 -126）；
    ②模式键短时间被高频翻转（如服务反复重启，每次重启=交还+接管各写一次）触发
    SMC 保护态（模式读出 3）。均无法由软件立即解除：前者稍候自动恢复，后者多为一两分钟
    内自愈、持续过久需重启整机；期间仍继续温度监控。（2026-08-08 实证：整机两天未睡眠、
    温度 52-55°C 时段照样出现 F0Md=3，与唤醒无关、与温度高低无关，与重启频率强相关）"""
    n = state["smc_fails"] = state.get("smc_fails", 0) + 1
    wait = min(SMC_BACKOFF_BASE * (2 ** (n - 1)), SMC_BACKOFF_MAX)
    state["smc_until"] = time.time() + wait
    if state.get("smc_first_fail") is None:
        state["smc_first_fail"] = time.time()
    stuck = time.time() - state["smc_first_fail"]
    mode = read_fan_field(state["fan_mode_key"])
    # 分级：刚开始拿不到控制权多半是唤醒/系统临时接管，属正常；持续十分钟才算真故障
    state["err"] = ("fan_control_locked" if stuck > LOCK_ESCALATE
                    else "fan_control_yield")
    if n <= 3 or n % 20 == 0:
        log("fan write rejected (%s), %s=%s, backing off %.0fs (fail #%d, stuck %.0fmin)"
            % (reason, state["fan_mode_key"], mode, wait, n, stuck / 60))


def smc_ok():
    return time.time() >= state.get("smc_until", 0.0)


def write_rpm(rpm):
    if not smc_ok():
        return False
    r = smcfan("set", str(int(rpm)))
    if r and r.returncode == 3:              # 系统接管（模式非 0/1）：不与之争抢
        n = state["smc_fails"] = state.get("smc_fails", 0) + 1
        if state.get("smc_first_fail") is None:
            state["smc_first_fail"] = time.time()
        state["smc_until"] = time.time() + min(SMC_BACKOFF_BASE * n, SMC_BACKOFF_MAX)
        state["err"] = ("fan_control_locked"
                        if time.time() - state["smc_first_fail"] > LOCK_ESCALATE
                        else "fan_control_yield")
        if n <= 2 or n % 20 == 0:
            log("system holds fan control (%s=%s) — standing by"
                % (state["fan_mode_key"], read_fan_field(state["fan_mode_key"])))
        return False
    if r and r.returncode == 0:
        state["written"] = rpm
        state["manual"] = True
        state["smc_fails"] = 0
        state["smc_first_fail"] = None
        state["err"] = None
        return True
    smc_backoff("write %d rpm" % rpm)
    return False


# ---------------------------------------------------------------- 传感器

CHARGE_HEAT_FRACTION = 0.1   # 充电功率中最终留在机内变成热的比例（转换损耗），其余存进电池


def parse_battery_power(out):
    """解析 ioreg AppleSmartBattery 文本 → (整机输入功率 W, 充电功率 W)。
    Amperage 与 SystemPowerIn 均为有符号数，负值以 64 位补码打印成大整数
    （电池供电时 SystemPowerIn 会出现几毫瓦的负值，不解码就成了 1.8e16 W）。
    放电时整机功耗 = 适配器输入 + 放电功率（纯电池供电时前者为 0）。"""
    def signed(v):
        v = int(v)
        return v - (1 << 64) if v >= 1 << 63 else v
    m = re.search(r'"SystemPowerIn"\s*=\s*(\d+)', out)
    sys_in = max(0, signed(m.group(1))) / 1000.0 if m else None
    ma = re.search(r'"Amperage"\s*=\s*(\d+)', out)
    mv = re.search(r'"Voltage"\s*=\s*(\d+)', out)
    charge = 0.0
    if ma and mv:
        amp = signed(ma.group(1))
        if amp > 50:                     # >50mA 才算在充电（滤噪声）
            charge = amp * int(mv.group(1)) / 1e6
        elif amp < 0:
            sys_in = (sys_in or 0.0) - amp * int(mv.group(1)) / 1e6
    return sys_in, charge


def read_power_watts():
    """温控口径功耗：整机输入减去充电功率的入库部分。
    SystemPowerIn 是适配器输入，含电池充电功率——那部分能量存进电池并不发热，
    快充时高达 30W+，若按原值喂前馈会把充电当发热拉转速（2026-08-08 实锤：
    插回电源后前馈被 62W 读数顶到满转，其中 ~32W 是充电）。"""
    try:
        out = subprocess.run([IOREG, "-rn", "AppleSmartBattery"],
                             capture_output=True, text=True, timeout=10).stdout
        sys_in, charge = parse_battery_power(out)
        state["charge_w"] = charge
        if sys_in and sys_in > 0:
            w = max(0.0, sys_in - charge * (1.0 - CHARGE_HEAT_FRACTION))
            state["watts_good"] = (w, time.time())
            return w
    except Exception:
        pass
    held = state["watts_good"]          # 遥测间歇失效：短时间沿用上次有效值
    if held and time.time() - held[1] < POWER_HOLD:
        return held[0]
    return None


def on_ac_power():
    try:
        out = subprocess.run([PMSET, "-g", "batt"], capture_output=True,
                             text=True, timeout=10).stdout
        return "AC Power" in out
    except Exception:
        return True                      # 判定失败按插电处理，宁多转不少转


# ---------------------------------------------------------------- 热模型（两节点）
#
# 芯片温度跟着功耗秒级跳变，散热片才是慢变量，所以分两层：
#     芯片   T  = Ts + rj·P                         rj: 芯片→散热片热阻 [°C/W]
#     散热片 cap·dTs/dt = P − (k0 + k1·r)·(Ts − tamb)   r = 转速/1000
#     P = macmon sys_power − kb·背光电流(mA)          屏幕的电在屏幕里散掉，不进散热片
# 合盖（clamshell）时内屏背光电流为 0，扣除项自动归零。
# 参数在线拟合：最近约 2 小时样本上最小化 PM_H 步（30 秒）开环预测误差。
# 只有预测明显好于"温度不变"基线时才信任模型、启用模型预测控制，否则沿用 PI。

PM_KEYS = ("rj", "cap", "k0", "k1", "tamb", "kb")
PM_LO = dict(rj=0.0, cap=30.0, k0=0.02, k1=0.0, tamb=10.0, kb=0.0)
PM_HI = dict(rj=2.0, cap=2000.0, k0=2.0, k1=1.0, tamb=45.0, kb=1.5)
PM_BUF = 2400             # 拟合窗口（样本数，约 2 小时 @3s）
PM_MIN = 200              # 至少这么多样本才拟合（约 10 分钟）
PM_REFIT = 200            # 每 N 个新样本重拟一次
PM_H = 10                 # 预测步数（30 秒 @3s）
PM_STRIDE = 4             # 预测起点间隔，控制拟合耗时
PM_GAP = 10.0             # 相邻样本间隔超过此值视为断档，跨断档的窗口不用
PM_TRUST = 0.8            # 模型误差 < 基线误差 × 此值 才启用模型预测控制
PM_TRUST_N = 150          # 且风扇转过的预测窗口至少这么多（约 30 分钟），几十个窗口偶然达标不算
PM_OBS = 0.3              # 观测器校正增益：用实测芯片温度修正散热片温度估计
PM_W_MAX = 300.0          # 高于此值的 sys_power 视为读数故障（实测出现过 5516 W）
BACKLIGHT_EVERY = 10      # 每 N 拍读一次背光电流
PM_KB_SPAN = 1.0          # 窗口内背光电流变化至少这么多 mA 才拟合背光系数


def machine_id():
    try:
        return subprocess.run(["/usr/sbin/sysctl", "-n", "hw.model"],
                              capture_output=True, text=True, timeout=5).stdout.strip()
    except Exception:
        return "unknown"


# 机型先验（C/100, k0, k1）：模型拟合的起点，数据会逐步覆盖它
MACHINE_PRIORS = {
    "Mac16,8":  (2.0, 0.21, 0.10),   # MacBook Pro 14" M4 Pro（本机实测辨识）
    "Mac16,7":  (2.0, 0.21, 0.10),   # MacBook Pro 14" M4 Pro/Max
    "Mac16,6":  (2.0, 0.21, 0.10),   # MacBook Pro 14" M4 Max
    "Mac16,5":  (2.4, 0.26, 0.12),   # MacBook Pro 16" M4 Max
    "Mac16,1":  (1.6, 0.18, 0.09),   # MacBook Pro 14" M4
    "Mac15,3":  (0.42, 0.73, 0.064), # MacBook Pro 14" M3（本机实测，两节点模型拟合）
    "Mac15,7":  (2.0, 0.21, 0.10),   # MacBook Pro 14" M3 Pro/Max
    "Mac15,9":  (2.4, 0.26, 0.12),   # MacBook Pro 16" M3 Max
    "Mac14,5":  (2.0, 0.21, 0.10),   # MacBook Pro 14" M2 Pro/Max
    "Mac14,6":  (2.4, 0.26, 0.12),   # MacBook Pro 16" M2 Pro/Max
    "MacBookPro18,3": (2.0, 0.21, 0.10),   # 14" M1 Pro/Max
    "MacBookPro18,1": (2.4, 0.26, 0.12),   # 16" M1 Pro/Max
    "Mac14,12": (2.6, 0.30, 0.14),   # Mac mini M2 Pro
    "Mac16,11": (2.6, 0.30, 0.14),   # Mac mini M4 Pro
}
TM_PRIOR_GENERIC = (2.0, 0.15, 0.08)


def machine_prior():
    """本机先验：优先查表，未知机型按风扇数与量程推算（风扇越多/转速越高散热越强）。"""
    mid = state.get("machine") or machine_id()
    if mid in MACHINE_PRIORS:
        return MACHINE_PRIORS[mid]
    cap, k0, k1 = TM_PRIOR_GENERIC
    scale = max(1.0, state.get("fans", 1)) * (state.get("fan_max", 7000.0) / 7826.0)
    return (cap, k0 * scale, k1 * scale)


def pm_default():
    cap, k0, k1 = machine_prior()
    return dict(rj=0.6, cap=cap * 100.0, k0=k0, k1=k1, tamb=30.0, kb=0.4)


def pm_init():
    return {"par": pm_default(), "buf": [], "since_fit": 0, "trusted": False,
            "rmse": None, "base": None, "ts": None}


def pm_heat(w, backlight_ma, par):
    return max(0.0, w - par["kb"] * backlight_ma)


def pm_step(ts, heat, r, dt, par):
    """散热片温度前进 dt 秒（显式欧拉，dt 大于时间常数时分小步，防数值发散）。"""
    tau = par["cap"] / max(par["k0"] + par["k1"] * r, 1e-3)
    n = max(1, int(dt / (tau * 0.5)) + 1)
    h = dt / n
    for _ in range(n):
        ts += h / par["cap"] * (heat - (par["k0"] + par["k1"] * r) * (ts - par["tamb"]))
    return ts


def pm_errors(buf, par, horizon=PM_H, stride=PM_STRIDE, spinning=False):
    """返回 (模型预测均方误差, "温度不变"基线均方误差, 窗口数)。
    buf 元素: (dt, 芯片温度, 功耗W, 转速/1000, 背光mA)。spinning: 只算风扇转过的窗口。"""
    se = sb = 0.0
    n = 0
    for k in range(0, len(buf) - horizon, stride):
        if any(buf[j][0] > PM_GAP for j in range(k + 1, k + horizon + 1)):
            continue
        if spinning and not any(buf[j][3] > 0 for j in range(k, k + horizon + 1)):
            continue
        heat0 = pm_heat(buf[k][2], buf[k][4], par)
        ts = buf[k][1] - par["rj"] * heat0
        for j in range(k, k + horizon):
            ts = pm_step(ts, pm_heat(buf[j][2], buf[j][4], par), buf[j][3], buf[j + 1][0], par)
        tk = buf[k + horizon]
        pred = ts + par["rj"] * pm_heat(tk[2], tk[4], par)
        se += (pred - tk[1]) ** 2
        sb += (buf[k][1] - tk[1]) ** 2
        n += 1
    return (se / n, sb / n, n) if n else (None, None, 0)


def nelder_mead(fn, x0, step=0.1, iters=250):
    """无导数最小化（标准 Nelder–Mead），x 在 [0,1]^d 归一化空间内。"""
    d = len(x0)
    clamp = lambda x: [min(1.0, max(0.0, v)) for v in x]
    pts = [clamp(x0)] + [clamp([x0[j] + (step if j == i else 0.0) for j in range(d)])
                         for i in range(d)]
    vals = [fn(p) for p in pts]
    for _ in range(iters):
        order = sorted(range(d + 1), key=lambda i: vals[i])
        pts = [pts[i] for i in order]
        vals = [vals[i] for i in order]
        cen = [sum(p[j] for p in pts[:-1]) / d for j in range(d)]
        refl = clamp([cen[j] + (cen[j] - pts[-1][j]) for j in range(d)])
        fr = fn(refl)
        if fr < vals[0]:
            exp = clamp([cen[j] + 2 * (cen[j] - pts[-1][j]) for j in range(d)])
            fe = fn(exp)
            pts[-1], vals[-1] = (exp, fe) if fe < fr else (refl, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = refl, fr
        else:
            con = clamp([cen[j] + 0.5 * (pts[-1][j] - cen[j]) for j in range(d)])
            fc = fn(con)
            if fc < vals[-1]:
                pts[-1], vals[-1] = con, fc
            else:
                for i in range(1, d + 1):
                    pts[i] = clamp([pts[0][j] + 0.5 * (pts[i][j] - pts[0][j]) for j in range(d)])
                    vals[i] = fn(pts[i])
    i = min(range(d + 1), key=lambda i: vals[i])
    return pts[i], vals[i]


def pm_fit():
    """在缓冲区上重拟参数；预测明显优于基线才标记可信。"""
    pm = state["pm"]
    buf = pm["buf"]
    if len(buf) < PM_MIN:
        return
    # 亮度没变过时背光系数不可辨识：它只会当成常数偏置漂到边界，此时钉回默认值不拟
    bls = [s[4] for s in buf]
    keys = [k for k in PM_KEYS if k != "kb" or max(bls) - min(bls) >= PM_KB_SPAN]
    fixed = dict(pm["par"])
    if "kb" not in keys:
        fixed["kb"] = pm_default()["kb"]
    to_x = lambda par: [(par[k] - PM_LO[k]) / (PM_HI[k] - PM_LO[k]) for k in keys]
    to_par = lambda x: dict(fixed, **{k: PM_LO[k] + x[i] * (PM_HI[k] - PM_LO[k])
                                      for i, k in enumerate(keys)})
    prior = to_x(pm_default())

    def cost(x):
        mse, _, n = pm_errors(buf, to_par(x))
        if not n:
            return 1e9
        # 弱先验：数据说不清的方向（如背光系数在亮度不变时）停在先验附近
        return mse + 0.05 * sum((a - b) ** 2 for a, b in zip(x, prior))

    # 同时从当前值和先验出发：只从当前值出发时，一段无激励数据（整夜停转待机）会把参数推到边界，
    # 单纯形贴着边界塌缩后再也出不来
    x = min((nelder_mead(cost, x0) for x0 in (to_x(pm["par"]), prior)), key=lambda r: r[1])[0]
    par = to_par(x)
    mse, base, n = pm_errors(buf, par)
    if not n:
        return
    rmse, brmse = mse ** 0.5, base ** 0.5
    # 可信只看风扇转过的窗口：整夜停转待机的数据里没有风扇效果的信息，
    # 在那上面预测得好不代表负载来时选得对转速
    smse, sbase, sn = pm_errors(buf, par, spinning=True)
    trusted = sn >= PM_TRUST_N and smse < sbase * PM_TRUST ** 2
    pm.update(par=par, rmse=rmse, base=brmse)
    if trusted != pm["trusted"] or state["ticks"] % 1200 < PM_REFIT:
        log("plant model: %s rmse=%.2f base=%.2f n=%d spinning=%d %s" % (
            " ".join("%s=%.3g" % (k, par[k]) for k in PM_KEYS), rmse, brmse, n, sn,
            "trusted" if trusted else "not trusted"))
    pm["trusted"] = trusted
    state["model_dirty"] = True
    save_model()              # 暂停/自定义模式下 control_tick 不走到保存点，这里补上


def pm_observe(temp, w, rpm, dt):
    """记一条样本并更新散热片温度估计（预测 + 用实测芯片温度校正）。"""
    pm = state["pm"]
    par = pm["par"]
    r = rpm / 1000.0
    bl = state.get("backlight_ma", 0.0)
    pm["buf"].append((dt, temp, w, r, bl))
    del pm["buf"][:-PM_BUF]
    heat = pm_heat(w, bl, par)
    if pm["ts"] is None or dt > PM_GAP:
        pm["ts"] = temp - par["rj"] * heat
    else:
        pm["ts"] = pm_step(pm["ts"], heat, r, dt, par)
        pm["ts"] += PM_OBS * (temp - (pm["ts"] + par["rj"] * heat))
    pm["since_fit"] += 1
    if pm["since_fit"] >= PM_REFIT:
        pm["since_fit"] = 0
        pm_fit()


def pm_dissipation(temp, rpm, w):
    """当前散热功率（W）；模型不可信时返回 None。"""
    pm = state["pm"]
    if not pm["trusted"] or not temp:
        return None
    par = pm["par"]
    ts = temp - par["rj"] * pm_heat(w, state.get("backlight_ma", 0.0), par)
    return max(0.0, (par["k0"] + par["k1"] * rpm / 1000.0) * (ts - par["tamb"]))


def mpc_rpm(p, w, floor, ceil, dt):
    """模型预测控制：在 [floor, ceil] 内找一个保持 PM_H×2 步的转速，使
    温度超目标惩罚 + 转速（噪音/能耗）惩罚 + 转速变化惩罚 之和最小。各档权重见 PROFILES["mpc"]。"""
    pm = state["pm"]
    par = pm["par"]
    m = p["mpc"]
    heat = pm_heat(w, state.get("backlight_ma", 0.0), par)
    sf = spin_floor()
    # 变化惩罚按「可调区间」内的变化计：0 与起转门限之间是硬跳变（停/起转），
    # 不是可以平滑的变速。若按全量计，停转要付 (门限)² 的代价，冷机时风扇会永远卡在门限上。
    u0 = max(state["rpm"], sf)
    cands = [0.0] if floor <= 0 else []
    u = max(floor, sf)
    while u < ceil:
        cands.append(u)
        u += 100.0
    cands.append(ceil)
    best = None
    for u in cands:
        ts, cost = pm["ts"], 0.0
        for _ in range(PM_H * 2):
            ts = pm_step(ts, heat, u / 1000.0, dt, par)
            e = ts + par["rj"] * heat - p["target"]
            cost += m["wt"] * e * e if e > 0 else 0.0
        cost = (cost / (PM_H * 2) + m["wu"] * (u / 1000.0) ** m["pu"]
                + m["wd"] * ((max(u, sf) - u0) / 1000.0) ** 2)
        if best is None or cost < best[0]:
            best = (cost, u)
    return best[1]


def read_backlight_ma():
    """内屏背光电流（mA）。合盖/熄屏时为 0；读不到按 0 处理（不扣）。"""
    try:
        out = subprocess.run([IOREG, "-r", "-c", "AppleARMBacklight"],
                             capture_output=True, text=True, timeout=5).stdout
        m = re.search(r'"BrightnessMicroAmps"\s*=\s*\{[^}]*"value"\s*=\s*(\d+)', out)
        return int(m.group(1)) / 1000.0 if m else 0.0
    except Exception:
        return 0.0


def spin_floor():
    """风扇能维持旋转的最低转速估计；低于它只能是 0（停转）。"""
    return max(LOW_SPIN_ABS, state["fan_min"] * LOW_SPIN_FRAC)


def prof():
    return PROFILES[state["profile"]]


def ff_gain():
    return state["gains"].get(state["profile"], FF_GAIN_DEFAULT)


def ff_map():
    """当前档的平衡转速映射（各锚点相对 fan_min 的 Δrpm，未乘 ff_scale）。
    惰性初始化自该档线性增益，保证升级瞬间行为与旧版一致。"""
    maps = state.setdefault("ffmap", {})
    m = maps.get(state["profile"])
    if not m:
        g = ff_gain()
        m = [max(0.0, (w - 8.0) * g) for w in FF_KNOTS_W]
        maps[state["profile"]] = m
    return m


def ff_delta(w):
    """插值求功耗 w 的前馈 Δrpm：低于首锚按比例缩，超出末锚顺末段斜率延伸。"""
    m = ff_map()
    ks = FF_KNOTS_W
    if w <= 8.0:
        return 0.0
    if w <= ks[0]:
        return m[0] * (w - 8.0) / (ks[0] - 8.0)
    for i in range(len(ks) - 1):
        if w <= ks[i + 1]:
            f = (w - ks[i]) / (ks[i + 1] - ks[i])
            return m[i] + (m[i + 1] - m[i]) * f
    slope = (m[-1] - m[-2]) / (ks[-1] - ks[-2])
    return m[-1] + (w - ks[-1]) * slope


def ff_learn(w, corr):
    """把 corr（rpm，ff_scale 口径）按插值权重迁进相邻锚点，并保持映射单调不减。"""
    m = ff_map()
    ks = FF_KNOTS_W
    d = corr / max(prof()["ff_scale"], 0.1)
    if w <= ks[0]:
        m[0] += d
    elif w >= ks[-1]:
        m[-1] += d
    else:
        for i in range(len(ks) - 1):
            if w <= ks[i + 1]:
                f = (w - ks[i]) / (ks[i + 1] - ks[i])
                # 权重平方和归一：让 w 处的插值恰好移动 d（保积分回代的指令连续）
                norm = (1.0 - f) ** 2 + f ** 2
                m[i] += d * (1.0 - f) / norm
                m[i + 1] += d * f / norm
                break
    for i in range(len(m)):
        m[i] = max(0.0, min(FF_DELTA_MAX, m[i]))
    # 单调投影（更高功耗不可能需要更低的平衡转速）须顺着学习方向做：
    # 下修时只把下方锚点往下带、上修时只把上方锚点往上带——反向钳位会抵消学习
    if corr < 0:
        for i in range(len(m) - 2, -1, -1):
            m[i] = min(m[i], m[i + 1])
    else:
        for i in range(1, len(m)):
            m[i] = max(m[i], m[i - 1])


def load_model():
    if state["pm"] is None:
        state["pm"] = pm_init()
    try:
        with open(MODEL) as f:
            m = json.load(f)
    except (OSError, ValueError):
        return
    if m.get("machine") and m["machine"] != state["machine"]:
        log("machine changed (%s → %s) — relearning thermal model"
            % (m["machine"], state["machine"]))
        return
    pl = m.get("plant")
    if isinstance(pl, dict) and isinstance(pl.get("par"), dict):
        try:
            par = {k: min(PM_HI[k], max(PM_LO[k], float(pl["par"][k]))) for k in PM_KEYS}
            state["pm"]["par"] = par    # 只作拟合起点；可信与否须由本次运行的数据重新证明
        except (KeyError, TypeError, ValueError):
            pass
    gains = m.get("gains")
    if isinstance(gains, dict):          # 每档独立增益（目标温度不同，不可共用）
        for k, v in gains.items():
            if k in PROFILES:
                state["gains"][k] = max(FF_GAIN_MIN, min(FF_GAIN_MAX, float(v)))
    ffmap = m.get("ffmap")
    if isinstance(ffmap, dict):          # 平衡转速映射（v2.6+），逐档校验后载入
        for k, v in ffmap.items():
            if (k in PROFILES and isinstance(v, list) and len(v) == len(FF_KNOTS_W)
                    and all(isinstance(x, (int, float)) for x in v)):
                state.setdefault("ffmap", {})[k] = [
                    max(0.0, min(FF_DELTA_MAX, float(x))) for x in v]
    elif isinstance(m.get("ff_gain"), (int, float)):   # v1.9 及更早的单值格式
        g = max(FF_GAIN_MIN, min(FF_GAIN_MAX, float(m["ff_gain"])))
        state["gains"]["balanced"] = g
    if m.get("profile") in PROFILES:
        state["profile"] = m["profile"]
    if isinstance(m.get("low_range"), bool):
        state["low_range"] = m["low_range"]
    if isinstance(m.get("batt_ctl"), bool):
        state["batt_ctl"] = m["batt_ctl"]
    log("model loaded: profile=%s gains=%s" % (state["profile"], state["gains"]))


def save_model(force=False):
    now = time.time()
    if not force and (not state["model_dirty"] or now - state["model_saved"] < 300):
        return
    try:
        os.makedirs(RUNDIR, exist_ok=True)
        write_file_safe(MODEL, json.dumps({
            "gains": {k: round(v, 2) for k, v in state["gains"].items()},
            "ffmap": {k: [round(x, 1) for x in v]
                      for k, v in state.get("ffmap", {}).items()},
            "profile": state["ac_profile"] or state["profile"],
            "updated": now, "machine": state["machine"],
            "low_range": state["low_range"], "batt_ctl": state["batt_ctl"],
            "plant": {"par": {k: round(v, 4) for k, v in state["pm"]["par"].items()},
                      "trusted": state["pm"]["trusted"]}}))
        state["model_dirty"] = False
        state["model_saved"] = now
    except OSError:
        pass


# ---------------------------------------------------------------- IPC

def write_status(mode):
    append_history(mode)
    if mode != "battery":
        append_trace(mode)               # TEMP(trace): 数据确认后删除
    live = mode != "battery"             # 电池模式不采样：温度/功耗置空，UI 显示 —
    try:
        payload = {
            "mode": mode,
            "temp": round(state["temp"], 1) if live else None,
            "power": round(state["power"], 1) if live else None,
            "rpm": int(state["rpm"]) if state["manual"] else None,
            "act": state["act"] if state["act"] > 0 else None,
            "profile": state["profile"],
            "fanMin": int(state["fan_min"]), "fanMax": int(state["fan_max"]),
            "lowRange": state["low_range"], "inLow": state["in_low"],
            "battCtl": state["batt_ctl"],
            "spinFloor": int(spin_floor()),
            "fans": state["fans"], "err": state["err"],
            # UI 用它把功耗折合成"守住当前目标温度所需的转速"，两线才可直接比较
            "ffGain": round(ff_gain() * prof()["ff_scale"], 1),
            "target": prof()["target"],
            "tmSamples": len(state["pm"]["buf"]), "tmNeed": PM_MIN,
            "tmLearned": state["pm"]["trusted"],
            "ctl": state.get("ctl"),
            "machine": state["machine"],
            # 正在充电时报充电功率（W），UI 加 ⚡ 标注；不充为 null
            "chargeW": (round(state["charge_w"], 1)
                        if live and state.get("charge_w", 0.0) > 1.0 else None),
            # rj 让 UI 把芯片温度换算成散热片温度再算散热功率
            "thermal": ({k: round(state["pm"]["par"][k], 4) for k in PM_KEYS}
                        if state["pm"]["trusted"] else None),
            "diss": (round(d, 1) if (d := pm_dissipation(state["temp"], state["act"],
                                                         state["power"])) else None),
            "ts": time.time(),
        }
        write_file_safe(STATUS + ".tmp", json.dumps(payload))
        os.replace(STATUS + ".tmp", STATUS)
    except OSError:
        pass


def append_history(mode):
    if mode == "battery":                 # 电池模式不采样
        return
    try:
        append_file_safe(HISTORY, json.dumps({
            "ts": round(time.time(), 1), "temp": round(state["temp"], 1),
            "rpm": state["act"] if state["act"] > 0 else None,
            "w": round(state["power"], 1),
            "mode": mode, "pf": state["profile"]}) + "\n")
        state["hist_n"] += 1
        if state["hist_n"] >= 400:
            state["hist_n"] = 0
            with open(HISTORY) as f:
                lines = f.readlines()
            if len(lines) > HIST_TRIM_AT:
                write_file_safe(HISTORY, "".join(lines[-HIST_KEEP:]))
    except OSError:
        pass


# TEMP(trace): 数据确认后删除
def append_trace(mode):
    """每拍一行，按天分文件，保留 TRACE_DAYS 天。字段尽量用原始读数，方便事后重放。"""
    try:
        day = time.strftime("%Y-%m-%d")
        if state.get("trace_day") != day:
            os.makedirs(TRACE_DIR, mode=0o755, exist_ok=True)
            for name in os.listdir(TRACE_DIR):
                if name.endswith(".jsonl") and name[:10] < time.strftime(
                        "%Y-%m-%d", time.localtime(time.time() - TRACE_DAYS * 86400)):
                    os.unlink(os.path.join(TRACE_DIR, name))
            state["trace_day"] = day
        pm = state["pm"]
        append_file_safe(os.path.join(TRACE_DIR, day + ".jsonl"), json.dumps({
            "ts": round(time.time(), 1), "mode": mode, "pf": state["profile"],
            "ctl": state.get("ctl"), "temp": round(state["temp"], 2),
            "w": round(state["power"], 2),                      # 控制实际使用的功耗
            "sys_w": state.get("sys_w_raw"),                   # macmon 原始值（含故障值）
            "io_w": state.get("io_w"),                         # ioreg 适配器读数
            "charge_w": round(state.get("charge_w", 0.0), 2),
            "bl_ma": state.get("backlight_ma"), "lid": state.get("clamshell"),
            "act": state["act"], "cmd": round(state["rpm"]), "manual": state["manual"],
            "batt": state["on_batt"], "in_low": state["in_low"],
            "ts_hat": round(pm["ts"], 2) if pm["ts"] is not None else None,
            "trusted": pm["trusted"]}) + "\n")
    except OSError:
        pass


# TEMP(trace): 数据确认后删除
def read_clamshell():
    """合盖状态（True=合上）；读不到返回 None。用于核对合盖时背光电流是否为 0。"""
    try:
        out = subprocess.run([IOREG, "-r", "-k", "AppleClamshellState", "-d", "1"],
                             capture_output=True, text=True, timeout=5).stdout
        m = re.search(r'"AppleClamshellState"\s*=\s*(Yes|No)', out)
        return (m.group(1) == "Yes") if m else None
    except Exception:
        return None


def read_command():
    """消费命令文件。目录权限限定为 root:admin 0770；动词仍走严格白名单。
    合法: pause | resume | max | set <rpm> | profile <name> | target <c> | resetmodel
          | lowrange on/off | battery on/off"""
    try:
        with open(CMD) as f:
            verb = f.read(64).strip()
        os.unlink(CMD)
    except OSError:
        return None
    if verb in ("pause", "resume", "max", "resetmodel",
                "lowrange on", "lowrange off", "battery on", "battery off"):
        return verb
    if verb.startswith("profile ") and verb.split()[1] in PROFILES:
        return verb
    if re.fullmatch(r"set \d{1,5}", verb) or re.fullmatch(r"target \d{2}", verb):
        return verb
    return None


# ---------------------------------------------------------------- 控制

def handle_command():
    verb = read_command()
    if verb is None:
        return
    if verb == "pause":
        state["override"] = "pause"
        set_auto("(paused by user)")
    elif verb == "resume":
        state["override"] = None
        log("override cleared, smart control resumed")
    elif verb.startswith("lowrange "):
        state["low_range"] = verb.endswith(" on")
        state["in_low"] = False
        state["model_dirty"] = True
        save_model(force=True)
        log("extended low range -> %s" % ("on" if state["low_range"] else "off"))
    elif verb.startswith("battery "):
        state["batt_ctl"] = verb.endswith(" on")    # 性格切换由主循环 switch_battery 负责
        state["model_dirty"] = True
        save_model(force=True)
        log("battery control -> %s" % ("on" if state["batt_ctl"] else "off"))
    elif verb == "resetmodel":
        state["gains"] = {}
        state["ffmap"] = {}
        state["pm"] = pm_init()
        state["integ"] = 0.0
        state["model_dirty"] = True
        save_model(force=True)
        log("learned model reset")
    elif verb.startswith("profile "):
        state["profile"] = verb.split()[1]
        state["override"] = None         # 选性格即进入智能调速
        state.update(integ=0.0, trend=0.0, last_temp=None, temps=[], cool=0)
        state["model_dirty"] = True
        save_model(force=True)
        log("profile -> %s (smart control active)" % state["profile"])
    elif verb.startswith("target "):
        t = float(verb.split()[1])
        if 40.0 <= t <= 80.0:
            PROFILES[state["profile"]]["target"] = t
            state["integ"] = 0.0
            log("target -> %.0f°C (profile %s)" % (t, state["profile"]))
    else:                                # max / set <rpm> → 手动定速
        rpm = state["fan_max"] if verb == "max" else float(verb.split()[1])
        lo = 0.0 if state["low_range"] else state["fan_min"]
        rpm = max(lo, min(state["fan_max"], rpm))
        if state["low_range"] and 0 < rpm < spin_floor():      # 死区吸附
            rpm = 0.0 if rpm < spin_floor() * 0.6 else spin_floor()
        state["override"] = "custom"
        state["rpm"] = rpm
        # 手动定速期间控制器状态清零，避免切回智能档时残留积分瞬间顶满
        state.update(integ=0.0, trend=0.0, last_temp=None, temps=[], cool=0)
        write_rpm(rpm)
        log("override: manual %d rpm" % rpm)


def switch_battery(on):
    """进入/离开电池省电调速：切到 eco 并暂存插电性格，离开时恢复。"""
    stop_macmon()                        # 采样间隔不同，下一轮重启
    if on:
        state["ac_profile"], state["profile"] = state["profile"], "eco"
    else:
        state["profile"], state["ac_profile"] = state["ac_profile"], None
    if state["override"] == "custom":    # 定速不跨电源切换；用户的"交还系统"则保留
        state["override"] = None
    state.update(on_batt=on, integ=0.0, trend=0.0, last_temp=None, temps=[], cool=0)
    log("battery saver %s (profile=%s)" % ("on" if on else "off", state["profile"]))


def control_tick(temp, sys_w=None):
    state["ticks"] += 1
    state["temp"] = temp
    slow = temp if state["t_slow"] is None else state["t_slow"]
    state["t_slow"] = slow + LOW_TEMP_ALPHA * (temp - slow)
    now_ts = time.time()
    gap = now_ts - state.get("last_tick", now_ts)
    state["last_tick"] = now_ts
    if gap > WAKE_GAP:                       # 睡眠唤醒：不与系统抢，先礼让
        log("wake detected (gap %.0fs) — yielding fan control for %.0fs" % (gap, WAKE_GRACE))
        state.update(smc_until=now_ts + WAKE_GRACE, smc_fails=0, smc_first_fail=None,
                     err=None, manual=False, rpm=0.0, written=0.0, integ=0.0,
                     trend=0.0, last_temp=None, cool=0)
        write_status("waking")
        return
    if not smc_ok():                     # 退避期：不写 SMC，但温度监控照常
        state["act"] = 0
        state["power"] = read_power_watts() or 0.0
        # 唤醒礼让也借用 smc_until 计时，但那不是故障（smc_fails 已清零）
        write_status("degraded" if state.get("smc_fails") else "waking")
        return
    watts = read_power_watts()           # 同时刷新充电功率；macmon 不可用时的回退
    state["io_w"], state["sys_w_raw"] = watts, sys_w     # TEMP(trace): 数据确认后删除
    if sys_w is not None:                # macmon 每拍实测，ioreg 约一分钟才更新一次
        # 偶发单拍尖峰（实测 120 W、200 W、5516 W）：取最近三拍中位数
        if 0 < sys_w < PM_W_MAX:
            state["w_raw"] = (state.get("w_raw", []) + [sys_w])[-3:]
        if state.get("w_raw"):
            watts = sorted(state["w_raw"])[len(state["w_raw"]) // 2]
    state["power"] = watts or 0.0
    act = read_fan_field("F0Ac")
    state["act"] = int(act) if act else 0
    if state["ticks"] % BACKLIGHT_EVERY == 1:
        state["backlight_ma"] = read_backlight_ma()
        state["clamshell"] = read_clamshell()            # TEMP(trace): 数据确认后删除
    if watts:
        pm_observe(temp, watts, state["act"], gap)


    handle_command()

    if state["override"] == "pause":
        write_status("paused")
        return

    if state["override"] == "custom":
        if abs(state["written"] - state["rpm"]) >= 1 or state["ticks"] % MODE_REASSERT == 0:
            write_rpm(state["rpm"])      # 周期性重申，抵抗睡眠唤醒/外部复位
        write_status("custom")
        return

    fan_min, fan_max = state["fan_min"], state["fan_max"]
    p = prof()

    if not state["manual"]:
        # 开启低转区时必须始终接管：系统调度的下限就是标称最低转速（本机 2317），
        # 交还系统等于放弃低转/停转能力——而低转区的价值恰恰全在低温时段。
        if temp >= p["target"] - 2.0 or state["low_range"]:
            cur = read_fan_field("F0Ac") or fan_min
            state["rpm"] = max(cur, 0.0 if state["low_range"] else fan_min)
            state.update(integ=0.0, cool=0, trend=0.0, last_temp=temp)
            write_rpm(state["rpm"])
            log("temp=%.1f engage from %d rpm" % (temp, state["rpm"]))
        write_status("manual" if state["manual"] else "auto")
        return

    # 智能调速期间周期性校验 SMC 仍在手动档（睡眠唤醒后可能被复位）
    if state["ticks"] % MODE_REASSERT == 0 and smc_manual_mode() is False:
        log("SMC reverted to auto (system) — re-engaging on next cycle")
        state.update(manual=False, rpm=0.0, written=0.0, integ=0.0, trend=0.0, last_temp=None)
        write_status("auto")
        return

    err = temp - p["target"]
    state["integ"] = max(-1500.0, min(fan_max - fan_min, state["integ"] + p["ki"] * err))

    # 趋势阻尼：只对"温度正在上升"发力，升势止住即退出
    d = temp - (state["last_temp"] if state["last_temp"] is not None else temp)
    state["last_temp"] = temp
    state["trend"] = state["trend"] * 0.5 + d * 0.5
    damp = p["kd"] * max(0.0, state["trend"])

    # 功耗突增预压制 + 前馈区间均值（发热量按时间积分口径）
    w = watts or 0.0
    if state["w_slow"] <= 0:
        state["w_slow"] = w
    if state["w_ff"] <= 0:
        state["w_ff"] = w
    dw = w - state["w_slow"]
    spike = min(1000.0, max(0.0, dw - 3.0) * p["spike"]) if dw > 3.0 else 0.0
    state["w_slow"] = state["w_slow"] * 0.90 + w * 0.10
    state["w_ff"] = state["w_ff"] * 0.85 + w * 0.15

    # 前馈需求调制：整机功耗里有相当部分（屏幕/外设/充电损耗）并不进散热片，
    # 纯按瓦数拉转速会系统性过冲。温度距目标越远、且没有上升趋势，前馈越收敛；
    # 逼近目标或正在爬升时才完全放开——"压得住就不必吼"。
    margin = p["ff_margin"]
    demand = (temp - (p["target"] - margin)) / margin
    if state["trend"] > 0.05:                 # 正在明显爬升：提前放开，保留预判能力
        demand += min(0.5, state["trend"] * 4.0)
    demand = max(0.0, min(1.0, demand))
    state["ff_demand"] = demand
    # 低转区判定：温度有足够富余、功耗不高时，才把下限放到 0。
    # 用平滑温度而非瞬时值：核心温度单拍就能跳数度，按瞬时值或其趋势判定会让风扇反复起停。
    # 迟滞：进入要 target−5，到 target 才退出，避免在阈值附近反复停转/起转。
    floor = fan_min
    if state["low_range"]:
        margin = LOW_MARGIN_OFF if state["in_low"] else LOW_MARGIN_ON
        if state["t_slow"] < p["target"] - margin and (watts or 0.0) < LOW_POWER_MAX:
            floor = 0.0
            state["in_low"] = True
        else:
            state["in_low"] = False
    else:
        state["in_low"] = False

    # 前馈基线随下限一起下移，否则 PI 需要攒出 2000+ 转的负差才够得着低转区
    ff_full = fan_min + ff_delta(state["w_ff"]) * p["ff_scale"]
    ff = floor + (ff_full - fan_min) * demand
    ff = min(ff, fan_max - FF_HEADROOM)   # 结构性保险：前馈永不吃满，PI 始终有下调权威

    # 稳态自学习：把积分携带的常差迁进平衡转速映射的相邻锚点（精确回代，指令连续）。
    # 注：前馈加了 HEADROOM 上限后，高功耗段转速不再钉满转，"未饱和"门禁得以满足，
    # 高功率锚点从此真正可学——旧版正因满转饱和，高功耗段的增益从未被修正过。
    state["temps"] = (state["temps"] + [temp])[-8:]
    if (len(state["temps"]) == 8 and max(state["temps"]) - min(state["temps"]) < 0.8
            and fan_min + 60 < state["rpm"] < fan_max - 60 and state["w_ff"] > 10
            and demand > 0.8):
        corr = LEARN_RATE * state["integ"]
        if abs(corr) > 0.5:
            ff_learn(state["w_ff"], corr)
            state["integ"] -= corr
            state["model_dirty"] = True
    save_model()

    ceil = fan_min + (fan_max - fan_min) * p["cap_frac"]
    if state["pm"]["trusted"] and state["pm"]["ts"] is not None:
        state["ctl"] = "mpc"
        state["integ"] = 0.0             # 切回 PI 时从零开始，不带旧积分
        cmd_raw = mpc_rpm(p, w, floor, ceil, max(1.0, min(gap, PM_GAP)))
    else:
        state["ctl"] = "pi"
        cmd_raw = ff + spike + damp + p["kp"] * err + state["integ"]

    # 抗饱和反算：输出钳位与斜率限幅都是饱和环节，两者都要泄积分
    if cmd_raw > ceil:
        state["integ"] -= 0.06 * (cmd_raw - ceil)
    elif cmd_raw < floor:
        state["integ"] += 0.06 * (floor - cmd_raw)
    cmd = max(floor, min(ceil, cmd_raw))

    rate_up = p["up"][2] if err > 15 else p["up"][1] if err > 5 else p["up"][0]
    # 降速斜率随"温度低于目标的富余量"放宽：温度已经压得很低还维持高转速纯属噪音，
    # 但仍保持缓坡（最多 2.5 倍），不出现突然的转速跳水。
    slack = max(0.0, (p["target"] - temp - 3.0) / 5.0)
    rate_down = p["down"] * (1.0 + min(1.5, slack))
    stopped = state["rpm"] <= 0
    raw_delta = cmd - state["rpm"]
    delta = max(-rate_down, min(rate_up, raw_delta))
    if raw_delta != delta:
        state["integ"] -= 0.06 * (raw_delta - delta)
    state["rpm"] += delta

    # 死区处理：0 与起转门限之间风扇无法稳定运行。停转与起转本身就是阶跃，
    # 对其做斜率限制没有物理意义（且会让转速卡在死区中段被反复弹回），因此直接跳变。
    sf = spin_floor()
    want_spin = floor > 0 or cmd > sf * 0.6
    state["start_req"] = state["start_req"] + 1 if stopped and want_spin else 0
    if not want_spin or (stopped and floor <= 0 and state["start_req"] < LOW_START_TICKS):
        state["rpm"] = 0.0              # 指令要求停转 → 立即停（斜率限制对停转无意义）
    elif 0 < state["rpm"] < sf:
        # 死区不可驻留：无论指令从哪一侧带进来，风扇都跑不了这个转速，
        # 一律抬到可维持的最低转速（起转本身也是阶跃）。
        state["rpm"] = sf

    # 交还系统：温度足够低、且已降到最低档（避免高转速时误判交还造成温度反弹）。
    # 低转区内不交还——此时保持低转/停转正是用户要的效果，交还只会被系统拉回标称最低转速。
    if (not state["in_low"] and not state["low_range"]
            and temp < p["target"] - 9.0 and state["rpm"] <= fan_min + 100):
        state["cool"] += 1
        if state["cool"] >= RELEASE_HOLD:
            set_auto("(temp=%.1f stable)" % temp)
            write_status("auto")
            return
    else:
        state["cool"] = 0

    if abs(state["rpm"] - state["written"]) >= WRITE_BAND:
        write_rpm(state["rpm"])
        log("temp=%.1f w=%.0f %s ff=%d(d%.2f) integ=%+d rpm=%d" %
            (temp, w, state["ctl"], ff, demand, state["integ"], state["rpm"]))
    write_status("manual")


# ---------------------------------------------------------------- 生命周期

def start_macmon():
    global macmon_proc
    interval = "6000" if state["on_batt"] else "3000"    # 电池下减半采样，省电
    macmon_proc = subprocess.Popen([MACMON, "pipe", "-i", interval],
                                   stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                   text=True)


def stop_macmon():
    global macmon_proc
    if macmon_proc:
        macmon_proc.kill()
        macmon_proc = None


def bail(signum, frame):
    stop_macmon()
    save_model(force=True)
    set_auto("(signal %d)" % signum)
    log("fanctld stopped by signal %d" % signum)
    sys.exit(0)


def preflight():
    """启动自检：可执行体归属校验 + 风扇探测 + 硬件状态对账。"""
    for path in (SMCFAN, MACMON):
        problem = verify_executable(path)
        if problem:
            log("FATAL preflight: %s" % problem)
            state["err"] = problem
            write_status("error")
            return False
    if not probe_fans():
        r = smcfan("probe")
        if r and "fans=" in (r.stdout or "") and "actual=0" in r.stdout:
            log("SMC appears wedged at startup — waiting 45s for it to recover")
            time.sleep(45)
            probe_fans()
    if state["fans"] <= 0:
        log("FATAL: no controllable fans on this machine")
        state["err"] = "no controllable fans"
        write_status("error")
        return False
    # 对账：无论上个实例留下什么状态，先把硬件交还系统，从干净起点开始
    smcfan("auto")
    state.update(manual=False, rpm=0.0, written=0.0)
    log("preflight ok: fans=%d range=%d~%d rpm" %
        (state["fans"], state["fan_min"], state["fan_max"]))
    return True


def main():
    signal.signal(signal.SIGTERM, bail)
    signal.signal(signal.SIGINT, bail)
    state["machine"] = machine_id()
    state["pm"] = pm_init()
    load_model()
    if not preflight():
        time.sleep(60)                   # 让 launchd 的 KeepAlive 慢速重试而非狂刷
        sys.exit(1)
    log("fanctld started (profile=%s target=%.0f)" % (state["profile"], prof()["target"]))
    try:
        while True:
            ac = on_ac_power()
            batt = not ac and state["batt_ctl"]
            if batt != state["on_batt"]:
                switch_battery(batt)
            if not ac and not batt:
                stop_macmon()
                if state["manual"]:
                    set_auto("(on battery)")
                state["override"] = None
                handle_command()         # 电池期间也消费命令，避免插电瞬间批量生效
                if state["batt_ctl"]:    # 刚被打开：立即进入省电调速
                    continue
                write_status("battery")
                time.sleep(BATT_POLL)
                continue
            if macmon_proc is None or macmon_proc.poll() is not None:
                start_macmon()
            line = macmon_proc.stdout.readline()
            if not line:
                stop_macmon()
                time.sleep(3)
                continue
            try:
                mj = json.loads(line)
                temp = mj["temp"]["cpu_temp_avg"]
                sys_w = mj.get("sys_power")
            except (ValueError, KeyError, TypeError):
                continue
            if temp and temp > 1:
                try:
                    control_tick(temp, sys_w if isinstance(sys_w, (int, float)) else None)
                    state["tick_errors"] = 0
                except Exception as e:          # 单拍异常不应导致风扇失控
                    state["tick_errors"] = state.get("tick_errors", 0) + 1
                    log("control_tick error (%d): %r" % (state["tick_errors"], e))
                    if state["tick_errors"] >= 20:
                        log("too many consecutive errors — exiting for launchd restart")
                        raise
    finally:
        stop_macmon()
        save_model(force=True)
        set_auto("(daemon exit)")
        log("fanctld stopped")


if __name__ == "__main__":
    main()
