"""两节点热模型拟合与模型预测控制的离线验证（合成数据，模型即真值）。"""
import sys, random, time, importlib.util
from pathlib import Path
spec = importlib.util.spec_from_file_location(
    "fanctld", Path(__file__).resolve().parents[1] / "daemon" / "fanctld.py")
f = importlib.util.module_from_spec(spec); sys.modules["fanctld"] = f
spec.loader.exec_module(f)
f.log = lambda message: None

TRUE = dict(rj=0.6, cap=150.0, k0=0.12, k1=0.20, tamb=28.0, kb=0.5)
DT = 3.0

ok = True
def check(name, cond, detail=""):
    global ok
    print("  %s %s %s" % ("PASS" if cond else "FAIL", name, detail))
    ok = ok and cond


def plant(ts, w, bl, rpm):
    """真值被控对象：返回 (新散热片温度, 实测芯片温度含噪声)。"""
    heat = max(0.0, w - TRUE["kb"] * bl)
    ts = f.pm_step(ts, heat, rpm / 1000.0, DT, TRUE)
    return ts, ts + TRUE["rj"] * heat + random.gauss(0, 1.0)


def load(i):
    """功耗剖面：轻载/重载交替，外加亮度变化（只改整机功耗，不改芯片发热）。"""
    w = 10.0 if (i // 150) % 2 == 0 else 32.0
    bl = 3.0 if (i // 400) % 2 == 0 else 12.0
    return w + TRUE["kb"] * bl, bl


def fresh(profile):
    f.state.update(machine="Mac15,3", fans=1, fan_min=2317.0, fan_max=6800.0,
                   profile=profile, manual=True, rpm=2317.0, written=2317.0,
                   integ=0.0, trend=0.0, last_temp=50.0, temp=50.0, cool=0, ticks=0,
                   low_range=False, in_low=False, t_slow=None, w_ff=10.0, w_slow=10.0,
                   gains={}, pm=f.pm_init(), override=None, temps=[], smc_fails=0,
                   smc_until=0, backlight_ma=0.0, start_req=0)
    f.state.pop("last_tick", None)


# ---- 1. 拟合：开环激励数据上找回参数，且判为可信
random.seed(1)
fresh("balanced")
ts, rpm = 50.0, 3000.0
for i in range(1200):
    if i % 40 == 0:
        rpm = random.choice([0.0, 1500.0, 2500.0, 3500.0, 4500.0, 6000.0])
    w, bl = load(i + random.randint(0, 80))
    ts, temp = plant(ts, w, bl, rpm)
    f.state["pm"]["buf"].append((DT, temp, w, rpm / 1000.0, bl))
t0 = time.time()
f.pm_fit()
fit_s = time.time() - t0
pm = f.state["pm"]
par = pm["par"]
check("fit is trusted", pm["trusted"], "rmse=%.2f base=%.2f" % (pm["rmse"], pm["base"]))
check("fit finishes in time", fit_s < 15.0, "%.1fs" % fit_s)
check("backlight coefficient recovered", abs(par["kb"] - TRUE["kb"]) < 0.2, "kb=%.2f" % par["kb"])
# k0 与 tamb 在噪声下可以互相抵偿（拆分不唯一），检查控制真正用到的量：稳态芯片温度
def steady(pr, heat, r):
    return pr["tamb"] + heat / (pr["k0"] + pr["k1"] * r) + pr["rj"] * heat
for heat in (10.0, 30.0):
    for r in (1.5, 3.0, 6.0):
        a, b = steady(par, heat, r), steady(TRUE, heat, r)
        if b > 95.0:       # 芯片在此之前就会自行降频，数据里不存在这一区间，不验外推
            continue
        check("steady temp %.0fW @%.1fk rpm within 3°C" % (heat, r), abs(a - b) < 3.0,
              "fit=%.1f true=%.1f" % (a, b))

# ---- 2. 闭环：模型预测控制 vs PI
f.write_rpm = lambda r: (f.state.__setitem__("written", r), f.state.__setitem__("manual", True), True)[-1]
f.write_status = lambda m: None
f.handle_command = lambda: None
f.save_model = lambda *a, **k: None
f.smc_manual_mode = lambda: True
f.read_backlight_ma = lambda: f.state["backlight_ma"]
f.pm_fit = lambda: None                   # 闭环段固定参数，分别跑可信/不可信两种


def closed_loop(profile, use_mpc, n=1200):
    random.seed(2)
    fresh(profile)
    if use_mpc:
        f.state["pm"].update(par=dict(TRUE), trusted=True)
    ts = 45.0
    clock = [1000.0]
    f.time.time = lambda: clock[0]
    temps, rpms = [], []
    for i in range(n):
        w, bl = load(i)
        f.state["backlight_ma"] = bl
        f.read_power_watts = lambda: None
        f.read_fan_field = lambda k: f.state["rpm"] if k == "F0Ac" else 1.0
        ts, temp = plant(ts, w, bl, f.state["rpm"])
        clock[0] += DT
        f.control_tick(temp, w)
        temps.append(ts + TRUE["rj"] * max(0.0, w - TRUE["kb"] * bl))
        rpms.append(f.state["rpm"])
    tgt = f.PROFILES[profile]["target"]
    over = sum(max(0.0, t - tgt) for t in temps) / n
    tv = sum(abs(a - b) for a, b in zip(rpms, rpms[1:])) / n
    return dict(over=over, tv=tv, mean_rpm=sum(rpms) / n, mean_t=sum(temps) / n,
                ctl=f.state.get("ctl"))

real_time = f.time.time
res = {(pf, m): closed_loop(pf, m) for pf in ("quiet", "balanced", "cool", "eco") for m in (False, True)}
f.time.time = real_time
for (pf, m), r in sorted(res.items()):
    print("    %-8s %-3s over=%.2f°C·tick  rpm-change/tick=%.0f  mean rpm=%.0f  mean T=%.1f" % (
        pf, "mpc" if m else "pi", r["over"], r["tv"], r["mean_rpm"], r["mean_t"]))
check("mpc path actually used", res[("balanced", True)]["ctl"] == "mpc")
for pf in ("quiet", "balanced", "cool", "eco"):
    pi, mpc = res[(pf, False)], res[(pf, True)]
    check("%s: mpc overshoot not worse than pi" % pf, mpc["over"] <= pi["over"] + 0.3,
          "%.2f vs %.2f" % (mpc["over"], pi["over"]))
check("cool runs cooler than quiet", res[("cool", True)]["mean_t"] < res[("quiet", True)]["mean_t"])
check("quiet changes speed less than cool", res[("quiet", True)]["tv"] < res[("cool", True)]["tv"])
check("eco spins slower than balanced", res[("eco", True)]["mean_rpm"] < res[("balanced", True)]["mean_rpm"])

# ---- 3. 低转区、远低于目标：转速惩罚应让风扇从起转门限停下，
#         而不是被「转速变化」惩罚卡在门限上（越过死区是硬跳变，不是可平滑的变速）
for pf in ("quiet", "balanced", "cool", "eco"):
    fresh(pf)
    f.state["pm"].update(par=dict(TRUE), trusted=True, ts=40.0)
    f.state["rpm"] = f.spin_floor()
    u = f.mpc_rpm(f.PROFILES[pf], 8.0, 0.0, 6800.0, DT)
    check("%s: cold fan at spin floor stops" % pf, u == 0.0, "chose %d" % u)

print("ALL PASS" if ok else "SOME FAILED")
sys.exit(0 if ok else 1)
