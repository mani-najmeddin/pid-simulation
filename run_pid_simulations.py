import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from pid_sim import PID, ThermalPlant, run, step_metrics, tuning

DT = 0.5
GAIN = 2.5
TIME_CONSTANT = 60.0
DELAY = 8.0
AMBIENT = 20.0
SETPOINT = 120.0
OUT_MIN = 0.0
OUT_MAX = 100.0
STEP_DURATION = 400.0

RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")

COLORS = {
    "Ziegler-Nichols PID": "#c0392b",
    "SIMC PI": "#1f6f8b",
    "Optimized PID": "#2e7d32",
}


def make_plant(initial_input=0.0, initial_output=None, ambient=AMBIENT):
    return ThermalPlant(
        GAIN, TIME_CONSTANT, DELAY, DT, ambient, initial_input, initial_output
    )


def make_pid(kp, ki, kd, anti_windup=True):
    return PID(kp, ki, kd, DT, OUT_MIN, OUT_MAX, anti_windup=anti_windup)


def step_cost(params):
    kp, ti, td = params
    controller = make_pid(kp, kp / ti, kp * td)
    result = run(controller, make_plant(), lambda t: SETPOINT, STEP_DURATION)
    m = step_metrics(result["t"], result["y"], SETPOINT, AMBIENT)
    return m["itae"] + 2000.0 * max(0.0, m["overshoot_percent"] - 5.0)


def design_controllers():
    zn = tuning.ziegler_nichols_reaction_curve(GAIN, DELAY, TIME_CONSTANT)
    simc = tuning.simc_pi(GAIN, DELAY, TIME_CONSTANT)

    start = [simc[0], TIME_CONSTANT, 4.0]
    best, _ = tuning.pattern_search(
        step_cost, start, lower=[0.05, 2.0, 0.01], upper=[20.0, 300.0, 30.0]
    )
    kp, ti, td = best
    optimized = (kp, kp / ti, kp * td)

    return {
        "Ziegler-Nichols PID": zn,
        "SIMC PI": simc,
        "Optimized PID": optimized,
    }


def write_csv(name, header, rows):
    path = os.path.join(RESULTS, name)
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def plot_step(results, gains):
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True,
                                   gridspec_kw={"height_ratios": [3, 1.6]})
    ref = next(iter(results.values()))
    ax1.axhline(SETPOINT, color="black", linewidth=1, linestyle="--", label="setpoint")
    ax1.axhspan(SETPOINT * 0.98, SETPOINT * 1.02, color="grey", alpha=0.12, lw=0)
    for name, r in results.items():
        ax1.plot(r["t"], r["y"], color=COLORS[name], linewidth=1.6, label=name)
        ax2.plot(r["t"], r["u"], color=COLORS[name], linewidth=1.4)
    ax1.set_ylabel("temperature [degC]")
    ax1.set_title("Step response of a thermal plant (20 to 120 degC)")
    ax1.legend(fontsize=8, loc="lower right")
    ax1.grid(alpha=0.3)
    ax2.set_ylabel("heater [%]")
    ax2.set_xlabel("time [s]")
    ax2.set_ylim(-5, 105)
    ax2.grid(alpha=0.3)
    ax1.set_xlim(ref["t"][0], ref["t"][-1])
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "step_response.png"), dpi=140)
    plt.close(fig)


def disturbance_scenario(gains):
    steady_input = (SETPOINT - AMBIENT) / GAIN
    duration = 300.0
    disturbance_time = 50.0
    cold_ambient = 5.0

    def ambient(t):
        return AMBIENT if t < disturbance_time else cold_ambient

    results = {}
    rows = []
    for name, (kp, ki, kd) in gains.items():
        controller = make_pid(kp, ki, kd)
        controller.integral = steady_input
        plant = make_plant(steady_input, SETPOINT)
        r = run(controller, plant, lambda t: SETPOINT, duration, disturbance=ambient)
        results[name] = r

        after = r["t"] >= disturbance_time
        deviation = np.abs(r["y"][after] - SETPOINT)
        max_dev = float(np.max(deviation))
        t_after = r["t"][after]
        outside = np.nonzero(deviation > 1.0)[0]
        recovery = float(t_after[outside[-1] + 1] - disturbance_time) if len(outside) else 0.0
        iae = float(np.sum(deviation) * DT)
        rows.append([name, round(max_dev, 2), round(recovery, 1), round(iae, 1)])

    write_csv("disturbance_metrics.csv",
              ["controller", "max_deviation_degC", "recovery_time_s", "iae"], rows)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True,
                                   gridspec_kw={"height_ratios": [3, 1.6]})
    ax1.axhline(SETPOINT, color="black", linewidth=1, linestyle="--", label="setpoint")
    for name, r in results.items():
        ax1.plot(r["t"], r["y"], color=COLORS[name], linewidth=1.6, label=name)
        ax2.plot(r["t"], r["u"], color=COLORS[name], linewidth=1.4)
    ax1.axvline(disturbance_time, color="grey", linestyle=":", linewidth=1.2)
    ax1.text(disturbance_time + 3, SETPOINT - 7, "ambient 20 to 5 degC", fontsize=8)
    ax1.set_ylim(SETPOINT - 10, SETPOINT + 6)
    ax1.set_ylabel("temperature [degC]")
    ax1.set_title("Disturbance rejection")
    ax1.legend(fontsize=8, loc="lower right")
    ax1.grid(alpha=0.3)
    ax2.set_ylabel("heater [%]")
    ax2.set_xlabel("time [s]")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "disturbance_rejection.png"), dpi=140)
    plt.close(fig)


def windup_scenario(gains):
    target = 220.0
    duration = 700.0
    kp, ki, kd = gains["Ziegler-Nichols PID"]
    results = {}
    rows = []
    for label, enabled in (("with anti-windup", True), ("without anti-windup", False)):
        controller = make_pid(kp, ki, kd, anti_windup=enabled)
        r = run(controller, make_plant(), lambda t: target, duration)
        results[label] = r
        m = step_metrics(r["t"], r["y"], target, AMBIENT)
        rows.append([label, round(m["overshoot_percent"], 1),
                     round(m["settling_time_s"], 1), round(m["iae"], 0)])

    write_csv("windup_metrics.csv",
              ["variant", "overshoot_percent", "settling_time_s", "iae"], rows)

    colors = {"with anti-windup": "#2e7d32", "without anti-windup": "#c0392b"}
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True,
                                   gridspec_kw={"height_ratios": [3, 1.6]})
    ax1.axhline(target, color="black", linewidth=1, linestyle="--", label="setpoint")
    for label, r in results.items():
        ax1.plot(r["t"], r["y"], color=colors[label], linewidth=1.6, label=label)
        ax2.plot(r["t"], r["u"], color=colors[label], linewidth=1.4)
    ax1.set_ylabel("temperature [degC]")
    ax1.set_title("Integrator windup with a saturated heater (20 to 220 degC)")
    ax1.legend(fontsize=8, loc="lower right")
    ax1.grid(alpha=0.3)
    ax2.set_ylabel("heater [%]")
    ax2.set_xlabel("time [s]")
    ax2.set_ylim(-5, 105)
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "anti_windup.png"), dpi=140)
    plt.close(fig)


def main():
    os.makedirs(RESULTS, exist_ok=True)
    gains = design_controllers()

    write_csv(
        "gains.csv",
        ["controller", "kp", "ki", "kd"],
        [[n, round(g[0], 4), round(g[1], 4), round(g[2], 4)] for n, g in gains.items()],
    )

    step_results = {}
    rows = []
    for name, (kp, ki, kd) in gains.items():
        controller = make_pid(kp, ki, kd)
        r = run(controller, make_plant(), lambda t: SETPOINT, STEP_DURATION)
        step_results[name] = r
        m = step_metrics(r["t"], r["y"], SETPOINT, AMBIENT)
        rows.append([
            name,
            round(m["overshoot_percent"], 1),
            round(m["rise_time_s"], 1),
            round(m["settling_time_s"], 1),
            round(m["iae"], 0),
            round(m["itae"], 0),
        ])

    write_csv(
        "step_metrics.csv",
        ["controller", "overshoot_percent", "rise_time_s", "settling_time_s", "iae", "itae"],
        rows,
    )

    plot_step(step_results, gains)
    disturbance_scenario(gains)
    windup_scenario(gains)

    for name in ("gains", "step_metrics", "disturbance_metrics", "windup_metrics"):
        print(name)
        with open(os.path.join(RESULTS, name + ".csv")) as f:
            print(f.read())


if __name__ == "__main__":
    main()
