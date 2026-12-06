import numpy as np


def step_metrics(t, y, setpoint, start_value, band=0.02):
    step = setpoint - start_value
    normalized = (np.asarray(y) - start_value) / step
    t = np.asarray(t)

    overshoot = max(0.0, float(np.max(normalized)) - 1.0) * 100.0

    def first_crossing(level):
        indices = np.nonzero(normalized >= level)[0]
        return t[indices[0]] if len(indices) else float("nan")

    rise_time = first_crossing(0.9) - first_crossing(0.1)

    outside = np.nonzero(np.abs(normalized - 1.0) > band)[0]
    if len(outside) == 0:
        settling_time = 0.0
    elif outside[-1] == len(t) - 1:
        settling_time = float("nan")
    else:
        settling_time = float(t[outside[-1] + 1])

    error = np.abs(setpoint - np.asarray(y))
    dt = t[1] - t[0]
    iae = float(np.sum(error) * dt)
    itae = float(np.sum(t * error) * dt)

    return {
        "overshoot_percent": overshoot,
        "rise_time_s": float(rise_time),
        "settling_time_s": float(settling_time),
        "iae": iae,
        "itae": itae,
    }
