import numpy as np


def run(controller, plant, setpoint, duration, disturbance=None):
    dt = plant.dt
    steps = int(round(duration / dt))
    t = np.arange(steps) * dt
    y = np.zeros(steps)
    u = np.zeros(steps)
    sp = np.zeros(steps)

    measurement = plant.output
    for k in range(steps):
        if disturbance is not None:
            plant.ambient = disturbance(t[k])
        sp[k] = setpoint(t[k])
        y[k] = measurement
        u[k] = controller.update(sp[k], measurement)
        measurement = plant.step(u[k])

    return {"t": t, "y": y, "u": u, "sp": sp}
