# PID controller simulation

A PID controller implemented from scratch in Python and tested on a simulated oven (heater power in, temperature out). The project compares three tuning methods, shows how the controller reacts to a disturbance, and shows what integrator windup does when the actuator is saturated.

Only numpy and matplotlib are used. There is no control library, so every part of the controller can be read in `pid_sim/controller.py`.

## Plant model

An oven is described well by a first order system with a dead time:

$$\tau \, \dot{y}(t) = -\big(y(t) - y_{amb}\big) + K\,u(t - L)$$

| Symbol | Meaning | Value |
| --- | --- | --- |
| K | Gain, degC per percent heater power | 2.5 |
| tau | Time constant | 60 s |
| L | Dead time | 8 s |
| y_amb | Ambient temperature | 20 degC |
| u | Heater power, limited to 0 to 100 percent | |

The model is discretized exactly for the step size `dt = 0.5 s`:

$$y_{k+1} = e^{-dt/\tau}\, y_k + \big(1 - e^{-dt/\tau}\big)\big(y_{amb} + K\,u_{k-L/dt}\big)$$

The dead time is implemented as a queue of 16 samples. The target of 120 degC needs a steady heater power of (120 - 20) / 2.5 = 40 percent.

## Controller

`pid_sim/controller.py` contains a parallel form PID controller with these properties:

- Output limits (the heater cannot go below 0 or above 100 percent).
- Anti-windup by conditional integration: the integral part is not updated while the output is saturated and the error would push it further into saturation.
- The derivative acts on the measurement, not on the error. A change of the setpoint therefore does not cause a spike in the output.
- The derivative is filtered with a first order low pass with time constant `Td / N` and `N = 10`, so measurement noise is not amplified without limit.

## Tuning methods

| Method | Rule | Kp | Ki | Kd |
| --- | --- | --- | --- | --- |
| Ziegler-Nichols (reaction curve) | Kp = 1.2 tau / (K L), Ti = 2 L, Td = 0.5 L | 3.6 | 0.225 | 14.4 |
| SIMC PI | Kp = tau / (K (tc + L)), Ti = min(tau, 4 (tc + L)), tc = L | 1.5 | 0.025 | 0 |
| Optimized PID | Pattern search over Kp, Ti, Td minimizing ITAE, with a penalty for overshoot above 5 percent | 1.69 | 0.0535 | 2.42 |

The pattern search in `pid_sim/tuning.py` multiplies each parameter by a factor above and below one, keeps the better value, and halves the step size when no change helps.

## Results

All results come from `run_pid_simulations.py` and are saved in `results/`.

### Step response, 20 to 120 degC

![Step response](results/step_response.png)

| Controller | Overshoot [%] | Rise time 10-90 % [s] | Settling time 2 % [s] | IAE | ITAE |
| --- | --- | --- | --- | --- | --- |
| Ziegler-Nichols PID | 3.7 | 24.5 | 69.0 | 2336 | 34432 |
| SIMC PI | 0.0 | 45.5 | 159.5 | 3146 | 116064 |
| Optimized PID | 0.1 | 27.5 | 50.0 | 2332 | 32467 |

The optimized controller settles fastest and has almost no overshoot. The SIMC PI controller is the most careful one and the slowest. The Ziegler-Nichols overshoot is small here because the heater is saturated at 100 percent during the first 25 seconds, which limits how hard the controller can act.

### Disturbance rejection

The oven runs at 120 degC in steady state. At 50 s the ambient temperature drops from 20 to 5 degC, which means the heater has to deliver 46 instead of 40 percent.

![Disturbance rejection](results/disturbance_rejection.png)

| Controller | Largest deviation [degC] | Time back within 1 degC [s] | IAE |
| --- | --- | --- | --- |
| Ziegler-Nichols PID | 2.08 | 17.5 | 35.8 |
| SIMC PI | 3.26 | 91.0 | 235.7 |
| Optimized PID | 2.86 | 48.5 | 112.2 |

For disturbances the more aggressive Ziegler-Nichols tuning with its derivative part is the best, but it shows a small oscillation afterwards. So the tuning that wins the step response is not the same as the one that wins the disturbance test.

### Integrator windup

The target is raised to 220 degC. The heater needs 80 percent in steady state, but during the approach it is at 100 percent for a long time. The Ziegler-Nichols PID gains are used in both runs.

![Windup](results/anti_windup.png)

| Variant | Overshoot [%] | Settling time 2 % [s] | IAE |
| --- | --- | --- | --- |
| With anti-windup | 0.6 | 101.0 | 8865 |
| Without anti-windup | 24.3 | 367.0 | 17423 |

Without anti-windup the integral part keeps growing while the heater is saturated. The temperature then overshoots to about 268 degC and the heater stays at full power until well after the setpoint is crossed.

## Project layout

```
pid_sim/
    controller.py         PID controller
    plants.py             Thermal plant with dead time
    simulation.py         Closed loop simulation
    metrics.py            Overshoot, rise time, settling time, IAE, ITAE
    tuning.py             Ziegler-Nichols, SIMC, pattern search
tests/
    test_pid.py           23 unit tests
run_pid_simulations.py    Creates all plots and tables in results/
results/
docs/
    pid-requirements.md   Requirements and the tests that check them
.github/workflows/
    ci.yml                Runs the tests on every push
```

## Run

```
pip install -r requirements-pid.txt
python3 -m unittest discover -s tests
python3 run_pid_simulations.py
```

The tests cover the controller (proportional and integral action, limits, anti-windup, no derivative kick, reset), the plant (steady state gain, time constant, dead time), the metric functions, the tuning rules, the pattern search, and closed loop behavior (setpoint reached, limits respected, disturbance rejected).

## Limits of the model

The simulation has no measurement noise and the plant model is exactly known to the tuning rules. On a real oven K, tau and L would have to be measured from a recorded step response first.

## Requirements and CI

`docs/pid-requirements.md` links every requirement to the tests that check it. The workflow in `.github/workflows/ci.yml` runs the tests on every push.
