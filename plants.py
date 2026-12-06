import math
from collections import deque


class ThermalPlant:
    def __init__(self, gain, time_constant, delay, dt, ambient, initial_input=0.0, initial_output=None):
        self.gain = gain
        self.time_constant = time_constant
        self.delay = delay
        self.dt = dt
        self.ambient = ambient
        self.alpha = math.exp(-dt / time_constant)
        self.delay_steps = int(round(delay / dt))
        self.buffer = deque([initial_input] * self.delay_steps)
        if initial_output is None:
            self.output = ambient + gain * initial_input
        else:
            self.output = initial_output

    def step(self, control_input):
        self.buffer.append(control_input)
        delayed = self.buffer.popleft()
        target = self.ambient + self.gain * delayed
        self.output = self.alpha * self.output + (1.0 - self.alpha) * target
        return self.output
