class PID:
    def __init__(
        self,
        kp,
        ki,
        kd,
        dt,
        out_min=float("-inf"),
        out_max=float("inf"),
        derivative_filter_n=10.0,
        anti_windup=True,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.out_min = out_min
        self.out_max = out_max
        self.anti_windup = anti_windup
        self.integral = 0.0
        self.derivative = 0.0
        self.previous_measurement = None

        if kd > 0.0 and kp > 0.0:
            filter_time = kd / (kp * derivative_filter_n)
            self.filter_alpha = filter_time / (filter_time + dt)
        else:
            self.filter_alpha = 0.0

    def reset(self):
        self.integral = 0.0
        self.derivative = 0.0
        self.previous_measurement = None

    def update(self, setpoint, measurement):
        error = setpoint - measurement

        if self.previous_measurement is None:
            raw_derivative = 0.0
        else:
            raw_derivative = -(measurement - self.previous_measurement) / self.dt
        self.previous_measurement = measurement
        self.derivative = (
            self.filter_alpha * self.derivative
            + (1.0 - self.filter_alpha) * raw_derivative
        )

        proportional = self.kp * error
        derivative_term = self.kd * self.derivative
        candidate = self.integral + self.ki * error * self.dt

        unsaturated = proportional + candidate + derivative_term
        output = min(max(unsaturated, self.out_min), self.out_max)

        if self.anti_windup:
            pushing_further = (unsaturated > self.out_max and error > 0.0) or (
                unsaturated < self.out_min and error < 0.0
            )
            if not pushing_further:
                self.integral = candidate
        else:
            self.integral = candidate

        return output
