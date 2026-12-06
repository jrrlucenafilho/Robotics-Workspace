"""PID simples com anti-windup e limite de saída."""

from .geometry import clamp


class PID:
    def __init__(self, kp=0.0, ki=0.0, kd=0.0,
                 output_limit=None, integral_limit=None, deadband=0.0):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.output_limit = output_limit
        self.integral_limit = integral_limit
        self.deadband = float(deadband)
        self.integral = 0.0
        self.previous_error = None

    def reset(self):
        self.integral = 0.0
        self.previous_error = None

    def update(self, error, dt):
        if dt <= 0.0:
            return 0.0

        if abs(error) < self.deadband:
            error = 0.0

        self.integral += error * dt
        if self.integral_limit is not None:
            self.integral = clamp(self.integral,
                                  -self.integral_limit,
                                  self.integral_limit)

        if self.previous_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.previous_error) / dt
        self.previous_error = error

        output = (self.kp * error
                  + self.ki * self.integral
                  + self.kd * derivative)

        if self.output_limit is not None:
            output = clamp(output, -self.output_limit, self.output_limit)
        return output
