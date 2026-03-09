import time


class PIDController:
    INTEGRAL_LIMIT = 10.0
    ADAPTIVE_THRESHOLD = 4.0
    INTEGRAL_DECAY = 0.95

    def __init__(self, kp, ki, kd, output_limits=(0.0, 1.0), deadband=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min, self.output_max = output_limits
        self.deadband = deadband

        self._integral = 0.0
        self._previous_error = 0.0
        self._previous_time = None

    def compute(self, setpoint, current_value):
        current_time = time.time()

        if self._previous_time is None:
            self._initialize_state(current_time, setpoint, current_value)
            return 0.0

        dt = current_time - self._previous_time
        if dt <= 0.0:
            return self._clamp_output(0.5)

        error = self._calculate_error(setpoint, current_value)

        p_term = self.kp * error
        i_term = self._update_integral(error, dt)
        d_term = self._calculate_derivative(error, dt)

        pid_output = p_term + i_term + d_term

        self._update_state(error, current_time)

        return self._clamp_output(pid_output)

    def _initialize_state(self, current_time, setpoint, current_value):
        self._previous_time = current_time
        self._previous_error = setpoint - current_value

    def _calculate_error(self, setpoint, current_value):
        error = setpoint - current_value
        if abs(error) < self.deadband:
            return 0.0
        return error

    def _update_integral(self, error, dt):
        if abs(error) < self.ADAPTIVE_THRESHOLD:
            self._integral += error * dt
            self._integral = max(-self.INTEGRAL_LIMIT, min(self.INTEGRAL_LIMIT, self._integral))
        else:
            self._integral *= self.INTEGRAL_DECAY

        return self.ki * self._integral

    def _calculate_derivative(self, error, dt):
        derivative = (error - self._previous_error) / dt
        return self.kd * derivative

    def _update_state(self, error, current_time):
        self._previous_error = error
        self._previous_time = current_time

    def _clamp_output(self, output):
        return max(self.output_min, min(output, self.output_max))

    def reset(self):
        self._integral = 0.0
        self._previous_error = 0.0
        self._previous_time = None

    def set_gains(self, kp=None, ki=None, kd=None):
        if kp is not None:
            self.kp = kp
        if ki is not None:
            self.ki = ki
        if kd is not None:
            self.kd = kd
