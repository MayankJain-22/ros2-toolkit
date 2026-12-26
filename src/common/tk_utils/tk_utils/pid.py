class PID:
    """ROS-free PID controller with output clamping and integral anti-windup."""

    def __init__(
        self,
        kp: float,
        ki: float = 0.0,
        kd: float = 0.0,
        out_min: float | None = None,
        out_max: float | None = None,
        integral_limit: float | None = None,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.integral_limit = integral_limit

        self._integral = 0.0
        self._prev_error: float | None = None

    def reset(self) -> None:
        """Clear accumulated integral and previous error state."""
        self._integral = 0.0
        self._prev_error = None

    def update(self, error: float, dt: float) -> float:
        """Compute PID output for the given error and timestep dt (seconds)."""
        if dt <= 0.0:
            return 0.0

        # Proportional
        p_term = self.kp * error

        # Integral with anti-windup clamp
        self._integral += error * dt
        if self.integral_limit is not None:
            self._integral = max(
                -self.integral_limit, min(self._integral, self.integral_limit)
            )
        i_term = self.ki * self._integral

        # Derivative (zero on first call to avoid a startup spike)
        if self._prev_error is None:
            d_term = 0.0
        else:
            d_term = self.kd * (error - self._prev_error) / dt

        self._prev_error = error

        output = p_term + i_term + d_term

        if self.out_min is not None:
            output = max(self.out_min, output)
        if self.out_max is not None:
            output = min(self.out_max, output)

        return output
