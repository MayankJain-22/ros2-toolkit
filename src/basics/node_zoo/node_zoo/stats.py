"""Pure-Python rolling window statistics utilities."""


class RollingMean:
    """Maintain a fixed-size sliding window of numeric readings and compute their mean."""

    def __init__(self, window_size: int):
        """Initialize the rolling window with a positive maximum size."""
        if window_size <= 0:
            raise ValueError('window_size must be greater than 0')
        self.window_size = window_size
        self.values: list[float] = []

    def add(self, value: float) -> None:
        """Append a reading and evict the oldest value if the window is full."""
        self.values.append(float(value))
        if len(self.values) > self.window_size:
            self.values.pop(0)

    def mean(self) -> float:
        """Return the arithmetic mean of stored values, or 0.0 when empty."""
        if not self.values:
            return 0.0
        return sum(self.values) / len(self.values)

    def reset(self) -> None:
        """Clear all stored readings."""
        self.values.clear()
