"""When a robot should broadcast its state. Pure logic, no ROS.

Every broadcast reaches every other robot, so the traffic grows with the square of the
fleet and dominates CPU. A moving robot must be tracked closely to be avoided; a parked,
charging or working one is where it was.
"""
MOVING_PERIOD = 0.05    # wall seconds between broadcasts while moving
STILL_PERIOD = 0.5      # while standing still


class Broadcaster:
    def __init__(self):
        self._last = float('-inf')
        self._shown = None

    def due(self, now: float, view, moving: bool) -> bool:
        """True if the robot should broadcast now: any change in what it is doing, or
        starting or stopping, goes out at once; otherwise often while moving and rarely while still."""
        shown = (view.state, view.current_task_id, view.queued_task_id, moving)
        period = MOVING_PERIOD if moving else STILL_PERIOD
        if shown == self._shown and now - self._last < period - 0.01:    # (timer jitter)
            return False
        self._last, self._shown = now, shown
        return True
