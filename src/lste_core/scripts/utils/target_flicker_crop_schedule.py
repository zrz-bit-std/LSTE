"""Increase real crop inference cadence after repeated target dropouts."""


class TargetFlickerCropSchedule:
    def __init__(self, normal_interval=2.0, fast_interval=0.1,
                 flicker_threshold=3, reset_seconds=6.0):
        self.normal_interval = max(0.1, float(normal_interval))
        self.fast_interval = min(self.normal_interval, max(0.1, float(fast_interval)))
        self.flicker_threshold = max(1, int(flicker_threshold))
        self.reset_seconds = max(self.normal_interval, float(reset_seconds))
        self._reset(None)

    def _reset(self, task_key):
        self.task_key = task_key
        self.flicker_count = 0
        self.boosted = False
        self.was_detected = False
        self.last_detection = None
        self.detected_since = None
        self.last_search = float("-inf")

    @property
    def interval(self):
        return self.fast_interval if self.boosted else self.normal_interval

    def due(self, task_key, now):
        if (task_key != self.task_key
                or (self.last_detection is not None
                    and now - self.last_detection >= self.reset_seconds)):
            self._reset(task_key)
        return now - self.last_search >= self.interval

    def searched(self, now):
        self.last_search = now

    def observe(self, detected, now):
        if detected:
            if not self.was_detected:
                self.detected_since = now
            # Isolated old dropouts do not accumulate across stable tracking.
            if not self.boosted and now - self.detected_since >= self.reset_seconds:
                self.flicker_count = 0
            self.last_detection = now
        elif self.was_detected:
            # Count a seen -> missing transition once, not every empty frame.
            self.flicker_count += 1
            self.boosted = self.flicker_count >= self.flicker_threshold
            self.detected_since = None
        self.was_detected = bool(detected)
        # Keep boosting through LOCKED: immediately reverting to sparse crops
        # would recreate the same dropout. due() resets after loss/task change.
