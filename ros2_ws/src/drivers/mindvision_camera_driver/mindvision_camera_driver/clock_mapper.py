"""Map the MindVision device tick counter into the active ROS clock domain."""


class DeviceClockMapper:
    """Map a wrapping 32-bit 0.1 ms counter to nanoseconds.

    The first observed device tick is anchored to the ROS time sampled after that
    frame arrived. Subsequent stamps retain the device clock spacing and remain
    comparable with the other ROS sensor headers.
    """

    TICK_NS = 100_000
    WRAP = 1 << 32
    HALF_WRAP = 1 << 31
    RESET_DROP_TICKS = 10_000  # one second; smaller regressions are rejected
    RESET_CONFIRM_FRAMES = 3

    def __init__(self):
        self._last_raw = None
        self._wraps = 0
        self._offset_ns = None
        self._last_device_ns = None
        self._last_stamp_ns = None
        self._reset_candidate = None
        self.reset_count = 0
        self.epoch = 0

    @property
    def last_raw_tick(self):
        return self._last_raw

    @property
    def last_device_ns(self):
        return self._last_device_ns

    @property
    def wrap_count(self):
        return self._wraps

    def map(self, raw_tick, ros_now_ns):
        raw = int(raw_tick) & 0xFFFFFFFF
        now = int(ros_now_ns)
        reset = False
        if self._last_raw is not None and raw < self._last_raw:
            if self._last_raw - raw > self.HALF_WRAP:
                self._wraps += 1
            else:
                previous, count = self._reset_candidate or (raw, 0)
                count = count + 1 if raw > previous else 1
                self._reset_candidate = (raw, count)
                reset = (self._last_raw - raw >= self.RESET_DROP_TICKS
                         and count >= self.RESET_CONFIRM_FRAMES)
                if not reset:
                    raise ValueError(
                        f"non-monotonic MindVision device tick: {raw} after {self._last_raw}; "
                        f"reset_confirmation={count}/{self.RESET_CONFIRM_FRAMES}"
                    )
                # Re-anchor only a confirmed new device-clock epoch. Never hide
                # a host-clock reversal by inventing a future timestamp.
                if now <= self._last_stamp_ns:
                    raise ValueError('ROS clock must advance before device-clock recovery')
                self._wraps = 0
                self._offset_ns = None
        device_ns = (raw + self._wraps * self.WRAP) * self.TICK_NS
        offset = now - device_ns if self._offset_ns is None else self._offset_ns
        stamp = device_ns + offset
        if self._last_stamp_ns is not None and stamp <= self._last_stamp_ns:
            raise ValueError('non-monotonic MindVision mapped timestamp')
        if self._offset_ns is None:
            self.epoch += 1
        if reset:
            self.reset_count += 1
        self._offset_ns = offset
        self._last_raw = raw
        self._last_device_ns = device_ns
        self._last_stamp_ns = stamp
        self._reset_candidate = None
        return stamp
