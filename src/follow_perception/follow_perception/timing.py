"""
timing.py — put camera frames and PX4 data on one clock.

PX4 data reaches ROS on the ROS clock (uXRCE-DDS time sync, UXRCE_DDS_SYNCT=1,
the PX4 default). Real camera drivers such as RealSense stamp frames on the
ROS clock too, but simulated cameras stamp them in simulation time.
StampMapper moves any stamp, camera or PX4, onto the ROS clock; TimedBuffer
then gives the drone's pose at that instant.
"""
from bisect import bisect_right
from collections import deque


class StampMapper:
    """
    The offset between a sensor's stamps and the ROS clock is taken as the
    smallest (arrival - stamp) over the last `window_s` seconds of arrivals:
    the stamp plus the fastest delivery. Under `same_clock_s` the stamps are
    already on the ROS clock and are returned unchanged.

    The window is in time, not samples, so streams at different rates recover
    together when a clock jumps (a simulator stall, PX4 re-synchronising its
    clock): within `window_s` every stream is back on the arrival clock.
    """

    def __init__(self, window_s=1.0, same_clock_s=0.5):
        self.offsets = deque()  # (arrival, arrival - stamp)
        self.window_s = window_s
        self.same_clock_s = same_clock_s

    def to_ros(self, stamp, arrival):
        self.offsets.append((arrival, arrival - stamp))
        while len(self.offsets) > 1 and self.offsets[0][0] < arrival - self.window_s:
            self.offsets.popleft()
        offset = min(o for _, o in self.offsets)
        return stamp if abs(offset) < self.same_clock_s else stamp + offset


class TimedBuffer:
    """
    Recent (time, value) samples. `at(t, lerp)` interpolates between the two
    samples around t and holds the nearest one outside the stored span; it
    never extrapolates. Out-of-order samples are dropped.
    """

    def __init__(self, span_s=2.0):
        self.times = deque()
        self.values = deque()
        self.span_s = span_s

    def add(self, t, value):
        if self.times and t <= self.times[-1]:
            if t == self.times[-1]:
                self.values[-1] = value
            return
        self.times.append(t)
        self.values.append(value)
        while len(self.times) > 2 and self.times[-1] - self.times[0] > self.span_s:
            self.times.popleft()
            self.values.popleft()

    def empty(self):
        return not self.times

    def newest_time(self):
        return self.times[-1] if self.times else float('-inf')

    def at(self, t, lerp):
        if not self.times:
            return None
        if t <= self.times[0]:
            return self.values[0]
        if t >= self.times[-1]:
            return self.values[-1]
        i = bisect_right(self.times, t)
        t0, t1 = self.times[i - 1], self.times[i]
        return lerp(self.values[i - 1], self.values[i], (t - t0) / (t1 - t0))


def lerp_vec(a, b, s):
    return [x + (y - x) * s for x, y in zip(a, b)]
