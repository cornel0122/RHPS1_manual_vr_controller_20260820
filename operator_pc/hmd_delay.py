"""Delay for the HMD image (formal experiment: the operator sees the robot camera video_delay s late).

DelayedFrameBuffer keeps the encoded frames of the last `window` seconds in RAM (the HMD JPEG is
~0.2 MB, so 3 s at 15 FPS is ~9 MB) and returns the newest frame that is at least `delay` old.
"""
import json
from collections import deque


class DelayedFrameBuffer:
    def __init__(self, window=3.0):
        self.window = max(float(window), 0.0)
        self.frames = deque()

    def push(self, t, frame):
        self.frames.append((float(t), frame))
        while self.frames and self.frames[0][0] < t - self.window:
            self.frames.popleft()

    def pop_due(self, now, delay):
        """Newest frame captured at or before now - delay (None while the buffer is still shorter)."""
        if delay <= 0.0:
            frame = self.frames[-1][1] if self.frames else None
            # Keep history anyway, so a later switch to a delay does not freeze the HMD for long.
            return frame
        target = now - delay
        due = None
        for t, frame in self.frames:
            if t <= target:
                due = frame
            else:
                break
        return due


def video_delay_from_state(text, current, maximum):
    """video_delay [s] from a /ana/experiment_state JSON message (current value if unusable)."""
    try:
        value = float(json.loads(text).get("video_delay", current))
    except (TypeError, ValueError, AttributeError):
        return current
    if value != value:  # NaN
        return current
    return min(max(value, 0.0), maximum)
