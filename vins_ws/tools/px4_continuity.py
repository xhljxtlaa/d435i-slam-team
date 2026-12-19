"""Carry a PX4 external vision frame across a short VINS reset."""

from collections import deque
import math

import numpy as np
from scipy.spatial.transform import Rotation


MAX_GAP_NS = 2_000_000_000
MAX_ANCHOR_SKEW_NS = 120_000_000
RESTART_WINDOW_NS = 400_000_000
MAX_RECOVERY_FRAME_GAP_NS = 200_000_000


def heading(rotation):
    x, y, _ = rotation.apply((1., 0., 0.))
    return math.atan2(y, x) if math.hypot(x, y) >= 0.5 else None


def angle_diff(a, b):
    return math.remainder(a - b, 2 * math.pi)


class FrameContinuity:
    def __init__(self):
        self.rotation = Rotation.identity()
        self.translation = np.zeros(3)
        self.anchors = deque(maxlen=24)
        self.last_sent = None
        self.jump_stamp = None
        self.recovery_state = None
        self.last_px4_stamp = 0
        self.invalid_xy_since = None
        self.fusion_status = None
        self.recovery_samples = deque(maxlen=48)
        self.recovery_reset_stamp = None

    def observe_px4(self, msg, now_ns):
        stamp = msg.timestamp_sample * 1000
        if not 0 <= now_ns - stamp <= 500_000_000 or stamp <= self.last_px4_stamp:
            return
        self.last_px4_stamp = stamp
        if msg.xy_valid:
            self.invalid_xy_since = None
        elif self.invalid_xy_since is None:
            self.invalid_xy_since = stamp
        if not (msg.xy_valid and msg.z_valid
                and all(map(math.isfinite, (msg.x, msg.y, msg.z, msg.heading)))
                and 0 <= msg.eph <= .6 and 0 <= msg.epv <= .6 and 0 <= msg.heading_var <= .25):
            self.anchors.clear()
            return
        counters = (msg.xy_reset_counter, msg.z_reset_counter, msg.heading_reset_counter)
        if self.anchors and counters != self.anchors[-1][3]:
            self.anchors.clear()
        self.anchors.append((stamp, np.array((msg.x, msg.y, msg.z)), msg.heading, counters))

    def observe_fusion(self, msg, now_ns):
        stamp = msg.timestamp * 1000
        if 0 <= now_ns - stamp <= 1_500_000_000:
            if self.fusion_status is None or stamp > self.fusion_status[0]:
                self.fusion_status = (stamp, msg.cs_ev_pos or msg.cs_ev_hgt or msg.cs_ev_yaw or msg.cs_ev_vel)

    def sent(self, stamp, position, quaternion):
        counters = self.anchors[-1][3] if self.anchors else None
        self.last_sent = (stamp, np.asarray(position), heading(Rotation.from_quat(quaternion)), counters)
        self.jump_stamp = None
        self.recovery_samples.clear()

    def align(self, stamp, position, raw_yaw):
        last_stamp, last_pos, last_yaw, last_counters = self.last_sent
        gap = stamp - last_stamp
        if not 0 < gap <= MAX_GAP_NS or not self.anchors or last_counters is None:
            return False
        sample_stamp, anchor, anchor_yaw, counters = min(self.anchors, key=lambda a: abs(a[0] - stamp))
        period = gap / 1e9
        if (counters != last_counters or abs(sample_stamp - stamp) > MAX_ANCHOR_SKEW_NS
                or raw_yaw is None or last_yaw is None
                or math.dist(anchor, last_pos) > .20 + 1.5 * period
                or abs(angle_diff(anchor_yaw, last_yaw)) > .20 + 2.0 * period):
            return False
        self.rotation = Rotation.from_euler('z', angle_diff(anchor_yaw, raw_yaw))
        self.translation = anchor - self.rotation.apply(position)
        return True

    def can_start_segment(self, stamp, position, yaw, reset_stamp):
        if yaw is None:
            self.recovery_samples.clear()
            return False
        samples = self.recovery_samples
        if self.recovery_reset_stamp != reset_stamp:
            samples.clear()
            self.recovery_reset_stamp = reset_stamp
        if samples:
            prev_stamp, prev_position, prev_yaw = samples[-1]
            gap = stamp - prev_stamp
            dt = gap / 1e9
            if (not 0 < gap <= MAX_RECOVERY_FRAME_GAP_NS or math.dist(prev_position, position) > .05 + 1.5 * dt
                    or abs(angle_diff(yaw, prev_yaw)) > .10 + 2.0 * dt):
                samples.clear()
        samples.append((stamp, position, yaw))
        if len(samples) < 8 or stamp - samples[0][0] < RESTART_WINDOW_NS:
            return False
        old_xy_lost = (self.invalid_xy_since is not None
                       and self.last_px4_stamp - self.invalid_xy_since >= RESTART_WINDOW_NS
                       and abs(self.last_px4_stamp - stamp) <= 400_000_000)
        fusion = self.fusion_status
        return old_xy_lost and fusion is not None and not fusion[1] and abs(fusion[0] - stamp) <= 1_500_000_000

    def new_segment(self):
        self.rotation = Rotation.identity()
        self.translation = np.zeros(3)
        self.recovery_state = 'restarted'

    def prepare(self, stamp, position, quaternion, reset_pending, transmitting, reset_stamp=0):
        self.recovery_state = None
        raw_rotation = Rotation.from_quat(quaternion)
        raw_yaw = heading(raw_rotation)
        if not transmitting:
            self.recovery_samples.clear()
        if reset_pending and self.last_sent is not None:
            self.recovery_state = 'waiting'
            if not transmitting:
                return None
            if self.align(stamp, position, raw_yaw):
                self.recovery_state = 'aligned'
            elif self.can_start_segment(stamp, position, raw_yaw, reset_stamp):
                self.new_segment()
            else:
                return None

        continuous_pos = self.rotation.apply(position) + self.translation
        continuous_rot = self.rotation * raw_rotation
        if not reset_pending and self.last_sent is not None and transmitting:
            last_stamp, last_pos, last_yaw, _ = self.last_sent
            check_stamp = self.jump_stamp if self.jump_stamp is not None else stamp
            period = min(MAX_GAP_NS, max(0, check_stamp - last_stamp)) / 1e9
            new_yaw = heading(continuous_rot)
            if (math.dist(last_pos, continuous_pos) > .20 + 2.0 * period
                    or (last_yaw is not None and new_yaw is not None
                        and abs(angle_diff(new_yaw, last_yaw)) > .25 + 2.5 * period)):
                self.recovery_state = 'jump'
                self.jump_stamp = check_stamp
                if not self.can_start_segment(stamp, position, raw_yaw, reset_stamp):
                    return None
                self.new_segment()
                return position, quaternion
        return continuous_pos, continuous_rot.as_quat()
