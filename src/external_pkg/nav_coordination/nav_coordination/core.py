"""Pure state machines for mode ownership, sensor freshness and speed gating."""
from dataclasses import dataclass
import math

MODE_KINDS = {
    'lidar_mapping': frozenset({'indoor_explore'}),
    # Indoor map goals use NavigateToPose directly; legacy road tasks have no executor.
    'network_nav': frozenset(),
}


class TaskLease:
    def __init__(self, mode, timeout_s):
        if mode not in MODE_KINDS or timeout_s <= 0:
            raise ValueError('invalid task lease configuration')
        self.mode, self.timeout_s = mode, timeout_s
        self.request_id = None
        self.last_renewed = None

    def expire(self, now):
        if self.request_id and now - self.last_renewed > self.timeout_s:
            old = self.request_id
            self.request_id = self.last_renewed = None
            return old
        return None

    def acquire(self, request_id, kind, ready, now):
        self.expire(now)
        if kind not in MODE_KINDS[self.mode]:
            return False, 'MODE_MISMATCH'
        if not request_id:
            return False, 'EMPTY_REQUEST_ID'
        if not ready:
            return False, 'LOCALIZATION_NOT_READY'
        if self.request_id:
            return False, 'TASK_BUSY'
        self.request_id, self.last_renewed = request_id, now
        return True, 'ACQUIRED'

    def renew(self, request_id, now):
        self.expire(now)
        if request_id != self.request_id or not self.request_id:
            return False, 'NOT_OWNER'
        self.last_renewed = now
        return True, 'RENEWED'

    def release(self, request_id):
        if request_id != self.request_id or not self.request_id:
            return False, 'NOT_OWNER'
        self.request_id = self.last_renewed = None
        return True, 'RELEASED'

    def revoke(self):
        old = self.request_id
        self.request_id = self.last_renewed = None
        return old


class Freshness:
    def __init__(self, odom_timeout_s, cloud_timeout_s, tf_timeout_s, require_localization_state=True):
        if min(odom_timeout_s, cloud_timeout_s, tf_timeout_s) <= 0:
            raise ValueError('freshness timeouts must be positive')
        self.odom_timeout_s = odom_timeout_s
        self.cloud_timeout_s = cloud_timeout_s
        self.tf_timeout_s = tf_timeout_s
        self.require_localization_state = require_localization_state
        self.odom_at = self.cloud_at = self.tf_at = None
        self.localization_ok = False

    def check(self, now):
        reasons = []
        for name, stamp, timeout in (
            ('ODOM_STALE', self.odom_at, self.odom_timeout_s),
            ('CLOUD_STALE', self.cloud_at, self.cloud_timeout_s),
            ('TF_STALE', self.tf_at, self.tf_timeout_s),
        ):
            if stamp is None or now - stamp > timeout:
                reasons.append(name)
        if self.require_localization_state and not self.localization_ok:
            reasons.append('LOCALIZATION_NOT_READY')
        return not reasons, reasons


@dataclass
class VelocityGate:
    command_timeout_s: float
    readiness_timeout_s: float
    lease_timeout_s: float
    require_task_lease: bool = True

    def allowed(self, now, command_at, ready_at, ready, lease_at, active):
        if not ready or ready_at is None or now - ready_at > self.readiness_timeout_s:
            return False
        if self.require_task_lease and (not active or lease_at is None or now - lease_at > self.lease_timeout_s):
            return False
        return command_at is not None and now - command_at <= self.command_timeout_s


def finite_twist(msg):
    return all(math.isfinite(v) for v in (
        msg.linear.x, msg.linear.y, msg.linear.z,
        msg.angular.x, msg.angular.y, msg.angular.z))


@dataclass
class StampedCommandFreshness:
    """Original observation deadline in ROS time AND monotonic elapsed time.

    A real stop/revocation sets a barrier. An invalid delayed nonzero packet
    must not advance that barrier, or normal sensor lag could prevent recovery.
    """
    max_age_s: float = 0.30
    last_ros_ns: int = 0
    barrier_ns: int = 0
    stamp_ns: int = 0
    deadline: float = 0.0
    active: bool = False

    def observe(self, ros_ns):
        if ros_ns <= 0 or (self.last_ros_ns and ros_ns < self.last_ros_ns):
            self.stamp_ns, self.deadline, self.barrier_ns = 0, 0.0, max(0, ros_ns)
            self.active = False
        self.last_ros_ns = ros_ns

    def invalidate(self):
        self.active = False

    def revoke(self, ros_ns):
        self.observe(ros_ns)
        self.barrier_ns = max(self.barrier_ns, ros_ns)
        self.invalidate()

    def accept(self, stamp_ns, ros_ns, mono):
        self.observe(ros_ns)
        age = (ros_ns - stamp_ns) * 1e-9
        if (stamp_ns <= max(0, self.barrier_ns) or stamp_ns < self.stamp_ns or
                not 0 <= age <= self.max_age_s):
            self.invalidate()
            return False
        deadline = mono + self.max_age_s - age
        if stamp_ns == self.stamp_ns:
            if not self.active:
                return False
            deadline = min(deadline, self.deadline)
        self.stamp_ns, self.deadline, self.active = stamp_ns, deadline, True
        return self.fresh(ros_ns, mono)

    def fresh(self, ros_ns, mono):
        self.observe(ros_ns)
        if not (self.active and self.stamp_ns > self.barrier_ns and
                0 <= (ros_ns - self.stamp_ns) * 1e-9 <= self.max_age_s and
                mono <= self.deadline):
            self.invalidate()
        return self.active
