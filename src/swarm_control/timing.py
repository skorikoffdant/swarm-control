"""Monotonic control schedule, independent of ROS and simulation time."""
import math
import time

from .controllers import FOLLOW_HZ


def periodic_ticks(spin, running, timeout=None):
    period = 1.0 / FOLLOW_HZ
    deadline = started = time.monotonic()
    end = math.inf if timeout is None else started + timeout

    first = True
    while running():
        now = time.monotonic()
        if now >= end:
            return
        if now < deadline:
            spin(min(0.009, deadline - now, end - now))
            remaining = min(deadline, end) - time.monotonic()
            if remaining > 0:
                time.sleep(min(0.002, remaining))
            continue

        # Process queued telemetry without waiting past the control deadline.
        spin(min(0.009, end - now) if first else 0.0)
        now = time.monotonic()
        if now >= end or not running():
            return

        if first:
            deadline = now
            first = False

        # Keep the original time grid. Missed slots are dropped, not replayed.
        slots = math.floor((now - deadline) / period) + 1
        deadline += slots * period
        if deadline <= now:
            deadline += period
        yield now


class Settle:
    """Require a continuous stable interval, not a sum of stable samples."""
    def __init__(self, hold, strict=False):
        self.hold = hold
        self.strict = strict
        self.since = None

    def update(self, now, stable):
        if not stable:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        elapsed = now - self.since
        return elapsed > self.hold if self.strict else elapsed >= self.hold


class Every:
    def __init__(self, period):
        self.period = period
        self.next = 0.

    def __call__(self, now):
        if now < self.next:
            return False
        self.next = now + self.period
        return True


def run_maneuver(group, tick, timeout, hold, failure, *, log_period=2., strict=False):
    """One tick computes/sends references and returns whether motion is stable.

    Fleet ticks check live safety and worker health before each command.
    """
    settle = Settle(hold, strict)
    log = Every(log_period)
    for now in group.ticks(timeout):
        if settle.update(now, tick(now, log(now))):
            return
    raise TimeoutError(failure)
