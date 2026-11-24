"""Monotonic callback timing; independent of ROS and controller mathematics."""
from contextlib import contextmanager
from functools import wraps
import math
from time import perf_counter, thread_time, time
import uuid


class CycleTimer:
    """Time one periodic or event-driven callback and optional named components.

    Each record carries the callback wall duration, its thread CPU time and,
    when components were reported during the callback, a ``components`` map
    whose ``other`` entry is the unattributed remainder, so the components
    always sum to ``duration_s`` (up to clamping of a negative remainder).
    """

    def __init__(self, vehicle_id, loop, period_s, emit, *, monotonic=perf_counter,
                 timestamp=time, session=None, cpu_clock=thread_time):
        if not math.isfinite(period_s) or period_s <= 0:
            raise ValueError('period must be finite and positive')
        self.vehicle_id, self.loop, self.period = vehicle_id, loop, period_s
        self.emit, self.monotonic, self.timestamp = emit, monotonic, timestamp
        self.cpu_clock = cpu_clock
        self.session = session or uuid.uuid4().hex
        self.previous = None
        self.sequence = 0
        self._components = None
        self._counts = None

    @property
    def active(self):
        """True while a wrapped callback of this timer is running."""
        return self._components is not None

    def add(self, name, seconds):
        """Attribute measured seconds to a named component of the current cycle."""
        if self._components is None:
            raise RuntimeError('components can only be added inside a timed callback')
        if not isinstance(name, str) or not name or name == 'other':
            raise ValueError('invalid component name')
        seconds = float(seconds)
        if not math.isfinite(seconds) or seconds < 0:
            raise ValueError('component duration must be finite and nonnegative')
        self._components[name] = self._components.get(name, 0.0) + seconds

    def count(self, name, value):
        """Attach an integer workload count (e.g. samples processed) to this cycle."""
        if self._counts is None:
            raise RuntimeError('counts can only be added inside a timed callback')
        if not isinstance(name, str) or not name or isinstance(value, bool):
            raise ValueError('invalid count')
        self._counts[name] = int(value)

    @contextmanager
    def span(self, name):
        """Measure a block of the current callback as one named component."""
        start = self.monotonic()
        try:
            yield
        finally:
            self.add(name, self.monotonic() - start)

    def wrap(self, callback):
        @wraps(callback)
        def measured(*args, **kwargs):
            start = self.monotonic()
            cpu_start = self.cpu_clock()
            stamp = self.timestamp()
            interval = None if self.previous is None else start-self.previous
            self.previous = start
            self._components = {}
            self._counts = {}
            failed = True
            try:
                result = callback(*args, **kwargs)
                failed = False
                return result
            finally:
                duration = self.monotonic()-start
                cpu = self.cpu_clock()-cpu_start
                components, self._components = self._components, None
                counts, self._counts = self._counts, None
                record = dict(vehicle_id=self.vehicle_id, loop=self.loop, session=self.session,
                              sequence=self.sequence, timestamp=stamp, period_s=self.period,
                              duration_s=duration, cpu_s=cpu, interval_s=interval,
                              interval_excess_s=None if interval is None else max(0., interval-self.period),
                              compute_overrun=duration > self.period, failed=failed)
                if components:
                    components['other'] = max(0., duration-sum(components.values()))
                    record['components'] = components
                if counts:
                    record['counts'] = counts
                self.sequence += 1
                self.emit(record)
        measured.timer = self
        return measured


def timed_callback(node, publisher, vehicle_id, loop, period, callback, scenario_hash):
    """Create one meter per timer; timing publication is outside measured work.

    The returned callable exposes its ``CycleTimer`` as ``.timer`` so the
    callback can attribute named components while it runs.
    """
    import json
    from std_msgs.msg import String
    def emit(record):
        record['scenario_hash'] = scenario_hash
        message = String()
        message.data = json.dumps(record, allow_nan=False, separators=(',', ':'))
        publisher.publish(message)
    return CycleTimer(vehicle_id, loop, period, emit,
                      timestamp=lambda: node.get_clock().now().nanoseconds*1e-9).wrap(callback)
