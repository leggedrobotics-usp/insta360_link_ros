"""
Restart timing for the gscam child process of the stream supervisor.

Pure Python with an injectable clock: no ROS and no processes. gscam 2.0.2
never exits on stream problems (a missing device leaves it alive with no
frames, a lost stream ends only its worker thread), so launch respawn never
triggers. The supervisor feeds this class camera_info arrivals and the
child's liveness, and performs the returned actions:

    idle --(restart delay over)--> START --> running
    running --(child exited)--> EXITED --> idle
    running --(no camera_info: grace after start, then stale timeout)--> INTERRUPT --> stopping
    stopping --(stop timeout over)--> KILL (once)
    stopping --(child exited)--> STOPPED --> idle
"""

import time

START = 'start'
INTERRUPT = 'interrupt'
KILL = 'kill'
EXITED = 'exited'
STOPPED = 'stopped'

IDLE = 'idle'
RUNNING = 'running'
STOPPING = 'stopping'


class StreamWatchdog:
    """Decide when to start, interrupt, kill and restart the camera process."""

    def __init__(self, stale_timeout_s=3.0, startup_grace_s=5.0, restart_delay_s=1.0,
                 stop_timeout_s=3.0, report_period_s=60.0, clock=time.monotonic):
        """
        Create the watchdog; the first update() starts the process.

        startup_grace_s is the time allowed after each start before the first
        camera_info (homing and wake); stale_timeout_s is the allowed gap
        between camera_info messages after that. report_period_s rate-limits
        the failure reports of report_due().
        """
        if not stale_timeout_s > 0 or not startup_grace_s > 0:
            raise ValueError('stale_timeout_s and startup_grace_s must be positive')
        if restart_delay_s < 0 or stop_timeout_s < 0:
            raise ValueError('restart_delay_s and stop_timeout_s must not be negative')
        self.stale_timeout_s = stale_timeout_s
        self.startup_grace_s = startup_grace_s
        self.restart_delay_s = restart_delay_s
        self.stop_timeout_s = stop_timeout_s
        self.report_period_s = report_period_s
        self._clock = clock
        self.state = IDLE
        self.starts = 0
        self.failures = 0         # restarts since camera_info last flowed
        self.reason = None        # why the last run ended
        self._due_t = clock()     # restart time while idle
        self._start_t = None
        self._last_info_t = None  # last camera_info of the current run
        self._stop_t = None
        self._killed = False
        self._report_t = None

    def on_camera_info(self):
        """
        Record a camera_info arrival.

        Return True for the first one of the current run. Messages while
        idle or stopping are ignored: they cannot come from a healthy child.
        """
        if self.state != RUNNING:
            return False
        first = self._last_info_t is None
        self._last_info_t = self._clock()
        return first

    def deadline(self):
        """Return the time at which a silent running child is interrupted, or None."""
        if self.state != RUNNING:
            return None
        grace_end = self._start_t + self.startup_grace_s
        if self._last_info_t is None:
            return grace_end
        return max(grace_end, self._last_info_t + self.stale_timeout_s)

    def update(self, child_running):
        """Advance the state machine; return START, INTERRUPT, KILL, EXITED, STOPPED or None."""
        t = self._clock()
        if self.state == IDLE:
            if t < self._due_t:
                return None
            self.state = RUNNING
            self.starts += 1
            self._start_t = t
            self._last_info_t = None
            return START
        if self.state == RUNNING:
            if not child_running:
                self._fail('camera process exited')
                self._idle(t)
                return EXITED
            if t >= self.deadline():
                if self._last_info_t is None:
                    self._fail(f'no camera_info within {self.startup_grace_s:g} s of start')
                else:
                    self._fail(f'no camera_info for {self.stale_timeout_s:g} s')
                self.state = STOPPING
                self._stop_t = t
                self._killed = False
                return INTERRUPT
            return None
        if not child_running:
            self._idle(t)
            return STOPPED
        if not self._killed and t >= self._stop_t + self.stop_timeout_s:
            self._killed = True
            return KILL
        return None

    def report_due(self):
        """
        Return True if the current failure should be logged.

        The first failure after camera_info flowed is always reported, then
        at most one per report_period_s while the stream stays down.
        """
        t = self._clock()
        if self.failures <= 1 or self._report_t is None or \
                t - self._report_t >= self.report_period_s:
            self._report_t = t
            return True
        return False

    def recovered(self):
        """Reset the failure count; return how many restarts the recovery took."""
        failures, self.failures = self.failures, 0
        self._report_t = None
        return failures

    def _fail(self, reason):
        self.failures += 1
        self.reason = reason

    def _idle(self, t):
        self.state = IDLE
        self._due_t = t + self.restart_delay_s
