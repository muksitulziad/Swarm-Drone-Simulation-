"""Bounded per-camera inference scheduling; called from the ROS executor thread."""
import math


def iou(a, b):
    x1,y1,x2,y2 = a
    u1,v1,u2,v2 = b
    area = max(0,min(x2,u2)-max(x1,u1))*max(0,min(y2,v2)-max(y1,v1))
    union = (x2-x1)*(y2-y1)+(u2-u1)*(v2-v1)-area
    return area/union if union > 0 else 0.


class Pipeline:
    """At most one inference, one pending result, and one replaceable latest frame.

    All scheduling uses ROS time, including artificial delay. Inference runs on
    an executor, never in a camera callback. A single-worker executor can
    serialize access to a detector shared by multiple camera pipelines.
    """
    def __init__(self, drone_id, detector, executor, hz=5., delay=.2,
                 consecutive=3, max_age=1., overlap=.25):
        if not all(math.isfinite(v) for v in (hz,delay,max_age,overlap)) or hz <= 0 or delay < 0 or max_age <= 0 or consecutive < 1 or not 0 <= overlap <= 1:
            raise ValueError('Invalid pipeline timing/debounce settings')
        self.drone_id, self.detector, self.executor = drone_id,detector,executor
        self.period, self.delay, self.consecutive = 1./hz,delay,consecutive
        self.max_age, self.overlap = max_age,overlap
        self.latest = self.active = self.pending = None
        self.last_now = None
        self.next_start = -math.inf
        self.last_capture = -math.inf
        self.sequence = 0
        self.last_error = None
        self._reset_debounce()

    def _reset_debounce(self):
        self.box = None
        self.hits = 0
        self.latched = False
        self.observed = None

    def offer(self, rgb, stamp):
        if math.isfinite(stamp):
            self.latest = (rgb, float(stamp))

    def tick(self, now):
        self.completed_stamp = None
        events = []
        if self.last_now is not None and now < self.last_now:
            # Do not reuse old-world results after /clock jumps backwards.
            if self.active:
                future, _ = self.active
                future.cancel()
                # A running invocation cannot be cancelled. Keep its slot busy
                # but discard its result, avoiding concurrent interpreter use.
                self.active = (future, None)
            self.pending = self.latest = None
            self.next_start = self.last_capture = -math.inf
            self._reset_debounce()
        self.last_now = now
        if self.observed is not None and now - self.observed > self.max_age:
            self._reset_debounce()
        if self.active and self.active[0].done():
            future, frame = self.active
            self.active = None
            if frame is not None:
                try:
                    self.pending = (now + self.delay, future.result(), frame)
                except Exception as exc:
                    self.last_error = str(exc) or type(exc).__name__
                    self._reset_debounce()
        if self.pending and now >= self.pending[0]:
            _, detections, (rgb, stamp) = self.pending
            self.pending = None
            if 0 <= now-stamp <= self.max_age:
                self.completed_stamp = stamp
                self.observed = now
                if detections:
                    best = max(detections, key=lambda d:d.confidence)
                    if self.box is None or iou(self.box,best.bbox) < self.overlap:
                        self.hits, self.latched = 0,False
                    self.hits += 1
                    self.box = best.bbox
                    if self.hits >= self.consecutive and not self.latched:
                        self.latched = True
                        self.sequence += 1
                        h,w = rgb.shape[:2]
                        events.append(dict(drone_id=self.drone_id, sequence=self.sequence,
                            stamp=stamp, confidence=float(best.confidence), bbox=list(best.bbox),
                            image_width=w, image_height=h, location=None, location_source='unknown'))
                else:
                    self._reset_debounce()
            else:
                self._reset_debounce()
        if not self.active and not self.pending and now >= self.next_start and self.latest:
            frame, self.latest = self.latest, None
            rgb, stamp = frame
            if 0 <= now-stamp <= self.max_age and stamp > self.last_capture:
                self.last_capture = stamp
                self.next_start = now + self.period
                self.active = (self.executor.submit(self.detector.detect, rgb), frame)
        return events
