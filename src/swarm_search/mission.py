"""Nonblocking mission state machine; all watchdog deadlines are wall seconds.

World is ENU; each EKF local NED origin is assumed at its Gazebo spawn with
north aligned +world Y. This must be verified in SITL before flight.
"""
from dataclasses import dataclass
import math

SPAWNS = {'drone_1': (2.0, 2.0), 'drone_2': (12.0, 2.0)}


def enu_to_ned(world, spawn):
    x, y, z = world
    return y - spawn[1], x - spawn[0], -z


def lawnmower(drone_id, altitude=4.0):
    if drone_id not in SPAWNS:
        raise ValueError('unknown drone')
    left, right = (1.0, 9.0) if drone_id == 'drone_1' else (11.0, 19.0)
    route = []
    for row, y in enumerate((2.0, 6.0, 10.0, 14.0, 18.0)):
        xs = (left, right) if row % 2 == 0 else (right, left)
        route.extend((x, y, altitude) for x in xs)
    return route


@dataclass
class Telemetry:
    heartbeat: float = -math.inf
    position_stamp: float = -math.inf
    position: object = None
    armed: bool = False
    ekf_ready: bool = False
    guided: bool = False
    ekf_stamp: float = -math.inf
    system_id: int = 0


@dataclass(frozen=True)
class MissionConfig:
    altitude: float = 4.0
    ready_timeout: float = 60.0
    heartbeat_timeout: float = 5.0
    position_timeout: float = 3.0
    ack_timeout: float = 5.0
    takeoff_timeout: float = 60.0
    waypoint_timeout: float = 90.0
    land_timeout: float = 60.0
    target_period: float = 1.0
    tolerance: float = 0.7

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError('mission settings must be finite positive numbers')


class Mission:
    terminal = ('done', 'failed')

    def __init__(self, drone_id, client, config=None, route=None):
        self.drone_id = drone_id
        self.client = client
        self.config = config or MissionConfig()
        self.route = list(route if route is not None else lawnmower(drone_id, self.config.altitude))
        if not self.route:
            raise ValueError('empty route')
        self.state = 'ready'
        self.failure = None
        self.started = None
        self.deadline = None
        self.index = 0
        self.last_target = -math.inf
        self.waiting = None
        self.ack_deadline = None

    def _command(self, command, now, state, timeout, **params):
        self.client.command(command, **params)
        self.waiting = command
        self.ack_deadline = now + self.config.ack_timeout
        self.state = state
        self.deadline = now + timeout

    def stop(self, now, reason='operator shutdown'):
        if self.state in self.terminal or self.state == 'landing':
            return
        self.failure = self.failure or reason
        t = self.client.snapshot()
        if not math.isfinite(t.heartbeat):
            self.state = 'failed'
            return
        try:
            self._command('land', now, 'landing', self.config.land_timeout)
        except (OSError, RuntimeError, ValueError) as exc:
            self.failure += '; LAND send failed: ' + str(exc)
            self.state = 'landing'
            self.waiting = None
            self.deadline = now + self.config.land_timeout

    def step(self, now):
        if self.state in self.terminal:
            return
        if self.started is None:
            self.started = now
            if self.state == "ready":
                self.deadline = now + self.config.ready_timeout
        try:
            self._step(now)
        except (OSError, RuntimeError, ValueError) as exc:
            self.stop(now, 'autopilot error: ' + str(exc))

    def _step(self, now):
        c, t = self.config, self.client.snapshot()
        if self.state == 'landing':
            if self.waiting:
                ack = self.client.ack('land')
                if ack and ack.startswith('rejected'):
                    self.failure = (self.failure or '') + '; LAND ' + ack
                if ack in ('accepted',) or (ack and ack.startswith('rejected')):
                    self.waiting = None
                elif now > self.ack_deadline:
                    self.failure = (self.failure or '') + '; LAND ACK timeout'
                    self.waiting = None
            if not t.armed and not self.waiting and now - t.heartbeat <= c.heartbeat_timeout:
                self.state = 'failed' if self.failure else 'done'
            elif now > self.deadline:
                self.failure = (self.failure or '') + '; landing timeout (landing unconfirmed)'
                self.state = 'failed'
            return
        error = self.client.error
        if error:
            self.stop(now, 'receive worker failed: ' + str(error))
            return
        if self.state == 'ready':
            if (now - t.heartbeat <= c.heartbeat_timeout and t.ekf_ready
                    and t.position is not None and now - t.position_stamp <= c.position_timeout):
                self._command('guided', now, 'mode', c.ack_timeout)
            elif now > self.deadline:
                self.stop(now, 'readiness timeout (heartbeat/EKF/local position)')
            return
        if now - t.heartbeat > c.heartbeat_timeout:
            self.stop(now, 'heartbeat timeout')
            return
        if t.position is None or now - t.position_stamp > c.position_timeout:
            self.stop(now, 'position timeout')
            return
        if self.state in ('takeoff', 'search'):
            if not t.ekf_ready:
                self.stop(now, 'EKF readiness lost')
                return
            if not t.guided:
                self.stop(now, 'GUIDED mode lost')
                return
            if not t.armed:
                self.stop(now, 'unexpected disarm')
                return
        if self.waiting:
            ack = self.client.ack(self.waiting)
            if ack and ack.startswith('rejected'):
                self.stop(now, self.waiting + ' ' + ack)
                return
            if ack == 'accepted':
                self.waiting = None
            elif now > self.ack_deadline:
                self.stop(now, self.waiting + ' ACK timeout')
                return
            else:
                return
        if now > self.deadline:
            self.stop(now, self.state + ' timeout')
            return
        if self.state == 'mode' and t.guided:
            self._command('arm', now, 'arming', c.ack_timeout)
        elif self.state == 'arming' and t.armed:
            self._command('takeoff', now, 'takeoff', c.takeoff_timeout, altitude=c.altitude)
        elif self.state == 'takeoff' and abs(t.position[2] - c.altitude) <= c.tolerance:
            self.state = 'search'
            self.deadline = now + c.waypoint_timeout
        elif self.state == 'search':
            target = self.route[self.index]
            if math.dist(t.position, target) <= c.tolerance:
                self.index += 1
                self.last_target = -math.inf
                self.deadline = now + c.waypoint_timeout
                if self.index == len(self.route):
                    self._command('land', now, 'landing', c.land_timeout)
                    return
                target = self.route[self.index]
            if now - self.last_target >= c.target_period:
                self.client.target(target)
                self.last_target = now


class SightingRelay:
    """Associate an aircraft position, never invent a person ground coordinate.

    Delivered peer reports update awareness only, not another drone's route.
    A camera-ground projection would require calibrated attitude/intrinsics and
    terrain; the uncalibrated adapter intentionally refuses incoming locations.
    """
    def __init__(self, drone_id, channel, position, provenance='camera_detection'):
        self.drone_id = drone_id
        self.provenance = provenance
        self.channel = channel
        self.position = position
        self.sequence = -1
        self.shared = {}
        channel.register(drone_id, self.receive, position)

    def receive(self, packet, receipt_stamp):
        report = dict(packet.payload)
        report['peer_receipt_stamp'] = receipt_stamp
        self.shared[report.get('event_id', packet.id)] = report

    def detection(self, event, now):
        if event.get('drone_id') != self.drone_id:
            raise ValueError('detection drone_id does not match subscription')
        seq = event.get('sequence')
        if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
            raise ValueError('invalid detection sequence')
        stamp = float(event['stamp'])
        confidence = float(event['confidence'])
        if not math.isfinite(stamp) or stamp < 0 or stamp > now + 0.1 or now - stamp > 5:
            raise ValueError('stale/future/nonfinite detection stamp (requires ROS sim time)')
        if not math.isfinite(confidence) or not 0 <= confidence <= 1:
            raise ValueError('invalid confidence')
        bbox = event['bbox']
        w, h = event['image_width'], event['image_height']
        if not (isinstance(w, int) and isinstance(h, int) and w > 0 and h > 0
                and len(bbox) == 4 and all(math.isfinite(float(x)) for x in bbox)
                and 0 <= bbox[0] < bbox[2] <= w and 0 <= bbox[1] < bbox[3] <= h):
            raise ValueError('invalid image dimensions/bounding box')
        if seq <= self.sequence:
            return None
        report = dict(event_id=f'{self.drone_id}:{seq}', drone_id=self.drone_id,
                      observer_stamp=stamp, confidence=confidence, bbox=bbox,
                      observer_position=self.position(), location=None,
                      position_association='latest_telemetry_at_receipt',
                      position_association_stamp=now,
                      location_source='unknown', frame='world_enu', provenance=self.provenance)
        packet = self.channel.send(self.drone_id, report, now)
        self.sequence = seq
        return packet
