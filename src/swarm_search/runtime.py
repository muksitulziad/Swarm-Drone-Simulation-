"""ROS-independent orchestration: simulation radio clock, wall safety clock."""
import math
from .mission import Mission, SightingRelay
from .radio import Channel


class CoordinatorCore:
    def __init__(self, clients, base, mission_config=None, radio_config=None,
                 clock_timeout=15.0, base_position=(10, 0.6, 0)):
        if set(clients) != {'drone_1', 'drone_2'}:
            raise ValueError('exactly drone_1 and drone_2 are required')
        if not math.isfinite(clock_timeout) or clock_timeout <= 0:
            raise ValueError('clock_timeout must be finite positive')
        self.clients = clients
        self.missions = {n: Mission(n, c, mission_config) for n, c in clients.items()}
        self.channel = Channel(radio_config)
        self.relays = {n: SightingRelay(n, self.channel, lambda c=c: c.snapshot().position)
                       for n, c in clients.items()}
        self.channel.register('base', base.receive, lambda: base_position)
        self.clock_timeout = clock_timeout
        self.sim_now = None
        self.last_advance_wall = None
        self.reason = None
        self.started = False

    @property
    def finished(self):
        return all(m.state in m.terminal for m in self.missions.values())

    def stop(self, wall_now, reason):
        self.reason = self.reason or reason
        for m in self.missions.values():
            m.stop(wall_now, reason)

    def advance(self, sim_now, wall_now):
        if self.last_advance_wall is None:
            self.last_advance_wall = wall_now
        if sim_now is not None and (not math.isfinite(sim_now) or sim_now < 0):
            self.stop(wall_now, 'invalid simulation clock')
        elif sim_now is not None and (self.sim_now is None or sim_now > self.sim_now):
            self.last_advance_wall = wall_now
            self.sim_now = sim_now
            if not self.reason:
                self.channel.tick(sim_now)
        elif sim_now is not None and self.sim_now is not None and sim_now < self.sim_now:
            self.stop(wall_now, 'simulation clock reset; restart required')
        if wall_now - self.last_advance_wall > self.clock_timeout:
            self.stop(wall_now, 'simulation clock missing/paused watchdog')
        if self.sim_now is not None or self.reason:
            self.started = True
            for mission in self.missions.values():
                mission.step(wall_now)
            fault = next((m.failure for m in self.missions.values() if m.failure), None)
            if fault:
                self.stop(wall_now, fault)
        ids = [c.snapshot().system_id for c in self.clients.values()]
        if all(ids) and ids[0] == ids[1]:
            self.stop(wall_now, 'duplicate autopilot system IDs')

    def detection(self, drone_id, event):
        if self.reason or self.sim_now is None:
            raise ValueError('sighting rejected: coordinator stopped or /clock unavailable')
        return self.relays[drone_id].detection(event, self.sim_now)

    def status(self):
        return {'sim_time': self.sim_now, 'reason': self.reason,
                'missions': {n: {'state': m.state, 'waypoint': m.index, 'failure': m.failure}
                             for n, m in self.missions.items()},
                'radio': dict(self.channel.metrics),
                'peer_sightings': {n: len(r.shared) for n, r in self.relays.items()}}
