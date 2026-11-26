"""Deterministic shared-channel LoRa approximation, not a hardware PHY model.

Times are supplied by the caller (ROS simulation seconds in the coordinator).
CR is the coding-rate denominator offset 1..4 (4/5..4/8). No capture effect,
propagation delay or regulatory duty-cycle model. Broadcast repetitions are
bounded; successful recipients deduplicate. There is no out-of-band delivery.
"""
from dataclasses import dataclass, field
import heapq
import json
import math
import random


@dataclass(frozen=True)
class RadioConfig:
    sf: int = 7
    bandwidth: float = 125000.0
    coding_rate: int = 1
    preamble: int = 8
    retries: int = 3
    backoff: float = 0.4
    seed: int = 42
    range_m: float = 0.0
    loss_probability: float = 0.0
    max_payload: int = 1024
    max_pending: int = 256

    def __post_init__(self):
        if any(not math.isfinite(v) for v in vars(self).values()):
            raise ValueError('radio settings must be finite')
        for name in ('sf', 'coding_rate', 'preamble', 'retries', 'seed', 'max_payload', 'max_pending'):
            if not isinstance(getattr(self, name), int) or isinstance(getattr(self, name), bool):
                raise ValueError(name + ' must be an integer')
        if self.preamble < 0:
            raise ValueError('negative preamble')
        if not 6 <= self.sf <= 12 or self.bandwidth <= 0 or not 1 <= self.coding_rate <= 4:
            raise ValueError('invalid LoRa modulation')
        if self.retries < 0 or self.backoff <= 0 or not 0 <= self.loss_probability <= 1:
            raise ValueError('invalid retry/loss configuration')
        if self.range_m < 0 or self.max_payload < 1 or self.max_pending < 1:
            raise ValueError('invalid radio bounds')


def airtime(size, config):
    """Explicit header, CRC on, low data-rate optimization when symbol >16ms."""
    symbol = 2 ** config.sf / config.bandwidth
    de = int(symbol >= 0.016)
    payload_symbols = 8 + max(0, math.ceil((8 * size - 4 * config.sf + 28 + 16) /
                                           (4 * (config.sf - 2 * de)))) * (config.coding_rate + 4)
    return (config.preamble + 4.25 + payload_symbols) * symbol


@dataclass(frozen=True)
class Packet:
    id: str
    sender: str
    payload: dict
    size: int
    created: float


@dataclass
class Transmission:
    packet: Packet
    start: float
    end: float
    attempt: int
    failed: set = field(default_factory=set)


class Channel:
    def __init__(self, config=None):
        self.config = config or RadioConfig()
        self.rng = random.Random(self.config.seed)
        self.endpoints = {}
        self.positions = {}
        self.seen = {}
        self.events = []
        self.active = []
        self.now = 0.0
        self.serial = 0
        self.sequence = 0
        self.pending = 0
        self.metrics = dict(transmissions=0, deliveries=0, collisions=0,
                            half_duplex=0, drops=0, duplicates=0, exhausted=0)

    def register(self, name, callback, position=lambda: None):
        if name in self.endpoints:
            raise ValueError('endpoint already registered: ' + name)
        self.endpoints[name] = callback
        self.positions[name] = position
        self.seen[name] = set()

    def _schedule(self, when, kind, value):
        self.serial += 1
        heapq.heappush(self.events, (when, kind, self.serial, value))

    def send(self, sender, payload, now):
        if sender not in self.endpoints:
            raise ValueError('unknown sender')
        if not math.isfinite(now) or now < self.now:
            raise ValueError('radio time must be finite and monotonic')
        if self.pending >= self.config.max_pending:
            raise BufferError('radio pending limit reached')
        # Freeze data through JSON, matching the wire and preventing aliasing.
        encoded = json.dumps(payload, separators=(',', ':'), allow_nan=False)
        size = len(encoded.encode('utf8'))
        if size > self.config.max_payload:
            raise ValueError('radio payload too large')
        self.sequence += 1
        p = Packet(f'{sender}:{self.sequence}', sender, json.loads(encoded), size, now)
        self.pending += 1
        self._schedule(now, 1, (p, 0))
        return p

    def tick(self, now):
        if not math.isfinite(now) or now < self.now:
            raise ValueError('radio time moved backwards; restart the coordinator after /clock reset')
        while self.events and self.events[0][0] <= now:
            at, kind, _, value = heapq.heappop(self.events)
            self.now = at
            if kind == 1:
                self._start(value[0], value[1], at)
            else:
                self._finish(value, at)
        self.now = now

    def _start(self, p, attempt, at):
        # A node cannot transmit two packets simultaneously: local queueing.
        busy = [t.end for t in self.active if t.packet.sender == p.sender]
        if busy:
            self._schedule(max(busy), 1, (p, attempt))
            return
        t = Transmission(p, at, at + airtime(p.size, self.config), attempt)
        for other in self.active:
            for rx in self.endpoints:
                if rx != p.sender and rx not in t.failed:
                    t.failed.add(rx)
                    self.metrics['half_duplex' if rx == other.packet.sender else 'collisions'] += 1
                if rx != other.packet.sender and rx not in other.failed:
                    other.failed.add(rx)
                    self.metrics['half_duplex' if rx == p.sender else 'collisions'] += 1
        self.active.append(t)
        self.metrics['transmissions'] += 1
        self._schedule(t.end, 0, t)

    def _finish(self, t, at):
        self.active.remove(t)
        p = t.packet
        for name, callback in self.endpoints.items():
            if name == p.sender or name in t.failed:
                continue
            a, b = self.positions[p.sender](), self.positions[name]()
            too_far = (self.config.range_m > 0 and a is not None and b is not None
                       and math.dist(a, b) > self.config.range_m)
            if too_far or self.rng.random() < self.config.loss_probability:
                self.metrics['drops'] += 1
                continue
            if p.id in self.seen[name]:
                self.metrics['duplicates'] += 1
                continue
            self.seen[name].add(p.id)
            self.metrics['deliveries'] += 1
            callback(p, at)
        recipients = set(self.endpoints) - {p.sender}
        missing = any(p.id not in self.seen[r] for r in recipients)
        if missing and t.attempt < self.config.retries:
            # Scale contention slots with actual packet airtime; a fixed tiny
            # slot at high SF otherwise deterministically re-collides long frames.
            slot = max(self.config.backoff, 2 * airtime(p.size, self.config))
            delay = slot * (2 ** t.attempt) * self.rng.uniform(0.5, 1.5)
            self._schedule(at + delay, 1, (p, t.attempt + 1))
        else:
            self.pending -= 1
            if missing:
                self.metrics['exhausted'] += 1
