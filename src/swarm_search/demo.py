"""Synthetic offline radio smoke demo: NOT camera or flight validation."""
from .base import BaseStation
from .mission import SightingRelay
from .radio import Channel, RadioConfig


def run_demo(log_path, seed=42):
    with BaseStation(log_path) as base:
        channel = Channel(RadioConfig(seed=seed))
        one = SightingRelay('drone_1', channel, lambda: (2, 8, 4), provenance='synthetic_demo')
        two = SightingRelay('drone_2', channel, lambda: (12, 8, 4), provenance='synthetic_demo')
        channel.register('base', base.receive, lambda: (10, 0.6, 0))
        for relay in (one, two):
            # Deliberately simultaneous: demonstrate collision and seeded backoff.
            relay.detection(dict(drone_id=relay.drone_id, sequence=1, stamp=0,
                                 confidence=0.9, bbox=[100, 100, 150, 250],
                                 image_width=640, image_height=480,
                                 location=None, location_source='unknown'), 0)
        channel.tick(60)
        return {'mode': 'synthetic DEMO ONLY - not vision or flight validation',
                'radio_time': 'explicit synthetic simulation seconds (not wall realtime)',
                'base': base.snapshot(), 'radio': dict(channel.metrics),
                'peers': {'drone_1': len(one.shared), 'drone_2': len(two.shared)}}
