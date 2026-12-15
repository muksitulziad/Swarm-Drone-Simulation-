"""Command line and explicit, independently versioned core settings."""
import argparse
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import sys
from .mission import MissionConfig
from .radio import RadioConfig


@dataclass(frozen=True)
class RuntimeConfig:
    endpoint_1: str = 'udpin:127.0.0.1:14550'
    endpoint_2: str = 'udpin:127.0.0.1:14560'
    log_path: str = 'logs/events.jsonl'
    http_enabled: bool = True
    http_host: str = '127.0.0.1'
    http_port: int = 8080
    clock_timeout: float = 15.0
    max_wall_time: float = 1200.0

    def __post_init__(self):
        if self.endpoint_1 == self.endpoint_2:
            raise ValueError('autopilot endpoints must be independent')
        if not isinstance(self.http_port, int) or not 0 <= self.http_port <= 65535:
            raise ValueError('invalid HTTP port')
        if any(not math.isfinite(t) or t <= 0 for t in (self.clock_timeout, self.max_wall_time)):
            raise ValueError('runtime timeouts must be finite positive')


def load_config(path):
    data = {} if path is None else json.loads(Path(path).read_text(encoding='utf8'))
    if not isinstance(data, dict) or set(data) - {'mission', 'radio', 'runtime'}:
        raise ValueError('core config accepts only mission, radio, runtime objects; '
                         'config/default.json is simulator contract metadata, not this CLI schema')
    try:
        return (MissionConfig(**data.get('mission', {})), RadioConfig(**data.get('radio', {})),
                RuntimeConfig(**data.get('runtime', {})))
    except TypeError as exc:
        raise ValueError('unknown setting or non-object configuration section: ' + str(exc)) from exc


def parser():
    p = argparse.ArgumentParser(description='Two-drone simulation mission and simulated LoRa core')
    commands = p.add_subparsers(dest='command', required=True)
    run = commands.add_parser('run', help='ROS2 coordinator + independent MAVLink clients (needs ROS2/pymavlink)',
                              description='Run swarm_coordinator. Requires /clock and JSON String '
                              '/drone_N/detections. Radio uses simulation seconds; watchdogs use wall time.')
    run.add_argument('--config', type=Path, help='optional JSON with mission/radio/runtime objects; '
                     'uses built-in defaults when omitted (not config/default.json metadata)')
    run.add_argument('--endpoint-1', help='MAVLink endpoint; default udpin:127.0.0.1:14550')
    run.add_argument('--endpoint-2', help='MAVLink endpoint; default udpin:127.0.0.1:14560')
    run.add_argument('--log', help='delivered-event JSONL path (default logs/events.jsonl)')
    run.add_argument('--http-port', type=int, help='dashboard port (default 8080; 0 selects ephemeral)')
    run.add_argument('--no-http', action='store_true', help='disable localhost dashboard')
    demo = commands.add_parser('demo', help='synthetic offline smoke demo; NOT vision or flight validation')
    demo.add_argument('--log', default='logs/demo_events.jsonl', help='synthetic event JSONL output')
    demo.add_argument('--seed', type=int, default=42, help='deterministic contention/loss seed')
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    try:
        if args.command == 'demo':
            from .demo import run_demo
            print(json.dumps(run_demo(args.log, args.seed), indent=2))
            return 0
        mission, radio, runtime = load_config(args.config)
        overrides = {}
        for arg, field in (('endpoint_1', 'endpoint_1'), ('endpoint_2', 'endpoint_2'),
                           ('log', 'log_path'), ('http_port', 'http_port')):
            if getattr(args, arg) is not None:
                overrides[field] = getattr(args, arg)
        if args.no_http:
            overrides['http_enabled'] = False
        runtime = replace(runtime, **overrides)
        from .node import run_ros
        return run_ros(mission, radio, runtime)
    except ImportError as exc:
        print('Runtime dependency missing: ' + str(exc) + '. Source the installed ROS 2 setup.bash and '
              'install this project with [flight]; demo needs only Python stdlib.', file=sys.stderr)
        return 2
    except (ValueError, OSError, RuntimeError) as exc:
        print('swarm_search: ' + str(exc), file=sys.stderr)
        return 2
