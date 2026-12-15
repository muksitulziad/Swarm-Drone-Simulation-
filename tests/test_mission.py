import unittest
from swarm_search.mission import Mission, MissionConfig, Telemetry, enu_to_ned, lawnmower


class FakeClient:
    def __init__(self):
        self.data = Telemetry(heartbeat=0, position_stamp=0, position=(2, 2, 0),
                              armed=False, ekf_ready=True, guided=False)
        self.sent = []
        self.acks = {}
        self.error = None
    def snapshot(self):
        return self.data
    def command(self, name, **params):
        self.sent.append((name, params))
    def ack(self, name):
        return self.acks.pop(name, None)
    def target(self, position):
        self.sent.append(('target', position))


class MissionTests(unittest.TestCase):
    def test_route_stays_in_separate_half_and_frames_are_ned(self):
        a, b = lawnmower('drone_1'), lawnmower('drone_2')
        self.assertTrue(all(1 <= x <= 9 and 1 <= y <= 19 and z == 4 for x, y, z in a))
        self.assertTrue(all(11 <= x <= 19 and 1 <= y <= 19 and z == 4 for x, y, z in b))
        self.assertEqual(enu_to_ned((5, 8, 4), (2, 2)), (6, 3, -4))

    def test_nonblocking_guided_arm_takeoff_search_land(self):
        c = FakeClient()
        m = Mission('drone_1', c, route=[(2, 2, 4)])
        m.step(0)
        self.assertEqual(c.sent[-1][0], 'guided')
        c.acks['guided'] = 'accepted'; c.data.guided = True
        m.step(0.1)
        self.assertEqual(c.sent[-1][0], 'arm')
        c.acks['arm'] = 'accepted'; c.data.armed = True
        m.step(0.2)
        self.assertEqual(c.sent[-1], ('takeoff', {'altitude': 4.0}))
        c.acks['takeoff'] = 'accepted'
        c.data.position = (2, 2, 4)
        m.step(0.3)
        m.step(0.4)
        self.assertEqual(c.sent[-1][0], 'land')
        c.acks['land'] = 'accepted'; c.data.armed = False
        m.step(0.5)
        self.assertEqual(m.state, 'done')

    def test_rejection_lands_once_and_has_bounded_shutdown(self):
        c = FakeClient(); m = Mission('drone_1', c, config=MissionConfig(land_timeout=2))
        m.step(0)
        c.acks['guided'] = 'rejected:4'
        m.step(0.1)
        self.assertEqual(c.sent[-1][0], 'land')
        c.data.armed = True
        for t in (0.2, 0.3, 1, 3, 4):
            m.step(t)
        self.assertEqual(sum(s[0] == 'land' for s in c.sent), 1)
        self.assertEqual(m.state, 'failed')
        self.assertIn('rejected', m.failure)

    def test_readiness_and_position_and_heartbeat_timeouts(self):
        c = FakeClient(); c.data.ekf_ready = False
        m = Mission('drone_1', c, config=MissionConfig(ready_timeout=1))
        m.step(0); m.step(2)
        self.assertIn('readiness', m.failure)
        self.assertEqual(c.sent[-1][0], 'land')
        c = FakeClient(); m = Mission('drone_1', c)
        m.step(0); m.step(20)
        self.assertIn('heartbeat', m.failure)
        self.assertEqual(c.sent[-1][0], 'land')
        c = FakeClient(); m = Mission('drone_1', c)
        m.step(0)
        c.data.heartbeat = 4
        m.step(4)
        self.assertIn('position', m.failure)

    def test_failed_land_send_keeps_physics_window_until_disarm_or_deadline(self):
        client = FakeClient()
        client.data.armed = True
        def unavailable(*args, **kwargs):
            raise OSError("loopback closed")
        client.command = unavailable
        mission = Mission("drone_1", client, MissionConfig(land_timeout=2))
        mission.stop(1., "shutdown")
        mission.step(2.)
        self.assertEqual(mission.state, "landing")
        mission.step(3.1)
        self.assertEqual(mission.state, "failed")
        self.assertIn("landing unconfirmed", mission.failure)

    def test_landing_waits_for_command_ack_and_then_fails_bounded(self):
        c = FakeClient(); m = Mission('drone_1', c)
        m.state = 'search'; m.started = 0; m.deadline = 100
        c.data.position = m.route[-1]; c.data.armed = True; c.data.guided = True
        m.index = len(m.route) - 1
        m.step(0)
        c.data.armed = False
        m.step(0.1)
        self.assertEqual(m.state, 'landing')
        c.data.heartbeat = 6
        m.step(6)
        self.assertEqual(m.state, 'failed')
        self.assertIn('ACK timeout', m.failure)

    def test_detection_is_not_a_flight_target_and_keeps_location_unknown(self):
        from swarm_search.mission import SightingRelay
        from swarm_search.radio import Channel
        c = Channel(); got = []
        relay = SightingRelay('drone_1', c, lambda: (2, 2, 4))
        peer = SightingRelay('drone_2', c, lambda: (12, 2, 4))
        c.register('base', lambda p, t: got.append(p.payload))
        event = dict(drone_id='drone_1', sequence=1, stamp=0.1, confidence=0.9,
                     bbox=[1, 1, 10, 20], image_width=100, image_height=100,
                     location={'x': 19, 'y': 19, 'z': 0}, location_source='unknown')
        relay.detection(event, 0.2)
        relay.detection(event, 0.2)
        c.tick(5)
        self.assertEqual(len(got), 1)
        self.assertIsNone(got[0]['location'])
        self.assertEqual(got[0]['observer_position'], [2, 2, 4])
        self.assertEqual(got[0]['observer_stamp'], 0.1)
        self.assertEqual(got[0]['position_association'], 'latest_telemetry_at_receipt')
        self.assertEqual(got[0]['position_association_stamp'], 0.2)
        self.assertEqual(len(peer.shared), 1)
        with self.assertRaises(ValueError):
            relay.detection(dict(event, stamp=99, sequence=2), 5)


class MavlinkTests(unittest.TestCase):
    def test_single_receive_owner_filters_system_and_converts_coordinates(self):
        from swarm_search.mavlink import MavlinkClient
        from types import SimpleNamespace
        class Connection:
            def __init__(self):
                self.calls = []
                self.mav = self
            def command_long_send(self, *args): self.calls.append(('command', args))
            def set_position_target_local_ned_send(self, *args): self.calls.append(('target', args))
            def close(self): pass
        class Message(SimpleNamespace):
            def get_type(self): return self.kind
            def get_srcSystem(self): return self.sys
            def get_srcComponent(self): return 1
        connection = Connection()
        client = MavlinkClient('unused', (2, 2), connection=connection, autostart=False,
                               expected_system=1, clock=lambda: 10)
        client.handle(Message(kind='HEARTBEAT', sys=99, autopilot=3, type=2, base_mode=128, custom_mode=4))
        self.assertEqual(client.snapshot().system_id, 0)
        client.handle(Message(kind='HEARTBEAT', sys=1, autopilot=3, type=2, base_mode=128, custom_mode=4))
        client.handle(Message(kind='LOCAL_POSITION_NED', sys=99, x=900, y=900, z=900))
        self.assertIsNone(client.snapshot().position)
        client.handle(Message(kind='LOCAL_POSITION_NED', sys=1, x=6, y=3, z=-4))
        client.handle(Message(kind='EKF_STATUS_REPORT', sys=1, flags=55))
        self.assertEqual(client.snapshot().position, (5, 8, 4))
        self.assertTrue(client.snapshot().ekf_ready)
        client.command('arm')
        self.assertEqual(connection.calls[-1][1][2], 400)
        client.handle(Message(kind='COMMAND_ACK', sys=1, command=400, result=2))
        self.assertEqual(client.ack('arm'), 'rejected:2')
        client.target((5, 8, 4))
        sent = connection.calls[-1][1]
        self.assertEqual(sent[3:8], (1, 3576, 6, 3, -4))
        client.close()

    def test_real_udp_mavlink_loopback_when_optional_dependency_available(self):
        try:
            from pymavlink import mavutil
        except ImportError:
            self.skipTest('optional pymavlink is not installed')
        import socket
        import time
        from swarm_search.mavlink import MavlinkClient
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        client = MavlinkClient(f'udpin:127.0.0.1:{port}', (2, 2), expected_system=1)
        # pymavlink's Windows udpout binds the destination port; use a real
        # ephemeral UDP peer instead, so command replies cannot self-loop.
        class Peer:
            def __init__(self):
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.sock.bind(('127.0.0.1', 0))
                self.sock.settimeout(.1)
                self.mav = mavutil.mavlink.MAVLink(self, srcSystem=1, srcComponent=1)
            def write(self, data):
                return self.sock.sendto(data, ('127.0.0.1', port))
            def recv_match(self, type, blocking=True, timeout=.1):
                until = time.monotonic() + timeout
                while time.monotonic() < until:
                    try:
                        data, _ = self.sock.recvfrom(65535)
                    except socket.timeout:
                        continue
                    message = self.mav.parse_char(data)
                    if message and message.get_type() == type:
                        return message
                return None
            def close(self):
                self.sock.close()
        peer = Peer()
        try:
            peer.mav.heartbeat_send(2, 3, 128, 4, 4)
            peer.mav.local_position_ned_send(10, 6, 3, -4, 0, 0, 0)
            peer.mav.ekf_status_report_send(55, 0, 0, 0, 0, 0)
            deadline = time.monotonic() + 3
            while client.snapshot().position is None and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertEqual(client.snapshot().position, (5, 8, 4))
            self.assertIsNone(client.error)
            client.command('arm')
            command = None
            while time.monotonic() < deadline:
                msg = peer.recv_match(type='COMMAND_LONG', blocking=True, timeout=.1)
                if msg and msg.command == 400:
                    command = msg
                    break
            self.assertIsNotNone(command)
            self.assertEqual(command.target_system, 1)
            peer.mav.command_ack_send(400, 0)
            ack = None
            while time.monotonic() < deadline and ack is None:
                ack = client.ack('arm')
                time.sleep(.01)
            self.assertEqual(ack, 'accepted')
            client.target((5, 8, 4))
            target = peer.recv_match(type='SET_POSITION_TARGET_LOCAL_NED', blocking=True, timeout=2)
            self.assertIsNotNone(target)
            self.assertEqual((target.x, target.y, target.z), (6, 3, -4))
            self.assertEqual((target.coordinate_frame, target.type_mask), (1, 3576))
        finally:
            client.close()
            peer.close()
        self.assertFalse(client.thread.is_alive())

    def test_inflight_ekf_or_guided_loss_causes_single_land(self):
        c = FakeClient(); m = Mission('drone_1', c)
        m.state = 'search'; m.started = 0; m.deadline = 100
        c.data.armed = True; c.data.guided = True; c.data.ekf_ready = False
        m.step(0.1)
        self.assertEqual(c.sent[-1][0], 'land')
        self.assertIn('EKF', m.failure)


class RuntimeTests(unittest.TestCase):
    def test_sigterm_requests_bounded_shutdown_instead_of_killing_process(self):
        import signal
        from swarm_search.node import shutdown_signals
        old = signal.getsignal(signal.SIGTERM)
        with shutdown_signals() as requested:
            self.assertFalse(requested.is_set())
            signal.raise_signal(signal.SIGTERM)
            self.assertTrue(requested.is_set())
        self.assertEqual(signal.getsignal(signal.SIGTERM), old)

    def test_clock_pause_watchdog_stops_both_and_radio_uses_sim_time(self):
        import tempfile
        from pathlib import Path
        from swarm_search.base import BaseStation
        from swarm_search.runtime import CoordinatorCore
        with tempfile.TemporaryDirectory() as d:
            with BaseStation(Path(d) / 'events.jsonl') as base:
                clients = {'drone_1': FakeClient(), 'drone_2': FakeClient()}
                core = CoordinatorCore(clients, base, clock_timeout=2)
                core.advance(0.0, 0.0)
                self.assertEqual(core.channel.now, 0)
                core.advance(0.0, 3.0)
                self.assertTrue(all(c.sent[-1][0] == 'land' for c in clients.values()))
                self.assertIn('clock', core.reason)
                self.assertEqual(core.channel.now, 0)

    def test_demo_labels_synthetic_data_and_never_claims_unique_humans(self):
        import tempfile
        from pathlib import Path
        from swarm_search.demo import run_demo
        with tempfile.TemporaryDirectory() as d:
            result = run_demo(Path(d) / 'events.jsonl')
            self.assertIn('synthetic', result['mode'])
            self.assertEqual(len(result['base']['reports']), 2)
            self.assertIsNone(result['base']['unique_humans'])
            self.assertEqual(result['radio']['deliveries'], 4)
            self.assertTrue(all(r['provenance'] == 'synthetic_demo' for r in result['base']['reports']))


class CLITests(unittest.TestCase):
    def test_cli_help_and_demo_work_without_ros(self):
        import subprocess
        import sys
        import os
        import tempfile
        from pathlib import Path
        root = Path(__file__).resolve().parents[1]
        env = dict(os.environ, PYTHONPATH=str(root / 'src'))
        help_result = subprocess.run([sys.executable, '-m', 'swarm_search', 'run', '--help'],
                                     capture_output=True, text=True, env=env)
        self.assertEqual(help_result.returncode, 0, help_result.stderr)
        self.assertIn('--config', help_result.stdout)
        with tempfile.TemporaryDirectory() as d:
            result = subprocess.run([sys.executable, '-m', 'swarm_search', 'demo', '--log',
                                     str(Path(d) / 'events.jsonl')],
                                    capture_output=True, text=True, env=env)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('synthetic', result.stdout)
            self.assertEqual(len((Path(d) / 'events.jsonl').read_text().splitlines()), 2)

    def test_config_defaults_are_explicit_and_unknown_fields_rejected(self):
        import tempfile
        from pathlib import Path
        from swarm_search.cli import load_config
        mission, radio, runtime = load_config(None)
        self.assertEqual(mission.altitude, 4)
        self.assertIn('14550', runtime.endpoint_1)
        self.assertIn('14560', runtime.endpoint_2)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'config.json'
            path.write_text('{"world": {}}')
            with self.assertRaises(ValueError):
                load_config(path)


if __name__ == '__main__':
    unittest.main()
