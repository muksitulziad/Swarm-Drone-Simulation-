"""Independent pymavlink clients with exactly one receive owner per socket.

Only this module's constructor imports pymavlink. The reader owns recv_match;
all outbound packing is serialized. State/ACK reads never consume the socket.
"""
from dataclasses import replace
import math
import threading
import time
from .mission import Telemetry, enu_to_ned

COMMANDS = {'guided': 176, 'arm': 400, 'takeoff': 22, 'land': 21}


class MavlinkClient:
    def __init__(self, endpoint, spawn, source_system=250, connection=None,
                 autostart=True, clock=time.monotonic, expected_system=None):
        self.expected_system = expected_system
        if connection is None:
            from pymavlink import mavutil
            connection = mavutil.mavlink_connection(endpoint, source_system=source_system,
                                                    source_component=190, autoreconnect=False)
        self.connection = connection
        self.spawn = spawn
        self.clock = clock
        self.lock = threading.RLock()
        self.send_lock = threading.RLock()
        self.data = Telemetry()
        self.acks = {}
        self.error = None
        self.stop_event = threading.Event()
        self.thread = None
        self.component = 1
        self.streams_requested = False
        if autostart:
            self.thread = threading.Thread(target=self._receive, daemon=True,
                                           name=f'mavlink-{endpoint}')
            self.thread.start()

    def snapshot(self):
        with self.lock:
            data = replace(self.data)
        # EKF flags must remain fresh; a historic ready flag is insufficient.
        if self.clock() - data.ekf_stamp > 5:
            data.ekf_ready = False
        return data

    def _receive(self):
        last_heartbeat = -math.inf
        try:
            while not self.stop_event.is_set():
                now = self.clock()
                if now - last_heartbeat >= 1:
                    with self.send_lock:
                        # MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, MAV_STATE_ACTIVE.
                        self.connection.mav.heartbeat_send(6, 8, 0, 0, 4)
                    last_heartbeat = now
                msg = self.connection.recv_match(blocking=True, timeout=0.1)
                if msg is not None:
                    self.handle(msg)
        except Exception as exc:
            # Preserve worker failures for the mission safety state machine.
            with self.lock:
                self.error = exc

    def handle(self, msg):
        kind, now = msg.get_type(), self.clock()
        sysid, compid = msg.get_srcSystem(), msg.get_srcComponent()
        request_streams = False
        with self.lock:
            if kind == 'HEARTBEAT' and not self.data.system_id:
                if (msg.autopilot == 8 or msg.type == 6 or compid != 1
                        or (self.expected_system is not None and sysid != self.expected_system)):
                    return
                self.data.system_id = sysid
                self.component = compid
            if sysid != self.data.system_id or compid != self.component:
                return
            if kind == 'HEARTBEAT':
                self.data.heartbeat = now
                self.data.armed = bool(msg.base_mode & 128)
                self.data.guided = msg.custom_mode == 4
                if not self.streams_requested:
                    self.streams_requested = True
                    request_streams = True
            elif kind == 'LOCAL_POSITION_NED':
                if not all(math.isfinite(x) for x in (msg.x, msg.y, msg.z)):
                    raise ValueError('nonfinite local position')
                self.data.position = (self.spawn[0] + msg.y, self.spawn[1] + msg.x, -msg.z)
                self.data.position_stamp = now
            elif kind == 'EKF_STATUS_REPORT':
                self.data.ekf_ready = (msg.flags & 55) == 55 and not (msg.flags & 1024)
                self.data.ekf_stamp = now
            elif kind == 'COMMAND_ACK' and msg.command in COMMANDS.values():
                self.acks[msg.command] = ('accepted' if msg.result == 0 else
                                           'in_progress' if msg.result == 5 else
                                           f'rejected:{msg.result}')
        if request_streams:
            # Local NED 10Hz, EKF flags 2Hz, SYS_STATUS 1Hz.
            for message_id, interval in ((32, 100000), (193, 500000), (1, 1000000)):
                self._send_command(511, (message_id, interval, 0, 0, 0, 0, 0))

    def _send_command(self, command, params):
        with self.lock:
            system, component = self.data.system_id, self.component
        if not system:
            raise RuntimeError('no autopilot heartbeat')
        with self.send_lock:
            self.connection.mav.command_long_send(system, component, command, 0, *params)

    def command(self, name, **params):
        command = COMMANDS[name]
        with self.lock:
            self.acks.pop(command, None)
        arguments = {
            'guided': (1, 4, 0, 0, 0, 0, 0),
            'arm': (1, 0, 0, 0, 0, 0, 0),
            'land': (0, 0, 0, 0, 0, 0, 0),
            # lat/lon zero: take off at current position. Alt is relative home.
            'takeoff': (0, 0, 0, 0, 0, 0, params.get('altitude', 4.0)),
        }[name]
        self._send_command(command, arguments)

    def ack(self, name):
        with self.lock:
            return self.acks.pop(COMMANDS[name], None)

    def target(self, position):
        n, e, d = enu_to_ned(position, self.spawn)
        with self.lock:
            system, component = self.data.system_id, self.component
        if not system:
            raise RuntimeError('cannot set target without heartbeat')
        with self.send_lock:
            # Frame LOCAL_NED (1), position-only mask 0xDF8 (3576).
            self.connection.mav.set_position_target_local_ned_send(
                0, system, component, 1, 3576, n, e, d, 0, 0, 0, 0, 0, 0, 0, 0)

    def close(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=2)
            if self.thread.is_alive():
                raise RuntimeError('MAVLink reader did not stop')
        self.connection.close()
