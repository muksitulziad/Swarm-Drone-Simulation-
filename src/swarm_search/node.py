"""ROS adapter. No rclpy or pymavlink import until run_ros is invoked."""
import json
import math
import time
import signal
import threading
from contextlib import contextmanager
from .base import BaseStation
from .mavlink import MavlinkClient
from .mission import SPAWNS
from .runtime import CoordinatorCore


@contextmanager
def shutdown_signals():
    requested = threading.Event()
    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    for sig in previous:
        signal.signal(sig, lambda *_: requested.set())
    try:
        yield requested
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def perception_ready(names, health, sim_now, wall_now, timeout):
    return sim_now is not None and all(
        name in health and -0.5 <= sim_now - health[name][0] <= timeout
        and wall_now - health[name][1] <= timeout for name in names)


def mission_status(core, clients, health):
    result = core.status()
    result["last_inference_sim_stamp"] = {name: pair[0] for name, pair in health.items()}
    for name, client in clients.items():
        data = client.snapshot()
        result["missions"][name].update(system_id=data.system_id, armed=data.armed,
                                        observer_position=data.position)
    return result


def run_ros(mission_config, radio_config, settings):
    with shutdown_signals() as requested:
        return _run_ros(mission_config, radio_config, settings, requested)


def _run_ros(mission_config, radio_config, settings, shutdown_requested):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Float64, String

    # Disable rclpy's signal handler: Python KeyboardInterrupt leaves the ROS
    # context usable while a bounded LAND sequence drains in finally.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    clients = {}
    node = None
    core = None
    base = None
    clock_value = [None]
    health = {}
    exit_code = 0
    try:
        node = Node('swarm_coordinator', parameter_overrides=[Parameter('use_sim_time', value=True)])
        base = BaseStation(settings.log_path)
        if settings.http_enabled:
            url = base.start_http(settings.http_host, settings.http_port)
            node.get_logger().info('Delivered-only dashboard: ' + url)
        for i, endpoint in enumerate((settings.endpoint_1, settings.endpoint_2), 1):
            name = f'drone_{i}'
            clients[name] = MavlinkClient(endpoint, SPAWNS[name], source_system=249 + i,
                                          expected_system=i)
        core = CoordinatorCore(clients, base, mission_config, radio_config, settings.clock_timeout)

        def clock_callback(msg):
            clock_value[0] = msg.clock.sec + msg.clock.nanosec * 1e-9

        def detection_callback(msg, name):
            try:
                if len(msg.data) > 16384:
                    raise ValueError('detection message exceeds size limit')
                event = json.loads(msg.data)
                if not isinstance(event, dict):
                    raise ValueError('detection must be a JSON object')
                # Advance channel to the latest /clock before enqueuing events.
                if not ready or core.reason:
                    return
                core.advance(clock_value[0], time.monotonic())
                core.detection(name, event)
            except (ValueError, KeyError, TypeError, OverflowError, BufferError) as exc:
                node.get_logger().warning(f'Rejected {name} detection: {exc}')

        subscriptions = [node.create_subscription(Clock, '/clock', clock_callback, qos_profile_sensor_data)]
        ready = False

        def report(msg, name):
            now = time.monotonic()
            if not math.isfinite(msg.data):
                core.stop(now, f'{name} inference error')
            elif name not in health or msg.data > health[name][0]:
                health[name] = (msg.data, now)

        for name in clients:
            subscriptions.append(node.create_subscription(
                Float64, f'/{name}/inference_stamp', lambda msg, name=name: report(msg, name), 1))
            subscriptions.append(node.create_subscription(
                String, f'/{name}/detections',
                lambda msg, name=name: detection_callback(msg, name), 10))
        started = time.monotonic()
        last_status = started
        node.get_logger().info('Radio/detection clock: ROS /clock; safety watchdog: wall monotonic. '
                               'Slow/paused simulation can trigger wall timeouts; not a physical realtime radio.')
        while rclpy.ok() and not core.finished and not shutdown_requested.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
            wall_now = time.monotonic()
            fresh = perception_ready(clients, health, clock_value[0], wall_now, settings.clock_timeout)
            if fresh:
                ready = True
            elif ready or wall_now - started > settings.clock_timeout:
                core.stop(wall_now, 'perception missing or stale')
            if ready or core.reason:
                core.advance(clock_value[0], wall_now)
            if wall_now - started > settings.max_wall_time:
                core.stop(wall_now, 'overall mission wall timeout')
            if wall_now - last_status >= 5:
                node.get_logger().info(json.dumps(mission_status(core, clients, health)))
                last_status = wall_now
        if shutdown_requested.is_set():
            exit_code = 130
        elif core.reason or any(m.state == 'failed' for m in core.missions.values()):
            exit_code = 1
    except KeyboardInterrupt:
        exit_code = 130
    finally:
        # Bounded, independent of /clock and ROS executor state. The MAVLink
        # readers remain active to confirm disarm even after ROS shutdown.
        if core:
            if not core.finished:
                core.stop(time.monotonic(), 'coordinator shutdown')
            deadline = time.monotonic() + mission_config.land_timeout + 0.2
            while not core.finished and time.monotonic() <= deadline:
                if rclpy.ok() and node is not None:
                    rclpy.spin_once(node, timeout_sec=0)
                    core.advance(clock_value[0], time.monotonic())
                else:
                    for mission in core.missions.values():
                        mission.step(time.monotonic())
                time.sleep(0.05)
            if node:
                node.get_logger().info('Final mission status: ' + json.dumps(mission_status(core, clients, health)))
        close_errors = []
        for client in clients.values():
            try:
                client.close()
            except (OSError, RuntimeError) as exc:
                close_errors.append(str(exc))
        if base:
            base.close()
        if node:
            for error in close_errors:
                node.get_logger().error('MAVLink close: ' + error)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if close_errors:
            exit_code = 1
    return exit_code
