"""ROS 2 adapter; importable and --help usable without ROS installed."""
import argparse
import json
from concurrent.futures import ThreadPoolExecutor


def build_parser():
    parser = argparse.ArgumentParser(description='Pixel-only camera person detection; host inference software proxy')
    parser.add_argument('--backend', choices=('hog','tflite'), default='hog')
    parser.add_argument('--model', default='models/efficientdet_lite0.tflite')
    parser.add_argument('--drone-ids', nargs='+', default=['drone_1','drone_2'])
    parser.add_argument('--camera-topics', nargs='+', default=['/drone_1/camera/image_raw','/drone_2/camera/image_raw'])
    parser.add_argument('--rate-hz', type=float, default=5.)
    parser.add_argument('--inference-delay', type=float, default=.2, help='Extra ROS-clock seconds AFTER inference completes')
    parser.add_argument('--consecutive', type=int, default=3)
    parser.add_argument('--confidence', type=float, default=.5)
    parser.add_argument('--max-frame-age', type=float, default=1.)
    parser.add_argument('--threads', type=int, default=2, help='TFLite CPU threads per camera')
    parser.add_argument('--shared-detector', action='store_true',
                        help='Process both camera streams serially with one detector allocation')
    parser.add_argument('--use-sim-time', action=argparse.BooleanOptionalAction, default=True)
    return parser


def main(argv=None):
    parser = build_parser()
    args, ros_args = parser.parse_known_args(argv)
    if len(args.drone_ids) != len(args.camera_topics) or len(set(args.drone_ids)) != len(args.drone_ids):
        parser.error('Provide one unique --drone-ids entry per --camera-topics entry')
    if not 0 <= args.confidence <= 1 or args.threads < 1:
        parser.error('confidence must be [0,1] and threads >= 1')
    if ros_args and ros_args[0] != '--ros-args':
        parser.error(f'Unknown arguments: {ros_args}')
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import Image
        from std_msgs.msg import Float64, String
    except ImportError as exc:
        parser.exit(2, f'ROS 2 rclpy/sensor_msgs/std_msgs required: {exc}\nSource the installed ROS distribution setup.bash.\n')
    from .images import image_to_rgb
    from .detectors import HOGDetector, TFLiteDetector
    from .pipeline import Pipeline

    class VisionNode(Node):
        def __init__(self):
            super().__init__('swarm_vision', parameter_overrides=[Parameter('use_sim_time', value=args.use_sim_time)])
            workers = 1 if args.shared_detector else len(args.drone_ids)
            self.pool = ThreadPoolExecutor(max_workers=workers, thread_name_prefix='vision')
            self.pipelines = []
            self.publishers_by_drone = {}
            self.camera_subscriptions = []
            self.health = {}
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            detector = None
            for drone,topic in zip(args.drone_ids,args.camera_topics):
                if detector is None or not args.shared_detector:
                    detector = HOGDetector(args.confidence) if args.backend == 'hog' else TFLiteDetector(args.model,args.confidence,args.threads)
                pipeline = Pipeline(drone, detector, self.pool, args.rate_hz,args.inference_delay,
                                    args.consecutive,args.max_frame_age)
                self.pipelines.append(pipeline)
                self.publishers_by_drone[drone] = self.create_publisher(String, f'/{drone}/detections', 10)
                self.health[drone] = self.create_publisher(Float64, f"/{drone}/inference_stamp", 1)
                def receive(msg, pipeline=pipeline):
                    try:
                        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
                        pipeline.offer(image_to_rgb(msg), stamp)
                    except (ValueError,TypeError) as exc:
                        self.get_logger().warning(str(exc), throttle_duration_sec=5.)
                self.camera_subscriptions.append(self.create_subscription(Image,topic,receive,qos))
            self.timer = self.create_timer(.01, self.update)
            self.get_logger().info(f'{args.backend}: pixels only; capture stamp retained; extra delay {args.inference_delay}s; no localization/identity')

        def update(self):
            now = self.get_clock().now().nanoseconds*1e-9
            for pipeline in self.pipelines:
                for event in pipeline.tick(now):
                    msg = String()
                    msg.data = json.dumps(event, allow_nan=False, separators=(',',':'))
                    self.publishers_by_drone[pipeline.drone_id].publish(msg)
                    self.get_logger().info(f'{pipeline.drone_id} sequence={event["sequence"]} capture={event["stamp"]:.6f} emit={now:.6f}')
                if pipeline.completed_stamp is not None:
                    self.health[pipeline.drone_id].publish(Float64(data=pipeline.completed_stamp))
                if pipeline.last_error:
                    self.health[pipeline.drone_id].publish(Float64(data=float("nan")))
                    self.get_logger().error(pipeline.last_error, throttle_duration_sec=5.)
                    pipeline.last_error = None

        def destroy_node(self):
            self.pool.shutdown(wait=True, cancel_futures=True)
            return super().destroy_node()

    rclpy.init(args=ros_args)
    node = None
    try:
        node = VisionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
