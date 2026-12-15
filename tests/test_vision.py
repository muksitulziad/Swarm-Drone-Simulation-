"""Unit tests: synthetic pixels/tensors are not detector accuracy validation."""
from types import SimpleNamespace
import numpy as np
import pytest


def test_raw_rgb_stride_and_endian():
    from swarm_vision.images import image_to_rgb
    msg = SimpleNamespace(width=2, height=1, step=8, encoding='bgr8',
                          is_bigendian=1, data=bytes([3,2,1,6,5,4,99,99]))
    assert image_to_rgb(msg).tolist() == [[[1,2,3],[4,5,6]]]
    msg.encoding = 'rgb8'
    assert image_to_rgb(msg)[0,0].tolist() == [3,2,1]
    msg.data = b'bad'
    with pytest.raises(ValueError):
        image_to_rgb(msg)


def test_postprocessed_tflite_person_boxes_and_quantization():
    from swarm_vision.detectors import decode_detections, dequantize
    # Synthetic TFLite_Detection_PostProcess output: y1,x1,y2,x2; class 0=person.
    boxes = np.array([[[.1,.2,.9,.8], [0,0,1,1], [0,0,1,1]]])
    classes = np.array([[0,1,0]])
    scores = np.array([[.9,.99,.1]])
    found = decode_detections(boxes, classes, scores, np.array([3]), 200, 100, .5)
    assert len(found) == 1
    assert found[0].bbox == pytest.approx((40,10,160,90))
    assert found[0].confidence == pytest.approx(.9)
    assert dequantize(np.array([10], dtype=np.uint8), {'quantization': (.1, 5)}).tolist() == [.5]


def test_hog_blank_image_is_real_pixel_inference():
    from swarm_vision.detectors import HOGDetector
    assert HOGDetector().detect(np.zeros((256,128,3), dtype=np.uint8)) == []


def test_pipeline_latest_delay_capture_stamp_and_debounce():
    from concurrent.futures import Future
    from swarm_vision.pipeline import Pipeline
    from swarm_vision.detectors import Detection
    class ManualExecutor:
        def submit(self, fn, pixels):
            self.future = Future()
            return self.future
    executor = ManualExecutor()
    p = Pipeline('drone_1', SimpleNamespace(detect=lambda pixels: []), executor, hz=5, delay=.2, consecutive=2)
    pixels = np.zeros((100,200,3), dtype=np.uint8)
    p.offer(pixels, 10.)
    p.offer(pixels, 10.1)  # latest wins, never infer the older capture
    assert p.tick(10.1) == []
    d = Detection(.9, (20.,10.,80.,90.))
    executor.future.set_result([d])
    assert p.tick(10.11) == []
    assert p.tick(10.32) == []  # observation one is not an event
    p.offer(pixels, 10.4)
    p.tick(10.4)
    executor.future.set_result([d])
    assert p.tick(10.41) == []
    events = p.tick(10.62)
    assert len(events) == 1
    assert events[0] == dict(drone_id='drone_1', sequence=1, stamp=10.4,
        confidence=.9, bbox=[20.,10.,80.,90.], image_width=200, image_height=100,
        location=None, location_source='unknown')
    p.offer(pixels, 10.7)
    p.tick(10.7)
    executor.future.set_result([d])
    p.tick(10.71)
    assert p.tick(10.92) == []  # same visible person isn't a unique new person


def test_pipeline_stale_frame_rejected_and_clock_reset():
    from concurrent.futures import ThreadPoolExecutor
    from swarm_vision.pipeline import Pipeline
    class NeverDetector:
        def detect(self, pixels):
            raise AssertionError('stale frames must not be inferred')
    with ThreadPoolExecutor(1) as executor:
        p = Pipeline('drone_2', NeverDetector(), executor)
        p.offer(np.zeros((10,10,3), dtype=np.uint8), 1.)
        assert p.tick(5.) == []
        assert p.latest is None
        assert p.tick(0.) == []


def test_cli_help_without_ros():
    from swarm_vision.node import build_parser
    args = build_parser().parse_args([])
    assert args.backend == 'hog'
    assert args.inference_delay == .2
    assert args.camera_topics == ['/drone_1/camera/image_raw', '/drone_2/camera/image_raw']


def test_downloader_rejects_wrong_model_bytes():
    import importlib.util
    from pathlib import Path
    path = Path(__file__).parents[1] / 'scripts' / 'download_detector.py'
    spec = importlib.util.spec_from_file_location('download_detector', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with pytest.raises(ValueError, match='SHA-256'):
        module.verify_model_bytes(b'not a model')


@pytest.mark.parametrize('encoding,raw,expected', [
    ('rgba8',[1,2,3,255],[1,2,3]), ('bgra8',[3,2,1,255],[1,2,3]),
    ('mono8',[17],[17,17,17])])
def test_other_eight_bit_encodings(encoding,raw,expected):
    from swarm_vision.images import image_to_rgb
    msg = SimpleNamespace(width=1,height=1,step=len(raw),encoding=encoding,
                          is_bigendian=0,data=bytes(raw))
    assert image_to_rgb(msg)[0,0].tolist() == expected


def test_unsupported_sixteen_bit_is_not_silently_byte_swapped():
    from swarm_vision.images import image_to_rgb
    msg = SimpleNamespace(width=1,height=1,step=2,encoding='mono16',
                          is_bigendian=1,data=b'\x00\x01')
    with pytest.raises(ValueError, match='encoding'):
        image_to_rgb(msg)


def test_pipeline_rate_limit_and_failure_reset():
    from concurrent.futures import Future
    from swarm_vision.pipeline import Pipeline
    class Executor:
        def __init__(self): self.calls = 0
        def submit(self, fn, pixels):
            self.calls += 1
            self.future = Future()
            return self.future
    executor = Executor()
    p = Pipeline('drone_1', SimpleNamespace(detect=lambda x: []), executor,
                 hz=2, delay=0, consecutive=2)
    pixels = np.zeros((128,64,3), dtype=np.uint8)
    p.offer(pixels, 1.)
    p.tick(1.)
    executor.future.set_exception(RuntimeError('test inference failure'))
    p.offer(pixels, 1.1)
    assert p.tick(1.1) == []
    assert executor.calls == 1
    assert p.last_error == 'test inference failure'
    p.offer(pixels, 1.5)
    p.tick(1.5)
    assert executor.calls == 2
    executor.future.set_result([])
    p.tick(1.51)
    assert p.hits == 0


def test_postprocess_clips_boxes_and_rejects_nonfinite():
    from swarm_vision.detectors import decode_detections
    boxes = [[[-.1,-.2,1.1,1.2],[0,0,1,1],[0,0,float('nan'),1]]]
    found = decode_detections(boxes, [[0,0,0]], [[.8,float('nan'),.9]], [3], 20,10)
    assert len(found) == 1
    assert found[0].bbox == (0.,0.,20.,10.)


def test_clock_rollback_does_not_concurrently_reinvoke_interpreter():
    from concurrent.futures import Future
    from swarm_vision.pipeline import Pipeline
    class Executor:
        def __init__(self): self.calls = 0
        def submit(self, fn, pixels):
            self.calls += 1
            self.future = Future()
            self.future.set_running_or_notify_cancel()
            return self.future
    executor = Executor()
    p = Pipeline('drone_1', SimpleNamespace(detect=lambda x: []), executor)
    pixels = np.zeros((128,64,3), dtype=np.uint8)
    p.offer(pixels,10.)
    p.tick(10.)
    old = executor.future
    p.tick(0.)
    p.offer(pixels,.1)
    p.tick(.1)
    assert executor.calls == 1  # old interpreter invocation still running
    old.set_result([])
    p.tick(.2)
    assert executor.calls == 2


def test_perception_readiness_requires_recent_results_from_both_cameras():
    from swarm_search.node import perception_ready
    names = ("drone_1", "drone_2")
    reports = {"drone_1": (20., 100.)}
    assert not perception_ready(names, reports, 21., 101., 5.)
    reports["drone_2"] = (21., 101.)
    assert perception_ready(names, reports, 21., 101., 5.)
    assert not perception_ready(names, reports, 29., 102., 5.)
    assert not perception_ready(names, reports, 21., 109., 5.)


def test_pipeline_health_distinguishes_empty_result_from_failed_invoke():
    from concurrent.futures import Future
    from swarm_vision.pipeline import Pipeline
    future = Future()
    pipeline = Pipeline("drone_1", SimpleNamespace(detect=None),
                        SimpleNamespace(submit=lambda *_: future), delay=0)
    pixels = np.zeros((2, 2, 3), dtype=np.uint8)
    pipeline.offer(pixels, 1.)
    pipeline.tick(1.)
    future.set_result([])
    assert pipeline.tick(1.1) == []
    assert pipeline.completed_stamp == 1.
    future = Future()
    pipeline.offer(pixels, 2.)
    pipeline.tick(2.)
    future.set_exception(RuntimeError("invoke failed"))
    assert pipeline.tick(2.1) == []
    assert pipeline.completed_stamp is None
    assert "invoke failed" in pipeline.last_error
