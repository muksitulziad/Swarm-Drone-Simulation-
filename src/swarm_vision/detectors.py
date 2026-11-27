"""Pixel-only person detectors. No simulator state, poses, masks, or identities."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class Detection:
    confidence: float
    bbox: tuple  # x1, y1, x2, y2 in source-image pixels


def dequantize(tensor, detail):
    a = np.asarray(tensor)
    scale, zero = detail.get('quantization', (0, 0))
    if np.issubdtype(a.dtype, np.integer) and scale:
        return (a.astype(np.float32) - zero) * scale
    return a.astype(np.float32)


def decode_detections(boxes, classes, scores, count, width, height, threshold=.5):
    """Decode pinned model's real Detection_PostProcess outputs, class 0=person.

    Boxes are normalized ymin,xmin,ymax,xmax. NMS is already inside the model.
    Do NOT use this decoder for raw MediaPipe 19,206-anchor model outputs.
    """
    boxes = np.asarray(boxes).reshape(-1, 4)
    classes = np.asarray(classes).reshape(-1)
    scores = np.asarray(scores).reshape(-1)
    n = min(max(0, int(np.asarray(count).reshape(-1)[0])), len(boxes), len(classes), len(scores))
    result = []
    for i in range(n):
        if not np.isfinite(classes[i]) or int(classes[i]) != 0:
            continue
        score = float(scores[i])
        if not math.isfinite(score) or not threshold <= score <= 1:
            continue
        if not np.all(np.isfinite(boxes[i])):
            continue
        y1,x1,y2,x2 = np.clip(boxes[i], 0, 1)
        if x2 > x1 and y2 > y1:
            result.append(Detection(score, (float(x1*width), float(y1*height),
                                            float(x2*width), float(y2*height))))
    return sorted(result, key=lambda d: d.confidence, reverse=True)


class HOGDetector:
    """OpenCV's bundled pretrained upright pedestrian HOG+linear SVM."""
    def __init__(self, threshold=.5):
        import cv2
        self.cv2 = cv2
        self.threshold = threshold
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

    def detect(self, rgb):
        h,w = rgb.shape[:2]
        if w < 64 or h < 128:
            return []
        # Bound CPU cost on high-resolution streams; boxes map to original image.
        scale = min(1., 640./w)
        small = self.cv2.resize(rgb, (int(w*scale), int(h*scale)))
        if small.shape[0] < 128 or small.shape[1] < 64:
            return []
        bgr = self.cv2.cvtColor(small, self.cv2.COLOR_RGB2BGR)
        rects, weights = self.hog.detectMultiScale(bgr, winStride=(8,8), padding=(8,8), scale=1.05)
        result = []
        for (x,y,bw,bh), weight in zip(rects, weights):
            # HOG margin is not a calibrated probability; explicitly heuristic.
            score = 1. / (1. + math.exp(-max(-60., min(60., float(weight)))))
            if score >= self.threshold:
                result.append(Detection(score, (float(max(0,x/scale)), float(max(0,y/scale)),
                    float(min(w,(x+bw)/scale)), float(min(h,(y+bh)/scale)))))
        return sorted(result, key=lambda d:d.confidence, reverse=True)


class TFLiteDetector:
    """Pinned quantized EfficientDet-Lite0 COCO, fused postprocess model only."""
    def __init__(self, model_path, threshold=.5, threads=2):
        import cv2
        self.cv2 = cv2
        self.threshold = threshold
        try:
            from tflite_runtime.interpreter import Interpreter
        except ImportError:
            try:
                from ai_edge_litert.interpreter import Interpreter
            except ImportError:
                try:
                    from tensorflow.lite import Interpreter
                except ImportError as exc:
                    raise RuntimeError('Install tflite-runtime (Ubuntu Python 3.10), ai-edge-litert, or TensorFlow') from exc
        self.interpreter = Interpreter(model_path=str(model_path), num_threads=threads)
        self.interpreter.allocate_tensors()
        self.input = self.interpreter.get_input_details()[0]
        self.outputs = self.interpreter.get_output_details()
        if tuple(self.input['shape']) != (1,320,320,3) or self.input['dtype'] != np.uint8:
            raise ValueError('Expected pinned EfficientDet uint8 [1,320,320,3] input')
        expected = [(1,25,4), (1,25), (1,25), (1,)]
        if [tuple(d['shape']) for d in self.outputs] != expected:
            raise ValueError('Expected pinned four-output Detection_PostProcess model; use download_detector.py')

    def detect(self, rgb):
        h,w = rgb.shape[:2]
        # Model's quantized image API accepts raw RGB uint8, NOT normalized floats.
        image = self.cv2.resize(rgb, (320,320)).astype(np.uint8, copy=False)[None,...]
        self.interpreter.set_tensor(self.input['index'], image)
        self.interpreter.invoke()
        values = [dequantize(self.interpreter.get_tensor(d['index']), d) for d in self.outputs]
        return decode_detections(*values, w, h, self.threshold)
