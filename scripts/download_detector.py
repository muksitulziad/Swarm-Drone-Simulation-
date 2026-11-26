#!/usr/bin/env python3
"""Download Google's quantized COCO EfficientDet-Lite0, pinned by SHA-256.

Only --verify-inference requires numpy/OpenCV and a TFLite interpreter.
No model executes during ordinary downloading. A temporary file is atomically
replaced only after hash and FlatBuffer identifier verification.
"""
import argparse
import hashlib
from pathlib import Path
import sys
import urllib.request

URL = ('https://storage.googleapis.com/download.tensorflow.org/models/tflite/'
       'task_library/object_detection/rpi/lite-model_efficientdet_lite0_detection_metadata_1.tflite')
SHA256 = '2e04c53bfeac0ac2a30c057c7e2a777594ce39baaac35a92f74fb1e8c4fc4e0b'


def verify_model_bytes(data):
    digest = hashlib.sha256(data).hexdigest()
    if digest != SHA256:
        raise ValueError(f'SHA-256 mismatch: expected {SHA256}, got {digest}')
    if data[4:8] != b'TFL3':
        raise ValueError('Not a TFLite FlatBuffer')
    return digest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('models/efficientdet_lite0.tflite'))
    parser.add_argument('--verify-inference', action='store_true', help='Allocate runtime and invoke on blank real pixel array (not accuracy test)')
    args = parser.parse_args(argv)
    if args.output.exists():
        data = args.output.read_bytes()
        verify_model_bytes(data)
        print('Verified existing model')
    else:
        with urllib.request.urlopen(URL, timeout=90) as response:
            data = response.read(16*1024*1024 + 1)
        verify_model_bytes(data)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        temporary = args.output.with_suffix(args.output.suffix + '.partial')
        temporary.write_bytes(data)
        temporary.replace(args.output)
    print(f'{args.output}: {len(data)} bytes SHA-256={SHA256}')
    print(f'Source: {URL}')
    if args.verify_inference:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
        import numpy as np
        from swarm_vision.detectors import TFLiteDetector
        detector = TFLiteDetector(args.output)
        detections = detector.detect(np.zeros((480,640,3), dtype=np.uint8))
        print('Allocated quantized uint8 [1,320,320,3], invoked, decoded all four outputs')
        print(f'Blank-frame person detections: {len(detections)} (not an accuracy test)')


if __name__ == '__main__':
    main()
