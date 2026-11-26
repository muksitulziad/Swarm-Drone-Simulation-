"""ROS Image decoding without cv_bridge or ROS import dependencies."""
import numpy as np


def image_to_rgb(msg):
    """Copy padded 8-bit ROS pixels to contiguous RGB; endian is irrelevant at 8 bits.

    Deliberately reject 16-bit/Bayer/depth data, rather than silently reinterpret it.
    """
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}
    if msg.encoding not in channels:
        raise ValueError(f'Unsupported Image encoding: {msg.encoding}')
    c = channels[msg.encoding]
    w, h, step = int(msg.width), int(msg.height), int(msg.step)
    if w <= 0 or h <= 0 or step < w*c:
        raise ValueError('Invalid Image dimensions or stride')
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if data.size < h*step:
        raise ValueError('Truncated Image data')
    pixels = data[:h*step].reshape(h, step)[:, :w*c].reshape(h,w,c)
    if c == 1:
        pixels = np.repeat(pixels, 3, axis=2)
    else:
        pixels = pixels[:, :, :3]
        if msg.encoding.startswith('bgr'):
            pixels = pixels[:, :, ::-1]
    return np.ascontiguousarray(pixels).copy()
