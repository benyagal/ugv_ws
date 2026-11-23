"""sensor_msgs/Image <-> numpy BGR without cv_bridge (the detector container has none)."""
import numpy as np
from sensor_msgs.msg import Image


def image_to_bgr(msg):
    if msg.encoding not in ('bgr8', 'rgb8'):
        raise ValueError(f'unsupported encoding {msg.encoding}')
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    img = img.reshape(msg.height, msg.width, 3)
    return img if msg.encoding == 'bgr8' else img[:, :, ::-1]


def bgr_to_image(img, header):
    msg = Image(header=header, height=img.shape[0], width=img.shape[1],
                encoding='bgr8', is_bigendian=0, step=img.shape[1] * 3)
    msg.data = np.ascontiguousarray(img).tobytes()
    return msg
