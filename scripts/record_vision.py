"""Enregistre des paires (image RGB, masque de classes) publiées par Unity, pour entraîner le U-Net.
Les couleurs de segmentation (SensorSuite.Classes) sont converties en indices de classe ; 0 = non étiqueté/ciel."""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

COLORS = [(0, 0, 0), (128, 64, 128), (255, 255, 255), (255, 0, 0), (0, 255, 128), (152, 251, 152), (190, 153, 153),
          (70, 70, 70), (107, 142, 35), (244, 35, 232), (0, 0, 230), (220, 220, 0), (0, 0, 142)]
NAMES = ["fond", "piste", "ligne", "vibreur", "dégagement", "herbe", "barrière", "bâtiment", "végétation", "route",
         "eau", "panneau", "voiture"]


def to_ids(seg):
    ids = np.zeros(seg.shape[:2], np.uint8)
    key = seg[..., 0].astype(np.int32) << 16 | seg[..., 1].astype(np.int32) << 8 | seg[..., 2]
    for k, c in enumerate(COLORS):
        ids[key == (c[0] << 16 | c[1] << 8 | c[2])] = k
    return ids


class Rec(Node):
    def __init__(self, out, n):
        super().__init__("vision_recorder")
        self.out, self.n, self.rgb, self.k = out, n, {}, 0
        self.create_subscription(Image, "/sensors/camera/image_raw", self.on_rgb, 5)
        self.create_subscription(Image, "/sensors/segmentation/image_raw", self.on_seg, 5)
        self.X, self.Y = [], []

    @staticmethod
    def arr(m):
        return np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)

    def on_rgb(self, m):
        self.rgb[(m.header.stamp.sec, m.header.stamp.nanosec)] = self.arr(m)

    def on_seg(self, m):
        key = (m.header.stamp.sec, m.header.stamp.nanosec)
        if key not in self.rgb:
            return
        rgb = self.rgb.pop(key)
        self.X.append(rgb[::2, ::2].copy())                 # 320 x 180
        self.Y.append(to_ids(self.arr(m))[::2, ::2])
        self.rgb = {k: v for k, v in self.rgb.items() if k > key}


def main():
    out, n = sys.argv[1], int(sys.argv[2])
    rclpy.init()
    r = Rec(out, n)
    t0 = time.time()
    while len(r.X) < n and time.time() - t0 < 3 * n:
        rclpy.spin_once(r, timeout_sec=0.1)
    X, Y = np.stack(r.X), np.stack(r.Y)
    np.savez_compressed(out, rgb=X, label=Y)
    freq = np.bincount(Y.ravel(), minlength=len(COLORS)) / Y.size
    print(f"{len(X)} paires -> {out}")
    print(" ".join(f"{NAMES[k]} {100 * f:.1f}%" for k, f in enumerate(freq) if f > 0))


if __name__ == "__main__":
    main()
