"""inspect_node: C922로 튜브를 찍어 흡광도, Lab, 액면을 구한다 (P04 3.3, P05 4절).

서비스 ~/capture(view_deg, tag), ~/get_reading
"""
import os
import shutil
import subprocess
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from color_interfaces.msg import ColorReading
from color_interfaces.srv import Capture, GetReading
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from color_bringup import config
from color_model import core
from color_vision import color_measure as cm

CODE_OK, CODE_RETAKE, CODE_CHECK_FAIL = 0, 101, 205
KEYS = ['tube_roi', 'white_roi', 'settle_s', 'n_frames', 'white_saturation', 'view_delta_e_max']


class InspectNode(Node):
    def __init__(self):
        super().__init__('inspect')
        self.declare_parameter('config_dir', config.default_config_dir())
        self.declare_parameter('data_dir', config.default_data_dir())
        self.declare_parameter('video_device', '')
        self.cfg = config.load('inspect.yaml', self.get_parameter('config_dir').value)
        self.img_dir = os.path.join(self.get_parameter('data_dir').value, 'images')
        os.makedirs(self.img_dir, exist_ok=True)

        self.bridge = CvBridge()
        self.buf = deque(maxlen=10)          # (수신 시각, RGB 영상)
        self.lock = threading.Lock()
        self.views = {}                      # view_deg -> dict(lin_ratio, lab, path, level_ml)
        cb = ReentrantCallbackGroup()
        self.create_subscription(Image, '/inspect/image_raw', self.on_image,
                                 qos_profile_sensor_data, callback_group=cb)
        self.pub_dbg = self.create_publisher(Image, '~/debug_image', qos_profile_sensor_data)

        miss = config.missing(self.cfg, KEYS)
        if miss:
            self.get_logger().error(f'inspect.yaml 값이 비어 있어요(208): {miss}. 서비스를 열지 않습니다')
            self.get_logger().info('ROI는 ros2 run color_vision sample_tool --pick-roi 로 먼저 잡으세요')
            return
        self._lock_camera()
        self.create_service(Capture, '~/capture', self.on_capture, callback_group=cb)
        self.create_service(GetReading, '~/get_reading', self.on_get_reading, callback_group=cb)
        self.get_logger().info('inspect 준비 완료')

    def _lock_camera(self):
        """자동 노출·WB·초점을 끄고 고정값을 건다 (P05 4.4). v4l2-ctl이 있어야 한다."""
        dev = self.get_parameter('video_device').value
        cam = self.cfg.get('camera') or {}
        if not dev or None in (cam.get('exposure'), cam.get('white_balance_temperature')):
            self.get_logger().warn('카메라 고정값이 없어 자동 노출·WB 상태 그대로 (ε가 흔들릴 수 있음)')
            return
        if shutil.which('v4l2-ctl') is None:
            self.get_logger().warn('v4l2-ctl이 없어요 (sudo apt install v4l-utils)')
            return
        # 컨트롤 이름은 커널/드라이버마다 다르다: v4l2-ctl -d DEV -l 로 확인
        ctrls = ['auto_exposure=1', f"exposure_time_absolute={cam['exposure']}",
                 'white_balance_automatic=0',
                 f"white_balance_temperature={cam['white_balance_temperature']}"]
        if cam.get('focus') is not None:
            ctrls += ['focus_automatic_continuous=0', f"focus_absolute={cam['focus']}"]
        for c in ctrls:
            r = subprocess.run(['v4l2-ctl', '-d', dev, '-c', c], capture_output=True, text=True)
            if r.returncode != 0:
                self.get_logger().warn(f'v4l2 {c} 실패: {r.stderr.strip()}')

    def on_image(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        with self.lock:
            self.buf.append((time.monotonic(), img))

    def _frames_after(self, t0, n, timeout=3.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            with self.lock:
                frames = [im for t, im in self.buf if t >= t0]
            if len(frames) >= n:
                return frames[:n]
            time.sleep(0.03)
        return None

    def on_capture(self, req, res):
        res.code = CODE_CHECK_FAIL
        with self.lock:
            last = self.buf[-1][0] if self.buf else None
        if last is None or time.monotonic() - last > 1.0:
            self.get_logger().error('1초 동안 영상이 없어요(205)')
            return res
        time.sleep(float(self.cfg['settle_s']))
        frames = self._frames_after(time.monotonic(), int(self.cfg['n_frames']))
        if frames is None:
            self.get_logger().error('영상이 모자라요(205)')
            return res
        avg = cm.average_frames(frames)
        m = cm.measure(avg, self.cfg['tube_roi'], self.cfg['white_roi'], self.cfg['white_saturation'])
        if m is None:
            self.get_logger().error('백라이트가 포화됐어요(205). 노출을 낮추세요')
            return res

        level_ml, row = -1.0, None
        if self.cfg.get('level_strip') and self.cfg.get('level_cal'):
            row = cm.find_meniscus_row(avg, self.cfg['level_strip'])
            if row is not None:
                level_ml = cm.row_to_ml(row, self.cfg['level_cal'])
        if level_ml < 0:
            self.get_logger().warn('액면을 찾지 못했어요')

        img8 = np.clip(avg, 0, 255).astype(np.uint8)
        path = os.path.join(self.img_dir, f'{req.tag}_{req.view_deg}.png')
        cv2.imwrite(path, cv2.cvtColor(img8, cv2.COLOR_RGB2BGR))
        dbg = cm.draw_rois(img8, [self.cfg['tube_roi'], self.cfg['white_roi'],
                                  self.cfg.get('level_strip')], row)
        self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(dbg, encoding='rgb8'))

        lin_ratio = core.srgb_to_linear(m['tube_rgb']) / np.maximum(
            core.srgb_to_linear(m['white_rgb']), 1e-9)
        self.views[int(req.view_deg)] = dict(lin_ratio=lin_ratio, lab=m['lab'],
                                             path=path, level_ml=level_ml)
        self.get_logger().info(f"capture {req.view_deg}° A={np.round(m['absorbance'], 3)} "
                               f"Lab={np.round(m['lab'], 1)} level={level_ml:.1f}")
        res.image_path, res.code = path, CODE_OK
        return res

    def on_get_reading(self, req, res):
        if 0 not in self.views or 180 not in self.views:
            self.get_logger().error('0°와 180°가 모두 있어야 해요(205)')
            res.code = CODE_CHECK_FAIL
            return res
        v0, v1 = self.views[0], self.views[180]
        de = core.delta_e(v0['lab'], v1['lab'])
        self.views.clear()
        if de > self.cfg['view_delta_e_max']:
            self.get_logger().warn(f'두 장 ΔE {de:.2f} > {self.cfg["view_delta_e_max"]} (101)')
            res.code = CODE_RETAKE
            return res
        ratio = np.clip((v0['lin_ratio'] + v1['lin_ratio']) / 2, core.RATIO_MIN, 1.0)
        levels = [v['level_ml'] for v in (v0, v1) if v['level_ml'] >= 0]
        now = self.get_clock().now().to_msg()
        res.reading = ColorReading(
            absorbance=[float(v) for v in -np.log10(ratio)],
            lab=[float(v) for v in core.transmittance_to_lab(ratio)],
            level_ml=float(np.mean(levels)) if levels else -1.0,
            view_delta_e=float(de), image_path=v0['path'],
            stamp=Time(sec=now.sec, nanosec=now.nanosec))
        res.code = CODE_OK
        return res


def main(args=None):
    rclpy.init(args=args)
    node = InspectNode()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
