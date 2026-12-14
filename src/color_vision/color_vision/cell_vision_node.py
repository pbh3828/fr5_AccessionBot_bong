"""cell_vision_node: D435로 랙 ArUco, 슬롯 유무, 깔때기 꽂힘 (P04 3.2, P05 5절).

골격 단계: 영상과 TF 구독, 서비스 틀까지. 판단 로직은 M3에서 채운다.
구현 전 서비스는 205를 돌려준다 (가짜 성공 없음).
"""
import threading
from collections import deque

import rclpy
from color_interfaces.srv import CheckFunnel, CheckSlot, FindRacks
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

from color_bringup import config

CODE_CHECK_FAIL = 205
KEYS = ['aruco.size_mm', 'racks.a.marker_ids', 'racks.b.marker_ids', 'rack_tol_mm']


class CellVisionNode(Node):
    def __init__(self):
        super().__init__('cell_vision')
        self.declare_parameter('config_dir', config.default_config_dir())
        self.declare_parameter('data_dir', config.default_data_dir())
        self.cfg = config.load('cell.yaml', self.get_parameter('config_dir').value)

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.color = deque(maxlen=10)
        self.depth = deque(maxlen=10)
        self.K = None
        self.dist = None
        cb = ReentrantCallbackGroup()
        self.create_subscription(Image, '/camera/camera/color/image_raw',
                                 lambda m: self._push(self.color, m, 'bgr8'),
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(Image, '/camera/camera/aligned_depth_to_color/image_raw',
                                 lambda m: self._push(self.depth, m, 'passthrough'),
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.on_info,
                                 qos_profile_sensor_data, callback_group=cb)
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.tf_static = StaticTransformBroadcaster(self)
        self.pub_dbg = self.create_publisher(Image, '~/debug_image', qos_profile_sensor_data)

        miss = config.missing(self.cfg, KEYS)
        if miss:
            self.get_logger().error(f'cell.yaml 값이 비어 있어요(208): {miss}. 서비스를 열지 않습니다')
            return
        self.create_service(FindRacks, '~/find_racks', self.on_find_racks, callback_group=cb)
        self.create_service(CheckSlot, '~/check_slot', self.on_check_slot, callback_group=cb)
        self.create_service(CheckFunnel, '~/check_funnel', self.on_check_funnel, callback_group=cb)
        self.get_logger().info('cell_vision 준비 완료')

    def _push(self, buf, msg, enc):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding=enc)
        with self.lock:
            buf.append((msg.header.stamp, img))

    def on_info(self, msg):
        import numpy as np
        self.K = np.array(msg.k, float).reshape(3, 3)
        self.dist = np.array(msg.d, float)

    def on_find_racks(self, req, res):
        # TODO(M3) P05 5.3: 영상 10장 -> aruco.detect -> TF로 world -> 중앙값
        #   -> 마커 2개가 5장 이상(아니면 205) -> rack_pose -> 기준과 rack_tol_mm 비교(203)
        #   -> rack_a, rack_b, <랙>/slot_<이름> static TF 발행
        self.get_logger().error('find_racks: 아직 구현 안 됨 (M3)')
        res.code = CODE_CHECK_FAIL
        return res

    def on_check_slot(self, req, res):
        # TODO(M3): 슬롯 윗면 투영 -> slot_roi_px 깊이 중앙값 -> protrude_mm 절반 이상이면 있음(105)
        self.get_logger().error('check_slot: 아직 구현 안 됨 (M3)')
        res.top_mm, res.code = -1.0, CODE_CHECK_FAIL
        return res

    def on_check_funnel(self, req, res):
        # TODO(M3): 깔때기 테두리 깊이 -> seated_mm ± tol_mm (104), 없음(202)
        self.get_logger().error('check_funnel: 아직 구현 안 됨 (M3)')
        res.rim_mm, res.code = -1.0, CODE_CHECK_FAIL
        return res


def main(args=None):
    rclpy.init(args=args)
    node = CellVisionNode()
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
