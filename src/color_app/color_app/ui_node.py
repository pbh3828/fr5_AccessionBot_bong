"""ui_node: PyQt5 화면 (P05 8절). 골격: 상태 줄, 색 견본, 원료 막대, 버튼.

Qt 이벤트 루프는 메인 스레드, rclpy는 별도 스레드. 토픽 콜백은 Qt 시그널로만 넘긴다.
"""
import sys
import threading

import numpy as np
import rclpy
from color_interfaces.msg import CellState, TaskState
from color_interfaces.srv import Command
from PyQt5 import QtCore, QtWidgets
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

QOS_STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
SOURCES = ('R', 'B', 'Y', 'W')

# 상태별로 쓸 수 있는 버튼 (task_manager도 403으로 따로 막는다)
ENABLED = {
    'start': {'IDLE'},
    'stop': None,                                  # 항상
    'reset': {'STOPPED'},
    'refill': {'IDLE', 'WAIT_OPERATOR'},
    'empty': {'IDLE', 'WAIT_OPERATOR'},
}


def lab_to_hex(lab):
    if lab is None or not any(lab):
        return '#dddddd'
    from skimage.color import lab2rgb
    rgb = np.clip(lab2rgb(np.array(lab, float).reshape(1, 1, 3)).reshape(3), 0, 1)
    return '#%02x%02x%02x' % tuple(int(v * 255) for v in rgb)


class Signals(QtCore.QObject):
    state_changed = QtCore.pyqtSignal(object)
    cell_changed = QtCore.pyqtSignal(object)
    reply = QtCore.pyqtSignal(int, str)


class UiRos(Node):
    def __init__(self):
        super().__init__('ui')
        self.sig = Signals()
        self.create_subscription(TaskState, '/task/state', self.sig.state_changed.emit, QOS_STATE)
        self.create_subscription(CellState, '/cell/state', self.sig.cell_changed.emit, QOS_STATE)
        self.cli = self.create_client(Command, '/task/command')

    def send(self, command, source=''):
        if not self.cli.service_is_ready():
            self.sig.reply.emit(209, 'task_manager가 응답하지 않아요')
            return
        fut = self.cli.call_async(Command.Request(command=command, source=source))
        fut.add_done_callback(lambda f: self.sig.reply.emit(f.result().code, f.result().message))


class MainWindow(QtWidgets.QWidget):
    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.setWindowTitle('FR5 조색 로봇')
        self.resize(1280, 720)
        root = QtWidgets.QVBoxLayout(self)

        # 위: 상태 줄
        self.state_lbl = QtWidgets.QLabel('연결 대기')
        self.state_lbl.setStyleSheet('font-size: 32px; font-weight: bold; padding: 8px;')
        self.msg_lbl = QtWidgets.QLabel('')
        root.addWidget(self.state_lbl)
        root.addWidget(self.msg_lbl)

        mid = QtWidgets.QHBoxLayout()
        root.addLayout(mid, 1)

        # 가운데 왼쪽: 색 비교
        left = QtWidgets.QGridLayout()
        self.target_sw = self._swatch()
        self.result_sw = self._swatch()
        left.addWidget(QtWidgets.QLabel('목표'), 0, 0)
        left.addWidget(QtWidgets.QLabel('결과'), 0, 1)
        left.addWidget(self.target_sw, 1, 0)
        left.addWidget(self.result_sw, 1, 1)
        self.de_lbl = QtWidgets.QLabel('ΔE -')
        self.de_lbl.setStyleSheet('font-size: 24px;')
        left.addWidget(self.de_lbl, 2, 0, 1, 2)
        mid.addLayout(left)

        # 가운데 오른쪽: 원료 막대
        right = QtWidgets.QFormLayout()
        self.bars = {}
        for s in SOURCES:
            b = QtWidgets.QProgressBar(maximum=300, format='%v')
            self.bars[s] = b
            right.addRow(s, b)
        self.mix_bar = QtWidgets.QProgressBar(maximum=400)
        right.addRow('섞는 튜브', self.mix_bar)
        mid.addLayout(right, 1)

        # 아래: 버튼
        row = QtWidgets.QHBoxLayout()
        self.btn = {
            'start': QtWidgets.QPushButton('시작'),
            'stop': QtWidgets.QPushButton('정지'),
            'reset': QtWidgets.QPushButton('리셋'),
            'refill': QtWidgets.QPushButton('보충'),
            'empty': QtWidgets.QPushButton('비우기 완료'),
        }
        self.refill_src = QtWidgets.QComboBox()
        self.refill_src.addItems(SOURCES)
        for k, b in self.btn.items():
            b.setMinimumHeight(60)
            row.addWidget(b)
            if k == 'refill':
                row.addWidget(self.refill_src)
        root.addLayout(row)

        self.btn['start'].clicked.connect(lambda: ros.send(Command.Request.START))
        self.btn['stop'].clicked.connect(lambda: ros.send(Command.Request.STOP))
        self.btn['reset'].clicked.connect(lambda: ros.send(Command.Request.RESET))
        self.btn['refill'].clicked.connect(
            lambda: ros.send(Command.Request.REFILL, self.refill_src.currentText()))
        self.btn['empty'].clicked.connect(lambda: ros.send(Command.Request.EMPTY_MIX))

        ros.sig.state_changed.connect(self.on_state)
        ros.sig.cell_changed.connect(self.on_cell)
        ros.sig.reply.connect(self.on_reply)

    def _swatch(self):
        w = QtWidgets.QLabel()
        w.setFixedSize(200, 200)
        w.setStyleSheet('background: #dddddd; border: 1px solid #888;')
        return w

    def on_state(self, m):
        self.state_lbl.setText(f'{m.state}   {m.run_id}')
        bg = '#ffcccc' if m.last_code // 100 == 2 else '#fff2b3' if m.last_code // 100 == 3 else 'none'
        self.state_lbl.setStyleSheet(f'font-size: 32px; font-weight: bold; padding: 8px; background: {bg};')
        self.msg_lbl.setText(f'[{m.last_code}] {m.message}' if m.last_code else m.message)
        self.target_sw.setStyleSheet(f'background: {lab_to_hex(list(m.target.lab))};')
        self.result_sw.setStyleSheet(f'background: {lab_to_hex(list(m.result.lab))};')
        verdict = '' if m.state != 'REPORT' else (' 합격' if m.passed else f' 불합격 {m.fail_reason}')
        de = '-' if m.delta_e < 0 else f'{m.delta_e:.1f}'
        self.de_lbl.setText(f'ΔE {de}   보정 {m.round}/{m.max_corrections}{verdict}')
        for k, b in self.btn.items():
            allowed = ENABLED[k]
            b.setEnabled(allowed is None or m.state in allowed)

    def on_cell(self, m):
        for s, v in zip(SOURCES, m.source_ml):
            self.bars[s].setValue(int(v * 10))
            self.bars[s].setFormat(f'{v:.1f} mL')
            self.bars[s].setStyleSheet('QProgressBar::chunk { background: #e6c200; }' if v < 5 else '')
        self.mix_bar.setValue(int(m.mix_total_ml * 10))
        self.mix_bar.setFormat(f'{m.mix_total_ml:.1f} mL')

    def on_reply(self, code, message):
        if code:
            self.msg_lbl.setText(f'[{code}] {message}')


def main(args=None):
    rclpy.init(args=args)
    app = QtWidgets.QApplication(sys.argv)
    ros = UiRos()
    threading.Thread(target=rclpy.spin, args=(ros,), daemon=True).start()
    win = MainWindow(ros)
    win.show()
    code = app.exec_()
    ros.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
