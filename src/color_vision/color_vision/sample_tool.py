"""M2 도구: ROS 없이 C922로 ROI를 잡고, 주사기로 만든 시료를 재서 samples.csv에 쌓는다.

1) ROI 잡기 (튜브, 백라이트) -> inspect.yaml에 저장
   ros2 run color_vision sample_tool --pick-roi --device 4

2) 시료 재기 (P02 3.2, samples.csv: sample,R_ml,B_ml,Y_ml,W_ml,A_r,A_g,A_b,L,a,b)
   ros2 run color_vision sample_tool --device 4 --csv data/samples.csv
   화면에서 SPACE: 측정 -> 터미널에 "이름 R B Y W" 입력 (예: R2 2 0 0 18), q: 끝

카메라 노출·WB를 고정한 상태에서 재야 ε가 의미 있다. 1)과 2)는 같은 설정으로.
"""
import argparse
import csv
import os

import cv2
import numpy as np
import yaml

from color_vision import color_measure as cm

HEADER = ['sample', 'R_ml', 'B_ml', 'Y_ml', 'W_ml', 'A_r', 'A_g', 'A_b', 'L', 'a', 'b']


def open_cam(device, width=1920, height=1080):
    cap = cv2.VideoCapture(int(device) if str(device).isdigit() else device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if not cap.isOpened():
        raise SystemExit(f'카메라를 열 수 없어요: {device}')
    return cap


def grab_avg(cap, n=5):
    frames = []
    for _ in range(n * 3):
        ok, f = cap.read()
        if ok:
            frames.append(cv2.cvtColor(f, cv2.COLOR_BGR2RGB))
        if len(frames) >= n:
            break
    return cm.average_frames(frames)


def pick_roi(cap, yaml_path):
    ok, frame = cap.read()
    if not ok:
        raise SystemExit('영상을 못 읽었어요')
    rois = {}
    for key, title in (('tube_roi', '튜브 액체 부분'), ('white_roi', '백라이트만 보이는 곳'),
                       ('level_strip', '액면 세로 띠 (ESC로 건너뜀)')):
        print(f'{title}: 드래그 후 ENTER')
        r = cv2.selectROI('roi', frame, showCrosshair=True)
        if r[2] > 0 and r[3] > 0:
            rois[key] = [int(v) for v in r]
    cv2.destroyAllWindows()
    with open(yaml_path, encoding='utf-8') as f:
        text = f.read()
    cfg = yaml.safe_load(text) or {}
    cfg.update(rois)
    with open(yaml_path, 'w', encoding='utf-8') as f:
        f.write('# C922 검사 설정 (P05 9.3). ROI는 sample_tool --pick-roi 로 갱신\n')
        yaml.safe_dump(cfg, f, allow_unicode=True, sort_keys=False, default_flow_style=None)
    print('저장:', yaml_path, rois)


def measure_loop(cap, cfg, csv_path):
    new = not os.path.exists(csv_path)
    os.makedirs(os.path.dirname(csv_path) or '.', exist_ok=True)
    f = open(csv_path, 'a', newline='', encoding='utf-8')
    w = csv.writer(f)
    if new:
        w.writerow(HEADER)
    print('SPACE: 측정, q: 끝')
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        show = cm.draw_rois(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB),
                           [cfg['tube_roi'], cfg['white_roi'], cfg.get('level_strip')])
        cv2.imshow('sample', cv2.cvtColor(cv2.resize(show, None, fx=0.5, fy=0.5), cv2.COLOR_RGB2BGR))
        k = cv2.waitKey(30) & 0xFF
        if k == ord('q'):
            break
        if k != ord(' '):
            continue
        avg = grab_avg(cap, int(cfg.get('n_frames') or 5))
        m = cm.measure(avg, cfg['tube_roi'], cfg['white_roi'], cfg.get('white_saturation', 250))
        if m is None:
            print('백라이트 포화! 노출을 낮추세요')
            continue
        a, lab = m['absorbance'], m['lab']
        print(f'A = {np.round(a, 4)}  Lab = {np.round(lab, 2)}')
        line = input('이름 R B Y W (mL, 빈 줄이면 버림): ').split()
        if len(line) != 5:
            print('버림')
            continue
        name, *ml = line
        w.writerow([name, *[float(v) for v in ml], *[round(float(v), 5) for v in a],
                    *[round(float(v), 3) for v in lab]])
        f.flush()
        print('기록:', name)
    f.close()
    cv2.destroyAllWindows()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--device', default='4', help='/dev/videoN 의 N 또는 경로')
    ap.add_argument('--config', default='src/color_bringup/config/inspect.yaml')
    ap.add_argument('--csv', default='data/samples.csv')
    ap.add_argument('--pick-roi', action='store_true')
    args = ap.parse_args(argv)

    cap = open_cam(args.device)
    if args.pick_roi:
        pick_roi(cap, args.config)
    else:
        with open(args.config, encoding='utf-8') as f:
            cfg = yaml.safe_load(f)
        if not cfg.get('tube_roi') or not cfg.get('white_roi'):
            raise SystemExit('ROI가 없어요. 먼저 --pick-roi')
        measure_loop(cap, cfg, args.csv)
    cap.release()


if __name__ == '__main__':
    main()
