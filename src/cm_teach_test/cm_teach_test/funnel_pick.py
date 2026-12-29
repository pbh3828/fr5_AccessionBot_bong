"""funnel_pick - 깔때기 마커(ID 2)를 보고 잡아서 MIX 튜브에 꽂는다 (cmd_server + D435).

    ros2 run cm_teach_test funnel_pick --ros-args -p mode:=teach   # 기준 마커 위치 저장
    ros2 run cm_teach_test funnel_pick --ros-args -p mode:=check   # 보고 계산만 (잡지 않음)
    ros2 run cm_teach_test funnel_pick                             # 실제로 잡아서 꽂기 (mode:=run)
    ros2 run cm_teach_test funnel_pick --ros-args -p mode:=teach_mix  # MIX 에 꽂힌 상태의 마커 기준 저장
    ros2 run cm_teach_test funnel_pick --ros-args -p mode:=return     # MIX 에서 빼서 원래 꽂이에

순서 (run):
  그리퍼 열기 → MoveJ CM_FUNNEL_LOOK → 마커 15장 → 잡는 점 계산
  → MoveL 접근점(잡는 점 + pre_mm) → MoveL 잡는 점 → 잡기 → 확인
  → MoveL 들기(+lift_mm) → MoveJ CM_FUNNEL_PLACE_ABOVE → MoveL CM_FUNNEL_PLACE_DOWN
  → 그리퍼 열기 → MoveL CM_FUNNEL_PLACE_ABOVE
  action: stir 이면 PLACE_DOWN 에서 놓지 않고 위아래로 젓은 뒤 (stir.count, stroke_mm, speed_pct)
  → PLACE_ABOVE → MoveJ 들기 자리 → MoveL 잡았던 점 → 열기 → 접근점 (원래 꽂이에 돌려놓기)

return (12-26):
  (CM_FUNNEL_MIX_LOOK 점과 vision.reference_mix 가 있으면) MoveJ MIX_LOOK → 마커 15장 → PLACE_DOWN 보정
  그리퍼 열기 → MoveJ PLACE_ABOVE → MoveL 잡을 점 위 → MoveL 잡을 점 → 잡기 → MoveL PLACE_ABOVE
  → MoveL 꽂이 위(찍은 GRASP + lift_mm) → MoveL 찍은 GRASP → 열기 → MoveL 꽂이 위(+pre_mm)
  꽂이 자리: CM_FUNNEL_RETURN_DOWN 점이 있으면 그 자리, 없으면 찍은 CM_FUNNEL_GRASP (12-27).
  CM_FUNNEL_RETURN_ABOVE 가 있으면 꽂이 위도 그 점, 없으면 RETURN_DOWN + lift_mm.

teach_mix: 로봇이 놓은 그대로(밀리지 않은) 상태에서 MIX_LOOK 으로 가서 마커를 reference_mix 로 저장.

파라미터: mode(teach|check|run|teach_mix|return), points_file, speed(최대 30), step(true면 단계마다 Enter),
         grip_settle_s(1.5), save_dir(data/look), show(true면 카메라 창),
         confirm_grasp(true면 잡은 뒤 한 번 멈춤)

한 번에 쭉: --ros-args -p step:=false -p confirm_grasp:=false  (MOVE 입력만 남는다)
"""
import datetime
import math
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor

from cm_teach_test import cmd_io as c
from cm_teach_test import funnel_geom as g
from cm_teach_test import live_view
from cm_teach_test import teach_file

DEFAULT_FILE = 'src/cm_teach_test/config/funnel_points.yaml'
MAX_SPEED = 30.0


class Stop(Exception):
    pass


def need_point(data, name, joints=False):
    p = (data.get('points') or {}).get(name) or {}
    if p.get('tcp') is None or (joints and p.get('joints_deg') is None):
        raise Stop(f'{name} 점이 기록되지 않았어요 (record_points 로 기록)')
    return p


def grasp_pct(data):
    gp = (data.get('gripper') or {}).get('grasp')
    if gp is not None:
        return int(gp)
    w = data.get('bar_width_mm')
    if w is None:
        raise Stop('gripper.grasp 또는 bar_width_mm 를 채워 주세요')
    return g.grasp_percent(float(w))


def fmt(p):
    return f'({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f} | {p[3]:.1f}, {p[4]:.1f}, {p[5]:.1f})'


def is_circle(v):
    return v.get('kind') == 'circle'


def make_viewer(cam, v):
    return live_view.Viewer(cam, int(v.get('marker_id', -1)), float(v.get('marker_size_mm', 10)),
                            circle=v.get('circle') if is_circle(v) else None)


def measure(io, cam, data, save_dir):
    """지금 자세에서 마커를 보고 -> (planar (x,y,z,yaw), 결과 dict)."""
    v = data['vision']
    he = data['hand_eye']
    from cm_teach_test import rs_marker
    flange = io.tcp_pose()
    if is_circle(v):            # 12-27 초록 뚜껑 같은 색 동그라미 (마커 대신)
        from cm_teach_test import rs_circle
        c = v['circle']
        res = rs_circle.look(cam, float(c['diameter_mm']), int(v['frames']), c['hsv_lo'], c['hsv_hi'],
                             int(c.get('min_px', 25)), int(c.get('max_px', 400)),
                             float(c.get('min_round', 0.7)), save_dir=save_dir)
    else:
        res = rs_marker.look(cam, int(v['marker_id']), float(v['marker_size_mm']),
                             int(v['frames']), save_dir=save_dir)
    print(f'  마커 인식 {res["n_ok"]}/{res["n_total"]}장, 크기 {res["side_px"]:.0f}px'
          + (f', 사진 {res["image_path"]}' if res['image_path'] else ''))
    if res['n_ok'] < int(v['min_ok']):
        raise Stop(f'마커가 {res["n_ok"]}장만 인식됐어요 (최소 {v["min_ok"]}). 조명·거리를 확인하세요')
    T_bm = g.marker_in_base(flange, g.T_from_quat(he['translation_mm'], he['quat_xyzw']),
                            g.T_link_opt(cam.d2c_mm), res['T_opt_marker'])
    m = g.planar(T_bm)
    print(f'  마커 위치(로봇 좌표) x {m[0]:.1f}  y {m[1]:.1f}  z {m[2]:.1f} mm, 방향 {m[3]:.1f}°')
    return m, res


def open_cam():
    from cm_teach_test import rs_marker
    try:
        return rs_marker.D435()
    except ImportError:
        raise Stop('pyrealsense2가 없어요: pip3 install --user pyrealsense2')
    except RuntimeError as e:
        raise Stop(f'D435를 열 수 없어요: {e} (funnel_check·aruco_view·realsense 노드를 끄세요)')


def run_return(node, P, data, pf, speed, holder_grasp, path, mode='return'):
    """MIX 에 꽂힌 물체를 다시 잡아 원래 꽂이(찍은 GRASP 자리)에 돌려놓는다.
    MIX_LOOK 점과 reference_mix 가 있으면 카메라로 MIX 위 마커를 보고 잡는 점을 보정한다."""
    above = need_point(data, f'{pf}_PLACE_ABOVE', joints=True)
    down = need_point(data, f'{pf}_PLACE_DOWN')
    gpct = grasp_pct(data)
    v = data['vision']
    mix_look = (data.get('points') or {}).get(f'{pf}_MIX_LOOK') or {}
    if mode == 'teach_mix' or v.get('reference_mix'):
        if mix_look.get('joints_deg') is None:
            raise Stop(f'{pf}_MIX_LOOK 점이 없어요. MIX 에 꽂힌 마커가 카메라에 보이는 자세를 웹앱으로 찍어 주세요')
    use_cam = mode == 'teach_mix' or (mix_look.get('joints_deg') is not None and v.get('reference_mix'))
    pts = data.get('points') or {}
    rd = (pts.get(f'{pf}_RETURN_DOWN') or {}).get('tcp')
    ra = (pts.get(f'{pf}_RETURN_ABOVE') or {}).get('tcp')
    if rd is not None:
        holder_grasp = list(rd)
        print(f'  꽂이 자리: {pf}_RETURN_DOWN (찍은 값)')
    lift = list(ra) if ra is not None else g.offset_z(holder_grasp, float(data.get('lift_mm', 120)))
    pre = lift if ra is not None else g.offset_z(holder_grasp, float(data.get('pre_mm', 60)))
    max_lin = float(data.get('max_linear_mm', 250))
    d = math.dist(above['tcp'][:3], lift[:3])
    if d > max_lin:
        raise Stop(f'PLACE_ABOVE → 꽂이 위 직선 {d:.0f}mm 가 너무 길어요 (max_linear_mm {max_lin:.0f})')
    print(f'모드: {mode}   속도 {speed}%   카메라 {"씀" if use_cam else "안 씀 (MIX_LOOK·reference_mix 없음)"}')
    print(f'  MIX 에서 잡는 점 {fmt(down["tcp"])}')
    print(f'  꽂이 위          {fmt(lift)}   (PLACE_ABOVE 에서 직선 {d:.0f}mm)')
    print(f'  꽂이에 놓는 점   {fmt(holder_grasp)}')
    io = c.CmdIO(node)
    if not io.wait_ready(5.0):
        raise Stop('cmd_server가 없어요 (ros2 run fairino_hardware_v3_9_7 ros2_cmd_server)')
    cam = open_cam() if use_cam else None
    try:
        def seq(cam_used):
            io.call_ok(c.act_gripper())
            io.call_ok(c.jnt_point(1, above['joints_deg']))
            if use_cam:
                io.call_ok(c.jnt_point(2, mix_look['joints_deg']))
            print(f'\n{pf} 가 MIX 에 꽂혀 있는지, 꽂이 자리가 비었는지, E-STOP 에 손이 닿는지 확인하세요.')
            if input('움직이려면 MOVE 입력: ').strip() != 'MOVE':
                raise Stop('취소했어요')

            def step(desc):
                if P('step'):
                    if input(f'  → {desc}. Enter = 진행, q = 끝: ').strip().lower() == 'q':
                        raise Stop('끝냈어요 (그리퍼 상태 그대로)')
                else:
                    print(f'  → {desc}')

            def move(cmd, desc, tcp=None, joints=None):
                step(desc)
                io.call_ok(cmd)
                io.wait_arrive(tcp=tcp, joints=joints)

            def grip(pct, desc):
                step(desc)
                io.call_ok(c.move_gripper(pct))
                time.sleep(P('grip_settle_s'))

            grab = list(down['tcp'])
            if use_cam:
                move(c.movej(2, speed), f'MoveJ → {pf}_MIX_LOOK', joints=mix_look['joints_deg'])
                time.sleep(0.5)
                m, _ = measure(io, cam_used, data, P('save_dir'))
                if mode == 'teach_mix':
                    data['vision']['reference_mix'] = {
                        'x': round(m[0], 2), 'y': round(m[1], 2), 'z': round(m[2], 2), 'yaw_deg': round(m[3], 2),
                        'at': datetime.datetime.now().isoformat(timespec='seconds')}
                    teach_file.save(path, data)
                    print('MIX 기준 마커 위치를 저장했어요. 이제 mode:=return 으로 빼면 카메라로 보정해요.')
                    return
                r = v['reference_mix']
                r = (r['x'], r['y'], r['z'], r['yaw_deg'])
                dxy = math.hypot(m[0] - r[0], m[1] - r[1])
                dyaw = 0.0 if is_circle(v) else g.fold_deg(m[3] - r[3], float(v.get('symmetry_deg', 0)))
                dz = m[2] - r[2]
                print(f'  MIX 기준과 차이: 이동 {dxy:.1f} mm, 회전 {dyaw:+.1f}°, 높이 {dz:+.1f} mm')
                if dxy > 10 or abs(dyaw) > 20 or abs(dz) > 5:
                    raise Stop('깔때기가 MIX 에서 너무 많이 밀렸어요 (허용 10mm, 20°, 높이 5mm). 손으로 바로 놓아 주세요')
                grab = g.correct_pose(down['tcp'], r, (m[0], m[1], m[2], r[3] + dyaw))
                print(f'  잡을 점 (찍은 값) {fmt(down["tcp"])}')
                print(f'  잡을 점 (보정)    {fmt(grab)}')
            grab_up = list(grab)
            grab_up[2] = above['tcp'][2]
            for pid, p in ((1, above['tcp']), (2, grab), (3, lift), (4, holder_grasp), (5, pre), (6, grab_up)):
                io.call_ok(c.cart_point(pid, p))

            grip(100, '그리퍼 열기')
            move(c.movej(1, speed), f'MoveJ → {pf}_PLACE_ABOVE', joints=above['joints_deg'])
            move(c.movel(6, speed), 'MoveL → 잡을 점 위', tcp=grab_up)
            move(c.movel(2, speed), 'MoveL → 잡을 점 (막대 높이)', tcp=grab)
            grip(gpct, f'잡기 ({gpct}%)')
            if P('confirm_grasp') and \
                    input('  제대로 잡았나요? Enter = 계속, q = 끝: ').strip().lower() == 'q':
                raise Stop('끝냈어요 (그리퍼는 잡은 채로 있어요)')
            move(c.movel(6, speed), 'MoveL → 위로 빼기', tcp=grab_up)
            move(c.movel(3, speed), 'MoveL → 꽂이 위', tcp=lift)
            move(c.movel(4, speed), 'MoveL → 꽂이에 내리기', tcp=holder_grasp)
            grip(100, '그리퍼 열기')
            move(c.movel(5, speed), 'MoveL → 꽂이 위 (빠지기)', tcp=pre)
            print('원래 꽂이에 돌려놓았어요.')

        if cam is not None and P('show'):
            proxy = live_view.CamProxy(cam)
            viewer = make_viewer(cam, v)
            box = {}

            def worker():
                try:
                    seq(proxy)
                except BaseException as e:  # noqa: BLE001 메인 스레드에서 다시 던진다
                    box['err'] = e

            th = threading.Thread(target=worker, daemon=True)
            th.start()
            try:
                while th.is_alive():
                    viewer.tick(proxy)
                t_end = time.time() + 3.0
                while time.time() < t_end:
                    viewer.tick(proxy)
            finally:
                viewer.close()
            if 'err' in box:
                raise box['err']
        else:
            seq(cam)
    except (KeyboardInterrupt, c.CommandError):
        io.stop()
        raise
    finally:
        if cam is not None:
            cam.close()


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('funnel_pick')
    for k, v in (('mode', 'run'), ('points_file', ''), ('speed', 0.0), ('step', True),
                 ('grip_settle_s', 1.5), ('save_dir', 'data/look'), ('show', True),
                 ('confirm_grasp', True)):
        node.declare_parameter(k, v)
    P = lambda k: node.get_parameter(k).value  # noqa: E731
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()

    mode = P('mode')
    path = P('points_file') or DEFAULT_FILE
    io = cam = None
    code = 0
    try:
        if mode not in ('teach', 'check', 'run', 'teach_mix', 'return'):
            raise Stop(f'mode 는 teach, check, run, teach_mix, return 중 하나: {mode}')
        data = teach_file.load(path)
        speed = float(P('speed') or data.get('speed_pct', 10))
        if not 0 < speed <= MAX_SPEED:
            raise Stop(f'속도 {speed}%는 안 돼요 (0 < speed <= {MAX_SPEED})')
        v = data['vision']
        pf = data.get('point_prefix', 'CM_FUNNEL')   # 젓는 봉은 CM_STIR
        look = need_point(data, f'{pf}_LOOK', joints=True)
        taught_grasp = need_point(data, f'{pf}_GRASP')['tcp']
        if mode == 'run':
            above = need_point(data, f'{pf}_PLACE_ABOVE', joints=True)
            down = need_point(data, f'{pf}_PLACE_DOWN')
            gpct = grasp_pct(data)
        if mode in ('return', 'teach_mix'):
            run_return(node, P, data, pf, speed, taught_grasp, path, mode)
            return
        ref = v.get('reference')
        if mode != 'teach' and not ref:
            raise Stop('기준 마커 위치가 없어요. 먼저 mode:=teach 를 실행하세요')

        print(f'파일: {path}\n모드: {mode}   속도 {speed}%')
        io = c.CmdIO(node)
        if not io.wait_ready(5.0):
            raise Stop('cmd_server가 없어요 (ros2 run fairino_hardware_v3_9_7 ros2_cmd_server)')
        from cm_teach_test import rs_marker
        try:
            cam = rs_marker.D435()
        except ImportError:
            raise Stop('pyrealsense2가 없어요: pip3 install --user pyrealsense2')
        except RuntimeError as e:
            raise Stop(f'D435를 열 수 없어요: {e} (funnel_check·aruco_view·realsense 노드를 끄세요)')

        viewer = None

        def say(status=None, lines=None):
            if viewer is not None:
                if status is not None:
                    viewer.status = status
                if lines is not None:
                    viewer.lines = list(lines)

        rf = v.get('refine') or None                      # 가까이서 한 번 더 보기 (cap)
        near_data = dict(data)
        if rf:
            near_data['vision'] = dict(v, frames=int(rf.get('frames', v['frames'])))

        def run_seq(cam_used):
            print(f'\nE-STOP에 손이 닿는지 확인하세요. 로봇이 {pf}_LOOK 으로 움직입니다.')
            if input('움직이려면 MOVE 입력: ').strip() != 'MOVE':
                raise Stop('취소했어요')

            def step(desc):
                if P('step'):
                    a = input(f'  → {desc}. Enter = 진행, q = 끝: ').strip().lower()
                    if a == 'q':
                        raise Stop('끝냈어요')
                else:
                    print(f'  → {desc}')

            def move(cmd, desc, tcp=None, joints=None, quiet=False):
                if not quiet:
                    step(desc)
                say(f'moving: {cmd}')
                io.call_ok(cmd)
                io.wait_arrive(tcp=tcp, joints=joints)     # 실제로 도착할 때까지

            def grip(pct, desc):
                step(desc)
                say(f'gripper {pct}%')
                io.call_ok(c.move_gripper(pct))
                time.sleep(P('grip_settle_s'))
                say('ready')

            # 확인 자세로
            io.call_ok(c.act_gripper())
            io.call_ok(c.jnt_point(1, look['joints_deg']))
            if mode == 'run':
                grip(100, '그리퍼 열기')
            move(c.movej(1, speed), f'MoveJ → {pf}_LOOK', joints=look['joints_deg'])
            time.sleep(0.5)                                  # 흔들림이 멈출 때까지
            say('measuring')
            m, res = measure(io, cam_used, data, P('save_dir'))
            say('measured', [f'detected {res["n_ok"]}/{res["n_total"]}   {res["side_px"]:.0f}px',
                             f'marker x {m[0]:.1f}  y {m[1]:.1f}  z {m[2]:.1f} mm   yaw {m[3]:.1f} deg'])

            if mode == 'teach':
                data['vision']['reference'] = {
                    'x': round(m[0], 2), 'y': round(m[1], 2), 'z': round(m[2], 2),
                    'yaw_deg': round(m[3], 2), 'side_px': round(res['side_px'], 1),
                    'at': datetime.datetime.now().isoformat(timespec='seconds')}
                if rf:   # 12-29 가까이서 한 번 더: 찍은 GRASP 위 refine 높이에서 본 기준도 저장
                    rpose = g.offset_z(taught_grasp, float(rf.get('height_mm', 150)))
                    d = math.dist(io.tcp_pose()[:3], rpose[:3])
                    if d > data.get('max_linear_mm', 250):
                        raise Stop(f'가까이 보는 자리까지 직선 {d:.0f}mm 가 너무 길어요')
                    io.call_ok(c.cart_point(1, rpose))
                    io.call_ok(c.cart_point(2, look['tcp']))
                    move(c.movel(1, speed), '가까이 보기 (찍은 GRASP 위, 기준용)', tcp=rpose)
                    time.sleep(0.5)
                    m2, res2 = measure(io, cam_used, near_data, P('save_dir'))
                    data['vision']['reference_near'] = {
                        'x': round(m2[0], 2), 'y': round(m2[1], 2), 'z': round(m2[2], 2),
                        'yaw_deg': round(m2[3], 2), 'side_px': round(res2['side_px'], 1),
                        'at': datetime.datetime.now().isoformat(timespec='seconds')}
                    move(c.movel(2, speed), f'MoveL → {pf}_LOOK (돌아가기)', tcp=look['tcp'])
                teach_file.save(path, data)
                print('기준 마커 위치를 저장했어요' + (' (멀리·가까이 둘 다)' if rf else '') +
                      '. 이제 mode:=check 로 확인하세요.')
                return

            r = (ref['x'], ref['y'], ref['z'], ref['yaw_deg'])
            dxy = math.hypot(m[0] - r[0], m[1] - r[1])
            # 정사각형 손잡이(symmetry_deg 90)는 90° 돌려 잡아도 같다 → 가장 적게 도는 쪽
            dyaw = 0.0 if is_circle(v) else g.fold_deg(m[3] - r[3], float(v.get('symmetry_deg', 0)))
            m = (m[0], m[1], m[2], r[3] + dyaw)
            dz = m[2] - r[2]
            print(f'  기준과 차이: 이동 {dxy:.1f} mm, 회전 {dyaw:+.1f}°, 높이 {dz:+.1f} mm')
            say(lines=(viewer.lines if viewer else []) +
                [f'vs reference: shift {dxy:.1f} mm   rot {dyaw:+.1f} deg   dz {dz:+.1f} mm'])
            if dxy > v['max_shift_mm'] or abs(dyaw) > v['max_yaw_deg'] or abs(dz) > v['max_dz_mm']:
                raise Stop(f'기준보다 너무 많이 달라요 (허용: {v["max_shift_mm"]}mm, '
                           f'{v["max_yaw_deg"]}°, 높이 {v["max_dz_mm"]}mm). 물체 위치를 확인하세요')

            grasp = g.correct_pose(taught_grasp, r, m)
            pre = g.offset_z(grasp, float(data.get('pre_mm', 60)))
            lift = g.offset_z(grasp, float(data.get('lift_mm', 120)))
            print(f'  잡는 점 (찍은 값)  {fmt(taught_grasp)}')
            print(f'  잡는 점 (계산)     {fmt(grasp)}')
            print(f'  접근점             {fmt(pre)}')
            say(lines=(viewer.lines if viewer else []) +
                [f'grasp taught   {fmt(taught_grasp)}', f'grasp computed {fmt(grasp)}'])
            if mode == 'check':
                print('check 모드라 여기서 멈춰요. 계산한 잡는 점이 찍은 값과 몇 mm 안이면 정상이에요.')
                return

            start = io.tcp_pose()
            if rf and v.get('reference_near'):
                # 12-29 가까이서 한 번 더 보고 맞추기 (뚜껑처럼 여유가 5mm 밖에 없을 때)
                rn = v['reference_near']
                rn = (rn['x'], rn['y'], rn['z'], rn['yaw_deg'])
                rpose = g.offset_z(grasp, float(rf.get('height_mm', 150)))
                d = math.dist(start[:3], rpose[:3])
                if d > data.get('max_linear_mm', 250):
                    raise Stop(f'가까이 보는 자리까지 직선 {d:.0f}mm 가 너무 길어요')
                io.call_ok(c.cart_point(1, rpose))
                move(c.movel(1, speed), '가까이 보기 (잡는 점 위)', tcp=rpose)
                time.sleep(0.5)
                m2, _ = measure(io, cam_used, near_data, P('save_dir'))
                dyaw2 = 0.0 if is_circle(v) else g.fold_deg(m2[3] - rn[3], float(v.get('symmetry_deg', 0)))
                grasp2 = g.correct_pose(taught_grasp, rn, (m2[0], m2[1], m2[2], rn[3] + dyaw2))
                fix = math.hypot(grasp2[0] - grasp[0], grasp2[1] - grasp[1])
                print(f'  가까이 본 보정: {fix:.1f} mm  → 잡는 점 {fmt(grasp2)}')
                if fix > float(rf.get('max_fix_mm', 12)):
                    raise Stop(f'멀리 본 값과 가까이 본 값이 {fix:.1f}mm 나 달라요 (허용 {rf.get("max_fix_mm", 12)}mm)')
                grasp = grasp2
                pre = g.offset_z(grasp, float(data.get('pre_mm', 60)))
                lift = g.offset_z(grasp, float(data.get('lift_mm', 120)))
                start = rpose
            elif rf:
                print('  (reference_near 가 없어서 가까이 보기는 건너뜀 → mode:=teach 다시)')

            # 점 등록 (번호는 1부터 연속)
            io.call_ok(c.cart_point(1, pre))
            io.call_ok(c.cart_point(2, grasp))
            io.call_ok(c.cart_point(3, lift))
            io.call_ok(c.cart_point(4, down['tcp']))
            io.call_ok(c.cart_point(5, above['tcp']))
            io.call_ok(c.jnt_point(2, above['joints_deg']))

            for a, b, name in ((start, pre, '접근점'), (pre, lift, '들기')):
                d = math.dist(a[:3], b[:3])
                if d > data.get('max_linear_mm', 250):
                    raise Stop(f'{name}까지 직선 {d:.0f}mm 가 너무 길어요')

            move(c.movel(1, speed), 'MoveL → 접근점 (잡는 점 위)', tcp=pre)
            move(c.movel(2, speed), 'MoveL → 잡는 점', tcp=grasp)
            grip(gpct, f'잡기 ({gpct}%)')
            if P('confirm_grasp') and \
                    input('  제대로 잡았나요? Enter = 계속, q = 끝: ').strip().lower() == 'q':
                raise Stop('끝냈어요 (그리퍼는 잡은 채로 있어요)')
            move(c.movel(3, speed), 'MoveL → 들기', tcp=lift)
            lift_joints = io.joints_deg()                   # 돌아올 때 MoveJ 로 쓴다
            io.call_ok(c.jnt_point(3, lift_joints))
            move(c.movej(2, speed), f'MoveJ → {pf}_PLACE_ABOVE', joints=above['joints_deg'])
            move(c.movel(4, speed), f'MoveL → {pf}_PLACE_DOWN (넣기)', tcp=down['tcp'])

            if data.get('action', 'place') != 'stir':
                grip(100, '그리퍼 열기')
                move(c.movel(5, speed), f'MoveL → {pf}_PLACE_ABOVE (빠지기)', tcp=above['tcp'])
                print('놓았어요.')
                return

            # 젓기: DOWN 에서 위아래 왕복 → 빼서 원래 꽂이에 돌려놓기
            st = data.get('stir') or {}
            n = int(st.get('count', 5))
            stroke = float(st.get('stroke_mm', 30))
            sv = min(float(st.get('speed_pct', speed)), 30.0)
            up = g.offset_z(down['tcp'], stroke)
            io.call_ok(c.cart_point(6, up))
            step(f'젓기 {n}번 (위아래 {stroke:.0f}mm, 속도 {sv:.0f}%)')
            for i in range(n):
                say(f'stir {i + 1}/{n}')
                move(c.movel(6, sv), '', tcp=up, quiet=True)
                move(c.movel(4, sv), '', tcp=down['tcp'], quiet=True)
            print(f'  젓기 {n}번 끝')
            move(c.movel(5, speed), f'MoveL → {pf}_PLACE_ABOVE (봉 빼기)', tcp=above['tcp'])
            move(c.movej(3, speed), 'MoveJ → 들기 자리 (꽂이 위로 돌아가기)', joints=lift_joints)
            move(c.movel(2, speed), 'MoveL → 잡았던 점 (꽂이에 꽂기)', tcp=grasp)
            grip(100, '그리퍼 열기')
            move(c.movel(1, speed), 'MoveL → 접근점 (빠지기)', tcp=pre)
            print('저어서 봉을 꽂이에 돌려놓았어요.')

        if P('show'):
            proxy = live_view.CamProxy(cam)
            viewer = make_viewer(cam, v)
            box = {}

            def worker():
                try:
                    run_seq(proxy)
                except BaseException as e:  # noqa: BLE001 메인 스레드에서 다시 던진다
                    box['err'] = e

            th = threading.Thread(target=worker, daemon=True)
            th.start()
            try:
                while th.is_alive():
                    viewer.tick(proxy)
                t_end = time.time() + 3.0              # 끝난 뒤 결과 화면을 잠깐 더 보여 준다
                while time.time() < t_end:
                    viewer.tick(proxy)
            finally:
                viewer.close()
            if 'err' in box:
                raise box['err']
        else:
            run_seq(cam)
    except Stop as e:
        print('멈춤:', e)
        code = 1
    except KeyboardInterrupt:
        print('\nCtrl+C: 정지합니다')
        if io is not None:
            io.stop()
        code = 1
    except c.CommandError as e:
        print('오류:', e)
        if io is not None:
            io.stop()
        code = 1
    finally:
        if cam is not None:
            cam.close()
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)
    raise SystemExit(code)


if __name__ == '__main__':
    main()
