# src — FR5 조색 로봇 ROS 2 패키지

저장소 최상위를 그대로 워크스페이스로 쓴다 (P04 7.1).

```
src/
├── color_interfaces/   msg 6, srv 9, action 1 (P04-1 그대로)          ament_cmake
├── color_bringup/      launch 4개, config/*.yaml, 공용 설정 읽기       ament_python
├── color_app/          task_manager_node(상태 머신), ui_node(PyQt5)
├── color_model/        core.py(흡광 모델), color_model_node, fit_eps
├── color_vision/       inspect_node(C922), cell_vision_node(D435), sample_tool
├── color_motion/       motion_node, moveit_client, skills, pour_table
├── fr5_driver/         fr5_driver_node, sdk_wrapper, fr5_check
├── fr5_moveit_config/  (아직 없음) MoveIt Setup Assistant로 만든다
└── tools/check_env.sh  개발 환경 점검
```

## 처음 한 번

```bash
cd ~/fr5_AccessionBot_bong/fr5_AccessionBot_bong     # 저장소 최상위
bash src/tools/check_env.sh                           # 빠진 것과 설치 명령이 나온다
source /opt/ros/humble/setup.bash
colcon build --symlink-install                        # config를 src에서 고치면 바로 반영
source install/setup.bash
colcon test --packages-select color_model color_app color_motion color_vision fr5_driver
colcon test-result --verbose
```

`--symlink-install`을 써야 `src/color_bringup/config/*.yaml`을 고친 게 다시 빌드하지 않아도 반영된다.
실행 중 생기는 파일(cell_state.yaml, colorbot.db, images/, samples.csv)은 `COLORBOT_DATA`가 없으면
**실행한 폴더의 data/**에 생긴다. 저장소 최상위에서 실행하면 된다 (data/는 git 제외).

## 설계와 다른 점

- **설정 읽기**: P05 1.2는 YAML을 ROS 파라미터로 넘기도록 했지만, ROS 파라미터 파일은 `null`과
  중첩 리스트(`level_cal: [[px, mL], ...]`)를 받지 못한다. 그래서 노드는 `config_dir` 하나만 받고
  `color_bringup/config.py`로 YAML을 직접 읽는다. null 검사(208)는 그대로.
- **split_shots**: P05 2.3 예시(7mL → 3번)에 맞추려고 개수를 내림으로 정한다 (한 번에 2mL 이상).
- **robot.yaml 추가 키**: `joint_names`, `planning_group`, `tcp_link`, `planning_time_s`
  (MoveIt 설정이 나와야 정해지는 값).

## 구현 상태

| 패키지 | 된 것 | 남은 것 (마일스톤) |
|---|---|---|
| color_interfaces | 전부 | - |
| color_model | core.py 전부 + 시험 U-01~06, 노드, fit_eps | FitModel의 include_runs (선택) |
| color_app | 상태 머신 전체, 셀 상태, DB, 명령 처리 + 시험 U-08~11, 화면 골격 | upright 동작 (M3) |
| fr5_driver | SDK 래퍼, 서보 궤적 실행, 상태·그리퍼, sim 모드, fr5_check | **SDK 함수 이름을 설치 버전과 맞추기 (M0)**, blend 모드 |
| color_motion | MoveIt 호출 전부, HOME, 따르기 표 + 시험 U-07 | PICK/PLACE/POUR/FUNNEL (M1), PRESENT (M2), STIR (M3), 충돌 물체 |
| color_vision | inspect_node 전부, sample_tool, aruco 함수 | cell_vision 서비스 3개 (M3) |
| fr5_moveit_config | - | Setup Assistant (M0) |

## M0: MoveIt 실물

1. `ros2 run fr5_driver fr5_check` — SDK 접속, 관절값, 그리퍼 읽기. 에러가 나면
   `fr5_driver/sdk_wrapper.py`의 `# SDK:` 줄을 설치한 SDK 버전 문서와 맞춘다.
2. `ros2 run fr5_driver fr5_check --gripper` — 그리퍼 열고 닫기 (주변 비우고).
3. **fr5_moveit_config 만들기**: `ros2 launch moveit_setup_assistant setup_assistant.launch.py`
   - FR5 URDF(FAIRINO 제공 `fairino_description` 등)에 `flange`(wrist3 +100mm), `tcp`(flange +155mm),
     그리퍼·카메라 몸체를 넣은 xacro를 쓴다
   - 그룹 이름 → `robot.yaml planning_group`, 관절 이름 → `robot.yaml joint_names`
   - 컨트롤러: `fr5_arm_controller`, 형식 `FollowJointTrajectory`
     (moveit_controllers.yaml의 action_ns: `follow_joint_trajectory`)
   - 출력 위치: `src/fr5_moveit_config`
4. `ros2 launch color_bringup robot.launch.py mode:=mock` — RViz에서 계획·실행 (가짜 컨트롤러)
5. `cell.yaml home_joints_deg` 티칭 후 motion_node HOME 시험:
   ```bash
   ros2 run color_motion motion_node
   ros2 action send_goal /motion/skill color_interfaces/action/Skill "{skill: 0}" --feedback
   ```
6. `robot.yaml`의 `vel_scale`을 0.1로 낮추고 `mode:=real`로 같은 시험

## M2: 흡광 모델 (주사기)

```bash
ros2 run color_vision sample_tool --pick-roi --device 4        # ROI 잡기 → inspect.yaml
ros2 run color_vision sample_tool --device 4 --csv data/samples.csv
#   물만: W0 0 0 0 20 / 희석: R1 1 0 0 19, R2 2 0 0 18 ... / 검증: MIX1 5 5 0 10
ros2 run color_model fit_eps --samples data/samples.csv --out src/color_bringup/config/eps.yaml
```
카메라 번호는 `v4l2-ctl --list-devices`로 확인한다. 노출·WB는 측정 전에 고정한다
(`v4l2-ctl -d /dev/video4 -l`로 컨트롤 이름 확인 → inspect.yaml `camera`에 값 기록).
