# 조색 로봇 디지털 트윈 대시보드 (12-29)

표준 라이브러리만 써서 pip 설치가 필요 없다. 3D(three.js, urdf-loader)는 브라우저가 jsdelivr CDN 에서 받는다 (인터넷 필요).

## 켜기
```bash
cd ~/fr5_AccessionBot_bong/fr5_AccessionBot_bong
colcon build --packages-select cm_teach_test
bash src/dashboard/run_dashboard.sh        # cam_server(8765) + 대시보드(8000)
```
브라우저: http://127.0.0.1:8000

## 구성
- `src/tools/cam_server.py`: D435·C922 를 이것만 연다. 영상을 HTTP 로 나눠 줌 (`/d435.mjpg`, `/c922.mjpg`, `/…/raw`)
- `cam_client.py`: cam_server 가 켜져 있으면 `funnel_pick`(rs_marker.D435)·`color_measure`·`cap_view` 가 카메라를 직접 열지 않고 여기서 받는다 (환경 변수 없이 127.0.0.1:8765 를 0.3초 확인). 끄려면 `CAM_SERVER=off`
- `server.py`: `/api/state` (관절·TCP 5번/초 cmd_server 에서 읽기, data/status.json, tubes.json, 측정 CSV, demo_colors.yaml), `/api/scene` (yaml 점 → 3D 물건 자리)
- `static/`: 화면. 3D 트윈(FR5 URDF + 튜브·MIX·깔때기·봉·뚜껑), 카메라 2개 실시간, 목표·결과 색, 진행 단계, 튜브 양, 최근 측정, 기록
- `cycle` 이 단계마다 `data/status.json` 을 쓴다

## 3D 물건 따라가기
그 물건을 쓰는 단계에서 플랜지가 그 물건 잡는 자리(찍은 GRASP)에 오면 잡은 것으로 보고 손을 따라가게 하고,
80mm 넘게 움직인 뒤 놓는 자리(MIX·꽂이)에 오면 내려놓는다. 사이클이 끝나거나 처음 열면 끝난 단계로 자리를 정한다.
