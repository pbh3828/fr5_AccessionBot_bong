#!/usr/bin/env bash
# 카메라 서버 + 대시보드를 같이 켠다 (12-29). 저장소 최상위에서: bash src/dashboard/run_dashboard.sh
# 이 터미널은 켜 둔다. 다른 터미널에서 cycle 을 돌릴 땐 거기서도 export CAM_SERVER=http://127.0.0.1:8765
set -e
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
[ -f ~/fairino_course/ros2_ws/install/setup.bash ] && source ~/fairino_course/ros2_ws/install/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
export CAM_SERVER=http://127.0.0.1:8765
python3 src/tools/cam_server.py "$@" &
CAM_PID=$!
trap 'kill $CAM_PID 2>/dev/null' EXIT
sleep 2
echo "브라우저에서 http://127.0.0.1:8000 을 여세요 (Ctrl+C 로 둘 다 끔)"
python3 src/dashboard/server.py --port 8000
