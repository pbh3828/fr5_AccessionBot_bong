#!/usr/bin/env bash
# 조색 로봇 개발 환경 점검 (P04 8.3). 저장소 최상위에서:
#   bash src/tools/check_env.sh
# 결과 끝에 빠진 것을 설치하는 명령을 모아서 보여 준다.

ROBOT_IP="${ROBOT_IP:-192.168.57.2}"
ok()   { printf '  \e[32mOK\e[0m   %s\n' "$1"; }
bad()  { printf '  \e[31mNO\e[0m   %s\n' "$1"; MISSING+=("$2"); }
warn() { printf '  \e[33m!!\e[0m   %s\n' "$1"; }
MISSING=()

echo "== OS / ROS"
. /etc/os-release 2>/dev/null
[[ "$VERSION_ID" == "22.04" ]] && ok "Ubuntu $VERSION_ID" || warn "Ubuntu ${VERSION_ID:-?} (설계는 22.04)"
if [[ -z "$ROS_DISTRO" && -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
  warn "ROS가 source 안 돼 있어서 /opt/ros/humble/setup.bash를 불렀어요 (~/.bashrc에 넣기 권장)"
fi
[[ "$ROS_DISTRO" == "humble" ]] && ok "ROS 2 $ROS_DISTRO" || bad "ROS 2 Humble 없음" "ros-humble-desktop"
command -v colcon >/dev/null && ok "colcon" || bad "colcon 없음" "python3-colcon-common-extensions"

echo "== ROS 패키지"
for p in moveit_msgs:ros-humble-moveit moveit_ros_move_group:ros-humble-moveit \
         moveit_setup_assistant:ros-humble-moveit-setup-assistant \
         moveit_configs_utils:ros-humble-moveit-configs-utils \
         control_msgs:ros-humble-control-msgs realsense2_camera:ros-humble-realsense2-camera \
         usb_cam:ros-humble-usb-cam cv_bridge:ros-humble-cv-bridge tf2_ros:ros-humble-tf2-ros \
         rosidl_default_generators:ros-humble-rosidl-default-generators; do
  pkg="${p%%:*}"; apt="${p##*:}"
  ros2 pkg prefix "$pkg" >/dev/null 2>&1 && ok "$pkg" || bad "$pkg" "$apt"
done

echo "== Python"
py() { python3 -c "$1" 2>/dev/null; }
v=$(py "import numpy; print(numpy.__version__)")
if [[ -z "$v" ]]; then bad "numpy 없음" "pip:numpy<2"
elif [[ "${v%%.*}" -ge 2 ]]; then warn "numpy $v (cv_bridge 등 Humble 바이너리는 numpy<2 필요)"; MISSING+=("pip:numpy<2")
else ok "numpy $v"; fi
v=$(py "import scipy; print(scipy.__version__)") && [[ -n "$v" ]] && ok "scipy $v" || bad "scipy" "python3-scipy"
v=$(py "import skimage; print(skimage.__version__)") && [[ -n "$v" ]] && ok "scikit-image $v" || bad "scikit-image" "python3-skimage"
v=$(py "import yaml; print(yaml.__version__)") && [[ -n "$v" ]] && ok "PyYAML $v" || bad "PyYAML" "python3-yaml"
v=$(py "from PyQt5.QtCore import QT_VERSION_STR; print(QT_VERSION_STR)") && [[ -n "$v" ]] && ok "PyQt5 (Qt $v)" || bad "PyQt5" "python3-pyqt5"
v=$(py "import cv2; print(cv2.__version__)")
if [[ -z "$v" ]]; then bad "OpenCV 없음" "pip:opencv-contrib-python<4.11"
else
  py "import cv2; cv2.aruco.ArucoDetector" && ok "OpenCV $v + aruco.ArucoDetector" \
    || { warn "OpenCV $v 에 ArucoDetector 없음 (4.7 이상 contrib 필요)"; MISSING+=("pip:opencv-contrib-python<4.11"); }
fi
py "import fairino.Robot" && ok "FAIRINO SDK (import fairino.Robot)" \
  || warn "FAIRINO SDK를 못 찾음: SDK 폴더를 PYTHONPATH에 넣거나 pip 설치 (이전 프로젝트에서 쓰던 것)"

echo "== 장비"
command -v v4l2-ctl >/dev/null && ok "v4l2-ctl" || bad "v4l2-ctl" "v4l-utils"
if command -v v4l2-ctl >/dev/null; then
  v4l2-ctl --list-devices 2>/dev/null | grep -A2 -i "c922" | sed 's/^/        /' || true
  v4l2-ctl --list-devices 2>/dev/null | grep -qi c922 && ok "C922 연결됨" || warn "C922 안 보임"
fi
if command -v rs-enumerate-devices >/dev/null; then
  rs-enumerate-devices -s 2>/dev/null | grep -qi "D435" && ok "D435 연결됨" || warn "D435 안 보임 (USB 3 포트인지)"
else
  warn "rs-enumerate-devices 없음 (librealsense2-utils). D435 확인 건너뜀"
fi
ping -c1 -W1 "$ROBOT_IP" >/dev/null 2>&1 && ok "FR5 컨트롤러 $ROBOT_IP ping" \
  || warn "FR5 $ROBOT_IP ping 안 됨 (이더넷 IP 192.168.57.x 설정 확인)"

echo
if ((${#MISSING[@]})); then
  apt=(); pip=()
  for m in "${MISSING[@]}"; do [[ "$m" == pip:* ]] && pip+=("'${m#pip:}'") || apt+=("$m"); done
  echo "== 설치 명령"
  ((${#apt[@]})) && echo "sudo apt install -y $(printf '%s ' "${apt[@]}" | tr ' ' '\n' | sort -u | tr '\n' ' ')"
  ((${#pip[@]})) && echo "pip3 install --user ${pip[*]}"
else
  echo "== 빠진 것 없음"
fi
