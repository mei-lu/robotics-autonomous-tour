#!/usr/bin/env bash
set -Ee -o pipefail

if [[ ! -f /opt/ros/jazzy/setup.bash || ! -d /workspace/ros2_ws/src/hw3_waypoint ]]; then
  echo 'Running' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
cd /workspace

export GZ_PARTITION=house_tour_phase1
export GZ_SIM_RESOURCE_PATH="/opt/small_house:/opt/small_house/models:/opt/ros/jazzy/share/turtlebot3_gazebo/models:${GZ_SIM_RESOURCE_PATH:-}"
export HW3_LINEAR_SPEED_LIMIT=0.10
export HW3_ANGULAR_SPEED_LIMIT=0.35
unset HW3_UNSAFE_DATA_COLLECTION

exec 9>/tmp/house-tour-phase1.lock
if ! flock -n 9; then
  exit 1
fi

if pgrep -f '[p]arameter_bridge|[i]mage_bridge|[w]aypoint_server|[m]inimal_policy.py' >/dev/null; then
  exit 1
fi

for file in robot_model.py student_example/minimal_policy.py course_tools/check_interfaces.py rviz/sensors.rviz; do
  [[ -f "$file" ]] || { echo "Missing /workspace/$file." >&2; exit 1; }
done
if grep -Fq -- '-2.75 <= goal.x <= 2.75' ros2_ws/src/hw3_waypoint/scripts/waypoint_server.py; then
  exit 1
fi

if ! command -v colcon >/dev/null || ! ros2 pkg prefix rosidl_default_generators >/dev/null 2>&1 || ! ros2 pkg prefix rviz2 >/dev/null 2>&1; then
  apt-get update
  apt-get install -y python3-colcon-common-extensions ros-jazzy-rosidl-default-generators ros-jazzy-rviz2
fi

(cd ros2_ws && colcon build --packages-select hw3_waypoint --event-handlers console_direct+)
source /workspace/ros2_ws/install/setup.bash
python3 robot_model.py --sim jazzy \
  --source /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_waffle_pi/model.sdf \
  --out /workspace/models/waffle_pi_course.sdf

run_dir=$(mktemp -d /tmp/house-tour-phase1.XXXXXX)
log_dir="/workspace/phase1-logs/$(date +%Y%m%d-%H%M%S)-$$"
mkdir -p "$log_dir"
pids=()
labels=()
cleanup() {
  local code=$?
  trap - EXIT INT TERM
  if ((${#pids[@]})); then
    timeout 3 gz topic -t /cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0}, angular: {z: 0}' >/dev/null 2>&1 || true
    for ((i=${#pids[@]}-1; i>=0; i--)); do
      kill -TERM -- "-${pids[i]}" 2>/dev/null || true
    done
    sleep 1
    for pid in "${pids[@]}"; do
      kill -KILL -- "-$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    done
  fi
  rm -rf -- "$run_dir"
  exit "$code"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start() {
  local label=$1
  shift
  setsid "$@" >"$log_dir/$label.log" 2>&1 9>&- &
  pids+=("$!")
  labels+=("$label")
}
check_processes() {
  for i in "${!pids[@]}"; do
    if ! kill -0 "${pids[i]}" 2>/dev/null; then
      tail -n 20 "$log_dir/${labels[i]}.log" >&2
      return 1
    fi
  done
}

# Remove the robot from the github house, remove section if we wanna keep it. I moved the robot by the fron door.
python3 - "$run_dir/phase1.world" <<'PY'
import sys
import xml.etree.ElementTree as ET
tree = ET.parse('/opt/small_house/small_house.world')
world = tree.getroot().find('world')
if world is None or world.get('name') != 'default':
    raise SystemExit('Expected the supplied house world named default.')
matches = [entry for entry in world.findall('include')
           if (entry.findtext('uri') or '').strip() == 'model://turtlebot3_waffle_pi']
if len(matches) != 1:
    raise SystemExit('Expected one original TurtleBot include; inspect the house before starting.')
world.remove(matches[0])
tree.write(sys.argv[1], encoding='utf-8', xml_declaration=True)
PY

echo 'Starting...'
start gazebo gz sim -r "$run_dir/phase1.world"
ready=0
for attempt in {1..60}; do
  check_processes
  if timeout 3 gz service -l 2>/dev/null | grep -q '/world/default/create'; then
    ready=1
    break
  fi
  sleep 1
done
[[ "$ready" == 1 ]] || { echo "Gazebo did not become ready; see $log_dir/gazebo.log" >&2; exit 1; }

timeout 30 ros2 run ros_gz_sim create -world default -name waffle_pi \
  -file /workspace/models/waffle_pi_course.sdf \
  -x 6.27 -y -3.81 -z 0.01 -Y 0 >"$log_dir/spawn.log" 2>&1

start bridge ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
  '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' \
  '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
start camera ros2 run ros_gz_image image_bridge /camera/image_raw
start controller ros2 run hw3_waypoint waypoint_server
start lidar-transform ros2 run tf2_ros static_transform_publisher \
  --x -0.064 --y 0 --z 0.131 --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_footprint --child-frame-id base_scan

ready=0
for attempt in {1..4}; do
  check_processes
  if python3 course_tools/check_interfaces.py >"$log_dir/interfaces.log" 2>&1; then
    ready=1
    break
  fi
done
[[ "$ready" == 1 ]] || { cat "$log_dir/interfaces.log"; echo "Sensor check failed; logs: $log_dir" >&2; exit 1; }
timeout 20 ros2 topic echo /camera/camera_info --once >"$log_dir/camera-info.log" 2>&1
cat "$log_dir/interfaces.log"
start rviz rviz2 -d /workspace/rviz/sensors.rviz

echo
echo 'READY. http://localhost:6080/vnc.html'
while true; do
  sleep 2
  check_processes
done
