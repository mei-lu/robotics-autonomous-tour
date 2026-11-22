#!/usr/bin/env bash
# starts everything when the container comes up. logs go to /tmp/logs
set -e
source /opt/ros/jazzy/setup.bash
cd /workspace
mkdir -p /tmp/logs

export GZ_SIM_RESOURCE_PATH=/opt/small_house:/opt/small_house/models:/opt/ros/jazzy/share/turtlebot3_gazebo/models
# same top speed as a real waffle pi
export HW3_LINEAR_SPEED_LIMIT=0.26
export HW3_ANGULAR_SPEED_LIMIT=1.0

# desktop in the browser. a restart leaves an old lock file behind so we delete it
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1
Xvfb :1 -screen 0 1600x900x24 -ac +extension GLX +render -noreset &> /tmp/logs/xvfb.log &
sleep 2
startxfce4 &> /tmp/logs/xfce.log &
x11vnc -display :1 -localhost -nopw -forever -shared -rfbport 5900 &> /tmp/logs/x11vnc.log &
websockify --web=/usr/share/novnc/ 6080 localhost:5900 &> /tmp/logs/novnc.log &

echo 'building the waypoint controller...'
(cd ros2_ws && colcon build --packages-select hw3_waypoint) &> /tmp/logs/build.log \
  || { cat /tmp/logs/build.log; exit 1; }
source ros2_ws/install/setup.bash
python3 robot_model.py --sim jazzy \
  --source /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_waffle_pi/model.sdf \
  --out models/waffle_pi_course.sdf

python3 - <<'PY'
import xml.etree.ElementTree as ET
tree = ET.parse('/opt/small_house/small_house.world')
world = tree.getroot().find('world')
# the house comes with its own robot, we spawn ours at the front door
for include in world.findall('include'):
    if include.findtext('uri').strip() == 'model://turtlebot3_waffle_pi':
        world.remove(include)
tree.write('/tmp/house.world')
PY

echo 'starting gazebo...'
# open the window after spawning the robot, otherwise it doesn't show up
gz sim -r -s /tmp/house.world &> /tmp/logs/gazebo.log &
gazebo_pid=$!
for i in {1..60}; do
  gz service -l 2>/dev/null | grep -q /world/default/create && break
  sleep 1
done
ros2 run ros_gz_sim create -world default -name waffle_pi -file models/waffle_pi_course.sdf \
  -x 6.27 -y -3.81 -z 0.01 -Y 0 &> /tmp/logs/spawn.log
gz sim -g &> /tmp/logs/gazebo-gui.log &

ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
  '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' \
  '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' &> /tmp/logs/bridge.log &
ros2 run ros_gz_image image_bridge /camera/image_raw &> /tmp/logs/camera.log &
ros2 run hw3_waypoint waypoint_server &> /tmp/logs/controller.log & # for the baseline
# where the lidar sits on the robot
ros2 run tf2_ros static_transform_publisher \
  --x -0.064 --y 0 --z 0.131 --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_footprint --child-frame-id base_scan &> /tmp/logs/lidar-tf.log &
rviz2 -d rviz/sensors.rviz &> /tmp/logs/rviz.log &

echo 'READY: http://localhost:6080/vnc.html'
# keep the container up while gazebo runs
wait $gazebo_pid
