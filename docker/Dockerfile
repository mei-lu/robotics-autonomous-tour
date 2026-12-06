# ROS 2 Jazzy + Gazebo Harmonic (ros-jazzy-ros-gz pulls in Harmonic),
# with a browser desktop (noVNC) so Mac and Windows hosts behave the same.
FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive \
    DISPLAY=:1 \
    LIBGL_ALWAYS_SOFTWARE=1 \
    QT_X11_NO_MITSHM=1 \
    TURTLEBOT3_MODEL=waffle_pi

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    ros-jazzy-turtlebot3-gazebo \
    xfce4 xfce4-terminal dbus-x11 \
    xvfb x11vnc novnc websockify x11-utils \
    mesa-utils libgl1-mesa-dri unzip \
    python3-colcon-common-extensions ros-jazzy-rosidl-default-generators ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*

# PyTorch (CPU only) for the A2C policy
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir --break-system-packages torch==2.5.1 \
       --index-url https://download.pytorch.org/whl/cpu

# small_house was built for Gazebo Classic. Two fixes for Harmonic:
#  1. mesh URIs are "file://models/<name>/..." (relative), rewrite to model://
#  2. the world lists no systems, so add physics/sensors/etc. at the top
# Also fix two inertia typos that Harmonic rejects ("invalid inertia"), and
# link photos/ where the portrait meshes look for it (../../../../photos).
COPY small_house.zip /tmp/small_house.zip
COPY docker/harmonic_systems.xml /tmp/harmonic_systems.xml
RUN unzip -q /tmp/small_house.zip -d /opt/small_house \
    && find /opt/small_house/models -name model.sdf \
       -exec sed -i 's#file://models/#model://#g' {} + \
    && sed -i 's#<iyy>0</iyy>#<iyy>0.1</iyy>#' \
       /opt/small_house/models/aws_robomaker_residential_Dumbbell_01/model.sdf \
    && sed -i '/<iyz>/{n;s#ixx>#izz>#g}' \
       /opt/small_house/models/aws_robomaker_residential_ShoeRack_01/model.sdf \
    && sed -i "/<world name='default'>/r /tmp/harmonic_systems.xml" \
       /opt/small_house/small_house.world \
    && ln -s /opt/small_house/photos /opt/photos \
    && rm /tmp/small_house.zip /tmp/harmonic_systems.xml

COPY docker/start-vnc.sh /usr/local/bin/start-vnc.sh
COPY docker/small_house.sh /usr/local/bin/small_house
RUN chmod +x /usr/local/bin/start-vnc.sh /usr/local/bin/small_house \
    && echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc

WORKDIR /workspace
EXPOSE 6080
CMD ["/usr/local/bin/start-vnc.sh"]
