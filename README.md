# Autonomous House Tour

ROS 2 Jazzy + Gazebo Harmonic in Docker, with the `small_house` world. Requires Docker Desktop.

```bash
docker compose build                  # first time only
docker compose up -d
docker compose exec sim small_house
```

Open http://localhost:6080/vnc.html and click Connect to see Gazebo.

```bash
docker compose exec sim bash          # shell in the container
docker compose down                   # stop
```


### Phase 1 (Robot initial position = 6.27, -3.81, 0.5 (x,y,z))

To run Phase 1 testing.

```bash
docker compose exec sim bash /workspace/docker/start-phase1.sh
```

In a new terminal.

```bash
docker compose exec sim bash -lc 'source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 /workspace/student_example/minimal_policy.py'
```
