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
