# Autonomous House Tour

A TurtleBot3 that gives a tour of the small_house world in Gazebo, using A2C. Runs in Docker.

```bash
docker compose build
docker compose up
```

Then open http://localhost:6080/vnc.html and click Connect.

## Running the tour

The trained policy is already saved in `tour/checkpoints/policy.pt`. While `docker compose up` is running, open another terminal:

```bash
docker compose exec sim bash
source /workspace/ros2_ws/install/setup.bash && cd /workspace/tour
python3 a2c.py tour
```

`python3 baseline.py` runs the baseline instead (no learning).

## Retraining

Training saves over `tour/checkpoints/policy.pt`, so back it up first if you want to keep it. `git checkout tour/checkpoints/policy.pt` also gets it back.

We train on the 2D floor plan, not in Gazebo, so you don't need `docker compose up` for this:

```bash
docker compose run --rm sim bash -c "source /opt/ros/jazzy/setup.bash && cd /workspace/tour && python3 a2c.py train --map"
```

Ctrl+C to stop, it saves when you stop. Use `--resume` to keep training the current policy, and `eval --map` instead of `train --map` to test it.
