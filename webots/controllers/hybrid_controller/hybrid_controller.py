"""Hybrid toroidal drone controller: Step 3 bring-up only.

Enables every device on the HybridToroidalDrone PROTO and holds the four
propeller motors at zero, so the robot rests in its 8 deg ground stance.
Flight and ground control (pid.py, mixer.py) arrive in Step 4.

Bench mode: when the environment variable HYBRID_BENCH holds the path of a JSON
config, the Step 3 spawn/physics bench in analysis/step3_bench.py runs instead
(started by analysis/verify_step3.py). HYBRID_DEMO runs the scripted demo video
choreography in analysis/demo_showcase.py (started by analysis/make_demo_video.py).
"""
import os
import sys

from controller import Supervisor

robot = Supervisor()
dt = int(robot.getBasicTimeStep())

if os.environ.get("HYBRID_DEMO"):  # scripted demo choreography + video frames (analysis/demo_showcase.py)
    sys.path.insert(0, os.path.normpath(os.path.join(robot.getProjectPath(), "..", "analysis")))
    import demo_showcase  # noqa: E402

    demo_showcase.run(robot, os.environ["HYBRID_DEMO"])
    sys.exit(0)

if os.environ.get("HYBRID_BENCH"):
    sys.path.insert(0, os.path.normpath(os.path.join(robot.getProjectPath(), "..", "analysis")))
    import step3_bench  # noqa: E402

    step3_bench.run(robot, os.environ["HYBRID_BENCH"])
    sys.exit(0)

if robot.getModel() != "HybridToroidalDrone":  # e.g. the studio "director" robot when no demo is running
    while robot.step(dt) != -1:
        pass
    sys.exit(0)

motors = [robot.getDevice(f"m{i}") for i in range(1, 5)]
for m in motors:
    m.setPosition(float("inf"))
    m.setVelocity(0.0)
sensors = ["imu", "gyro", "gps", "accelerometer", "down_camera"] + [f"hoop_m{i}" for i in range(1, 5)]
for name in sensors:
    robot.getDevice(name).enable(dt)
print(f"hybrid_controller (Step 3 bring-up): {len(motors)} propeller motors at 0 rad/s, {len(sensors)} sensors enabled", flush=True)

while robot.step(dt) != -1:
    pass
