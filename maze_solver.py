"""
Maze solver for CoppeliaSim using right-wall following.

The script connects to the Pioneer P3DX robot through the ZeroMQ Remote API,
drives the robot with a right-wall-following policy, logs pose and sensor data,
and saves plots plus a CSV trace when the run ends.
"""

from __future__ import annotations

import csv
import math
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROBOT_PATH = '/PioneerP3DX'
LEFT_MOTOR_PATH = f'{ROBOT_PATH}/leftMotor'
RIGHT_MOTOR_PATH = f'{ROBOT_PATH}/rightMotor'
SENSOR_PATH_TEMPLATE = f'{ROBOT_PATH}/ultrasonicSensor[{{}}]'
GOAL_PATH = '/MazeGoal'
AUTO_ALIGN_START = True
START_YAW_OFFSET_DEG = 90.0

CONTROL_PERIOD = 0.05
V_BASE = 3.8
V_SLOW = 2.8
TURN_SPEED = 3.0
REVERSE_SPEED = 2.0
ENTRY_TURN_SPEED = 2.8
ENTRY_DRIVE_SPEED = 3.0
TARGET_DIST = 0.35
KP = 3.2
KD = 0.6
FRONT_STOP = 0.40
FRONT_WARN = 0.60
FRONT_AVOID_GAIN = 1.8
WALL_LOST_THRESHOLD = 0.95
SENSOR_MAX = 1.0
MAX_WHEEL_SPEED = 5.2
MAX_RUNTIME = 180.0
GOAL_TOLERANCE = 0.35
STUCK_WINDOW = 1.2
STUCK_DISTANCE = 0.05
ENTRY_ALIGN_STEPS = 18
ENTRY_DRIVE_STEPS = 12
RECOVERY_TURN_STEPS = 16
RECOVERY_DRIVE_STEPS = 8

RESULTS_DIR = Path('results')


@dataclass
class RobotHandles:
    robot: int
    left_motor: int
    right_motor: int
    sensors: list[int]
    front_sensors: list[int]
    right_sensors: list[int]
    front_right_sensors: list[int]
    goal: int | None


@dataclass
class LogSample:
    timestamp: float
    x: float
    y: float
    yaw: float
    dist_front: float
    dist_right: float
    dist_front_right: float
    v_left: float
    v_right: float
    state: str


def read_min_dist(sim, sensors: list[int], indices: list[int]) -> float:
    min_dist = SENSOR_MAX
    for idx in indices:
        result, dist, *_ = sim.readProximitySensor(sensors[idx])
        if result and dist < min_dist:
            min_dist = dist
    return min_dist


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def set_velocity(sim, handles: RobotHandles, v_left: float, v_right: float) -> None:
    sim.setJointTargetVelocity(handles.left_motor, v_left)
    sim.setJointTargetVelocity(handles.right_motor, v_right)


def get_robot_pose(sim, handles: RobotHandles) -> tuple[float, float, float]:
    position = sim.getObjectPosition(handles.robot, sim.handle_world)
    orientation = sim.getObjectOrientation(handles.robot, sim.handle_world)
    return position[0], position[1], orientation[2]


def align_start_pose(sim, handles: RobotHandles) -> None:
    if not AUTO_ALIGN_START:
        return

    orientation = sim.getObjectOrientation(handles.robot, sim.handle_world)
    orientation[2] += math.radians(START_YAW_OFFSET_DEG)
    sim.setObjectOrientation(handles.robot, sim.handle_world, orientation)


def distance_to_goal(sim, handles: RobotHandles) -> float | None:
    if handles.goal is None:
        return None

    robot_position = sim.getObjectPosition(handles.robot, sim.handle_world)
    goal_position = sim.getObjectPosition(handles.goal, sim.handle_world)
    return math.dist(robot_position[:2], goal_position[:2])


def angular_distance_deg(first: float, second: float) -> float:
    diff = (first - second + 180.0) % 360.0 - 180.0
    return abs(diff)


def classify_sensor_groups(sim, robot: int, sensors: list[int]) -> tuple[list[int], list[int], list[int]]:
    sensor_angles: list[tuple[int, float]] = []
    for index, sensor in enumerate(sensors):
        rel_position = sim.getObjectPosition(sensor, robot)
        angle = math.degrees(math.atan2(rel_position[1], rel_position[0]))
        sensor_angles.append((index, angle))

    def nearest_to(target_angle: float, count: int) -> list[int]:
        ranked = sorted(
            sensor_angles,
            key=lambda item: (angular_distance_deg(item[1], target_angle), item[0]),
        )
        return sorted(index for index, _ in ranked[:count])

    front = nearest_to(0.0, 4)
    front_right = nearest_to(-45.0, 4)
    right = nearest_to(-90.0, 2)

    if not front or not right or not front_right:
        raise RuntimeError(f'Could not classify sonar groups from positions: {sensor_angles}')

    return front, right, front_right


def load_handles(sim) -> RobotHandles:
    robot = sim.getObject(ROBOT_PATH)
    left_motor = sim.getObject(LEFT_MOTOR_PATH)
    right_motor = sim.getObject(RIGHT_MOTOR_PATH)
    sensors = [sim.getObject(SENSOR_PATH_TEMPLATE.format(index)) for index in range(16)]
    front_sensors, right_sensors, front_right_sensors = classify_sensor_groups(sim, robot, sensors)

    try:
        goal = sim.getObject(GOAL_PATH)
    except Exception:
        goal = None

    return RobotHandles(
        robot=robot,
        left_motor=left_motor,
        right_motor=right_motor,
        sensors=sensors,
        front_sensors=front_sensors,
        right_sensors=right_sensors,
        front_right_sensors=front_right_sensors,
        goal=goal,
    )


def compute_control(dist_front: float, dist_right: float, dist_front_right: float, last_error: float) -> tuple[float, float, float, str]:
    if dist_front < FRONT_STOP:
        return -TURN_SPEED, TURN_SPEED, last_error, f'TURN_LEFT front={dist_front:.3f} m'

    if dist_right >= WALL_LOST_THRESHOLD:
        if dist_front_right < SENSOR_MAX * 0.9:
            return V_SLOW, V_BASE, last_error, 'ACQUIRE_RIGHT_WALL'
        return V_BASE, V_BASE, last_error, 'MOVE_FORWARD_FIND_WALL'

    error = dist_right - TARGET_DIST
    derivative = (error - last_error) / CONTROL_PERIOD
    correction = KP * error + KD * derivative
    base_speed = V_BASE if dist_front > FRONT_STOP + 0.35 else V_SLOW

    if dist_front_right < TARGET_DIST * 0.8:
        correction += 0.35
        base_speed = V_SLOW

    if dist_front < FRONT_WARN:
        front_factor = (FRONT_WARN - dist_front) / (FRONT_WARN - FRONT_STOP)
        correction -= FRONT_AVOID_GAIN * clamp(front_factor, 0.0, 1.0)
        base_speed = V_SLOW

    v_left = clamp(base_speed + correction, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)
    v_right = clamp(base_speed - correction, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)
    state = f'FOLLOW_WALL dr={dist_right:.3f} err={error:+.3f} base={base_speed:.2f}'
    return v_left, v_right, error, state


def save_csv(samples: list[LogSample], run_dir: Path) -> Path:
    csv_path = run_dir / 'telemetry.csv'
    with csv_path.open('w', newline='', encoding='utf-8') as file:
        writer = csv.writer(file)
        writer.writerow(
            [
                'time_s',
                'x_m',
                'y_m',
                'yaw_rad',
                'front_m',
                'right_m',
                'front_right_m',
                'left_wheel_rad_s',
                'right_wheel_rad_s',
                'state',
            ]
        )
        for sample in samples:
            writer.writerow(
                [
                    f'{sample.timestamp:.3f}',
                    f'{sample.x:.4f}',
                    f'{sample.y:.4f}',
                    f'{sample.yaw:.4f}',
                    f'{sample.dist_front:.4f}',
                    f'{sample.dist_right:.4f}',
                    f'{sample.dist_front_right:.4f}',
                    f'{sample.v_left:.4f}',
                    f'{sample.v_right:.4f}',
                    sample.state,
                ]
            )
    return csv_path


def save_plots(samples: list[LogSample], run_dir: Path) -> tuple[Path, Path]:
    times = [sample.timestamp for sample in samples]
    xs = [sample.x for sample in samples]
    ys = [sample.y for sample in samples]
    dist_front = [sample.dist_front for sample in samples]
    dist_right = [sample.dist_right for sample in samples]
    dist_front_right = [sample.dist_front_right for sample in samples]
    v_left = [sample.v_left for sample in samples]
    v_right = [sample.v_right for sample in samples]

    trajectory_path = run_dir / 'trajectory.png'
    plt.figure(figsize=(8, 6))
    plt.plot(xs, ys, color='tab:blue', linewidth=2)
    plt.scatter(xs[:1], ys[:1], color='tab:green', s=70, label='start')
    plt.scatter(xs[-1:], ys[-1:], color='tab:red', s=70, label='finish')
    plt.xlabel('x [m]')
    plt.ylabel('y [m]')
    plt.title('Robot trajectory in maze')
    plt.axis('equal')
    plt.grid(True, linestyle='--', alpha=0.5)
    plt.legend()
    plt.tight_layout()
    plt.savefig(trajectory_path, dpi=180)
    plt.close()

    graphs_path = run_dir / 'run_graphs.png'
    fig, axes = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

    axes[0].plot(times, dist_front, label='front', color='tab:red')
    axes[0].plot(times, dist_right, label='right', color='tab:blue')
    axes[0].plot(times, dist_front_right, label='front-right', color='tab:orange')
    axes[0].axhline(TARGET_DIST, color='tab:green', linestyle='--', label='target wall dist')
    axes[0].axhline(FRONT_STOP, color='tab:purple', linestyle=':', label='front stop threshold')
    axes[0].set_ylabel('distance [m]')
    axes[0].set_title('Sensor distances over time')
    axes[0].grid(True, linestyle='--', alpha=0.5)
    axes[0].legend()

    axes[1].plot(times, v_left, label='left wheel', color='tab:cyan')
    axes[1].plot(times, v_right, label='right wheel', color='tab:brown')
    axes[1].set_xlabel('time [s]')
    axes[1].set_ylabel('wheel speed [rad/s]')
    axes[1].set_title('Wheel commands over time')
    axes[1].grid(True, linestyle='--', alpha=0.5)
    axes[1].legend()

    fig.tight_layout()
    fig.savefig(graphs_path, dpi=180)
    plt.close(fig)
    return trajectory_path, graphs_path


def export_run(samples: list[LogSample]) -> tuple[Path, Path, Path]:
    RESULTS_DIR.mkdir(exist_ok=True)
    run_dir = RESULTS_DIR / datetime.now().strftime('%Y%m%d_%H%M%S')
    run_dir.mkdir(exist_ok=True)

    csv_path = save_csv(samples, run_dir)
    trajectory_path, graphs_path = save_plots(samples, run_dir)
    return csv_path, trajectory_path, graphs_path


def main() -> None:
    client = RemoteAPIClient()
    sim = client.require('sim')
    handles = load_handles(sim)
    align_start_pose(sim, handles)

    samples: list[LogSample] = []
    last_error = 0.0
    start_time = time.time()
    stop_reason = 'manual stop'
    recovery_mode = 'none'
    recovery_steps = 0
    entry_mode = 'align'
    entry_steps = ENTRY_ALIGN_STEPS

    sim.startSimulation()
    print('Maze solver started.')
    print(f'Robot path: {ROBOT_PATH}')
    if AUTO_ALIGN_START:
        print(f'Applied start yaw offset: {START_YAW_OFFSET_DEG:.1f} deg')
    print(f'Front sensors: {handles.front_sensors}')
    print(f'Right sensors: {handles.right_sensors}')
    print(f'Front-right sensors: {handles.front_right_sensors}')
    if handles.goal is None:
        print('Goal object not found. The run will stop with Ctrl+C or after the time limit.')
    else:
        print(f'Goal object found at {GOAL_PATH}. The run stops when the robot reaches it.')
    print(f'Plots and CSV will be written under: {RESULTS_DIR.resolve()}')
    print()

    try:
        while True:
            now = time.time() - start_time
            x, y, yaw = get_robot_pose(sim, handles)
            dist_front = read_min_dist(sim, handles.sensors, handles.front_sensors)
            dist_right = read_min_dist(sim, handles.sensors, handles.right_sensors)
            dist_front_right = read_min_dist(sim, handles.sensors, handles.front_right_sensors)

            if entry_mode != 'done':
                if entry_mode == 'align':
                    if dist_front >= FRONT_WARN or entry_steps <= 0:
                        entry_mode = 'drive'
                        entry_steps = ENTRY_DRIVE_STEPS
                        v_left, v_right = ENTRY_DRIVE_SPEED, ENTRY_DRIVE_SPEED
                        state = 'ENTRY_DRIVE'
                    else:
                        v_left, v_right = -ENTRY_TURN_SPEED, ENTRY_TURN_SPEED
                        state = 'ENTRY_ALIGN_LEFT'
                        entry_steps -= 1
                else:
                    if entry_steps <= 0:
                        entry_mode = 'done'
                        v_left, v_right, last_error, state = compute_control(
                            dist_front,
                            dist_right,
                            dist_front_right,
                            last_error,
                        )
                    else:
                        v_left, v_right = ENTRY_DRIVE_SPEED, ENTRY_DRIVE_SPEED
                        state = 'ENTRY_DRIVE'
                        entry_steps -= 1
            elif recovery_steps > 0:
                if recovery_mode == 'turn':
                    v_left, v_right = -TURN_SPEED, TURN_SPEED
                    state = 'RECOVER_SPIN_LEFT'
                else:
                    v_left, v_right = V_SLOW, V_SLOW
                    state = 'RECOVER_FORWARD'
                recovery_steps -= 1
                if recovery_steps <= 0 and recovery_mode == 'turn':
                    recovery_mode = 'drive'
                    recovery_steps = RECOVERY_DRIVE_STEPS
                elif recovery_steps <= 0:
                    recovery_mode = 'none'
            else:
                v_left, v_right, last_error, state = compute_control(
                    dist_front,
                    dist_right,
                    dist_front_right,
                    last_error,
                )

            set_velocity(sim, handles, v_left, v_right)
            samples.append(
                LogSample(
                    timestamp=now,
                    x=x,
                    y=y,
                    yaw=yaw,
                    dist_front=dist_front,
                    dist_right=dist_right,
                    dist_front_right=dist_front_right,
                    v_left=v_left,
                    v_right=v_right,
                    state=state,
                )
            )

            if entry_mode == 'done' and recovery_mode == 'none' and len(samples) >= 2:
                previous = None
                for candidate in reversed(samples[:-1]):
                    if now - candidate.timestamp >= STUCK_WINDOW:
                        previous = candidate
                        break

                if previous is not None:
                    displacement = math.dist((x, y), (previous.x, previous.y))
                    commanded_motion = abs(v_left) + abs(v_right) > 1.0
                    if displacement < STUCK_DISTANCE and commanded_motion:
                        recovery_mode = 'turn'
                        recovery_steps = RECOVERY_TURN_STEPS
                        state = 'STUCK_DETECTED'

            goal_distance = distance_to_goal(sim, handles)
            goal_text = '' if goal_distance is None else f' goal={goal_distance:.3f} m'
            print(
                f't={now:6.2f}s  pos=({x:+.2f}, {y:+.2f})  '
                f'front={dist_front:.2f}  right={dist_right:.2f}  '
                f'vL={v_left:+.2f}  vR={v_right:+.2f}  {state}{goal_text}'
            )

            if goal_distance is not None and goal_distance <= GOAL_TOLERANCE:
                stop_reason = f'goal reached (distance={goal_distance:.3f} m)'
                break

            if now >= MAX_RUNTIME:
                stop_reason = f'max runtime reached ({MAX_RUNTIME:.0f} s)'
                break

            time.sleep(CONTROL_PERIOD)

    except KeyboardInterrupt:
        stop_reason = 'manual stop from keyboard'
    finally:
        set_velocity(sim, handles, 0.0, 0.0)
        sim.stopSimulation()

    if not samples:
        print('No samples recorded. Nothing to export.')
        return

    csv_path, trajectory_path, graphs_path = export_run(samples)
    print()
    print(f'Run finished: {stop_reason}')
    print(f'Samples recorded: {len(samples)}')
    print(f'CSV log: {csv_path.resolve()}')
    print(f'Trajectory plot: {trajectory_path.resolve()}')
    print(f'Graphs: {graphs_path.resolve()}')


if __name__ == '__main__':
    main()