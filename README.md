# Maze Solver Project for CoppeliaSim

This project uses a Pioneer P3DX robot in CoppeliaSim and solves a maze with the right-wall-following method. At the end of the run it exports:

- the full robot trajectory as an image
- sensor and wheel-speed graphs as an image
- a CSV file with all recorded telemetry

The main entrypoint is `maze_solver.py`.

## 1. Python setup

Create or reuse your virtual environment, then install the dependencies:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

If you do not already have a virtual environment:

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

## 2. What you need in CoppeliaSim

Use a scene that contains these objects:

- a `PioneerP3DX` robot
- maze walls that can be detected by the ultrasonic sensors
- optionally, a dummy object named `MazeGoal` placed near the exit

The code expects the default Pioneer hierarchy:

- `/PioneerP3DX`
- `/PioneerP3DX/leftMotor`
- `/PioneerP3DX/rightMotor`
- `/PioneerP3DX/ultrasonicSensor[0]` to `/PioneerP3DX/ultrasonicSensor[15]`

If your robot has a different name, update the constants at the top of `maze_solver.py`.

## 3. How the connection to CoppeliaSim works

The script uses the ZeroMQ Remote API client:

```python
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')
```

This means:

1. CoppeliaSim must be running.
2. The ZeroMQ Remote API add-on must be available.
3. The Python script connects to the simulator and gets the `sim` API object.
4. The script starts the simulation itself with `sim.startSimulation()`.

In recent CoppeliaSim versions, the ZeroMQ Remote API add-on is usually enabled by default. If the script cannot connect:

- open CoppeliaSim
- check that the ZeroMQ remote API add-on is enabled
- restart CoppeliaSim
- run the Python script again

## 4. What to do inside CoppeliaSim

1. Open or build your maze scene.
2. Insert a Pioneer P3DX robot if it is not already there.
3. Place the robot at the maze entrance, facing forward along the corridor.
4. Make sure the maze walls are close enough to be detected by the ultrasonic sensors.
5. Add a dummy object named `MazeGoal` near the exit if you want the script to stop automatically when the exit is reached.
6. Save the scene.

Important note: right-wall following solves mazes reliably when the maze is simply connected, meaning the walls are connected in a way that lets one side be followed continuously.

## 5. Run the solver

From the project folder:

```powershell
.\.venv\Scripts\python.exe .\maze_solver.py
```

During the run, the terminal prints:

- current time
- robot position
- front and right distances
- left and right wheel commands
- current control state

The script stops when one of these happens:

- the robot reaches `MazeGoal`
- the maximum runtime is reached
- you press `Ctrl+C`

## 6. Output files

At the end of each run, a new folder is created under `results` with a timestamp.

Inside it you will get:

- `telemetry.csv`
- `trajectory.png`
- `run_graphs.png`

## 7. What the graphs show

- `trajectory.png`: the path of the robot in the maze, using the simulator world coordinates
- `run_graphs.png`: sensor distances over time and wheel velocities over time

These are useful for your report because they show both the path quality and how the controller reacted near walls and corners.

## 8. Tuning parameters

The main parameters are at the top of `maze_solver.py`:

- `TARGET_DIST`: desired distance from the right wall
- `KP`, `KD`: controller gains
- `FRONT_STOP`: when the robot decides there is a frontal obstacle
- `MAX_RUNTIME`: total allowed run time
- `GOAL_TOLERANCE`: distance at which the exit is considered reached

If the robot oscillates too much, reduce `KP` or `KD`.
If it stays too far from the wall, reduce `TARGET_DIST`.
If it collides in tight corners, increase `FRONT_STOP` a little.