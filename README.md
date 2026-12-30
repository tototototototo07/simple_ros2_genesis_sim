# simple_ros2_genesis_sim
Control a snake robot in Genesis with a ROS 2 GUI. Switch gaits, roll, and
adjust the curve radius. You can also send target joint angles from ROS 2
to control your own robot model.
When looking to try out a robot model using ros, Gazebo seemed a bit complicated for a beginner, so I made this. If you want to try out detailed control of your robot, try Gazebo.
[https://tototototototo7.hatenablog.com/entry/2025/simple_ros2_genesis_sim](https://tototototototo7.hatenablog.com/entry/2025/simple_ros2_genesis_sim)
![sim_img](imgs/sim.png)

## Install and build

Install ROS 2 Desktop on Ubuntu x86-64 and open a fresh Bash terminal in a
graphical session. Run the setup command for your ROS distribution, then
follow the same steps below.

| Ubuntu | ROS 2 | System Python | Run once before building |
| --- | --- | --- | --- |
| 22.04 | Humble | 3.10 | `source /opt/ros/humble/setup.bash` |
| 24.04 | Jazzy | 3.12 | `source /opt/ros/jazzy/setup.bash` |

Humble was the original development environment. The steps below were tested
on Jazzy. When switching ROS distributions, create a fresh workspace so the
virtual environment and build files match the system Python.

### 1. Create the workspace and virtual environment

Install the Ubuntu prerequisites, then clone the repository into `src`.
If you already have a clone, skip the clone step and substitute your workspace
path for `~/simple_ros2_genesis_sim_ws` throughout.

```bash
sudo apt update
sudo apt install git build-essential python3-colcon-common-extensions python3-venv \
    python3-pip python3-setuptools python3-matplotlib python3-tk

mkdir -p ~/simple_ros2_genesis_sim_ws/src
cd ~/simple_ros2_genesis_sim_ws
git clone https://github.com/tototototototo07/simple_ros2_genesis_sim.git src/simple_ros2_genesis_sim

/usr/bin/python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE
source .venv/bin/activate
```

`--system-site-packages` lets the environment read Ubuntu packages used by ROS 2.
Use the activated environment's `python -m pip` for Genesis and PyTorch.
`COLCON_IGNORE` keeps colcon from searching the virtual environment for ROS packages.

### 2. Install Genesis and build

The first command installs CPU PyTorch. For GPU support, replace it with the
[PyTorch 2.6.0 command for your CUDA version](https://pytorch.org/get-started/previous-versions/#v260).
Keep the libigl and Numba versions below for compatibility with Genesis 0.2.1
and Ubuntu's Python packages.

```bash
python -m pip install torch==2.6.0 --index-url https://download.pytorch.org/whl/cpu
python -m pip install genesis-world==0.2.1 libigl==2.5.1 numba==0.61.0
colcon build --base-paths src
```

### 3. Start the simulator

Run this block after building and in each new Bash terminal. The ROS launch
scripts use the system Python, so `PYTHONPATH` also needs the virtual environment's
package directory. The command finds it for either Python version.

```bash
cd ~/simple_ros2_genesis_sim_ws
source .venv/bin/activate
source install/setup.bash
export PYTHONPATH="$(python -c 'import site; print(site.getsitepackages()[0])'):$PYTHONPATH"
ros2 launch snake_sim bringup.launch.py
```

Genesis may take several minutes to compile kernels on the first launch.
Wait for the Genesis viewer and the **Snake Controller** window. The snake
starts in **Idle**. Click **Pedal**, wait for the transition to finish, then
click **Forward** to move. Click **STOP** to halt motion. Press Ctrl+C in
the terminal to exit before launching another model.

To run the regression tests from the workspace root, use the same environment.

```bash
colcon test --base-paths src
colcon test-result --verbose
```

## Usage
### Included Example Packages
- snake_sim — Control a snake robot with the [snake_sim GUI](#snake_sim-gui).
- example_sim  
  Operate a very simple differential two-wheeled robot. Target angles change with time passed.  
- franka_sim  
  Operate a Franka arm (in Genesis tutorial). Target angles change with time passed.  

When using your own model:  
1. Describe the path to the model in ```launch/bringup.launch.py```.  
2. Describe the joint names in ```config/parameter.yaml```.  
3. Describe the details about ```/target_pos``` in ```src/publisher_joint_target.cpp```.  

The simulator accepts `sensor_msgs/JointState` on `/target_pos`. Supply each configured
joint name exactly once, with a finite position in the corresponding slot. The
order may vary. Invalid commands leave the last accepted target unchanged.
The `/joint_state` stamp matches the same simulation step on `/clock`.
The orientation on `/link_pose` uses the ROS quaternion convention.

### Launch options

In the terminal from step 3, launch one model at a time.

| Model | Command |
| --- | --- |
| Snake robot and controller GUI | `ros2 launch snake_sim bringup.launch.py` |
| Two-wheeled robot | `ros2 launch example_sim bringup.launch.py` |
| Franka arm | `ros2 launch franka_sim bringup.launch.py` |

To record on the CPU, run `ros2 launch snake_sim bringup.launch.py recording:=true`.
Press **STOP REC** and wait for the video to finish saving before pressing Ctrl+C.
If you installed GPU-enabled PyTorch, add `use_gpu:=true` to the launch command.

The snake scene includes the sample cylinder by default. Use `put_objects:=false`
to remove it. Edit
[`genesis_sim.py`](simple_genesis_sim/simple_genesis_sim/genesis_sim.py) to change the objects.

## snake_sim GUI  

![snake_sim_img](imgs/snake_sim.png)

### Controller status

The top row shows the current gait and the progress of a gait change or
shape inversion. **Radius** is the target radius for Lateral and Helical.
**Head (s_h)** is the head position along the target curve and **Twist (ψ)**
is the twist angle. These values come from the controller on `/gait_state`
at 10 Hz. They describe the target curve, so they can differ from the
simulated robot's actual shape.

### Gait  
When the button is pressed, the robot transitions to the corresponding gait. Pressing the same button as the current gait reverses the shape.  
### Move  
- Forward/Back  
  Move the position back and forth on the target curve. Mainly used when pedal gait.
- Roll L/R  
  Make the motion rotate while maintaining the shape. When pedal and lateral gait, it is used for lateral movement, and when helical gait, it is used for movement along the axis.
### Change radius  
Change the radius of lateral and helical gait. The supplied 90 mm links use `min_radius: 0.13` m to allow for tracking overshoot. The controller also enforces a minimum of twice the link length divided by the 1.57 rad joint limit.
  Switching gait clears the previous motion. Commands sent during the transition, including STOP, take effect when the transition ends.


## Troubleshooting

- **`ensurepip is not available`** — Install `python3-venv` with apt and rerun
  the virtual environment creation command in step 1.
- **`ModuleNotFoundError: No module named 'genesis'`** — Repeat step 3 in the same
  terminal. Check that `/usr/bin/python3 -c "import rclpy, genesis"` succeeds.
- **`module 'coverage.types' has no attribute 'Tracer'`** — This can prevent
  Genesis from loading its renderer. Activate the virtual environment and run
  `python -m pip install numba==0.61.0`.
- **`ValueError: too many values to unpack (expected 3)` in `igl.signed_distance`** —
  Genesis 0.2.1 expects libigl 2.5.1. With the virtual environment active, run
  `python -m pip install libigl==2.5.1`.
