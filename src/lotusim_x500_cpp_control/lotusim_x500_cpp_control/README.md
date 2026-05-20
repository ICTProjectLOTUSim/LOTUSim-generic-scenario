# LOTUSim X500 Keyboard Controller

This package provides a ROS 2 C++ keyboard controller for the X500 drone in the LOTUSim Unity scenario.

The controller reads keyboard input from a Linux input device and sends `MASCmd MOVE_CMD` commands to `/aerialWorld/mas_cmd` to move the `x5000` aerial agent inside LOTUSim.

This is currently a LOTUSim-level control prototype. It is not PX4 integration yet.

---

## Main Features

- Manually controls the LOTUSim X500 drone using keyboard input.
- Sends LOTUSim `MASCmd MOVE_CMD` commands to `/aerialWorld/mas_cmd`.
- Supports horizontal movement with `W/A/S/D`.
- Supports altitude control with `Q/E`.
- Supports speed adjustment with `+/-`.
- Uses `T` to enable or disable drone control mode.
- Reads Linux keyboard input directly instead of using `teleop_twist_keyboard`.
- Includes automatic keyboard device detection logic.
- Allows manual keyboard device selection if automatic detection does not work correctly.

---

## Controls

| Key | Function |
|---|---|
| `T` | Enable / disable drone control mode |
| `W` / `S` | Move forward / backward |
| `A` / `D` | Move left / right |
| `Q` / `E` | Increase / decrease altitude |
| `+` / `-` | Increase / decrease movement speed |
| `H` | Print current X500 position |
| `ESC` | Exit controller |

---

## Important Notes About Keyboard Input

The controller reads keyboard input directly from Linux input devices, such as:

~~~~bash
/dev/input/event8
~~~~

or:

~~~~bash
/dev/input/by-id/xxx-event-kbd
~~~~

The C++ file includes logic to automatically find a usable keyboard device from `/dev/input/by-id`.

However, during testing, some keyboard-specific selection logic was also kept in the code. For example, the code may prefer a tested keyboard device such as `ROG_FALCHION` if it exists. This was useful for testing on the original development machine, but it can be ignored or adjusted on other computers.

Each computer may use a different keyboard event number. For example:

~~~~bash
/dev/input/event3
/dev/input/event8
/dev/input/event14
~~~~

Therefore, if automatic detection does not select the correct keyboard, manually find and pass the correct keyboard event device when running the controller.

---

## How to Find the Correct Keyboard Device

Run:

~~~~bash
grep -E "Name=|Handlers=.*kbd" /proc/bus/input/devices
~~~~

Look for a keyboard device with a handler like:

~~~~text
Handlers=sysrq kbd event8 leds
~~~~

Then test it with:

~~~~bash
sudo evtest --grab /dev/input/event8
~~~~

Replace `event8` with the event number from your own machine.

Press `W`, `A`, `S`, or `D`.

If you see output such as `KEY_W`, `KEY_A`, `KEY_S`, or `KEY_D`, then that device is the correct keyboard input device.

Press `Ctrl + C` to exit `evtest`.

---

## How to Build

Open a terminal and run:

~~~~bash
cd ~/Documents/workspace/lotusim/LOTUSim-generic-scenario

source /opt/ros/humble/setup.bash
source ~/lotusim_ws/install/setup.bash
source install/setup.bash

colcon build --packages-select lotusim_x500_cpp_control
source install/setup.bash
~~~~

---

## How to Run

Please open three separate terminals.

---

## Terminal 1: ROS TCP Endpoint

Start the ROS TCP Endpoint first:

~~~~bash
source /opt/ros/humble/setup.bash
source ~/lotusim_ws/install/setup.bash
source ~/Documents/workspace/lotusim/LOTUSim-generic-scenario/install/setup.bash

ros2 run ros_tcp_endpoint default_server_endpoint
~~~~

Keep this terminal running.

You should see something similar to:

~~~~text
[UnityEndpoint]: Starting server on 0.0.0.0:10000
~~~~

If port `10000` is already in use, check whether the endpoint is already running:

~~~~bash
ss -ltnp | grep 10000
~~~~

If it is already running, you can continue to the next step.

---

## Terminal 2: LOTUSim Generic Scenario

Open a second terminal and start the LOTUSim Generic Scenario:

~~~~bash
cd ~/Documents/workspace/lotusim/LOTUSim-generic-scenario

source /opt/ros/humble/setup.bash
source ~/lotusim_ws/install/setup.bash
source install/setup.bash

./src/simulation_run/executable/scenario_launch.sh --config ~/Documents/workspace/lotusim/LOTUSim-generic-scenario/src/simulation_run/config/defenseScenario.json
~~~~

In the Unity connection window, use:

~~~~text
IP: 127.0.0.1
Port: 10000
~~~~

Recommended Unity mode:

~~~~text
Target Follower Mode
~~~~

Try to switch the camera target to `x5000`.

---

## Terminal 3: X500 Keyboard Controller

Open a third terminal and source the ROS 2 and workspace environments:

~~~~bash
source /opt/ros/humble/setup.bash
source ~/lotusim_ws/install/setup.bash
source ~/Documents/workspace/lotusim/LOTUSim-generic-scenario/install/setup.bash
~~~~

Then give read permission to the keyboard input device.

Example:

~~~~bash
sudo chmod a+r /dev/input/event8
~~~~

`/dev/input/event8` is only an example. Use the correct keyboard event device for your own computer.

Run the controller:

~~~~bash
ros2 run lotusim_x500_cpp_control lotusim_x500_keyboard_control /dev/input/event8
~~~~

If your keyboard device is different, replace `/dev/input/event8` with your own device.

Example:

~~~~bash
ros2 run lotusim_x500_cpp_control lotusim_x500_keyboard_control /dev/input/event3
~~~~

The controller can also be started without manually passing a keyboard device:

~~~~bash
ros2 run lotusim_x500_cpp_control lotusim_x500_keyboard_control
~~~~

In this case, it will try to automatically find a keyboard device. If it selects the wrong keyboard, run it again with the correct `/dev/input/eventX` device manually.

---

## Recommended Demo Workflow

1. Start the ROS TCP Endpoint in Terminal 1.
2. Start the LOTUSim Generic Scenario in Terminal 2.
3. Connect Unity using `127.0.0.1:10000`.
4. Select or switch the camera target to `x5000`.
5. Start the X500 keyboard controller in Terminal 3.
6. Press `T` to enable drone control mode.
7. Use `W/A/S/D` to move the drone horizontally.
8. Use `Q/E` to control altitude.
9. Use `+/-` to adjust speed if needed.
10. Press `T` again to release keyboard control.
11. Press `ESC` to exit the controller.

---

## Technical Explanation

This controller is implemented as a ROS 2 C++ node.

It subscribes to:

~~~~text
/aerialWorld/poses
~~~~

to get the initial position of the `x5000` drone.

It sends action goals to:

~~~~text
/aerialWorld/mas_cmd
~~~~

using:

~~~~text
MASCmd MOVE_CMD
~~~~

The keyboard input updates the internal `x`, `y`, and `z` position values. The controller then sends the updated pose to LOTUSim.

The controller also applies simple visual roll, pitch, and yaw changes so that the drone looks more natural while moving in Unity. This is only a visual attitude effect and is not real PX4 flight dynamics.

---

## Current Limitation

This controller does not integrate PX4 yet.

It directly controls the X500 at the LOTUSim command level through `MASCmd MOVE_CMD`.

Future work could connect PX4/Pixhawk control or odometry topics with LOTUSim to support a more realistic PX4-based control pipeline.
