# MARPY Drive Firmware

This is the program that runs on the ESP32 of the [MARPY](https://github.com/LevinTamir/MARPY) robot. MARPY is a cheap, open-source robot for learning ROS 2, and this firmware is its drive controller: it receives speed commands from your PC, drives the two motors, and sends the wheel and IMU measurements back.

> [!NOTE]
> **Building a MARPY for the first time?** Follow the step-by-step [Firmware Setup guide](https://github.com/LevinTamir/MARPY/blob/main/docs/firmware-setup.md) in the main repository. It explains every step below in more detail. This README is the short version and the reference.

The firmware for the optional camera lives in a separate repository: [marpy_cam_firmware](https://github.com/LevinTamir/marpy_cam_firmware).

## Which build do I need?

The robot can talk to your PC in two ways, and this repository builds the firmware for both, plus the firmware for the USB dongle itself. [Choose Your Connection](https://github.com/LevinTamir/MARPY/blob/main/docs/connect.md) in the main repository compares the two.

```mermaid
flowchart TD
    q{"Which board are<br/>you flashing?"}
    q -- "Robot ESP32" --> c{"Which connection?"}
    c -- "WiFi" --> w["esp32dev<br/>(the default)"]
    c -- "USB dongle" --> rd["robot_dongle"]
    q -- "Dongle board" --> b{"Which board?"}
    b -- "Seeed XIAO ESP32-S3" --> d1["dongle_xiao_s3"]
    b -- "ESP32-S3 USB stick" --> d2["dongle_s3_stick"]
    b -- "ESP32-C3 SuperMini" --> d3["dongle_c3"]
    b -- "ESP32 dev board" --> d4["dongle_esp32"]
```

| Command | What it builds | You also need |
|---------|----------------|---------------|
| `pio run -e esp32dev -t upload` | Robot, micro-ROS over WiFi (the default, described in this README) | `wifi_config.h` and the micro-ROS agent on the PC |
| `pio run -e robot_dongle -t upload` | Robot, talks to the USB dongle by radio (ESP-NOW) | A flashed dongle. No WiFi settings. |
| `pio run -e dongle_xiao_s3 -t upload` | The USB dongle (Seeed XIAO ESP32-S3) | |
| `pio run -e dongle_s3_stick -t upload` | The USB dongle (plug-in ESP32-S3 stick such as Waveshare ESP32-S3-GEEK) | |
| `pio run -e dongle_c3 -t upload` | The USB dongle (ESP32-C3 SuperMini, shorter range) | |
| `pio run -e dongle_esp32 -t upload` | The USB dongle (spare ESP32 dev board) | |

> [!NOTE]
> The dongle builds are new and have not been tried on real hardware yet, and the recommended dongle board is not final. The step-by-step guides are [USB Dongle](https://github.com/LevinTamir/MARPY/blob/main/docs/dongle.md) and [Pairing](https://github.com/LevinTamir/MARPY/blob/main/docs/pairing.md) in the main repository. The rest of this README describes the WiFi build.

## What it does

- Connects to your WiFi and to the [micro-ROS agent](https://github.com/LevinTamir/MARPY/blob/main/docs/concepts.md#micro-ros-and-the-agent) running on your PC
- Listens for speed commands on `/cmd_vel` and turns them into motor signals
- Counts the encoder pulses of both wheels and publishes the wheel angles on `/joint_states`
- Reads the MPU6050 IMU and publishes it on `/imu`
- Stops the motors if no command arrives for half a second

## Quick start

You need [PlatformIO](https://platformio.org/), either as the VS Code extension or as the `pio` command.

> [!CAUTION]
> Turn the robot's battery switch **off** before you plug in the USB cable. With both connected, battery power can flow back into your PC's USB port.

1. Download the firmware:

   ```bash
   git clone https://github.com/LevinTamir/marpy_firmware.git
   cd marpy_firmware
   ```

2. Create your settings file and fill in your WiFi name, WiFi password and your PC's IP address:

   ```bash
   cp include/wifi_config.h.example include/wifi_config.h
   ```

   The IP address is written with commas: `192.168.1.42` becomes `AGENT_IP(192, 168, 1, 42)`. Git ignores this file, so your password stays on your PC.

3. Connect the ESP32 with USB, then build and upload:

   ```bash
   pio run -t upload
   ```

   In VS Code, open this folder and click the **Upload** arrow in the status bar. The first build takes several minutes, because it builds the micro-ROS library.

4. Watch the status messages:

   ```bash
   pio device monitor
   ```

## What you should see on the serial monitor

```
[WiFi] IP: 192.168.1.57
[micro-ROS] waiting for agent...
[micro-ROS] agent found
[micro-ROS] time synced with agent
[IMU] MPU6050 ready
[Setup] Ready: sub /cmd_vel /pid_gains, pub /joint_states /imu
```

The firmware waits at `waiting for agent...` until the micro-ROS agent is running on the PC at the address you entered. Start the agent with:

```bash
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6
```

The firmware connects to the agent once, when it starts. If you restart the agent later, press the **EN** button on the ESP32.

## Topics

The firmware appears in ROS 2 as a node named `marpy`.

| Topic | Type | Direction | Rate | Content |
|-------|------|-----------|------|---------|
| `/cmd_vel` | `geometry_msgs/Twist` | PC to ESP32 | When sent | Speed command. Uses `linear.x` (m/s) and `angular.z` (rad/s). |
| `/pid_gains` | `std_msgs/Float32MultiArray` | PC to ESP32 | When sent | Live tuning of the wheel speed controller: `[Kp, Ki, Kd]` |
| `/joint_states` | `sensor_msgs/JointState` | ESP32 to PC | 20 Hz | Angle (rad) and speed (rad/s) of `left_wheel_joint` and `right_wheel_joint` |
| `/imu` | `sensor_msgs/Imu` | ESP32 to PC | 50 Hz | Raw acceleration (m/s²) and rotation speed (rad/s), in the frame `imu_link`. No orientation. |

## How a speed command becomes motor power

This happens in `src/motors.cpp`, and it is a good file to read if you want to understand the robot.

1. **Scale.** The command is multiplied by a gain (`LIN_GAIN` 0.4 for forward speed, `WZ_GAIN` 2.0 for turning) to suit the small motors. Very small commands are treated as zero.
2. **Split into two wheels.** The differential-drive formula gives a target speed for each wheel. The result is limited to the top wheel speed, about 0.24 m/s.
3. **Smooth.** The target is eased in over about a tenth of a second, so the robot does not jerk.
4. **Convert to PWM.** The wheel speed is mapped to a PWM duty between a minimum that overcomes friction and the maximum of 255. Spinning in place gets a short extra kick to get started.
5. **Correct (optional).** If PID gains are set, the speed measured by the encoder is compared with the target and the duty is adjusted. With the default gains of zero this step does nothing, so the robot runs **open-loop** and its real speed is approximate.
6. **Safety stop.** If the last command is older than 500 ms, the motors are stopped.

### Tuning the PID controller

Send gains while the robot is running:

```bash
ros2 topic pub --once /pid_gains std_msgs/msg/Float32MultiArray "{data: [200.0, 100.0, 0.0]}"
```

`200, 100, 0` is the suggested starting point. The gains are forgotten when the ESP32 restarts. To keep them, write them into `include/motor_config.h` and flash again. The main repository has a [tuning exercise](https://github.com/LevinTamir/MARPY/blob/main/docs/learn.md#exercise-8-tune-the-wheel-speed-controller-real-robot).

## Where to change things

| To change | Edit |
|-----------|------|
| WiFi name, password, PC address | `include/wifi_config.h` |
| Which ESP32 pin goes to which wire | `include/pins.h` |
| Default PID gains | `include/motor_config.h` |
| Speed scaling, top speed, wheel size, encoder pulses per turn, safety timeout | The constants at the top of `src/motors.cpp` |
| How often `/joint_states` and `/imu` are published | The constants at the top of `src/main.cpp` |
| USB port and upload speed | `platformio.ini` |

The pin numbers in `include/pins.h` match the [Wiring Guide](https://github.com/LevinTamir/MARPY/blob/main/docs/wiring.md).

## Code layout

| File | Description |
|------|-------------|
| `src/main.cpp` | `setup()` and `loop()`. Starts the modules below and publishes on a timer. |
| `include/comms.h` | The link to the PC as `main.cpp` sees it. One of the next two files implements it. |
| `src/comms_microros.cpp` | WiFi build (`esp32dev`): the connection to the agent, publishers, subscribers and their callbacks |
| `src/comms_espnow.cpp` | Dongle build (`robot_dongle`): radio link to the USB dongle |
| `lib/marpy_link/` | The dongle radio protocol, shared by the robot and the dongle |
| `dongle/main.cpp` | Firmware for the USB dongle itself |
| `include/motors.h`, `src/motors.cpp` | Motor PWM, encoder counting, differential-drive math |
| `lib/pid/pid.h`, `lib/pid/pid.cpp` | A generic PID controller, used once per wheel. Has no hardware dependencies, so it is unit tested. |
| `test/test_pid/` | Unit tests for the PID controller |
| `include/imu.h`, `src/imu.cpp` | MPU6050 driver |
| `include/pins.h` | Pin assignments |
| `include/motor_config.h` | Default PID gains |
| `platformio.ini` | Boards, upload port, micro-ROS settings and the list of builds |

## Run the unit tests

The PID controller has unit tests that run on your PC, with no ESP32 connected:

```bash
pio test -e native
```

## Troubleshooting

| Problem | What to do |
|---------|------------|
| `Permission denied` on `/dev/ttyUSB0` | Run `sudo usermod -aG dialout $USER`, then log out and back in. |
| `/dev/ttyUSB0` does not exist | Try another USB cable, since some only carry power. If the board appears under another name (`ls /dev/ttyUSB*`), change `upload_port` and `monitor_port` in `platformio.ini`. |
| Upload stays on `Connecting....` | Hold the **BOOT** button on the ESP32 until the upload starts. |
| Nothing is printed, then `[WiFi] connect failed` after 30 seconds | Check the WiFi name and password. The network must be 2.4 GHz, because the ESP32 cannot use 5 GHz. |
| Stays on `waiting for agent...` | Check that the agent is running, that `AGENT_IP` is your PC's current address (`hostname -I`), and that no firewall blocks the port (`sudo ufw allow 8888/udp`). |
| `[IMU] MPU6050 init FAILED` | Check the IMU wiring. The robot still drives, but `/imu` is not published. |
| Motors do not turn | Check the wiring. The usual causes are the ENA/ENB jumpers still being on the L298N, a missing common ground, or swapped IN1/IN2 wires. |

The main repository has a longer [troubleshooting guide](https://github.com/LevinTamir/MARPY/blob/main/docs/troubleshooting.md).

## License

MIT. See [LICENSE](LICENSE).
