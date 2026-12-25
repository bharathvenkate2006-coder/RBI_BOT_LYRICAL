# rbi_bot on real hardware: UNTESTED

**Nothing in this package has run on a real robot.** What was checked: the firmware of both boards was compiled on the laptop with
imitated ESP32 functions and tried against the real driver program and safety node (speeds, turning, timeout, e-stop, blocked wheels,
arm and gripper commands). It was **not** compiled with the Arduino tools. Pins, motor direction, currents, noise and heat are unknown.

## 1. Which computer does what

| Computer | Work |
|---|---|
| Laptop | Mapping, Nav2, vehicle guard, exploration, MoveIt, odometry filter, RViz |
| Raspberry Pi | Boards, safety node, 2D lidar, camera, robot model |
| ESP32 "wheel board" | Wheel speed control, encoders, IMU, own 0.3 s stop |
| ESP32 "arm board" | Arm motors, gripper servos, own 0.5 s stop |

### Is a Raspberry Pi 3 enough?
**No.** Use a **Raspberry Pi 4 with 4 GB** or a Pi 5.
- All programs of the robot side need about 0.5 GB with Ubuntu Server; the Pi 3 has only 1 GB.
- The Python programs are light on the laptop, but a Raspberry Pi core is several times slower. **Measure this on the Pi first** (`htop`).
- The Pi 3 has 2.4 GHz Wi-Fi (the 3B+ also 5 GHz), and its USB and network share one slow connection.
- Leave mapping, navigation, camera processing and MoveIt on the laptop.

## 2. Biggest open question: the arm motors
The model's arm weighs **26 kg**, an estimate made for the simulation. Stretched out with 1 kg in the gripper it needs this torque
just to hold itself:

| Joint | Holding torque | Choose at least (x 1.5) |
|---|---|---|
| `arm_joint2` shoulder | 134 Nm | 200 Nm |
| `arm_joint3` elbow | 55 Nm | 85 Nm |
| `arm_joint4` wrist | 15 Nm | 25 Nm |
| `arm_joint1` turret | little, only friction and acceleration | 40 Nm |

Such drives are expensive and heavy. **Weigh your real arm first.** An arm of 6 to 8 kg needs about a quarter to a third of this.
Joints 2 and 3 need a **brake or a self-locking gear**, or the arm falls when the power is cut.

## 3. Parts and prices
Prices in India including GST where the shop said so, looked up on 2026-12-25. They change often; check before buying.
"Estimate" means that no price was found for this exact part.

| Part | Number | About INR | Source |
|---|---|---|---|
| Raspberry Pi 4, 4 GB | 1 | 11,500 | [robu.in](https://robu.in/product/raspberry-pi-4-model-b-with-4-gb-ram/) |
| 2D lidar RPLIDAR S2, 30 m (10 m on black) | 1 | 34,650, was out of stock | [robu.in](https://oldwp.robu.in/product/rplidar-s2-low-cost-360-degree-laser-range-scanner-30m-range/) |
| ... or RPLIDAR A2M12, 12 m: see below | (1) | 25,000 | [thinkrobotics](https://thinkrobotics.com/collections/lidars-online/products/rplidar-a2m12-360-degree-lidar-laser-range-scanner-12m) |
| USB camera with MJPEG, about 69 deg wide, global shutter | 1 | 3,300 to 11,000 | [thinkrobotics](https://thinkrobotics.com/products/ov9281-1mp-mono-usb-camera-a) (black and white, 120 deg), [ubuy](https://www.ubuy.co.in/product/IX6IQR3SK-global-shutter-usb-camera-manual-zoom-webcam-for-computer-mini-usb2-0-pc-camera-high-speed-1080p-90fps-lightburn-camera-for-laser-variable-focus-web) (colour) |
| ESP32 DevKitC, 38 pins | 2 + 1 spare | 1,200 | [zbotic](https://zbotic.in/product/esp32-development-board-cp2102-chip-38-pin/) |
| MPU6050 IMU board | 1 | 200 | estimate |
| Wheel motor 24 V, 100 W or more, 15 Nm, 90 rpm at the wheel, with encoder | 2 | 10,500 each | [IndiaMART, similar motor without encoder](https://m.indiamart.com/impcat/planetary-gear-motor.html); ask for a quote |
| Encoder 1000 lines, if the motor has none | 2 | 2,000 each | estimate |
| Motor driver Cytron MDDS30, 2 x 30 A | 1 | 5,500 to 10,400 | [dnatech](https://www.dnatechindia.com/CYTRON-SMART-DRIVE-MDDS30-DUAL-30A-(80A%20Peak).html), [robocraze](https://robocraze.com/products/cytron-30amp-7v-35v-smart-drive-dual-channel-dc-motor-driver) |
| Battery LiFePO4 24 V, 50 to 65 Ah with BMS | 1 | 18,000 | [IndiaMART, 65 Ah](https://m.indiamart.com/excelelectrochemtechnology/lithium-battery.html) |
| Charger 29.2 V | 1 | 4,000 | estimate |
| Gripper servo ST3215 | 2 | 2,500 each | [zbotic](https://zbotic.in/product/waveshare-30kg-serial-bus-servo/) |
| Bus servo adapter | 1 | 800 | estimate |
| E-stop button with 2 contacts, DC contactor 24 V 100 A, fuses, main switch | 1 set | 5,000 | estimate |
| DC converters 24 V to 5 V 5 A and 24 V to 12 V 5 A | 1 each | 1,500 | estimate |
| 5 GHz Wi-Fi router, cables, connectors, SD card, cooling | 1 set | 6,000 | estimate |
| **Total without wheels, frame and arm motors** | | **about 1.2 to 1.35 lakh** | |
| Arm: 4 closed-loop drives with gears and brakes | 4 | **quote needed**: one gearbox for 100 Nm alone costs about 39,000 | [aajjo](https://www.aajjo.com/product/precision-planetary-gearhead-in-bengaluru-rotolinear-systems) |

**Choose the S2, not the A2M12.** The simulation used a lidar with 25 m range. With 12 m, vehicles are seen later and long halls are
harder to map; none of the test results count for it.

## 4. Wiring

    battery 24 V -> main fuse 40 A -> main switch -+-> e-stop contactor -> 25 A fuse -> MDDS30 -> 2 wheel motors
                                                   |                   +-> arm motor drivers, 12 V converter -> gripper servos
                                                   +-> 5 V converter -> Raspberry Pi -> USB: 2 x ESP32, lidar, camera

The e-stop button has two contacts. One switches off the contactor coil, so **the button cuts the motor power without any computer**.
The other goes from GPIO 13 of both ESP32 boards to GND: open means pressed, so a broken wire also stops the robot. Lidar, Pi and
boards stay on. All grounds are joined at one point near the battery.

| Wheel board pin | Goes to |
|---|---|
| 25, 27 / 26, 14 | PWM, DIR of the left / right motor on the MDDS30 (set it to PWM/DIR mode) |
| 32, 33 / 34, 35 | Encoder A, B left / right. **3.3 V signals only**, use a level shifter for 5 V encoders; 4.7 kOhm to 3.3 V on 34 and 35 |
| 21, 22 | SDA, SCL of the MPU6050, 3.3 V, x arrow to the front, flat |
| 13 | E-stop, second contact |

| Arm board pin | Goes to |
|---|---|
| 25, 26, 27, 14 / 18, 19, 21, 22 | STEP / DIR of joints 1 to 4 (most drivers want 5 V: use a level shifter) |
| 32, 33, 34, 35 | ALARM of the drivers 1 to 4, through a resistor divider to 3.3 V |
| 23 | ENABLE of all drivers |
| 16, 17 | RX, TX of the bus servo adapter; servo 1 = front finger, servo 2 = rear finger |
| 13 | E-stop, second contact |

## 5. First start, in this order
Put the robot on blocks so that the wheels turn freely. Keep a hand on the e-stop. Do not go on when a step fails.

1. Check voltages without boards: 24 V, 12 V, 5 V. Press the e-stop: the motor side must be dead.
2. Arduino IDE: core "esp32", libraries `ESP32Encoder` and `FastAccelStepper`. Set the numbers at the top of `wheel_board.ino` and
   `arm_board.ino` (encoder counts, steps per turn, directions), then upload `firmware/wheel_board` and `firmware/arm_board`.
3. Pi: Ubuntu Server 26.04 64 bit and ROS 2 Lyrical (`ros-lyrical-ros-base`), the same version as on the laptop. Then:

   ```bash
   sudo apt install ros-lyrical-xacro ros-lyrical-robot-state-publisher python3-colcon-common-extensions python3-opencv python3-numpy chrony
   ```

   There is no `rplidar_ros` package for Lyrical: clone the driver from https://github.com/Slamtec/rplidar_ros (branch `ros2`) into
   `~/rbi_bot_ws/src` on the Pi and build it there.

   Copy `rbi_bot_description`, `rbi_bot_base` and `rbi_bot_hardware` into `~/rbi_bot_ws/src` and build there. Copy
   `config/99-rbi-bot.rules` to `/etc/udev/rules.d/` with your serial numbers in it. Add your user to the groups `dialout` and `video`.
4. In every terminal on **both** computers, after sourcing the workspace:

   ```bash
   export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_DOMAIN_ID=42
   ```

   The workspace limits ROS to one computer for the simulation; without this line the two computers do not see each other.
5. Clocks: the Pi must take its time from the laptop (`chrony`). `chronyc tracking` must show less than 5 ms.
6. On the Pi: `ros2 launch rbi_bot_hardware robot.launch.py sensors:=false`. Turn each wheel forward by hand: its value in
   `/joint_states` must rise. If not, change `SIGN`, or swap A and B.
7. No arm fitted yet: set `arm_port: ''` in `hardware.yaml`. Otherwise put the arm into its driving pose by hand (the arm must match
   `[0.0, -1.1, 0.4, -0.1]`; make a fixture for it) and call:

   ```bash
   ros2 service call /arm/home std_srvs/srv/Trigger
   ```

   **Until then rbi_bot refuses to drive**, also after every press of the e-stop button, because nobody knows where the arm is.
8. Still on blocks, drive with `teleop.py` slowly. Check: both wheels forward, release = stop, e-stop = stop, unplug the USB cable of
   the wheel board = stop, switch off the Wi-Fi = stop within 1 s.
9. On the floor, with `max_linear: 0.2` in `safety.yaml` first.
10. Calibrate (next section), then `robot.launch.py` with sensors, `laptop.launch.py`, and
    `ros2 launch rbi_bot_mapping_lidar2d mapping_lidar2d.launch.py use_sim_time:=false`. First without vehicles and people.

## 6. Calibration
| What | How | Where |
|---|---|---|
| Wheel radius | Drive 5 m straight, measure with a tape. New radius = old x real / shown distance | `calibration.yaml` |
| Wheel separation | Turn 10 times on the spot. New separation = old x shown / real angle | `calibration.yaml` |
| Sensor places | Measure from the middle of the robot on the floor, to 5 mm | `calibration.yaml` |
| Lidar direction | A long wall beside the robot must be parallel to it in RViz | `calibration.yaml`, yaw |
| Camera picture | `ros2 run camera_calibration cameracalibrator` with a printed chessboard, error under 0.5 pixel; put the file's path into `hardware.yaml` | `hardware.yaml` |
| Camera tilt | A line on the floor at a measured distance must appear there in `/low_points`. 1 degree wrong is much | `calibration.yaml`, pitch |
| Gyro | Stand still for 2 s after each start, it calibrates itself | |
| Arm steps, finger scale | Move one joint by a known angle and measure | `arm_board.ino` |

## 7. When the Wi-Fi breaks
| What fails | What happens |
|---|---|
| Wi-Fi or laptop | The safety node on the Pi sends zero after 0.5 s; at 0.8 m/s rbi_bot stands after about 1 s and 0.6 m. The arm stops where it is |
| Safety node | The driver sends zero after 0.3 s |
| Driver program, Pi or USB cable | The wheel board brakes after 0.3 s, the arm board holds after 0.5 s |
| Wheel board itself | Only the e-stop button helps |

Use your own 5 GHz router and test the whole hall. rbi_bot needs about 1 MB/s, nearly all of it for the camera.
After a break it does **not** drive on by itself as long as no new command comes; Nav2 on the laptop does send new ones when the Wi-Fi
is back. **While the Wi-Fi is off, nobody avoids vehicles:** vehicles that do not stop can hit the standing robot.

## 8. Safety
This is not a certified safety system. A robot of 150 kg can hurt people. Add bumpers or a safety laser scanner that cuts the
contactor directly before people work near it.
