# rbi_bot mapping system 2: 2D lidar + normal RGB camera

This is the configuration of the real rbi_bot. No depth camera and no 3D lidar are used.

| Sensor | What it does | What it does not do |
|---|---|---|
| 2D lidar | Makes the map, finds the position, sees vehicles and obstacles around the robot | Does not see things below or above its scan plane (0.43 m) |
| RGB camera | Finds low things in front, such as empty pallets, and adds them to the same map | Finds nothing while standing still or turning on the spot, or on surfaces without any pattern |
| Wheels + IMU | Movement between two scans | |

Result: one map `/map`, saved every 10 s in `~/rbi_bot_ws/maps/lidar2d/`.

## How it avoids vehicles

Vehicles do not wait for rbi_bot. Three programs on the laptop take care of that:

1. `moving_lidar2d.py` finds moving vehicles in the lidar scan, their speed and turning, and completes them to a whole box.
   A box is taken as 3.6 x 1.2 m (forklift) or 2.5 x 0.8 m (narrow vehicle). For longer vehicles, change `FORKLIFT` in
   `rbi_bot_navigation/scripts/turning.py`.
2. Nav2 plans around the places where the vehicles will be, and the controller keeps away from them.
3. `dodge.py`, the vehicle guard, checks every command (`/cmd_vel_nav` -> `/cmd_vel_safe`). If rbi_bot could no longer get
   out of the way afterwards, it drives the best way out instead: brake, reverse or step aside.

**Known limit:** in the narrow aisle with two forklift lanes, rbi_bot (0.8 m/s) could not always avoid a forklift that
drives at 1.3 m/s and does not stop. In the last 14 test drives through that aisle, 2 ended in a collision; the cause of
one is fixed, the other is still open. Until then, do not send rbi_bot through an aisle where such forklifts drive.

This is not a certified safety function. Test on the real robot first at low speed, with the e-stop in your hand.

## What the real robot must publish (hardware side UNTESTED)

| Topic | Type | Frame | Rate |
|---|---|---|---|
| `/scan_raw` | LaserScan | `lidar2d_link` | 10 Hz |
| `/camera/color/image_raw/compressed` | CompressedImage (JPEG), 640x480 | `camera_optical_frame` | 15 Hz |
| `/camera/color/camera_info` | CameraInfo from your own calibration | `camera_optical_frame` | 15 Hz |
| `/wheel_odom` | Odometry (speeds are used) | `odom` | 50 Hz |
| `/imu/raw` | Imu | `imu_link` | 100 Hz |

## Where the sensors are

- 2D lidar: back left corner of the deck, 0.42 m behind and 0.28 m left of the middle, scan plane 0.43 m above the floor.
  In front of the arm, the arm hid 64 degrees straight behind the robot, where faster vehicles come from.
  Nothing else on the deck may be higher than 0.38 m between the lidar and the edge.
- RGB camera: front edge, 0.29 m high, looking 8.6 degrees down.

Pictures must be sent as JPEG: raw pictures need about 110 Mbit/s, too much for the Wi-Fi of a Raspberry Pi 3.

## Calibration, needed before the first run

1. Measure the positions of lidar, camera and IMU and write them in `rbi_bot_description/config/calibration.yaml`.
   Camera height and downward angle matter most: 1 degree wrong moves the floor by 3.5 cm at 2 m, and low
   things start at 6 cm.
2. Calibrate the lens with a checkerboard (`camera_calibration` package). Use fixed focus, and fixed exposure if possible.
3. Time stamps: the clocks of Raspberry Pi and laptop must agree within about 10 ms (chrony), and each picture must carry
   the time at which it was taken.

## Simulated values, to be replaced by the data sheets of your parts

2D lidar: 25 m, 10 turns/s, 1000 points per turn, 1.5 cm noise. Camera: 640x480, 69 degrees wide, 15 pictures/s.
