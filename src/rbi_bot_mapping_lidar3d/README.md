# rbi_bot mapping system 3: 3D lidar only

No camera and no 2D lidar are used. RTAB-Map lays the scans over each other; Nav2, vehicle avoidance and safety are the
same programs as in the other two mapping systems.

    ros2 launch rbi_bot_mapping_lidar3d mapping_lidar3d.launch.py sim:=true                      # new map
    ros2 launch rbi_bot_mapping_lidar3d mapping_lidar3d.launch.py sim:=true localization:=true   # use that map

The map is written to `~/rbi_bot_ws/maps/lidar3d/warehouse.db` when the launch is stopped. An earlier map with the same name
is kept, with date and time in its name.

## What the real robot must publish (hardware side UNTESTED)

| Topic | Type | Rate |
|---|---|---|
| `/lidar3d/points` | PointCloud2, from about 10 cm above the floor up to 7 degrees upwards | 10 Hz |
| `/wheel_odom` | Odometry | 50 Hz |
| `/imu/raw` | Imu | 100 Hz |

The place of the lidar is in `rbi_bot_description/config/calibration.yaml`. Point clouds need much more of the network than
2D scans; whether a Raspberry Pi 3 can send them by Wi-Fi is not tested.

**Known limit:** as with the 2D lidar, a forklift that drives at 1.3 m/s and does not stop cannot always be avoided in the
narrow aisle with two forklift lanes. Do not send rbi_bot through such an aisle.
