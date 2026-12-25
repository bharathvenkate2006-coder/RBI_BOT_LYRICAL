# Simulation runs on one computer: keep ROS and Gazebo traffic inside it, so a Wi-Fi drop cannot stop it.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
