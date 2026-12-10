HANDLERS = {
    '/odom': dict(msg_type='nav_msgs/msg/Odometry', parse=parse_odom, kind='scalar'),
    '/imu':  dict(msg_type='sensor_msgs/msg/Imu',     parse=parse_imu,  kind='scalar'),
    '/scan': dict(msg_type='sensor_msgs/msg/LaserScan', parse=parse_scan, kind='array'),
}