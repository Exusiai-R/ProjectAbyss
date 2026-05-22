std_msgs/Header header

sensor_msgs/Imu imu_raw
sensor_msgs/Imu imu_filtered
sensor_msgs/MagneticField magnetic_field
nav_msgs/Odometry odom

geometry_msgs/Vector3 imu_rpy_deg
geometry_msgs/Vector3 ekf_rpy_deg
float32 mag_norm
float32 depth_m
float32 temperature_c
float32 hardware_status

string[6] thruster_names
float32[6] thrust_n
int16[6] pwm_us
