int32 roll
int32 pitch
int32 yaw
float32 acc_x  # cm/s^2 (MagisV2 MSP_RAW_IMU, 512 counts = 1 g)
float32 acc_y  # cm/s^2
float32 acc_z  # cm/s^2
float32 gyro_x  # raw firmware counts
float32 gyro_y  # raw firmware counts
float32 gyro_z  # raw firmware counts
float32 mag_x
float32 mag_y
float32 mag_z
float32 alt
float32 battery
int32 rssi
uint16 current        # mA, averaged pack current (0 when no current sensor)
uint16 mah_drawn      # mAh consumed since power-up (saturates at 65535)
uint16 mah_remaining  # mAh estimated remaining
uint8 battery_soc     # percent, 0..100 (0 until the fuel gauge estimate is ready)
uint8 battery_warning # 0 = OK, 1 = WARNING, 2 = CRITICAL (armed critical is reported as 1)
