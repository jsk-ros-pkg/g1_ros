# Stamp of the last successful SONIC LowCmd write on the deploy host.
std_msgs/Header header
bool policy_active
string[29] name
# All arrays follow name. Kp is in Nm/rad, Kd in Nm s/rad, position in rad.
float32[29] startup_kp
float32[29] startup_kd
float32[29] target_kp
float32[29] target_kd
float32[29] applied_kp
float32[29] applied_kd
float32[29] commanded_position
