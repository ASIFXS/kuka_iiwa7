# Full robot state streamed from the Sunrise controller
std_msgs/Header header

float64[7] joint_position          # rad
float64[7] joint_velocity          # rad/s (estimated on the PC)
float64[7] joint_torque_measured   # Nm
float64[7] joint_torque_external   # Nm (model-compensated, ~0 when nothing touches the robot)

geometry_msgs/Pose tcp_pose        # m / quaternion, in iiwa_link_0
geometry_msgs/Wrench tcp_wrench    # N / Nm, estimated external wrench at the TCP

string mode                        # idle | motion | servo_joint | servo_cart | freedrive | hold
bool ready_to_move
bool motion_active
float64 speed_override             # 0..1 application override
string last_error                  # none | motion_failed | exception | force_stop
