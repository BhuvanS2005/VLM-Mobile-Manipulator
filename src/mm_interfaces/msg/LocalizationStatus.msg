std_msgs/Header header
string state                        # OK | DEGRADED | LOST | UNKNOWN
float32 match_ratio                 # fraction of scan endpoints that lie on mapped obstacles (0..1)
float32 std_xy                      # AMCL position std (m), -1 if unknown
float32 std_yaw                     # AMCL yaw std (rad), -1 if unknown
string reason
