# RECEIVED INTERPRETING VERIFYING_OBJECT VERIFYING_DESTINATION TASK_VALID TASK_INVALID WAITING_FOR_USER
# NAVIGATING APPROACHING MANIPULATING PLACING COMPLETED FAILED CANCELLED (or IDLE)
std_msgs/Header header
string task_id
string state
string command_text
string task_json                  # validated language JSON ("" until interpreted)
string message                    # human-readable status / reason
string object_id                  # verified object track id ("" if none)
string destination_id             # verified destination surface id ("" if none)
string verification_json          # full verification result ("" if not verified)
float32 progress                  # 0..1
