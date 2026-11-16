# A tracked object built from repeated RGB-D detections. Positions are in header.frame_id (map).
std_msgs/Header header            # stamp = time of the last observation
string id                         # stable track id, e.g. "red_bottle_3"
string object_type                # bottle | box | cylinder | unknown
string color                      # red | blue | green
float32 type_confidence           # 0..1, fraction of observations agreeing on object_type
float32 color_confidence          # 0..1, mean colour-mask purity
float32 confidence                # 0..1, combined
geometry_msgs/Point position      # centroid of the object's surface points
geometry_msgs/Vector3 size        # x: width, y: depth extent, z: height (m)
float32 position_std              # std of the position over recent observations (m)
uint32 n_observations
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
bool depth_valid                  # last observation had enough valid depth pixels
bool in_view                      # track position currently projects into the camera image
