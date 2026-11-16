# A horizontal support surface (destination candidate) from depth. Positions in header.frame_id (map).
std_msgs/Header header
string id                         # e.g. "placement_area_1", "table_2"
string surface_type               # placement_area | table | shelf
string color                      # dominant colour name or ""
geometry_msgs/Point center        # centre of the observed surface patch (z = surface height)
geometry_msgs/Vector3 size        # x, y extent of the observed patch (axis-aligned in map), z unused
float32 area                      # observed area (m^2)
float32 free_fraction             # fraction of observed surface cells with nothing on top
geometry_msgs/Point free_spot     # centre of the largest free spot (placement candidate)
float32 free_spot_radius          # radius of that free spot (m)
float32 confidence
uint32 n_observations
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
bool in_view
