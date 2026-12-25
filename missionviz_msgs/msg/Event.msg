# One mission event. Published one message per event on /mviz/events
# (echo-able with `rostopic echo /mviz/events`).
std_msgs/Header header # header.stamp = event time (absolute)
float64 t              # s since recording epoch (convenience copy)
string name            # e.g. liftoff, staging, SECO
string kind            # e.g. imported | derived (timeline sublevel)
string payload_json    # optional JSON payload (parts_died, frame_edges_killed, ...)
# Optional event location, assigned as one of the two position messages:
#   position_kind=1 -> `ephemeris` (absolute Cartesian state, schema 2)
#   position_kind=2 -> `relative`  (local position in a TF reference frame)
# position_kind=0 (or a v1 bag without these fields) -> no location.
uint8 POSITION_NONE = 0
uint8 POSITION_EPHEMERIS = 1
uint8 POSITION_RELATIVE = 2
uint8 position_kind
missionviz_msgs/EphemerisSample ephemeris
missionviz_msgs/RelativeState relative
