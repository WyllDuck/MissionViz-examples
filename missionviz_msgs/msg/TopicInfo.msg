# Catalog entry for one topic (carried latched inside RecordingMeta, so
# `rostopic list`/`rostopic info`-style metadata rides with the bag itself).
# Topics live under their OWN structure (e.g. /telecom/link_quality,
# /propulsion/thrust) — the path does not assign ownership; objects connect
# to topics via /mviz/objects/<id>/topics (missionviz_msgs/TopicList).
string topic           # full topic path, e.g. /telecom/link_quality
string name            # display name, e.g. link_quality
string ros_type        # ROS1 message type, e.g. std_msgs/Float64
string units           # "" or unit; position uses "deg,deg,m"
string frame           # "" | LLA | body | ...
float64 t_start        # s since epoch
float64 t_end
bool const             # constant topic: single sample, zebra row in the UI
int32 max_points       # server-side decimation cap for this topic (0 = default)
string interp          # "" | "step" (sparse: sample only on change)
