# Recording metadata, published LATCHED on /mviz/meta (like `rostopic pub -l`).
# This is the `rostopic info` catalog of the whole bag: recording identity,
# mission segments, and the FLAT topic catalog. Objects are NOT declared here
# — they are defined by the time series on the reserved topic /mviz/objects
# (schema 3.0-bag; the legacy part-based schema 1.0/2.0 is no longer read).
std_msgs/Header header
string name            # recording name, e.g. invented-ascent-multipart
string epoch           # ISO-8601 UTC, e.g. 2026-01-01T00:00:00Z
float64 duration_s     # s
missionviz_msgs/Segment[] segments
missionviz_msgs/TopicInfo[] topics
