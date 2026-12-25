# One object in the recording (vehicle, boat, subsystem, abstract concept...).
# Published as a TIME SERIES of full snapshots on the reserved topic
# /mviz/objects (one message per object per update, echo-able with
# `rostopic echo /mviz/objects`). A new snapshot updates the previous state
# of the same object id; a snapshot with state=STATE_DEACTIVATED kills the
# object (it stops transmitting topics under its name).
#
# Objects form their own tree via `parent` — this is NOT the position/TF
# tree. Topics are connected to objects through the reserved per-object
# subtopic /mviz/objects/<id>/topics (missionviz_msgs/TopicList), not through
# the topic path structure.
std_msgs/Header header # header.stamp = snapshot time (absolute)
string id              # unique object id
string label           # display name
string parent          # object-tree parent id, "" = root
uint8 STATE_ACTIVE = 0
uint8 STATE_DEACTIVATED = 1
uint8 state            # active / deactivated (alive or not)
# Position: only the two missionviz position messages are possible
# (no sensor_msgs/NavSatFix). position_kind=0 -> abstract object: no
# position required, never drawn on the map. Real objects need a position.
uint8 POSITION_NONE = 0
uint8 POSITION_EPHEMERIS = 1
uint8 POSITION_RELATIVE = 2
uint8 position_kind
missionviz_msgs/EphemerisSample ephemeris # when position_kind=POSITION_EPHEMERIS
missionviz_msgs/RelativeState relative    # when position_kind=POSITION_RELATIVE
# Geometry: RViz-style marker (visualization_msgs/Marker). has_geometry=false
# -> no 3D representation. type=MESH_RESOURCE -> mesh_resource is an STL/DAE/
# glTF file address; type=CUBE/SPHERE/CYLINDER/... -> basic geometry defined
# by `scale` (metres) and `color`, plottable in RViz.
bool has_geometry
visualization_msgs/Marker geometry
