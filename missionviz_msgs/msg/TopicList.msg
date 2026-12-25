# Reserved per-object subtopic /mviz/objects/<id>/topics: the list of topic
# paths connected to the object at this time (the "network" membership).
# Published as a time series of full lists; a topic path may appear in
# several objects' lists (topics are not owned via their path structure).
std_msgs/Header header # header.stamp = sample time (absolute)
string[] topics        # full topic paths, e.g. /telecom/link_quality
