# Timestamps of both vertices
builtin_interfaces/Time timestamp_a
builtin_interfaces/Time timestamp_b

# Relative pose and covariance of the edge
# NOTE: These are expressed as the pose of vertex B in the frame of vertex A
geometry_msgs/PoseWithCovariance t_a_b