# Rigid tote pose. header.frame_id is the frame of `pose`; header.stamp is the image capture time.
# Tote frame: origin at the body centre, x = direction the docked robot faces, z up. Metres.
std_msgs/Header header
geometry_msgs/Pose pose
float32 confidence        # 0..1
float32 median_depth      # metres, over the pixels used
float32 processing_ms
string method             # e.g. geometric_icp, or ORACLE for ground-truth diagnostics
