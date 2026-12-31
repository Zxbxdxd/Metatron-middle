"""Onboard ROS graph and CameraInfo only. No image subscriptions or image data."""
import json
import math
import time

NAMES = ("/camera/camera/color/image_rect_raw/compressed", "/camera/camera/depth/image_rect_raw",
         "/camera/camera/color/camera_info", "/camera/camera/infra1/camera_info", "/tf_static")


def inspect(node):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo
    info = {}
    changed = set()
    def sample(name,msg):
        # Camera metadata, never an exposure. Retain a single set of intrinsics.
        fields = dict(frame=msg.header.frame_id,width=int(msg.width),height=int(msg.height),
                      p=list(msg.p),r=list(msg.r))
        if not all(math.isfinite(x) for x in fields["p"]+fields["r"]):
            changed.add(name)
        elif info.setdefault(name,fields)!=fields:
            changed.add(name)
    for k in NAMES[2:4]:
        node.create_subscription(CameraInfo,k,lambda msg,n=k:sample(n,msg),
                                 QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    deadline = time.monotonic()+4
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
    providers = {k:node.get_publishers_info_by_topic(k) for k in NAMES}
    origin = {(e.node_namespace,e.node_name,bytes(e.endpoint_gid)[:12])
              for entries in providers.values() for e in entries}
    counts = {k:len(v) for k,v in providers.items()}
    ok = (len(origin)==1 and any(next(iter(origin))[2]) and
          all(counts[k]==1 for k in (NAMES[0],NAMES[1],NAMES[-1])) and
          all(counts[k] in (1,2) for k in NAMES[2:4]))
    return dict(domain=3,publishers=counts,single_origin=bool(ok),calibration_info=info,
                inconsistent=sorted(changed),image_subscriptions=0,images=0)


if __name__=="__main__":
    import rclpy
    rclpy.init(args=["--ros-args","--disable-external-lib-logs","--disable-rosout-logs"])
    node = rclpy.create_node("rsi3_grip_camera_metadata",enable_rosout=False,start_parameter_services=False)
    try:
        print("G3 "+json.dumps(inspect(node),allow_nan=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()
