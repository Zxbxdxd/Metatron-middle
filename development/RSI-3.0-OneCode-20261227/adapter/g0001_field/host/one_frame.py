"""Camera-side one-shot. Stdout is a bounded binary frame. No ROS command topics."""
import json
import struct
import sys
import time

RGB="/camera/camera/color/image_rect_raw/compressed"
DEPTH="/camera/camera/depth/image_rect_raw"
COLOR_K="/camera/camera/color/camera_info"
DEPTH_K="/camera/camera/infra1/camera_info"
TF="/tf_static"


def check(condition,why):
    if not condition:
        raise ValueError(why)


def identity(node):
    rows={k:node.get_publishers_info_by_topic(k) for k in (RGB,DEPTH,COLOR_K,DEPTH_K,TF)}
    origins={(p.node_namespace,p.node_name,bytes(p.endpoint_gid)[:12]) for rr in rows.values() for p in rr}
    check(len(origins)==1 and any(next(iter(origins))[2]) and
          all(len(rows[k])==1 for k in (RGB,DEPTH,TF)) and
          all(len(rows[k]) in (1,2) for k in (COLOR_K,DEPTH_K)),"camera_publisher_mismatch")
    return {k:sorted(bytes(p.endpoint_gid).hex() for p in rr) for k,rr in rows.items()}


def capture(node):
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from sensor_msgs.msg import CameraInfo,CompressedImage,Image
    from tf2_msgs.msg import TFMessage
    info,transforms={},{}
    images={}
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    def meta(k,m):
        row=dict(frame=m.header.frame_id,width=m.width,height=m.height,p=list(m.p),r=list(m.r))
        check(info.setdefault(k,row)==row,"camera_info_changed")
    def rigid(msg):
        for m in msg.transforms:
            if m.child_frame_id in ("camera_camera_rgb","camera_camera_depth"):
                t,r=m.transform.translation,m.transform.rotation
                row=[m.header.frame_id,[t.x,t.y,t.z],[r.x,r.y,r.z,r.w]]
                check(transforms.setdefault(m.child_frame_id,row)==row,"extrinsics_changed")
    for k in (COLOR_K,DEPTH_K):
        node.create_subscription(CameraInfo,k,lambda m,n=k:meta(n,m),qos)
    node.create_subscription(TF,TFMessage,rigid,QoSProfile(depth=8,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end=time.monotonic()+5.
    while len(info)<2 or len(transforms)<2:
        check(time.monotonic()<end,"missing_tf_or_camera_info")
        rclpy.spin_once(node,timeout_sec=.08)
    origin=identity(node)
    subscriptions={}
    def once(k,msg):
        check(k not in images,"duplicate_exposure")
        h=msg.header.stamp
        stamp=int(h.sec)*1000000000+int(h.nanosec)
        check(stamp>0 and 0<=h.nanosec<1000000000,"sensor_clock")
        images[k]=(msg,stamp)
        # Destroy this subscription before dispatching another callback.
        check(node.destroy_subscription(subscriptions[k]),"image_subscription_removal_failed")
    def color(msg):
        once(RGB,msg)
    def depth(msg):
        once(DEPTH,msg)
    opened=time.time_ns()
    subscriptions[RGB]=node.create_subscription(CompressedImage,RGB,color,qos)
    subscriptions[DEPTH]=node.create_subscription(Image,DEPTH,depth,qos)
    end=time.monotonic()+3
    while len(images)<2:
        check(time.monotonic()<end,"one_frame_timeout")
        rclpy.spin_once(node,timeout_sec=.05)
    check(identity(node)==origin,"camera_source_changed")
    (x,a),(y,b)=images[RGB],images[DEPTH]
    wall=time.time_ns()
    mono=time.monotonic_ns()
    check(opened<=min(a,b)<=max(a,b)<=wall and abs(a-b)<=5000000 and
          wall-min(a,b)<250000000,"not_a_direct_pair")
    check(x.header.frame_id=="camera_camera_rgb" and "jpeg" in x.format.lower() and
          0<len(x.data)<=12000000 and y.header.frame_id=="camera_camera_depth" and
          y.encoding in ("16UC1","mono16") and not y.is_bigendian and
          (y.width,y.height,y.step,len(y.data))==(544,640,1088,696320),"frame_encoding")
    result=dict(rgb_ns=a,depth_ns=b,wall_ns=wall,mono_ns=mono,opened_ns=opened,domain=3,info=info,
                publishers=origin,tf=transforms,count={"rgb":1,"depth":1})
    header=json.dumps(result,allow_nan=False).encode()
    output=sys.stdout.buffer
    output.write(struct.pack(">4sIII",b"G3V1",len(header),len(x.data),len(y.data)))
    output.write(header)
    output.flush()
    output.write(x.data)
    output.write(y.data)
    output.flush()


if __name__=="__main__":
    import rclpy
    rclpy.init(args=["--ros-args","--disable-external-lib-logs","--disable-rosout-logs"])
    node=rclpy.create_node("g0001_one_explicit_frame",enable_rosout=False,start_parameter_services=False)
    try:
        capture(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

