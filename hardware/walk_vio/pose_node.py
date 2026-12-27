"""Runs in memory on G1. Read only domain 84 VIO for translation."""
import math
import os
import signal
import time

TOPIC = '/visual_navigation_preview/vio_base_pose'
FRAME = 'visual_vio_odom'


def no_data(publishers, received):
    stream = '域 84 骨盆 VIO '+TOPIC
    if not publishers:
        return f'{stream} 发布者为 0，请检查机载视觉导航是否正在发布骨盆位姿'
    phase = '收帧中断超过 2 秒' if received else '启动 6 秒内没有收到首帧'
    return f'{stream} 有 {publishers} 个发布者，{phase}'


def encode(msg, wall, monotonic):
    if msg.header.frame_id != FRAME:
        raise ValueError('unexpected frame_id '+msg.header.frame_id)
    stamp = msg.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 10**9:
        raise ValueError('invalid sensor timestamp')
    p, q = msg.pose.position, msg.pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if abs(sum(x*x for x in values[3:])-1) >= .02:
        raise ValueError('invalid VIO quaternion')
    if not all(map(math.isfinite, values)):
        raise ValueError('invalid sensor sample')
    fields = ('V1', stamp.sec*10**9+stamp.nanosec, wall, monotonic, *values)
    return (' '.join(map(str,fields))+'\n').encode('ascii')


def subscribe():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    # Finish spin_once before shutting down the reader.
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('g1_vio_reader', enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    last = time.monotonic()
    publisher = None
    inspect_at = 0

    def receive(msg):
        nonlocal last,publisher,inspect_at
        wall,mono = time.time_ns(),time.monotonic_ns()
        if mono >= inspect_at:
            sources = node.get_publishers_info_by_topic(TOPIC)
            if not sources and publisher is None:
                return
            if len(sources) != 1:
                raise RuntimeError('expected one publisher for '+TOPIC)
            gid = bytes(sources[0].endpoint_gid)
            if publisher is not None and publisher != gid:
                raise RuntimeError('publisher changed on '+TOPIC)
            publisher = gid
            inspect_at = mono+250_000_000
        data = encode(msg,wall,mono)
        if os.write(1,data) != len(data):
            raise RuntimeError('incomplete sensor record')
        last = mono*1.e-9

    try:
        node.create_subscription(PoseStamped,TOPIC,receive,qos)
        while not stopping and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.1)
            if not stopping and time.monotonic()-last > (2 if publisher else 6):
                raise RuntimeError(no_data(node.count_publishers(TOPIC),publisher is not None))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        subscribe()
    except BrokenPipeError:
        pass
    except Exception as exc:
        reason = str(exc).replace('\n',' ')[:240]
        os.write(1, ('E1 VIO · '+reason+'\n').encode())
        raise SystemExit(1)
