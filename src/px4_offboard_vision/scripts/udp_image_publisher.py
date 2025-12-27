#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import sys
import argparse
import socket
import time

def main():             # 真机上应该不会这么复杂。鬼知道仿真里面udp链路长啥样
    # 命令行参数：UDP 端口、宽高、发布话题
    parser = argparse.ArgumentParser()
    parser.add_argument('--udp-port', type=int, default=5601, help='UDP port from GstCameraPlugin')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--topic', type=str, default='/downward_camera/image_raw')
    parser.add_argument('--frame-id', type=str, default='downward_camera', help='frame_id to use in Image header')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])

    rospy.init_node('udp_image_publisher', anonymous=True)
    # 支持 rosparam 覆盖命令行参数（方便用 launch 文件配置）
    args.udp_port = rospy.get_param('~udp_port', args.udp_port)
    args.width = rospy.get_param('~width', args.width)
    args.height = rospy.get_param('~height', args.height)
    args.topic = rospy.get_param('~topic', args.topic)
    args.frame_id = rospy.get_param('~frame_id', args.frame_id)

    pub = rospy.Publisher(args.topic, Image, queue_size=1)
    bridge = CvBridge()
    rate = rospy.Rate(30)

    # 探测 RTP payload type（尝试从单个 UDP 包解析 RTP 头部），以便自动选择管线
    # 这样能优先匹配正确的 depay/decoder，减少手工配置
    probe_enable = rospy.get_param('~probe_enable', True)
    probe_timeout = rospy.get_param('~probe_timeout', 0.5)
    probe_attempts = int(rospy.get_param('~probe_attempts', 3))

    def probe_payload_type(port, timeout=0.5, attempts=3):
        """短时间绑定到 loopback:port 并读取一个包，解析 RTP header 中的 payload type
        返回 (pt:int or None, data:bytes or None)
        """
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(('127.0.0.1', port))
            s.settimeout(timeout)
            for _ in range(attempts):
                try:
                    data, addr = s.recvfrom(8192)
                    if not data:
                        continue
                    # RTP: 第一个字节高两位为版本 (2 -> 0x80), 第二字节低7位为 payload type
                    if len(data) >= 2 and (data[0] & 0xC0) == 0x80:
                        pt = data[1] & 0x7F
                        return pt, data
                    # 若不是 RTP 包，尝试根据 payload 内容猜测编码：JPEG SOI / H264 start code
                    if b'\xff\xd8\xff' in data or b'\xff\xd8' in data:
                        return 26, data
                    if b'\x00\x00\x00\x01' in data or b'\x00\x00\x01' in data:
                        # 将 H264 映射到动态 payload type 96（仅用于选择管线）
                        return 96, data
                except socket.timeout:
                    continue
                except Exception as e:
                    rospy.logwarn_throttle(5, "probe exception: %s", e)
                    break
        finally:
            try:
                s.close()
            except:
                pass
        return None, None

    chosen_pipeline = None
    sample_info = None
    if probe_enable:
        rospy.loginfo("udp_image_publisher: probing RTP payload type on port %d", args.udp_port)
        pt, sample = probe_payload_type(args.udp_port, timeout=probe_timeout, attempts=probe_attempts)
        sample_info = sample
        if pt is not None:
            rospy.loginfo("udp_image_publisher: detected payload type %s", str(pt))
            if int(pt) == 26:
                chosen_pipeline = (
                    f"udpsrc port={args.udp_port} caps=\"application/x-rtp,media=(string)video,encoding-name=(string)JPEG,payload=(int){pt}\" ! "
                    "rtpjpegdepay ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! appsink"
                )
            else:
                # 动态 payload 通常为 H264（如 96），优先尝试 H264 解码
                chosen_pipeline = (
                    f"udpsrc port={args.udp_port} caps=\"application/x-rtp,media=(string)video,encoding-name=(string)H264,payload=(int){pt}\" ! "
                    "rtph264depay ! avdec_h264 ! videoconvert ! video/x-raw,format=BGR ! appsink"
                )
        else:
            rospy.loginfo("udp_image_publisher: payload type not detected by probe; inspecting sample payload for hints")
            if sample is not None:
                if b'\xff\xd8' in sample:
                    rospy.loginfo("udp_image_publisher: sample looks like JPEG (SOI found)")
                    chosen_pipeline = (
                        f"udpsrc port={args.udp_port} caps=\"application/x-rtp,media=(string)video,encoding-name=(string)JPEG,payload=(int)26\" ! "
                        "rtpjpegdepay ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! appsink"
                    )
                elif b'\x00\x00\x00\x01' in sample or b'\x00\x00\x01' in sample:
                    rospy.loginfo("udp_image_publisher: sample looks like H264 start code")
                    chosen_pipeline = (
                        f"udpsrc port={args.udp_port} caps=\"application/x-rtp,media=(string)video,encoding-name=(string)H264,payload=(int)96\" ! "
                        "rtph264depay ! avdec_h264 ! videoconvert ! video/x-raw,format=BGR ! appsink"
                    )

    # 如果没有通过探测选出管线，按默认策略尝试 RTP/JPEG -> udp://
    cap = None
    if chosen_pipeline is not None:
        rospy.loginfo("udp_image_publisher: trying GStreamer pipeline selected by probe")
        cap = cv2.VideoCapture(chosen_pipeline, cv2.CAP_GSTREAMER)
        if not cap.isOpened():
            rospy.logwarn("Selected GStreamer pipeline failed to open; will fall back to other options")

    if cap is None or not cap.isOpened():
        # 先尝试常见的 RTP/JPEG（payload 26）管线
        gst_pipeline = (
            f"udpsrc port={args.udp_port} caps=\"application/x-rtp,media=(string)video,encoding-name=(string)JPEG,payload=(int)26\" ! "
            "rtpjpegdepay ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! appsink"
        )
        rospy.loginfo("udp_image_publisher: trying default GStreamer RTP/JPEG pipeline")
        cap = cv2.VideoCapture(gst_pipeline, cv2.CAP_GSTREAMER)

    if not cap.isOpened():
        rospy.logwarn("GStreamer pipeline failed to open. Trying simple udp://")
        # 尝试简单的 udp 链接（在某些环境下更可靠）
        cap = cv2.VideoCapture(f"udp://127.0.0.1:{args.udp_port}", cv2.CAP_GSTREAMER)
        if not cap.isOpened():
            rospy.logerr("Failed to open UDP video source. Exiting.")
            return

    rospy.loginfo("udp_image_publisher started, publishing to %s", args.topic)

    while not rospy.is_shutdown():
        ret, frame = cap.read()
        if not ret or frame is None:
            # 限频日志，避免日志刷屏
            rospy.logwarn_throttle(5, "No frame from UDP stream")
            rate.sleep()
            continue
        # 将帧缩放到目标分辨率（可选）
        try:
            frame = cv2.resize(frame, (args.width, args.height))
        except Exception:
            pass
        img_msg = bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img_msg.header.stamp = rospy.Time.now()
        img_msg.header.frame_id = args.frame_id
        pub.publish(img_msg)
        rate.sleep()

    try:
        cap.release()
    except Exception:
        pass

if __name__ == '__main__':
    main()