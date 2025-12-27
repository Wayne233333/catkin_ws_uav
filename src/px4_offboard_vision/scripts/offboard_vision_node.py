#!/usr/bin/env python3
import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped, TwistStamped, PointStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, CommandBool
from std_msgs.msg import Header, Bool
from threading import Lock
import math

class OffboardVisionNode(object):
    def __init__(self):
        # 初始化 ROS 节点与参数
        rospy.init_node('offboard_vision_node')
        self.takeoff_alt = rospy.get_param('~takeoff_alt', 4.0)  # 起飞目标高度（m）
        self.cruise_speed = rospy.get_param('~cruise_speed', 1.0)  # 巡航速度（m/s）
        self.rate_hz = rospy.get_param('~rate', 20)  # 主循环频率
        self.bridge = CvBridge()
        self.state = State()
        self.pose = None
        self.pose_lock = Lock()  # 保护 pose 访问

        # 图像与检测状态（带锁保护）
        self.image = None  # 存储最新图像
        self.image_lock = Lock()
        self.detected = False  # 是否检测到目标
        self.detect_lock = Lock()
        self.detect_info = None  # 检测到的 (x, y, r)
        self.frame_count = 0
        # 用于诊断和终端输出的状态信息
        self.last_image_time = None  # 最近接收到图像的时间（秒）
        self.last_mask_fraction = 0.0  # 最近一帧掩码中非零像素占比
        self.last_largest_area = 0.0  # 最近轮廓的面积
        self.status_timer = rospy.Timer(rospy.Duration(1.0), self.status_report_cb)  # 1Hz 状态输出

        # 可配置的 HSV/处理参数（通过 rosparam 可调整）
        self.hue_low1 = rospy.get_param('~hue_low1', 0)
        self.hue_high1 = rospy.get_param('~hue_high1', 10)
        self.hue_low2 = rospy.get_param('~hue_low2', 170)
        self.hue_high2 = rospy.get_param('~hue_high2', 180)
        self.sat_low = rospy.get_param('~sat_low', 120)
        self.sat_high = rospy.get_param('~sat_high', 255)
        self.val_low = rospy.get_param('~val_low', 70)
        self.val_high = rospy.get_param('~val_high', 255)
        self.min_area = rospy.get_param('~min_area', 150)
        self.min_circularity = rospy.get_param('~min_circularity', 0.5)
        self.min_radius = rospy.get_param('~min_radius', 8)
        self.morph_kernel = int(rospy.get_param('~morph_kernel', 5))
        self.use_clahe = rospy.get_param('~use_clahe', False)
        self.debug_image = rospy.get_param('~debug_image', True)
        self.publish_mask = rospy.get_param('~publish_mask', True)
        # 对齐相关参数：目标像素区间与像素到位移的比例
        self.target_x = rospy.get_param('~target_x', 320)
        self.target_y = rospy.get_param('~target_y', 240)
        self.target_x_tol = rospy.get_param('~target_x_tol', 8)
        self.target_y_tol = rospy.get_param('~target_y_tol', 8)
        self.pixel_to_meter = rospy.get_param('~pixel_to_meter', 0.005)  # 每像素对应的平移，需视相机/高度标定
        self.max_xy_step = rospy.get_param('~max_xy_step', 0.6)  # 单次调整的最大平移步长（m）
        # 调试和检测信息发布器（用于可视化和故障排查）
        self.debug_pub = rospy.Publisher('/downward_camera/debug', Image, queue_size=1)
        self.mask_pub = rospy.Publisher('/downward_camera/mask', Image, queue_size=1)
        self.detect_pub = rospy.Publisher('/downward_camera/detection', PointStamped, queue_size=1)
        self.detect_flag_pub = rospy.Publisher('/downward_camera/detected', Bool, queue_size=1)

        # 订阅 MAVROS 状态、本地位姿和向下相机图像
        rospy.Subscriber('/mavros/state', State, self.state_cb)
        rospy.Subscriber('/mavros/local_position/pose', PoseStamped, self.pose_cb)
        rospy.Subscriber('/downward_camera/image_raw', Image, self.image_cb, queue_size=1)
        # 发布位置 setpoint（移除速度话题以避免类型不匹配）
        self.pos_sp_pub = rospy.Publisher('/mavros/setpoint_position/local', PoseStamped, queue_size=10)
        # 悬停目标点（检测到红圈后保持悬停）
        self.hover_xy = None
        # 等待并创建服务代理
        rospy.wait_for_service('/mavros/cmd/arming')
        rospy.wait_for_service('/mavros/set_mode')
        self.arming_srv = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        self.set_mode_srv = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        self.rate = rospy.Rate(self.rate_hz)
        self.stage = 'init'  # 状态机阶段
        self.cruise_start_x = None
        self.desired_pose = None
        self.hover_start_time = None
        rospy.loginfo("OffboardVisionNode initialized")

    # 回调：接收飞控状态
    def state_cb(self, msg):
        self.state = msg

    # 回调：接收本地位姿（PoseStamped），只保存 pose 部分
    def pose_cb(self, msg):
        with self.pose_lock:
            self.pose = msg.pose

    # 回调：接收图像并处理
    def image_cb(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            rospy.logwarn("cv_bridge error: %s", e)
            return
        # 保存原始图像副本，避免其他线程同时修改，同时记录接收时间
        with self.image_lock:
            self.image = cv_img.copy()
        self.last_image_time = rospy.Time.now().to_sec()
        # 将图像的副本传入处理函数（避免在锁内执行耗时操作）
        try:
            self.process_image(cv_img.copy())  # 处理并更新检测结果
        except Exception as e:
            rospy.logwarn("process_image failed: %s", e)

    # 图像处理：寻找红色圆形目标（简单 HSV + 轮廓方法）
    def process_image(self, img):
        """处理图像并更新检测状态：
        - 使用参数化的 HSV 阈值
        - 发布二值 mask 与带标注的 debug 图像
        - 发布检测点 (PointStamped) 与检测标志 (Bool)
        """
        try:
            self.frame_count += 1
            h, w = img.shape[:2]
            # 预处理：高斯模糊
            blurred = cv2.GaussianBlur(img, (9,9), 2)
            hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
            # 可选 CLAHE 提升亮度对比
            if self.use_clahe:
                try:
                    hsv = hsv.copy()
                    ch, cs, cvv = cv2.split(hsv)
                    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
                    cvv = clahe.apply(cvv)
                    hsv = cv2.merge([ch, cs, cvv])
                except Exception as e:
                    rospy.logwarn_throttle(10, "CLAHE failed: %s", e)

            # 使用参数化的阈值构建 mask
            lower1 = np.array([self.hue_low1, self.sat_low, self.val_low])
            upper1 = np.array([self.hue_high1, self.sat_high, self.val_high])
            lower2 = np.array([self.hue_low2, self.sat_low, self.val_low])
            upper2 = np.array([self.hue_high2, self.sat_high, self.val_high])
            mask = cv2.bitwise_or(cv2.inRange(hsv, lower1, upper1),
                                  cv2.inRange(hsv, lower2, upper2))
            # 形态学处理
            kernel = np.ones((self.morph_kernel, self.morph_kernel), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            # 计算掩码占比（作为红色像素概率的近似）
            nz = int(cv2.countNonZero(mask))
            mask_fraction = float(nz) / float(h*w) if (h*w) > 0 else 0.0

            # 查找轮廓并选择最大轮廓
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            detected = False
            detect_info = None
            debug_img = img.copy()
            area = 0.0
            if cnts:
                c = max(cnts, key=cv2.contourArea)
                area = cv2.contourArea(c)
                # 面积门限
                if area >= self.min_area:
                    ((x,y), r) = cv2.minEnclosingCircle(c)
                    circularity = 4*math.pi*area / (cv2.arcLength(c, True)**2 + 1e-6)
                    if circularity >= self.min_circularity and r >= self.min_radius:
                        detected = True
                        detect_info = (float(x), float(y), float(r), float(circularity), float(area))
                        # 在调试图像上绘制检测结果
                        cv2.drawContours(debug_img, [c], -1, (0,255,0), 2)
                        cv2.circle(debug_img, (int(x),int(y)), int(r), (255,0,0), 2)
                        cv2.circle(debug_img, (int(x),int(y)), 3, (0,0,255), -1)
                        cv2.putText(debug_img, f"r={r:.1f} circ={circularity:.2f}", (10,30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,255),2)
                    else:
                        rospy.logdebug_throttle(5, "Found contour but failed circularity/radius/area check: area=%.1f, r=%.1f, circ=%.2f", area, r, circularity)
                else:
                    rospy.logdebug_throttle(5, "Largest contour too small: area=%.1f", area)
            else:
                rospy.logdebug_throttle(5, "No contours found in mask")

            # 存储掩码占比与最大轮廓面积，供状态上报使用（使用锁保护）
            with self.detect_lock:
                self.last_mask_fraction = mask_fraction
                self.last_largest_area = float(area)
                self.last_image_size = (w, h)



            # 更新检测状态（使用锁保护）
            with self.detect_lock:
                self.detected = detected
                if detected:
                    self.detect_info = (detect_info[0], detect_info[1], detect_info[2])
                else:
                    self.detect_info = None

            # 发布检测信息与标志
            ps = PointStamped(); ps.header.stamp = rospy.Time.now(); ps.header.frame_id = 'downward_camera'
            if detected:
                ps.point.x = detect_info[0]; ps.point.y = detect_info[1]; ps.point.z = detect_info[2]
                self.detect_pub.publish(ps)
                try:
                    self.detect_flag_pub.publish(Bool(data=True))
                except Exception:
                    pass
            else:
                try:
                    self.detect_flag_pub.publish(Bool(data=False))
                except Exception:
                    pass

            # 发布 mask
            if self.publish_mask:
                try:
                    mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
                    mask_msg.header.stamp = rospy.Time.now(); mask_msg.header.frame_id = 'downward_camera'
                    self.mask_pub.publish(mask_msg)
                except Exception as e:
                    rospy.logwarn_throttle(10, "mask publish failed: %s", e)

            # 发布调试图像
            if self.debug_image:
                try:
                    img_msg = self.bridge.cv2_to_imgmsg(debug_img, encoding='bgr8')
                    img_msg.header.stamp = rospy.Time.now(); img_msg.header.frame_id = 'downward_camera'
                    self.debug_pub.publish(img_msg)
                except Exception as e:
                    rospy.logwarn_throttle(10, "debug publish failed: %s", e)

                # 周期性日志，用于确认视觉处理工作中
            rospy.loginfo_throttle(10, f"Vision: frames={self.frame_count} detected={self.detected}")
        except Exception as e:
            rospy.logwarn_throttle(5, "process_image exception: %s", e)



    def status_report_cb(self, event):
        """定时（1Hz）向终端输出当前视觉识别状态：
        - 未收到 UDP 图像
        - 收到图像但没找到红点：输出 mask_fraction/判定阈值
        - 找到红点并锁定坐标：输出 x,y,r
        """
        now = rospy.Time.now().to_sec()
        # 判断是否收到图像
        if self.last_image_time is None or (now - self.last_image_time) > 2.0:
            rospy.loginfo("视觉状态: 未收到 UDP 图像")
            return
        # 有图像：读取当前 mask 占比与检测状态
        with self.detect_lock:
            mf = self.last_mask_fraction
            area = self.last_largest_area
            detected = self.detected
            info = self.detect_info
            size = getattr(self, 'last_image_size', (0,0))
        # 判定阈值：以 min_area（像素）为主；也展示为图像占比阈值
        threshold_pixels = self.min_area
        w,h = size
        thr_ratio_pct = (float(threshold_pixels) / float(max(1, w*h))) * 100.0
        # 输出逻辑
        if not detected:
            # 输出：概率/阈值（概率用百分比表示，阈值显示为 像素数 (占比%)），两项用斜杠隔开
            rospy.loginfo("视觉状态: 图像收到，但未检测到红点 — 概率/阈值 = %.3f%%/%d (%.4f%%)" % (mf*100.0, threshold_pixels, thr_ratio_pct))
        else:
            x,y,r = info
            rospy.loginfo("视觉状态: 找到红点并锁定坐标 — x=%.1f y=%.1f r=%.1f" % (x,y,r))

    # 发布位置 setpoint（PoseStamped）
    def send_position(self, x,y,z):
        ps = PoseStamped(); ps.header = Header(); ps.header.stamp = rospy.Time.now()
        ps.pose.position.x = x; ps.pose.position.y = y; ps.pose.position.z = z
        ps.pose.orientation.w = 1.0
        self.pos_sp_pub.publish(ps)
        self.desired_pose = ps

    # 已移除速度控制：改为在检测到红圈后保持当前位置悬停

    # 主循环：等待连接、发布初始 setpoint、arm + OFFBOARD、状态机执行
    def run(self):
        rospy.loginfo("Waiting for FCU connection...")
        while not rospy.is_shutdown() and not self.state.connected:
            self.rate.sleep()
        rospy.loginfo("FCU connected")
        # 获取当前位姿，等待直到有位姿
        with self.pose_lock:
            cur = self.pose
        if cur is None:
            rospy.logwarn("No local position yet, waiting...")
            timeout = rospy.Time.now() + rospy.Duration(5.0)
            while not rospy.is_shutdown() and rospy.Time.now() < timeout and self.pose is None:
                self.rate.sleep()
        with self.pose_lock:
            cur = self.pose
            if cur is None:
                rospy.logerr("Still no pose; abort")
                return
            curx = cur.position.x; cury = cur.position.y; curz = cur.position.z

        # 稳定化：发布若干初始位置 setpoint（PX4 要求在切换到 OFFBOARD 前持续发布 setpoint）
        for _ in range(100):
            self.send_position(curx, cury, curz)
            self.rate.sleep()

        # 尝试解锁并切换到 OFFBOARD（没有严格检查返回值，只记录异常）
        try:
            self.arming_srv(True)
            self.set_mode_srv(custom_mode='OFFBOARD')
            rospy.loginfo("Arming + OFFBOARD requested")
        except Exception as e:
            rospy.logwarn("Services failed: %s", e)

        self.stage = 'takeoff'
        cruise_t0 = None
        while not rospy.is_shutdown():
            # 读取当前位姿
            with self.pose_lock:
                p = self.pose
            if p is None:
                self.rate.sleep()
                continue
            px,py,pz = p.position.x, p.position.y, p.position.z

            if self.stage == 'takeoff':
                # 将高度升到目标高度
                self.send_position(px, py, self.takeoff_alt)
                if abs(pz - self.takeoff_alt) < 0.15:
                    rospy.loginfo("Reached altitude -> cruise")
                    self.stage = 'cruise'
                    cruise_t0 = rospy.Time.now().to_sec()
                    self.cruise_start_x = px
            elif self.stage == 'cruise':
                # 在 x 方向做匀速巡航
                t = rospy.Time.now().to_sec() - cruise_t0
                tx = self.cruise_start_x + self.cruise_speed * t
                self.send_position(tx, py, self.takeoff_alt)
                # 如果检测到目标，进入悬停阶段（使用锁读取）
                with self.detect_lock:
                    if self.detected:
                        rospy.loginfo("Target detected -> align")
                        self.stage = 'align'
                        self.hover_xy = (px, py)
            elif self.stage == 'align':
                # 根据像素误差调整位置，直到红点落在指定区间内
                with self.detect_lock:
                    detected = self.detected
                    info = self.detect_info
                if not detected or info is None:
                    # 失去检测时保持当前位置
                    self.send_position(px, py, self.takeoff_alt)
                    self.rate.sleep()
                    continue

                cx, cy, _ = info
                err_x = cx - self.target_x
                err_y = cy - self.target_y

                if abs(err_x) <= self.target_x_tol and abs(err_y) <= self.target_y_tol:
                    rospy.loginfo("Alignment done -> hover")
                    self.hover_xy = (px, py)
                    self.stage = 'hover'
                    self.hover_start_time = rospy.Time.now().to_sec()
                else:
                    # 像素误差转为位置微调，限制单步幅度，方向与像素偏移一致
                    dy = max(-self.max_xy_step, min(self.max_xy_step, err_x * self.pixel_to_meter))
                    dx = max(-self.max_xy_step, min(self.max_xy_step, err_y * self.pixel_to_meter))
                    self.send_position(px - dx, py - dy, self.takeoff_alt)
            elif self.stage == 'hover':
                # 保持悬停：在检测到红圈后，固定当前位置的 x,y，并保持高度
                hx, hy = self.hover_xy if self.hover_xy else (px, py)
                self.send_position(hx, hy, self.takeoff_alt)
                if self.hover_start_time is None:
                    self.hover_start_time = rospy.Time.now().to_sec()
                elif (rospy.Time.now().to_sec() - self.hover_start_time) >= 3.0:
                    try:
                        self.set_mode_srv(custom_mode='AUTO.LAND')
                        rospy.loginfo("Hover timeout reached -> land")
                    except Exception as e:
                        rospy.logwarn("Set mode land failed: %s", e)
                    self.stage = 'land'
            elif self.stage == 'land':
                # 已切换到自动降落，继续保持当前位置 setpoint 以防 PX4 无 setpoint 触发 failsafe
                hx, hy = self.hover_xy if self.hover_xy else (px, py)
                self.send_position(hx, hy, self.takeoff_alt)

            self.rate.sleep()

if __name__ == '__main__':
    try:
        node = OffboardVisionNode()
        node.run()
    except rospy.ROSInterruptException:
        pass