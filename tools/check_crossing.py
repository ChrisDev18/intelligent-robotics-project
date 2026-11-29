"""Two crossings of the real Gazebo hall with independent scan-clearance logging."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped, Twist
from tf2_msgs.msg import TFMessage

SX, SY = 5.50, 4.65
class Trial(Node):
    def __init__(self):
        super().__init__('crossing_regression')
        self.pose = None
        self.start = None
        self.phase = 0
        self.last_info = -10
        self.nearest = math.inf
        self.scan_count = 0
        self.guard_samples = 0
        self.stop_frames = 0
        self.truth_min = math.inf
        self.truth = {}
        self.finished = False
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 1)
        self.plan = self.create_publisher(Path, '/plan', 1)
        self.create_subscription(Odometry, '/odom', self.odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/eval/gz_dynamic_poses', self.evaluate, qos_profile_sensor_data)
        self.create_subscription(Twist, '/pedestrian_guard/base_cmd', self.checked, 1)
        self.asking = False
        self.create_timer(.10, self.tick)

    def checked(self, msg):
        self.guard_samples += 1
        if self.asking and abs(msg.linear.x)<.01:
            self.stop_frames += 1

    def odom(self, m):
        p = m.pose.pose
        q = p.orientation
        self.pose = p.position.x, p.position.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def scan(self, m):
        if self.pose is None or self.start is None:
            return
        x,y,h = self.pose
        origin = -.088
        for i,r in enumerate(m.ranges):
            if not m.range_min <= r <= min(3.,m.range_max):
                continue
            a = h+m.angle_min+i*m.angle_increment
            dx,dy = origin*math.cos(h)+r*math.cos(a),origin*math.sin(h)+r*math.sin(a)
            # Open floor around the walker; walls/table are outside this strip.
            if abs(SX+x+dx-7.21)<.52 and 2.65 < SY+y+dy < 6.61:
                self.nearest=min(self.nearest,math.hypot(dx,dy)-.22)
                self.scan_count+=1

    def evaluate(self, m):
        # Only report simulator centre distance if Gazebo supplies both model poses.
        pairs={tr.child_frame_id:tr.transform.translation for tr in m.transforms}
        b,h = pairs.get('turtlebot3_manipulation'),pairs.get('human_hall')
        if b and h and abs(h.x-7.21)<.25 and 2.7<h.y<6.6:
            self.truth_min=min(self.truth_min,math.hypot(h.x-b.x,h.y-b.y))

    def tick(self):
        if self.pose is None or not self.guard_samples:
            return
        now=self.get_clock().now().nanoseconds*1e-9
        if self.start is None:
            self.start=now
        x,y,yaw=self.pose
        if self.phase==0 and x>3.18:
            self.phase=1
            print('OUTBOUND PASSED',flush=True)
        if self.phase==1 and x<.14:
            self.finished=True
        goal=3.24 if self.phase==0 else .1
        heading=math.atan2(-y,goal-x)
        err=math.atan2(math.sin(heading-yaw),math.cos(heading-yaw))
        twist=Twist()
        if not self.finished:
            twist.angular.z=max(-.80,min(.80,1.8*err))
            if abs(err)<.14:
                twist.linear.x=.26
        self.asking=twist.linear.x>.1
        self.cmd.publish(twist)
        path=Path();path.header.frame_id='map';path.header.stamp=self.get_clock().now().to_msg()
        for i in range(61):
            p=PoseStamped();p.header=path.header;p.pose.position.x=x+(goal-x)*i/60
            p.pose.position.y=y*(1-i/60);p.pose.orientation.w=1.
            path.poses.append(p)
        self.plan.publish(path)
        if now-self.last_info>=5.:
            print(f't={now-self.start:.1f} x={x+SX:.2f} y={y+SY:.2f} leg={self.phase+1} laser_gap={self.nearest:.3f} stops={self.stop_frames}',flush=True)
            self.last_info=now

rclpy.init()
n=Trial();deadline=time.monotonic()+240.
try:
    while not n.finished and time.monotonic()<deadline and (n.start is None or n.get_clock().now().nanoseconds*1e-9-n.start<90):
        rclpy.spin_once(n,timeout_sec=.2)
    n.cmd.publish(Twist())
    print(f'crossed_twice={n.finished} scan_hits={n.scan_count} min_scan_gap={n.nearest:.3f} centre_distance_if_published={n.truth_min:.3f} guard_samples={n.guard_samples}')
    if not n.finished or n.scan_count==0 or n.nearest<.05:
        raise SystemExit(1)
finally:
    n.destroy_node()
    rclpy.try_shutdown()
