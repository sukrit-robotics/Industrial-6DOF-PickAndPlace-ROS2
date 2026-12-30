import math, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster

class PickPlace6DOF(Node):
    def __init__(self):
        super().__init__('pick_place_6dof')
        self.jp = self.create_publisher(JointState, 'joint_states', 10)
        self.mk = self.create_publisher(Marker, 'visualization_marker', 10)
        self.pp = self.create_publisher(Path, 'ee_trajectory', 10)
        self.br = TransformBroadcaster(self)
        self.path = Path(); self.path.header.frame_id = 'base_link'
        self.t = 0.0
        self.create_timer(0.05, self.step)

    def pub_marker(self, mid, mtype, x, y, z, sx, sy, sz, r, g, b, txt="", ns="arm"):
        m = Marker(); m.header.frame_id = 'base_link'; m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns; m.id = mid; m.type = mtype; m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
        m.color.a, m.color.r, m.color.g, m.color.b = 1.0, float(r), float(g), float(b)
        if txt: m.text = txt
        self.mk.publish(m)

    def step(self):
        self.t = (self.t + 0.05) % 16.0
        now = self.get_clock().now().to_msg()
        # 6-DOF Joint Angles (shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3)
        if self.t < 3.0:
            p = self.t / 3.0
            j = [0.6*p, -1.1 - 0.35*p, 1.4 + 0.35*p, -1.87, -1.57, 0.6*p]
            st, grip, hold = "1. IK SOLVING -> APPROACHING PICK ZONE", 0.08, 0
        elif self.t < 5.0:
            j = [0.6, -1.45, 1.75, -1.87, -1.57, 0.6]
            st, grip, hold = "2. GRIPPER CLOSED -> OBJECT GRASPED", 0.03, 1
        elif self.t < 10.0:
            p = (self.t - 5.0) / 5.0
            arc = math.sin(p * math.pi) * 0.45
            j = [0.6 - 1.4*p, -1.45 + 0.35*arc, 1.75 - 0.35*arc, -1.87, -1.57, 0.6 - 1.4*p]
            st, grip, hold = "3. TRAJECTORY PLANNING -> MOVING TO PLACE", 0.03, 1
        elif self.t < 12.0:
            j = [-0.8, -1.45, 1.75, -1.87, -1.57, -0.8]
            st, grip, hold = "4. TARGET REACHED -> RELEASING PAYLOAD", 0.08, 2
        else:
            p = (self.t - 12.0) / 4.0
            j = [-0.8*(1-p), -1.45*(1-p) - 1.57*p, 1.75*(1-p), -1.87*(1-p) - 1.57*p, -1.57*(1-p), -0.8*(1-p)]
            st, grip, hold = "5. HOMING -> READY FOR NEXT CYCLE", 0.08, 2

        js = JointState(); js.header.stamp = now
        js.name = ['shoulder_pan_joint','shoulder_lift_joint','elbow_joint','wrist_1_joint','wrist_2_joint','wrist_3_joint']
        js.position = j
        self.jp.publish(js)

        # Approximate Tool0 position for Workpiece & Trajectory visualization
        ang = j[0]; rad = 0.58 - 0.12*math.sin(j[2]-1.4)
        tx, ty, tz = rad*math.cos(ang), rad*math.sin(ang), 0.35 + 0.35*math.sin(-j[1]-1.1)
        if self.t < 0.1: self.path.poses.clear()
        ps = PoseStamped(); ps.header.stamp = now; ps.header.frame_id = 'base_link'
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = tx, ty, tz
        self.path.poses.append(ps); self.path.header.stamp = now; self.pp.publish(self.path)

        # Tables & Payload Cube
        self.pub_marker(1, Marker.CUBE, 0.48, 0.32, 0.08, 0.25, 0.25, 0.16, 0.3, 0.3, 0.35)
        self.pub_marker(2, Marker.CUBE, 0.40, -0.42, 0.08, 0.25, 0.25, 0.16, 0.2, 0.45, 0.3)
        bx, by, bz = (0.48, 0.32, 0.20) if hold==0 else ((tx, ty, tz-0.04) if hold==1 else (0.40, -0.42, 0.20))
        self.pub_marker(3, Marker.CUBE, bx, by, bz, 0.07, 0.07, 0.07, 1.0, 0.2, 0.2)
        self.pub_marker(4, Marker.TEXT_VIEW_FACING, 0.0, 0.0, 1.15, 0.1, 0.1, 0.09, 0.1, 1.0, 0.4, st)

rclpy.init(); rclpy.spin(PickPlace6DOF())
