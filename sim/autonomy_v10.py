import math
import time
import builtins
import os

os.environ.setdefault("ROS_DOMAIN_ID", "42")

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from builtin_interfaces.msg import Time as TimeMsg
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist, TransformStamped
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import omni.usd
import omni.kit.app
from pxr import Usd, UsdGeom, Gf, Sdf

def prim_size(p):
    n = 0
    for c in p.GetChildren(): n += 1 + prim_size(c)
    return n

try:
    import omni.timeline
    omni.timeline.get_timeline_interface().stop()
    print("FORCED TIMELINE STOP")
except Exception: pass

BOUNDS = (-15.0, 15.0, -15.0, 15.0)
RES = 0.1
X0, X1, Y0, Y1 = -20.0, 20.0, -20.0, 20.0
NX = int((X1 - X0) / RES)
NY = int((Y1 - Y0) / RES)

class AutonomyNode(Node):
    def __init__(self):
        super().__init__("autonomy_bridge_v10")
        tf_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=100)
        static_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf_pub = self.create_publisher(TFMessage, "/tf", tf_qos)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self.static_pub = self.create_publisher(TFMessage, "/tf_static", static_qos)
        t2 = TransformStamped()
        t2.header.frame_id = "base_link"
        t2.child_frame_id = "laser_frame"
        t2.transform.translation.z = 0.35
        t2.transform.rotation.w = 1.0
        self.static_pub.publish(TFMessage(transforms=[t2]))
        print("STATIC TF LATCHED: base_link -> laser_frame")
        self.vx, self.vyaw = 0.0, 0.0
        self.sim_t = 0.0
        self.stage = omni.usd.get_context().get_stage()
        self.robot = None
        self.grid = None
        self.pos = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.last_msg = 0.0
        self.last_search = 0.0
        self.cam = self._setup_camera()

    def try_find_robot(self):
        cands = [p for p in self.stage.Traverse() if "carter" in p.GetName().lower()]
        if not cands: return False
        best = max(cands, key=prim_size)
        if prim_size(best) < 10: return False
        self.robot = best
        m = omni.usd.get_world_transform_matrix(self.robot)
        t = m.ExtractTranslation()
        self.pos = [t[0], t[1], t[2]]
        self.yaw = 0.0
        print("FOUND ROBOT: " + str(self.robot.GetPath()))
        self.grid = self._build_grid()
        return True

    def _build_grid(self):
        grid = bytearray(NX * NY)
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        rpath = str(self.robot.GetPath())
        meshes = 0
        for p in self.stage.Traverse():
            if not p.IsA(UsdGeom.Mesh): continue
            ps = str(p.GetPath())
            if ps.startswith(rpath): continue
            n = p.GetName().lower()
            if any(k in n for k in ("floor", "ground", "ceiling", "roof", "light", "lamp", "wall")): continue
            try: rng = cache.ComputeWorldBound(p).ComputeAlignedRange()
            except Exception: continue
            mn, mx = rng.GetMin(), rng.GetMax()
            area = (mx[0]-mn[0]) * (mx[1]-mn[1])
            if area > 4.0: continue
            if mx[2] < 0.15 or mn[2] > 1.2: continue
            ix0 = max(0, int((mn[0]-X0)/RES)); ix1 = min(NX-1, int((mx[0]-X0)/RES))
            iy0 = max(0, int((mn[1]-Y0)/RES)); iy1 = min(NY-1, int((mx[1]-Y0)/RES))
            for iy in range(iy0, iy1+1):
                base = iy*NX
                for ix in range(ix0, ix1+1): grid[base+ix] = 1
            meshes += 1
        print("GRID: %d meshes, %d occupied cells" % (meshes, sum(grid)))
        ix = int((self.pos[0]-X0)/RES); iy = int((self.pos[1]-Y0)/RES)
        if 0 <= ix < NX and 0 <= iy < NY and grid[iy*NX+ix]:
            for cy in range(max(0,iy-20), min(NY,iy+21)):
                for cx in range(max(0,ix-20), min(NX,ix+21)):
                    grid[cy*NX+cx] = 0
        return grid

    def _setup_camera(self):
        try:
            path = Sdf.Path("/World/ChaseCam")
            cam = self.stage.GetPrimAtPath(path)
            if not cam or not cam.IsValid(): cam = UsdGeom.Camera.Define(self.stage, path).GetPrim()
            if not cam.GetAttribute("xformOp:transform"): cam.CreateAttribute("xformOp:transform", Sdf.ValueTypeNames.Matrix4d)
            if not cam.GetAttribute("xformOpOrder"): cam.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray)
            cam.GetAttribute("xformOpOrder").Set(["xformOp:transform"])
            import omni.kit.viewport.utility as vpu
            vp = vpu.get_active_viewport()
            fn = getattr(vp, "set_active_camera", None) or getattr(vp, "set_camera_path", None)
            if fn: fn(str(path))
            print("VIEWPORT SWITCHED TO CHASE CAM")
            return cam
        except Exception as ex:
            print("camera setup failed: " + str(ex))
            return None

    def cmd_cb(self, msg):
        self.vx, self.vyaw = msg.linear.x, msg.angular.z

    def free(self, x, y):
        if self.grid is None: return True
        r = 0.4
        for dx, dy in ((0,0),(r,0),(-r,0),(0,r),(0,-r)):
            ix = int((x+dx-X0)/RES); iy = int((y+dy-Y0)/RES)
            if ix < 0 or iy < 0 or ix >= NX or iy >= NY: return False
            if self.grid[iy*NX+ix]: return False
        return True

    def move_robot(self, dt):
        self.yaw += self.vyaw * dt
        if abs(self.vx) < 0.001: return
        nx = self.pos[0] + self.vx*math.cos(self.yaw)*dt
        ny = self.pos[1] + self.vx*math.sin(self.yaw)*dt
        ok = (BOUNDS[0] <= nx <= BOUNDS[1] and BOUNDS[2] <= ny <= BOUNDS[3]) and self.free(nx, ny)
        if not ok:
            now = time.monotonic()
            if now - self.last_msg > 2.0:
                print("COLLISION/BOUNDARY: blocked")
                self.last_msg = now
            self.vx = 0.0
            return
        self.pos[0], self.pos[1] = nx, ny
        p = self.robot
        t_attr = p.GetAttribute("xformOp:translate")
        if not t_attr: t_attr = p.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3)
        t_attr.Set(Gf.Vec3d(self.pos[0], self.pos[1], self.pos[2]))
        rz = p.GetAttribute("xformOp:rotateZ")
        if not rz: rz = p.CreateAttribute("xformOp:rotateZ", Sdf.ValueTypeNames.Double)
        rz.Set(math.degrees(self.yaw))
        od = p.GetAttribute("xformOpOrder")
        if not od: od = p.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray)
        od.Set(["xformOp:translate", "xformOp:rotateZ"])

    def update_camera(self):
        if self.cam is None: return
        try:
            fwd = Gf.Vec3d(math.cos(self.yaw), math.sin(self.yaw), 0.0)
            eye = Gf.Vec3d(self.pos[0]-fwd[0]*6.0, self.pos[1]-fwd[1]*6.0, self.pos[2]+4.0)
            target = Gf.Vec3d(self.pos[0]+fwd[0]*4.0, self.pos[1]+fwd[1]*4.0, self.pos[2]+1.0)
            f = target - eye; f.Normalize()
            z = -f; x = Gf.Cross(Gf.Vec3d(0,0,1), z); x.Normalize(); y = Gf.Cross(z, x)
            m = Gf.Matrix4d(x[0],x[1],x[2],0.0, y[0],y[1],y[2],0.0, z[0],z[1],z[2],0.0, eye[0],eye[1],eye[2],1.0)
            self.cam.GetAttribute("xformOp:transform").Set(m)
        except Exception: pass

    def cast_scan(self):
        ranges = []
        ox, oy = self.pos[0], self.pos[1]
        g = self.grid
        for i in range(360):
            a = self.yaw - math.pi + i*(2.0*math.pi/360.0)
            dx, dy = math.cos(a), math.sin(a)
            d = 0.3; hit = 30.0
            while d < 30.0:
                ix = int((ox+dx*d-X0)/RES); iy = int((oy+dy*d-Y0)/RES)
                if ix < 0 or iy < 0 or ix >= NX or iy >= NY: hit = d; break
                if g[iy*NX+ix]: hit = d; break
                d += RES
            ranges.append(hit)
        return ranges

    def stamp(self):
        t = TimeMsg()
        t.sec = int(self.sim_t)
        t.nanosec = int((self.sim_t - int(self.sim_t)) * 1e9)
        return t

    def publish_sensors(self):
        stamp = self.stamp()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.pos[0]
        odom.pose.pose.position.y = self.pos[1]
        odom.pose.pose.orientation.z = math.sin(self.yaw/2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw/2.0)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.angular.z = self.vyaw
        self.odom_pub.publish(odom)
        t1 = TransformStamped()
        t1.header.stamp = stamp
        t1.header.frame_id = "odom"
        t1.child_frame_id = "base_link"
        t1.transform.translation.x = self.pos[0]
        t1.transform.translation.y = self.pos[1]
        t1.transform.rotation.z = math.sin(self.yaw/2.0)
        t1.transform.rotation.w = math.cos(self.yaw/2.0)
        self.tf_pub.publish(TFMessage(transforms=[t1]))
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = "laser_frame"
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2.0*math.pi/360.0
        scan.range_min = 0.2
        scan.range_max = 30.0
        scan.ranges = self.cast_scan()
        self.scan_pub.publish(scan)

# --- SAFE ROS2 INIT (NO MANUAL CONTEXT) ---
try:
    rclpy.init()
    print("ROS2 initialized safely")
except Exception as e:
    print(f"ROS2 already initialized by Isaac: {e}")

node = AutonomyNode()

_last = [time.monotonic()]
def on_update(e):
    now = time.monotonic()
    dt = min(max(now - _last[0], 0.0), 0.1)
    _last[0] = now
    node.sim_t += dt
    rclpy.spin_once(node, timeout_sec=0.0)
    c = Clock(); c.clock = node.stamp(); node.clock_pub.publish(c)
    if node.robot is None:
        if now - node.last_search > 2.0:
            node.last_search = now
            node.try_find_robot()
        return
    node.move_robot(dt)
    node.update_camera()
    node.publish_sensors()

builtins._auto_node = node
builtins._auto_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
print("AUTONOMY BRIDGE v10 ACTIVE - safe context")
