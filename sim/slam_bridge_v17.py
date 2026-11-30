import math, time, threading, builtins, os
os.environ.setdefault("ROS_DOMAIN_ID", "42")
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Twist, TransformStamped
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import omni.usd, omni.kit.app
from pxr import Usd, UsdGeom, Gf, Sdf

GEN = getattr(builtins, "_slam_gen", 0) + 1
builtins._slam_gen = GEN
stops = getattr(builtins, "_slam_stops", None)
if stops is None:
    stops = []; builtins._slam_stops = stops
killed = len(stops)
for ev in stops: ev.set()
stops.clear()
STOP = threading.Event(); stops.append(STOP)
print("OLD LOOPS STOPPED: %d, GEN=%d" % (killed, GEN))

try:
    import omni.timeline
    omni.timeline.get_timeline_interface().stop()
except Exception:
    pass

RES = 0.1
X0, X1, Y0, Y1 = -50.0, 50.0, -50.0, 50.0
NX = int((X1-X0)/RES); NY = int((Y1-Y0)/RES)
BOUNDS = (-45.0, 45.0, -45.0, 45.0)
SPEED_GAIN = 2.0
TURN_GAIN  = 1.8
ROBOT_RADIUS = 0.35
MIN_PRIM_VOL = 0.02
SAFE_RADIUS_CELLS = 4

def prim_size(p):
    n = 0
    for c in p.GetChildren(): n += 1 + prim_size(c)
    return n

def wstamp(lag=0.0):
    t = time.time() - lag
    m = TimeMsg(); m.sec = int(t); m.nanosec = int((t-int(t))*1e9); return m

class Bridge(Node):
    def __init__(self):
        super().__init__("slam_bridge_v17")
        tfq = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=100)
        stq = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        self.odom_pub   = self.create_publisher(Odometry,  "/odom", 10)
        self.tf_pub     = self.create_publisher(TFMessage, "/tf",   tfq)
        self.scan_pub   = self.create_publisher(LaserScan,"/scan", 10)
        self.static_pub = self.create_publisher(TFMessage, "/tf_static", stq)
        t2 = TransformStamped()
        t2.header.frame_id = "base_link"; t2.child_frame_id = "laser_frame"
        t2.transform.translation.z = 0.35; t2.transform.rotation.w = 1.0
        self.static_pub.publish(TFMessage(transforms=[t2]))
        print("STATIC TF LATCHED")
        self.lock = threading.Lock()
        self.pos = [0.0, 0.0, 0.0]; self.yaw = 0.0
        self.vx = 0.0; self.vyaw = 0.0
        self.stage = omni.usd.get_context().get_stage()
        self.robot = None; self.grid = None
        self.last_search = 0.0; self.last_msg = 0.0
        self.last_step_t = time.monotonic()
        self.setup_view()

    def setup_view(self):
        try:
            import omni.kit.viewport.utility as vpu
            vp = vpu.get_active_viewport()
            fn = getattr(vp,"set_active_camera",None) or getattr(vp,"set_camera_path",None)
            if fn: fn("/OmniverseKit_Persp")
            print("VIEWPORT: Perspective")
        except Exception as ex:
            print("view fail: "+str(ex))

    def cmd_cb(self, msg):
        with self.lock:
            self.vx   = msg.linear.x  * SPEED_GAIN
            self.vyaw = msg.angular.z * TURN_GAIN

    def attach(self):
        cands = [p for p in self.stage.Traverse() if "carter" in p.GetName().lower()]
        if not cands: return
        best = max(cands, key=prim_size)
        if prim_size(best) < 10: return
        self.robot = best
        m = omni.usd.get_world_transform_matrix(best)
        t = m.ExtractTranslation()
        r = m.ExtractRotationMatrix()
        yaw0 = math.atan2(r.GetRow(1)[0], r.GetRow(0)[0])
        with self.lock:
            self.pos = [t[0], t[1], t[2]]; self.yaw = yaw0
        print("FOUND ROBOT: %s  yaw0=%.1fdeg" % (best.GetPath(), math.degrees(yaw0)))
        self.grid = self.build_grid()
        self.last_step_t = time.monotonic()

    def build_grid(self):
        g = bytearray(NX * NY)
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        rp = str(self.robot.GetPath())
        obstacles = 0
        geom_types = (UsdGeom.Mesh, UsdGeom.Cube, UsdGeom.Sphere,
                      UsdGeom.Cylinder, UsdGeom.Capsule, UsdGeom.Cone)
        skip_kw = ("floor", "ground", "ceiling", "roof", "light", "lamp")
        for p in self.stage.Traverse():
            if not any(p.IsA(t) for t in geom_types):
                continue
            if str(p.GetPath()).startswith(rp):
                continue
            n = p.GetName().lower()
            if any(k in n for k in skip_kw):
                continue
            try:
                rng = cache.ComputeWorldBound(p).ComputeAlignedRange()
            except Exception:
                continue
            if rng.IsEmpty():
                continue
            mn, mx = rng.GetMin(), rng.GetMax()
            if mx[2] < 0.15 or mn[2] > 1.2:
                continue
            dx, dy, dz = mx[0]-mn[0], mx[1]-mn[1], mx[2]-mn[2]
            if dx*dy*dz < MIN_PRIM_VOL:
                continue
            ix0 = max(0, int((mn[0] - X0) / RES))
            ix1 = min(NX - 1, int((mx[0] - X0) / RES))
            iy0 = max(0, int((mn[1] - Y0) / RES))
            iy1 = min(NY - 1, int((mx[1] - Y0) / RES))
            if ix1 < ix0 or iy1 < iy0:
                continue
            for iy in range(iy0, iy1 + 1):
                bb = iy * NX
                for ix in range(ix0, ix1 + 1):
                    g[bb + ix] = 1
            obstacles += 1
        print("GRID: %d obstacle prims, %d occupied cells" % (obstacles, sum(g)))
        with self.lock:
            x, y = self.pos[0], self.pos[1]
        cx = int((x - X0) / RES); cy = int((y - Y0) / RES)
        sc = SAFE_RADIUS_CELLS
        for iy in range(max(0, cy - sc), min(NY, cy + sc + 1)):
            for ix in range(max(0, cx - sc), min(NX, cx + sc + 1)):
                g[iy * NX + ix] = 0
        return g

    def _is_free(self, x, y):
        if self.grid is None: return True
        r_cells = max(1, int(ROBOT_RADIUS / RES))
        cx = int((x - X0) / RES); cy = int((y - Y0) / RES)
        r2 = r_cells * r_cells
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                if dx*dx + dy*dy > r2: continue
                ix, iy = cx + dx, cy + dy
                if ix < 0 or iy < 0 or ix >= NX or iy >= NY:
                    return False
                if self.grid[iy * NX + ix]:
                    return False
        return True

    def _in_bounds(self, x, y):
        return BOUNDS[0] <= x <= BOUNDS[1] and BOUNDS[2] <= y <= BOUNDS[3]

    def _apply_transform(self):
        p = self.robot
        with self.lock:
            x, y, z, yaw = self.pos[0], self.pos[1], self.pos[2], self.yaw
        # Case 1: prim uses a single 4x4 matrix
        mt = p.GetAttribute("xformOp:transform")
        if mt.IsValid():
            rot = Gf.Rotation(Gf.Vec3d(0,0,1), math.degrees(yaw))
            mat = Gf.Matrix4d(rot, Gf.Vec3d(x, y, z))
            mt.Set(mat)
            return
        # Case 2: translate + (orient OR rotateZ)
        ta = p.GetAttribute("xformOp:translate") \
             or p.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3)
        ta.Set(Gf.Vec3d(x, y, z))
        half = yaw * 0.5
        orient = p.GetAttribute("xformOp:orient")
        if orient.IsValid():
            orient.Set(Gf.Quatd(math.cos(half), 0.0, 0.0, math.sin(half)))
            used_op = "xformOp:orient"
        else:
            rz = p.GetAttribute("xformOp:rotateZ") \
                 or p.CreateAttribute("xformOp:rotateZ", Sdf.ValueTypeNames.Double)
            rz.Set(math.degrees(yaw))
            used_op = "xformOp:rotateZ"
        # rebuild order once so it's always [translate, used_op]
        od = p.GetAttribute("xformOpOrder")
        if not od:
            od = p.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray)
        cur = list(od.Get()) if od.Get() else []
        if cur != ["xformOp:translate", used_op]:
            od.Set(["xformOp:translate", used_op])

    def step(self, dt):
        with self.lock:
            vx = self.vx; vyaw = self.vyaw
            self.yaw += vyaw * dt
            yaw = self.yaw
            x0, y0 = self.pos[0], self.pos[1]

        if abs(vx) >= 0.001:
            nx = x0 + vx * math.cos(yaw) * dt
            ny = y0 + vx * math.sin(yaw) * dt
            moved = False
            if self._in_bounds(nx, ny) and self._is_free(nx, ny):
                with self.lock:
                    self.pos[0], self.pos[1] = nx, ny
                moved = True
            else:
                # try sliding along X only
                if self._in_bounds(nx, y0) and self._is_free(nx, y0):
                    with self.lock:
                        self.pos[0] = nx
                    moved = True
                # try sliding along Y only
                elif self._in_bounds(x0, ny) and self._is_free(x0, ny):
                    with self.lock:
                        self.pos[1] = ny
                    moved = True
                else:
                    now = time.monotonic()
                    if now - self.last_msg > 2.0:
                        print("BLOCKED at (%.2f,%.2f) vx=%.2f" % (nx, ny, vx))
                        self.last_msg = now
        self._apply_transform()

def cast(x, y, yaw, g):
    out = []
    for i in range(360):
        a = yaw - math.pi + i * (2.0*math.pi/360.0)
        dx, dy = math.cos(a), math.sin(a)
        d = 0.3; hit = 30.0
        while d < 30.0:
            ix = int((x+dx*d-X0)/RES); iy = int((y+dy*d-Y0)/RES)
            if ix<0 or iy<0 or ix>=NX or iy>=NY: hit=d; break
            if g[iy*NX+ix]: hit=d; break
            d += RES
        out.append(hit)
    return out

try:
    rclpy.init()
except Exception as e:
    print("rclpy: "+str(e))
b = Bridge()

def on_update(e, b=b):
    rclpy.spin_once(b, timeout_sec=0.0)
    if b.robot is None:
        now = time.monotonic()
        if now - b.last_search > 2.0:
            b.last_search = now; b.attach()
        return
    now = time.monotonic()
    dt = now - b.last_step_t
    b.last_step_t = now
    if dt > 0.2: dt = 0.2
    b.step(dt)

def sensor_loop(b=b, stop=STOP, wstamp=wstamp, cast=cast):
    nf = 0.0; ns = 0.0; err = False
    while not stop.is_set():
        try:
            now = time.monotonic()
            if now >= nf:
                nf = now + 0.02
                with b.lock: x,y,yaw,vx,vyaw = b.pos[0],b.pos[1],b.yaw,b.vx,b.vyaw
                s = wstamp()
                o = Odometry(); o.header.stamp=s; o.header.frame_id="odom"; o.child_frame_id="base_link"
                o.pose.pose.position.x=x; o.pose.pose.position.y=y
                o.pose.pose.orientation.z=math.sin(yaw/2.0); o.pose.pose.orientation.w=math.cos(yaw/2.0)
                o.twist.twist.linear.x=vx; o.twist.twist.angular.z=vyaw
                b.odom_pub.publish(o)
                t1 = TransformStamped(); t1.header.stamp=s
                t1.header.frame_id="odom"; t1.child_frame_id="base_link"
                t1.transform.translation.x=x; t1.transform.translation.y=y
                t1.transform.rotation.z=math.sin(yaw/2.0); t1.transform.rotation.w=math.cos(yaw/2.0)
                b.tf_pub.publish(TFMessage(transforms=[t1]))
            if now >= ns and b.grid is not None:
                ns = now + 0.1
                with b.lock: x,y,yaw = b.pos[0],b.pos[1],b.yaw
                sc = LaserScan(); sc.header.stamp=wstamp(0.05); sc.header.frame_id="laser_frame"
                sc.angle_min=-math.pi; sc.angle_max=math.pi
                sc.angle_increment=2.0*math.pi/360.0
                sc.range_min=0.2; sc.range_max=30.0
                sc.ranges = cast(x,y,yaw,b.grid)
                b.scan_pub.publish(sc)
        except Exception as ex:
            if not err:
                print("SENSOR LOOP ERROR: "+str(ex)); err = True
        time.sleep(0.005)

builtins._slam_node = b
builtins._slam_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
builtins._slam_thread = threading.Thread(target=sensor_loop, daemon=True)
builtins._slam_thread.start()
print("SLAM BRIDGE v17 ACTIVE - sliding collision, wall-clock dt, orient-aware, larger bounds")
