import math
import rclpy
import rclpy.context
from rclpy.node import Node
from geometry_msgs.msg import Twist
import omni.usd
import omni.kit.app
from pxr import UsdGeom, Gf

def prim_size(p):
    n = 0
    for c in p.GetChildren():
        n += 1 + prim_size(c)
    return n

class TeleopNode(Node):
    def __init__(self, ctx):
        super().__init__("sim_teleop", context=ctx)
        self.create_subscription(Twist, "/cmd_vel", self.cb, 10)
        self.vx = 0.0
        self.vyaw = 0.0
        self.seen = False
        self.stage = omni.usd.get_context().get_stage()
        cands = [p for p in self.stage.Traverse() if "carter" in p.GetName().lower()]
        print("CANDIDATES: " + ", ".join(str(c.GetPath()) for c in cands))
        self.robot = None
        if cands:
            for p in cands:
                print("SIZE " + str(p.GetPath()) + " = " + str(prim_size(p)))
            self.robot = max(cands, key=lambda p: prim_size(p))
        if self.robot is None:
            print("ERROR: no Carter prim found")
            self.pos = [0.0, 0.0, 0.0]
        else:
            print("FOUND ROBOT: " + str(self.robot.GetPath()))
            m = omni.usd.get_world_transform_matrix(self.robot)
            t = m.ExtractTranslation()
            self.pos = [t[0], t[1], t[2]]
        self.yaw = 0.0

    def cb(self, msg):
        if not self.seen:
            print("RECEIVED /cmd_vel on domain 42 - connected!")
            self.seen = True
        self.vx = msg.linear.x
        self.vyaw = msg.angular.z

ctx = rclpy.context.Context()
rclpy.init(context=ctx, domain_id=42)
node = TeleopNode(ctx)

def on_update(e):
    try:
        dt = float(e.payload["dt"])
    except Exception:
        dt = 1.0 / 60.0
    rclpy.spin_once(node, timeout_sec=0.0)
    if node.robot is None:
        return
    if abs(node.vx) > 0.001 or abs(node.vyaw) > 0.001:
        node.yaw += node.vyaw * dt
        node.pos[0] += node.vx * math.cos(node.yaw) * dt
        node.pos[1] += node.vx * math.sin(node.yaw) * dt
        try:
            xapi = UsdGeom.XformCommonAPI(node.robot)
            xapi.SetTranslate(Gf.Vec3d(node.pos[0], node.pos[1], node.pos[2]))
            xapi.SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(node.yaw)))
        except Exception as ex:
            print("MOVE ERROR: " + str(ex))

omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
print("TELEOP BRAIN ACTIVE - drive with i/j/l/, space to stop")
