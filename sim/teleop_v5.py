import math
import time
import builtins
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
        self.stage = omni.usd.get_context().get_stage()
        cands = [p for p in self.stage.Traverse() if "carter" in p.GetName().lower()]
        self.robot = max(cands, key=lambda p: prim_size(p)) if cands else None
        if self.robot is None:
            print("ERROR: no Carter prim found")
            self.pos = [0.0, 0.0, 0.0]
        else:
            print("FOUND ROBOT: " + str(self.robot.GetPath()))
            m = omni.usd.get_world_transform_matrix(self.robot)
            t = m.ExtractTranslation()
            self.pos = [t[0], t[1], t[2]]
        self.yaw = 0.0
        self.verified = False
        self.errs = 0

    def cb(self, msg):
        print("CMD vx=" + str(round(msg.linear.x, 2)) + " vyaw=" + str(round(msg.angular.z, 2)))
        self.vx = msg.linear.x
        self.vyaw = msg.angular.z

try:
    import omni.timeline
    print("TIMELINE PLAYING: " + str(omni.timeline.get_timeline_interface().is_playing()))
except Exception:
    print("TIMELINE STATE: unknown")

ctx = rclpy.context.Context()
rclpy.init(context=ctx, domain_id=42)
node = TeleopNode(ctx)

_frames = [0]
_last = [time.monotonic()]
def on_update(e):
    _frames[0] += 1
    now = time.monotonic()
    dt = min(max(now - _last[0], 0.0), 0.1)   # wall-clock dt: never zero, never huge
    _last[0] = now
    if _frames[0] % 300 == 0:
        print("TICK " + str(_frames[0]))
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
            if not node.verified:
                m2 = omni.usd.get_world_transform_matrix(node.robot)
                print("MOVED TO: " + str(m2.ExtractTranslation()))
                node.verified = True
        except Exception as ex:
            if node.errs < 3:
                print("MOVE ERROR: " + str(ex))
                node.errs += 1

builtins._teleop_node = node
builtins._teleop_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
print("TELEOP BRAIN v5 ACTIVE")
