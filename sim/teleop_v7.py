import math
import time
import builtins
import rclpy
import rclpy.context
from rclpy.node import Node
from geometry_msgs.msg import Twist
import omni.usd
import omni.kit.app
from pxr import UsdGeom, Gf, Sdf

def prim_size(p):
    n = 0
    for c in p.GetChildren():
        n += 1 + prim_size(c)
    return n

try:
    import omni.timeline
    omni.timeline.get_timeline_interface().stop()
    print("FORCED TIMELINE STOP")
except Exception:
    pass

class TeleopNode(Node):
    def __init__(self, ctx):
        super().__init__("sim_teleop", context=ctx)
        self.create_subscription(Twist, "/cmd_vel", self.cb, 10)
        self.vx = 0.0
        self.vyaw = 0.0
        self.stage = omni.usd.get_context().get_stage()
        
        # Remove empty boot prim if it exists
        try:
            wp = self.stage.GetPrimAtPath("/World/Nova_Carter")
            if wp and wp.IsValid() and prim_size(wp) == 0:
                self.stage.RemovePrim(wp.GetPath())
                print("REMOVED empty /World/Nova_Carter")
        except Exception:
            pass
            
        cands = [p for p in self.stage.Traverse() if "carter" in p.GetName().lower()]
        self.robot = max(cands, key=prim_size) if cands else None
        if self.robot is None:
            print("ERROR: no Carter")
            self.pos = [0.0, 0.0, 0.0]
        else:
            print("FOUND ROBOT: " + str(self.robot.GetPath()))
            m = omni.usd.get_world_transform_matrix(self.robot)
            t = m.ExtractTranslation()
            self.pos = [t[0], t[1], t[2]]
        self.yaw = 0.0
        self.reports = 0

    def cb(self, msg):
        print("CMD vx=" + str(round(msg.linear.x, 2)) + " vyaw=" + str(round(msg.angular.z, 2)))
        self.vx = msg.linear.x
        self.vyaw = msg.angular.z

ctx = rclpy.context.Context()
rclpy.init(context=ctx, domain_id=42)
node = TeleopNode(ctx)

_frames = [0]
_last = [time.monotonic()]
def on_update(e):
    _frames[0] += 1
    now = time.monotonic()
    dt = min(max(now - _last[0], 0.0), 0.1)
    _last[0] = now
    rclpy.spin_once(node, timeout_sec=0.0)
    if node.robot is None:
        return
    if abs(node.vx) > 0.001 or abs(node.vyaw) > 0.001:
        node.yaw += node.vyaw * dt
        node.pos[0] += node.vx * math.cos(node.yaw) * dt
        node.pos[1] += node.vx * math.sin(node.yaw) * dt
        
        # DIRECT USD ATTRIBUTE MANIPULATION (Bypasses Xformable wrappers)
        p = node.robot
        t_attr = p.GetAttribute("xformOp:translate")
        if not t_attr: t_attr = p.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3)
        t_attr.Set(Gf.Vec3d(node.pos[0], node.pos[1], node.pos[2]))

        rz_attr = p.GetAttribute("xformOp:rotateZ")
        if not rz_attr: rz_attr = p.CreateAttribute("xformOp:rotateZ", Sdf.ValueTypeNames.Double)
        rz_attr.Set(math.degrees(node.yaw))

        order_attr = p.GetAttribute("xformOpOrder")
        if not order_attr: order_attr = p.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray)
        order_attr.Set(["xformOp:translate", "xformOp:rotateZ"])
        
        if node.reports < 3:
            m2 = omni.usd.get_world_transform_matrix(p)
            print("EDIT LANDED: " + str(m2.ExtractTranslation()))
            node.reports += 1

builtins._teleop_node = node
builtins._teleop_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
print("TELEOP BRAIN v7 ACTIVE (Direct SDF attributes)")
