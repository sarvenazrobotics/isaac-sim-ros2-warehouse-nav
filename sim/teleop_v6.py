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

def _mat(n):
    m = Gf.Matrix4d()
    m.SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(n.yaw)))
    m.SetTranslate(Gf.Vec3d(n.pos[0], n.pos[1], n.pos[2]))
    return m

try:
    import omni.timeline
    omni.timeline.get_timeline_interface().stop()
    print("FORCED TIMELINE STOP")
except Exception as ex:
    print("timeline stop failed: " + str(ex))

class TeleopNode(Node):
    def __init__(self, ctx):
        super().__init__("sim_teleop", context=ctx)
        self.create_subscription(Twist, "/cmd_vel", self.cb, 10)
        self.vx = 0.0
        self.vyaw = 0.0
        self.stage = omni.usd.get_context().get_stage()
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
            x = UsdGeom.Xformable(self.robot)
            print("OPS: " + ", ".join(str(o.GetOpType()) for o in x.GetXformOps()))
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
        before = (node.pos[0], node.pos[1])
        node.yaw += node.vyaw * dt
        node.pos[0] += node.vx * math.cos(node.yaw) * dt
        node.pos[1] += node.vx * math.sin(node.yaw) * dt
        try:
            x = UsdGeom.Xformable(node.robot)
            ops = x.GetXformOps()
            if not ops:
                x.AddTransformOp().Set(_mat(node))
            else:
                ty = ops[0].GetOpType()
                if ty == UsdGeom.XformOp.TypeTransform:
                    ops[0].Set(_mat(node))
                elif ty == UsdGeom.XformOp.TypeTranslate:
                    ops[0].Set(Gf.Vec3d(node.pos[0], node.pos[1], node.pos[2]))
                    try:
                        rz = [o for o in ops if o.GetOpType() == UsdGeom.XformOp.TypeRotateZ]
                        if not rz:
                            rz = [x.AddRotateZOp()]
                        rz[0].Set(math.degrees(node.yaw))
                    except Exception:
                        pass
                else:
                    x.AddTransformOp().Set(_mat(node))
            if node.reports < 3:
                m2 = omni.usd.get_world_transform_matrix(node.robot)
                t2 = m2.ExtractTranslation()
                moved = abs(t2[0] - before[0]) > 0.0005 or abs(t2[1] - before[1]) > 0.0005
                print("EDIT " + ("LANDED " if moved else "NOT LANDING ") + str((round(t2[0], 2), round(t2[1], 2), round(t2[2], 2))))
                node.reports += 1
        except Exception as ex:
            if node.reports < 3:
                print("MOVE ERROR: " + str(ex))
                node.reports += 1

builtins._teleop_node = node
builtins._teleop_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
print("TELEOP BRAIN v6 ACTIVE")
