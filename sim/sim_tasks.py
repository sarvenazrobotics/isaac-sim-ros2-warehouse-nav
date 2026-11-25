# Run inside Isaac Sim Script Editor (streamed UI), then press Play.
import math
import omni.usd, omni.kit.app
from pxr import UsdGeom, Gf, Sdf
stage = omni.usd.get_context().get_stage()

def cube(path, x, y, z, sx, sy, sz, color):
    p = UsdGeom.Cube.Define(stage, Sdf.Path(path))
    UsdGeom.XformCommonAPI(p).SetTranslate(Gf.Vec3d(x, y, z))
    UsdGeom.XformCommonAPI(p).SetScale(Gf.Vec3f(sx, sy, sz))
    p.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])

for i, y in enumerate([2.0, -2.0]):
    cube(f"/World/Markings/aisle_{i}", 0, y, 0.005, 20.0, 0.08, 0.002, (0.0, 0.7, 0.2))
cube("/World/Markings/pickup_zone", -3, 1, 0.005, 1.2, 1.2, 0.002, (0.9, 0.75, 0.0))
cube("/World/Markings/delivery_zone", 4, -1, 0.005, 1.2, 1.2, 0.002, (0.9, 0.75, 0.0))
cube("/World/Props/box_01", -3, 1, 0.15, 0.4, 0.3, 0.3, (0.72, 0.55, 0.35))
cube("/World/Props/pallet_dynamic", 1, 0, 0.075, 1.2, 0.8, 0.15, (0.5, 0.35, 0.2))

robot_path = next((p.GetPath() for p in stage.Traverse() if "carter" in p.GetName().lower()), None)
print("robot prim:", robot_path)

attached = {"on": False}
try:
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    cargo_node = rclpy.create_node("cargo_manager")
    cargo_node.create_subscription(String, "/cargo/cmd",
        lambda m: attached.update(on=(m.data == "attach")), 10)
except ImportError:
    cargo_node = None
    print("rclpy unavailable here: call attach()/detach() manually")

def attach(): attached["on"] = True
def detach(): attached["on"] = False

t = [0.0]
def on_update(e):
    t[0] += e.payload["dt"]
    UsdGeom.XformCommonAPI(stage.GetPrimAtPath("/World/Props/pallet_dynamic")).SetTranslate(
        Gf.Vec3d(1.0, 2.5 * math.sin(2 * math.pi * t[0] / 20.0), 0.075))
    if attached["on"] and robot_path:
        pos = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(robot_path)).ExtractTranslation()
        UsdGeom.XformCommonAPI(stage.GetPrimAtPath("/World/Props/box_01")).SetTranslate(
            Gf.Vec3d(pos[0], pos[1], pos[2] + 0.45))
    if cargo_node: rclpy.spin_once(cargo_node, timeout_sec=0.0)

sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
