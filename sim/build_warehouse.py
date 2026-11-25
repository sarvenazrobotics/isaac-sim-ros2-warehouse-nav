import math
import omni.usd, omni.kit.app
from pxr import UsdGeom, Gf, Sdf
stage = omni.usd.get_context().get_stage()

def cube(path,x,y,z,sx,sy,sz,color):
    p=UsdGeom.Cube.Define(stage,Sdf.Path(path))
    UsdGeom.XformCommonAPI(p).SetTranslate(Gf.Vec3d(x,y,z))
    UsdGeom.XformCommonAPI(p).SetScale(Gf.Vec3f(sx,sy,sz))
    p.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])
    return p

RACK=(0.72,0.45,0.18); STEEL=(0.25,0.28,0.32); BOX=(0.62,0.48,0.30)
# two rack rows (x=+-3), 4 bays each, 3 shelf levels + cargo boxes
for side,x in (("L",-3.0),("R",3.0)):
    for bay in range(4):
        y=-3.0+bay*2.0
        base=f"/World/Warehouse/rack_{side}_{bay}"
        for dx in (-0.6,0.6):
            for dy in (-0.4,0.4):
                cube(base+f"/post_{dx}_{dy}",x+dx,y+dy,1.0,0.06,0.06,2.0,STEEL)
        for lvl,z in enumerate((0.3,0.9,1.5)):
            cube(base+f"/shelf_{lvl}",x,y,z,1.3,0.9,0.05,RACK)
            for b in range(3):
                cube(base+f"/box_{lvl}_{b}",x-0.4+b*0.4,y,z+0.2,0.32,0.32,0.32,BOX)
# aisle tape + work zones
cube("/World/Warehouse/aisle_0",0,0,0.005,6.0,0.08,0.002,(0.0,0.7,0.2))
cube("/World/Warehouse/pickup_zone",-2,2,0.005,1.0,1.0,0.002,(0.9,0.75,0.0))
cube("/World/Warehouse/delivery_zone",2,-2,0.005,1.0,1.0,0.002,(0.9,0.75,0.0))
cube("/World/Warehouse/conveyor",0,-3.5,0.1,6.0,0.5,0.2,(0.05,0.05,0.05))
# moving pallet + cargo box
cube("/World/Props/pallet_dynamic",0,0,0.075,1.0,0.8,0.15,(0.5,0.35,0.2))
cube("/World/Props/box_01",-2,2,0.15,0.4,0.3,0.3,BOX)

robot_path=next((p.GetPath() for p in stage.Traverse() if "carter" in p.GetName().lower()),None)
print("robot prim:",robot_path)

attached={"on":False}
try:
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    cargo_node=rclpy.create_node("cargo_manager")
    cargo_node.create_subscription(String,"/cargo/cmd",
        lambda m: attached.update(on=(m.data=="attach")),10)
except ImportError:
    cargo_node=None
    print("rclpy unavailable: use attach()/detach() manually")
def attach(): attached["on"]=True
def detach(): attached["on"]=False

t=[0.0]
def on_update(e):
    t[0]+=e.payload["dt"]
    UsdGeom.XformCommonAPI(stage.GetPrimAtPath("/World/Props/pallet_dynamic")).SetTranslate(
        Gf.Vec3d(0.0,2.5*math.sin(2*math.pi*t[0]/20.0),0.075))
    if attached["on"] and robot_path:
        pos=omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(robot_path)).ExtractTranslation()
        UsdGeom.XformCommonAPI(stage.GetPrimAtPath("/World/Props/box_01")).SetTranslate(
            Gf.Vec3d(pos[0],pos[1],pos[2]+0.45))
    if cargo_node: rclpy.spin_once(cargo_node,timeout_sec=0.0)
sub=omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
print("warehouse generated: 8 rack bays, 3 levels, aisle tape, zones, conveyor, moving pallet")
