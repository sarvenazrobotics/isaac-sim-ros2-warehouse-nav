import os, math
os.environ.setdefault("ROS_DOMAIN_ID","42")
import omni.usd, omni.kit.app
from pxr import Sdf, UsdGeom
import rclpy
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan

rclpy.init()
node=rclpy.create_node("isaac_sim_bridge")
pub_clock=node.create_publisher(Clock,"/clock",10)
pub_odom=node.create_publisher(Odometry,"/odom",10)
pub_tf=node.create_publisher(TFMessage,"/tf",10)
pub_scan=node.create_publisher(LaserScan,"/scan",10)

stage=omni.usd.get_context().get_stage()

# Dynamically find the chassis and lidar under /World/Nova_Carter
def find_robot_prims():
    carter = stage.GetPrimAtPath("/World/Nova_Carter")
    if not carter: return None, None, None
    chassis = None
    lidar = None
    for p in carter.GetDescendants():
        name = p.GetName().lower()
        if not chassis and ("base_link" in name or "chassis" in name or "main_rigid_body" in name):
            chassis = p
        if not lidar and ("lidar" in name or "laser" in name):
            lidar = p
    return carter, chassis, lidar

carter, chassis_prim, lidar_prim = find_robot_prims()
print(f"[bridge] carter: {carter.GetPath() if carter else None}")
print(f"[bridge] chassis: {chassis_prim.GetPath() if chassis_prim else None}")
print(f"[bridge] lidar: {lidar_prim.GetPath() if lidar_prim else None}")

lidar_sensor = None
if lidar_prim:
    try:
        from isaacsim.sensors.physx import LidarRtx
        lidar_sensor = LidarRtx(prim_path=str(lidar_prim.GetPath()))
        print("[bridge] RTX lidar acquired")
    except Exception as e:
        print("[bridge] lidar unavailable:", e)

def read_ranges():
    if lidar_sensor is None: return None
    try:
        raw=None
        for m in ("get_raw_data","get_current_frame"):
            if hasattr(lidar_sensor,m): raw=getattr(lidar_sensor,m)(); break
        if raw is None: return None
        if isinstance(raw,tuple): r=raw[1]
        elif hasattr(raw,"ranges"): r=raw.ranges
        else: return None
        import numpy as np
        return [float(v) for v in np.asarray(r).reshape(-1)]
    except Exception:
        return None

sim_t=[0.0]; prev=[None]
def tf_msg(frame,child,x,y,z,qx,qy,qz,qw):
    t=TransformStamped()
    t.header.stamp=node.get_clock().now().to_msg()
    t.header.frame_id=frame; t.child_frame_id=child
    t.transform.translation.x=x; t.transform.translation.y=y; t.transform.translation.z=z
    t.transform.rotation.x=qx; t.transform.rotation.y=qy; t.transform.rotation.z=qz; t.transform.rotation.w=qw
    return t

def on_update(e):
    dt=e.payload["dt"]; sim_t[0]+=dt
    c=Clock(); c.clock.sec=int(sim_t[0]); c.clock.nanosec=int((sim_t[0]%1)*1e9); pub_clock.publish(c)
    
    target_prim = chassis_prim if chassis_prim else carter
    if not target_prim or not target_prim.IsValid(): return
    
    m=omni.usd.get_world_transform_matrix(target_prim)
    t=m.ExtractTranslation(); qq=m.ExtractQuat()
    w=qq.GetReal(); ix,iy,iz=qq.GetImaginary()
    yaw=math.atan2(2.0*(w*iz+ix*iy),1.0-2.0*(iy*iy+iz*iz))
    
    o=Odometry(); o.header.stamp=node.get_clock().now().to_msg()
    o.header.frame_id="odom"; o.child_frame_id="base_link"
    o.pose.pose.position.x=t[0]; o.pose.pose.position.y=t[1]; o.pose.pose.position.z=t[2]
    o.pose.pose.orientation.x=ix; o.pose.pose.orientation.y=iy; o.pose.pose.orientation.z=iz; o.pose.pose.orientation.w=w
    if prev[0] is not None:
        o.twist.twist.linear.x=(t[0]-prev[0][0])/max(dt,1e-4); o.twist.twist.linear.y=(t[1]-prev[0][1])/max(dt,1e-4)
        o.twist.twist.angular.z=(yaw-prev[0][2])/max(dt,1e-4)
    prev[0]=(t[0],t[1],yaw)
    pub_odom.publish(o)
    
    msg=TFMessage()
    msg.transforms.append(tf_msg("odom","base_link",t[0],t[1],t[2],ix,iy,iz,w))
    msg.transforms.append(tf_msg("base_link","laser_frame",0.0,0.0,0.35,0.0,0.0,0.0,1.0))
    pub_tf.publish(msg)
    
    rr=read_ranges()
    if rr:
        s=LaserScan(); s.header.stamp=node.get_clock().now().to_msg(); s.header.frame_id="laser_frame"
        n=len(rr); s.angle_min=-math.pi; s.angle_max=math.pi; s.angle_increment=2*math.pi/max(n,1)
        s.time_increment=0.0; s.scan_time=dt; s.range_min=0.2; s.range_max=30.0
        s.ranges=[(v if 0.2<=v<=30.0 else 31.0) for v in rr]
        pub_scan.publish(s)
    rclpy.spin_once(node,timeout_sec=0.0)

try:
    omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
    print("[bridge] publishing /clock /odom /tf /scan on domain 42")
except Exception as ex:
    print("[bridge] update hook failed:",ex)
