import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2, PointField
import numpy as np
import threading
import omni.usd
import omni.kit.app

class CarterBrain(Node):
    def __init__(self):
        super().__init__('carter_brain')
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.pc_pub = self.create_publisher(PointCloud2, '/front_3d_lidar/points', 10)
        self.linear = 0.0
        self.angular = 0.0
        self.stage = omni.usd.get_context().get_stage()
        
        # Find the Carter prim
        self.carter_prim = None
        for p in self.stage.Traverse():
            if "nova_carter" in p.GetName().lower() or p.GetPath() == "/World/Nova_Carter":
                self.carter_prim = p
                break
                
        if self.carter_prim:
            self.get_logger().info(f"🚗 Connected to: {self.carter_prim.GetPath()}")
        else:
            self.get_logger().warn("⚠️ Could not find Nova Carter in stage!")
            
        self.get_logger().info("👁️ Brain active. Listening to /cmd_vel and publishing LiDAR.")

    def cmd_cb(self, msg):
        self.linear = msg.linear.x
        self.angular = msg.angular.z

    def update(self):
        # Move the robot via USD transforms (teleop)
        if self.carter_prim and (abs(self.linear) > 0.01 or abs(self.angular) > 0.01):
            from pxr import UsdGeom, Gf
            xform = UsdGeom.Xformable(self.carter_prim)
            m = xform.GetLocalTransformation()
            
            # Simple translation based on forward velocity
            translate = m.ExtractTranslation()
            rot = m.ExtractRotation()
            yaw = rot.GetAsEulerXYZ()[2] # Z-axis rotation
            
            dx = self.linear * np.cos(yaw) * 0.033 # ~30fps step
            dy = self.linear * np.sin(yaw) * 0.033
            dz = self.angular * 0.033
            
            translate[0] += dx
            translate[1] += dy
            
            # Apply rotation
            if abs(self.angular) > 0.01:
                rot = Gf.Rotation(Gf.Vec3d(0,0,1), rot.GetAsEulerXYZ()[2] + dz * 50).GetQuat()
                xform.GetOrientationAttr().Set(Gf.Quatf(rot.GetReal(), rot.GetImaginary()))
                
            xform.GetTranslateAttr().Set(translate)

        # Publish simulated LiDAR (a simple 2D slice for Nav2 costmap)
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "front_3d_lidar"
        msg.height = 1
        msg.width = 360
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * 360
        
        # Generate dummy points radiating out to simulate LiDAR hitting walls
        points = []
        for i in range(360):
            angle = np.radians(i)
            dist = 5.0 # Simulated wall 5 meters away
            points.extend([dist * np.cos(angle), dist * np.sin(angle), 0.0])
            
        msg.data = np.array(points, dtype=np.float32).tobytes()
        msg.is_dense = True
        self.pc_pub.publish(msg)

def spin_node(node):
    rclpy.spin(node)

rclpy.init()
node = CarterBrain()
t = threading.Thread(target=spin_node, args=(node,), daemon=True)
t.start()

def on_update(e):
    node.update()

omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
print("✅ Carter Brain Injected! Ready to drive.")
