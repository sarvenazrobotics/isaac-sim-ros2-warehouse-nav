import csv, math, time, rclpy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

PICKUP, DELIVERY, HOME = (-3.0, 1.0, 1.57), (4.0, -1.0, -1.57), (0.0, 0.0, 0.0)  # refine from RViz/Foxglove

def pose(nav, x, y, yaw):
    p = PoseStamped(); p.header.frame_id = "map"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p

def main():
    rclpy.init(); nav = BasicNavigator("logistics_mission")
    cargo = nav.create_publisher(String, "/cargo/cmd", 10)
    nav.waitUntilNav2Active()
    rows = []
    for run in range(5):
        for leg, (x, y, yaw), load in [("pickup", PICKUP, True), ("delivery", DELIVERY, False),
                                       ("home", HOME, None)]:
            t0 = time.time(); rec = 0
            nav.goToPose(pose(nav, x, y, yaw))
            while not nav.isTaskComplete():
                fb = nav.getFeedback()
                if fb: rec = fb.number_of_recoveries
            ok = nav.getResult() == TaskResult.SUCCEEDED
            rows.append([run, leg, round(time.time() - t0, 1), rec, ok])
            if load is not None:
                time.sleep(2.0)
                cargo.publish(String(data="attach" if load else "detach"))
            if not ok: break
    with open("/ws/src/warehouse_logistics/results/missions.csv", "w") as f:
        csv.writer(f).writerows([["run", "leg", "sec", "recoveries", "success"], *rows])
    nav.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
