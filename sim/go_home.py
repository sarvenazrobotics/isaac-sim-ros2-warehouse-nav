#!/usr/bin/env python3
"""Drive the robot back to the map origin and wait for completion."""
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

HOME_X, HOME_Y = 0.0, 0.0   # edit if your spawn is elsewhere

rclpy.init()
nav = BasicNavigator()
print("Waiting for Nav2...")
nav.waitUntilNav2Active(localizer='amcl')

goal = PoseStamped()
goal.header.frame_id = 'map'
goal.header.stamp = nav.get_clock().now().to_msg()
goal.pose.position.x = HOME_X
goal.pose.position.y = HOME_Y
goal.pose.orientation.w = 1.0

print("Driving home to (%.1f, %.1f)..." % (HOME_X, HOME_Y))
nav.goToPose(goal)

while not nav.isTaskComplete():
    fb = nav.getFeedback()
    if fb is not None:
        print("  remaining: %.2f m" % fb.distance_remaining, end='\r')
    time.sleep(0.3)
print()

result = nav.getResult()
if result == TaskResult.SUCCEEDED:
    print("✅ Home.")
else:
    print("❌ Failed to reach home: %d" % result)

nav.lifecycleShutdown()
rclpy.shutdown()
