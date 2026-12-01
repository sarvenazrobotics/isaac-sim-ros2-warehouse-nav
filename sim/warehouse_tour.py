#!/usr/bin/env python3
"""Warehouse navigation tour — spread-out perimeter loop."""
import math
import time
import sys
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(navigator, x, y, yaw_z=0.0, yaw_w=1.0):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = navigator.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.position.z = 0.0
    p.pose.orientation.z = float(yaw_z)
    p.pose.orientation.w = float(yaw_w)
    return p


# ─── EDIT YOUR WAYPOINTS HERE ─────────────────────────────────────────────
# (x, y, yaw_z, yaw_w); yaw_z=0,yaw_w=1 → facing +x
# PERIMETER LOOP ~10m x 10m — shrink by 0.7x if a point fails on your map
WAYPOINTS = [
    ( 3.6,  0.0, 0.0, 1.0),   # 1  East (was 6.0)
    ( 3.6,  3.6, 0.0, 1.0),   # 2  NE (was 6,6)
    ( 0.0,  4.8, 0.0, 1.0),   # 3  North (was 0,8)
    (-3.6,  3.6, 0.0, 1.0),   # 4  NW (was -6,6)
    (-4.8,  0.0, 0.0, 1.0),   # 5  West (was -8,0)
    (-3.6, -3.6, 0.0, 1.0),   # 6  SW (was -6,-6)
    ( 0.0, -3.6, 0.0, 1.0),   # 7  South (was 0,-6)
    ( 0.0,  0.0, 0.0, 1.0),   # 8  Home
]
# ──────────────────────────────────────────────────────────────────────────

PAUSE_BETWEEN = 0.5
FEEDBACK_INTERVAL = 1.0


def print_route_summary():
    total = 0.0
    prev = None
    print("Tour route (%d waypoints):" % len(WAYPOINTS))
    for i, (x, y, _, _) in enumerate(WAYPOINTS, start=1):
        seg = 0.0 if prev is None else math.hypot(x - prev[0], y - prev[1])
        total += seg
        print("  %d. (%+5.2f, %+5.2f)   segment: %5.2f m" % (i, x, y, seg))
        prev = (x, y)
    print("  Total path length: %.2f m" % total)
    print("  Estimated time at 0.5 m/s: ~%.0f s" % (total / 0.5))
    print("")


def main():
    rclpy.init()
    navigator = BasicNavigator()

    print_route_summary()

    print("Waiting for Nav2 to become active...")
    navigator.waitUntilNav2Active(localizer='amcl')
    print("Nav2 is active. Starting tour.\n")

    tour_start = time.time()
    total_dist = 0.0
    for i, (x, y, qz, qw) in enumerate(WAYPOINTS, start=1):
        print("=" * 60)
        print("  Waypoint %d/%d -> (%+.2f, %+.2f)" % (i, len(WAYPOINTS), x, y))
        print("=" * 60)

        pose = make_pose(navigator, x, y, qz, qw)
        navigator.goToPose(pose)

        last_fb = 0.0
        last_remaining = None
        while not navigator.isTaskComplete():
            fb = navigator.getFeedback()
            now = time.time()
            if fb is not None and now - last_fb >= FEEDBACK_INTERVAL:
                last_fb = now
                last_remaining = fb.distance_remaining
                try:
                    print("  remaining: %.2f m  |  recoveries: %d  |  time: %.1f s"
                          % (fb.distance_remaining,
                             fb.number_of_recoveries,
                             fb.navigation_time.sec + fb.navigation_time.nanosec / 1e9))
                except AttributeError:
                    pass
            time.sleep(0.2)

        result = navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            print("  OK  Waypoint %d reached\n" % i)
        elif result == TaskResult.CANCELED:
            print("  CANCELED Waypoint %d\n" % i)
            break
        elif result == TaskResult.FAILED:
            print("  FAILED Waypoint %d -- aborting tour\n" % i)
            print("  HINT: shrink this waypoint 30-50% toward (0,0) and re-run")
            break
        else:
            print("  Unknown result %d\n" % result)
            break

        time.sleep(PAUSE_BETWEEN)

    tour_time = time.time() - tour_start
    print("=" * 60)
    print("  Tour complete in %.1f seconds" % tour_time)
    print("=" * 60)

    navigator.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrupted.")
        sys.exit(0)
