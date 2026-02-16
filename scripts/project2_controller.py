#!/usr/bin/env python
# -*- coding: utf-8 -*-

import math
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion


# -----------------------------
# Global odom state
# -----------------------------
odom_ready = False
cur_x = 0.0
cur_y = 0.0
cur_yaw = 0.0


def odom_cb(msg):
    global odom_ready, cur_x, cur_y, cur_yaw

    cur_x = msg.pose.pose.position.x
    cur_y = msg.pose.pose.position.y

    q = msg.pose.pose.orientation
    (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
    cur_yaw = yaw

    odom_ready = True


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


# -----------------------------
# Motion helpers
# -----------------------------
def publish_twist(pub, vx=0.0, vy=0.0, wz=0.0):
    msg = Twist()
    msg.linear.x = vx
    msg.linear.y = vy
    msg.angular.z = wz
    pub.publish(msg)


def run_for_seconds(pub, seconds, vx=0.0, vy=0.0, wz=0.0, hz=20):
    rate = rospy.Rate(hz)
    start = rospy.Time.now().to_sec()

    while not rospy.is_shutdown():
        if rospy.Time.now().to_sec() - start >= seconds:
            break
        publish_twist(pub, vx, vy, wz)
        rate.sleep()

    publish_twist(pub, 0.0, 0.0, 0.0)


# -----------------------------
# Step 5 (advanced, odom-based)
# -----------------------------
def step5_return_with_turn(pub, target_y=0.0, target_yaw=0.0):
    vy_speed = 0.2      # lateral speed
    k_yaw = 0.6          # yaw proportional gain
    max_w = 0.4          # max angular speed

    rate = rospy.Rate(30)

    while not rospy.is_shutdown():
        y_err = cur_y - target_y
        yaw_err = normalize_angle(target_yaw - cur_yaw)

        if abs(y_err) < 0.05 and abs(yaw_err) < 0.10:
            break

        vy = -vy_speed if y_err > 0 else 0.0

        wz = k_yaw * yaw_err
        if wz > max_w:
            wz = max_w
        if wz < -max_w:
            wz = -max_w

        publish_twist(pub, vx=0.0, vy=vy, wz=wz)
        rate.sleep()

    publish_twist(pub, 0.0, 0.0, 0.0)


# -----------------------------
# Final correction to (0,0,0)
# -----------------------------
def final_pose_correction(pub, target_x=0.0, target_y=0.0, target_yaw=0.0):
    k_xy = 0.25
    k_yaw = 1.0
    max_v = 0.20
    max_w = 0.8

    rate = rospy.Rate(30)

    while not rospy.is_shutdown():
        x_err = target_x - cur_x
        y_err = target_y - cur_y
        yaw_err = normalize_angle(target_yaw - cur_yaw)

        if abs(x_err) < 0.05 and abs(y_err) < 0.05 and abs(yaw_err) < 0.10:
            break

        vx = k_xy * x_err
        vy = k_xy * y_err
        wz = k_yaw * yaw_err

        if vx > max_v:
            vx = max_v
        if vx < -max_v:
            vx = -max_v

        if vy > max_v:
            vy = max_v
        if vy < -max_v:
            vy = -max_v

        if wz > max_w:
            wz = max_w
        if wz < -max_w:
            wz = -max_w

        publish_twist(pub, vx=vx, vy=vy, wz=wz)
        rate.sleep()

    publish_twist(pub, 0.0, 0.0, 0.0)


# -----------------------------
# Main
# -----------------------------
def main():
    rospy.init_node("project2_controller")

    pub = rospy.Publisher("/jetauto_controller/cmd_vel", Twist, queue_size=10)
    rospy.Subscriber("/odom", Odometry, odom_cb)

    while not odom_ready and not rospy.is_shutdown():
        rospy.sleep(0.05)

    rospy.sleep(0.5)

    raw_input("Press Enter to start ...")

    v = 0.20
    side = 0.20
    w = 0.50

    t_1m = 1.0 / v
    t_turn_90 = (math.pi / 2.0) / w

    loops = 2
    for i in range(loops):
        if rospy.is_shutdown():
            break

        rospy.loginfo("Square %d / %d", i + 1, loops)

        # Step 1: forward
        run_for_seconds(pub, t_1m, vx=v)

        # Step 2: left
        run_for_seconds(pub, t_1m, vy=side)

        # Step 3: rotate clockwise
        run_for_seconds(pub, t_turn_90, wz=-w)

        # Step 4: right
        run_for_seconds(pub, t_1m, vy=-side)

        # Step 5: return + rotate together (ADVANCED)
        step5_return_with_turn(pub, target_y=0.0, target_yaw=0.0)

        rospy.sleep(1.0)

    # Final correction to close the loop near (0,0,0)
    #final_pose_correction(pub, target_x=0.0, target_y=0.0, target_yaw=0.0)

    publish_twist(pub, 0.0, 0.0, 0.0)
    rospy.loginfo("Done. Robot stopped.")


if __name__ == "__main__":
    main()

