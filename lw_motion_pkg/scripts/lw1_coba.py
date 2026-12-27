#!/usr/bin/env python3
"""Prototipe awal kontrol gerak drone otonom berbasis ROS 1 dan MAVROS.

Menjalankan urutan dasar secara prosedural:
koneksi FCU -> mode GUIDED -> arming -> takeoff -> 3 waypoint -> hover.
Untuk versi lengkap (OOP, yaw, velocity, dan failsafe landing), lihat lw1_final.py.
"""

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode

current_state = State()


def state_cb(msg):
    """Simpan status terbaru dari topic mavros/state."""
    global current_state
    current_state = msg


def main():
    rospy.init_node('drone_mission_node', anonymous=True)

    rospy.Subscriber("mavros/state", State, state_cb)
    local_pos_pub = rospy.Publisher(
        "mavros/setpoint_position/local", PoseStamped, queue_size=10
    )

    rospy.wait_for_service('mavros/set_mode')
    set_mode_client = rospy.ServiceProxy('mavros/set_mode', SetMode)

    rospy.wait_for_service('mavros/cmd/arming')
    arming_client = rospy.ServiceProxy('mavros/cmd/arming', CommandBool)

    rospy.wait_for_service('mavros/cmd/takeoff')
    takeoff_client = rospy.ServiceProxy('mavros/cmd/takeoff', CommandTOL)

    rate = rospy.Rate(20)

    # Tunggu koneksi ke FCU
    while not rospy.is_shutdown() and not current_state.connected:
        rate.sleep()

    # Ubah mode terbang ke GUIDED dan arming motor
    set_mode_client(custom_mode="GUIDED")

    while not rospy.is_shutdown() and not current_state.armed:
        arming_client(True)
        rate.sleep()

    # Takeoff ke ketinggian 5 meter
    takeoff_client(altitude=5)
    rospy.sleep(5)

    # Kirim 3 waypoint secara berurutan (100 publish @ 20 Hz = ~5 detik per titik)
    waypoint = PoseStamped()
    points = [
        [5, 0, 5],
        [5, 5, 5],
        [0, 5, 5],
    ]

    for p in points:
        for _ in range(100):
            waypoint.pose.position.x = p[0]
            waypoint.pose.position.y = p[1]
            waypoint.pose.position.z = p[2]
            local_pos_pub.publish(waypoint)
            rate.sleep()

    # Hover di titik terakhir
    while not rospy.is_shutdown():
        waypoint.pose.position.x = 0
        waypoint.pose.position.y = 5
        waypoint.pose.position.z = 5
        local_pos_pub.publish(waypoint)
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
