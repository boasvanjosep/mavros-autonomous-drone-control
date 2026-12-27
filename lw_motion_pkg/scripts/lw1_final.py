#!/usr/bin/env python3
"""Node utama misi kontrol gerak drone otonom berbasis ROS 1 dan MAVROS.

Menggunakan pendekatan OOP (MAVROSNode) dengan:
- navigasi waypoint berbasis posisi & kontrol yaw (Euclidean distance feedback),
- pergerakan berbasis kecepatan linear (Twist),
- parameter ROS (~takeoff_altitude, ~waypoint_distance),
- failsafe auto-landing saat node dihentikan.
"""

import math

import rospy
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from tf.transformations import quaternion_from_euler


class MAVROSNode:
    """Mengelola koneksi MAVROS, eksekusi misi, dan failsafe pendaratan."""

    def __init__(self):
        self.target_alt = rospy.get_param('~takeoff_altitude', 5.0)
        self.wp_dist = rospy.get_param('~waypoint_distance', 5.0)

        self.current_state = State()
        self.current_pose = PoseStamped()

        self.state_sub = rospy.Subscriber("mavros/state", State, self.state_cb)
        self.pose_sub = rospy.Subscriber(
            "mavros/local_position/pose", PoseStamped, self.pose_cb
        )
        self.local_pos_pub = rospy.Publisher(
            "mavros/setpoint_position/local", PoseStamped, queue_size=10
        )
        self.vel_pub = rospy.Publisher(
            "mavros/setpoint_velocity/cmd_vel_unstamped", Twist, queue_size=10
        )

        self.set_mode_client = rospy.ServiceProxy('mavros/set_mode', SetMode)
        self.arming_client = rospy.ServiceProxy('mavros/cmd/arming', CommandBool)
        self.land_client = rospy.ServiceProxy('mavros/cmd/land', CommandTOL)

        rospy.on_shutdown(self.shutdown_handler)

    def state_cb(self, msg):
        """Simpan status terbaru dari FCU."""
        self.current_state = msg

    def pose_cb(self, msg):
        """Simpan posisi lokal terbaru drone sebagai data feedback."""
        self.current_pose = msg

    def shutdown_handler(self):
        """Failsafe: perintahkan pendaratan otomatis saat node dihentikan."""
        rospy.logwarn("EMERGENCY SHUTDOWN: Landing...")
        try:
            self.land_client(
                altitude=0, latitude=0, longitude=0, min_pitch=0, yaw=0
            )
        except rospy.ServiceException as e:
            rospy.logerr("Landing gagal: %s", e)

    def reach_position(self, x, y, z, yaw_deg, tolerance=0.3):
        """Gerakkan drone ke koordinat (x, y, z) dengan orientasi yaw (derajat)."""
        waypoint = PoseStamped()
        waypoint.pose.position.x = x
        waypoint.pose.position.y = y
        waypoint.pose.position.z = z

        q = quaternion_from_euler(0, 0, math.radians(yaw_deg))
        waypoint.pose.orientation.x = q[0]
        waypoint.pose.orientation.y = q[1]
        waypoint.pose.orientation.z = q[2]
        waypoint.pose.orientation.w = q[3]

        rate = rospy.Rate(20)
        rospy.loginfo(f"TARGET WP: x={x}, y={y}, z={z}, yaw={yaw_deg}")

        while not rospy.is_shutdown():
            dx = x - self.current_pose.pose.position.x
            dy = y - self.current_pose.pose.position.y
            dz = z - self.current_pose.pose.position.z
            distance = math.sqrt(dx**2 + dy**2 + dz**2)

            if distance < tolerance:
                rospy.loginfo("Waypoint tercapai")
                break

            self.local_pos_pub.publish(waypoint)
            rate.sleep()

    def velocity_move(self, vx, vy, vz, time_sec):
        """Gerakkan drone dengan kecepatan linear (m/s) selama durasi tertentu."""
        rospy.loginfo(f"VELOCITY MOVE: vx={vx}, vy={vy}, vz={vz} selama {time_sec}s")
        vel = Twist()
        vel.linear.x = vx
        vel.linear.y = vy
        vel.linear.z = vz

        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        while (rospy.Time.now() - start_time).to_sec() < time_sec:
            self.vel_pub.publish(vel)
            rate.sleep()

        # Kirim kecepatan nol untuk menghentikan pergerakan
        self.vel_pub.publish(Twist())

    def run(self):
        """Jalankan urutan penuh misi otonom."""
        rate = rospy.Rate(20)

        while not rospy.is_shutdown() and not self.current_state.connected:
            rate.sleep()
        rospy.loginfo("FCU Connected")

        self.set_mode_client(custom_mode="GUIDED")

        while not rospy.is_shutdown() and not self.current_state.armed:
            self.arming_client(True)
            rate.sleep()
        rospy.loginfo("Armed")

        takeoff_srv = rospy.ServiceProxy('mavros/cmd/takeoff', CommandTOL)
        takeoff_srv(altitude=self.target_alt)
        rospy.sleep(5)

        # 3 waypoint berbeda dengan variasi sudut yaw
        self.reach_position(self.wp_dist, 0, self.target_alt, 0)
        self.reach_position(self.wp_dist, self.wp_dist, self.target_alt, 90)
        self.reach_position(0, self.wp_dist, self.target_alt, 180)

        # Misi berbasis kecepatan
        self.velocity_move(-0.5, -0.5, 0.1, 4)

        # Hover di posisi akhir
        rospy.loginfo("Misi Selesai: Hovering")
        final_x = self.current_pose.pose.position.x
        final_y = self.current_pose.pose.position.y
        final_z = self.current_pose.pose.position.z
        self.reach_position(final_x, final_y, final_z, 0)

        rospy.spin()


if __name__ == "__main__":
    rospy.init_node('mission_node')
    try:
        node = MAVROSNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
