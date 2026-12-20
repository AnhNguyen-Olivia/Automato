#!/usr/bin/env python3
import time
import xml.etree.ElementTree as ET
import rospy
from sensor_msgs.msg import JointState

FALLBACK_ARM_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

def get_urdf_movable_joints():
    urdf_xml = rospy.get_param("/robot_description", "")
    if not urdf_xml:
        rospy.logwarn("/robot_description not found; using 6 arm joints only.")
        return list(FALLBACK_ARM_JOINTS)
    root = ET.fromstring(urdf_xml)
    joints = [
        j.attrib["name"]
        for j in root.findall("joint")
        if j.attrib.get("type") != "fixed" and "name" in j.attrib
    ]
    return joints if joints else list(FALLBACK_ARM_JOINTS)

class UnityJointRelay:
    def __init__(self):
        self.all_joint_names = get_urdf_movable_joints()
        self.latest_pos = {}
        self.last_pub_wall = 0.0

        self.pub = rospy.Publisher("/joint_states", JointState, queue_size=10)
        self.sub = rospy.Subscriber(
            "/unity_joint_states", JointState, self.on_unity_joints, queue_size=10
        )
        self.timer = rospy.Timer(rospy.Duration(0.1), self.keepalive)

        rospy.loginfo(
            "unity_joint_relay ready. Publishing %d joints to /joint_states: %s",
            len(self.all_joint_names),
            self.all_joint_names,
        )

    def publish_now(self):
        pos_map = self.latest_pos
        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        msg.name = self.all_joint_names
        msg.position = [pos_map.get(name, 0.0) for name in self.all_joint_names]
        self.pub.publish(msg)
        self.last_pub_wall = time.time()

    def on_unity_joints(self, msg):
        self.latest_pos = dict(zip(msg.name, msg.position))
        self.publish_now()

    def keepalive(self, _event):
        # Keep /joint_states fresh at 10 Hz when Unity is stopped or paused
        if time.time() - self.last_pub_wall >= 0.08:
            self.publish_now()

if __name__ == "__main__":
    rospy.init_node("unity_joint_relay")
    UnityJointRelay()
    rospy.spin()