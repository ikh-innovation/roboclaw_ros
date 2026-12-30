#!/usr/bin/env python
"""Fake roboclaw driver, for running without the device. Deck commands always succeed.

Usage: rosrun roboclaw_ros fake_roboclaw.py __ns:=/aristos
"""
import rospy
from actionlib import SimpleActionClient, SimpleActionServer
from ikh_ros_msgs.msg import FloatStamped
from ikh_ros_msgs.msg import MovePrismaticAction, MovePrismaticGoal, MovePrismaticResult
from std_msgs.msg import String
from std_srvs.srv import SetBool

DECK_STATES = {"undefined": -1, "down": 0, "up": 1}


class FakeRoboclaw:
    def __init__(self):
        self._deck_pub = rospy.Publisher("deck/state", String, queue_size=10, latch=True)
        self._status_pub = rospy.Publisher("prismatic/status", String, queue_size=5)
        self._temp_pub = rospy.Publisher("prismatic/temperature", FloatStamped, queue_size=5)
        self._set_deck_state("undefined")

        self._server = SimpleActionServer("move_prismatic_action", MovePrismaticAction,
                                          execute_cb=self._action_cb, auto_start=False)
        self._server.start()
        # Kept open: a new client per call can send its goal before mower_bt has connected to it
        self._client = SimpleActionClient("move_prismatic_action", MovePrismaticAction)
        self._service = rospy.Service("deck/control", SetBool, self._service_cb)
        self._timer = rospy.Timer(rospy.Duration(0.2), self._publish_cb)

    def _set_deck_state(self, state):
        rospy.loginfo("Fake roboclaw: deck is %s", state)
        rospy.set_param("deck/state", DECK_STATES[state])
        self._deck_pub.publish(String(data=state))

    def _publish_cb(self, _event):
        self._status_pub.publish(String(data=str(["Normal"])))
        temp = FloatStamped(data=25.0)
        temp.header.stamp = rospy.Time.now()
        self._temp_pub.publish(temp)

    def _action_cb(self, goal):
        state = "up" if goal.position else "down"
        self._set_deck_state(state)
        self._server.set_succeeded(MovePrismaticResult(success=True, message="Fake deck is " + state))

    def _service_cb(self, req):
        # Go through the action, like the real driver: mower_bt tracks the deck goal from its goal topic
        self._client.wait_for_server(rospy.Duration(5.0))
        self._client.send_goal_and_wait(MovePrismaticGoal(position=req.data), rospy.Duration(5.0))
        return True, "Fake deck is " + ("up" if req.data else "down")


if __name__ == "__main__":
    rospy.init_node("fake_roboclaw")
    FakeRoboclaw()
    rospy.spin()
