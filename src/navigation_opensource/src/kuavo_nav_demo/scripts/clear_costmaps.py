#!/usr/bin/env python3
import rospy, threading
import actionlib
from geometry_msgs.msg import PoseStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_srvs.srv import Empty
from actionlib_msgs.msg import GoalStatus

class AutoNav:
    def __init__(self):
        rospy.init_node('auto_nav_threaded')

        # costmap 清理服务代理
        srv_name = '/move_base/clear_costmaps'
        rospy.wait_for_service(srv_name)
        self.clear_srv = rospy.ServiceProxy(srv_name, Empty)

        # 创建 action client
        self.client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
        self.client.wait_for_server()

        # 订阅目标
        rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.on_goal)

        self.current_goal = None
        self.goal_sent = False
        self.lock = threading.Lock()

        # 多线程：独立定时清理 costmap
        t = threading.Thread(target=self.costmap_cleaner, daemon=True)
        t.start()

    def on_goal(self, msg):
        rospy.loginfo("收到新目标")
        with self.lock:
            self.current_goal = msg
            self.goal_sent = False

    def costmap_cleaner(self):
        rate = rospy.Rate(0.5)  # 每 2 秒
        while not rospy.is_shutdown():
            try:
                self.clear_srv()
                # rospy.loginfo("costmap 已清理")
            except rospy.ServiceException as e:
                rospy.logwarn("清理失败: %s", e)

            with self.lock:
                if self.current_goal and not self.goal_sent:
                    self._send_goal()
            rate.sleep()

    def _send_goal(self):
        goal = MoveBaseGoal(target_pose=self.current_goal)
        self.client.send_goal(goal, done_cb=self._done_cb)
        self.goal_sent = True
        rospy.loginfo("发送目标至 move_base")

    def _done_cb(self, status, result):
        with self.lock:
            if status == GoalStatus.SUCCEEDED:
                rospy.loginfo("导航成功 ✅")
                self.current_goal = None
                self.goal_sent = False
            else:
                rospy.logwarn("导航失败，状态 %d，2秒后将重发", status)
                self.goal_sent = False

if __name__ == '__main__':
    try:
        AutoNav()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
