#!/usr/bin/env python3
import rospy, threading
import actionlib
from geometry_msgs.msg import PoseStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_srvs.srv import Empty
from std_msgs.msg import Bool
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

        # 导航成功信号发布
        self.success_topic = rospy.get_param('~success_topic', '/kuavo_nav/navigation_success')
        # <0: 一直等到有订阅者; =0: 不等待; >0: 最多等待 timeout 秒
        self.success_wait_sub_timeout = float(rospy.get_param('~success_wait_sub_timeout', -1.0))
        self.success_publish_repeats = max(1, int(rospy.get_param('~success_publish_repeats', 3)))
        self.success_publish_interval = float(rospy.get_param('~success_publish_interval', 0.05))
        self.success_pub = rospy.Publisher(self.success_topic, Bool, queue_size=10, latch=False)

        self.current_goal = None
        self.goal_sent = False
        self.lock = threading.Lock()

        # 多线程：独立定时清理 costmap
        t = threading.Thread(target=self.costmap_cleaner, daemon=True)
        t.start()
        rospy.loginfo("导航成功信号话题: %s", self.success_topic)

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

    def _wait_for_success_subscriber(self):
        if self.success_wait_sub_timeout == 0.0:
            return

        if self.success_pub.get_num_connections() > 0:
            return

        if self.success_wait_sub_timeout < 0.0:
            rospy.loginfo("等待成功信号订阅者连接（无限等待）")
        else:
            rospy.loginfo("等待成功信号订阅者连接，超时 %.2fs", self.success_wait_sub_timeout)
            end_time = rospy.Time.now() + rospy.Duration(self.success_wait_sub_timeout)

        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and self.success_pub.get_num_connections() == 0:
            if self.success_wait_sub_timeout > 0.0 and rospy.Time.now() >= end_time:
                break
            rate.sleep()

    def _publish_success_signal(self):
        self._wait_for_success_subscriber()
        msg = Bool(data=True)
        for _ in range(self.success_publish_repeats):
            self.success_pub.publish(msg)
            if self.success_publish_interval > 0.0:
                rospy.sleep(self.success_publish_interval)

        rospy.loginfo(
            "已发布导航成功信号（topic=%s, subscribers=%d）",
            self.success_topic,
            self.success_pub.get_num_connections(),
        )

    def _done_cb(self, status, result):
        publish_success = False
        with self.lock:
            if status == GoalStatus.SUCCEEDED:
                rospy.loginfo("导航成功 ✅")
                self.current_goal = None
                self.goal_sent = False
                publish_success = True
            else:
                rospy.logwarn("导航失败，状态 %d，2秒后将重发", status)
                self.goal_sent = False
        if publish_success:
            self._publish_success_signal()

if __name__ == '__main__':
    try:
        AutoNav()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
