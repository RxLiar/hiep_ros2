import math
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc


class NavClient:
    """Small wrapper around Nav2 NavigateToPose action client."""

    def __init__(self, node: Node):
        self.node = node
        self._current_goal_handle = None
        self._gen = 0              # 4.27.3: số thứ tự goal đã gửi
        self._cancelled_gen = 0    # goal có số ≤ giá trị này mà Nav2 chấp nhận muộn -> huỷ ngay
        self._client = ActionClient(node, NavigateToPose, "navigate_to_pose")

    def is_ready(self, timeout_sec: float = 0.0) -> bool:
        """Return True when navigate_to_pose action server is available."""
        try:
            return bool(self._client.wait_for_server(timeout_sec=float(timeout_sec)))
        except Exception as e:
            self.node.get_logger().warn(T("NavigateToPose wait_for_server lỗi: {}", e))
            return False

    def send_goal(self, x, y, yaw=0.0, on_result=None, on_feedback=None):
        if not self.is_ready(timeout_sec=5.0):
            self.node.get_logger().error("NavigateToPose server không phản hồi")
            if on_result:
                on_result(False)
            return

        goal = NavigateToPose.Goal()
        goal.pose = self._make_pose(x, y, yaw)
        self._gen += 1                       # 4.27.3: mỗi goal một số thứ tự
        g = self._gen

        try:
            fut = self._client.send_goal_async(
                goal,
                feedback_callback=lambda fb: self._on_feedback(fb, on_feedback),
            )
            fut.add_done_callback(lambda f, g=g: self._on_accepted(f, on_result, g))
        except Exception as e:
            self.node.get_logger().error(f"Send NavigateToPose goal lỗi: {e}")
            if on_result:
                on_result(False)

    def cancel_goal(self) -> bool:
        # 4.27.3: goal đã gửi nhưng Nav2 chưa chấp nhận cũng phải bị huỷ khi chấp nhận (trước đây chạy tiếp)
        pending = self._cancelled_gen < self._gen
        self._cancelled_gen = self._gen
        if self._current_goal_handle:
            try:
                self._current_goal_handle.cancel_goal_async()
                return True
            except Exception as e:
                self.node.get_logger().warn(T("Cancel NavigateToPose goal lỗi: {}", e))
            finally:
                self._current_goal_handle = None
        return pending

    def _make_pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.node.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation.z = math.sin(float(yaw) / 2.0)
        p.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return p

    def _on_accepted(self, future, on_result, g=None):
        try:
            gh = future.result()
        except Exception as e:
            self.node.get_logger().error(f"NavigateToPose goal response lỗi: {e}")
            if on_result:
                on_result(False)
            return

        if not gh.accepted:
            if on_result:
                on_result(False)
            return

        if g is not None and g <= self._cancelled_gen:      # 4.27.3: đã bấm dừng / tạm dừng sau khi gửi -> huỷ ngay
            try:
                gh.cancel_goal_async()
            except Exception:
                pass
            if on_result:
                on_result(False)
            return
        if g is None or g == self._gen:                       # goal cũ (đã bị goal mới thay) không làm "goal hiện tại"
            self._current_goal_handle = gh
        try:
            rf = gh.get_result_async()
            rf.add_done_callback(lambda f, gh=gh: self._on_result(f, on_result, gh))
        except Exception as e:
            self.node.get_logger().error(f"NavigateToPose get_result lỗi: {e}")
            self._current_goal_handle = None
            if on_result:
                on_result(False)

    def _on_result(self, future, on_result, gh=None):
        try:
            result = future.result()
            success = result.status == GoalStatus.STATUS_SUCCEEDED
        except Exception as e:
            self.node.get_logger().error(f"NavigateToPose result lỗi: {e}")
            success = False

        # 4.27.3: kết quả "bị thay" của goal CŨ (đi qua giao lộ) không được xoá goal đang chạy — trước đây xoá,
        # nên bấm Tạm dừng sau giao lộ không huỷ được gì, xe chạy tiếp.
        if gh is None or self._current_goal_handle is gh:
            self._current_goal_handle = None
        if on_result:
            on_result(success)

    def _on_feedback(self, fb_msg, on_feedback):
        if on_feedback:
            try:
                on_feedback(fb_msg.feedback.distance_remaining)
            except Exception:
                pass
