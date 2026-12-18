#!/usr/bin/env python3
"""Bộ thực thi nhiệm vụ (agv_executive) cho Thái Bình Dương AMRA.

Tính năng & bản vá đã hoàn thiện:
  - Phân xử quyền điều phối tuyệt đối: ACS_AUTO (/agv/acs/order_raw) vs LOCAL_HMI (/agv/hmi/order_raw).
  - Gọi đúng tên service /agv/errors/acknowledge (vá lỗi tên cũ /agv/errors/ack).
  - Xử lý đầy đủ instant_actions từ ACS: PAUSE, RESUME, CANCEL, SOFT_ESTOP, RELEASE_ESTOP,
    ACK_ERROR, SET_MODE, SET_AUTHORITY, GO_HOME, GO_CHARGE.
  - Tự gọi _start_step() ngay bước đầu tiên khi nhận đơn (hỗ trợ cả Nav2 NavigateToPose thật và sim_mode).
  - Khớp order_id cho trạng thái băng tải (/agv/transfer/status) và càng nâng (/forklift/status)
    để tránh nhận nhầm trạng thái DONE cũ của đơn trước.
"""
from __future__ import annotations

import json
import math
import time
import uuid

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from agv_interfaces.msg import Heartbeat, MissionState, ModeState
from agv_interfaces.srv import AcknowledgeError, SetAuthority, SetMode, SoftEstop, TransferCommand

try:
    from nav2_msgs.action import NavigateToPose
except ImportError:
    NavigateToPose = None

MODE_MAP = {
    "AUTO": ModeState.MODE_AUTO,
    "MANUAL": ModeState.MODE_MANUAL,
    "MAINTENANCE": ModeState.MODE_MAINTENANCE,
}
AUTH_MAP = {
    "LOCAL_HMI": ModeState.AUTHORITY_LOCAL_HMI,
    "ACS_AUTO": ModeState.AUTHORITY_ACS_AUTO,
}


class ExecutiveNode(Node):
    def __init__(self) -> None:
        super().__init__("agv_executive")
        self.declare_parameter("sim_mode", False)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("home_x", 2.0)
        self.declare_parameter("home_y", 2.0)
        self.declare_parameter("home_yaw", 0.0)
        self.declare_parameter("charger_x", 2.0)
        self.declare_parameter("charger_y", 5.5)
        self.declare_parameter("charger_yaw", 0.0)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.sim_mode = bool(gp("sim_mode"))
        self.map_frame = str(gp("map_frame"))
        self.home_pose = (float(gp("home_x")), float(gp("home_y")), float(gp("home_yaw")))
        self.charger_pose = (float(gp("charger_x")), float(gp("charger_y")), float(gp("charger_yaw")))

        self._mode = ModeState.MODE_MANUAL
        self._authority = ModeState.AUTHORITY_LOCAL_HMI
        self._order: dict | None = None
        self._last_order_id = ""
        self._last_order_type = ""
        self._order_source = ""
        self._step_idx = 0
        self._step_started = False
        self._step_started_s = 0.0
        self._state = MissionState.STATE_IDLE
        self._detail = "ready"
        self._error_code = ""

        # Trạng thái bước con: Nav2 / Conveyor / Forklift
        self._nav_goal_handle = None
        self._nav_status = "IDLE"          # IDLE | RUNNING | DONE | FAILED
        self._transfer_status = ("", "IDLE", "")  # (order_id, state, error_code)
        self._fork_status = ("", "idle", "")      # (task_id, state, message)
        self._active_fork_id = ""
        self._hb_last = 0.0

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(ModeState, "/agv/mode", self._on_mode, latched)
        self.create_subscription(String, "/agv/acs/order_raw", lambda m: self._accept_order(m.data, "ACS"), 10)
        self.create_subscription(String, "/agv/hmi/order_raw", lambda m: self._accept_order(m.data, "LOCAL_HMI"), 10)
        self.create_subscription(String, "/agv/acs/instant_action_raw", self._on_instant_action, 10)
        self.create_subscription(String, "/agv/transfer/status", self._on_transfer_status, 10)
        self.create_subscription(String, "/forklift/status", self._on_forklift_status, 10)

        self.mission_pub = self.create_publisher(MissionState, "/agv/mission/state", 10)
        self.fork_pub = self.create_publisher(String, "/forklift/command", 10)
        self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/agv_executive", 10)

        # Service clients khớp 100% tên service của agv_control, agv_diagnostics, agv_conveyor_opcua
        self.transfer_cli = self.create_client(TransferCommand, "/agv/transfer/command")
        self.mode_cli = self.create_client(SetMode, "/agv/mode/set")
        self.auth_cli = self.create_client(SetAuthority, "/agv/authority/set")
        self.estop_cli = self.create_client(SoftEstop, "/agv/estop/soft")
        self.ack_cli = self.create_client(AcknowledgeError, "/agv/errors/acknowledge")

        self.nav_cli = (
            ActionClient(self, NavigateToPose, "navigate_to_pose")
            if (NavigateToPose is not None and not self.sim_mode)
            else None
        )

        self.create_timer(0.2, self._tick)
        self.get_logger().info(
            f"agv_executive ready (sim={self.sim_mode}, nav2_action={'ON' if self.nav_cli else 'SIM/OFF'})"
        )

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------
    def _on_mode(self, m: ModeState) -> None:
        self._mode = int(m.mode)
        self._authority = int(m.dispatch_authority)
        if self._mode in (ModeState.MODE_ESTOP, ModeState.MODE_FAULT):
            if self._state in (MissionState.STATE_EXECUTING, MissionState.STATE_WAITING_TRANSFER):
                self._cancel_active_subactions()
                self._state = MissionState.STATE_PAUSED
                self._detail = "paused due to FAULT/ESTOP"

    def _on_transfer_status(self, m: String) -> None:
        try:
            d = json.loads(m.data)
            self._transfer_status = (
                str(d.get("order_id", "")),
                str(d.get("state", "IDLE")).upper(),
                str(d.get("error_code", "")),
            )
        except ValueError:
            pass

    def _on_forklift_status(self, m: String) -> None:
        try:
            d = json.loads(m.data)
            self._fork_status = (
                str(d.get("id", "")),
                str(d.get("state", "idle")).lower(),
                str(d.get("message", "")),
            )
        except ValueError:
            pass

    # ------------------------------------------------------------------
    # Order acceptance & Instant Actions
    # ------------------------------------------------------------------
    def _accept_order(self, raw_json: str, source: str) -> None:
        if source == "ACS" and self._authority != ModeState.AUTHORITY_ACS_AUTO:
            self.get_logger().warning("Từ chối đơn từ ACS vì robot đang ở quyền LOCAL_HMI")
            return
        if source == "LOCAL_HMI" and self._authority != ModeState.AUTHORITY_LOCAL_HMI:
            self.get_logger().warning("Từ chối mission cục bộ vì robot đang ở quyền ACS_AUTO")
            return
        if self._mode != ModeState.MODE_AUTO and not self.sim_mode:
            self.get_logger().warning("Từ chối đơn vì robot chưa ở chế độ AUTO")
            return
        try:
            order = json.loads(raw_json)
            if not order.get("order_id") or not order.get("steps"):
                raise ValueError("thiếu order_id hoặc steps")
        except Exception as exc:
            self.get_logger().warning(f"Đơn hàng JSON không hợp lệ: {exc}")
            return

        # Hỗ trợ cập nhật horizon (cùng order_id nhưng mở thêm cờ released=true)
        if self._order is not None and self._order.get("order_id") == order["order_id"]:
            self._order["steps"] = order["steps"]
            self.get_logger().info(f"Updated order horizon {order['order_id']} ({len(order['steps'])} steps)")
            return

        self._cancel_active_subactions()
        self._order = order
        self._last_order_id = str(order["order_id"])
        self._last_order_type = str(order.get("order_type", ""))
        self._order_source = source
        self._step_idx = 0
        self._step_started = False
        self._state = MissionState.STATE_EXECUTING
        self._error_code = ""
        self._detail = f"accepted {self._last_order_id} ({len(order['steps'])} steps)"
        self.get_logger().info(f"Accepted order {self._last_order_id} from {source} ({len(order['steps'])} steps)")

    def _on_instant_action(self, m: String) -> None:
        try:
            act = json.loads(m.data)
        except ValueError:
            return
        atype = str(act.get("action_type", "")).upper().strip()
        who = str(act.get("requested_by", "acs:auto"))
        params = act.get("params") if isinstance(act.get("params"), dict) else {}

        if atype == "PAUSE" and self._state in (MissionState.STATE_EXECUTING, MissionState.STATE_WAITING_TRANSFER):
            self._cancel_active_subactions()
            self._step_started = False
            self._state = MissionState.STATE_PAUSED
            self._detail = f"paused by {who}"

        elif atype == "RESUME" and self._state == MissionState.STATE_PAUSED:
            if self._order is not None:
                self._state = MissionState.STATE_EXECUTING
                self._step_started = False
                self._detail = f"resumed by {who}"

        elif atype == "CANCEL":
            self._cancel_active_subactions()
            self._order = None
            self._step_started = False
            self._state = MissionState.STATE_CANCELLED
            self._detail = f"cancelled by {who}"

        elif atype in ("SOFT_ESTOP", "RELEASE_ESTOP"):
            if atype == "SOFT_ESTOP":
                self._cancel_active_subactions()
            if self.estop_cli.service_is_ready():
                req = SoftEstop.Request()
                req.engage = atype == "SOFT_ESTOP"
                req.requested_by = who
                self.estop_cli.call_async(req)

        elif atype == "ACK_ERROR":
            if self.ack_cli.service_is_ready():
                req = AcknowledgeError.Request()
                req.code = str(params.get("code", "")).upper()
                req.operator_name = who
                self.ack_cli.call_async(req)

        elif atype == "SET_MODE":
            mode_val = MODE_MAP.get(str(params.get("mode", "")).upper())
            if mode_val is not None and self.mode_cli.service_is_ready():
                req = SetMode.Request()
                req.mode = int(mode_val)
                req.requested_by = who
                self.mode_cli.call_async(req)

        elif atype == "SET_AUTHORITY":
            auth_val = AUTH_MAP.get(str(params.get("authority", "")).upper())
            if auth_val is not None and self.auth_cli.service_is_ready():
                req = SetAuthority.Request()
                req.authority = int(auth_val)
                req.requested_by = who
                self.auth_cli.call_async(req)

        elif atype in ("GO_HOME", "GO_CHARGE"):
            px, py, pyaw = self.home_pose if atype == "GO_HOME" else self.charger_pose
            st_id = str(params.get("station_id") or ("ST_HOME_01" if atype == "GO_HOME" else "ST_CHG_01"))
            steps = [{"step_id": "S1", "action": "NAVIGATE", "station_id": st_id, "pose": {"x": px, "y": py, "yaw": pyaw}, "released": True}]
            if atype == "GO_CHARGE":
                steps.append({"step_id": "S2", "action": "CHARGE_START", "station_id": st_id, "released": True})
            quick = {
                "order_id": f"{atype}-{uuid.uuid4().hex[:6].upper()}",
                "order_type": "CHARGE" if atype == "GO_CHARGE" else "MOVE",
                "steps": steps,
            }
            self._accept_order(json.dumps(quick), "ACS")

    # ------------------------------------------------------------------
    # Sub-actions: Nav2 / Conveyor OPC UA / Forklift
    # ------------------------------------------------------------------
    def _cancel_active_subactions(self) -> None:
        if self._nav_goal_handle is not None:
            try:
                self._nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._nav_goal_handle = None
        self._nav_status = "IDLE"

        if self._state == MissionState.STATE_WAITING_TRANSFER and self.transfer_cli.service_is_ready():
            req = TransferCommand.Request()
            req.order_id = self._last_order_id
            req.action = "ABORT"
            self.transfer_cli.call_async(req)

        if self._active_fork_id:
            self.fork_pub.publish(String(data=json.dumps({"id": self._active_fork_id, "cmd": "stop"})))
            self._active_fork_id = ""

    def _send_nav2_goal(self, step: dict) -> None:
        pose_d = step.get("pose") if isinstance(step.get("pose"), dict) else step
        x = float(pose_d.get("x", 0.0))
        y = float(pose_d.get("y", 0.0))
        yaw = float(pose_d.get("yaw", 0.0))

        if self.sim_mode or self.nav_cli is None:
            self._nav_status = "RUNNING"
            return

        if not self.nav_cli.server_is_ready():
            self._nav_status = "FAILED"
            self._error_code = "E004"
            self._detail = "Nav2 action server navigate_to_pose chưa sẵn sàng"
            return

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(yaw * 0.5)

        self._nav_status = "RUNNING"
        fut = self.nav_cli.send_goal_async(goal)
        fut.add_done_callback(self._on_nav_goal_response)

    def _on_nav_goal_response(self, fut) -> None:
        try:
            gh = fut.result()
        except Exception as exc:
            self._nav_status = "FAILED"
            self._error_code = "E004"
            self._detail = f"Nav2 send_goal error: {exc}"
            return
        if not gh or not gh.accepted:
            self._nav_status = "FAILED"
            self._error_code = "E004"
            self._detail = "Nav2 từ chối goal"
            return
        self._nav_goal_handle = gh
        gh.get_result_async().add_done_callback(self._on_nav_result)

    def _on_nav_result(self, fut) -> None:
        self._nav_goal_handle = None
        if self._state != MissionState.STATE_EXECUTING:
            return
        try:
            status = int(fut.result().status)
            # GoalStatus.STATUS_SUCCEEDED == 4
            if status == 4:
                self._nav_status = "DONE"
            else:
                self._nav_status = "FAILED"
                self._error_code = "E004"
                self._detail = f"Nav2 kết thúc với status={status}"
        except Exception as exc:
            self._nav_status = "FAILED"
            self._error_code = "E004"
            self._detail = f"Nav2 result error: {exc}"

    def _start_step(self, step: dict) -> None:
        action = str(step.get("action", "NAVIGATE")).upper()
        station = str(step.get("station_id", ""))
        self._step_started = True
        self._step_started_s = time.monotonic()
        self._nav_status = "IDLE"
        self._active_fork_id = ""

        if action in ("NAVIGATE", "MOVE", "DOCK"):
            self._state = MissionState.STATE_EXECUTING
            self._send_nav2_goal(step)

        elif action in ("CONVEYOR_LOAD", "CONVEYOR_UNLOAD"):
            self._state = MissionState.STATE_WAITING_TRANSFER
            if self.transfer_cli.service_is_ready():
                req = TransferCommand.Request()
                req.order_id = str(self._order["order_id"])
                req.station_id = station
                req.action = "LOAD" if action == "CONVEYOR_LOAD" else "UNLOAD"
                req.pallet_id = str(self._order.get("pallet_id", ""))
                req.timeout_s = float(step.get("params", {}).get("timeout_s", 30.0))
                self.transfer_cli.call_async(req)
            elif not self.sim_mode:
                self._state = MissionState.STATE_FAILED
                self._error_code = "E013"
                self._detail = "service /agv/transfer/command chưa sẵn sàng"
                return

        elif action in ("FORK_PICK", "FORK_DROP"):
            self._state = MissionState.STATE_EXECUTING
            cmd = "pick" if action == "FORK_PICK" else "drop"
            self._active_fork_id = f"{self._order['order_id']}-S{self._step_idx}"
            self.fork_pub.publish(String(data=json.dumps({"id": self._active_fork_id, "cmd": cmd})))

        elif action == "CHARGE_START":
            self._state = MissionState.STATE_CHARGING

        self._detail = f"step {self._step_idx}: {action} @ {station}"

    # ------------------------------------------------------------------
    # Main 5 Hz state machine loop
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()

        if self._order is not None and self._state in (
            MissionState.STATE_EXECUTING,
            MissionState.STATE_WAITING_TRANSFER,
        ):
            steps = self._order["steps"]
            cur = steps[self._step_idx]
            action = str(cur.get("action", "NAVIGATE")).upper()

            if not cur.get("released", True):
                self._detail = f"waiting ACS horizon lock at {cur.get('station_id', '')}"
            else:
                if not self._step_started:
                    self._start_step(cur)

                step_done = False
                if self._state == MissionState.STATE_WAITING_TRANSFER:
                    t_oid, t_state, t_err = self._transfer_status
                    if t_oid == self._order["order_id"] and t_state == "DONE":
                        step_done = True
                    elif t_oid == self._order["order_id"] and t_state == "FAILED":
                        self._state = MissionState.STATE_FAILED
                        self._error_code = t_err or "E014"
                        self._detail = f"transfer failed ({self._error_code})"
                    elif self.sim_mode and (now - self._step_started_s) >= 2.5:
                        step_done = True

                elif action in ("NAVIGATE", "MOVE", "DOCK"):
                    if self.sim_mode and (now - self._step_started_s) >= 2.0:
                        step_done = True
                    elif self._nav_status == "DONE":
                        step_done = True
                    elif self._nav_status == "FAILED":
                        self._state = MissionState.STATE_FAILED

                elif action in ("FORK_PICK", "FORK_DROP"):
                    f_id, f_state, f_msg = self._fork_status
                    if f_id == self._active_fork_id and f_state == "done":
                        step_done = True
                    elif f_id == self._active_fork_id and f_state == "error":
                        self._state = MissionState.STATE_FAILED
                        self._error_code = "E023"
                        self._detail = f"forklift error: {f_msg}"
                    elif self.sim_mode and (now - self._step_started_s) >= 2.0:
                        step_done = True

                elif action == "WAIT":
                    wait_s = float(cur.get("params", {}).get("seconds", 2.0))
                    if (now - self._step_started_s) >= wait_s:
                        step_done = True

                if step_done:
                    self._step_idx += 1
                    self._step_started = False
                    if self._step_idx >= len(steps):
                        self._state = MissionState.STATE_COMPLETED
                        self._detail = "order completed"
                        self._order = None
                    else:
                        self._state = MissionState.STATE_EXECUTING

        # Publish MissionState (giữ lại order_id vừa hoàn tất để ACS đồng bộ trạng thái COMPLETED/FAILED)
        ms = MissionState()
        ms.header.stamp = stamp
        ms.order_id = str(self._order["order_id"]) if self._order else self._last_order_id
        ms.order_type = str(self._order.get("order_type", "")) if self._order else self._last_order_type
        ms.source = self._order_source
        ms.state = self._state
        total = len(self._order["steps"]) if self._order else 0
        ms.current_step_index = min(self._step_idx, max(0, total - 1))
        ms.total_steps = total
        ms.current_station = (
            str(self._order["steps"][ms.current_step_index].get("station_id", ""))
            if self._order and total
            else ""
        )
        ms.progress_pct = (
            100.0
            if self._state == MissionState.STATE_COMPLETED
            else (100.0 * self._step_idx / total if total else 0.0)
        )
        ms.error_code = self._error_code
        ms.detail = self._detail
        self.mission_pub.publish(ms)

        if (now - self._hb_last) >= 0.5:
            self._hb_last = now
            hb = Heartbeat()
            hb.header.stamp = stamp
            hb.node = "agv_executive"
            hb.state = Heartbeat.STATE_OK
            hb.detail = self._detail
            self.hb_pub.publish(hb)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ExecutiveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()