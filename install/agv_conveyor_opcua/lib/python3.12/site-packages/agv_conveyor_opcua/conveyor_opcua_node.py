#!/usr/bin/env python3
"""Node điều khiển giao nhận hàng băng tải: Mitsubishi OPC UA (asyncua) + khóa an toàn cứng PIO.

Luồng phối hợp:
  1. Nhận yêu cầu /agv/transfer/command (TransferCommand: LOAD | UNLOAD | ABORT).
  2. Kiểm tra trạm sẵn sàng & ghi mã pallet/lệnh qua OPC UA (asyncua trên luồng asyncio riêng).
  3. Chạy máy trạng thái bắt tay PIO thời gian thực (TR_REQ -> READY -> BUSY -> COMPT).
  4. Điều khiển băng tải trên xe qua /conveyor_cmd chuẩn Mega2560 PLC ("receive" | "send" | "stop").
  5. Tự cắt ngay lập tức nếu mất ES_OK/HO_AVBL/READY (E022) hoặc rớt kết nối OPC UA giữa lúc đang chuyển hàng (E013).
"""
from __future__ import annotations

import asyncio
import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from agv_interfaces.msg import CommLink, ErrorEvent, Heartbeat, PioState
from agv_interfaces.srv import TransferCommand

from agv_conveyor_opcua.pio_handshake import PioHandshakeMachine, PioInputs


class ConveyorOpcUaNode(Node):
    def __init__(self) -> None:
        super().__init__("agv_conveyor_opcua")
        self.declare_parameter("sim_mode", False)
        self.declare_parameter("default_timeout_s", 30.0)
        self.declare_parameter("opcua_timeout_s", 4.0)
        self.declare_parameter("opcua_poll_period_s", 0.5)
        self.declare_parameter("conveyor_id", 1)
        self.declare_parameter("belt_speed_pct", 60)
        self.declare_parameter("stations_config_json", "{}")

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.sim_mode = bool(gp("sim_mode"))
        self.default_timeout_s = float(gp("default_timeout_s"))
        self.opcua_timeout_s = float(gp("opcua_timeout_s"))
        self.opcua_poll_period_s = max(0.2, float(gp("opcua_poll_period_s")))
        self.conveyor_id = int(gp("conveyor_id"))
        self.belt_speed_pct = max(10, min(100, int(gp("belt_speed_pct"))))
        try:
            self.stations = json.loads(str(gp("stations_config_json")))
        except ValueError:
            self.stations = {}

        self.fsm = PioHandshakeMachine()
        self._pio = PioInputs(False, False, False, False, False, False)
        self._active_station = ""
        self._active_order = ""
        self._active_pallet = ""
        self._transfer_started_s = 0.0
        self._opcua_connected = self.sim_mode
        self._opcua_transfer_done = False
        self._opcua_fail_reason = ""
        self._last_opcua_poll_s = 0.0
        self._last_err_reported = ""
        self._last_belt_running = False
        self._last_pio_cmd = (False, False, False)
        self._health_tick = 0
        self._rx_count = 0
        self._tx_count = 0
        self._err_count = 0
        self._last_rx_s: float | None = time.monotonic() if self.sim_mode else None

        # Luồng asyncio riêng cho asyncua để không chặn ROS 2 executor
        self._loop = asyncio.new_event_loop()
        self._loop_thread = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._loop_thread.start()
        self._poll_future = None

        self.create_subscription(PioState, "/agv/pio/state", self._on_pio, 10)
        self.pio_cmd_pub = self.create_publisher(String, "/agv/pio/cmd", 10)
        self.belt_cmd_pub = self.create_publisher(String, "/conveyor_cmd", 10)
        self.status_pub = self.create_publisher(String, "/agv/transfer/status", 10)
        self.link_pub = self.create_publisher(CommLink, "/agv/comm/link", 10)
        self.err_pub = self.create_publisher(ErrorEvent, "/agv/errors/report", 20)
        self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/agv_conveyor_opcua", 10)

        self.create_service(TransferCommand, "/agv/transfer/command", self._on_transfer_cmd)
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f"agv_conveyor_opcua ready (sim={self.sim_mode}, conveyor_id={self.conveyor_id}, "
            f"stations={list(self.stations.keys())})"
        )

    def _on_pio(self, m: PioState) -> None:
        self._pio = PioInputs(
            valid=bool(m.valid),
            es_ok=bool(m.es_ok),
            ho_avbl=bool(m.ho_avbl),
            l_req=bool(m.l_req),
            u_req=bool(m.u_req),
            ready=bool(m.ready),
        )

    # ------------------------------------------------------------------
    # Lớp nghiệp vụ Mitsubishi OPC UA (chạy trên asyncio thread)
    # ------------------------------------------------------------------
    async def _opcua_start_async(self, cfg: dict, action: str, pallet_id: str) -> tuple[bool, str]:
        from asyncua import Client

        endpoint = str(cfg["endpoint"])
        nodes = cfg.get("nodes", {})
        async with Client(url=endpoint, timeout=self.opcua_timeout_s) as client:
            if "station_ready" in nodes:
                ready_val = await client.get_node(nodes["station_ready"]).read_value()
                if not bool(ready_val):
                    return False, f"Trạm {endpoint} chưa sẵn sàng (station_ready=False)"
            if "pallet_id" in nodes and pallet_id:
                await client.get_node(nodes["pallet_id"]).write_value(str(pallet_id))
            cmd_key = "cmd_load" if action == "LOAD" else "cmd_unload"
            if cmd_key in nodes:
                await client.get_node(nodes[cmd_key]).write_value(True)
        return True, f"opcua_ok:{endpoint}"

    async def _opcua_poll_done_async(self, cfg: dict) -> tuple[bool, bool, str]:
        from asyncua import Client

        endpoint = str(cfg["endpoint"])
        nodes = cfg.get("nodes", {})
        async with Client(url=endpoint, timeout=self.opcua_timeout_s) as client:
            if "transfer_done" not in nodes:
                return True, False, ""
            done_val = await client.get_node(nodes["transfer_done"]).read_value()
            return True, bool(done_val), ""

    async def _opcua_clear_cmds_async(self, cfg: dict) -> None:
        from asyncua import Client

        endpoint = str(cfg["endpoint"])
        nodes = cfg.get("nodes", {})
        async with Client(url=endpoint, timeout=self.opcua_timeout_s) as client:
            for key in ("cmd_load", "cmd_unload"):
                if key in nodes:
                    await client.get_node(nodes[key]).write_value(False)

    def _opcua_verify_station(self, station_id: str, action: str, pallet_id: str) -> tuple[bool, str]:
        if self.sim_mode:
            self._opcua_connected = True
            self._last_rx_s = time.monotonic()
            self._rx_count += 1
            return True, "sim_opcua_ok"
        cfg = self.stations.get(station_id)
        if not cfg:
            return False, f"Chưa khai báo cấu hình Mitsubishi OPC UA cho trạm {station_id}"
        try:
            import asyncua  # noqa: F401
        except ImportError:
            self._opcua_connected = False
            self._err_count += 1
            return False, "Thiếu thư viện asyncua (pip install asyncua)"
        self._tx_count += 1
        fut = asyncio.run_coroutine_threadsafe(
            self._opcua_start_async(cfg, action, pallet_id), self._loop
        )
        try:
            ok, msg = fut.result(timeout=self.opcua_timeout_s + 1.0)
            self._opcua_connected = ok
            if ok:
                self._rx_count += 1
                self._last_rx_s = time.monotonic()
            else:
                self._err_count += 1
            return ok, msg
        except Exception as exc:
            self._opcua_connected = False
            self._err_count += 1
            return False, f"Lỗi OPC UA ({cfg.get('endpoint')}): {exc}"

    def _poll_opcua_if_transferring(self, now: float) -> None:
        if self.sim_mode or self.fsm.state != self.fsm.TRANSFERRING:
            return
        cfg = self.stations.get(self._active_station)
        if not cfg:
            return

        # Đọc kết quả poll trước nếu đã hoàn tất
        if self._poll_future is not None and self._poll_future.done():
            fut = self._poll_future
            self._poll_future = None
            try:
                ok, done_flag, detail = fut.result()
                self._opcua_connected = ok
                if ok:
                    self._rx_count += 1
                    self._last_rx_s = now
                    if done_flag:
                        self._opcua_transfer_done = True
                else:
                    self._err_count += 1
                    self._opcua_fail_reason = detail or "OPC UA poll failed mid-transfer"
            except Exception as exc:
                self._opcua_connected = False
                self._err_count += 1
                self._opcua_fail_reason = f"OPC UA rớt kết nối giữa lúc giao nhận: {exc}"

        if self._poll_future is None and (now - self._last_opcua_poll_s) >= self.opcua_poll_period_s:
            self._last_opcua_poll_s = now
            self._tx_count += 1
            self._poll_future = asyncio.run_coroutine_threadsafe(
                self._opcua_poll_done_async(cfg), self._loop
            )

    def _clear_opcua_station_async(self) -> None:
        if self.sim_mode:
            return
        cfg = self.stations.get(self._active_station)
        if cfg and self._loop.is_running():
            asyncio.run_coroutine_threadsafe(self._opcua_clear_cmds_async(cfg), self._loop)

    # ------------------------------------------------------------------
    # ROS Service & Outputs
    # ------------------------------------------------------------------
    def _on_transfer_cmd(self, req: TransferCommand.Request, res: TransferCommand.Response):
        action = str(req.action).upper().strip()
        if action == "ABORT":
            self.fsm.abort("aborted by executive")
            self._publish_belt(False, force=True)
            self._publish_pio(False, False, False, force=True)
            self._clear_opcua_station_async()
            res.accepted, res.reason = True, "aborted"
            return res

        if action not in ("LOAD", "UNLOAD"):
            res.accepted, res.reason = False, f"action không hợp lệ: {action}"
            return res

        if self.fsm.state in (self.fsm.WAIT_READY, self.fsm.TRANSFERRING, self.fsm.WAIT_COMPLETE_ACK):
            res.accepted, res.reason = False, f"đang bận giao nhận đơn {self._active_order}"
            return res

        ok, detail = self._opcua_verify_station(req.station_id, action, req.pallet_id)
        if not ok:
            self._report_error("E013", True, detail)
            res.accepted, res.reason = False, detail
            return res

        self._active_station = str(req.station_id)
        self._active_order = str(req.order_id)
        self._active_pallet = str(req.pallet_id)
        self._transfer_started_s = time.monotonic()
        self._opcua_transfer_done = False
        self._opcua_fail_reason = ""
        self._poll_future = None
        timeout = req.timeout_s if req.timeout_s > 0.0 else self.default_timeout_s
        self.fsm.start(action, time.monotonic(), timeout_s=timeout)
        res.accepted, res.reason = True, detail
        return res

    def _publish_pio(self, tr_req: bool, busy: bool, compt: bool, force: bool = False) -> None:
        key = (bool(tr_req), bool(busy), bool(compt))
        if not force and key == self._last_pio_cmd:
            return
        self._last_pio_cmd = key
        self.pio_cmd_pub.publish(
            String(data=json.dumps({"tr_req": key[0], "busy": key[1], "compt": key[2]}))
        )

    def _publish_belt(self, run: bool, force: bool = False) -> None:
        # Khớp chuẩn Mega2560 plc_io_protocol.py: receive (LOAD) | send (UNLOAD) | stop
        if not force and run == self._last_belt_running:
            return
        self._last_belt_running = run
        mode = ("receive" if self.fsm.action == "LOAD" else "send") if run else "stop"
        self.belt_cmd_pub.publish(
            String(
                data=json.dumps(
                    {
                        "conveyor_id": self.conveyor_id,
                        "mode": mode,
                        "speed": self.belt_speed_pct if run else 0,
                        "duration": 0.0,
                    }
                )
            )
        )

    def _report_error(self, code: str, present: bool, detail: str) -> None:
        ev = ErrorEvent()
        ev.stamp = self.get_clock().now().to_msg()
        ev.code, ev.source, ev.detail = code, "agv_conveyor_opcua", detail
        ev.state = ErrorEvent.STATE_RAISED if present else ErrorEvent.STATE_CLEARED
        self.err_pub.publish(ev)

    # ------------------------------------------------------------------
    # Main 10 Hz loop
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()

        self._poll_opcua_if_transferring(now)

        # Nếu rớt OPC UA giữa chừng trong lúc băng tải đang chạy => dừng an toàn lập tức
        if self._opcua_fail_reason and self.fsm.state in (self.fsm.WAIT_READY, self.fsm.TRANSFERRING):
            self.fsm.abort(self._opcua_fail_reason, error_code="E013")
            self._publish_belt(False, force=True)
            self._publish_pio(False, False, False, force=True)
            self._opcua_fail_reason = ""

        prev_state = self.fsm.state
        sim_done = (
            self.sim_mode
            and self.fsm.state == self.fsm.TRANSFERRING
            and (now - self._transfer_started_s) >= 2.5
        )
        out = self.fsm.step(self._pio, now, transfer_complete_flag=(sim_done or self._opcua_transfer_done))

        self._publish_pio(out.tr_req, out.busy, out.compt)
        self._publish_belt(out.run_onboard_belt)

        if prev_state != self.fsm.state and self.fsm.state in (self.fsm.DONE, self.fsm.FAILED):
            self._publish_belt(False, force=True)
            self._clear_opcua_station_async()

        if self.fsm.error_code and self.fsm.error_code != self._last_err_reported:
            self._last_err_reported = self.fsm.error_code
            self._report_error(self.fsm.error_code, True, self.fsm.detail)
        elif not self.fsm.error_code and self._last_err_reported:
            self._report_error(self._last_err_reported, False, "")
            self._last_err_reported = ""

        self.status_pub.publish(
            String(
                data=json.dumps(
                    {
                        "order_id": self._active_order,
                        "station_id": self._active_station,
                        "pallet_id": self._active_pallet,
                        "state": self.fsm.state,
                        "error_code": self.fsm.error_code,
                        "detail": self.fsm.detail,
                    }
                )
            )
        )

        # Xuất CommLink & Heartbeat ở tần số 1 Hz
        self._health_tick = (self._health_tick + 1) % 10
        if self._health_tick == 0:
            link = CommLink()
            link.name = "opcua:mitsubishi"
            link.protocol = "opcua"
            link.state = CommLink.STATE_CONNECTED if self._opcua_connected else CommLink.STATE_DISCONNECTED
            link.last_rx_age_s = -1.0 if self._last_rx_s is None else float(now - self._last_rx_s)
            link.rx_count = self._rx_count
            link.tx_count = self._tx_count
            link.error_count = self._err_count
            link.latency_ms = -1.0
            link.last_error_code = "" if self._opcua_connected else "E013"
            link.detail = f"state={self.fsm.state} station={self._active_station or '-'}"
            self.link_pub.publish(link)

            hb = Heartbeat()
            hb.header.stamp = stamp
            hb.node = "agv_conveyor_opcua"
            hb.state = Heartbeat.STATE_OK
            hb.detail = self.fsm.state
            self.hb_pub.publish(hb)

    def destroy_node(self):
        try:
            self._publish_belt(False, force=True)
            self._publish_pio(False, False, False, force=True)
        except Exception:
            pass
        if self._loop.is_running():
            self._loop.call_soon_threadsafe(self._loop.stop)
        if self._loop_thread.is_alive():
            self._loop_thread.join(timeout=1.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ConveyorOpcUaNode()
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