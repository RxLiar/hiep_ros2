"""api.py - the HTTP + WebSocket interface (FastAPI). The contract is docs/gateway.openapi.yaml.

Rules this file enforces, whatever the client does:
  * every request is authenticated; the role is read from the user store at each call (a disabled account stops at once)
  * a client never drives the motors: it asks. Teleop frames are validated, clamped, and only accepted in MANUAL or
    MAINTENANCE; the safety chain (mode_manager -> safety_monitor) still sits behind the gateway
  * one driver at a time (control lease); silence for 0.3 s = zero speed, published explicitly
  * everything that changes the robot is written to the audit log
No pydantic models are used on purpose: the bodies are small and are checked by hand, which behaves the same with the
FastAPI/pydantic versions of Ubuntu 24.04 and of pip.
"""
from __future__ import annotations

import asyncio
import json
import os
import time
import uuid
from contextlib import asynccontextmanager
from dataclasses import dataclass, field

from fastapi import FastAPI, Request, WebSocket
from fastapi.responses import FileResponse, JSONResponse, Response
from starlette.concurrency import run_in_threadpool
from starlette.websockets import WebSocketDisconnect

from agv_gateway import __version__
from agv_gateway.audit import AuditLog
from agv_gateway.auth import AuthError, LoginLimiter, TokenService, UserStore, role_at_least
from agv_gateway.bridge import DRIVABLE_MODES, MODE_VALUE, RobotBridge
from agv_gateway.sessions import ControlLease
from agv_gateway.teleop import TeleopFilter, TeleopLimits

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
MAX_BODY = 8192
SETTABLE_MODES = ("AUTO", "MANUAL", "MAINTENANCE")


@dataclass
class GatewayConfig:
    robot_name: str = "AGV"
    stream_hz: float = 5.0
    lease_timeout_s: float = 1.5
    ws_auth_timeout_s: float = 3.0
    allow_origins: list = field(default_factory=list)
    limits: TeleopLimits = field(default_factory=TeleopLimits)
    serve_static: bool = True
    login_max_failures: int = 5
    login_lock_s: float = 60.0


class ApiError(Exception):
    def __init__(self, status: int, code: str, detail: str, headers: dict | None = None):
        super().__init__(detail)
        self.status, self.code, self.detail, self.headers = status, code, detail, headers or {}


def problem(status: int, code: str, detail: str, headers: dict | None = None) -> JSONResponse:
    return JSONResponse({"type": "about:blank", "title": code, "status": status, "code": code, "detail": detail},
                        status_code=status, media_type="application/problem+json", headers=headers)


@dataclass
class Principal:
    user: str
    role: str
    ip: str

    @property
    def who(self) -> str:                      # the requester name the ROS services understand
        return f"{self.role}:{self.user}"


def create_app(cfg: GatewayConfig, bridge: RobotBridge, users: UserStore, tokens: TokenService, audit: AuditLog,
               clock=time.monotonic, start_watchdog: bool = True) -> FastAPI:
    lease = ControlLease(cfg.lease_timeout_s)
    teleop = TeleopFilter(cfg.limits)
    limiter = LoginLimiter(cfg.login_max_failures, 300.0, cfg.login_lock_s, clock)
    state = {"last_override_pub": 0.0, "stale_notice": 0}

    # -- teleop watchdog: runs every 50 ms, also callable from tests ---------------------------------
    def teleop_tick(now: float | None = None) -> None:
        now = clock() if now is None else now
        if teleop.take_lost(now):
            bridge.publish_teleop(0.0, 0.0)             # do not wait for the mux timeout: say "zero" now
            state["stale_notice"] += 1

    @asynccontextmanager
    async def lifespan(app):
        task = None
        if start_watchdog:
            async def loop():
                while True:
                    teleop_tick()
                    await asyncio.sleep(0.05)
            task = asyncio.ensure_future(loop())
        try:
            yield
        finally:
            if task:
                task.cancel()

    app = FastAPI(title="AGV gateway", version=__version__, lifespan=lifespan, openapi_url=None, docs_url=None, redoc_url=None)
    app.state.teleop_tick, app.state.lease, app.state.teleop, app.state.limiter = teleop_tick, lease, teleop, limiter
    if cfg.allow_origins:
        from fastapi.middleware.cors import CORSMiddleware
        app.add_middleware(CORSMiddleware, allow_origins=cfg.allow_origins, allow_methods=["GET", "POST"],
                           allow_headers=["Authorization", "Content-Type"])

    @app.exception_handler(ApiError)
    async def _api_error(_request, exc: ApiError):
        return problem(exc.status, exc.code, exc.detail, exc.headers)

    # -- helpers --------------------------------------------------------------------------------------
    def principal_from_token(token: str, ip: str) -> Principal:
        try:
            claims = tokens.verify(token)
        except AuthError as exc:
            raise ApiError(401, exc.code, exc.message, {"WWW-Authenticate": "Bearer"}) from None
        role = users.role_of(claims["sub"])
        if role is None:
            raise ApiError(401, "revoked", "tài khoản không còn hiệu lực", {"WWW-Authenticate": "Bearer"})
        return Principal(claims["sub"], role, ip)

    def need(request: Request, minimum: str) -> Principal:
        header = request.headers.get("authorization", "")
        if not header.lower().startswith("bearer "):
            raise ApiError(401, "unauthorized", "thiếu token (Authorization: Bearer ...)", {"WWW-Authenticate": "Bearer"})
        ip = request.client.host if request.client else ""
        p = principal_from_token(header[7:].strip(), ip)
        if not role_at_least(p.role, minimum):
            audit.record(p.user, p.role, f"{request.method} {request.url.path}", "", "forbidden", ip)
            raise ApiError(403, "forbidden", f"cần vai trò {minimum} trở lên (bạn là {p.role})")
        return p

    async def body_of(request: Request) -> dict:
        raw = await request.body()
        if len(raw) > MAX_BODY:
            raise ApiError(413, "too_large", "body quá lớn")
        try:
            data = json.loads(raw or b"{}")
        except ValueError:
            raise ApiError(400, "bad_json", "body không phải JSON") from None
        if not isinstance(data, dict):
            raise ApiError(400, "bad_json", "body phải là một object JSON")
        return data

    def full_state() -> dict:
        snap = bridge.snapshot()
        snap["robot"] = snap.get("robot") or cfg.robot_name
        snap["control"] = {"holder": lease.info(clock())}
        lim = cfg.limits
        snap["limits"] = {"max_linear": lim.max_linear, "max_reverse": lim.max_reverse, "max_angular": lim.max_angular,
                          "teleop_timeout_s": lim.timeout_s}
        return snap

    # -- public ----------------------------------------------------------------------------------------
    @app.get("/api/v1/health")
    async def health():
        return {"status": "ok", "version": __version__, "robot_connected": bool(bridge.connected())}

    @app.post("/api/v1/auth/login")
    async def login(request: Request):
        data = await body_of(request)
        username, password = data.get("username"), data.get("password")
        if not isinstance(username, str) or not isinstance(password, str):
            raise ApiError(400, "bad_request", "cần username và password (chuỗi)")
        ip = request.client.host if request.client else ""
        key = f"{ip}|{username}"
        try:
            limiter.check(key)
        except AuthError as exc:
            raise ApiError(429, "locked", exc.message, {"Retry-After": str(int(exc.retry_after) + 1)}) from None
        role = await run_in_threadpool(users.verify, username, password)
        if role is None:
            limiter.fail(key)
            audit.record(username[:32], "", "login", "", "denied", ip)
            raise ApiError(401, "invalid_credentials", "sai tên đăng nhập hoặc mật khẩu")
        limiter.success(key)
        token, exp = tokens.issue(username, role)
        audit.record(username, role, "login", "", "ok", ip)
        return {"access_token": token, "token_type": "bearer", "role": role, "user": username,
                "expires_in": int(tokens.ttl_s), "robot": cfg.robot_name}

    @app.get("/api/v1/auth/me")
    async def me(request: Request):
        p = need(request, "viewer")
        return {"user": p.user, "role": p.role}

    # -- read ---------------------------------------------------------------------------------------------
    @app.get("/api/v1/robot/state")
    async def robot_state(request: Request):
        need(request, "viewer")
        return await run_in_threadpool(full_state)

    @app.get("/api/v1/map/meta")
    async def map_meta(request: Request):
        need(request, "viewer")
        m = await run_in_threadpool(bridge.map_png)
        if m is None:
            raise ApiError(404, "no_map", "robot chưa có bản đồ")
        return m[1]

    @app.get("/api/v1/map/image")
    async def map_image(request: Request):
        need(request, "viewer")
        m = await run_in_threadpool(bridge.map_png)
        if m is None:
            raise ApiError(404, "no_map", "robot chưa có bản đồ")
        png, meta = m
        etag = f'"{meta.get("version", "0")}"'
        if request.headers.get("if-none-match") == etag:
            return Response(status_code=304)
        return Response(png, media_type="image/png", headers={"ETag": etag, "Cache-Control": "private, max-age=0, must-revalidate"})

    @app.get("/api/v1/errors")
    async def errors(request: Request):
        need(request, "viewer")
        lang = request.query_params.get("lang", "vi")
        try:
            limit = max(1, min(500, int(request.query_params.get("limit", "50"))))
        except ValueError:
            raise ApiError(400, "bad_request", "limit phải là số") from None
        snap = await run_in_threadpool(bridge.snapshot)
        active = []
        for e in snap["errors"]["active"]:
            info = await run_in_threadpool(bridge.catalog_entry, e["code"], lang)
            active.append({**e, "info": info})
        recent = await run_in_threadpool(bridge.recent_errors, limit)
        return {"active": active, "recent": recent}

    @app.get("/api/v1/errors/catalog/{code}")
    async def catalog(code: str, request: Request):
        need(request, "viewer")
        entry = await run_in_threadpool(bridge.catalog_entry, code.upper(), request.query_params.get("lang", "vi"))
        if entry is None:
            raise ApiError(404, "unknown_error", f"không có mã lỗi {code}")
        return entry

    @app.get("/api/v1/config/info")
    async def config_info(request: Request):
        need(request, "viewer")
        return (await run_in_threadpool(bridge.snapshot))["config"]

    @app.get("/api/v1/comm/health")
    async def comm_health(request: Request):
        need(request, "viewer")
        return {"links": (await run_in_threadpool(bridge.snapshot))["comm"]}

    @app.get("/api/v1/audit")
    async def audit_tail(request: Request):
        need(request, "engineer")
        try:
            limit = max(1, min(500, int(request.query_params.get("limit", "50"))))
        except ValueError:
            raise ApiError(400, "bad_request", "limit phải là số") from None
        return {"entries": audit.tail(limit)}

    # -- commands -----------------------------------------------------------------------------------------
    @app.post("/api/v1/mode")
    async def set_mode(request: Request):
        p = need(request, "operator")
        mode = (await body_of(request)).get("mode")
        if mode not in SETTABLE_MODES:
            raise ApiError(400, "bad_request", f"mode phải là một trong {list(SETTABLE_MODES)}")
        if mode == "MAINTENANCE" and not role_at_least(p.role, "engineer"):
            audit.record(p.user, p.role, "mode", mode, "forbidden", p.ip)
            raise ApiError(403, "forbidden", "MAINTENANCE chỉ dành cho Engineer")
        ok, reason = await run_in_threadpool(bridge.set_mode, MODE_VALUE[mode], p.who)
        audit.record(p.user, p.role, "mode", mode, "ok" if ok else f"refused: {reason}", p.ip)
        if not ok:
            raise ApiError(409, "refused", reason or "robot từ chối đổi chế độ")
        return {"accepted": True, "mode": mode}

    @app.post("/api/v1/estop/soft")
    async def soft_estop(request: Request):
        p = need(request, "viewer")                       # anyone who can see the robot may STOP it
        engage = (await body_of(request)).get("engage")
        if not isinstance(engage, bool):
            raise ApiError(400, "bad_request", "engage phải là true hoặc false")
        if not engage and not role_at_least(p.role, "operator"):
            audit.record(p.user, p.role, "estop_release", "", "forbidden", p.ip)
            raise ApiError(403, "forbidden", "chỉ Operator trở lên được nhả E-stop mềm")
        ok, reason = await run_in_threadpool(bridge.soft_estop, engage, p.who)
        audit.record(p.user, p.role, "estop_engage" if engage else "estop_release", "", "ok" if ok else f"refused: {reason}", p.ip)
        if not ok:
            raise ApiError(409, "refused", reason or "robot từ chối")
        if engage:
            teleop.clear()
            bridge.publish_teleop(0.0, 0.0)
        return {"accepted": True, "engaged": engage, "note": reason}

    @app.post("/api/v1/errors/{code}/ack")
    async def ack(code: str, request: Request):
        p = need(request, "operator")
        ok, reason = await run_in_threadpool(bridge.ack_error, code.upper(), p.who)
        audit.record(p.user, p.role, "ack_error", code.upper(), "ok" if ok else f"refused: {reason}", p.ip)
        if not ok:
            raise ApiError(409, "refused", reason or "không xác nhận được")
        return {"accepted": True, "code": code.upper()}

    for method in ("get", "post", "delete"):
        async def _missions(request: Request):
            need(request, "viewer")
            raise ApiError(501, "not_implemented", "quản lý nhiệm vụ chưa có (chờ node agv_mission)")
        getattr(app, method)("/api/v1/missions")(_missions)

    # -- WebSocket helpers -----------------------------------------------------------------------------------
    async def ws_auth(ws: WebSocket, minimum: str):
        """First frame must be {"type":"auth","token":...}. Returns (Principal, first frame) or None (closed)."""
        await ws.accept()
        try:
            first = json.loads(await asyncio.wait_for(ws.receive_text(), cfg.ws_auth_timeout_s))
            if first.get("type") != "auth":
                raise ValueError
            p = principal_from_token(str(first.get("token", "")), ws.client.host if ws.client else "")
            if not role_at_least(p.role, minimum):
                await ws.send_json({"type": "error", "code": "forbidden", "message": f"cần vai trò {minimum}"})
                await ws.close(4403)
                return None
            return p, first
        except (ValueError, asyncio.TimeoutError, ApiError, WebSocketDisconnect):
            try:
                await ws.send_json({"type": "error", "code": "unauthorized", "message": "token sai hoặc thiếu"})
                await ws.close(4401)
            except Exception:
                pass
            return None

    @app.websocket("/api/v1/stream")
    async def stream(ws: WebSocket):
        auth = await ws_auth(ws, "viewer")
        if auth is None:
            return
        p, _ = auth
        await ws.send_json({"type": "hello", "user": p.user, "role": p.role, "robot": cfg.robot_name})
        last_event = (await run_in_threadpool(bridge.events_since, 1 << 62))[0]      # only events from now on

        async def sender():
            nonlocal last_event
            period = 1.0 / max(0.5, cfg.stream_hz)
            while True:
                await ws.send_json({"type": "state", "data": await run_in_threadpool(full_state)})
                last_event, events = await run_in_threadpool(bridge.events_since, last_event)
                for ev in events:
                    await ws.send_json({"type": "event", "data": ev})
                await asyncio.sleep(period)

        async def receiver():
            while True:
                msg = json.loads(await ws.receive_text())
                if msg.get("type") == "ping":
                    await ws.send_json({"type": "pong", "t": msg.get("t")})

        await _run_pair(ws, sender(), receiver())

    @app.websocket("/api/v1/teleop")
    async def teleop_ws(ws: WebSocket):
        auth = await ws_auth(ws, "operator")
        if auth is None:
            return
        p, first = auth
        sid = uuid.uuid4().hex[:12]
        ok, why = lease.acquire(sid, p.user, p.role, clock(), force=bool(first.get("force")))
        if not ok:
            audit.record(p.user, p.role, "teleop_denied", why, "denied", p.ip)
            await ws.send_json({"type": "denied", "reason": why})
            await ws.close(4409)
            return
        teleop.reset()
        audit.record(p.user, p.role, "teleop_start", "force" if first.get("force") else "", "ok", p.ip)
        await ws.send_json({"type": "granted", "session": sid, "timeout_s": cfg.limits.timeout_s})
        notices = {"mode": 0.0, "override": 0.0}

        async def sender():
            seen_stale = state["stale_notice"]
            while True:
                now = clock()
                if not lease.is_holder(sid, now) and lease.holder(now) is not None:
                    await ws.send_json({"type": "revoked", "reason": "taken_over"})
                    return
                if state["stale_notice"] != seen_stale:
                    seen_stale = state["stale_notice"]
                    await ws.send_json({"type": "stale", "message": "không nhận được lệnh, robot đã dừng"})
                snap = await run_in_threadpool(bridge.snapshot)
                await ws.send_json({"type": "hb", "mode": snap["mode"]["name"], "drivable": snap["mode"]["value"] in DRIVABLE_MODES})
                await asyncio.sleep(0.2)

        async def receiver():
            while True:
                try:
                    frame = json.loads(await ws.receive_text())
                except ValueError:
                    await ws.send_json({"type": "error", "code": "bad_frame", "message": "không phải JSON"})
                    continue
                if isinstance(frame, dict) and frame.get("type") == "release":
                    return
                now = clock()
                snap = await run_in_threadpool(bridge.snapshot)
                if snap["mode"]["value"] not in DRIVABLE_MODES:
                    teleop.clear()
                    if now - notices["mode"] > 1.0:
                        notices["mode"] = now
                        await ws.send_json({"type": "error", "code": "mode", "message": f"chế độ {snap['mode']['name']} không cho lái tay"})
                    continue
                accepted, err = teleop.feed(sid, frame, now)
                if not accepted:
                    if err != "stale_seq":
                        await ws.send_json({"type": "error", "code": err, "message": "khung điều khiển không hợp lệ"})
                    continue
                if not lease.beat(sid, now):
                    return
                cmd = teleop.command(now)
                await run_in_threadpool(bridge.publish_teleop, cmd.vx, cmd.wz)
                if cmd.override:
                    if role_at_least(p.role, "engineer"):
                        if now - state["last_override_pub"] >= 0.2:
                            state["last_override_pub"] = now
                            await run_in_threadpool(bridge.publish_override, True)
                    elif now - notices["override"] > 2.0:
                        notices["override"] = now
                        await ws.send_json({"type": "error", "code": "forbidden", "message": "chỉ Engineer được tắt vùng safety"})

        try:
            await _run_pair(ws, sender(), receiver())
        finally:
            # Synchronous on purpose: no await here, so this runs even when the task is being cancelled
            # (server shutdown, dropped connection) - the explicit zero must never be skipped.
            lease.release(sid)
            teleop.clear()
            try:
                bridge.publish_teleop(0.0, 0.0)
            except Exception:                                    # noqa: BLE001
                pass
            audit.record(p.user, p.role, "teleop_end", "", "ok", p.ip)

    # -- the web client + the contract --------------------------------------------------------------------------
    if cfg.serve_static:
        @app.get("/")
        async def index():
            return FileResponse(os.path.join(STATIC_DIR, "index.html"), media_type="text/html",
                                headers={"Cache-Control": "no-cache"})

        @app.get("/manifest.json")
        async def manifest_file():
            return FileResponse(os.path.join(STATIC_DIR, "manifest.json"), media_type="application/manifest+json")

        @app.get("/sw.js")
        async def sw_file():
            return FileResponse(os.path.join(STATIC_DIR, "sw.js"), media_type="application/javascript",
                                headers={"Cache-Control": "no-cache"})

        @app.get("/icon-192.png")
        async def icon192_file():
            return FileResponse(os.path.join(STATIC_DIR, "icon-192.png"), media_type="image/png")

        @app.get("/icon-512.png")
        async def icon512_file():
            return FileResponse(os.path.join(STATIC_DIR, "icon-512.png"), media_type="image/png")

        @app.get("/api/v1/openapi.yaml")
        async def openapi_file():
            return FileResponse(os.path.join(STATIC_DIR, "openapi.yaml"), media_type="application/yaml")

    return app


async def _run_pair(ws: WebSocket, sender, receiver) -> None:
    """Run the two halves of a WebSocket; when one ends (client left, error, revoked) stop the other and close."""
    tasks = [asyncio.ensure_future(sender), asyncio.ensure_future(receiver)]
    try:
        await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
    finally:
        for t in tasks:
            t.cancel()
        for t in tasks:
            try:
                await t
            except (asyncio.CancelledError, WebSocketDisconnect, RuntimeError, ValueError):
                pass
            except Exception:
                pass
        try:
            await ws.close()
        except Exception:
            pass
