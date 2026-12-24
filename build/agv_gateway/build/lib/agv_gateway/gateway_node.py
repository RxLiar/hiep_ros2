"""gateway_node - starts the HTTPS/WSS server (uvicorn) next to the ROS 2 connection.

    ros2 launch agv_gateway gateway.launch.py robot:=BUSAN_AMR_01_RSA
    ros2 run agv_gateway gateway_node --fake      # no robot: a fake one, to develop or try the tablet/web client

Security (3-Layer RSA-2048):
  * Layer 1 (Transport): TLS 1.2+ RSA-2048 via tls_cert / tls_key (+ optional mTLS via tls_ca_cert & tls_require_client_cert).
  * Layer 2 (Auth/JWT):  RS256 (RSA-2048 + SHA-256) by default via jwt_private_key / jwt_public_key.
                         (Set jwt_alg:=HS256 only for legacy compatibility.)
  * Layer 3 (Client):    Android APK origin https://localhost allowed via allow_origins; control lease + 300 ms teleop watchdog.
"""
from __future__ import annotations

import argparse
import os
import ssl
import sys
import threading

from agv_gateway.api import GatewayConfig, create_app
from agv_gateway.audit import AuditLog
from agv_gateway.auth import TokenService, UserStore, load_or_create_secret
from agv_gateway.teleop import TeleopLimits

DEFAULTS = {
    "host": "0.0.0.0", "port": 8080,
    "tls_cert": "", "tls_key": "",
    "tls_ca_cert": "", "tls_require_client_cert": False,
    "robot_name": "AGV",
    "users_file": "~/.agv/gateway/users.json",
    "secret_file": "~/.agv/gateway/secret.key",
    "jwt_alg": "RS256",
    "jwt_private_key": "~/.agv/gateway/jwt_rsa_private.pem",
    "jwt_public_key": "~/.agv/gateway/jwt_rsa_public.pem",
    "audit_path": "~/.agv/gateway/audit.jsonl",
    "token_ttl_s": 3600.0,
    "allow_origins": ["https://localhost"],
    "max_linear_mps": 1.0, "max_reverse_mps": 0.5, "max_angular_rps": 0.8, "teleop_timeout_s": 0.3,
    "lease_timeout_s": 1.5, "stream_hz": 5.0, "db_path": "~/.agv/errors.db", "catalog_file": "",
    "odom_topic": "/odometry/filtered", "teleop_topic": "/cmd_vel_teleop", "pose_topic": "/amcl_pose",
}


def build_token_service(p: dict) -> TokenService:
    alg = str(p.get("jwt_alg", "RS256")).upper().strip()
    ttl = float(p["token_ttl_s"])
    if alg == "RS256":
        return TokenService.from_rsa_files(
            private_key_path=p["jwt_private_key"],
            public_key_path=p.get("jwt_public_key") or None,
            ttl_s=ttl,
        )
    if alg == "HS256":
        return TokenService(load_or_create_secret(p["secret_file"]), ttl_s=ttl, alg="HS256")
    raise ValueError(f"Unsupported jwt_alg: {alg!r} (expected RS256 or HS256)")


def build_app(p: dict, bridge):
    users = UserStore(p["users_file"])
    tokens = build_token_service(p)
    audit = AuditLog(p["audit_path"])
    raw_origins = p.get("allow_origins") or []
    if isinstance(raw_origins, str):
        origins = [o.strip() for o in raw_origins.split(",") if o.strip()]
    else:
        origins = [str(o).strip() for o in raw_origins if str(o).strip()]
    cfg = GatewayConfig(
        robot_name=p["robot_name"], stream_hz=float(p["stream_hz"]), lease_timeout_s=float(p["lease_timeout_s"]),
        allow_origins=origins,
        limits=TeleopLimits(float(p["max_linear_mps"]), float(p["max_reverse_mps"]), float(p["max_angular_rps"]),
                            float(p["teleop_timeout_s"])))
    return create_app(cfg, bridge, users, tokens, audit), users


def serve(app, p: dict) -> None:
    import uvicorn
    kw: dict = {}
    if p["tls_cert"] and p["tls_key"]:
        kw["ssl_certfile"] = os.path.expanduser(p["tls_cert"])
        kw["ssl_keyfile"] = os.path.expanduser(p["tls_key"])
        kw["ssl_version"] = ssl.PROTOCOL_TLS_SERVER
        if p.get("tls_ca_cert"):
            kw["ssl_ca_certs"] = os.path.expanduser(p["tls_ca_cert"])
            if bool(p.get("tls_require_client_cert", False)):
                kw["ssl_cert_reqs"] = ssl.CERT_REQUIRED
    uvicorn.run(app, host=p["host"], port=int(p["port"]), log_level="info", ws_ping_interval=10, ws_ping_timeout=10, **kw)


def main_fake(argv) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--data-dir", default="~/.agv/gateway-fake")
    ap.add_argument("--tls-cert", default="")
    ap.add_argument("--tls-key", default="")
    ap.add_argument("--jwt-alg", default="RS256", choices=["RS256", "HS256"])
    a, _ = ap.parse_known_args(argv)
    from agv_gateway.bridge import FakeBridge
    d = a.data_dir
    p = dict(
        DEFAULTS,
        host=a.host, port=a.port,
        tls_cert=a.tls_cert, tls_key=a.tls_key,
        jwt_alg=a.jwt_alg,
        robot_name="BUSAN_AMR_FAKE",
        users_file=f"{d}/users.json",
        secret_file=f"{d}/secret.key",
        jwt_private_key=f"{d}/jwt_rsa_private.pem",
        jwt_public_key=f"{d}/jwt_rsa_public.pem",
        audit_path=f"{d}/audit.jsonl",
    )
    bridge = FakeBridge("BUSAN_AMR_FAKE")
    bridge.state["pose"] = {"x": 1.0, "y": 2.0, "yaw": 0.5, "frame": "map"}
    bridge.state["battery"] = {"percent": 76.0, "voltage": 25.4}
    bridge.state["safety"]["state"] = "ok"
    app, users = build_app(p, bridge)
    if users.is_empty():
        users.add("demo", "demo-demo-1", "engineer")
        print("FAKE robot. User created: demo / demo-demo-1 (engineer)")
    scheme = "https" if (a.tls_cert and a.tls_key) else "http"
    print(f"Open {scheme}://{a.host}:{a.port}/ (JWT={a.jwt_alg})")
    serve(app, p)


def main(args=None) -> None:
    argv = list(sys.argv[1:] if args is None else args)
    if "--fake" in argv:
        return main_fake(argv)
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from agv_gateway.ros_bridge import RosBridge
    rclpy.init(args=args)
    node = Node("agv_gateway")
    for key, default in DEFAULTS.items():
        node.declare_parameter(key, default)
    p = {key: node.get_parameter(key).value for key in DEFAULTS}
    catalog = error_log = None
    try:
        from agv_diagnostics.catalog import load_catalog
        from agv_diagnostics.error_log import ErrorLog
        catalog = load_catalog(p["catalog_file"] or None)
        error_log = ErrorLog(p["db_path"])
    except Exception as exc:                                                       # noqa: BLE001
        node.get_logger().warning(f"error catalog/history not available in the web client: {exc}")
    bridge = RosBridge(node, p["robot_name"], p["odom_topic"], p["teleop_topic"], p["pose_topic"], catalog, error_log)
    app, users = build_app(p, bridge)
    if users.is_empty():
        node.get_logger().warning("Chưa có người dùng nào: chạy `ros2 run agv_gateway agv_gateway_users add <tên> --role engineer`")
    if not (p["tls_cert"] and p["tls_key"]):
        node.get_logger().warning("Gateway chạy KHÔNG mã hóa (HTTP). Chạy scripts/generate_rsa_certs.sh và đặt tls_cert + tls_key để bật HTTPS RSA-2048")
    else:
        mtls_txt = " + mTLS" if (p.get("tls_ca_cert") and p.get("tls_require_client_cert")) else ""
        node.get_logger().info(f"Gateway security active: HTTPS TLS{mtls_txt}, JWT={p['jwt_alg']}")
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        serve(app, p)
    finally:
        bridge.publish_teleop(0.0, 0.0)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
