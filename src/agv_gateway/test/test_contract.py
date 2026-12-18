"""The contract (static/openapi.yaml) matches the code, and the web client matches the contract.   python3 test/test_contract.py"""
import filecmp
import os
import re
import shutil
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG); sys.path.insert(0, HERE)
STATIC = os.path.join(PKG, "agv_gateway", "static")
SPEC = yaml.safe_load(open(os.path.join(STATIC, "openapi.yaml"), encoding="utf-8"))
HTML = open(os.path.join(STATIC, "index.html"), encoding="utf-8").read()
JS = re.search(r"<script>(.*?)</script>", HTML, re.S).group(1)


def spec_operations():
    return {(m.upper(), p) for p, ops in SPEC["paths"].items() for m in ops if m in ("get", "post", "put", "delete", "patch")}


def app():
    import test_api
    return test_api.make().app


def test_routes_and_spec_describe_the_same_api():
    a = app()
    http, sockets = set(), set()
    for r in a.routes:
        path = getattr(r, "path", "")
        if not path.startswith("/api/"):
            continue
        methods = getattr(r, "methods", None)
        if methods is None:
            sockets.add(path)
        else:
            http |= {(m, path) for m in methods if m not in ("HEAD", "OPTIONS")}
    assert http == spec_operations(), (http ^ spec_operations())
    assert sockets == set(SPEC["x-websockets"]), sockets ^ set(SPEC["x-websockets"])


def test_the_copy_in_docs_is_the_same_file():
    assert filecmp.cmp(os.path.join(STATIC, "openapi.yaml"), os.path.join(PKG, "docs", "gateway.openapi.yaml"), shallow=False)


def test_every_websocket_message_the_server_sends_is_documented():
    src = open(os.path.join(PKG, "agv_gateway", "api.py"), encoding="utf-8").read()
    sent = set(re.findall(r'"type":\s*"(\w+)"', src)) - {"auth"}
    text = "".join(v["protocol"] for v in SPEC["x-websockets"].values())
    text = re.sub(r"\s+", "", text)
    missing = {t for t in sent if f'"type":"{t}"' not in text}
    assert not missing, f"undocumented WebSocket messages: {missing}"


def test_the_web_client_only_calls_endpoints_that_exist():
    patterns = [re.compile("^" + re.sub(r"\\\{[^}]+\\\}", "[^/]+", re.escape(p)) + r"(\?.*)?$") for p in SPEC["paths"]]
    prefixes = [p.split("{")[0] for p in SPEC["paths"] if "{" in p]
    calls = set(re.findall(r"'(/api/v1/[^']*)'", JS))
    for needed in ("/api/v1/auth/login", "/api/v1/stream", "/api/v1/teleop", "/api/v1/mode", "/api/v1/estop/soft"):
        assert needed in calls, f"the web client does not use {needed}"
    for c in calls:
        ok = any(rx.match(c) for rx in patterns) or any(c.startswith(pre) for pre in prefixes if c.endswith("/")) \
            or c in SPEC["x-websockets"]
        assert ok, f"the web client calls {c} which is not in the contract"
    for ws_path in SPEC["x-websockets"]:
        assert ws_path in calls, f"the web client never opens {ws_path}"


def test_the_web_client_is_self_contained_and_its_javascript_is_valid():
    assert not re.findall(r"""(?:src|href)\s*=\s*["']https?://""", HTML), "no external script/style: the factory network has no Internet"
    assert "@import" not in HTML and "url(http" not in HTML and "localStorage" not in JS, "the token lives in sessionStorage only"
    ids_used = set(re.findall(r"\$\('([A-Za-z0-9_-]+)'\)", JS)); ids_have = set(re.findall(r'id="([A-Za-z0-9_-]+)"', HTML))
    assert ids_used <= ids_have, ids_used - ids_have
    assert "textContent" in JS and "innerHTML" not in JS, "robot text must never be inserted as HTML"
    node = shutil.which("node")
    if node:
        tmp = os.path.join(os.environ.get("TMPDIR", "/tmp"), "agv_client_check.js")
        open(tmp, "w", encoding="utf-8").write(JS)
        r = subprocess.run([node, "--check", tmp], capture_output=True, text=True)
        assert r.returncode == 0, r.stderr


def test_static_files_are_served():
    import test_api
    e = test_api.make()
    r = e.client.get("/")
    assert r.status_code == 200 and r.headers["content-type"].startswith("text/html") and "<title>AGV</title>" in r.text
    assert e.client.get("/api/v1/openapi.yaml").status_code == 200 and "openapi: 3.0.3" in e.client.get("/api/v1/openapi.yaml").text


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                  # noqa: BLE001
                import traceback; failed += 1; print("FAIL", name, "->", repr(exc)[:500]); traceback.print_exc(limit=3)
    sys.exit(1 if failed else 0)
