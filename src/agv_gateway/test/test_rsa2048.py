"""Tests for 3-layer RSA-2048 security: RS256 JWT, key permissions, SPKI pin, and Android/PWA static invariants."""
import json
import os
import re
import stat
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)

from agv_gateway import auth


class Clock:
    def __init__(self, t=2000.0):
        self.t = t

    def __call__(self):
        return self.t


def test_rsa2048_keypair_generation_and_permissions():
    d = tempfile.mkdtemp()
    priv_p = os.path.join(d, "certs", "jwt_rsa_private.pem")
    pub_p = os.path.join(d, "certs", "jwt_rsa_public.pem")
    priv, pub = auth.load_or_create_rsa_keypair(priv_p, pub_p)
    assert priv.key_size == 2048
    assert stat.S_IMODE(os.stat(priv_p).st_mode) == 0o600, "private key must be 0600"
    assert os.path.isfile(pub_p)
    # Reload must return the exact same key
    priv2, pub2 = auth.load_or_create_rsa_keypair(priv_p, pub_p)
    assert auth.public_key_spki_pin_sha256(pub) == auth.public_key_spki_pin_sha256(pub2)


def test_rs256_issue_verify_and_attack_resistance():
    d = tempfile.mkdtemp()
    priv_p = os.path.join(d, "jwt_priv.pem")
    pub_p = os.path.join(d, "jwt_pub.pem")
    clock = Clock(5000.0)

    issuer = auth.TokenService.from_rsa_files(priv_p, pub_p, ttl_s=120.0, clock=clock)
    assert issuer.alg == "RS256"
    token, exp = issuer.issue("hiep", "engineer")
    assert exp == 5120.0

    # 1) Normal verify on issuer
    claims = issuer.verify(token)
    assert claims["sub"] == "hiep" and claims["role"] == "engineer"

    # 2) Public-key-only verification (15-20 robot deployment model)
    robot_verifier = auth.TokenService.from_rsa_files(public_key_path=pub_p, ttl_s=120.0, clock=clock, verify_only=True)
    assert robot_verifier.verify(token)["sub"] == "hiep"
    try:
        robot_verifier.issue("hiep", "engineer")
        raise AssertionError("verify_only node must not be able to issue tokens")
    except auth.AuthError as exc:
        assert exc.code == "verify_only"

    # 3) Algorithm confusion attack: HS256 token signed with public key PEM must be REJECTED
    head_b64, payload_b64, sig_b64 = token.split(".")
    pub_pem_bytes = open(pub_p, "rb").read()
    hs_attacker = auth.TokenService(pub_pem_bytes, ttl_s=120.0, clock=clock, alg="HS256")
    forged_hs, _ = hs_attacker.issue("hiep", "engineer")
    for bad in (
        forged_hs,
        f"{auth._b64(json.dumps({'alg': 'none', 'typ': 'JWT'}).encode())}.{payload_b64}.",
        f"{head_b64}.{payload_b64}.{sig_b64[:-2]}AA",
        "not.a.jwt",
    ):
        try:
            issuer.verify(bad)
            raise AssertionError(f"Expected rejection for {bad[:30]}")
        except auth.AuthError as exc:
            assert exc.code == "invalid_token"

    # 4) Different RSA-2048 keypair must be rejected
    other = auth.TokenService.from_rsa_files(os.path.join(d, "other.pem"), ttl_s=120.0, clock=clock)
    try:
        other.verify(token)
        raise AssertionError("token signed by another RSA key must fail")
    except auth.AuthError as exc:
        assert exc.code == "invalid_token"

    # 5) Expiry & revocation
    clock.t = 5121.0
    try:
        issuer.verify(token)
        raise AssertionError("expired token must fail")
    except auth.AuthError as exc:
        assert exc.code == "expired"

    clock.t = 5200.0
    fresh, _ = issuer.issue("an", "operator")
    issuer.revoke_user("an")
    clock.t = 5201.0
    try:
        issuer.verify(fresh)
        raise AssertionError("revoked token must fail")
    except auth.AuthError as exc:
        assert exc.code == "revoked"


def test_static_android_and_pwa_invariants():
    static = os.path.join(PKG, "agv_gateway", "static")
    html = open(os.path.join(static, "index.html"), encoding="utf-8").read()
    js = re.search(r"<script>(.*?)</script>", html, re.S).group(1)

    assert "<title>AGV</title>" in html
    assert not re.findall(r"""(?:src|href)\s*=\s*["']https?://""", html), "no external CDN links"
    assert "@import" not in html and "url(http" not in html
    assert "localStorage" not in js, "tokens must stay in sessionStorage only"
    assert "textContent" in js and "innerHTML" not in js, "XSS-safe textContent only"
    ids_used = set(re.findall(r"\$\('([A-Za-z0-9_-]+)'\)", js))
    ids_have = set(re.findall(r'id="([A-Za-z0-9_-]+)"', html))
    assert ids_used <= ids_have, f"missing HTML ids: {ids_used - ids_have}"

    manifest = json.loads(open(os.path.join(static, "manifest.json"), encoding="utf-8").read())
    assert manifest["display"] == "standalone" and len(manifest["icons"]) >= 2
    for icon in ("icon-192.png", "icon-512.png"):
        data = open(os.path.join(static, icon), "rb").read()
        assert data[:8] == b"\x89PNG\r\n\x1a\n", f"{icon} is not a valid PNG"


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print("ok  ", name)
            except Exception as exc:
                import traceback
                failed += 1
                print("FAIL", name, "->", repr(exc))
                traceback.print_exc(limit=4)
    sys.exit(1 if failed else 0)
