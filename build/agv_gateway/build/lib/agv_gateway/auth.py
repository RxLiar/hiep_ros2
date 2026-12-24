"""auth.py - users, passwords, tokens (RS256 RSA-2048 & HS256) and login throttling.

* Passwords: PBKDF2-HMAC-SHA256 with a random salt, stored as  pbkdf2_sha256$<iterations>$<salt>$<hash>.
* Tokens: signed JWT with sub / role / iat / exp / jti.
    - RS256 (RSA-2048 + SHA-256 PKCS#1 v1.5): recommended default for multi-robot fleets and Android tablets.
      Private key stays on the issuing gateway/auth server (0600); robots can verify with public key only.
    - HS256 (HMAC-SHA256): retained for backwards compatibility with existing unit tests.
  Algorithm is strictly pinned server-side (alg=none and algorithm-confusion attacks are always rejected).
* Roles: viewer (look) < operator (drive, change mode, acknowledge) < engineer (maintenance, override, take over).
"""
from __future__ import annotations

import base64
import hashlib
import hmac
import json
import os
import re
import secrets
import tempfile
import threading
import time

ROLES = ("viewer", "operator", "engineer")
RANK = {r: i for i, r in enumerate(ROLES)}
USERNAME_RE = re.compile(r"^[a-z0-9][a-z0-9_.-]{1,31}$")
PBKDF2_ITERATIONS = 200_000
MIN_RSA_BITS = 2048


class AuthError(Exception):
    def __init__(self, code: str, message: str, retry_after: float = 0.0):
        super().__init__(message)
        self.code, self.message, self.retry_after = code, message, retry_after


def role_at_least(role: str, minimum: str) -> bool:
    return RANK.get(role, -1) >= RANK[minimum]


# -- passwords ---------------------------------------------------------------------------------
def hash_password(password: str, iterations: int = PBKDF2_ITERATIONS) -> str:
    salt = secrets.token_bytes(16)
    digest = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt, iterations)
    return f"pbkdf2_sha256${iterations}${_b64(salt)}${_b64(digest)}"


def verify_password(password: str, stored: str) -> bool:
    try:
        scheme, iterations, salt, digest = stored.split("$")
        if scheme != "pbkdf2_sha256":
            return False
        got = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), _unb64(salt), int(iterations))
        return hmac.compare_digest(got, _unb64(digest))
    except (ValueError, TypeError):
        return False


def _b64(data: bytes) -> str:
    return base64.urlsafe_b64encode(data).rstrip(b"=").decode("ascii")


def _unb64(text: str) -> bytes:
    return base64.urlsafe_b64decode(text + "=" * (-len(text) % 4))


# -- users -----------------------------------------------------------------------------------
class UserStore:
    """users.json:  {"users": {"hiep": {"role": "engineer", "password_hash": "...", "disabled": false}}}"""

    def __init__(self, path: str, iterations: int = PBKDF2_ITERATIONS):
        self.path = os.path.expanduser(path)
        self.iterations = iterations
        self._lock = threading.Lock()
        self._users: dict[str, dict] = {}
        self._dummy = hash_password("dummy-password-for-timing", iterations)
        self.load()

    def load(self) -> None:
        with self._lock:
            try:
                with open(self.path, "r", encoding="utf-8") as fh:
                    self._users = dict(json.load(fh).get("users", {}))
            except FileNotFoundError:
                self._users = {}
            except (ValueError, AttributeError):
                raise AuthError("config", f"{self.path}: file người dùng bị hỏng") from None

    def _save(self) -> None:
        os.makedirs(os.path.dirname(os.path.abspath(self.path)), mode=0o700, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=".users.", dir=os.path.dirname(os.path.abspath(self.path)))
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                json.dump({"users": self._users}, fh, ensure_ascii=False, indent=2)
            os.chmod(tmp, 0o600)
            os.replace(tmp, self.path)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)

    @staticmethod
    def _check(name: str, role: str | None = None, password: str | None = None) -> None:
        if not USERNAME_RE.match(name or ""):
            raise AuthError("invalid", "tên đăng nhập: 2–32 ký tự chữ thường, số, '_', '.', '-'")
        if role is not None and role not in ROLES:
            raise AuthError("invalid", f"vai trò phải là một trong {list(ROLES)}")
        if password is not None and len(password) < 8:
            raise AuthError("invalid", "mật khẩu phải có ít nhất 8 ký tự")

    def add(self, name: str, password: str, role: str) -> None:
        self._check(name, role, password)
        with self._lock:
            if name in self._users:
                raise AuthError("exists", f"người dùng '{name}' đã tồn tại")
            self._users[name] = {"role": role, "password_hash": hash_password(password, self.iterations), "disabled": False}
            self._save()

    def set_password(self, name: str, password: str) -> None:
        self._check(name, None, password)
        with self._lock:
            if name not in self._users:
                raise AuthError("unknown", f"không có người dùng '{name}'")
            self._users[name]["password_hash"] = hash_password(password, self.iterations)
            self._save()

    def set_disabled(self, name: str, disabled: bool) -> None:
        with self._lock:
            if name not in self._users:
                raise AuthError("unknown", f"không có người dùng '{name}'")
            self._users[name]["disabled"] = bool(disabled)
            self._save()

    def verify(self, name: str, password: str) -> str | None:
        """Role when name + password are right and the account is enabled, else None (same time either way)."""
        with self._lock:
            user = self._users.get(name)
        stored = user["password_hash"] if user else self._dummy
        ok = verify_password(password, stored)
        return user["role"] if (user and ok and not user.get("disabled")) else None

    def list(self) -> list[dict]:
        with self._lock:
            return [{"name": n, "role": u["role"], "disabled": bool(u.get("disabled"))} for n, u in sorted(self._users.items())]

    def exists(self, name: str) -> bool:
        with self._lock:
            u = self._users.get(name)
            return bool(u and not u.get("disabled"))

    def role_of(self, name: str) -> str | None:
        with self._lock:
            u = self._users.get(name)
            return u["role"] if u and not u.get("disabled") else None

    def is_empty(self) -> bool:
        with self._lock:
            return not self._users


def load_or_create_secret(path: str) -> bytes:
    path = os.path.expanduser(path)
    try:
        with open(path, "rb") as fh:
            data = fh.read()
        if len(data) >= 32:
            return data
    except FileNotFoundError:
        pass
    os.makedirs(os.path.dirname(os.path.abspath(path)), mode=0o700, exist_ok=True)
    data = secrets.token_bytes(48)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "wb") as fh:
        fh.write(data)
    return data


# -- RSA-2048 key management (for JWT RS256) --------------------------------------------------
def _require_cryptography():
    try:
        from cryptography.exceptions import InvalidSignature
        from cryptography.hazmat.primitives import hashes, serialization
        from cryptography.hazmat.primitives.asymmetric import padding, rsa
        return rsa, hashes, padding, serialization, InvalidSignature
    except ImportError as exc:
        raise RuntimeError(
            "JWT RS256 (RSA-2048) requires python3-cryptography: sudo apt install python3-cryptography"
        ) from exc


def load_or_create_rsa_keypair(
    private_key_path: str,
    public_key_path: str | None = None,
    key_size: int = MIN_RSA_BITS,
):
    """Load an existing RSA (>=2048-bit) keypair or generate a new one (private=0600, public=0644)."""
    if key_size < MIN_RSA_BITS:
        raise ValueError(f"RSA key_size must be >= {MIN_RSA_BITS}")
    rsa, _hashes, _padding, serialization, _inv = _require_cryptography()

    priv_path = os.path.expanduser(private_key_path)
    pub_path = os.path.expanduser(public_key_path) if public_key_path else (priv_path + ".pub")

    if os.path.exists(priv_path):
        with open(priv_path, "rb") as fh:
            private_key = serialization.load_pem_private_key(fh.read(), password=None)
        if not isinstance(private_key, rsa.RSAPrivateKey) or private_key.key_size < MIN_RSA_BITS:
            raise ValueError(f"{priv_path}: phải là khóa RSA >= {MIN_RSA_BITS} bit")
        public_key = private_key.public_key()
        if not os.path.exists(pub_path):
            pub_pem = public_key.public_bytes(
                serialization.Encoding.PEM,
                serialization.PublicFormat.SubjectPublicKeyInfo,
            )
            os.makedirs(os.path.dirname(os.path.abspath(pub_path)), mode=0o700, exist_ok=True)
            with open(pub_path, "wb") as fh:
                fh.write(pub_pem)
            os.chmod(pub_path, 0o644)
        return private_key, public_key

    os.makedirs(os.path.dirname(os.path.abspath(priv_path)), mode=0o700, exist_ok=True)
    private_key = rsa.generate_private_key(public_exponent=65537, key_size=key_size)
    public_key = private_key.public_key()

    priv_pem = private_key.private_bytes(
        serialization.Encoding.PEM,
        serialization.PrivateFormat.PKCS8,
        serialization.NoEncryption(),
    )
    pub_pem = public_key.public_bytes(
        serialization.Encoding.PEM,
        serialization.PublicFormat.SubjectPublicKeyInfo,
    )

    fd = os.open(priv_path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "wb") as fh:
        fh.write(priv_pem)
    os.chmod(priv_path, 0o600)

    os.makedirs(os.path.dirname(os.path.abspath(pub_path)), mode=0o700, exist_ok=True)
    with open(pub_path, "wb") as fh:
        fh.write(pub_pem)
    os.chmod(pub_path, 0o644)
    return private_key, public_key


def load_rsa_public_key(public_key_path: str):
    """Load an RSA (>=2048-bit) public key PEM for verify-only robot nodes."""
    rsa, _hashes, _padding, serialization, _inv = _require_cryptography()
    pub_path = os.path.expanduser(public_key_path)
    with open(pub_path, "rb") as fh:
        public_key = serialization.load_pem_public_key(fh.read())
    if not isinstance(public_key, rsa.RSAPublicKey) or public_key.key_size < MIN_RSA_BITS:
        raise ValueError(f"{pub_path}: phải là khóa công khai RSA >= {MIN_RSA_BITS} bit")
    return public_key


def public_key_spki_pin_sha256(public_key) -> str:
    """Return Base64-encoded SHA-256 of SubjectPublicKeyInfo DER (Android network_security_config pin format)."""
    _rsa, _hashes, _padding, serialization, _inv = _require_cryptography()
    der = public_key.public_bytes(
        serialization.Encoding.DER,
        serialization.PublicFormat.SubjectPublicKeyInfo,
    )
    return base64.b64encode(hashlib.sha256(der).digest()).decode("ascii")


# -- tokens ----------------------------------------------------------------------------------
class TokenService:
    """JWT issuer/verifier supporting RS256 (RSA-2048) and HS256 (legacy compatibility)."""

    def __init__(
        self,
        secret: bytes | None = None,
        ttl_s: float = 3600.0,
        clock=time.time,
        *,
        alg: str = "HS256",
        rsa_private_key=None,
        rsa_public_key=None,
    ):
        self.alg = str(alg).upper()
        self.ttl_s = float(ttl_s)
        self._clock = clock
        self._revoked_before: dict[str, float] = {}
        self._secret: bytes | None = None
        self._rsa_private = None
        self._rsa_public = None

        if self.alg == "HS256":
            if secret is None or len(secret) < 32:
                raise ValueError("secret too short")
            self._secret = secret
        elif self.alg == "RS256":
            rsa, _hashes, _padding, _ser, _inv = _require_cryptography()
            if rsa_private_key is not None:
                if not isinstance(rsa_private_key, rsa.RSAPrivateKey) or rsa_private_key.key_size < MIN_RSA_BITS:
                    raise ValueError(f"RSA private key must be >= {MIN_RSA_BITS} bits")
                self._rsa_private = rsa_private_key
                self._rsa_public = rsa_public_key or rsa_private_key.public_key()
            elif rsa_public_key is not None:
                if not isinstance(rsa_public_key, rsa.RSAPublicKey) or rsa_public_key.key_size < MIN_RSA_BITS:
                    raise ValueError(f"RSA public key must be >= {MIN_RSA_BITS} bits")
                self._rsa_public = rsa_public_key
            else:
                raise ValueError("RS256 requires rsa_private_key or rsa_public_key")
        else:
            raise ValueError(f"unsupported JWT alg: {self.alg}")

    @classmethod
    def from_rsa_keys(cls, private_key=None, public_key=None, ttl_s: float = 3600.0, clock=time.time) -> "TokenService":
        return cls(
            secret=None,
            ttl_s=ttl_s,
            clock=clock,
            alg="RS256",
            rsa_private_key=private_key,
            rsa_public_key=public_key,
        )

    @classmethod
    def from_rsa_files(
        cls,
        private_key_path: str | None = None,
        public_key_path: str | None = None,
        ttl_s: float = 3600.0,
        clock=time.time,
        verify_only: bool = False,
    ) -> "TokenService":
        if verify_only:
            if not public_key_path:
                raise ValueError("verify_only requires public_key_path")
            pub = load_rsa_public_key(public_key_path)
            return cls.from_rsa_keys(private_key=None, public_key=pub, ttl_s=ttl_s, clock=clock)
        if not private_key_path:
            raise ValueError("private_key_path is required to issue RS256 tokens")
        priv, pub = load_or_create_rsa_keypair(private_key_path, public_key_path)
        return cls.from_rsa_keys(private_key=priv, public_key=pub, ttl_s=ttl_s, clock=clock)

    def _sign(self, signing_input: bytes) -> str:
        if self.alg == "HS256":
            assert self._secret is not None
            return _b64(hmac.new(self._secret, signing_input, hashlib.sha256).digest())
        if self._rsa_private is None:
            raise AuthError("verify_only", "node này chỉ xác minh token bằng khóa công khai RSA")
        _rsa, hashes, padding, _ser, _inv = _require_cryptography()
        signature = self._rsa_private.sign(signing_input, padding.PKCS1v15(), hashes.SHA256())
        return _b64(signature)

    def _verify_sig(self, signing_input: bytes, sig_b64: str) -> bool:
        if self.alg == "HS256":
            assert self._secret is not None
            expected = _b64(hmac.new(self._secret, signing_input, hashlib.sha256).digest())
            return hmac.compare_digest(sig_b64, expected)
        _rsa, hashes, padding, _ser, InvalidSignature = _require_cryptography()
        try:
            sig_bytes = _unb64(sig_b64)
            self._rsa_public.verify(sig_bytes, signing_input, padding.PKCS1v15(), hashes.SHA256())
            return True
        except (ValueError, TypeError, InvalidSignature):
            return False

    def issue(self, user: str, role: str) -> tuple[str, float]:
        now = self._clock()
        header = _b64(json.dumps({"alg": self.alg, "typ": "JWT"}, separators=(",", ":")).encode())
        payload = _b64(json.dumps({"sub": user, "role": role, "iat": now, "exp": now + self.ttl_s,
                                   "jti": secrets.token_hex(8)}, separators=(",", ":")).encode())
        signing_input = f"{header}.{payload}".encode("ascii")
        return f"{header}.{payload}.{self._sign(signing_input)}", now + self.ttl_s

    def verify(self, token: str) -> dict:
        try:
            header_b64, payload_b64, sig = token.split(".")
            header = json.loads(_unb64(header_b64))
        except (ValueError, AttributeError, UnicodeDecodeError):
            raise AuthError("invalid_token", "token không hợp lệ") from None
        # Strict algorithm pinning: never trust the algorithm claimed by the client.
        if header.get("alg") != self.alg:
            raise AuthError("invalid_token", "token không hợp lệ")
        if not self._verify_sig(f"{header_b64}.{payload_b64}".encode("ascii"), sig):
            raise AuthError("invalid_token", "token không hợp lệ")
        try:
            claims = json.loads(_unb64(payload_b64))
            exp, iat, role, sub = float(claims["exp"]), float(claims["iat"]), claims["role"], claims["sub"]
        except (ValueError, KeyError, TypeError):
            raise AuthError("invalid_token", "token không hợp lệ") from None
        if role not in ROLES or not isinstance(sub, str):
            raise AuthError("invalid_token", "token không hợp lệ")
        now = self._clock()
        if now >= exp:
            raise AuthError("expired", "token đã hết hạn, hãy đăng nhập lại")
        if iat < self._revoked_before.get(sub, 0.0):
            raise AuthError("revoked", "phiên đăng nhập đã bị thu hồi")
        return claims

    def revoke_user(self, user: str) -> None:
        """Every token of `user` issued before now stops working (until the gateway restarts)."""
        self._revoked_before[user] = self._clock() + 1e-6


class LoginLimiter:
    """After `max_failures` wrong passwords in `window_s` the account/address is locked for `lock_s` seconds."""

    def __init__(self, max_failures: int = 5, window_s: float = 300.0, lock_s: float = 60.0, clock=time.monotonic):
        self.max_failures, self.window_s, self.lock_s, self._clock = max_failures, window_s, lock_s, clock
        self._fails: dict[str, list[float]] = {}
        self._locked_until: dict[str, float] = {}

    def check(self, key: str) -> None:
        now = self._clock()
        until = self._locked_until.get(key, 0.0)
        if now < until:
            raise AuthError("locked", "đăng nhập sai quá nhiều lần, thử lại sau", retry_after=until - now)

    def fail(self, key: str) -> None:
        now = self._clock()
        recent = [t for t in self._fails.get(key, []) if now - t <= self.window_s] + [now]
        self._fails[key] = recent
        if len(recent) >= self.max_failures:
            self._locked_until[key] = now + self.lock_s
            self._fails[key] = []

    def success(self, key: str) -> None:
        self._fails.pop(key, None)
        self._locked_until.pop(key, None)
