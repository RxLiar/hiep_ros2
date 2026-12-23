"""4.26 — ngôn ngữ VI/EN/KO: mọi câu T() có bản dịch EN + KO cùng số chỗ {}; mọi khoá tr() có tiếng Hàn;
không còn chuỗi tiếng Việt hiển thị viết cứng (trừ log); đổi sang tiếng Hàn thì giao diện mới ra tiếng Hàn."""
import ast
import os
import re
from pathlib import Path

import pytest

from agv_hmi.ui import i18n
from agv_hmi.ui.i18n_src import SRC

PKG = Path(__file__).resolve().parent.parent / "agv_hmi"
PH = re.compile(r"\{[^{}]*\}")
VI = re.compile(r"[ăâđêôơưàáạảãằắặẳẵầấậẩẫèéẹẻẽềếệểễìíịỉĩòóọỏõồốộổỗờớợởỡùúụủũừứựửữỳýỵỷỹ]", re.I)
LOG_CALLS = {"print", "error", "warning", "info", "debug", "_log", "tr", "T", "_add"}


def _t_calls():
    for f in PKG.rglob("*.py"):
        tree = ast.parse(f.read_text(encoding="utf-8"))
        for n in ast.walk(tree):
            if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "T" and n.args \
                    and isinstance(n.args[0], ast.Constant):
                yield f, n.lineno, n.args[0].value


def test_every_T_string_translated_with_same_placeholders():
    miss, bad = [], []
    for f, ln, vi in _t_calls():
        row = SRC.get(vi)
        if not row or not row.get("en") or not row.get("ko"):
            miss.append(f"{f.name}:{ln} {vi[:50]}")
            continue
        for lang in ("en", "ko"):
            if PH.findall(row[lang].replace("{{", "").replace("}}", "")) != PH.findall(vi.replace("{{", "").replace("}}", "")):
                bad.append(f"{f.name}:{ln} [{lang}] {vi[:40]}")
    assert not miss, "câu chưa dịch (thêm vào ui/i18n_src.py): " + "; ".join(miss[:10])
    assert not bad, "lệch chỗ {}: " + "; ".join(bad[:10])


def test_every_tr_key_has_korean(qapp):
    # nạp MỌI module giao diện: vài module tự đăng ký khoá khi import (nav_i18n, exec_i18n, charge_i18n…)
    import importlib, pkgutil
    import agv_hmi.ui as U
    for m in pkgutil.iter_modules(U.__path__):
        importlib.import_module("agv_hmi.ui." + m.name)
    miss = [k for k, v in i18n._S.items() if (not v.get("ko") or v["ko"] == v.get("en"))
            and re.search(r"[A-Za-z]{3}", v.get("en", "")) and v.get("en") != v.get("vi") and k != "dg_tab_bag"]
    assert not miss, miss[:10]


def test_no_hardcoded_vietnamese_ui_text():
    found = []
    for f in PKG.rglob("*.py"):
        if f.name.startswith("i18n"):
            continue
        src = f.read_text(encoding="utf-8")
        tree = ast.parse(src)
        docs = {id(b.body[0].value) for b in ast.walk(tree)
                if isinstance(b, (ast.Module, ast.FunctionDef, ast.ClassDef, ast.AsyncFunctionDef)) and b.body
                and isinstance(b.body[0], ast.Expr) and isinstance(b.body[0].value, ast.Constant)}
        parent = {id(c): n for n in ast.walk(tree) for c in ast.iter_child_nodes(n)}
        for n in ast.walk(tree):
            if not (isinstance(n, ast.Constant) and isinstance(n.value, str) and VI.search(n.value)) or id(n) in docs:
                continue
            q, ok = parent.get(id(n)), False
            while q is not None and not isinstance(q, ast.stmt):
                if isinstance(q, ast.Call):
                    fn = q.func
                    name = fn.id if isinstance(fn, ast.Name) else getattr(fn, "attr", "")
                    if name in LOG_CALLS:
                        ok = True
                        break
                q = parent.get(id(q))
            if isinstance(q, ast.Expr) or ok:
                continue
            if isinstance(parent.get(id(n)), ast.Compare) or isinstance(q, ast.FunctionDef):
                continue
            found.append(f"{f.relative_to(PKG)}:{n.lineno} {n.value[:40]!r}")
    allowed = {"ui/route_manager.py", "install_app.py"}                        # "Không có" = giá trị dữ liệu mặc định, không hiển thị
    found = [x for x in found if x.split(":")[0] not in allowed]
    assert not found, found[:10]


def test_T_switches_language_and_formats():
    try:
        i18n.set_lang("ko", persist=False)
        assert i18n.T("Đang chạy") == "실행 중"
        assert i18n.T("Lộ trình: {}", "R1") == "경로: R1"
        assert i18n.T("Câu chưa có bản dịch {}", 3) == "Câu chưa có bản dịch 3"
        i18n.set_lang("en", persist=False)
        assert i18n.T("Đã huỷ") == "Cancelled"
        i18n.set_lang("ja", persist=False)
        assert i18n.T("Đã huỷ") == "Cancelled", "tiếng Nhật: câu mới hiện tiếng Anh"
    finally:
        i18n.set_lang("vi", persist=False)
    assert i18n.T("Đã huỷ") == "Đã huỷ"


@pytest.fixture
def qapp():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_widgets_built_in_korean(qapp):
    try:
        i18n.set_lang("ko", persist=False)
        from agv_hmi.ui.speed_guard_box import SpeedGuardBox
        from agv_hmi.ui.model_transfer import TransferEditor
        g, m = SpeedGuardBox(), TransferEditor()
        assert g.title() == "여유 거리 기반 속도 (능동 안전)" and "안전 속도 상한" in g._info.text()
        assert m.title() == "로봇 모델: 이송 장치 및 방향"
    finally:
        i18n.set_lang("vi", persist=False)
