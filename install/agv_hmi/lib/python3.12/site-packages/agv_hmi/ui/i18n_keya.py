"""4.33: tên lỗi driver KEYA (tài liệu KYDAS-S2A V2.3, chương 10). Bit 0 = đèn nháy 1 lần ... bit 15 = nháy 16 lần."""
_T = (
    ("đang tắt", "disabled", "비활성"), ("quá áp", "overvoltage", "과전압"), ("quá dòng phần cứng", "hardware overcurrent", "하드웨어 과전류"),
    ("lỗi bộ nhớ", "EEPROM", "EEPROM 오류"), ("thấp áp", "undervoltage", "저전압"), ("phanh chưa nhả", "brake not open", "브레이크 미해제"),
    ("quá dòng", "overcurrent", "과전류"), ("sai chế độ điều khiển", "wrong control mode", "제어 모드 오류"), ("mất pha motor", "phase loss", "결상"),
    ("lỗi chế độ trộn", "mixed mode", "혼합 모드 오류"), ("driver quá nóng", "driver overheated", "드라이버 과열"),
    ("lỗi Hall / encoder", "Hall / encoder", "홀/엔코더 오류"), ("hỏng cảm biến dòng", "current sensor", "전류 센서 오류"),
    ("motor quá nóng", "motor overheated", "모터 과열"), ("mất CAN", "CAN lost", "CAN 끊김"), ("mất truyền thông", "serial link lost", "통신 끊김"),
)
_SIDE = {"vi": ("trái", "phải"), "ko": ("좌", "우")}


def names(code: int, lang: str = "vi") -> str:
    i = {"vi": 0, "ko": 2}.get(lang, 1)
    return ", ".join(_T[b][i] for b in range(1, 16) if int(code) >> b & 1)


def text(faults, lang: str = "vi") -> str:
    """[left, right] fault words -> 'trái: quá dòng (nháy 7)'."""
    out = []
    for side, code in zip(_SIDE.get(lang, ("left", "right")), faults):
        if int(code) & ~1:
            n = "+".join(str(b + 1) for b in range(1, 16) if int(code) >> b & 1)
            out.append(f"{side}: {names(code, lang)} [{n}]")
    return " · ".join(out)
