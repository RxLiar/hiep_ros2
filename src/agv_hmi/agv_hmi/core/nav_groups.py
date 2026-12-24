"""nav_groups.py - trang nào thuộc mục chính nào trên thanh menu (không cần Qt, test được). Số IDX_* giữ nguyên từ bản 4.x."""
from __future__ import annotations

IDX_HOME = 0
IDX_MAPPING = 1
IDX_NAV = 2
IDX_ROUTES = 3
IDX_CONVEYOR = 4
IDX_MAPLIB = 5
IDX_SETTINGS = 6
IDX_FLEET = 7
IDX_ALARMS = 8
IDX_DIAG = 9
IDX_REPORTS = 10
IDX_STATIONS = 11
IDX_SCHEDULE = 12
IDX_SAFETY = 13
IDX_FORKLIFT = 14

# (trang chính, [các trang của nhóm]) theo thứ tự trên thanh menu — 5.0: 6 mục
GROUPS = [
    (IDX_HOME,     [IDX_HOME, IDX_CONVEYOR]),
    (IDX_NAV,      [IDX_NAV, IDX_MAPPING, IDX_MAPLIB, IDX_STATIONS]),
    (IDX_ROUTES,   [IDX_ROUTES, IDX_SCHEDULE]),
    (IDX_FLEET,    [IDX_FLEET]),
    (IDX_ALARMS,   [IDX_ALARMS, IDX_REPORTS, IDX_DIAG]),
    (IDX_SETTINGS, [IDX_SETTINGS, IDX_SAFETY, IDX_FORKLIFT]),
]

ENGINEER_ONLY = {IDX_MAPPING, IDX_MAPLIB, IDX_DIAG, IDX_SCHEDULE, IDX_SAFETY, IDX_FORKLIFT}
IN_SETTINGS = {IDX_SAFETY, IDX_FORKLIFT}          # 5.0: nằm trong trang Cài đặt, không phải trang riêng

MAIN_ICON = {IDX_HOME: "house", IDX_NAV: "map", IDX_ROUTES: "route", IDX_FLEET: "truck", IDX_ALARMS: "bell", IDX_SETTINGS: "settings"}
SUB_ICON = {IDX_HOME: "house", IDX_CONVEYOR: "rows-3", IDX_NAV: "eye", IDX_MAPPING: "radar", IDX_MAPLIB: "folder", IDX_STATIONS: "map-pin",
            IDX_ROUTES: "route", IDX_SCHEDULE: "calendar-clock", IDX_ALARMS: "triangle-alert", IDX_REPORTS: "history", IDX_DIAG: "activity"}


def main_title(idx: int) -> str:
    from agv_hmi.ui.i18n import T
    return {IDX_HOME: T("Trang chủ"), IDX_NAV: T("Bản đồ"), IDX_ROUTES: T("Lộ trình"), IDX_FLEET: T("Đội xe"), IDX_ALARMS: T("Nhật ký"),
            IDX_SETTINGS: T("Cài đặt")}.get(idx, "")


def sub_title(idx: int) -> str:
    from agv_hmi.ui.i18n import T
    return {IDX_HOME: T("Tổng quan"), IDX_CONVEYOR: T("Băng tải"), IDX_NAV: T("Xem và lái"), IDX_MAPPING: T("Dựng bản đồ"), IDX_MAPLIB: T("Kho bản đồ"),
            IDX_STATIONS: T("Trạm"), IDX_ROUTES: T("Lộ trình"), IDX_SCHEDULE: T("Lịch chạy"), IDX_ALARMS: T("Cảnh báo"), IDX_REPORTS: T("Chuyến đã chạy"),
            IDX_DIAG: T("Chẩn đoán")}.get(idx, "")


def show_subtabs(pages: list[int], current: int) -> bool:
    """Trang chủ và Cài đặt không có dải mục con; trang Băng tải có để quay về Tổng quan."""
    return len(pages) > 1 and current not in (IDX_HOME, IDX_SETTINGS, *IN_SETTINGS)


def _allowed(idx: int, role: str) -> bool:
    return role == "engineer" or idx not in ENGINEER_ONLY


def main_pages(role: str) -> list[int]:
    """Main sidebar tabs the role can see (a group whose main page is Engineer-only is hidden)."""
    return [m for m, _ in GROUPS if _allowed(m, role)]


def group_main(idx: int) -> int:
    """The main tab a page belongs to (unknown pages belong to Home)."""
    for m, pages in GROUPS:
        if idx in pages:
            return m
    return IDX_HOME


def subpages(main_idx: int, role: str) -> list[int]:
    """Pages of the group of `main_idx` visible to the role, main page first."""
    for m, pages in GROUPS:
        if m == main_idx:
            return [p for p in pages if _allowed(p, role)]
    return [main_idx]


def target_for_main_click(main_idx: int, current: int | None, last_sub: dict[int, int], role: str) -> int:
    """Page to open when a main tab is clicked.

    From another group: the sub-tab used last time in that group (or the main page).
    From inside the same group: the main page (a second click returns to the group's overview).
    """
    if current is not None and group_main(current) == main_idx:
        return main_idx
    pages = subpages(main_idx, role)
    last = last_sub.get(main_idx)
    return last if last in pages else main_idx
