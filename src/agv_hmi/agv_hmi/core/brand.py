"""4.34: logo công ty và icon ứng dụng đi kèm gói (trước đây đọc /home/hiep0247/Downloads/TBD_logo.png, máy khác không có)."""
import os

ASSETS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets")
LOGO = os.path.join(ASSETS, "tbd-logo.png")            # logo đầy đủ, nền trong
MARK = os.path.join(ASSETS, "tbd-mark.png")            # 5.0: dấu logo thu gọn, nền trong
LOGO_FULL = os.path.join(ASSETS, "tbd-logo-full.png")  # 5.0: logo đầy đủ độ nét cao
ICON = os.path.join(ASSETS, "agv-hmi-256.png")         # logo + xe băng tải


def icon_pixmap(px: int, ratio: float = 2.0):
    """QPixmap icon ứng dụng, sắc nét cả trên màn hình phóng to."""
    from PyQt6.QtCore import Qt
    from PyQt6.QtGui import QPixmap
    pix = QPixmap(ICON).scaled(int(px * ratio), int(px * ratio), Qt.AspectRatioMode.KeepAspectRatio,
                               Qt.TransformationMode.SmoothTransformation)
    pix.setDevicePixelRatio(ratio)
    return pix


def logo_pixmap(full: bool = False):
    """5.1.1: logo từ tệp trong gói; tệp thiếu hoặc hỏng thì dùng bản nhúng trong mã."""
    from PyQt6.QtGui import QPixmap
    pix = QPixmap(LOGO_FULL if full else MARK)
    if pix.isNull():
        import base64
        from agv_hmi.core import brand_data as D
        pix = QPixmap(); pix.loadFromData(base64.b64decode(D.FULL if full else D.MARK), "PNG")
    return pix
