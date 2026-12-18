# 4.12.1 — Fleet: tên map thống nhất giữa các máy

Vấn đề ở 4.12.0: map nhận từ Fleet chỉ nằm trong `~/.agv_hmi/fleet_maps/<ID>/`, còn Map Library / "Dùng trong Nav" đọc `~/maps`
(ví dụ `/home/hiep0247/maps`) → robot nhận được map nhưng không thấy trong thư viện, và Map ID khác tên file đang dùng.

## Quy ước tên (một tên duy nhất trên mọi máy)

**Tên file trong `~/maps` = Map ID Fleet.** Ví dụ chia sẻ `phong_hop.yaml` thành ID `AGV001_20261126_PHONG-HOP-TANG-1`:

| Máy | `~/maps` có | Ghi chú trong Map Library |
|---|---|---|
| Máy server | `phong_hop.yaml` (giữ nguyên) + `AGV001_20261126_PHONG-HOP-TANG-1.yaml/.pgm` | file gốc: "→ đã chia sẻ lên Fleet thành AGV001_…" |
| Mọi robot | `AGV001_20261126_PHONG-HOP-TANG-1.yaml/.pgm` (tự tạo khi nhận) | "🔗 Fleet · Phòng họp tầng 1 · 2026-11-26" và "Tên gốc trên máy server: phong_hop.yaml" |

* Nút **Dùng trong Nav** hoạt động bình thường với bản này; Map ID hiện trên Fleet Monitor trùng với tên file.
* Cùng nội dung map (checksum) luôn báo **cùng một Map ID đã chia sẻ** — kể cả khi máy đó có bản `phong_hop.yaml` riêng, trước đây sẽ báo ID `M…` riêng.
* Hộp thoại **Chia sẻ map** liệt kê map theo **tên file trong `~/maps`**, thêm cột *File gốc*, tooltip cột *Robot đã nhận* nêu tên từng robot đã/chưa nhận,
  và cảnh báo nếu map đó đã từng được chia sẻ (chia sẻ lại vẫn được, sẽ có ID mới).
* Fleet Agent không ghi đè file thư viện đã tồn tại (phòng khi bạn đã sửa). Xoá map Fleet khỏi thư viện: bản trong thư viện sẽ được
  tạo lại khi Fleet Agent nhận danh mục lần sau (khi khởi động lại/kết nối lại). Bản gốc nằm ở `~/.agv_hmi/fleet_maps/`.
* Map đã chia sẻ bằng 4.12.0 được tự xuất vào `~/maps` một lần khi mở Map Library hoặc hộp thoại chia sẻ (hoặc khi Fleet Agent kết nối).
* Tuỳ chọn: tham số `map_library_dir` của `fleet_agent` (mặc định `~/maps`, đặt `none` để tắt xuất).

## Cách kiểm tra một robot đã nhận map

1. Fleet → chọn robot → *Chi tiết AGV → Đồng bộ map* (✅ đã nhận đủ / ⬇ đang tải % / ⚠ lỗi).
2. Hộp thoại chia sẻ (máy server): cột *Robot đã nhận* (n/N), rê chuột để xem tên.
3. Trên robot: `ls ~/maps` và `tail ~/.agv_hmi/logs/fleet_agent.log` (dòng "New shared map … downloading" rồi "installed").
