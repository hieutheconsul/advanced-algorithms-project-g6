# Plan: report riêng (bản nháp 1, 24/12)

## Mục tiêu
Hoàn thành một report LaTeX của riêng Toàn, so sánh VG + A\*, GCS và PRM\*, dựa trên thí nghiệm E1–E6.
Report không dùng phần của nhóm (30 map, FPP của Thư, VG của Hiếu) và không merge vào `main`.

## Phạm vi

| Làm | Không làm |
|---|---|
| E1, E2, E3: đã chạy xong, chỉ cần viết | Bézier GCS, clique cover, hoạt hình |
| E4, E5 trên đủ 270 map của E1: chạy thêm khoảng 5 giờ rưỡi (Toàn chọn ngày 24/12) | E4 đầy đủ (lưới N × M của rounding, mọi số vùng) |
| E6: lấy từ các map bẫy trong E1 | Phân công nhóm và phần trăm đóng góp trong phụ lục |

## Các bước
1. **Chạy E4:** PRM\* với γ = 0,5 / 1,1 / 2,0 lần γ\* và k-nearest với 2 mức k (1,1 và 2,0 lần ngưỡng); VG có và không cắt tỉa cạnh. Dùng 270 map của E1. Lệnh: `./scripts/run_e4_e5.sh`.
2. **Chạy E5:** MICP trên 270 map của E1, chia vùng CDT và HM, rồi so với L\*, LB và UB đã có trong E1.
3. **Cập nhật số và hình:** tạo lại `numbers.tex` và các hình từ `results/e2e3/`; sửa đoạn GCS ở E3 đang sai so với số mới.
4. **Viết Results** cho E1, E4, E5, E6 và phần Threats to Validity.
5. **Viết phần còn trống:** Setup, Overview, Intro, Conclusion, Abstract; đổi tác giả thành một người.
6. **Kiểm tra:** các chứng minh, 5 tài liệu còn ghi `UNVERIFIED`, số liệu trích từ paper. Claude đối chiếu trước, Toàn đọc lại và duyệt.
7. **Biên dịch PDF**, dọn hết `\todo`, khai báo AI.

## Thời gian chạy (ước tính)

| Lần chạy | Số lượt | Thời gian |
|---|---|---|
| E4, VG | 2 cấu hình × 270 map × 5 lần = 2.700 | khoảng 10 phút |
| E5, MICP | 2 cách chia × 270 map = 540 | khoảng 30 phút (thử 18 lượt: đều giải xong, lâu nhất 10 giây) |
| E4, PRM\* | 5 cấu hình × 270 map × 10 seed = 13.500 | khoảng 4 giờ 40 phút (1,2 giây mỗi lượt) |

## Giả định
- Report này không phải nộp hôm nay; bài nhóm được ưu tiên trước.
- Viết bằng tiếng Anh, giữ mẫu IEEE hai cột.
- Giữ phần so sánh với số liệu trong paper (dùng FPP-lite của Toàn), ghi rõ đó là số đo thử.

## Cần Toàn quyết định
1. Report này dùng để làm gì, và có hạn hay giới hạn số trang không?
2. PR #15 đang mở để merge nhánh này vào `main`. Đề xuất: đóng PR, giữ nguyên nhánh.
