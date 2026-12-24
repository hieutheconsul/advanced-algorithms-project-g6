# Plan: report riêng (bản nháp 1, 24/12)

## Mục tiêu
Hoàn thành một report LaTeX của riêng Toàn, so sánh VG + A\*, GCS và PRM\*, dựa trên thí nghiệm E1–E6.
Report không dùng phần của nhóm (30 map, FPP của Thư, VG của Hiếu) và không merge vào `main`.

## Phạm vi

| Làm | Không làm |
|---|---|
| E1, E2, E3: đã chạy xong, chỉ cần viết | Bézier GCS, clique cover, hoạt hình |
| E4, E5 rút gọn: chạy thêm khoảng 1 giờ 15 phút | E4 đầy đủ (lưới N × M của rounding, mọi số vùng) |
| E6: lấy từ các map bẫy trong E1 | Phân công nhóm và phần trăm đóng góp trong phụ lục |

## Các bước
1. **Chạy E4 rút gọn:** PRM\* với γ = 0,5 / 1,1 / 2,0 lần γ\* và k-nearest với 2 mức k; VG có và không cắt tỉa cạnh. Dùng 60 map của E1.
2. **Chạy E5 rút gọn:** MICP trên 60 map nhỏ nhất của E1 (50 đỉnh), chia vùng CDT và HM, rồi so với L\*, LB và UB đã có trong E1.
3. **Cập nhật số và hình:** tạo lại `numbers.tex` và các hình từ `results/e2e3/`; sửa đoạn GCS ở E3 đang sai so với số mới.
4. **Viết Results** cho E1, E4, E5, E6 và phần Threats to Validity.
5. **Viết phần còn trống:** Setup, Overview, Intro, Conclusion, Abstract; đổi tác giả thành một người.
6. **Kiểm tra:** các chứng minh, 5 tài liệu còn ghi `UNVERIFIED`, số liệu trích từ paper. Claude đối chiếu trước, Toàn đọc lại và duyệt.
7. **Biên dịch PDF**, dọn hết `\todo`, khai báo AI.

## Thời gian chạy (ước tính)

| Lần chạy | Số lượt | Thời gian |
|---|---|---|
| E4, PRM\* | 5 cấu hình × 60 map × 10 seed = 3.000 | khoảng 65 phút (đo được 1,2 giây mỗi lượt ở E1) |
| E4, VG | 2 cấu hình × 60 map × 5 lần = 600 | vài phút |
| E5, MICP | 2 cách chia × 60 map = 120 | khoảng 3–5 phút (thử 20 lượt: đều giải xong, đa số dưới 2 giây, lâu nhất 7 giây) |

## Giả định
- Report này không phải nộp hôm nay; bài nhóm được ưu tiên trước.
- Viết bằng tiếng Anh, giữ mẫu IEEE hai cột.
- Giữ phần so sánh với số liệu trong paper (dùng FPP-lite của Toàn), ghi rõ đó là số đo thử.

## Cần Toàn quyết định
1. Report này dùng để làm gì, và có hạn hay giới hạn số trang không?
2. PR #15 đang mở để merge nhánh này vào `main`. Đề xuất: đóng PR, giữ nguyên nhánh.
