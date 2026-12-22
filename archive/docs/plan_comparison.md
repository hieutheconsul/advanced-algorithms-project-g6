# So sánh plan: plan cá nhân (repo cũ của Toàn) và plan nhóm (`urgent-plan.md`)

Ngày 22/12. Plan cá nhân: `docs/project/Topic_3_Project_Plan.md` (8 tuần), `docs/project/Topic_3_Task_Breakdown.md`, quyết định G4 (`docs/meetings/g4_e1_freeze.md`). Plan nhóm: `urgent-plan.md` ("Urgent Rescued Plan").

## 1. Khác biệt chính

| Khía cạnh | Plan cá nhân (repo cũ) | Plan nhóm (`urgent-plan.md`) | Chọn |
|---|---|---|---|
| **Thời gian** | 8 tuần, từ kick-off đến nộp; các gate G1–G8 | **3 ngày (22–24/12)**, hạn nội bộ tối 24/12 | — |
| **Người** | Vai giả định A/B/C | Người thật: Hiếu, Thư, Toàn, có task theo ngày | — |
| **Paper chính / method (b)** | **GCS** (Marcucci 2024): relaxation LB, rounding UB, MICP, 4 loại decomposition; FPP là phần tái lập | **FPP** (Marcucci 2024, T-RO) là paper chính; GCS chỉ dùng cho lý thuyết | — |
| **Benchmark** | Generator: E1 có 273 map (3 họ × 3 kích thước × 30 seed + 3 trap) | 4 map cố định M01–M04 | **Cá nhân** |
| **Chuẩn thí nghiệm** | Đầy đủ §2.4: tách seed tuning/reporting, ≥ 30 instance, median/IQR, Wilcoxon/Holm, cùng budget, ghi môi trường | Ghi "median/IQR, 50–100 seed PRM\*", nhưng chỉ trên 4 map, không có kiểm định giữa các map | **Cá nhân** |
| **Thí nghiệm** | E1 (so sánh chính), E2 (scaling), E3 (profiling), E4 (ablation), E5 (gap), E6 (infeasibility), tái lập paper | Batch M01–M04 × 3 method, ablation số mẫu PRM\*, scaling FPP VII-B (25/100/400 box) | **Cá nhân** |
| **Cross-check** | pyvisgraph, OMPL, Drake | Không có | **Cá nhân** |
| **Phân tích lý thuyết** | 6 điểm §3.2 × 3 thuật toán, T1–T4, 13 định lý và mệnh đề | 6 điểm §3.2 và T1–T4, mỗi người lo phần thuật toán của mình | — |
| **Report** | **LaTeX** (IEEEtran), số liệu sinh tự động (`numbers.tex`) | **Markdown** theo từng section | — |
| **Phần mở rộng (+1 điểm thưởng)** | Bézier GCS có ràng buộc vận tốc, clique cover | Không có | — |
| **Quy trình** | Branch protection, CI, PR review, nhật ký AI | Nhánh cá nhân → PR vào main | — |
| **Hiện trạng** | Tuần 1–5 xong (code, cross-check, E2/E3, tái lập paper); E1 chưa chạy | Xong VG (Hiếu) và FPP (Thư); phần còn lại đang làm hoặc chưa làm | — |

Cột **Chọn** chỉ ghi những dòng đã quyết định ngày 22/12. Các dòng còn lại (—) chưa có quyết định chính thức trong file này; xem thêm README §1, `docs/HANDOVER.md` §1 và `migration_status.md` (ở đó đã ghi: method (b) = GCS, report = LaTeX).

## 2. Đánh giá

- **Plan cá nhân** mạnh về kỹ thuật và chuẩn chấm điểm: đáp ứng chuẩn thí nghiệm §2.4 (Experiments 25%), phân tích sâu (20%), có cross-check và tính tái lập (10%). Nhưng nó được thiết kế cho 8 tuần: tuần 6–8 (E4–E6 đầy đủ, phần mở rộng, animation) không thể làm hết trong 2 ngày.
- **Plan nhóm** đúng về thời gian, người và sản phẩm cần nộp (deadline thật, phân công thật, video mỗi người ≥ 5 phút), nhưng phạm vi kỹ thuật yếu: 4 map không đủ để thống kê, không có cross-check.

## 3. Quyết định (22/12, Toàn)

Giữ của **plan cá nhân**: **Benchmark**, **Chuẩn thí nghiệm**, **Thí nghiệm**, **Cross-check**.

Hệ quả:
- Benchmark thống kê là E1 (273 map) từ generator; M01–M04 dùng để minh họa và vẽ hình.
- Mọi kết quả theo chuẩn §2.4 (seed, ≥ 30 instance, median/IQR, Wilcoxon/Holm, ghi môi trường), chạy qua runner chung.
- Bộ thí nghiệm E1–E6 + tái lập paper; trong 2 ngày còn lại ưu tiên E1 (chạy đêm), dùng lại E2/E3 và phần tái lập paper đã có, E5/E6 ở mức tối thiểu từ dữ liệu sẵn có.
- Giữ các bảng cross-check (pyvisgraph, OMPL, Drake) và cross-check của `vg_hieu` / `fpp_thu`.

Bước tiếp theo: viết lại `urgent-plan.md` theo các quyết định này (giữ deadline 24/12 và phân công theo người của plan nhóm).
