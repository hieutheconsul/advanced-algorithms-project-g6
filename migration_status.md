# Migration status: repo cá nhân (Toàn) → repo nhóm

Kiểm tra ngày 22/12 trên `main` mới nhất (đã gồm PR #8 merge repo cá nhân và PR #9 đăng ký method của nhóm).
Bối cảnh và các quyết định: `docs/HANDOVER.md`, README §1.

**Kết luận: mới migrate được một phần.** Code và khung thí nghiệm đã chuyển sang, nhưng plan của nhóm chưa được viết lại, và một số phương án cũ của nhóm chưa được nâng lên theo phương án mới.

## 1. Plan của repo cá nhân đã được migrate vào plan của nhóm chưa?

| Hạng mục | Trạng thái | Ghi chú |
|---|---|---|
| Copy các file plan (Project Plan, Task Breakdown, Progress, Handbook) | ✅ Có | Nằm trong `docs/project/`, chỉ là **bản tham khảo** |
| README của nhóm có quyết định mới (khung chung, GCS chính, LaTeX, lý do chuẩn §2.4) | ✅ Có | README §1 |
| `docs/HANDOVER.md` (đã làm gì, chuyển gì, làm tiếp gì) | ✅ Có | §4 bước 4 (đăng ký method) đã xong |
| `urgent-plan.md` được viết lại theo phương án mới | ⚠️ **Chỉ có ghi chú override ở đầu file** | Phần thân vẫn là nội dung cũ: Algorithm 2 là "Partial FPP"; task của Toàn vẫn là `integration.csv` / `raw.csv` / batch M01–M04; các section report vẫn dạng markdown; dòng "Team lead's original plan — 8-week obsolete" mâu thuẫn với quyết định mới |
| Plan thống nhất cho cả nhóm (task theo Hiếu / Thư / Toàn, deadline 24/12, các bước còn lại) | ❌ **Chưa có** | Task Breakdown vẫn là plan 8 tuần với vai A/B/C, chưa map sang người thật và deadline thật |
| `docs/project/Topic_3_Progress.md` | ✅ Đã cập nhật (22/12) | Ghi PR #8–#12, hiện trạng repo nhóm, các bước tiếp theo; lịch sử repo cá nhân giữ lại ở cuối |

## 2. Các phương án cũ của nhóm đã được nâng lên theo phương án mới chưa?

| Phương án cũ của nhóm | Owner | Trạng thái |
|---|---|---|
| `experiments/run.py` (chạy 1 map × 1 method) | Toàn | ✅ Đã thay bằng runner chung; bản cũ giữ ở `experiments/run_single.py` |
| `src/visibility_graph.py` | Hiếu | ✅ Đã đăng ký thành `vg_hieu` và có cross-check · ⚠️ chưa có slit rule |
| `src/fpp.py` | Thư | ✅ Đã đăng ký thành `fpp_thu` · ⚠️ chỉ chính xác trên map có obstacle song song với trục |
| `src/prm_star.py` (prototype 62 dòng, `gamma=35` cố định, `random.Random`) | Toàn | ✅ **Đã bỏ (22/12).** Thay bằng PRM\* của `gcsplan` (γ = 1.1·γ\*, kd-tree, union-find): `gcsplan.prm.solve_map(map_dict, seed)` cho `run_single.py`, `src/visualization.py` (sửa 1 dòng import) và `tests/test_team_prm.py`; số liệu report lấy từ runner (method `prmstar`) |
| `experiments/analyze.py` (placeholder 7 dòng, "TODO (Toàn)") | Toàn | ✅ **Đã bỏ (22/12).** Phân tích kết quả dùng `analysis/tables.py` (bảng milestone/E1, gap so với L\*) và `analysis/stats.py` (median/IQR, Wilcoxon, Holm) |
| `experiments/benchmark_visibility.py` (30 lần lặp, median/Q1/Q3) | Hiếu | ⚠️ Vẫn chạy riêng, chưa dùng runner (dù `vg_hieu` đã chạy được qua runner) |
| `src/geometry.py` (quy ước va chạm) | Hiếu | ⚠️ Khác với slit rule của `gcsplan`; nhóm chưa quyết định |
| `instances/M01–M04` | Hiếu | ❌ Runner chưa đọc được; là HANDOVER §4 bước 3 |
| `experiments/reproduce_fpp.py` (VII-B) và `analysis/repro.py` | Thư / Toàn | ⚠️ Đang có **hai bản tái lập FPP song song**, cần chọn một hoặc gộp lại |
| `results/visibility_summary.csv`, `fpp_scaling.csv`, `paper_repro.csv` | Hiếu / Thư | ⚠️ Sinh từ script cũ, chưa chạy lại qua runner chung |
| `report/sections/*.md` (6 file: 01–05, 07) | Hiếu / Thư | ⏸ **Để sau (22/12).** Từ giờ nội dung report mới viết bằng LaTeX (`report/sections/*.tex`, README §8). Port 6 file markdown sang LaTeX làm sau; cần quyết định trước: ở các section trùng (problem formulation, VG, phân tích GCS) lấy bản nào làm chính — (a) gộp, văn của tác giả nhóm làm thân bài + chứng minh/số liệu từ LaTeX; (b) LaTeX của Toàn làm chính; (c) giữ cả hai, ghi rõ tác giả. Các file `.tex` chưa từng compile |
| `video/script.md` | Cả nhóm | ❌ Chưa động tới |

## 3. Tóm lại

- **Đã xong:** chuyển code (giữ lịch sử commit), khung thí nghiệm chung, đăng ký `vg_hieu` / `fpp_thu` kèm cross-check, README, HANDOVER.
- **Còn thiếu, làm được ngay vì là phần của Toàn:** ~~nâng `src/prm_star.py`~~ và ~~`experiments/analyze.py`~~ (xong 22/12); viết lại `urgent-plan.md` thành plan thống nhất của nhóm; ~~cập nhật `docs/project/Topic_3_Progress.md`~~ (xong 22/12).
- **Cần nhóm đồng ý:** quy ước va chạm (slit rule), đưa M01–M04 vào runner, gộp hai bản tái lập FPP, port report sang LaTeX.
