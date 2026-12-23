# Script phần của Toàn: GCS, PRM\* và kết quả thực nghiệm

Thời lượng dự kiến: 6–7 phút (tối thiểu 5 phút). Số liệu lấy từ `report/sections/06_gcs.md`, `06_prm_star.md` và `09_benchmark_results.md`.

---

## 1. Mở đầu (~20 giây)

**Màn hình:** tên người nói, tiêu đề "GCS, PRM\* và kết quả thực nghiệm"

Xin chào thầy cô và các bạn, mình là Toàn, thành viên nhóm 6.

Hiếu đã trình bày Visibility Graph, và Thư đã trình bày FPP. Mình sẽ nói về hai thuật toán còn lại là GCS và PRM\*, sau đó so sánh cả bốn thuật toán trên cùng 30 bản đồ.

## 2. GCS (~2 phút)

**Màn hình:** `report/figures/M04_gcs.png`

Đầu tiên là GCS, viết tắt của Graphs of Convex Sets.

Ý tưởng là chia không gian trống thành các vùng lồi. Trong một vùng lồi, đoạn thẳng nối hai điểm bất kỳ luôn nằm trong vùng đó, nên chắc chắn không va chạm.

Trên hình, không gian trống được chia thành 44 tam giác. Cách chia này không làm mất phần không gian trống nào. Hai tam giác có chung cạnh thì được nối với nhau, tạo thành một đồ thị.

Bây giờ ta cần trả lời hai câu hỏi cùng lúc: đi qua những tam giác nào, và đi qua điểm nào trong mỗi tam giác. Nếu giải chính xác, đây là bài toán tối ưu có biến nguyên, và trong trường hợp tổng quát nó là NP-hard.

Vì vậy nhóm mình làm hai bước.

Bước một là relaxation: cho phép chọn một cạnh theo tỉ lệ, thay vì chỉ chọn hoặc không chọn. Bài toán trở thành bài toán lồi, và giá trị tối ưu của nó là một cận dưới của độ dài đường đi.

Bước hai là rounding: từ nghiệm đó, ta lấy ra một số chuỗi tam giác, tìm đường ngắn nhất trong từng chuỗi, rồi giữ lại đường tốt nhất. Độ dài của đường này là cận trên.

**[Chỉ vào các tam giác màu xanh, rồi đường màu đỏ]**

Các tam giác màu xanh là chuỗi được chọn, và đường màu đỏ là kết quả. Độ dài là 30,07, bằng đúng kết quả tối ưu của Visibility Graph.

Điểm mạnh của GCS là có cả hai cận, nên sau mỗi lần chạy ta biết đường tìm được cách tối ưu nhiều nhất bao nhiêu. Điểm yếu là rounding chỉ là heuristic, không bảo đảm luôn tìm được đường ngắn nhất.

## 3. PRM\* (~1 phút 45 giây)

**Màn hình:** `report/figures/M04_prm_star.png`

Thuật toán thứ hai là PRM\*, với cách tiếp cận hoàn toàn khác: lấy mẫu ngẫu nhiên.

Thuật toán rải các điểm ngẫu nhiên trong không gian trống. Hai điểm đủ gần nhau, và đoạn nối không va chạm, thì được nối lại. Ta có một đồ thị gọi là roadmap, rồi dùng A\* để tìm đường trên đó.

Điểm quan trọng là bán kính kết nối. Bán kính này giảm dần khi số điểm tăng, tỉ lệ với căn bậc hai của log N chia N. Nếu giảm quá nhanh, roadmap có thể bị đứt đoạn. Nếu giữ cố định, số cạnh tăng quá nhiều. Với tốc độ giảm này, số hàng xóm trung bình của mỗi điểm chỉ tăng theo log N.

Karaman và Frazzoli đã chứng minh rằng khi số mẫu tiến tới vô hạn, độ dài đường đi hội tụ về tối ưu với xác suất bằng 1.

**[Chỉ vào đường màu đỏ]**

Hình này chỉ dùng 400 mẫu để dễ nhìn. Đường tìm được dài 32, và đi theo một lối khác. Khi tăng lên 10.000 mẫu, độ dài giảm còn 30,47, gần với mức tối ưu 30,07.

PRM\* có hai hạn chế. Với thời gian hữu hạn, thuật toán không cho biết đường tìm được cách tối ưu bao xa. Và nếu không tìm thấy đường, điều đó không chứng minh là không có đường.

## 4. Cách thực nghiệm (~50 giây)

**Màn hình:** bảng ba nhóm bản đồ ở mục 9.1

Để so sánh công bằng, cả bốn thuật toán chạy trên cùng 30 bản đồ, chia thành ba nhóm: đơn giản, nhiều vật cản, và lối đi hẹp.

Mỗi thuật toán có một cấu hình cố định, chọn trước khi chạy. GCS chạy 30 seed trên mỗi bản đồ, PRM\* chạy 50 seed. Visibility Graph và FPP không có yếu tố ngẫu nhiên, nên chỉ lặp lại 5 lần để đo thời gian.

Tổng cộng là 2.700 lượt chạy. Độ dài chuẩn để so sánh là kết quả của Visibility Graph, vì thuật toán này cho đường ngắn nhất chính xác.

## 5. Kết quả (~1 phút 30 giây)

**Màn hình:** Bảng 9.1

Về độ dài, cả 2.700 lượt đều tìm được đường. FPP và GCS đạt đúng độ dài tối ưu trên cả 30 bản đồ. PRM\* luôn dài hơn một chút, vì đường đi qua các điểm ngẫu nhiên, không đi đúng qua góc vật cản. Mức chênh lệch lớn nhất là 1,47 phần trăm.

Có một kết quả khá bất ngờ: PRM\* có chênh lệch nhỏ nhất ở nhóm lối đi hẹp. Lý do là đường ngắn nhất ở đó gần như thẳng, và khoảng 10.000 mẫu là đủ để đi qua các khe.

**[Chuyển sang Bảng 9.2]**

Về thời gian, Visibility Graph và FPP nhanh nhất, đều dưới 10 mili giây. GCS mất khoảng 10 đến 15 mili giây. PRM\* mất khoảng 1 giây, nhưng đây là ngân sách thời gian do nhóm đặt trước, nên không dùng để xếp hạng tốc độ.

Với GCS, đường tìm được là tối ưu, nhưng cận dưới lại yếu: trên mọi bản đồ, nó chỉ bằng khoảng cách đường thẳng từ điểm đầu đến điểm đích. Vì vậy GCS không tự chứng minh được đường của mình là tối ưu. Ta biết điều đó nhờ Visibility Graph.

## 6. Hạn chế và kết luận (~45 giây)

**Màn hình:** ba dòng kết luận

- VG: chính xác và nhanh
- GCS: có thêm cận dưới
- PRM\*: đơn giản, kết quả gần đúng

Kết quả này có giới hạn. Các bản đồ còn nhỏ, chỉ có từ một đến bốn vật cản hình chữ nhật, nên chưa thể kết luận cho bản đồ lớn và phức tạp hơn.

Tóm lại, với bài toán 2D ở quy mô này, Visibility Graph là lựa chọn phù hợp nhất: vừa bảo đảm chính xác, vừa nhanh. GCS cho thêm một cận dưới để đánh giá chất lượng đường đi. PRM\* thì đơn giản, chỉ cần kiểm tra được va chạm là chạy được, nhưng cho kết quả gần đúng.

Phần trình bày của mình đến đây là hết. Cảm ơn thầy cô và các bạn đã lắng nghe.

---

## Lưu ý khi quay

- Hiện tên người nói trên màn hình trong suốt phần này.
- Đọc thử một lần có bấm giờ. Nếu dưới 5 phút 30 giây, nói chậm lại ở phần GCS.
- Câu mở đầu giả định thứ tự là Hiếu, Thư, rồi đến Toàn. Nếu nhóm đổi thứ tự thì sửa lại câu này.
