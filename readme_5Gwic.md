# WIC-2026: Giải Pháp Mạng Truyền Thông Khẩn Cấp 5G NR Trên UAV-gNB Phối Hợp Xe Thông Tin Cơ Động 6×6

Tài liệu này trình bày cơ sở thực tiễn tại Việt Nam, đối tượng người dùng & bằng chứng xác thực, tính tác động xã hội – hòa nhập – bền vững, cùng tính sáng tạo và giải pháp kỹ thuật công nghệ **5G NR** đã triển khai trong hệ thống **WIC-2026**.

---

## 1. Đặc điểm thực tiễn & Bối cảnh Việt Nam hiện tại cần gì?

* **Thiên tai cực đoan gây đứt gãy hạ tầng viễn thông trên diện rộng:** Việt Nam là một trong những quốc gia chịu tác động nặng nề nhất bởi bão, lũ lụt và sạt lở đất (điển hình như siêu bão Yagi 2024 và các đợt lũ lịch sử miền Trung – miền Bắc). Khi thiên tai xảy ra, lưới điện bị cắt, cáp quang bị đứt, hàng nghìn trạm BTS mặt đất tê liệt khiến khu vực thảm họa rơi vào tình trạng **"mất trắng thông tin"**.
* **Hạn chế của xe phát sóng cơ động truyền thống (COW) trong địa hình Việt Nam:**
  * Địa hình đô thị nhiều nhà cao tầng, cây xanh hoặc khu vực đồi núi sạt lở tạo ra hiện tượng **che khuất tín hiệu nghiêm trọng (Dense Urban NLoS)**.
  * Cột ăng-ten mặt đất (cao ~20–25 m) bị giới hạn tầm nhìn thẳng (LoS), vùng phủ sóng hẹp và xe cơ giới khó tiến sâu vào tâm vùng ngập lụt, chia cắt.
* **Nhu cầu cấp thiết của Việt Nam hiện nay:**
  * Cần một **hạ tầng phát sóng 5G cơ động trên không (UAV-gNB)** có khả năng cất cánh tức thời, bay vượt chướng ngại vật để thiết lập tầm nhìn thẳng (LoS), phủ sóng linh hoạt cho vùng cô lập `2000 m × 2000 m`.
  * Khai thác hiệu quả băng tần **5G NR n78 (3.5 GHz)** đang được thương mại hóa tại Việt Nam, đồng thời đáp ứng yêu cầu **phân luồng ưu tiên khẩn cấp** để lực lượng cứu hộ luôn duy trì đường truyền siêu ổn định, độ trễ thấp, không bị nghẽn bởi lưu lượng thông thường.

---

## 2. Người dùng mục tiêu & Bằng chứng xác thực vấn đề

### 2.1. Nhóm người dùng mục tiêu

| Nhóm người dùng | Vai trò & Nhu cầu kết nối | Phân luồng 5G (Slice) |
|---|---|---|
| **Lực lượng cứu hộ, cứu nạn & y tế tuyến đầu** | Gửi tọa độ GPS, liên lạc chỉ huy, truyền dữ liệu y tế/camera hiện trường theo thời gian thực với độ trễ cực thấp và độ tin cậy cao. | **`URLLC`** (ưu tiên lập lịch `×1.35`, độ trễ xử lý `0.5 ms`) |
| **Người dân mắc kẹt trong vùng thiên tai** | Di chuyển tìm nơi trú ẩn, cần kết nối 5G ổn định để gọi cứu trợ, báo vị trí an toàn và nhận cảnh báo thiên tai. | **`eMBB`** (chia sẻ băng thông động, độ trễ xử lý `1.2 ms`) |
| **Đơn vị vận hành & chỉ huy** *(Quân đội, Ban chỉ đạo PCTT, Nhà mạng)* | Vận hành **Xe thông tin cơ động 6×6** tại bãi chỉ huy an toàn, giám sát KPI mạng 5G thời gian thực qua Web Dashboard và điều phối UAV tự động/thủ công. | **Điều phối & 5G IAB Backhaul** (`40 MHz`, MIMO `12 dBi`) |

### 2.2. Bằng chứng xác thực vấn đề
* **Bằng chứng thực tiễn tại Việt Nam:** Trong các đợt thiên tai lớn (như bão Yagi tháng 9/2024), hàng loạt địa phương bị mất sóng di động và gián đoạn cáp quang nhiều ngày liền do đổ cột ăng-ten, ngập trạm BTS và mất điện lưới, làm chậm trễ nghiêm trọng công tác điều phối cứu nạn.
* **Bằng chứng kỹ thuật đối chứng trực tiếp trong hệ thống (`ns3_sim/uav_iot_ns3_server.cc`):** Hệ thống tích hợp sẵn 2 kịch bản chuyển đổi trực tiếp trên Web Dashboard (`http://localhost:8080`):
  * **`Xe Phát Trực Tiếp` (`vehicle_direct`):** UAV đỗ tại Helipad, chỉ sử dụng cột ăng-ten `25 m` trên xe quân sự phát 5G trực tiếp xuống vùng đô thị che khuất (Dense Urban NLoS, $\eta=12.08, \varsigma=0.11$). Kết quả cho thấy phần lớn người dùng ở xa hoặc khuất sau tòa nhà có SNR dưới ngưỡng `15 dB` $\rightarrow$ **tỷ lệ phục vụ rất thấp**.
  * **`SPOR (UAV 5G NR)`:** UAV-gNB tự động cất cánh lên độ cao `50–100 m`, bay vào tâm vùng thảm họa bám theo cụm người dùng di động và giữ tuyến 5G IAB Backhaul về xe quân sự $\rightarrow$ xác suất tầm nhìn thẳng (LoS) tăng mạnh, **tỷ lệ phục vụ đạt ~65% và tổng thông lượng đạt ~147–156 Mbps**.

---

## 3. Tính tác động xã hội, hòa nhập & bền vững

* **Tác động xã hội (Social Impact):**
  * Khôi phục "mạch máu thông tin" trong **giờ vàng cứu nạn**, rút ngắn thời gian xác định vị trí nạn nhân và điều phối lực lượng cứu hộ, góp phần giảm thiểu thương vong và thiệt hại tài sản.
  * Giảm rủi ro cho con người khi không cần đưa kỹ thuật viên hay xe phát sóng tiến sâu vào vùng sạt lở, ngập sâu.
* **Tính hòa nhập (Inclusivity):**
  * **Công bằng hóa khả năng tiếp cận sóng (Fairness):** Hàm thưởng đa mục tiêu của AI không chỉ tối đa hóa tổng tốc độ cho một nhóm nhỏ người dùng ở gần trạm, mà tối ưu đồng thời **tỷ lệ người dùng được phục vụ (`Service Ratio`)** và **khoảng cách phục vụ**, giúp người dân ở vùng lõm/khuất sóng vẫn có cơ hội kết nối.
  * **Phục vụ đa đối tượng song song:** Cơ chế **5G Network Slicing** bảo vệ đường truyền ưu tiên cho đội cứu hộ (`URLLC`) mà vẫn duy trì băng thông hợp lý cho người dân (`eMBB`).
* **Tính bền vững (Sustainability):**
  * **Tối ưu hiệu suất năng lượng bay:** Tích hợp mô hình công suất đẩy cánh quạt vật lý (*Zeng et al., 2019* trong `ppo/uav_bs_env.py`), đạt hiệu suất năng lượng ổn định **~1.00 – 1.10 Mbit/J** ngay cả khi mở rộng tải lên 80 người dùng.
  * **Tái sử dụng hạ tầng & không xả thải xây dựng:** Kiến trúc **5G IAB (Integrated Access and Backhaul)** tận dụng trực tiếp xe thông tin cơ động có sẵn để truyền dẫn ngược không dây, không cần kéo cáp tạm thời.
  * **Bền vững trong huấn luyện & diễn tập:** Nền tảng **Digital Twin (Gazebo + ROS 2 + NS-3)** được đóng gói hoàn chỉnh qua `Dockerfile` và `docker-compose.yml`, cho phép kiểm thử, huấn luyện AI và diễn tập cứu hộ lặp lại không giới hạn mà không tốn chi phí nhiên liệu hay rủi ro hư hỏng phần cứng thực tế.

---

## 4. Tính sáng tạo & Giải pháp kỹ thuật công nghệ 5G đã triển khai

### 4.1. Kiến trúc hệ thống & Tính sáng tạo nổi bật

1. **Mô hình phối hợp lai UAV-gNB + Xe thông tin quân sự 6×6 (5G IAB + NTN):**
   * **Xe thông tin quân sự 6×6** (`ground_base_station`) bố trí tại bãi chỉ huy an toàn `(240, 240 m)` với cột ăng-ten rút `25 m` và chảo vệ tinh **5G NTN**, đóng vai trò trạm gốc truyền dẫn ngược.
   * **UAV-gNB** (`x500_base`) cất cánh từ Helipad `(350, 350 m)`, bay tự hành trong vùng `2000 × 2000 m` (độ cao `50–100 m`) để vừa phủ sóng Access tới người dùng di động, vừa duy trì tuyến Backhaul không dây về xe.
2. **Nền tảng Đồng mô phỏng vòng kín 4 lớp thời gian thực (Closed-loop Co-Simulation):**
   * **Lớp 1 — Mô phỏng vật lý 3D (Gazebo Sim 8 — `worlds/`, `models/`):** Bản đồ đô thị thảm họa tỷ lệ `1:10` (`[-100, 100]² m`) với các tòa nhà cao tầng (`25–34 m`) và `96` cây xanh tạo hiệu ứng che khuất **Dense Urban NLoS**.
   * **Lớp 2 — Điều phối phân tán (ROS 2 Humble — `ros2_ws/`):**
     * `uav_fleet_controller`: Bộ điều khiển bám quỹ đạo `20 Hz` có bộ lọc làm mượt mục tiêu.
     * `ppo_policy_node`: Node suy luận chính sách **`SPOR`** (`2 Hz`) có kiểm tra toàn vẹn mô hình bằng **`SHA-256`**.
     * `ns3_co_sim_bridge`: Cầu nối UDP thời gian thực giao tiếp với máy chủ vô tuyến C++ NS-3.
     * `live_dashboard_node`: Máy chủ Web Dashboard cổng `8080`.
   * **Lớp 3 — Mô phỏng kênh vô tuyến 5G NR (C++ NS-3 — `ns3_sim/uav_iot_ns3_server.cc`):** Tính toán kênh truyền, SNR, CQI/MCS, lập lịch OFDMA theo Slice và 5G IAB Backhaul theo thời gian thực.
   * **Lớp 4 — Giám sát & Điều khiển trực quan (`web_dashboard/index.html`):** Cho phép đối chứng trực tiếp 2 kịch bản, điều khiển UAV thủ công/tự động, thay đổi số người dùng (`20–80`) và xác suất nhu cầu Poisson (`0.2–0.8`) trực tiếp khi đang chạy.

### 4.2. Các công nghệ 5G NR chuẩn 3GPP đã hiện thực hóa

| Thành phần 5G NR | Thông số & Cơ chế triển khai trong hệ thống |
|---|---|
| **Băng tần & Kênh Access** | **3GPP 5G NR Sub-6 GHz Band n78** (`3.5 GHz`), băng thông `B = 20 MHz`, công suất phát `Pt = 4.0 W` (`36.02 dBm`), nhiễu nền `-101 dBm`, ngưỡng SNR `15 dB`. |
| **Mô hình kênh A2G NLoS** | Lớp suy hao tùy biến `AlHouraniEmergencyLossModel` trong NS-3 cho môi trường **Dense Urban NLoS** ($\eta = 12.08, \varsigma = 0.11, \sigma_{\mathrm{sh}} = 2.0\text{ dB}$, $\alpha_{\mathrm{LoS}} = 44.32\text{ dB}$, $\alpha_{\mathrm{NLoS}} = 63.32\text{ dB}$). |
| **AMC (3GPP TS 38.214)** | Tự động ánh xạ SNR từng user sang **`CQI (1–15)`**, **`MCS (0–27)`** và điều chế thích ứng **`QPSK` → `16QAM` → `64QAM` → `256QAM`**. |
| **5G Network Slicing & OFDMA** | Phân tách **`URLLC`** (đội cứu hộ/y tế: trọng số lập lịch `×1.35`, độ trễ xử lý mini-slot `0.5 ms`) và **`eMBB`** (người dân: trọng số `×1.0`, độ trễ xử lý `1.2 ms`). |
| **5G IAB Backhaul** | Tuyến truyền dẫn ngược không dây **UAV-gNB ↔ Xe quân sự** trên sóng mang `40 MHz`, MIMO Beamforming gain `12 dBi`, giám sát liên tục LoS, SNR, CQI, MCS, dung lượng (`Mbps`) và trạng thái (`CONNECTED` / `DEGRADED`). |

### 4.3. Giải pháp AI tối ưu hóa quỹ đạo 3D & tài nguyên vô tuyến (`SPOR`)

* Triển khai thuật toán Học tăng cường sâu **`SPOR`** (*Shared Feature Extraction PPO + SGDR*) trong `ppo/spor_models.py` và `ppo/uav_relay_env.py`:
  * **Kiến trúc SFE (`256 → 256 ReLU`):** Dùng chung bộ trích xuất đặc trưng giữa mạng Actor và Critic, kết hợp lịch học **SGDR (Cosine Annealing with Warm Restarts)** giúp tăng tốc độ hội tụ và tránh tối ưu cục bộ.
  * **Tối ưu hóa liên hợp (Joint Optimization):** Tại mỗi bước thời gian ($\Delta t = 2.0\text{ s}$), tác tử AI đồng thời quyết định **quỹ đạo bay 3D `(x, y, h)`**, **liên kết người dùng (User Association)** và **phân bổ băng thông OFDMA** cho tối đa **`80` người dùng di động** (vận tốc Maxwell–Boltzmann $v_{\mathrm{rms}} = 2.2\text{ m/s}$, nhu cầu Poisson $P_i \in [0.2, 0.8]$).
  * **Hàm thưởng đa mục tiêu:**
    $$r_t = 0.4\,r_{\mathrm{dtr}} + 0.4\,r_{\mathrm{ser}} - 0.2\,r_{\mathrm{dis}}$$
    cân bằng đồng thời giữa tốc độ truyền dữ liệu chuẩn hóa ($r_{\mathrm{dtr}}$), tỷ lệ người dùng được phục vụ ($r_{\mathrm{ser}}$) và phạt khoảng cách tới cụm người dùng ($r_{\mathrm{dis}}$).

### 4.4. Kết quả thực nghiệm định lượng

Đánh giá trên 30 tập kiểm thử độc lập (*held-out*, $J = 30, P_i = 0.5$, trích từ `ppo/results/evaluation.json`):

| Thuật toán | Phần thưởng TB/bước | Tỷ lệ phục vụ (`Service Ratio`) | Tổng thông lượng (`Mbps`) | Khoảng cách phục vụ TB (`m`) | Hiệu suất năng lượng (`Mbit/J`) |
|---|---:|---:|---:|---:|---:|
| **`SPOR` (Đề xuất)** | **0.6925** | **64.94%** | 147.30 | **764.66** | 0.9989 |
| `PPO` (Chuẩn) | 0.5885 | 40.04% | 148.04 | 811.93 | 1.0415 |
| `DDPG` | 0.5546 | 37.55% | 152.14 | 1077.25 | 0.9037 |
| `FP` (UAV đứng yên) | 0.5621 | 39.26% | 152.06 | 1071.01 | 0.9025 |

* **Điểm nổi bật:**
  * `SPOR` cải thiện **tỷ lệ phục vụ (`Service Ratio`) lên +62.19%** so với PPO chuẩn và **+72.94%** so với DDPG.
  * Giảm **khoảng cách phục vụ trung bình 29.02%** so với DDPG và **28.60%** so với kịch bản UAV đứng yên (`FP`).
  * **Khả năng mở rộng (Scalability `20 → 80` user):** Duy trì ổn định tổng thông lượng **147.3 – 156.5 Mbps**, hiệu suất năng lượng **0.99 – 1.10 Mbit/J** và luôn dẫn đầu về `Service Ratio` trên mọi mật độ người dùng và xác suất nhu cầu ($P_i \in [0.2, 0.8]$).
