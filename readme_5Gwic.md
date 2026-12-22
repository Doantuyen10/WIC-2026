# WIC-2026: Giải Pháp Mạng Truyền Thông Khẩn Cấp 5G NR Trên UAV-gNB Phối Hợp Xe Thông Tin Cơ Động 6×6

Tài liệu này trình bày cơ sở thực tiễn tại Việt Nam, đối tượng người dùng & bằng chứng xác thực, tính tác động xã hội – hòa nhập – bền vững, cùng tính sáng tạo và giải pháp kỹ thuật công nghệ **5G NR** (`5G-LENA` / module `nr` v5.3 kiến trúc **Multi-Fidelity Split-UE**) đã triển khai trong hệ thống **WIC-2026**.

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

| Nhóm người dùng | Vai trò & Nhu cầu kết nối | Phân luồng 5G (Slice & QoS Flow) |
|---|---|---|
| **Lực lượng cứu hộ, cứu nạn & y tế tuyến đầu** | Gửi tọa độ GPS, liên lạc chỉ huy, truyền dữ liệu cứu nạn thời gian thực với độ trễ thấp và độ tin cậy cao. | **`URLLC`** (`NrQosFlow::NGBR_LOW_LAT_EMBB`, ưu tiên lập lịch `×1.35`, gói `256 B / 2 ms`, luôn được ưu tiên vào tầng `FG` full-stack) |
| **Người dân mắc kẹt trong vùng thiên tai** | Di chuyển tìm nơi trú ẩn, cần kết nối 5G ổn định để gọi cứu trợ, báo vị trí an toàn và nhận cảnh báo thiên tai. | **`eMBB`** (`NrQosFlow::GBR_CONV_VOICE`, chia sẻ băng thông OFDMA động, gói `768 B / 2 ms`) |
| **Đơn vị vận hành & chỉ huy** *(Quân đội, Ban chỉ đạo PCTT, Nhà mạng)* | Vận hành **Xe thông tin cơ động 6×6** tại bãi chỉ huy an toàn, giám sát KPI 5G-LENA thời gian thực qua Web Dashboard và điều phối UAV tự động/thủ công. | **Điều phối & 5G IAB Backhaul** (`40 MHz`, MIMO `12 dBi`, 3GPP TR 36.777 UMa-AV) |

### 2.2. Bằng chứng xác thực vấn đề
* **Bằng chứng thực tiễn tại Việt Nam:** Trong các đợt thiên tai lớn (như bão Yagi tháng 9/2024), hàng loạt địa phương bị mất sóng di động và gián đoạn cáp quang nhiều ngày liền do đổ cột ăng-ten, ngập trạm BTS và mất điện lưới, làm chậm trễ nghiêm trọng công tác điều phối cứu nạn.
* **Bằng chứng kỹ thuật đối chứng trực tiếp trên mô phỏng full-stack 5G-LENA (`ns3_sim/uav_iot_5glena_server.cc`):** Hệ thống tích hợp sẵn 2 kịch bản chuyển đổi trực tiếp & công cụ **So Sánh Live (`30s / 60s / 120s / pha`)** trên Web Dashboard (`http://localhost:8080`):
  * **`Xe Phát Trực Tiếp` (`vehicle_direct`):** UAV tự động bay về Helipad và hạ cánh an toàn, chỉ sử dụng cột ăng-ten `25 m` trên xe quân sự phát 5G trực tiếp xuống vùng đô thị che khuất (3GPP TR 38.901 UMa). Kết quả đo trên 5G-LENA Split-UE (`J = 80, P_i = 0.5`) cho thấy tỷ lệ phục vụ chỉ đạt **`4.8%`**, tổng thông lượng **`1.26 Mbps`**, độ trễ **`103.83 ms`** và PDR chỉ **`14.7%`**.
  * **`SPOR (UAV 5G NR)`:** UAV-gNB tự động cất cánh lên độ cao `50–100 m`, bay vào tâm vùng thảm họa bám theo cụm người dùng di động và giữ tuyến 5G IAB Backhaul về xe quân sự $\rightarrow$ trên cùng cấu hình 5G-LENA Split-UE (`J = 80, P_i = 0.5`), tỷ lệ phục vụ đạt **`57.3%`** (**gấp ~11.9 lần**), tốc độ đạt **`48.91 Mbps`**, độ trễ giảm xuống **`11.24 ms`** (**giảm ~9.2 lần**) và PDR đạt **`95.0%`**.

---

## 3. Tính tác động xã hội, hòa nhập & bền vững

* **Tác động xã hội (Social Impact):**
  * Khôi phục "mạch máu thông tin" trong **giờ vàng cứu nạn**, rút ngắn thời gian xác định vị trí nạn nhân và điều phối lực lượng cứu hộ, góp phần giảm thiểu thương vong và thiệt hại tài sản.
  * Giảm rủi ro cho con người khi không cần đưa kỹ thuật viên hay xe phát sóng tiến sâu vào vùng sạt lở, ngập sâu.
* **Tính hòa nhập (Inclusivity):**
  * **Công bằng hóa khả năng tiếp cận sóng (Fairness):** Hàm thưởng đa mục tiêu của AI `SPOR` không chỉ tối đa hóa tổng tốc độ cho một nhóm nhỏ người dùng ở gần trạm, mà tối ưu đồng thời **tỷ lệ người dùng được phục vụ (`Service Ratio`)** và **khoảng cách phục vụ**, giúp người dân ở vùng lõm/khuất sóng vẫn có cơ hội kết nối.
  * **Phục vụ đa đối tượng song song:** Cơ chế **5G Network Slicing** bảo vệ đường truyền ưu tiên cho đội cứu hộ (`URLLC`) mà vẫn duy trì băng thông hợp lý cho người dân (`eMBB`).
* **Tính bền vững (Sustainability):**
  * **Tối ưu hiệu suất năng lượng bay:** Tích hợp mô hình công suất đẩy cánh quạt vật lý (*Zeng et al., 2019* trong `ppo/uav_bs_env.py`), duy trì hiệu suất năng lượng ổn định (~1.00 – 1.10 Mbit/J ở tập đối chứng và `0.4718 Mbit/J` dưới điều kiện suy hao đô thị gắt 3GPP UMa `80` user).
  * **Tái sử dụng hạ tầng & không xả thải xây dựng:** Kiến trúc **5G IAB (Integrated Access and Backhaul)** tận dụng trực tiếp xe thông tin cơ động có sẵn để truyền dẫn ngược không dây, không cần kéo cáp tạm thời.
  * **Bền vững trong huấn luyện & diễn tập:** Nền tảng **Digital Twin (Gazebo + ROS 2 + 5G-LENA)** được đóng gói hoàn chỉnh qua `Dockerfile` và `docker-compose.yml`, cho phép kiểm thử, huấn luyện AI và diễn tập cứu hộ lặp lại không giới hạn mà không tốn chi phí nhiên liệu hay rủi ro hư hỏng phần cứng thực tế.

---

## 4. Tính sáng tạo & Giải pháp kỹ thuật công nghệ 5G đã triển khai

### 4.1. Kiến trúc hệ thống & Tính sáng tạo nổi bật

1. **Mô hình phối hợp lai UAV-gNB + Xe thông tin quân sự 6×6 (5G IAB + NTN):**
   * **Xe thông tin quân sự 6×6** (`ground_base_station`) bố trí tại bãi chỉ huy an toàn `(240, 240 m)` với cột ăng-ten rút `25 m` và chảo vệ tinh **5G NTN**, đóng vai trò trạm gốc truyền dẫn ngược.
   * **UAV-gNB** (`x500_base`) cất cánh từ Helipad `(350, 350 m)`, bay tự hành trong vùng `2000 × 2000 m` (độ cao `50–100 m`) để vừa phủ sóng Access tới người dùng di động, vừa duy trì tuyến Backhaul không dây về xe. Khi chuyển về `Xe Phát Trực Tiếp`, UAV tự bay về Helipad hạ độ cao êm trước khi tắt motor.
2. **Nền tảng Đồng mô phỏng vòng kín 4 lớp thời gian thực (Closed-loop Co-Simulation):**
   * **Lớp 1 — Mô phỏng vật lý 3D (Gazebo Sim 8 — `worlds/`, `models/`):** Bản đồ đô thị thảm họa tỷ lệ `1:10` (`[-100, 100]² m`) với các tòa nhà cao tầng (`20–34 m`) và `96` cây xanh tạo hiệu ứng che khuất **Dense Urban NLoS**.
   * **Lớp 2 — Điều phối phân tán (ROS 2 Humble — `ros2_ws/`):**
     * `uav_fleet_controller`: Bộ điều khiển bám quỹ đạo `20 Hz` có bộ lọc làm mượt mục tiêu và quy trình hạ cánh an toàn khi chuyển sang `vehicle_direct`.
     * `ppo_policy_node`: Node suy luận chính sách **`SPOR`** (`2 Hz`) hỗ trợ tới **`80` user** (`MODEL_USER_SLOTS = 80`), kiểm tra toàn vẹn mô hình bằng **`SHA-256`**.
     * `ns3_co_sim_bridge`: Cầu nối UDP cổng `9998` (`~6.7 Hz` / chu kỳ `150 ms`) giao tiếp trực tiếp với máy chủ vô tuyến **5G-LENA**, hỗ trợ đổi IP máy 2 qua mạng LAN.
     * `live_dashboard_node`: Máy chủ Web Dashboard cổng `8080`, tích hợp API chạy benchmark đa tập (`scripts/compare_vehicle_vs_uav.py`).
   * **Lớp 3 — Mô phỏng 5G NR Full-Stack chuẩn 3GPP (C++ `ns-3-dev` + `5G-LENA nr` v5.3 — `ns3_sim/uav_iot_5glena_server.cc`):**
     * Sử dụng kiến trúc **Multi-Fidelity / Split-UE** độc đáo giải quyết nghẽn cổ chai đơn luồng của NS-3: mô phỏng **100% full-stack 3GPP** (`NrGnbPhy`, `NrUePhy`, `NrChannelHelper` UMa, `NrMacSchedulerOfdmaPF`, HARQ, RLC, PDCP, `NrPointToPointEpcHelper`, UDP `SeqTsHeader`) cho `K = 8` UE trọng tâm (`FG`), đồng thời gom `N - 8` UE nền (`BG`) thành mặt nạ chiếm dụng PRB/RBG (`NrMacSchedulerNs3::SetDlNotchedRbgMask`) và mức tăng nhiễu nền IoT (`NrUePhy::SetNoiseFigure`) tiêm thẳng vào MAC/PHY của 5G-LENA.
     * Chạy theo cửa sổ đại diện `20 ms` trong mỗi chu kỳ `150 ms` của ROS 2, đạt tốc độ **`~40 ms/bước (~24–25 Hz)`** ngay cả ở tải `80 UE`.
   * **Lớp 4 — Giám sát, Đối chứng Live & Điều khiển trực quan (`web_dashboard/index.html`):** Cho phép điều khiển UAV tự động/thủ công, đổi số user (`20–80`) và xác suất Poisson (`0.2–0.8`), giám sát từng user kèm nhãn `FG`/`BG`, chạy **So Sánh Live trực tiếp (`30s / 60s / 120s / pha`)** vẽ đồ thị $R_s(t)$ với 2 nút **`⬇ Tải CSV Chi Tiết`** & **`⬇ Tải CSV Tóm Tắt`** luôn hiển thị (tải được ngay khi đang chạy), hoặc chạy **Benchmark Đa Tập 5G-LENA** kèm nút **`⬇ Tải CSV Đa Tập`**.

### 4.2. Các công nghệ 5G NR chuẩn 3GPP đã hiện thực hóa

| Thành phần 5G NR | Thông số & Cơ chế triển khai trong hệ thống |
|---|---|
| **Băng tần & Kênh Access** | **3GPP 5G NR Sub-6 GHz Band n78** (`3.5 GHz`), băng thông `B = 20 MHz` ($\mu = 0$, `106 RBG`), `EIRP = 41.02 dBm` (`Pt = 4.0 W + 5 dBi`), UE `NoiseFigure = 5.0 dB` (+ động `IoT` nền), ngưỡng giải mã **`SNR ≥ 5.0 dB`** (QPSK / `CQI ≥ 4`). |
| **Mô hình kênh 3GPP UMa** | **`FG` Full-Stack:** `NrChannelHelper` cấu hình `("UMa", "Default", "ThreeGpp")` (`ThreeGppUmaPropagationLossModel` + `ThreeGppChannelModel`). **`BG` & Twin AI:** **3GPP TR 38.901 UMa** ($\alpha_{\mathrm{LoS}}=38.88, \beta_{\mathrm{LoS}}=22.0, \alpha_{\mathrm{NLoS}}=24.42, \beta_{\mathrm{NLoS}}=39.08$, Clutter `+4.0 dB`) + xác suất LoS Dense Urban Al-Hourani ($\eta=12.08, \varsigma=0.11$). |
| **AMC & Đo PHY thực (3GPP TS 38.214)** | Thu trực tiếp SINR/CQI từng UE `FG` qua trace **`DlDataSinr`**, **`DlCtrlSinr`**, **`CqiFeedbackTrace`**, ánh xạ **`CQI (1–15)`**, **`MCS (0–27)`** và điều chế thích ứng **`QPSK` → `16QAM` → `64QAM` → `256QAM`**. |
| **5G Network Slicing & MAC Scheduler** | Lập lịch **`NrMacSchedulerOfdmaPF`** kết hợp **`NrQosFlow`** tách **`URLLC`** (`NGBR_LOW_LAT_EMBB`, ưu tiên `×1.35`, gói `256 B / 2 ms`, ưu tiên vào tầng `FG`) và **`eMBB`** (`GBR_CONV_VOICE`, trọng số `×1.0`, gói `768 B / 2 ms`). |
| **Multi-Fidelity Split-UE** | Chiếm dụng RBG nền trực tiếp qua **`NrMacSchedulerNs3::SetDlNotchedRbgMask()`** (`106` RBG) và tiêm nhiễu nền IoT trực tiếp vào `NrInterference` qua **`NrUePhy::SetNoiseFigure()`**. |
| **5G IAB Backhaul** | Tuyến truyền dẫn ngược **UAV-gNB ↔ Xe quân sự** theo chuẩn **3GPP TR 36.777 (`UMa-AV`)** trên sóng mang `40 MHz`, MIMO Beamforming gain `+12 dBi`, giám sát liên tục LoS, SNR, CQI, MCS, dung lượng (`Mbps`) và trạng thái (`CONNECTED` / `DEGRADED` / `DIRECT_TX`). |

### 4.3. Giải pháp AI tối ưu hóa quỹ đạo 3D & tài nguyên vô tuyến (`SPOR`)

* Triển khai thuật toán Học tăng cường sâu duy nhất **`SPOR`** (*Shared Feature Extraction PPO + SGDR*, `spor_uav.zip`, 300.000 bước / 3.000 tập) trong `ppo/spor_models.py` và `ppo/uav_relay_env.py`:
  * **Kiến trúc SFE (`256 → 256 ReLU`):** Dùng chung bộ trích xuất đặc trưng giữa mạng Actor và Critic, kết hợp lịch học **SGDR (Cosine Annealing with Warm Restarts)** giúp tăng tốc độ hội tụ và tránh tối ưu cục bộ.
  * **Tối ưu hóa liên hợp (Joint Optimization):** Tại mỗi bước thời gian ($\Delta t = 2.0\text{ s}$, điều khiển ROS `2 Hz`), tác tử AI đồng thời quyết định **quỹ đạo bay 3D `(x, y, h)`**, **liên kết người dùng (User Association)** và **phân bổ băng thông OFDMA** cho tối đa **`80` người dùng di động** (vận tốc Maxwell–Boltzmann $v_{\mathrm{rms}} = 2.2\text{ m/s}$, nhu cầu Poisson $P_i \in [0.2, 0.8]$).
  * **Hàm thưởng đa mục tiêu:**
    $$r_t = 0.4\,r_{\mathrm{dtr}} + 0.4\,r_{\mathrm{ser}} - 0.2\,r_{\mathrm{dis}}$$
    cân bằng đồng thời giữa tốc độ truyền dữ liệu chuẩn hóa ($r_{\mathrm{dtr}}$), tỷ lệ người dùng được phục vụ ($r_{\mathrm{ser}}$) và phạt khoảng cách tới cụm người dùng ($r_{\mathrm{dis}}$).

### 4.4. Kết quả thực nghiệm định lượng

#### A. Đo đạc thực tế trên `5G-LENA` (`nr` v5.3) — Monolithic vs. Split-UE & UAV vs. Xe trực tiếp
*(Trích từ `comparison_results/split_ue_benchmark.json`, cửa sổ `20 ms`, $\mu = 0$, `106 RBG`, biên dịch `optimized -O3`):*

| Kịch bản (`5G-LENA`) | Warm-up | Bước TB (`p95`) | Tần số | Tăng tốc | RBG nền / IoT | $R_s$ (%) | Tốc độ (Mbps) | Delay (ms) | PDR (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Monolithic J=30 (UAV)** | `0.39 s` | `209.5 ms` (`240.4`) | `4.8 Hz` | 1.00× | `0/106` · `+0.00 dB` | `71.7%` | `23.86` | `17.43` | `55.4%` |
| **Split-UE J=30 (FG=8, BG=22)** | **`0.06 s`** | **`42.0 ms`** (`44.0`) | **`23.8 Hz`** | **4.98×** | `36.8/106` · `+0.44 dB` | `79.4%` | `34.18` | `6.59` | `95.3%` |
| **Monolithic J=60 (UAV)** | `1.24 s` | `740.1 ms` (`1037.3`) | `1.4 Hz` | 1.00× | `0/106` · `+0.00 dB` | `61.3%` | `20.52` | `54.99` | `27.7%` |
| **Split-UE J=60 (FG=8, BG=52)** | **`0.07 s`** | **`39.7 ms`** (`43.9`) | **`25.2 Hz`** | **18.65×** | `73.4/106` · `+2.33 dB` | `64.1%` | `45.96` | `6.96` | `85.0%` |
| **Monolithic J=80 (UAV)** | `2.27 s` | `489.2 ms` (`733.2`) | `2.0 Hz` | 1.00× | `0/106` · `+0.00 dB` | `23.0%` | `4.84` | `66.74` | `4.9%` |
| **Split-UE J=80 (FG=8, BG=72)** | **`0.06 s`** | **`40.8 ms`** (`47.3`) | **`24.5 Hz`** | **11.98×** | `84.1/106` · `+2.93 dB` | **`57.3%`** | **`48.91`** | **`11.24`** | **`95.0%`** |
| **Split-UE J=80 (`Pi=0.2`)** | `0.06 s` | `46.5 ms` (`50.3`) | `21.5 Hz` | — | `12.2/106` · `+0.05 dB` | `70.1%` | `18.76` | `11.33` | `88.2%` |
| **Split-UE J=80 (`Xe trực tiếp`)** | `0.06 s` | `21.1 ms` (`30.2`) | `47.4 Hz` | — | `0.0/106` · `+0.00 dB` | `4.8%` | `1.26` | `103.83` | `14.7%` |

* **Điểm nổi bật trên stack 5G-LENA:**
  * Kiến trúc **Split-UE** tăng tốc mô phỏng **4.98× (`J=30`)**, **18.65× (`J=60`)** và **11.98× (`J=80`)**, giảm thời gian khởi động tới **36.63×** (`2.27 s → 0.06 s`), giữ nhịp ổn định **`~24–25 Hz`** để đồng bộ mượt real-time với Gazebo & ROS 2.
  * Ở tải tối đa `J = 80` (`P_i = 0.5`), **UAV-gNB** phục vụ được số người dùng **gấp ~11.9 lần** so với **Xe phát trực tiếp** (`57.3%` vs `4.8%`) với độ trễ giảm từ **`103.83 ms`** xuống **`11.24 ms`** và PDR tăng từ **`14.7%`** lên **`95.0%`**.

#### B. Cơ sở chọn thuật toán AI `SPOR` & Kiểm định mô hình 80-user
* **Đối chứng chọn thuật toán (`ppo/results/evaluation.json`, 30 tập held-out trước khi chuẩn hóa về duy nhất `SPOR`):** `SPOR` đạt phần thưởng **`0.6925`** và tỷ lệ phục vụ **`64.94%`** (**vượt +62.19%** so với `PPO` `40.04%` và **+72.94%** so với `DDPG` `37.55%`), đồng thời giảm khoảng cách phục vụ trung bình **29.02%** so với `DDPG` (`764.66 m` vs `1077.25 m`).
* **Kiểm định mô hình `SPOR` 80-user tái huấn luyện dưới kênh 3GPP TR 38.901 UMa (`ppo/models/ppo_model_meta.json`, 300.000 bước):** đạt `mean_step_reward = 0.5992`, `sum_rate = 73.30 Mbps`, `avg_service_dist = 772.52 m`, `service_ratio = 42.33%` và `ee = 0.4718 Mbit/J`.
* **Kiểm thử tích hợp khép kín (`scripts/verify_system.py` với `SPOR` + `5G-LENA Split-UE` ở `J = 60`):** `UAV + SPOR` đạt `37.88 Mbps`, `R_s = 53.1% (17/32)`, `Delay = 5.64 ms`, `PDR = 100.0%` (`compute = 44.7 ms`), vượt trội so với `Xe trực tiếp` (`10.12 Mbps`, `R_s = 21.9% (7/32)`).

#### C. Benchmark Đa Tập & Đối chứng 4 bậc trên vùng lũ liên xã `5 km × 5 km` (`16e/4p` + `TR 36.777 UMa-AV` + `2 Parallel NS-3 Workers`)
* **Chứng minh vai trò AI `SPOR` (pha xác lập `t ≥ 25`, 5 tập × `J = 60`, `P_i = 0.5`):**
  * `VEH_direct`: `0.43%` (`0.49 Mbps`, `Dist 3036 m`) → `FP_helipad`: `35.62%` (`35.16 Mbps`, `Dist 2689 m`) → `FP_center`: `81.62%` (`70.10 Mbps`, `Dist 1450 m`) → **`SPOR`**: **`84.22%` (`79.92 Mbps`, `SNR 22.0 dB`, `Dist 1355 m`, `Delay 8.68 ms`)**.
* **Benchmark đa tập cùng seed (`comparison_results/comparison_summary.csv`, 5 tập/mức user, `P_i = 0.5`, `58.6 s`):**
  * `J = 30`: Xe `0.34%` (`0.21 Mbps`) vs UAV+SPOR **`72.27%`** (`37.62 Mbps`, `7.1 ms`, Backhaul `463.20 Mbps / 34.84 dB`).
  * `J = 60`: Xe `0.25%` (`0.18 Mbps`) vs UAV+SPOR **`80.95%`** (`77.67 Mbps`, `8.5 ms`, Backhaul `466.78 Mbps / 35.11 dB`).
  * `J = 80`: Xe `0.04%` (`0.05 Mbps`) vs UAV+SPOR **`73.83%`** (`69.25 Mbps`, `14.0 ms`, Backhaul `352.67 Mbps / 26.40 dB`).
* **Kiểm thử tích hợp khép kín (`scripts/verify_system.py`, `J = 60`, `16e/4p`):**
  * `UAV + SPOR`: **`67.74 Mbps`**, `R_s = 96.9% (31/32)`, `RI = 1.38/2`, `LoS = 74.9%`, `Delay = 6.83 ms`, `PDR = 83.8%`, `Sticky = 7/8 Reassign = 0`, `compute = 92.3 ms`.
  * `Parallel 2W`: `UAV 81.2% (R_5dB = 2176 m)` vs `Xe 9.4% (R_5dB = 487 m, LoS = 1.3%)`, `Wall = 104.5 ms`.
* **Đo So Sánh Live trên Gazebo + ROS 2 + 5G-LENA (`wic2026_live_summary_2026-12-20T08-19-56.csv`, 600 mẫu/pha):**
  * `Xe Phát Trực Tiếp`: `R_s = 19.01%`, `10.37 Mbps`, `Delay = 49.17 ms`, `PDR = 45.33%`.
  * `UAV-gNB + SPOR (Toàn pha)`: `R_s = 25.60%`, `13.37 Mbps`, `Delay = 40.43 ms`, `PDR = 61.86%`, Backhaul `528.52 Mbps`.
  * `UAV-gNB + SPOR (Xác lập >10s, 550 mẫu)`: **`R_s = 25.88%`**, **`13.40 Mbps`**, **`Delay = 38.77 ms`**, **`PDR = 62.53%`**, Backhaul `509.52 Mbps`.
* **Tài liệu & Slide đi kèm:** [WIC_2026_HO_SO_DU_THI.md](WIC_2026_HO_SO_DU_THI.md) (theo 8 tiêu chí chấm điểm 100 điểm), [WIC_2026_Slide_Ky_Thuat.pdf](WIC_2026_Slide_Ky_Thuat.pdf) & [WIC_2026_Slide_Ky_Thuat.html](WIC_2026_Slide_Ky_Thuat.html) (15 trang tối giản), [comparison_results/split_ue_benchmark_chart.png](comparison_results/split_ue_benchmark_chart.png).
