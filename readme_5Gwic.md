# WIC-2026: Giải Pháp Mạng Truyền Thông Khẩn Cấp 5G NR Trên UAV-gNB Phối Hợp Xe Thông Tin Cơ Động 6×6

Tài liệu này trình bày cơ sở thực tiễn tại Việt Nam, đối tượng người dùng & bằng chứng xác thực, tính tác động xã hội – hòa nhập – bền vững, cùng tính sáng tạo và giải pháp kỹ thuật công nghệ **5G NR** (`5G-LENA` / module `nr` v5.3 kiến trúc **Multi-Fidelity Split-UE**) đã triển khai trong hệ thống **WIC-2026**.

---

## 1. Đặc điểm thực tiễn & Bối cảnh Việt Nam hiện tại cần gì?

* **Thiên tai cực đoan gây đứt gãy hạ tầng viễn thông trên diện rộng:** Việt Nam là một trong những quốc gia chịu tác động nặng nề nhất bởi bão, lũ lụt và sạt lở đất (điển hình như siêu bão Yagi 2024 và các đợt lũ lịch sử miền Trung – miền Bắc). Khi thiên tai xảy ra, lưới điện bị cắt, cáp quang bị đứt, hàng nghìn trạm BTS mặt đất tê liệt khiến khu vực thảm họa rơi vào tình trạng **"mất trắng thông tin"**.
* **Hạn chế của xe phát sóng cơ động truyền thống (COW) trong địa hình Việt Nam:**
  * Ở các vùng ngập lụt liên xã nhà thấp tầng miền Trung cũng như đô thị nhiều nhà cao tầng và cây xanh, cột ăng-ten mặt đất (`~20–25 m`) bị che khuất nặng theo **3GPP TR 38.901 `UMa-Terrestrial`** (`LoS ~1.3–3.6%`, bán kính phủ chỉ **`R_5dB ≈ 487 m`**), và xe cơ giới khó tiến sâu vào tâm vùng ngập lụt, chia cắt.
* **Nhu cầu cấp thiết của Việt Nam hiện nay:**
  * Cần một **hạ tầng phát sóng 5G cơ động trên không (UAV-gNB)** gắn mảng phẳng **`2×4×2` (16 anten)** có khả năng cất cánh tức thời lên độ cao `50–100 m`, thiết lập tầm nhìn thẳng (LoS, **3GPP TR 36.777 `UMa-AV`**, **`R_5dB ≈ 1.8–2.23 km`**), phủ sóng linh hoạt cho các cụm xã cô lập trong vùng lũ **`5000 m × 5000 m` (tỷ lệ `1:25`)**.
  * Khai thác hiệu quả băng tần **5G NR n78 (3.5 GHz)** đang được thương mại hóa tại Việt Nam, đồng thời đáp ứng yêu cầu **phân luồng ưu tiên khẩn cấp** để lực lượng cứu hộ luôn duy trì đường truyền siêu ổn định, độ trễ thấp, không bị nghẽn bởi lưu lượng thông thường.

---

## 2. Người dùng mục tiêu & Bằng chứng xác thực vấn đề

### 2.1. Nhóm người dùng mục tiêu

| Nhóm người dùng | Vai trò & Nhu cầu kết nối | Phân luồng 5G (Slice & QoS Flow) |
|---|---|---|
| **Lực lượng cứu hộ, cứu nạn & y tế tuyến đầu** | Gửi tọa độ GPS, liên lạc chỉ huy, truyền dữ liệu cứu nạn thời gian thực với độ trễ thấp và độ tin cậy cao. | **`URLLC`** (`NrQosFlow::NGBR_LOW_LAT_EMBB`, ưu tiên lập lịch `×1.35`, gói `256 B / 2 ms`, luôn được ưu tiên vào tầng `FG` full-stack) |
| **Người dân mắc kẹt trong vùng thiên tai** | Di chuyển tìm nơi trú ẩn, cần kết nối 5G ổn định để gọi cứu trợ, báo vị trí an toàn và nhận cảnh báo thiên tai. | **`eMBB`** (`NrQosFlow::GBR_CONV_VOICE`, chia sẻ băng thông OFDMA động, gói `768 B / 2 ms`) |
| **Đơn vị vận hành & chỉ huy** *(Quân đội, Ban chỉ đạo PCTT, Nhà mạng)* | Vận hành **Xe thông tin cơ động 6×6** tại bãi chỉ huy an toàn `(600, 600 m)`, giám sát KPI 5G-LENA thời gian thực qua Web Dashboard và điều phối UAV tự động/thủ công. | **Điều phối & 5G IAB Backhaul** (`40 MHz`, Donor `10 W / 40 dBm`, `+24 dBi`, 3GPP TR 36.777 `UMa-AV`) + **2 Parallel Shadow Workers** |

### 2.2. Bằng chứng xác thực vấn đề
* **Bằng chứng thực tiễn tại Việt Nam:** Trong các đợt thiên tai lớn (như bão Yagi tháng 9/2024), hàng loạt địa phương bị mất sóng di động và gián đoạn cáp quang nhiều ngày liền do đổ cột ăng-ten, ngập trạm BTS và mất điện lưới, làm chậm trễ nghiêm trọng công tác điều phối cứu nạn.
* **Bằng chứng kỹ thuật đối chứng trực tiếp trên mô phỏng full-stack 5G-LENA (`ns3_sim/uav_iot_5glena_server.cc`):** Hệ thống tích hợp sẵn **2 Parallel Shadow NS-3 Workers** (`:9998` UAV chính + `:9999` Xe đối chứng tức thời) và công cụ **So Sánh Live (`30s / 60s / 120s / pha`)** trên Web Dashboard (`http://localhost:8080`):
  * **`Xe Phát Trực Tiếp` (`vehicle_direct`):** UAV tự động bay về Helipad `(875, 875 m)` và hạ cánh an toàn, chỉ dùng cột ăng-ten `25 m` tại `(600, 600 m)` phát 5G trực tiếp (kênh `TR 38.901 UMa-Terrestrial`, `R_5dB ≈ 487 m`). Trên vùng lũ liên xã **`5 km × 5 km`** (`comparison_results/comparison_summary.csv`, `5` tập/mức, `16e/4p`, `P_i = 0.5`): ở `J = 60` chỉ đạt **`0.25%`** (`0.18 Mbps`, `Delay 43.4 ms`); ở `J = 80` chỉ đạt **`0.04%`** (`0.05 Mbps`, `Delay 44.8 ms`).
  * **`SPOR (UAV 5G NR)`:** UAV-gNB tự động cất cánh lên `50–100 m`, bay bám theo cụm xã ngập lụt và giữ tuyến **5G IAB Backhaul** (`10 W / +24 dBi`) về xe quân sự $\rightarrow$ ở **`J = 60`** đạt **`80.95%`** (**`77.67 Mbps`**, `Delay 8.50 ms`, `SNR 20.7 dB`, Backhaul `466.78 Mbps`); ở **`J = 80`** đạt **`73.83%`** (**`69.25 Mbps`**, `Delay 14.01 ms`, `SNR 14.1 dB`, Backhaul `352.67 Mbps`).

---

## 3. Tính tác động xã hội, hòa nhập & bền vững

* **Tác động xã hội (Social Impact):**
  * Khôi phục "mạch máu thông tin" trong **giờ vàng cứu nạn**, rút ngắn thời gian xác định vị trí nạn nhân và điều phối lực lượng cứu hộ, góp phần giảm thiểu thương vong và thiệt hại tài sản.
  * Giảm rủi ro cho con người khi không cần đưa kỹ thuật viên hay xe phát sóng tiến sâu vào vùng sạt lở, ngập sâu.
* **Tính hòa nhập (Inclusivity):**
  * **Công bằng hóa khả năng tiếp cận sóng (Fairness):** Hàm thưởng đa mục tiêu của AI `SPOR` không chỉ tối đa hóa tổng tốc độ cho một nhóm nhỏ người dùng ở gần trạm, mà tối ưu đồng thời **tỷ lệ người dùng được phục vụ (`Service Ratio`)** và **khoảng cách phục vụ**, giúp người dân ở vùng lõm/khuất sóng vẫn có cơ hội kết nối.
  * **Phục vụ đa đối tượng song song:** Cơ chế **5G Network Slicing** bảo vệ đường truyền ưu tiên cho đội cứu hộ (`URLLC`) mà vẫn duy trì băng thông hợp lý cho người dân (`eMBB`).
* **Tính bền vững (Sustainability):**
  * **Tối ưu hiệu suất năng lượng bay:** Tích hợp mô hình công suất đẩy cánh quạt vật lý (*Zeng et al., 2019* trong `ppo/uav_bs_env.py`), duy trì hiệu suất năng lượng ổn định (~`0.9989 Mbit/J` ở tập đối chứng tiền chuẩn hóa và **`0.4634 Mbit/J`** trên vùng lũ liên xã `5 × 5 km` với `v_max = 25 m/s` dưới kênh `3GPP TR 36.777 UMa-AV`).
  * **Tái sử dụng hạ tầng & không xả thải xây dựng:** Kiến trúc **5G IAB (Integrated Access and Backhaul)** tận dụng trực tiếp xe thông tin cơ động có sẵn để truyền dẫn ngược không dây, không cần kéo cáp tạm thời.
  * **Bền vững trong huấn luyện & diễn tập:** Nền tảng **Digital Twin (Gazebo + ROS 2 + 5G-LENA)** được đóng gói hoàn chỉnh qua `Dockerfile` và `docker-compose.yml`, cho phép kiểm thử, huấn luyện AI và diễn tập cứu hộ lặp lại không giới hạn mà không tốn chi phí nhiên liệu hay rủi ro hư hỏng phần cứng thực tế.

---

## 4. Tính sáng tạo & Giải pháp kỹ thuật công nghệ 5G đã triển khai

### 4.1. Kiến trúc hệ thống & Tính sáng tạo nổi bật

1. **Mô hình phối hợp lai UAV-gNB + Xe thông tin quân sự 6×6 (5G IAB + NTN):**
   * **Xe thông tin quân sự 6×6** (`ground_base_station`) bố trí tại bãi chỉ huy an toàn `(600, 600 m)` (`(-76, -76)` Gazebo) với cột ăng-ten rút `25 m` và chảo vệ tinh **5G NTN**, đóng vai trò trạm gốc truyền dẫn ngược.
   * **UAV-gNB** (`x500_base`, gắn mảng phẳng **`2×4×2` 16 anten PCB `~9×17 cm`** dưới bụng + radome `5G IAB` phía trên) cất cánh từ Helipad `(875, 875 m)` (`(-65, -65)` Gazebo), bay tự hành trong vùng **`5000 × 5000 m`** (độ cao `50–100 m`, `v_max = 25 m/s`) để vừa phủ sóng Access tới các cụm xã cô lập, vừa duy trì tuyến Backhaul không dây `10 W / +24 dBi` về xe. Khi chuyển về `Xe Phát Trực Tiếp`, UAV tự bay về Helipad hạ độ cao êm trước khi tắt motor.
2. **Nền tảng Đồng mô phỏng vòng kín 4 lớp thời gian thực (Closed-loop Co-Simulation):**
   * **Lớp 1 — Mô phỏng vật lý 3D (Gazebo Sim 8 — `worlds/`, `models/`):** Bản đồ **khu dân cư thấp tầng ngập lụt miền Trung / ngoại ô** tỷ lệ **`1:25`** (`[-100, 100]² m` $\leftrightarrow$ `5000 × 5000 m`) với nhà `1–3 tầng` (`2.8–8.4 m`, mái tôn xanh & mái ngói), trạm y tế (`8.2 m`), `10` vùng ngập nước xanh bùn, `3` điểm cháy thấp và `96` cây xanh.
   * **Lớp 2 — Điều phối phân tán (ROS 2 Humble — `ros2_ws/`):**
     * `uav_fleet_controller`: Bộ điều khiển bám quỹ đạo `20 Hz` có bộ lọc làm mượt mục tiêu và quy trình hạ cánh an toàn khi chuyển sang `vehicle_direct`.
     * `ppo_policy_node`: Node suy luận chính sách **`SPOR`** (`2 Hz`) hỗ trợ tới **`80` user** (`MODEL_USER_SLOTS = 80`), kiểm tra toàn vẹn mô hình bằng **`SHA-256`**.
     * `ns3_co_sim_bridge`: Cầu nối UDP song song (`:9998` UAV chính + `:9999` **Shadow NS-3 Worker** đối chứng Xe trực tiếp, `~6.7 Hz` / chu kỳ `150 ms`, kiểm tra `req_step_id`), hỗ trợ đổi IP worker qua mạng LAN.
     * `live_dashboard_node`: Máy chủ Web Dashboard cổng `8080`, tích hợp API chạy benchmark đa tập (`scripts/compare_vehicle_vs_uav.py`).
   * **Lớp 3 — Mô phỏng 5G NR Full-Stack chuẩn 3GPP (C++ `ns-3-dev` + `5G-LENA nr` v5.3 — `ns3_sim/uav_iot_5glena_server.cc`):**
     * Sử dụng kiến trúc **Multi-Fidelity / Split-UE** độc đáo giải quyết nghẽn cổ chai đơn luồng của NS-3: mô phỏng **100% full-stack 3GPP** (`NrGnbPhy`, `NrUePhy`, `ThreeGppUmaAvChannelConditionModel`, `DirectPathBeamforming`, `NrMacSchedulerOfdmaPF`, HARQ, RLC, PDCP, `NrPointToPointEpcHelper`, UDP `SeqTsHeader`) cho `K = 8` UE trọng tâm (`FG`) với **Sticky FG (`1600 m / +350 m`)** và lọc gói cũ `g_slotResetSimTime`, đồng thời gom `N - 8` UE nền (`BG`) thành mặt nạ chiếm dụng PRB/RBG (`NrMacSchedulerNs3::SetDlNotchedRbgMask`) và mức tăng nhiễu nền IoT (`NrUePhy::SetNoiseFigure`) tiêm thẳng vào MAC/PHY của 5G-LENA.
     * Đạt **`~92 ms/bước` (`~104.5 ms` song song 2 Worker)** ở cấu hình **Massive MIMO `16e/4p`** (và **`~40 ms/bước` / `~24–25 Hz`** ở chế độ SISO `--mimo=0`), nằm gọn trong chu kỳ `150 ms` của ROS 2.
   * **Lớp 4 — Giám sát, Đối chứng Live & Điều khiển trực quan (`web_dashboard/index.html`):** Hiển thị vòng phủ động **`Phủ 5dB` / `Lõi 15dB`**, **`channel_model`**, **`avg_los_prob_pct`**, dòng **`Đối Chứng Song Song (NS-3 #2 · Xe 25m)`**, cho phép điều khiển UAV tự động/thủ công, đổi số user (`20–80`) và xác suất Poisson (`0.2–0.8`), giám sát từng user kèm nhãn `FG`/`BG`, chạy **So Sánh Live trực tiếp (`30s / 60s / 120s / pha`)** kèm 2 nút **`⬇ Tải CSV Chi Tiết`** & **`⬇ Tải CSV Tóm Tắt`**, hoặc chạy **Benchmark Đa Tập 5G-LENA** kèm nút **`⬇ Tải CSV Đa Tập`**.

### 4.2. Các công nghệ 5G NR chuẩn 3GPP đã hiện thực hóa

| Thành phần 5G NR | Thông số & Cơ chế triển khai trong hệ thống |
|---|---|
| **Băng tần & Massive MIMO** | **3GPP 5G NR Sub-6 GHz Band n78** (`3.5 GHz`), băng thông `B = 20 MHz` ($\mu = 0$, `106 RBG`), gNB **`2×4×2` (16e/4p, PCB `~9×17 cm`)** × UE **`1×2×2` (4e/2p)**, `DirectPathBeamforming`, `NrCbTypeOneSp`, `NrPmSearchFast`, `Rank ≤ 2`, `TxPower = 36.02 dBm (4.0 W)` (chế độ `--mimo=0` SISO fallback `41.02 dBm` EIRP), UE `NoiseFigure = 5.0 dB` (+ động `IoT` nền), ngưỡng giải mã **`SNR ≥ 5.0 dB`**. |
| **Mô hình kênh 3D theo độ cao** | **`ThreeGppUmaAvChannelConditionModel`** gắn vào `SpectrumChannel` của `5G-LENA` và tầng `BG`: **UAV (`h > 30 m`)** dùng **3GPP TR 36.777 Table B-1 (`UMa-AV`, `R_5dB ≈ 1.8–2.23 km`)**; **Xe mặt đất (`h = 25 m`)** dùng **3GPP TR 38.901 Table 7.4.2-1 (`UMa-Terrestrial`, `R_5dB ≈ 487 m`)** + breakpoint $d_{\mathrm{BP}}$ + Clutter `+4.0 dB`. |
| **AMC & Đo PHY thực (3GPP TS 38.214)** | Thu trực tiếp SINR/CQI/RI từng UE `FG` qua trace **`DlDataSinr`**, **`DlCtrlSinr`**, **`CqiFeedbackTrace`**, ánh xạ **`CQI (1–15)`**, **`MCS (0–27)`**, **`RI (1–2)`** và điều chế thích ứng **`QPSK` → `16QAM` → `64QAM` → `256QAM`**. |
| **5G Network Slicing & MAC Scheduler** | Lập lịch **`NrMacSchedulerOfdmaPF`** kết hợp **`NrQosFlow`** tách **`URLLC`** (`NGBR_LOW_LAT_EMBB`, ưu tiên `×1.35`, gói `256 B / 2 ms`, ưu tiên vào tầng `FG`) và **`eMBB`** (`GBR_CONV_VOICE`, trọng số `×1.0`, gói `768 B / 2 ms`). |
| **Split-UE + Sticky FG + 2 Workers** | **Sticky FG (`1600 m / +350 m`)** + lọc gói cũ `g_slotResetSimTime`, chiếm dụng RBG nền qua **`SetDlNotchedRbgMask()`**, tiêm nhiễu nền IoT qua **`SetNoiseFigure()`**, minh bạch nhãn `5G_LENA_MEASURED` / `BG_ANALYTICAL`, và chạy **2 Parallel Shadow NS-3 Workers (`:9998` + `:9999`)**. |
| **5G IAB Backhaul** | Tuyến truyền dẫn ngược **UAV-gNB ↔ Xe quân sự `(600, 600 m)`** theo chuẩn **3GPP TR 36.777 (`UMa-AV`)** trên sóng mang `40 MHz`, Donor **`10 W (40 dBm)`**, ăng-ten định hướng **`+24 dBi`**, giám sát liên tục LoS, SNR, CQI, MCS, dung lượng (`353–467 Mbps`) và trạng thái (`CONNECTED` / `DEGRADED` / `DIRECT_TX`). |

### 4.3. Giải pháp AI tối ưu hóa quỹ đạo 3D & tài nguyên vô tuyến (`SPOR`)

* Triển khai thuật toán Học tăng cường sâu duy nhất **`SPOR`** (*Shared Feature Extraction PPO + SGDR*, `spor_uav.zip`, 300.000 bước / 3.000 tập) trong `ppo/spor_models.py` và `ppo/uav_relay_env.py`:
  * **Kiến trúc SFE (`256 → 256 ReLU`):** Dùng chung bộ trích xuất đặc trưng giữa mạng Actor và Critic, kết hợp lịch học **SGDR (Cosine Annealing with Warm Restarts)** giúp tăng tốc độ hội tụ và tránh tối ưu cục bộ.
  * **Tối ưu hóa liên hợp (Joint Optimization):** Tại mỗi bước thời gian ($\Delta t = 2.0\text{ s}$, điều khiển ROS `2 Hz`), tác tử AI đồng thời quyết định **quỹ đạo bay 3D `(x, y, h)`** (`v_max = 25 m/s`), **liên kết người dùng (User Association)** và **phân bổ băng thông OFDMA** cho tối đa **`80` người dùng di động** tại các cụm xã ngập lụt trên vùng **`5000 × 5000 m`** (`80%` tập trung theo `1–2` tâm cụm với $\sigma = 520\text{ m}$, vận tốc Maxwell–Boltzmann $v_{\mathrm{rms}} = 4.0\text{–}4.5\text{ m/s}$, nhu cầu Poisson $P_i \in [0.2, 0.8]$).
  * **Hàm thưởng đa mục tiêu:**
    $$r_t = 0.4\,r_{\mathrm{dtr}} + 0.4\,r_{\mathrm{ser}} - 0.2\,r_{\mathrm{dis}}$$
    cân bằng đồng thời giữa tốc độ truyền dữ liệu chuẩn hóa ($r_{\mathrm{dtr}}$), tỷ lệ người dùng được phục vụ ($r_{\mathrm{ser}}$) và phạt khoảng cách tới cụm người dùng ($r_{\mathrm{dis}}$).

### 4.4. Kết quả thực nghiệm định lượng

#### A. Kết quả bản hiện hành — Vùng lũ liên xã `5 km × 5 km` (`16e/4p` + `TR 36.777 UMa-AV` + `2 Parallel NS-3 Workers`)
* **Chứng minh vai trò AI `SPOR` (đối chứng 4 bậc pha xác lập `t ≥ 25`, 5 tập × `J = 60`, `P_i = 0.5`):**
  * `VEH_direct (25 m, 600, 600)`: `0.43%` (`0.49 Mbps`, `SNR 0.9 dB`, `Dist 3036.0 m`, `Delay 43.02 ms`).
  * `FP_helipad (875, 875)`: `35.62%` (`35.16 Mbps`, `SNR 13.3 dB`, `Dist 2689.4 m`, `Delay 25.30 ms`).
  * `FP_center (2500, 2500)`: `81.62%` (`70.10 Mbps`, `SNR 17.2 dB`, `Dist 1449.8 m`, `Delay 9.35 ms`).
  * **`SPOR (AI bay tự hành)`**: **`84.22%`** (`79.92 Mbps`, `+14.0%` vs `FP_center`, `SNR 22.0 dB`, `Dist 1355.3 m`, `Delay 8.68 ms`).
* **Benchmark đa tập cùng seed (`comparison_results/comparison_summary.csv`, 5 tập/mức user, `P_i = 0.5`, `58.1 s`):**
  * `J = 30`: Xe `0.34%` (`0.21 Mbps`, `43.2 ms`) vs UAV+SPOR **`72.27%`** (`37.62 Mbps`, `7.05 ms`, `SNR 20.1 dB`, Backhaul `463.20 Mbps / 34.84 dB`).
  * `J = 60`: Xe `0.25%` (`0.18 Mbps`, `43.4 ms`) vs UAV+SPOR **`80.95%`** (`77.67 Mbps`, `8.50 ms`, `SNR 20.7 dB`, Backhaul `466.78 Mbps / 35.11 dB`).
  * `J = 80`: Xe `0.04%` (`0.05 Mbps`, `44.8 ms`) vs UAV+SPOR **`73.83%`** (`69.25 Mbps`, `14.01 ms`, `SNR 14.1 dB`, Backhaul `352.67 Mbps / 26.40 dB`).
* **Kiểm thử tích hợp khép kín (`scripts/verify_system.py`, `J = 60`, `16e/4p`):**
  * `UAV + SPOR`: **`67.74 Mbps`**, `R_s = 96.9% (31/32)`, `MIMO = 2x4x2(16e/4p)x1x2x2`, `RI = 1.38/2`, `RBG = 88/106`, `IoT = +3.86 dB`, `LoS = 74.9%`, `Delay = 6.83 ms`, `PDR = 83.8%`, `Sticky = 7/8 Reassign = 0`, `compute = 92.3 ms`.
  * `Parallel 2W`: `UAV 81.2% (55.81 Mbps, R_5dB = 2176 m)` vs `Xe 9.4% (4.99 Mbps, R_5dB = 487 m, LoS = 1.3%)`, `Wall = 104.5 ms`.

#### B. Kiểm định mô hình AI `SPOR` tái huấn luyện (`5 × 5 km`) & Cơ sở chọn thuật toán
* **Kiểm định mô hình `SPOR` 80-user dưới kênh `3GPP TR 36.777 UMa-AV` + `16e/4p` (`ppo/models/ppo_model_meta.json`, 300.000 bước / `169.4 s`, `v_max = 25 m/s`):** đạt `mean_step_reward = 0.6703`, `norm_dtr = 0.9161`, `sum_rate = 166.175 Mbps`, `service_ratio = 47.57%` (vs `FP` `30.56%`), `avg_service_dist = 1556.13 m` (vs `FP` `3012.43 m`), `ee = 0.4634 Mbit/J` (5 mã `SHA-256` đã cập nhật).
* **Đối chứng chọn thuật toán (*lịch sử tiền chuẩn hóa*, `ppo/results/evaluation.json`, 30 tập held-out):** `SPOR` đạt phần thưởng **`0.6925`** và tỷ lệ phục vụ **`64.94%`** (**vượt +62.19%** so với `PPO` `40.04%` và **+72.94%** so với `DDPG` `37.55%`), đồng thời giảm khoảng cách phục vụ trung bình **29.02%** so với `DDPG` (`764.66 m` vs `1077.25 m`).

#### C. Benchmark tăng tốc `Monolithic` vs. `Split-UE` (*lịch sử SISO `--mimo=0`, `2 × 2 km`*) & Nhật ký Live `20/12/2026`
*(Trích từ `comparison_results/split_ue_benchmark.json`, chế độ SISO `--mimo=0`, cửa sổ `20 ms`, $\mu = 0$, `106 RBG`, biên dịch `optimized -O3`):*

| Kịch bản (`5G-LENA`, SISO lịch sử) | Warm-up | Bước TB (`p95`) | Tần số | Tăng tốc | RBG nền / IoT | $R_s$ (%) | Tốc độ (Mbps) | Delay (ms) | PDR (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Monolithic J=30 (UAV)** | `0.39 s` | `209.5 ms` (`240.4`) | `4.8 Hz` | 1.00× | `0/106` · `+0.00 dB` | `71.7%` | `23.86` | `17.43` | `55.4%` |
| **Split-UE J=30 (FG=8, BG=22)** | **`0.06 s`** | **`42.0 ms`** (`44.0`) | **`23.8 Hz`** | **4.98×** | `36.8/106` · `+0.44 dB` | `79.4%` | `34.18` | `6.59` | `95.3%` |
| **Monolithic J=60 (UAV)** | `1.24 s` | `740.1 ms` (`1037.3`) | `1.4 Hz` | 1.00× | `0/106` · `+0.00 dB` | `61.3%` | `20.52` | `54.99` | `27.7%` |
| **Split-UE J=60 (FG=8, BG=52)** | **`0.07 s`** | **`39.7 ms`** (`43.9`) | **`25.2 Hz`** | **18.65×** | `73.4/106` · `+2.33 dB` | `64.1%` | `45.96` | `6.96` | `85.0%` |
| **Monolithic J=80 (UAV)** | `2.27 s` | `489.2 ms` (`733.2`) | `2.0 Hz` | 1.00× | `0/106` · `+0.00 dB` | `23.0%` | `4.84` | `66.74` | `4.9%` |
| **Split-UE J=80 (FG=8, BG=72)** | **`0.06 s`** | **`40.8 ms`** (`47.3`) | **`24.5 Hz`** | **11.98×** | `84.1/106` · `+2.93 dB` | **`57.3%`** | **`48.91`** | **`11.24`** | **`95.0%`** |
| **Split-UE J=80 (`Pi=0.2`)** | `0.06 s` | `46.5 ms` (`50.3`) | `21.5 Hz` | — | `12.2/106` · `+0.05 dB` | `70.1%` | `18.76` | `11.33` | `88.2%` |
| **Split-UE J=80 (`Xe trực tiếp`)** | `0.06 s` | `21.1 ms` (`30.2`) | `47.4 Hz` | — | `0.0/106` · `+0.00 dB` | `4.8%` | `1.26` | `103.83` | `14.7%` |

* **Điểm nổi bật về tăng tốc kiến trúc Split-UE:** tăng tốc **4.98× (`J=30`)**, **18.65× (`J=60`)** và **11.98× (`J=80`)**, giảm khởi động tới **36.63×** (`2.27 s → 0.06 s`).
* **Nhật ký đo So Sánh Live (*phiên SISO trước nâng cấp, `20/12/2026`*, `wic2026_live_summary_2026-12-20T08-19-56.csv`, 600 mẫu/pha):**
  * `Xe Phát Trực Tiếp`: `R_s = 19.01%`, `10.37 Mbps`, `Delay = 49.17 ms`, `PDR = 45.33%`.
  * `UAV-gNB + SPOR (Toàn pha)`: `R_s = 25.60%`, `13.37 Mbps`, `Delay = 40.43 ms`, `PDR = 61.86%`, Backhaul `528.52 Mbps`.
  * `UAV-gNB + SPOR (Xác lập >10s, 550 mẫu)`: **`R_s = 25.88%`**, **`13.40 Mbps`**, **`Delay = 38.77 ms`**, **`PDR = 62.53%`**, Backhaul `509.52 Mbps`.
* **Tài liệu & Slide đi kèm:** [WIC_2026_HO_SO_DU_THI.md](WIC_2026_HO_SO_DU_THI.md) (theo 8 tiêu chí chấm điểm 100 điểm), [WIC_2026_Slide_Ky_Thuat.pdf](WIC_2026_Slide_Ky_Thuat.pdf) & [WIC_2026_Slide_Ky_Thuat.html](WIC_2026_Slide_Ky_Thuat.html) (15 trang tối giản), [comparison_results/split_ue_benchmark_chart.png](comparison_results/split_ue_benchmark_chart.png).
