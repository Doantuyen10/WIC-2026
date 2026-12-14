# WIC-2026: UAV-gNB 5G NR Emergency Communication Network (Gazebo + ROS 2 + NS-3 + SPOR)

Hệ thống tối ưu hóa quỹ đạo bay 3D và phân bổ tài nguyên vô tuyến **5G NR** cho trạm phát sóng bay không người lái (**UAV-gNB**) phối hợp cùng **Xe thông tin quân sự cơ động 6×6 (5G IAB Backhaul)** phục vụ mạng truyền thông khẩn cấp sau thiên tai. Hệ thống tích hợp nền tảng đồng mô phỏng vòng kín thời gian thực **Gazebo Sim 8 + ROS 2 Humble + C++ NS-3 + Stable-Baselines3 (`SPOR`) + Web Live Dashboard**.

---

## 1. Kiến trúc hệ thống & Tính năng chính

Khi hạ tầng viễn thông mặt đất bị phá hủy do thiên tai, **Xe thông tin quân sự 6×6** được triển khai cơ động tại bãi chỉ huy (`(-76, -76)` $\leftrightarrow$ `(240, 240 m)`) cùng **UAV-gNB** cất cánh từ Helipad (`(-65, -65)` $\leftrightarrow$ `(350, 350 m)`) để phủ sóng **5G NR (3GPP n78, 3.5 GHz, 20 MHz)** cho tối đa `80` người dùng di động trong vùng thảm họa `2000 m × 2000 m`.

Hệ thống gồm 4 lớp đồng mô phỏng vòng kín:
1. **Mô phỏng vật lý 3D (Gazebo Sim 8 + `worlds/` + `models/`)**:
   - Bản đồ đô thị thảm họa tỷ lệ `1:10` (`[-100, 100]² m`) với các tòa nhà cao tầng (`25–34 m`) và `96` cây xanh tạo hiệu ứng che khuất **Dense Urban NLoS**.
   - Mô hình UAV quadrotor 3D (`x500_base`) và **Xe thông tin quân sự 6×6** (`ground_base_station`) trang bị cột ăng-ten rút (`telescopic mast`) và chảo vệ tinh 5G NTN.
2. **Điều phối phân tán (ROS 2 Humble — `ros2_ws/`)**:
   - `uav_fleet_controller`: Bộ điều khiển bám quỹ đạo `20 Hz` với bộ lọc làm mượt mục tiêu.
   - `ppo_policy_node`: Node suy luận chính sách **`SPOR`** (`2 Hz`) với kiểm tra toàn vẹn `SHA-256` (`PPOFleetBridge`).
   - `ns3_co_sim_bridge`: Cầu nối UDP giao tiếp thời gian thực với máy chủ vô tuyến C++ NS-3.
   - `live_dashboard_node`: Máy chủ Web Dashboard tại cổng `8080`.
3. **Mô phỏng kênh truyền 5G NR (C++ NS-3 — `ns3_sim/`)**:
   - Kênh Access **5G NR n78** (`3.5 GHz`, `20 MHz`, `Pt = 4.0 W`) với mô hình che khuất **Dense Urban NLoS** (`η = 12.08, ς = 0.11, σ_sh = 2.0 dB`).
   - Ánh xạ **CQI (`1–15`) / MCS (`0–27`) / Modulation (`QPSK`–`256QAM`)** chuẩn 3GPP TS 38.214.
   - **5G Network Slicing**: Slice **`URLLC`** (ưu tiên đội cứu hộ/y tế với trọng số lập lịch `×1.35` và độ trễ xử lý `0.5 ms`) và Slice **`eMBB`**.
   - **5G IAB Backhaul**: Tính toán trực tiếp liên kết truyền dẫn ngược giữa **UAV-gNB $\leftrightarrow$ Xe Quân Sự** (`40 MHz`, MIMO beamforming `12 dBi`).
   - **Kịch bản đối chứng `vehicle_direct`**: Cho phép **Xe Quân Sự phát 5G trực tiếp** từ cột ăng-ten `25 m` tới các user (không dùng UAV) để so sánh trực tiếp hiệu quả khi có UAV bay hỗ trợ.
4. **Tác tử AI điều phối (`ppo/`)**:
   - Sử dụng duy nhất thuật toán **`SPOR`** (*Shared Feature Extraction PPO + SGDR*), hỗ trợ tối đa **`80` user** (`MODEL_USER_SLOTS = 80`).

---

## 2. Tham số kỹ thuật 5G NR

| Tham số | Ký hiệu | Giá trị |
|---|---|---|
| Vùng hoạt động 3D | $\Omega$ | `2000 × 2000 m`, độ cao UAV $h \in [50, 100]\text{ m}$ |
| Vận tốc tối đa & bước thời gian | $v_{\max}, \Delta t$ | `15 m/s`, `2.0 s` |
| Số người dùng & di động | $J, v_{\mathrm{rms}}$ | `20–80` (mặc định `30`), `2.2 m/s` (Maxwell–Boltzmann) |
| Nhu cầu dịch vụ Poisson | $P_i, [T_{\min}, T_{\max}]$ | `0.2–0.8` (mặc định `0.5`), $\mathcal{U}\{2, 6\}$ slots |
| Băng tần & Băng thông Access | Band, $B$ | **3GPP 5G NR n78** (`3.5 GHz`), `20 MHz` |
| Công suất phát & anten UAV-gNB | $P_t, G_{\mathrm{ant}}, \sigma^2$ | `4.0 W` + `5 dBi` (`41.02 dBm EIRP`), nhiễu `-101 dBm`, ngưỡng $\delta = 5\text{ dB}$ |
| Kênh Đô thị 3GPP TR 38.901 UMa | $\beta_{\mathrm{LoS}}, \beta_{\mathrm{NLoS}}, L_{\mathrm{clutter}}, \sigma_{\mathrm{sh}}$ | `22.0 / 39.08`, `+4.0 dB` tán cây, `4.0 / 6.0 dB` shadowing ($\eta=12.08, \varsigma=0.11$) |
| Tuyến Backhaul 5G IAB | UAV $\leftrightarrow$ Xe (3GPP TR 36.777) | Kênh `40 MHz`, gain `12 dBi`, cột xe `25 m` tại `(240, 240 m)` |

> Chi tiết công thức suy hao đô thị 3GPP TR 38.901 UMa, tổn hao tán cây và bảng Link Budget kiểm chứng xem tại [MO_HINH_KENH_TRUYEN_5G_DO_THI.md](MO_HINH_KENH_TRUYEN_5G_DO_THI.md).

---

## 3. Cấu trúc thư mục

```text
WIC-2026/
├── Dockerfile              # Đóng gói môi trường ROS 2 Humble + Gazebo Harmonic + NS-3 + SB3
├── docker-compose.yml      # Khởi chạy nhanh container headless (cổng 8080, đa nền tảng)
├── docker-compose.gui.yml  # Override mở cửa sổ Gazebo 3D X11 trên máy Linux
├── requirements.txt        # Thư viện Python (PyTorch, Stable-Baselines3, Gymnasium...)
├── ns3_sim/                # Mã nguồn C++ máy chủ kênh truyền 5G NR NS-3
├── ppo/                    # Môi trường Gymnasium, mô hình SPOR (80-user) & bridge suy luận
├── ros2_ws/                # Workspace ROS 2 (uav_iot_relay)
├── scripts/                # Script build NS-3, kiểm thử hệ thống, huấn luyện & khởi chạy live
├── web_dashboard/          # Giao diện Web Live Dashboard (:8080)
├── worlds/                 # Bản đồ 3D Gazebo Sim 8
└── models/                 # Mô hình 3D UAV, xe thông tin quân sự 6x6, khu đô thị
```

---

## 4. Hướng dẫn cài đặt và chạy

### Cách 1: Chạy bằng Docker (Khuyên dùng khi clone từ Git)

**Yêu cầu:** Máy đã cài `Docker` và `Docker Compose`.

1. **Clone repository:**
   ```bash
   git clone https://github.com/Doantuyen10/uav_relay_ros2_ns3.git
   cd uav_relay_ros2_ns3
   ```
2. **Build và chạy ở chế độ Headless (xem trực quan qua Web Dashboard):**
   ```bash
   docker compose up --build
   ```
   Sau khi khởi động xong, mở trình duyệt tại **`http://localhost:8080`**.
3. **Chạy kèm cửa sổ Gazebo 3D (trên máy Linux có màn hình X11):**
   ```bash
   xhost +local:docker
   docker compose -f docker-compose.yml -f docker-compose.gui.yml up --build
   ```
4. **Dừng hệ thống:**
   ```bash
   docker compose down
   ```

---

### Cách 2: Chạy trực tiếp trên máy Ubuntu (Host)

**Yêu cầu:** Ubuntu 22.04, ROS 2 Humble, Gazebo Sim, `ns-3-dev` (mặc định ở `/home/doantuyen/ns-3-dev` hoặc đặt biến môi trường `NS3_DIR`), Python 3.10+.

1. **Cài đặt thư viện Python:**
   ```bash
   pip3 install -r requirements.txt
   ```
2. **Biên dịch máy chủ 5G-LENA Full-Stack NR v5.3 Split-UE (`:9998`):**
   ```bash
   bash scripts/build_5glena_server.sh
   ```
3. **Build workspace ROS 2:**
   ```bash
   source /opt/ros/humble/setup.bash
   cd ros2_ws && colcon build --packages-select uav_iot_relay && cd ..
   ```
4. **Kiểm tra toàn vẹn hệ thống (Gazebo SDF + SHA-256 `SPOR` + NS-3 5G NR):**
   ```bash
   python3 scripts/verify_system.py
   ```
5. **Chạy tool so sánh trực tiếp Trạm Xe Quân Sự vs. UAV-gNB (`SPOR`):**
   ```bash
   python3 scripts/compare_vehicle_vs_uav.py --episodes 10 --users 30,60,80
   ```
   Tool tự khởi chạy máy chủ C++ NS-3 5G NR, mô phỏng cả hai kịch bản trên cùng tập hạt giống ngẫu nhiên và xuất kết quả ra thư mục `comparison_results/` (`comparison_summary.csv`, `comparison_summary.json`, và biểu đồ `comparison_vehicle_vs_uav.png`).
6. **Khởi chạy mô phỏng 3D + ROS 2 + 5G-LENA Split-UE (`:9998`) + Web Dashboard:**
   ```bash
   bash scripts/start_live.sh
   ```
   - *(Tùy chọn tách 5G-LENA sang laptop thứ 2 qua mạng LAN để nhẹ CPU máy chính)*:
     - Trên **Máy 2** (đã build `ns-3-dev + contrib/nr`): chạy `bash scripts/start_5glena_worker.sh`
     - Trên **Máy 1** (Gazebo + ROS 2 + Web): chạy `LENA_HOST=<IP_MAY_2> bash scripts/start_live.sh`, hoặc nhập thẳng IP máy 2 vào ô **`Host`** trong mục **`📡 Động Cơ Mô Phỏng 5G-LENA Full-Stack`** ngay trên Web Dashboard.
   *(Để chạy không mở cửa sổ Gazebo GUI: `HEADLESS=true bash scripts/start_live.sh`)*.
7. *(Tùy chọn)* **Huấn luyện lại mô hình `SPOR`:**
   ```bash
   bash scripts/train_ppo.sh
   ```

---

## 5. Hướng dẫn sử dụng & Demo trên Web Dashboard (`http://localhost:8080`)

1. **Chuyển đổi 2 kịch bản chính để đối chứng khi thuyết trình:**
   - Nhấn **`🚚 Xe Phát Trực Tiếp`**: UAV đỗ tại Helipad, chỉ dùng cột ăng-ten `25 m` của xe quân sự phát 5G trực tiếp xuống user (bị nhà cao tầng che khuất NLoS nên tỷ lệ phục vụ thấp).
   - Nhấn **`🚀 SPOR (UAV 5G NR)`**: UAV tự động cất cánh lên độ cao `50–100 m`, bay vào tâm vùng thảm họa bám theo cụm user di động và thiết lập tuyến **5G IAB Backhaul** về xe quân sự, giúp tỷ lệ phục vụ tăng mạnh.
2. **Điều khiển bay thủ công:** Dùng các nút **`Cất cánh`**, **`Tuần tra`**, **`Đứng yên`**, **`Hạ cánh`**, hoặc **click trực tiếp lên bản đồ** để điều động UAV tới vị trí bất kỳ.
3. **Thay đổi tải mạng theo thời gian thực:** Điều chỉnh **`Số User (J)`** (`20, 30, 40, 60, 80`) và **`Xác suất nhu cầu Poisson (P_i)`** (`0.2` – `0.8`) hoặc bật/tắt di động ngay dưới bản đồ.
4. **Quan sát thông số 5G NR trực tiếp:**
   - Thanh KPI trên cùng: Tốc độ tổng (`Mbps`), `CQI` trung bình, số user `URLLC`/`eMBB`, tỷ lệ phục vụ $R_s$, và trạng thái **5G IAB Backhaul (UAV ↔ Xe)**.
   - Bảng chi tiết từng user: Hiển thị **Slice (`URLLC` / `eMBB`)**, **SNR**, **CQI & Điều chế (`QPSK`–`256QAM`)**, **Băng thông (`MHz`)** và **Tốc độ (`Mbps`)**.
5. **Chạy so sánh ngay trên Web (`⚖️ So Sánh Thực Tế Trên Mô Phỏng (Xe Trực Tiếp vs. UAV-gNB SPOR)`):**
   - **So sánh trực tiếp trên mô phỏng đang chạy (Live Gazebo + ROS 2 + NS-3):** Chọn thời lượng mỗi pha (`30s / 60s / 120s (2 phút) / pha`) rồi bấm **`▶ Chạy So Sánh Live (Trên Mô Phỏng)`**. Hệ thống sẽ tự động chạy Pha 1 (`🚚 Xe Phát Trực Tiếp`) cho UAV hạ cánh về Helipad, sau đó chuyển sang Pha 2 (`🚀 SPOR (UAV 5G NR)`) để UAV cất cánh bay vào vùng phủ sóng, vẽ đồ thị $R_s(t)$ trực tiếp theo thời gian thực, cập nhật bảng chênh lệch và cho phép **`⬇ Tải CSV Live`**.
   - **Benchmark đa tập nhanh (5G-LENA Split-UE tách biệt):** Mở mục **`⚡ Benchmark Đa Tập (Chạy nhanh trên 5G-LENA Split-UE tách biệt)`**, chọn số tập (`3 / 5 / 10` tập) và mức mật độ user (`J = 30`, `J = 30, 60, 80`, hoặc `J = 20, 40, 60, 80`), bấm **`⚡ Benchmark Đa Tập (5G-LENA)`** để sinh bảng trung bình nhiều hạt giống, ảnh `comparison_vehicle_vs_uav.png` và nút **`⬇ Tải CSV`**.
6. **Giám sát Động Cơ 5G-LENA Full-Stack (`📡 Động Cơ Mô Phỏng 5G-LENA Full-Stack (nr v5.3 · Split-UE)`):**
   - **Kiến trúc Multi-Fidelity / Split-UE (`LENA_FG_USERS=8` mặc định):** 5G-LENA chạy full-stack 3GPP cho `8` UE trọng tâm (gắn nhãn `FG`, ưu tiên URLLC + vùng phủ gần) và gom `N - 8` UE nền (nhãn `BG`) thành tải chiếm dụng RBG (`SetDlNotchedRbgMask`) + nhiễu nền IoT (`SetNoiseFigure`), đạt **`~40 ms/bước (~24 Hz)`** ở cả `J = 80` UE (chi tiết tại [MULTI_FIDELITY_5GLENA_SPLIT_UE.md](file:///home/doantuyen/WIC-2026/MULTI_FIDELITY_5GLENA_SPLIT_UE.md)).
   - Hiển thị trực tiếp tốc độ UDP thực của tầng `FG`, độ trễ RLC/HARQ, tỷ lệ nhận gói PDR, số RBG nền chiếm / IoT nền, thời gian `compute_ms` và hỗ trợ trỏ `Host:Port` sang laptop thứ 2 qua mạng LAN.
