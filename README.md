# WIC-2026: UAV-gNB 5G NR Emergency Communication Network (Gazebo + ROS 2 + 5G-LENA + SPOR)

Hệ thống tối ưu hóa quỹ đạo bay 3D và phân bổ tài nguyên vô tuyến **5G NR** cho trạm phát sóng bay không người lái (**UAV-gNB**) phối hợp cùng **Xe thông tin quân sự cơ động 6×6 (5G IAB Backhaul)** phục vụ mạng truyền thông khẩn cấp sau thiên tai. Hệ thống tích hợp nền tảng đồng mô phỏng vòng kín thời gian thực **Gazebo Sim 8 + ROS 2 Humble + 5G-LENA v5.3 (`Split-UE`, C++ `ns-3-dev`) + Stable-Baselines3 (`SPOR`) + Web Live Dashboard**.

---

## 1. Kiến trúc hệ thống & Tính năng chính

Khi hạ tầng viễn thông mặt đất bị phá hủy do thiên tai, **Xe thông tin quân sự 6×6** được triển khai cơ động tại bãi chỉ huy (`(-76, -76)` $\leftrightarrow$ `(600, 600 m)`) cùng **UAV-gNB** cất cánh từ Helipad (`(-65, -65)` $\leftrightarrow$ `(875, 875 m)`) để phủ sóng **5G NR (3GPP n78, 3.5 GHz, 20 MHz, `2×4×2` 16 anten)** cho tối đa `80` người dùng tập trung tại các cụm dân cư bị cô lập trong **vùng lũ liên xã `5000 m × 5000 m` (tỷ lệ `1:25`)**.

Hệ thống gồm 4 lớp đồng mô phỏng vòng kín:
1. **Mô phỏng vật lý 3D (Gazebo Sim 8 + `worlds/` + `models/`)**:
   - Bản đồ **khu dân cư thấp tầng ngập lụt miền Trung / ngoại ô** tỷ lệ `1:25` (`[-100, 100]² m` $\leftrightarrow$ `5000 × 5000 m`) gồm nhà `1–3 tầng` (`2.8–8.4 m`, mái tôn xanh & mái ngói), trạm y tế (`8.2 m`), `10` vùng ngập nước xanh bùn, `3` điểm cháy thấp và `96` cây xanh.
   - Mô hình UAV quadrotor 3D (`x500_base`) gắn **mảng phẳng 16 anten `2×4×2` (~`9×17 cm` PCB)** + radome **5G IAB Backhaul**, phối hợp **Xe thông tin quân sự 6×6** (`ground_base_station`) trang bị cột ăng-ten rút `25 m` và chảo vệ tinh **5G NTN**.
2. **Điều phối phân tán (ROS 2 Humble — `ros2_ws/`)**:
   - `uav_fleet_controller`: Bộ điều khiển bám quỹ đạo `20 Hz` với bộ lọc làm mượt mục tiêu.
   - `ppo_policy_node`: Node suy luận chính sách **`SPOR`** (`2 Hz`) với kiểm tra toàn vẹn `SHA-256` (`PPOFleetBridge`).
   - `ns3_co_sim_bridge`: Cầu nối UDP song song (`:9998` UAV chính + `:9999` **Shadow NS-3 Worker** đối chứng Xe trực tiếp, chu kỳ `150 ms`) với kiểm tra `req_step_id` (hỗ trợ đổi IP worker qua LAN).
   - `live_dashboard_node`: Máy chủ Web Dashboard tại cổng `8080`.
3. **Mô phỏng 5G NR Full-Stack (C++ `ns-3-dev` + `5G-LENA nr` v5.3 Split-UE — `ns3_sim/uav_iot_5glena_server.cc`)**:
   - **Massive MIMO `16×4` & 3D Beamforming**: gNB `2×4×2` (**16 phần tử phân cực chéo, 4 cổng CSI-RS, ~`9×17 cm`**) × UE `1×2×2` (4 phần tử, 2 cổng), `DirectPathBeamforming`, `NrCbTypeOneSp` + `NrPmSearchFast`, `Rank ≤ 2`, `TxPower = 36.02 dBm (4.0 W)`, băng thông `20 MHz`, `3.5 GHz n78` ($\mu = 0$, `106 RBG`).
   - **Kênh 3D theo độ cao (`ThreeGppUmaAvChannelConditionModel`)**: gắn trực tiếp vào `SpectrumChannel` của `5G-LENA` và tầng `BG` — dùng **3GPP TR 36.777 Table B-1 (`UMa-AV`)** cho **UAV (`h = 50–100 m`, `LoS ~85–93%`, `R_5dB ≈ 1.8–2.2 km`)** và **3GPP TR 38.901 Table 7.4.2-1 (`UMa-Terrestrial`)** cho **Xe mặt đất (`25 m`, `LoS ~2%`, `R_5dB ≈ 487 m`)**, kèm đồng bộ vòng phủ thật (`5 dB` & `15 dB`) lên Web Dashboard.
   - **Kiến trúc Multi-Fidelity / Split-UE ổn định**: chạy full-stack 3GPP (`NrGnbPhy`, `NrUePhy`, `NrMacSchedulerOfdmaPF`, HARQ, RLC, PDCP, EPC) cho `FG = 8` UE trọng tâm theo cơ chế **Sticky FG + bàn giao có ngưỡng trễ khoảng cách** (`1600 m / +350 m`), lọc gói cũ (`g_slotResetSimTime`), minh bạch nguồn `5G_LENA_MEASURED` vs `BG_ANALYTICAL`, và tiêm tải nền `BG = N - 8` UE qua `SetDlNotchedRbgMask()` + `SetNoiseFigure()`.
   - Ánh xạ **CQI (`1–15`) / MCS (`0–27`) / Modulation (`QPSK`–`256QAM`) / RI (`1–2`)** chuẩn 3GPP TS 38.214 từ trace `DlDataSinr` / `CqiFeedbackTrace`.
   - **5G Network Slicing**: Slice **`URLLC`** (`NGBR_LOW_LAT_EMBB`, ưu tiên `×1.35`, gói `256 B / 2 ms`, ưu tiên vào tầng `FG`) và Slice **`eMBB`** (`GBR_CONV_VOICE`, trọng số `×1.0`, gói `768 B / 2 ms`).
   - **5G IAB Backhaul**: Liên kết truyền dẫn ngược **UAV-gNB $\leftrightarrow$ Xe Quân Sự** theo **3GPP TR 36.777 (`UMa-AV`)** (`40 MHz`, Donor `10 W / 40 dBm`, ăng-ten định hướng **`+24 dBi`**).
   - **Kịch bản đối chứng `vehicle_direct` & 2 Parallel Shadow NS-3 Workers**: chạy đồng thời `UAV SPOR` (`:9998`) và `Xe trực tiếp` (`:9999`) để so sánh công bằng theo thời gian thực ngay trên Dashboard và trong `scripts/compare_vehicle_vs_uav.py`.
4. **Tác tử AI điều phối (`ppo/`)**:
   - Sử dụng duy nhất thuật toán **`SPOR`** (*Shared Feature Extraction PPO + SGDR*), hỗ trợ tối đa **`80` user** (`MODEL_USER_SLOTS = 80`).

---

## 2. Tham số kỹ thuật 5G NR

| Tham số | Ký hiệu | Giá trị |
|---|---|---|
| Vùng hoạt động 3D | $\Omega$ | **`5000 × 5000 m`** (tỷ lệ `1:25` với Gazebo), độ cao UAV $h \in [50, 100]\text{ m}$ |
| Vận tốc tối đa & bước thời gian | $v_{\max}, \Delta t$ | **`25 m/s`** (`90 km/h`), `2.0 s` |
| Số người dùng & phân bố | $J, v_{\mathrm{rms}}$ | `20–80` (mặc định `30`), cụm dân cư liên xã (`80%` clustered) + `4.0–4.5 m/s` |
| Nhu cầu dịch vụ Poisson | $P_i, [T_{\min}, T_{\max}]$ | `0.2–0.8` (mặc định `0.5`), $\mathcal{U}\{2, 6\}$ slots |
| Băng tần & Băng thông Access | Band, $B$ | **3GPP 5G NR n78** (`3.5 GHz`), `20 MHz` ($\mu = 0$, `106 RBG`) |
| Massive MIMO & Beamforming | gNB × UE | **`2×4×2` (16e/4p, ~`9×17 cm`) × `1×2×2` (4e/2p)**, `DirectPathBeamforming`, `NrCbTypeOneSp`, `Rank ≤ 2` |
| Công suất phát & Ngưỡng | $P_t, \delta$ | `4.0 W` (`36.02 dBm` MIMO / `41.02 dBm` EIRP SISO), `NF = 5 dB` (+IoT), ngưỡng $\delta = 5\text{ dB}$ |
| Kênh 3D theo độ cao | TR 36.777 / 38.901 | **UAV (`50–100 m`):** `UMa-AV` (`R_5dB ≈ 1.8–2.2 km`) · **Xe (`25 m`):** `UMa-Terrestrial` (`R_5dB ≈ 487 m`) |
| Tuyến Backhaul 5G IAB | UAV $\leftrightarrow$ Xe (3GPP TR 36.777) | Kênh `40 MHz`, Donor `10 W (40 dBm)`, gain `+24 dBi`, cột xe `25 m` tại `(600, 600 m)` |
| Shadow Workers song song | UDP Ports | `:9998` (UAV chính) + `:9999` (đối chứng Xe trực tiếp) |

> Chi tiết công thức suy hao 3GPP TR 36.777 UMa-AV / TR 38.901 UMa, Massive MIMO `16×4` và bảng Link Budget kiểm chứng xem tại [MO_HINH_KENH_TRUYEN_5G_DO_THI.md](MO_HINH_KENH_TRUYEN_5G_DO_THI.md).

---

## 3. Cấu trúc thư mục

```text
WIC-2026/
├── Dockerfile                        # Đóng gói ROS 2 Humble + Gazebo Harmonic + 5G-LENA v5.3 + SB3
├── docker-compose.yml                # Khởi chạy nhanh container headless (cổng 8080, đa nền tảng)
├── docker-compose.gui.yml            # Override mở cửa sổ Gazebo 3D X11 trên máy Linux
├── requirements.txt                  # Thư viện Python (PyTorch, Stable-Baselines3, Gymnasium...)
├── ns3_sim/                          # Mã nguồn C++ máy chủ 5G-LENA v5.3 Split-UE (uav_iot_5glena_server.cc)
├── ppo/                              # Môi trường Gymnasium, mô hình SPOR (80-user) & bridge suy luận
├── ros2_ws/                          # Workspace ROS 2 (uav_iot_relay)
├── scripts/                          # Script build 5G-LENA, verify, benchmark, train & sinh slide
├── web_dashboard/                    # Giao diện Web Live Dashboard (:8080)
├── comparison_results/               # Kết quả benchmark CSV/JSON/PNG (Split-UE & Xe vs UAV)
├── worlds/                           # Bản đồ 3D Gazebo Sim 8
├── models/                           # Mô hình 3D UAV, xe thông tin quân sự 6x6, khu đô thị
├── WIC_2026_HO_SO_DU_THI.md          # Hồ sơ dự thi theo 8 tiêu chí chấm điểm (100 điểm)
├── WIC_2026_Slide_Ky_Thuat.pdf       # Slide thuyết trình kỹ thuật tối giản 15 trang (PDF)
├── WIC_2026_Slide_Ky_Thuat.html      # Slide thuyết trình kỹ thuật tương tác 15 trang (HTML5)
├── MO_HINH_KENH_TRUYEN_5G_DO_THI.md  # Mô hình kênh 3GPP TR 36.777 UMa-AV / TR 38.901 UMa & Massive MIMO 16×4
├── MULTI_FIDELITY_5GLENA_SPLIT_UE.md # Thiết kế & benchmark kiến trúc Split-UE trên 5G-LENA v5.3
├── readme_5Gwic.md                   # Tổng hợp thực tiễn, tác động & bằng chứng công nghệ 5G
└── plan.md                           # Trạng thái triển khai & lộ trình mở rộng (GĐ 4–6)
```

---

## 4. Hướng dẫn tải về, cài đặt và chạy

> **Cấu hình khuyến nghị:** RAM tối thiểu **8 GB** (khuyên dùng **16 GB**), dung lượng ổ cứng trống **~15–20 GB** (cho Docker image / `ns-3-dev`), có kết nối Internet trong lần cài đặt đầu tiên.

### Bước 0: Tải mã nguồn về máy

Chọn **1 trong 2 cách**:

- **Cách A — Tải bằng Git (khuyên dùng):**
  ```bash
  git clone https://github.com/Doantuyen10/uav_relay_ros2_ns3.git
  cd uav_relay_ros2_ns3
  ```
- **Cách B — Tải file ZIP trực tiếp trên GitHub (không cần cài Git):**
  1. Mở trang repository: `https://github.com/Doantuyen10/uav_relay_ros2_ns3`
  2. Bấm nút **`Code`** (màu xanh) → chọn **`Download ZIP`**.
  3. Giải nén file `.zip`, sau đó mở **Terminal** (Linux/macOS) hoặc **PowerShell** (Windows) ngay tại thư mục vừa giải nén.

---

### 4.1. Cách 1: Chạy bằng Docker (Khuyên dùng cho người mới — Windows / macOS / Linux)

Không cần tự cài ROS 2, Gazebo hay NS-3 lên máy tính.

**Chuẩn bị:**
- **Windows 10/11:** Cài **Docker Desktop** (bật **WSL 2**) và đảm bảo Docker Desktop đang mở.
- **macOS:** Cài **Docker Desktop** và đảm bảo đang chạy.
- **Ubuntu/Linux:** Cài **Docker Engine** và **Docker Compose** (`docker compose`).

**Các bước chạy:**

1. **Lần chạy đầu tiên** *(tự động tải & biên dịch toàn bộ ROS 2 Humble + Gazebo Harmonic + 5G-LENA + AI `SPOR`, mất khoảng **15–30 phút** tùy tốc độ mạng và CPU)*:
   ```bash
   docker compose up --build
   ```
2. **Sử dụng:** Chờ terminal hiện thông báo **`[3/3] System is LIVE!`**, sau đó mở trình duyệt truy cập:
   **`http://localhost:8080`**
3. **Các lần chạy sau** *(chỉ mất vài giây, không cần build lại)*:
   ```bash
   docker compose up
   # Hoặc chạy ngầm trong nền:
   docker compose up -d
   ```
4. *(Tùy chọn — Linux có màn hình X11 mở thêm cửa sổ Gazebo 3D):*
   ```bash
   xhost +local:docker
   docker compose -f docker-compose.yml -f docker-compose.gui.yml up
   ```
5. **Kiểm tra toàn vẹn hệ thống bên trong container:**
   ```bash
   docker compose exec wic-2026 python3 scripts/verify_system.py
   ```
6. **Xem log & Dừng hệ thống:**
   ```bash
   docker compose logs -f   # Xem log trực tiếp (nhấn Ctrl+C để thoát xem log)
   docker compose down      # Tắt và gỡ container
   ```

---

### 4.2. Cách 2: Cài đặt & chạy trực tiếp trên Ubuntu 22.04 (Không dùng Docker)

**Yêu cầu:** Ubuntu 22.04, Python 3.10+, đã cài **ROS 2 Humble** và **Gazebo Harmonic** (`gz-harmonic`, `ros-humble-ros-gzharmonic`).

1. **Cài đặt công cụ biên dịch & thư viện hệ thống:**
   ```bash
   sudo apt-get update && sudo apt-get install -y \
     git cmake ninja-build g++ pkg-config \
     python3-pip python3-colcon-common-extensions \
     libeigen3-dev libgsl-dev libsqlite3-dev
   ```
2. **Clone và biên dịch `ns-3-dev` + `5G-LENA` (`cttc-lena/nr`, nhánh `5g-lena-v5.3.y`) chế độ `optimized`:**
   ```bash
   export NS3_DIR="$HOME/ns-3-dev"
   git clone --depth 1 https://gitlab.com/nsnam/ns-3-dev.git "$NS3_DIR"
   git clone --depth 1 --branch 5g-lena-v5.3.y https://gitlab.com/cttc-lena/nr.git "$NS3_DIR/contrib/nr"
   cd "$NS3_DIR"
   ./ns3 configure --build-profile=optimized \
     --enable-modules=nr,core,network,mobility,propagation,spectrum,antenna,buildings,internet,applications,point-to-point,flow-monitor,stats,config-store,lte
   ./ns3 build -j$(nproc)
   cd -
   ```
3. **Cài đặt thư viện Python** *(cài bản PyTorch CPU trước để nhẹ dung lượng)*:
   ```bash
   pip3 install torch --index-url https://download.pytorch.org/whl/cpu
   pip3 install -r requirements.txt
   ```
4. **Biên dịch máy chủ C++ 5G-LENA Full-Stack NR v5.3 Split-UE (`:9998`):**
   ```bash
   NS3_DIR="$HOME/ns-3-dev" bash scripts/build_5glena_server.sh
   ```
5. **Build workspace ROS 2:**
   ```bash
   source /opt/ros/humble/setup.bash
   cd ros2_ws && colcon build --packages-select uav_iot_relay && cd ..
   ```
6. **Kiểm tra toàn vẹn hệ thống đầu-cuối:**
   ```bash
   python3 scripts/verify_system.py
   ```
7. **Khởi chạy mô phỏng 3D + ROS 2 + 5G-LENA Split-UE + Web Dashboard:**
   ```bash
   bash scripts/start_live.sh
   # Hoặc chế độ Headless (không mở cửa sổ Gazebo GUI):
   HEADLESS=true bash scripts/start_live.sh
   ```
   Sau khi khởi chạy, mở trình duyệt tại **`http://localhost:8080`**.
8. **Xem log trực tiếp & dừng hệ thống:**
   ```bash
   bash scripts/watch_ns3_log.sh   # Xem ns3_live.log
   tail -f ros2_ns3.log            # Xem log ROS 2 & 5G-LENA bridge
   tail -f gazebo.log              # Xem log Gazebo Sim

   bash scripts/stop_live.sh       # Dừng toàn bộ tiến trình mô phỏng
   ```

---

### 4.3. Cách 3: Chạy nhanh trên máy Ubuntu đã cài sẵn môi trường

Dành cho máy phát triển / trình diễn đã hoàn tất các bước cài đặt `ns-3-dev + 5G-LENA`, ROS 2 Humble, Gazebo Harmonic và binary `ns3_sim/uav_iot_5glena_server`:

1. **Build workspace ROS 2** *(chỉ cần chạy lần đầu hoặc khi chưa có `ros2_ws/install/`)*:
   ```bash
   source /opt/ros/humble/setup.bash
   cd ros2_ws && colcon build --packages-select uav_iot_relay && cd ..
   ```
2. **Kiểm tra toàn vẹn hệ thống (Gazebo SDF + SHA-256 `SPOR` + 5G-LENA Split-UE):**
   ```bash
   python3 scripts/verify_system.py
   ```
3. **Khởi chạy mô phỏng & mở Dashboard tại `http://localhost:8080`:**
   ```bash
   bash scripts/start_live.sh
   ```
4. **Dừng hệ thống:**
   ```bash
   bash scripts/stop_live.sh
   ```

---

### 4.4. Cách 4: Chạy phân tán 2 máy qua mạng LAN (Tách 5G-LENA sang máy thứ 2)

Giúp giảm tải CPU cho máy trình diễn chính (máy chạy Gazebo 3D + ROS 2 + Web Dashboard):

1. **Trên Máy 2 (Worker 5G-LENA — đã build `ns-3-dev + contrib/nr`):**
   ```bash
   bash scripts/start_5glena_worker.sh
   ```
   Script lắng nghe UDP cổng `9998` (tùy chỉnh qua `LENA_PORT`) và tự in địa chỉ IP LAN của Máy 2.
2. **Trên Máy 1 (Gazebo + ROS 2 + Web Dashboard):**
   ```bash
   LENA_HOST=<IP_MAY_2> bash scripts/start_live.sh
   ```
   Hoặc mở **`http://localhost:8080`** rồi nhập thẳng `<IP_MAY_2>` vào ô **`Host`** trong mục **`📡 Động Cơ Mô Phỏng 5G-LENA Full-Stack`**.

---

### 4.5. Benchmark, Đánh giá & Huấn luyện AI (Tùy chọn)

- **So sánh trực tiếp Trạm Xe Quân Sự vs. UAV-gNB (`SPOR`):**
  ```bash
  python3 scripts/compare_vehicle_vs_uav.py --episodes 10 --users 30,60,80
  ```
  Tự khởi chạy máy chủ 5G-LENA Split-UE, chạy đối chứng trên cùng tập hạt giống ngẫu nhiên và xuất kết quả ra `comparison_results/` (`comparison_summary.csv`, `comparison_summary.json`, `comparison_vehicle_vs_uav.png`).
- **Benchmark hiệu năng `Monolithic` vs. `Split-UE`:**
  ```bash
  python3 scripts/benchmark_5glena_split_ue.py
  ```
  Xuất kết quả đo tốc độ và chỉ số mạng vào `comparison_results/split_ue_benchmark.json`.
- **Huấn luyện lại / Đánh giá mô hình AI `SPOR`:**
  ```bash
  bash scripts/train_ppo.sh   # Mặc định 300000 steps (có thể truyền số steps làm tham số)
  bash scripts/eval_ppo.sh    # Đánh giá và sinh biểu đồ trong ppo/results/
  ```

---

### 4.6. Biến môi trường cấu hình nhanh & Xử lý lỗi thường gặp

| Biến môi trường | Mặc định | Ý nghĩa |
|---|---|---|
| `WIC_PROJECT_DIR` | Thư mục gốc repo | Đường dẫn dự án (dùng trong Docker / script) |
| `NS3_DIR` | `$HOME/ns-3-dev` *(mặc định script: `/home/doantuyen/ns-3-dev`)* | Thư mục cài đặt `ns-3-dev + contrib/nr` |
| `HEADLESS` | `false` (`true` trong Docker) | `true` để tắt cửa sổ Gazebo GUI (`gz sim -s -r`) |
| `LENA_HOST` / `LENA_PORT` | `127.0.0.1` / `9998` | Địa chỉ UDP máy chủ 5G-LENA (`localhost` tự bật local) |
| `LENA_FG_USERS` | `8` | Số UE trọng tâm chạy full-stack 3GPP trong Split-UE |
| `LENA_WINDOW_MS` | `20` | Cửa sổ đo mô phỏng (ms) mỗi chu kỳ cập nhật |
| `LENA_NUMEROLOGY` | `0` | Tham số Numerology 5G NR ($\mu$) |
| `LENA_MIMO` | `1` | Bật/tắt Massive MIMO `2×4×2` (16e/4p) × `1×2×2` (`0` = SISO fallback) |
| `LENA_SHADOW_ENABLED` | `1` | Bật/tắt Shadow NS-3 Worker #2 đối chứng Xe trực tiếp song song |
| `LENA_SHADOW_PORT` | `9999` | Cổng UDP cho Shadow NS-3 Worker #2 |
| `GZ_PARTITION` | `wic2026_live` | Tên partition Gazebo Transport để tránh xung đột mạng LAN |

**Xử lý nhanh lỗi phổ biến:**
- **Cổng `8080` đang bị chiếm (`address already in use`):** Tắt ứng dụng khác đang dùng cổng `8080` hoặc chạy `bash scripts/stop_live.sh` / `docker compose down` trước khi khởi động lại.
- **Lỗi thiếu `ros2_ws/install/setup.bash`:** Chạy `source /opt/ros/humble/setup.bash && cd ros2_ws && colcon build --packages-select uav_iot_relay && cd ..`.
- **Lỗi `Could not find libns3*-nr*.so` khi chạy `build_5glena_server.sh`:** Truyền đúng `NS3_DIR=/đường/dẫn/ns-3-dev` nơi đã build kèm `contrib/nr`.
- **Lỗi Docker trên Windows:** Đảm bảo **Docker Desktop** đang mở và đã bật tích hợp **WSL 2**; nên đặt thư mục mã nguồn trong ổ đĩa Linux WSL2 (ví dụ `~/uav_relay_ros2_ns3`) để build nhanh hơn.
- **Lỗi không mở được cửa sổ Gazebo GUI trên Docker (Linux):** Chạy `xhost +local:docker` trước khi chạy `docker compose -f docker-compose.yml -f docker-compose.gui.yml up`, và đảm bảo biến `DISPLAY` đang được đặt đúng (mặc định `:0`).

---

## 5. Hướng dẫn sử dụng & Demo trên Web Dashboard (`http://localhost:8080`)

> **Trải nghiệm nhanh trong 1 phút:** Sau khi mở `http://localhost:8080`, hãy bấm **`🚚 Xe Phát Trực Tiếp`** để xem sóng từ xe mặt đất bị che khuất (`R_s` thấp) → sau đó bấm **`🚀 SPOR (UAV 5G NR)`** để thấy UAV tự động cất cánh bay vào cụm người dùng và tăng mạnh tỷ lệ phục vụ. Muốn so sánh tự động có đồ thị & xuất CSV, bấm **`▶ Chạy So Sánh Live (Trên Mô Phỏng)`**.

1. **Chuyển đổi 2 kịch bản chính để đối chứng khi thuyết trình:**
   - Nhấn **`🚚 Xe Phát Trực Tiếp`**: UAV đỗ tại Helipad, chỉ dùng cột ăng-ten `25 m` của xe quân sự phát 5G trực tiếp xuống user (bị che khuất NLoS theo **3GPP TR 38.901 `UMa-Terrestrial`** với bán kính phủ chỉ `R_5dB ≈ 487 m` so với vùng lũ `5 × 5 km` nên tỷ lệ phục vụ rất thấp).
   - Nhấn **`🚀 SPOR (UAV 5G NR)`**: UAV tự động cất cánh lên độ cao `50–100 m`, bay vào tâm vùng thảm họa bám theo cụm user di động và thiết lập tuyến **5G IAB Backhaul** về xe quân sự, giúp tỷ lệ phục vụ tăng mạnh.
2. **Điều khiển bay thủ công:** Dùng các nút **`Cất cánh`**, **`Tuần tra`**, **`Đứng yên`**, **`Hạ cánh`**, hoặc **click trực tiếp lên bản đồ** để điều động UAV tới vị trí bất kỳ.
3. **Thay đổi tải mạng theo thời gian thực:** Điều chỉnh **`Số User (J)`** (`20, 30, 40, 60, 80`) và **`Xác suất nhu cầu Poisson (P_i)`** (`0.2` – `0.8`) hoặc bật/tắt di động ngay dưới bản đồ.
4. **Quan sát thông số 5G NR trực tiếp:**
   - Thanh KPI trên cùng: Tốc độ tổng (`Mbps`), `CQI` trung bình, số user `URLLC`/`eMBB`, tỷ lệ phục vụ $R_s$, và trạng thái **5G IAB Backhaul (UAV ↔ Xe)**.
   - Bản đồ trực quan & panel đối chứng: Hiển thị vòng phủ động **`Phủ 5dB`** & **`Lõi 15dB`** đồng bộ trực tiếp từ C++ (`coverage_radius_m`, `high_rate_radius_m`), cấu hình **`MIMO 2×4×2 (16e/4p)`**, **`channel_model`**, **`avg_los_prob_pct`**, và dòng **`Đối Chứng Song Song (NS-3 #2 · Xe 25m)`**.
   - Bảng chi tiết từng user: Hiển thị **Slice (`URLLC` / `eMBB`)**, **SNR**, **CQI & Điều chế (`QPSK`–`256QAM`)**, **Băng thông (`MHz`)** và **Tốc độ (`Mbps`)**.
5. **Chạy so sánh ngay trên Web (`⚖️ So Sánh Thực Tế Trên Mô Phỏng (Xe Trực Tiếp vs. UAV-gNB SPOR)`):**
   - **So sánh trực tiếp trên mô phỏng đang chạy (Live Gazebo + ROS 2 + 5G-LENA Split-UE):** Chọn thời lượng mỗi pha (`30s / 60s / 120s (2 phút) / pha`) rồi bấm **`▶ Chạy So Sánh Live (Trên Mô Phỏng)`**. Hệ thống sẽ tự động chạy Pha 1 (`🚚 Xe Phát Trực Tiếp`) cho UAV hạ cánh về Helipad, sau đó chuyển sang Pha 2 (`🚀 SPOR (UAV 5G NR)`) để UAV cất cánh bay vào vùng phủ sóng, vẽ đồ thị $R_s(t)$ trực tiếp theo thời gian thực và cập nhật bảng chênh lệch. Hai nút **`⬇ Tải CSV Chi Tiết (N mẫu)`** và **`⬇ Tải CSV Tóm Tắt`** luôn hiển thị trên thanh công cụ và tự bật sáng ngay khi có mẫu dữ liệu (tải được ngay cả trong lúc đang chạy).
   - **Benchmark đa tập nhanh (5G-LENA Split-UE tách biệt):** Mở mục **`⚡ Benchmark Đa Tập (Chạy nhanh trên 5G-LENA Split-UE tách biệt)`**, chọn số tập (`3 / 5 / 10` tập) và mức mật độ user (`J = 30`, `J = 30, 60, 80`, hoặc `J = 20, 40, 60, 80`), bấm **`⚡ Benchmark Đa Tập (5G-LENA)`** để sinh bảng trung bình nhiều hạt giống, ảnh `comparison_vehicle_vs_uav.png` và tải kết quả qua nút **`⬇ Tải CSV Đa Tập`**.
6. **Giám sát Động Cơ 5G-LENA Full-Stack (`📡 Động Cơ Mô Phỏng 5G-LENA Full-Stack (nr v5.3 · Split-UE)`):**
   - **Kiến trúc Multi-Fidelity / Split-UE (`LENA_FG_USERS=8` mặc định):** 5G-LENA chạy full-stack 3GPP cho `8` UE trọng tâm (gắn nhãn `FG`, ưu tiên URLLC + vùng phủ gần) và gom `N - 8` UE nền (nhãn `BG`) thành tải chiếm dụng RBG (`SetDlNotchedRbgMask`) + nhiễu nền IoT (`SetNoiseFigure`), đạt **`~92 ms/bước` (`~104.5 ms` song song 2 Worker)** ở cấu hình Massive MIMO `16e/4p` (và **`~40 ms/bước` / `~24 Hz`** ở chế độ SISO `--mimo=0`), nằm gọn trong chu kỳ `150 ms` của ROS 2 (chi tiết tại [MULTI_FIDELITY_5GLENA_SPLIT_UE.md](MULTI_FIDELITY_5GLENA_SPLIT_UE.md)).
   - Hiển thị trực tiếp tốc độ UDP thực của tầng `FG`, độ trễ RLC/HARQ, tỷ lệ nhận gói PDR, số RBG nền chiếm / IoT nền, thời gian `compute_ms` và hỗ trợ trỏ `Host:Port` sang laptop thứ 2 qua mạng LAN.
