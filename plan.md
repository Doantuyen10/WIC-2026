# Kế hoạch & Trạng thái Triển khai: Hệ thống UAV-gNB 5G-LENA (`WIC-2026`)

## 1. Mục tiêu & Kiến trúc tổng thể hiện tại

Dự án `WIC-2026` đã được chuẩn hóa thành nền tảng đồng mô phỏng **5G NR chuẩn 3GPP full-stack** phục vụ kịch bản: **Xe thông tin quân sự 6×6 (Trạm gốc 5G Core + Donor-gNB, cột ăng-ten `25 m` tại `(240, 240 m)`)** triển khai tại rìa vùng thảm họa → **UAV-gNB (`x500_base`)** cất cánh từ Helipad `(350, 350 m)` bay tự hành bằng AI **`SPOR`** vào vùng lõm phát sóng 5G khẩn cấp (`2000 × 2000 m`, `50–100 m`) → thiết lập tuyến access tới tối đa `80` nạn nhân di động và tuyến **5G IAB Backhaul** về Xe gốc.

Kiến trúc đang vận hành (**thuần `5G-LENA` + Gazebo + ROS 2**, không dùng PX4, đã loại bỏ hoàn toàn server 5G link-level cũ):
- **Mô phỏng 3D & ROS 2:** `Gazebo Sim 8 + ROS 2 Humble + AI SPOR (80-user, SHA-256 verified) + Web Dashboard (:8080)`.
- **Lõi vô tuyến duy nhất (`ns3_sim/uav_iot_5glena_server.cc`, UDP `:9998`):** Xây dựng trên **`ns-3-dev` + `5G-LENA` (`cttc-lena/nr`, nhánh `5g-lena-v5.3.y`, biên dịch `optimized -O3` với `Eigen3`)** theo kiến trúc **Multi-Fidelity / Split-UE**:
  - **`K = 8` UE trọng tâm (`FG`, full-stack 3GPP):** Chạy qua toàn bộ ngăn xếp `NrHelper`, `NrPointToPointEpcHelper`, `NrChannelHelper` (`UMa`, `ThreeGpp`), `NrMacSchedulerOfdmaPF`, `HARQ`, `RLC`, `PDCP`, UDP `SeqTsHeader` (ưu tiên lát `URLLC` cứu hộ trước rồi tới `eMBB` gần trạm phát).
  - **`N - 8` UE nền (`BG`, tải tổng hợp):** Tính kênh 3GPP TR 38.901 UMa + Urban Clutter (`+4.0 dB`) + Al-Hourani Dense Urban, sau đó **tiêm trực tiếp** mặt nạ chiếm dụng PRB/RBG vào MAC Scheduler (`NrMacSchedulerNs3::SetDlNotchedRbgMask`) và mức tăng nhiễu nền IoT vào PHY (`NrUePhy::SetNoiseFigure`).
  - **Đồng bộ real-time:** Cửa sổ đo `20 ms` trong mỗi chu kỳ `150 ms` (`~6.7 Hz`) của ROS 2 chỉ tốn **`~40 ms/bước` (`~24–25 Hz`)** ngay cả ở `J = 80` UE (tăng tốc **11.98× – 18.65×** so với chạy 60–80 UE nguyên khối), đồng thời hỗ trợ tách riêng server 5G-LENA sang máy thứ 2 qua mạng LAN (`scripts/start_5glena_worker.sh` + biến `LENA_HOST` hoặc nhập IP trực tiếp trên Web Dashboard).

---

## 2. Trạng thái Triển khai theo Giai đoạn

### Phần A — Nền tảng đã hoàn thành (`[ĐÃ HOÀN THÀNH]`)

#### Giai đoạn 1: Hạ tầng `ns-3-dev + 5G-LENA v5.3` & Đóng gói `[ĐÃ HOÀN THÀNH]`
- [x] Tải và biên dịch `ns-3-dev` kèm `contrib/nr` (`5g-lena-v5.3.y`) chế độ `optimized` (`-O3`, `Eigen3`) tại `/home/doantuyen/ns-3-dev`.
- [x] Tạo script build [build_5glena_server.sh](scripts/build_5glena_server.sh) và script chạy worker LAN tách máy [start_5glena_worker.sh](scripts/start_5glena_worker.sh).
- [x] Xóa bỏ hoàn toàn server 5G link-level cũ (`uav_iot_ns3_server.cc`, `uav_iot_ns3_server`, `build_ns3_server.sh`).
- [x] Cập nhật [Dockerfile](Dockerfile) build trực tiếp `ns-3-dev + 5G-LENA` và đồng bộ tự động qua biến `WIC_PROJECT_DIR` trên cả 2 thư mục `WIC-2026` và `WIC-2026-local`.

#### Giai đoạn 2: Lõi mô phỏng `5G-LENA Split-UE` & Đồng mô phỏng ROS 2 `[ĐÃ HOÀN THÀNH]`
- [x] Triển khai [uav_iot_5glena_server.cc](ns3_sim/uav_iot_5glena_server.cc) với chuẩn 5G NR n78 (`3.5 GHz`, `20 MHz`, $\mu = 0$, `106 RBG`), `EIRP = 41.02 dBm`, `NoiseFigure = 5.0 dB` + động `IoT`, `EnableRlfDetection = false`, phân luồng `URLLC`/`eMBB` (`NrQosFlow`), `3GPP TR 36.777 UMa-AV` cho **5G IAB Backhaul**, và xuất JSON đầy đủ (`uav`, `summary`, `backhaul`, `split_ue`, `users[]` kèm nhãn `FG`/`BG`).
- [x] Cập nhật [ns3_co_sim_bridge.py](ros2_ws/src/uav_iot_relay/uav_iot_relay/ns3_co_sim_bridge.py) và [full_simulation.launch.py](ros2_ws/src/uav_iot_relay/launch/full_simulation.launch.py) chạy thuần `5G-LENA` cổng `9998` (nhận cấu hình nóng `lena_host`/`lena_port` qua `/emergency/config`).
- [x] Cập nhật [uav_fleet_controller.py](ros2_ws/src/uav_iot_relay/uav_iot_relay/uav_fleet_controller.py) đảm bảo UAV bay về Helipad `(-65, -65)` và hạ cánh êm trước khi tắt motor khi chuyển sang `vehicle_direct`.
- [x] Chuẩn hóa AI [ppo_policy_node.py](ros2_ws/src/uav_iot_relay/uav_iot_relay/ppo_policy_node.py) dùng duy nhất model `SPOR` (`MODEL_USER_SLOTS = 80`, `SHA-256` verified).

#### Giai đoạn 3: Web Dashboard, Kiểm thử & Benchmark `[ĐÃ HOÀN THÀNH]`
- [x] Nâng cấp [web_dashboard/index.html](web_dashboard/index.html):
  - Bảng **`📡 Động Cơ Mô Phỏng 5G-LENA Full-Stack (nr v5.3 · Split-UE)`** hiển thị `FG`/`BG`, RBG nền chiếm, `IoT +dB`, `Delay`, `PDR`, `compute_ms` và ô trỏ `Host:Port` qua LAN.
  - Nhãn `FG`/`BG` cùng `URLLC`/`eMBB` cho từng user trong bảng chi tiết.
  - Công cụ **So Sánh Live trực tiếp trên mô phỏng** (`30s / 60s / 120s / pha`, đồ thị $R_s(t)$, tải CSV Live) và mục **Benchmark Đa Tập (`5G-LENA`)**.
- [x] Cập nhật [verify_system.py](scripts/verify_system.py), [compare_vehicle_vs_uav.py](scripts/compare_vehicle_vs_uav.py) và tạo [benchmark_5glena_split_ue.py](scripts/benchmark_5glena_split_ue.py) đo hiệu năng Monolithic vs. Split-UE (`J = 30 / 60 / 80`), ghi nhận chi tiết tại [MULTI_FIDELITY_5GLENA_SPLIT_UE.md](MULTI_FIDELITY_5GLENA_SPLIT_UE.md) và [MO_HINH_KENH_TRUYEN_5G_DO_THI.md](MO_HINH_KENH_TRUYEN_5G_DO_THI.md).

---

### Phần B — Lộ trình Mở rộng Tiếp theo (`[MỞ RỘNG TIẾP THEO]`)

Dựa trực tiếp trên [uav_iot_5glena_server.cc](ns3_sim/uav_iot_5glena_server.cc) và kiến trúc Split-UE hiện có, có thể triển khai thêm 3 giai đoạn mở rộng kịch bản thi đấu nếu cần:

#### Giai đoạn 4: Bộ cấu hình Đa Kịch bản Thiên tai & Bản đồ Gazebo tương ứng
1. Tạo `configs/scenarios.json` định nghĩa tham số kênh 3GPP (`UMa`/`RMa`), vùng ngập nước, tọa độ Xe gốc, mật độ user và cường độ nhiễu/mưa cho nhiều môi trường:

| Mã kịch bản | Tên môi trường | Mô hình kênh 3GPP & Vật cản | Mục tiêu kiểm chứng |
|---|---|---|---|
| `urban_flood` *(đang chạy)* | **Đô thị ngập lụt mật độ cao** | **3GPP UMa** (tòa nhà `20–34 m`, clutter `+4 dB`, Shadowing `4/6 dB`) | Chứng minh UAV-gNB vượt hẳn Xe phát trực tiếp (`57.3%` vs `4.8%`) |
| `rural_flood` | **Nông thôn / Vùng trũng ngập rộng** | **3GPP RMa** (vùng rộng `3.5×3.5 km`, ít vật cản cao) | Kiểm chứng tầm phủ xa & Backhaul 5G IAB / Multi-hop |
| `high_interference` | **Vùng nhiễu mạnh** | UMa + nguồn nhiễu đồng kênh (`+IoT` theo vùng) | Kiểm chứng HARQ + AMC + Slicing giữ lát `URLLC` ổn định |
| `severe_storm` | **Mưa bão cực đoan** | UMa/RMa + suy hao mưa ITU-R P.838 (`50–100 mm/h`) | Kiểm chứng độ bền Sub-6 GHz n78 & Backhaul trong bão |
| `sos_surge` | **Bão kết nối SOS** | UMa + mở rộng `Virtual Load` `80–150+` thiết bị | Chứng minh 5G Slicing bảo vệ lưu lượng cứu hộ khẩn cấp |

2. Mở rộng [generate_realistic_map_assets.py](scripts/generate_realistic_map_assets.py) để sinh thêm lớp mặt nước ngập bán trong suốt (`urban_flood_world.sdf`, `rural_flood_world.sdf`) và ảnh nền tương ứng cho Web Dashboard.

#### Giai đoạn 5: Nâng cấp Vòng đời SOS 2 Chặng, Multi-hop & Đối chứng LTE / Wi-Fi
1. **Trong [uav_iot_5glena_server.cc](ns3_sim/uav_iot_5glena_server.cc):** Bổ sung tham số profile kênh (`--scenario=urban_flood|rural_flood|...`), suy hao mưa ITU-R P.838, mô-đun đối chứng công nghệ (`4G LTE` dùng `ns-3 lte` / `Wi-Fi` dùng `ns-3 wifi`), và tùy chọn ước lượng **5G Positioning**.
2. **Trong [iot_network_node.py](ros2_ws/src/uav_iot_relay/uav_iot_relay/iot_network_node.py):** Mở rộng trạng thái nạn nhân theo vòng đời bản tin SOS 2 chặng (`NO_SIGNAL → SOS_PENDING → SOS_DELIVERED`) khi cả Access và IAB Backhaul đều thông suốt.
3. **Tùy chọn Multi-hop UAV (`uav_2`):** Mở rộng [uav_fleet_controller.py](ros2_ws/src/uav_iot_relay/uav_iot_relay/uav_fleet_controller.py) hỗ trợ UAV thứ 2 trung chuyển Backhaul cho kịch bản `rural_flood`.

#### Giai đoạn 6: Dashboard Đa Kịch bản & Benchmark Ma trận
1. Thêm bộ chọn kịch bản & công nghệ đối chứng (`5G-LENA` / `4G LTE` / `Wi-Fi` / `Xe trực tiếp`) trên [web_dashboard/index.html](web_dashboard/index.html) và [live_dashboard_node.py](ros2_ws/src/uav_iot_relay/uav_iot_relay/live_dashboard_node.py).
2. Tạo `scripts/benchmark_scenarios.py` chạy batch tự động các kịch bản ở trên dựa trên `uav_iot_5glena_server` (`--window-ms=10 --fg-users=8`) và xuất CSV + đồ thị tổng hợp.
