# Kế hoạch triển khai: Hệ thống UAV-gNB 5G NR Cứu hộ SOS Đa Môi trường (`WIC-2026`)

## 1. Mục tiêu & Kiến trúc tổng thể

Nâng cấp dự án `WIC-2026` thành nền tảng đồng mô phỏng **5G NR chuẩn 3GPP** phục vụ kịch bản: **Xe cơ động (Trạm gốc 5G Core + Donor-gNB)** di chuyển tới rìa vùng lũ mất sóng → triển khai **UAV-gNB** bay vào vùng lõm phát sóng 5G khẩn cấp (**không dùng camera nhiệt**) → điện thoại phổ thông của nạn nhân tự kết nối & gửi **tín hiệu SOS (Uplink)** qua 2 chặng (`Nạn nhân → UAV → Xe Trạm Gốc`) để điều phối ứng cứu.

Hệ thống sử dụng **Cách 2 (đã tinh chỉnh cho máy 16 luồng / 14 GB RAM)**:
- Giữ nguyên stack `Gazebo Sim 8 + ROS 2 Humble + AI SPOR + Web Dashboard` (không dùng PX4).
- Nâng cấp lõi mạng từ `ns-3` tối giản lên **`ns-3.42 + 5G-LENA (nr) + LTE (lte) + Wi-Fi (wifi)`** theo kiến trúc lai **Split-UE (`Dynamic Probe UEs` + `Virtual Load UEs`)**.
- Hỗ trợ chuyển đổi & đánh giá trên **5 kịch bản môi trường thiên tai** (Đô thị, Nông thôn, Khu vực nhiễu mạnh, Mưa bão cực đoan, Bão kết nối SOS).

```mermaid
flowchart LR
    GZ["Gazebo Sim 8 (3D World: Urban/Rural/Flood)"] <--> ROS["ROS 2 Humble (Fleet, Users, SPOR AI)"]
    ROS -- "UDP JSON 2 Hz (UAVs, Users, Scenario, Tech)" --> NS3["ns-3.42 + 5G-LENA Split-UE Server"]
    subgraph NS3_CORE["Lõi Mô Phỏng Mạng Chuẩn 3GPP"]
        direction TB
        ACC["Chặng 1: Access Uplink (n78 100 MHz, BWP URLLC/eMBB/mMTC)"]
        BH["Chặng 2: Backhaul 5G IAB (UAV -> Xe Trạm Gốc, Beamforming)"]
        INT["Mô hình Môi trường (UMa/RMa, Nhiễu đồng kênh, Mưa bão ITU-R)"]
        CMP["Đối chứng cùng sân chơi (5G NR vs 4G LTE vs Wi-Fi)"]
        ACC --> BH
        INT -.-> ACC
        INT -.-> BH
    end
    NS3 --> NS3_CORE
    NS3 -- "KPI thật: BLER, HARQ, Delay, PDR, SOS Delivered" --> ROS
    ROS --> WEB["Web Dashboard (:8080) - Trung tâm tiếp nhận SOS trên Xe"]
```

---

## 2. Thiết kế 5 Kịch bản Môi trường Thiên tai (`Multi-Scenario Profiles`)

Mỗi kịch bản được định nghĩa chuẩn hóa trong 1 file cấu hình dùng chung (`configs/scenarios.json`) để đồng bộ đồng thời **3 lớp**: bản đồ 3D Gazebo + phân bố nạn nhân ROS 2 + tham số kênh/nhiễu trong `ns-3 / 5G-LENA`.

| Mã kịch bản | Tên môi trường | Mô hình kênh 3GPP & Vật cản | Đặc trưng vùng lũ & Nạn nhân | Yếu tố làm nổi bật ưu thế 5G NR |
|---|---|---|---|---|
| `urban_flood` | **Đô thị ngập lụt mật độ cao** | **3GPP UMa** (Dense Urban NLoS, tòa nhà `20–34 m`, shadowing $\sigma = 6\text{–}8\text{ dB}$) | Vùng `2×2 km`, nạn nhân kẹt trên mái nhà/hẻm sâu mất sóng hoàn toàn; Xe đỗ rìa bị che khuất nặng | Góc nâng LoS của UAV bay `60–100 m` + Beamforming vượt hẳn Xe phát trực tiếp; 5G Positioning bù khi mất GPS trong nhà |
| `rural_flood` | **Nông thôn / Vùng trũng ngập rộng** | **3GPP RMa** (Rural Macro, ít nhà cao tầng, tỷ lệ LoS cao, $\sigma = 4\text{ dB}$) | Diện tích ngập rộng `3.5×3.5 km`, cụm dân cư thưa & cách rất xa Xe gốc | Kiểm chứng tầm phủ xa, nút thắt **5G IAB Backhaul** về xe & chuyển tiếp **Multi-hop UAV**; Wi-Fi mất tác dụng hoàn toàn |
| `high_interference` | **Vùng nhiễu mạnh / Co-channel Interference** | UMa/Suburban + **2–4 nguồn nhiễu đồng kênh / bán phá sóng** (Interferer nodes phát `25–35 dBm` tại các tọa độ trên bản đồ) | SINR sụt sâu ở khu vực gần nguồn nhiễu, BLER tăng mạnh | **Beamforming định hướng né nhiễu + HARQ + AMC (QPSK–256QAM) + BWP Slicing** giữ lát `URLLC` SOS sống sót khi 4G/Wi-Fi bị rớt nặng |
| `severe_storm` | **Mưa bão cực đoan & Vùng ngập phản xạ** | UMa/RMa + **Suy hao mưa ITU-R P.838** (`50–100 mm/h`) + suy hao tán cây ướt + multipath mặt nước + gió ảnh hưởng năng lượng UAV | Điều kiện thời tiết khắc nghiệt, tốc độ di chuyển chậm, mức khẩn cấp `CRITICAL` cao | Chứng minh độ bền vững Sub-6 GHz n78 + HARQ so với tần số cao/Wi-Fi, và khả năng duy trì tuyến Backhaul về xe trong bão |
| `sos_surge` | **Bão kết nối SOS sau thiên tai** | UMa chuẩn + **Tải cực đại `80–150+` thiết bị** đồng loạt bắt lại sóng (tăng đột biến `Virtual Load UEs`) | Hàng loạt điện thoại bắn SOS cùng lúc: `URLLC` (nguy cấp) + `eMBB` (gọi/ảnh hiện trường) + `mMTC` (beacon/cảm biến) | **Kịch bản chốt hạ Network Slicing:** BWP `URLLC` ($\mu=2$, slot `0.25 ms`) giữ độ trễ SOS nguy cấp `< 5 ms`, trong khi 4G LTE/Wi-Fi nghẽn lên `> 100 ms` |

---

## 3. Lộ trình triển khai chi tiết (6 Giai đoạn)

### Giai đoạn 1: Chuẩn hóa hạ tầng `ns-3.42 + 5G-LENA` & Sửa cấu hình dự án
> **Mục tiêu:** Build thành công thư viện `ns-3.42` kèm module `nr` (5G-LENA), `lte`, `wifi` và loại bỏ toàn bộ đường dẫn hardcode `/home/doantuyen/...`.

1. **Cập nhật [Dockerfile](file:///home/minh/Documents/WIC-2026/WIC-2026/Dockerfile) và [docker-compose.yml](file:///home/minh/Documents/WIC-2026/WIC-2026/docker-compose.yml):**
   - Đổi từ `ns-3-dev` trôi nổi sang bản release khớp chuẩn: **`ns-3.42` + `5G-LENA (5g-lena-v3.2.y)`** (hoặc `ns-3.43` + `v3.3.y`).
   - Cấu hình `./ns3 configure` bật đầy đủ các module: `nr,lte,wifi,spectrum,antenna,buildings,flow-monitor,point-to-point,mobility,propagation,internet,applications`.
2. **Chuẩn hóa đường dẫn động** trong [build_ns3_server.sh](file:///home/minh/Documents/WIC-2026/WIC-2026/scripts/build_ns3_server.sh), [start_live.sh](file:///home/minh/Documents/WIC-2026/WIC-2026/scripts/start_live.sh), [ppo_policy_node.py](file:///home/minh/Documents/WIC-2026/WIC-2026/ros2_ws/src/uav_iot_relay/uav_iot_relay/ppo_policy_node.py), [live_dashboard_node.py](file:///home/minh/Documents/WIC-2026/WIC-2026/ros2_ws/src/uav_iot_relay/uav_iot_relay/live_dashboard_node.py):
   - Tự xác định `PROJECT_DIR` theo vị trí script/workspace thay vì mặc định `/home/doantuyen/WIC-2026`.
3. **Bổ sung script cài đặt cục bộ (tùy chọn không dùng Docker):** `scripts/install_ns3_5glena.sh` nếu muốn build thẳng trên máy Ubuntu host.

---

### Giai đoạn 2: Xây dựng Bộ cấu hình Đa Kịch bản & Bản đồ 3D Gazebo tương ứng
> **Mục tiêu:** Cho phép chọn kịch bản môi trường (`urban_flood`, `rural_flood`, `high_interference`, `severe_storm`, `sos_surge`) với địa hình, mặt nước ngập và điểm nhiễu khớp 100% giữa Gazebo 3D, Web Dashboard và NS-3.

1. **Tạo file cấu hình chuẩn hóa:** `configs/scenarios.json`
   - Khai báo cho từng kịch bản: kích thước vùng phủ, tọa độ đỗ của **Xe Trạm Gốc**, vùng ngập nước (polygon/độ sâu), danh sách nguồn nhiễu `(x, y, tx_power_dbm, freq_ghz)`, cường độ mưa (`mm/h`), mô hình kênh 3GPP (`UMa` / `RMa`), mật độ user mặc định và tỷ lệ phân bổ 3 lát `URLLC / eMBB / mMTC`.
2. **Mở rộng trình sinh bản đồ 3D** [generate_realistic_map_assets.py](file:///home/minh/Documents/WIC-2026/WIC-2026/scripts/generate_realistic_map_assets.py):
   - Thêm lớp **mặt nước ngập lũ bán trong suốt** cho các khu trũng và tạo ảnh nền aerial tương ứng cho Web Dashboard (`urban_flood_aerial.png`, `rural_flood_aerial.png`, `interference_aerial.png`).
   - Sinh thêm 2 file thế giới Gazebo trong `worlds/`:
     - `worlds/urban_flood_world.sdf` (nâng cấp từ [uav_iot_relay_world.sdf](file:///home/minh/Documents/WIC-2026/WIC-2026/worlds/uav_iot_relay_world.sdf): có mặt nước ngập + tòa nhà cao tầng + Xe đỗ ở rìa khô ráo).
     - `worlds/rural_flood_world.sdf` (đồng bằng ngập rộng, nhà cấp 4 thấp thưa thớt, đê/đường đất cao cho xe đỗ, có thể bật thêm marker nguồn nhiễu cho kịch bản `high_interference`).
   - Hỗ trợ chọn file world khi khởi chạy qua biến môi trường: `SCENARIO=rural_flood bash scripts/start_live.sh` (và cho phép đổi nóng tham số môi trường vô tuyến/nhiễu/mưa ngay trong lúc đang chạy qua Dashboard).

---

### Giai đoạn 3: Nâng cấp Lõi mô phỏng `5G-LENA Split-UE` & Đối chứng Đa công nghệ (C++ NS-3)
> **Mục tiêu:** Xây dựng server mô phỏng mạng chuẩn 3GPP thực thụ, chạy mượt ở `2 Hz` cho Live Demo và chính xác tuyệt đối cho Offline Benchmark.

Tái cấu trúc `ns3_sim/` thành kiến trúc mô-đun sạch sẽ (tách khỏi 1 file đơn [uav_iot_ns3_server.cc](file:///home/minh/Documents/WIC-2026/WIC-2026/ns3_sim/uav_iot_ns3_server.cc)):
- `ns3_sim/scenario_profile.h`: Đọc cấu hình 5 kịch bản (3GPP UMa/RMa, cường độ mưa ITU-R P.838, danh sách nguồn nhiễu đồng kênh).
- `ns3_sim/nr_split_ue_engine.cc`: **Lõi 5G-LENA Split-UE**:
  - **Cấu hình 5G NR n78 (`3.5 GHz`, `100 MHz`)** với **TDD ưu tiên Uplink SOS** và **2–3 Bandwidth Parts (BWP)**:
    - `BWP 1` ($\mu = 2$, slot `0.25 ms`): **Slice `URLLC`** (SOS nguy cấp mức 1 + C2 điều khiển UAV).
    - `BWP 0` ($\mu = 1$, slot `0.5 ms`): **Slice `eMBB`** (gọi thoại/ảnh hiện trường từ nạn nhân) + **`mMTC`** (beacon SOS hàng loạt).
  - **Dynamic Probe UEs (`9–12` UE full-stack):** Tự động cập nhật tọa độ theo 9–12 nạn nhân đại diện nhất ở mỗi chu kỳ để đo thật `SINR`, `CQI`, `MCS`, `BLER`, `HARQ`, `RLC/MAC UL Delay`, `PDR`.
  - **Virtual Load UEs (`2–3` UE tạo tải nền):** Tự động điều chỉnh tốc độ bơm gói lên BWP `eMBB`/`mMTC` theo tổng số nạn nhân nền (`N_bg`) và tải cứu hộ hiện tại → tạo tranh chấp PRB thật mà **không sửa lõi `NrMacScheduler`**.
  - **Chặng 2 — Backhaul 5G IAB (`UAV ↔ Xe Trạm Gốc`):** Dùng cặp node NR tách tần số (`4.9 GHz`, `40–100 MHz`, MIMO Beamforming) chuyển tiếp lưu lượng SOS từ UAV về Xe gốc; hỗ trợ 1 UAV hoặc 2 UAV (**Multi-hop** cho kịch bản `rural_flood`).
  - **Nguồn nhiễu đồng kênh (`high_interference`):** Khởi tạo các nút phát nhiễu tại vị trí cấu hình (tác động trực tiếp lên `SpectrumChannel` / SINR thực của cell).
  - **Cửa sổ đồng bộ Real-time:** Mỗi request từ ROS 2 (`2 Hz`) chạy 1 lát thời gian ngắn `50–80 ms` của `Simulator::Run()` để kịp thời gian thực với Gazebo.
- `ns3_sim/baseline_engines.cc`: **Các bộ đối chứng công nghệ cùng sân chơi**:
  - `4g_lte`: Module **`ns-3 lte`** (`2.1 GHz`, `20 MHz`, TTI cố định `1 ms`, không BWP Slicing/Pre-emption).
  - `wifi_mesh`: Module **`ns-3 wifi`** (`802.11ac/ax`, công suất phát chuẩn thấp, cạnh tranh CSMA/CA).
- `ns3_sim/uav_iot_ns3_server.cc`: Cổng UDP JSON cổng `9999` điều phối giữa `5g_nr`, `4g_lte`, `wifi_mesh`, tính thêm sai số **5G NR Positioning** (dựa trên SINR & hình học UAV) và trả JSON đầy đủ về ROS 2.

---

### Giai đoạn 4: Nâng cấp ROS 2 Nodes cho Vòng đời SOS 2 Chặng & Multi-UAV
> **Mục tiêu:** Biến hệ thống từ "phủ sóng chung chung" thành đúng nghiệp vụ **Xe thả UAV phát sóng vùng lõm → Nhận SOS về Xe gốc → Xác nhận ứng cứu**.

1. **[iot_network_node.py](file:///home/minh/Documents/WIC-2026/WIC-2026/ros2_ws/src/uav_iot_relay/uav_iot_relay/iot_network_node.py):**
   - Nâng cấp trạng thái mỗi nạn nhân theo vòng đời thực tế:
     `NO_SIGNAL` (mất sóng vùng lũ) → `SOS_PENDING` (bấm gửi SOS với mức ưu tiên `CRITICAL/URLLC`, `RICH/eMBB`, `BEACON/mMTC`) → `SOS_DELIVERED` (đã qua thành công **cả 2 chặng** về Xe gốc).
   - Hỗ trợ đổi kịch bản phân bố nạn nhân theo `/emergency/config` (cụm dày ở mái nhà cho `urban_flood`, cụm phân tán rộng cho `rural_flood`, tăng đột biến `80–150` cho `sos_surge`).
2. **[ns3_co_sim_bridge.py](file:///home/minh/Documents/WIC-2026/WIC-2026/ros2_ws/src/uav_iot_relay/uav_iot_relay/ns3_co_sim_bridge.py):**
   - Điều chỉnh nhịp đồng bộ sang **`2 Hz`** (khớp `POLICY_DT` của AI `SPOR`) để tránh quá tải CPU khi chạy `5G-LENA`.
   - Truyền thêm `scenario`, `radio_tech` (`5g_nr` / `4g_lte` / `wifi_mesh`), danh sách `uavs`, và đẩy từng bản tin SOS đã về tới Xe gốc lên topic `/ground_station/relayed_packets`.
3. **[uav_fleet_controller.py](file:///home/minh/Documents/WIC-2026/WIC-2026/ros2_ws/src/uav_iot_relay/uav_iot_relay/uav_fleet_controller.py) & [ppo_policy_node.py](file:///home/minh/Documents/WIC-2026/WIC-2026/ros2_ws/src/uav_iot_relay/uav_iot_relay/ppo_policy_node.py):**
   - Giữ AI `SPOR` có sẵn làm bộ điều phối chính cho `uav_1` (tối ưu bay gom các nạn nhân đang `NO_SIGNAL` / `SOS_PENDING`, ưu tiên vùng có SOS `URLLC`).
   - Hỗ trợ tùy chọn **`uav_2`** (đậu chung tại khu triển khai của Xe) đóng vai trò **UAV trung chuyển Backhaul (Multi-hop Relay)** cho kịch bản `rural_flood` hoặc phủ cánh đối diện.

---

### Giai đoạn 5: Nâng cấp Web Dashboard (`http://localhost:8080`)
> **Mục tiêu:** Biến Dashboard thành "sân khấu trực quan" chứng minh 5G vượt trội qua mọi môi trường chỉ bằng vài cú click.

Cập nhật [web_dashboard/index.html](file:///home/minh/Documents/WIC-2026/WIC-2026/web_dashboard/index.html) và [live_dashboard_node.py](file:///home/minh/Documents/WIC-2026/WIC-2026/ros2_ws/src/uav_iot_relay/uav_iot_relay/live_dashboard_node.py):
- **Bộ chọn 2 chiều ngay trên thanh điều khiển:**
  1. **Môi trường:** `Đô thị lũ` | `Nông thôn rộng` | `Vùng nhiễu mạnh` | `Mưa bão lớn` | `Bão SOS (120+ user)`
  2. **Công nghệ đối chứng:** `5G NR (5G-LENA)` | `4G LTE` | `Wi-Fi Mesh` | `Xe phát trực tiếp`
- **Bản đồ trực quan theo kịch bản:**
  - Hiển thị vùng ngập nước, vùng phát nhiễu (vòng tròn đỏ đứt nét ở kịch bản `high_interference`), vòng phủ sóng UAV, đường truyền **5G IAB Backhaul** về Xe gốc, và trạng thái màu nạn nhân (`Xám = Mất sóng`, `Đỏ nhấp nháy = Đang gửi SOS`, `Xanh = Xe gốc đã nhận SOS`).
- **Bảng KPI tách riêng 3 lát 5G & Thông số 3GPP thật:**
  - `URLLC SOS Latency (ms)` + `BLER (%)` + `HARQ Avg Retx`
  - `eMBB Uplink Rate (Mbps)` + `CQI / MCS`
  - `mMTC Connected & SOS Delivered (%)`
  - `5G Positioning Error (m)` & `IAB Backhaul Capacity (Mbps)`
- **Khung Live SOS Feed tại Xe Trạm Gốc:** Danh sách tin nhắn SOS mới nhất vừa về tới xe (Mã nạn nhân, tọa độ, lát mạng, độ trễ end-to-end, số hop UAV).

---

### Giai đoạn 6: Offline Benchmark & Kiểm thử Hệ thống (Verification Plan)
> **Mục tiêu:** Tự động hóa việc kiểm chứng kỹ thuật và xuất trọn bộ số liệu/biểu đồ phục vụ báo cáo & thuyết trình.

1. **Cập nhật [verify_system.py](file:///home/minh/Documents/WIC-2026/WIC-2026/scripts/verify_system.py):**
   - Kiểm tra build `ns-3.42 + 5G-LENA`, kiểm tra UDP handshake với cả 5 kịch bản × 3 công nghệ, xác nhận không crash/memory leak khi chạy liên tục, kiểm tra ràng buộc `URLLC Latency (5G) < Latency (4G) < Latency (Wi-Fi)` ở kịch bản `sos_surge` và `high_interference`.
2. **Tạo script `scripts/benchmark_scenarios.py` (Offline Headless Benchmark):**
   - Tự động chạy ma trận **`5 kịch bản × 3 công nghệ (5G NR / 4G LTE / Wi-Fi) × 4 mức tải (30, 60, 100, 150 user)`** (không cần bật Gazebo GUI → chạy nhanh, kết quả ổn định, lặp lại được).
   - Tự động xuất bảng CSV tổng hợp và **4 biểu đồ chuẩn khoa học** vào `results/multi_scenario_5g/`:
     1. **Tỷ lệ SOS về tới Xe gốc (`SOS Delivery Ratio %`)** theo 5 môi trường (5G vs 4G vs Wi-Fi vs Xe trực tiếp).
     2. **Độ trễ SOS nguy cấp (`URLLC End-to-End Delay ms`)** khi tải tăng từ 30 → 150 thiết bị (chứng minh 5G BWP Slicing giữ `< 5 ms`).
     3. **Khả năng chống chịu nhiễu (`SINR / BLER / PDR`)** trong kịch bản `high_interference` và `severe_storm`.
     4. **Độ chính xác định vị nạn nhân (`5G NR Positioning Error m`)** và **Hiệu quả Multi-hop Backhaul** ở kịch bản `rural_flood`.

---

## 4. Điểm cần bạn chốt trước khi bắt tay vào code

Trước khi mình tiến hành triển khai từ **Giai đoạn 1**, bạn xác nhận giúp 3 điểm sau:

1. **Môi trường chạy chính của bạn:** Bạn muốn build `ns-3.42 + 5G-LENA` **bên trong Docker** ([Dockerfile](file:///home/minh/Documents/WIC-2026/WIC-2026/Dockerfile)) hay **cài trực tiếp trên Ubuntu host** (máy hiện đã có sẵn `gz`, `colcon`, `python3`)?
2. **Số lượng UAV cho pha đầu:** Bạn muốn chạy **1 UAV-gNB** (nhẹ nhất, giữ nguyên model AI `SPOR` có sẵn) cho toàn bộ 5 kịch bản trước, hay làm luôn **2 UAV** (1 UAV phủ vùng sâu + 1 UAV trung chuyển Backhaul cho kịch bản Nông thôn rộng)?
3. **Danh sách 5 kịch bản** (`urban_flood`, `rural_flood`, `high_interference`, `severe_storm`, `sos_surge`) đã đủ các trường hợp bạn muốn chưa, hay bạn muốn thêm kịch bản nào khác (ví dụ: *miền núi/địa hình đồi dốc sạt lở*)?
