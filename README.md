# Mạng Truyền Thông Khẩn Cấp UAV OFDMA Sau Thảm Họa (`Gazebo Sim 8 + ROS 2 + NS-3 + Stable-Baselines3`)

Hệ thống **Đồng mô phỏng vòng kín thời gian thực (Real-Time Closed-Loop Co-Simulation)** kết hợp **Gazebo Sim 8**, **ROS 2 Humble**, **C++ NS-3 (`ns-3-dev`)**, **Stable-Baselines3 (PyTorch)** và **Live Web Dashboard** cho bài toán **Tối ưu hóa kết hợp quỹ đạo bay 3D và phân bổ tài nguyên phổ tần OFDMA của Trạm gốc trên không UAV (*UAV-Mounted Aerial Base Station*)** trong kịch bản cứu hộ sau thiên tai.

Dự án tái hiện đầy đủ mô hình toán học của bài báo gốc **[drones-10-00233.pdf](documents/drones-10-00233.pdf)** (*Chu et al., "Trajectory Optimization and Resource Allocation for UAV-Assisted Emergency Communication Networks", MDPI Drones 2026, 10, 233*), đồng thời đề xuất kiến trúc nâng cấp **`ASPOR` (*Attention & Channel-Aware SFE-PPO with Feasibility-Guided OFDMA*)** giúp tăng **`+13.32%` tốc độ truyền dữ liệu** và **`+14.79%` tỷ lệ phục vụ khẩn cấp** so với thuật toán `SPOR` của bài báo.

**Tài liệu liên quan trong kho mã nguồn:**
- 📋 [Kế hoạch thiết kế & Lộ trình kỹ thuật (`PLAN.md`)](PLAN.md)
- 📘 [Hướng dẫn chạy nhanh & Theo dõi log (`HUONG_DAN_CHAY_VA_XEM_LOG.md`)](HUONG_DAN_CHAY_VA_XEM_LOG.md)
- 📄 [Bài báo Baseline đối chứng (`documents/drones-10-00233.pdf`)](documents/drones-10-00233.pdf)
- 📊 [Số liệu kiểm thử định lượng JSON (`ppo/results/evaluation.json`)](ppo/results/evaluation.json)

---

## 1. Năm Thuật Toán Đối Chứng & Các Chế Độ Điều Khiển UAV

Hệ thống tích hợp sẵn **5 phương pháp tối ưu mạng không dây** cùng các chế độ điều khiển bay cơ bản, cho phép chuyển đổi trực tiếp không cần khởi động lại ngay trên giao diện Web (`http://localhost:8080`) hoặc qua ROS 2 CLI:

| Chế độ / Thuật toán | Mã lệnh (`mode`) | Kiến trúc Mạng & Chiến lược OFDMA | Trạng thái $S(t)$ | Hành động $A(t)$ | Vai trò trong thực nghiệm |
| :--- | :---: | :--- | :---: | :---: | :--- |
| **1. ASPOR *(Đề xuất)*** | `aspor` | **Multi-Head Self-Attention (4 heads)** + Cross-Attention Pooling + SGDR; kết nối 100% User khả thi ($\text{SNR} \ge 15\text{ dB}$) & chia băng thông qua **Channel-Guided Masked Softmax** | `187` chiều *(có phản hồi SNR từ NS-3)* | `33` chiều | **Mô hình chính đề xuất**, dẫn đầu toàn bộ chỉ số tốc độ truyền, tỷ lệ phục vụ và hiệu suất năng lượng. |
| **2. SPOR *(Baseline)*** | `spor` | **Shared Feature Extractor (`256×256` ReLU)** dùng chung Actor–Critic + lịch học tuần hoàn **SGDR** (chuẩn bài báo *Chu et al., 2026*) | `93` chiều | `63` chiều | **Baseline đối chứng chính** từ bài báo gốc. |
| **3. PPO Chuẩn** | `ppo` | Actor (`128×128`) và Critic (`128×128`) độc lập, không có khối trích xuất đặc trưng chung (No SFE), tốc độ học cố định `3e-4` | `93` chiều | `63` chiều | Kiểm chứng vai trò của khối trích xuất đặc trưng chung SFE và Attention. |
| **4. DDPG** | `ddpg` | Thuật toán Off-Policy Deterministic Policy Gradient (`256×128`) kèm Replay Buffer & nhiễu khám phá Gaussian ($\sigma = 0.22$) | `93` chiều | `63` chiều | Đối chứng nhóm thuật toán Off-Policy liên tục nhiều chiều. |
| **5. Fixed-Position** | `fp` | UAV bay treo cố định trên Helipad Sở Chỉ Huy `(350, 350, 75 m)` và chia đều băng tần tĩnh $B/J$ | — | Tĩnh | Cận dưới tham chiếu khi không tối ưu quỹ đạo và không phân bổ động OFDMA. |
| **Điều khiển bay cơ bản** | `standby` / `takeoff` / `patrol` / `hover` / `manual` / `land` | Bộ điều khiển vận tốc tỷ lệ 3D (`20 Hz`), hỗ trợ tuần tra tự động hoặc click điểm bất kỳ trên bản đồ để điều hướng UAV | — | 3D Twist | Kiểm tra vật lý bay Gazebo, cất/hạ cánh tại Helipad và khảo sát vùng phủ sóng thủ công. |

---

## 2. Kiến Trúc Đồng Mô Phỏng Vòng Kín & Luồng Dữ Liệu

```text
+---------------------------------------------------------------------------------------------------+
|                           TẦNG QUAN SÁT 3D & ĐIỀU HÀNH TRỰC TUYẾN                                 |
|  1. Thế giới 3D Gazebo Sim 8 (280m × 280m)          2. Web Dashboard (http://localhost:8080)      |
|     - Đô thị 16 ô phố + Đại lộ Vành đai [-94..94]m     - Bản đồ vệ tinh & Radar 2000m × 2000m    |
|     - 30 tòa nhà đổ nát/hư hại, cây đổ, lửa/khói       - Đường liên kết OFDMA động (độ dày ~ MHz) |
|     - 1 UAV x500 Aerial BS + 30..80 Avatar User 3D     - Bảng đối chứng SB3 & chọn J, P_i live    |
+---------------------------------------------------------------------------------------------------+
                 ▲                          ▲                                      ▲
    Twist/Odom   |            Pose_V 10 Hz  | (gz.transport13)                     | HTTP JSON API
  (ros_gz_bridge)|                          |                                      ▼
                 ▼                          |                         +-------------------------+
+-------------------------------------------+-----------------------+ |   live_dashboard_node   |
|                              TẦNG ĐIỀU PHỐI ROS 2                 | +-------------------------+
|  * iot_network_node    : Chuyển động Maxwell–Boltzmann 2D + nhu cầu Poisson -> /iot/telemetry     |
|  * uav_fleet_controller: Điều khiển bay 3D (20 Hz) -> /uav_1/cmd_vel, /uav_fleet/state            |
|  * ppo_policy_node     : Suy luận SB3 vòng kín (2 Hz) -> /uav_fleet/ppo_targets & resource_alloc  |
|  * ns3_co_sim_bridge   : Đồng bộ tọa độ 3D UAV, User, nhu cầu ρ_j & trọng số OFDMA b_j (5 Hz)    |
+---------------------------------------------------------------------------------------------------+
                                            ▲
                                            | JSON / UDP Co-Simulation (127.0.0.1:9999)
                                            ▼
+---------------------------------------------------------------------------------------------------+
|                      TẦNG MÔ PHỎNG VẬT LÝ VÔ TUYẾN C++ NS-3 (`ns-3-dev`)                          |
|  * `uav_iot_ns3_server.cc`: 1 Nút UAV + tối đa 80 Nút User (`ConstantPositionMobilityModel`)      |
|  * `AlHouraniEmergencyLossModel`: Xác suất LoS/NLoS theo góc ngẩng (η=9.61, ς=0.16) + Shadowing   |
|  * Đánh giá OFDMA Downlink (B=10 MHz, Pt=0.5 W, σ²=-105 dBm, ngưỡng SNR δ=15 dB) -> /ns3/state   |
+---------------------------------------------------------------------------------------------------+
```

### 2.1. Quy ước ánh xạ hệ tọa độ Không dây $\leftrightarrow$ Gazebo 3D
Để chiếc drone `x500` và các nhân vật 3D hiển thị rõ nét bằng mắt thường đồng thời toàn bộ thực thể di chuyển luôn nằm gọn trong lòng bản đồ mà không bao giờ tràn ra mép địa hình:

| Đại lượng | Miền Không dây Bài báo & NS-3 | Miền Vật lý 3D Gazebo Sim 8 | Công thức chuyển đổi |
| :--- | :---: | :---: | :--- |
| **Kích thước địa hình tổng** | Mở rộng bao ngoài `[0, 2000] m` | **`280 m × 280 m`** (`[-140, +140] m`) | Bao quanh bởi 8 đồi & vành đai ngoại ô đổ nát |
| **Miền tham chiếu đô thị** | `[0, 2000] × [0, 2000] m` | `[-100, +100] × [-100, +100] m` | $g_x = \frac{w_x}{10} - 100,\quad g_y = \frac{w_y}{10} - 100$ (tỷ lệ ngang `1:10`) |
| **Biên phản xạ User di động** | **`[90, 1910] × [90, 1910] m`** | **`[-91, +91] × [-91, +91] m`** | Nằm gọn trong Đại lộ Vành đai `±94 m` (cách mép đất `49 m`) |
| **Độ cao bay của UAV ($h$)** | `[50, 100] m` | `[10.0, 20.0] m` | $g_z = \frac{w_h}{5}$ (tỷ lệ đứng `1:5`) |
| **Bãi đáp Helipad Sở Chỉ Huy** | `(350, 350, 75 m)` | `(-65.0, -65.0, 0.34 m -> 15.0 m)` | Góc Tây-Nam khu đô thị cứu hộ |

### 2.2. Danh mục ROS 2 Topics chính

| Topic | Kiểu bản tin | Tần số | Node phát $\rightarrow$ Node nhận & Nội dung |
| :--- | :--- | :---: | :--- |
| `/uav_1/odom` | `nav_msgs/Odometry` | `20–50 Hz` | `ros_gz_bridge` $\rightarrow$ `uav_fleet_controller`: Vị trí & vận tốc vật lý 3D từ Gazebo |
| `/uav_1/cmd_vel` | `geometry_msgs/Twist` | `20 Hz` | `uav_fleet_controller` $\rightarrow$ `ros_gz_bridge`: Lệnh vận tốc điều khiển 4 cánh quạt `uav_1` |
| `/uav_fleet/state` | `std_msgs/String` (JSON) | `20 Hz` | `uav_fleet_controller` $\rightarrow$ Toàn hệ thống: Tọa độ UAV hiện tại & chế độ hoạt động |
| `/iot/telemetry` | `std_msgs/String` (JSON) | `5 Hz` | `iot_network_node` $\rightarrow$ `ppo_policy_node`, `ns3_co_sim_bridge`: Tọa độ $(x_j, y_j)$ & cờ $\rho_j(t)$ (SOS Beacon) |
| `/uav_fleet/ppo_targets` | `std_msgs/String` (JSON) | `2 Hz` | `ppo_policy_node` $\rightarrow$ `uav_fleet_controller`: Điểm đích 3D tiếp theo do tác nhân SB3 quyết định |
| `/uav_fleet/resource_alloc` | `std_msgs/String` (JSON) | `2 Hz` | `ppo_policy_node` $\rightarrow$ `ns3_co_sim_bridge`: Vector kết nối $\varpi_j(t)$ và tỷ lệ băng thông $b_j(t)$ |
| `/ns3/network_state` | `std_msgs/String` (JSON) | `5 Hz` | `ns3_co_sim_bridge` $\rightarrow$ `ppo_policy_node`, `live_dashboard_node`: SNR, băng thông, tốc độ $R_j$, $R_s(t)$ từ C++ NS-3 |
| `/emergency/config` | `std_msgs/String` (JSON) | Sự kiện | `live_dashboard_node` $\rightarrow$ `iot_network_node`: Đổi động số lượng User $J$ và xác suất nhu cầu $P_i$ |

---

## 3. Mô Hình Toán Học & Cơ Chế Tối Ưu Của Tác Nhân `ASPOR`

### 3.1. Cơ chế thu nhận vị trí User & Kênh truyền Air-to-Ground (A2G)
1. **Báo hiệu vị trí qua kênh điều khiển (Control Plane / SOS Beacon):** Các thiết bị mặt đất định kỳ phát gói báo hiệu băng hẹp đính kèm tọa độ GNSS $(x_j, y_j)$ và trạng thái yêu cầu dịch vụ khẩn cấp $\rho_j(t) \in \{0, 1\}$ (sinh theo tiến trình Poisson xác suất $P_i = 0.5$, thời lượng phiên $\tau_j \sim \mathcal{U}\{2, 6\}$ khe). Các User di chuyển liên tục theo phân phối vận tốc **Maxwell–Boltzmann 2D** ($v_{\text{rms}} = 2.2\text{ m/s}$) có phản xạ đàn hồi tại biên đô thị.
2. **Suy hao đường truyền A2G xác suất LoS/NLoS (Al-Hourani et al.):**
   - Xác suất tầm nhìn thẳng theo góc ngẩng $\theta_j(t) = \arctan\!\big(\frac{h(t)}{d_j(t)}\big)$:
     $$P_{\text{LoS}}(\theta_j) = \frac{1}{1 + \eta \exp\!\big(-\varsigma [\frac{180}{\pi}\theta_j - \eta]\big)}, \quad (\eta = 9.61,\; \varsigma = 0.16)$$
   - Suy hao trung bình kết hợp che khuất Gaussian $\xi_\sigma \sim \mathcal{N}(0, \sigma_{\text{sh}}^2)$ và dung lượng OFDMA trên băng thông $B = 10\text{ MHz}$:
     $$R_j(t) = \varpi_j(t)\, b_j(t)\, B \log_2\!\big(1 + \Gamma_j(t)\big), \quad \text{với điều kiện phủ sóng } \Gamma_j(t) \ge \delta = 15\text{ dB}, \; \sum_{j=1}^{J} \varpi_j(t) b_j(t) \le 1$$

### 3.2. Thiết kế Tác nhân DRL `ASPOR` trên Stable-Baselines3
- **Hàm phần thưởng đa mục tiêu ([uav_relay_env.py](ppo/uav_relay_env.py)):**
  $$r_t = 0.40\, r_t^{\text{dtr}} + 0.40\, R_s(t) - 0.20\, r_t^{\text{dis}}$$
  cân bằng đồng thời **tốc độ dữ liệu tổng chuẩn hóa** ($r_t^{\text{dtr}}$), **tỷ lệ người dùng khẩn cấp được phục vụ** ($R_s(t) = |M(t)| / |\mathcal{D}(t)|$) và **độ hội tụ khoảng cách phục vụ** ($r_t^{\text{dis}}$).
- **Ba cải tiến cốt lõi của `ASPOR` ([spor_models.py](ppo/spor_models.py)):**
  1. **Biểu diễn Token giàu thông tin kênh (`187 chiều`):** Mỗi User được biểu diễn bởi vector 6 chiều $[\Delta x_j, \Delta y_j, d_j, \rho_j(t), \mathcal{I}_j(t), \eta_j(t)]$ kết hợp với vector ngữ cảnh UAV 7 chiều (chứa tọa độ trọng tâm đám đông đang phát tín hiệu SOS).
  2. **Kiến trúc `ASPORAttentionExtractor`:** Mã hóa đồng nhất từng User (`Linear 6->64 + LayerNorm + GELU`), cho phép các User tương tác qua **Multi-Head Self-Attention (4 heads)** để phát hiện các cụm nhu cầu dày đặc, sau đó dùng trạng thái UAV làm Query để gom cụm Attention truyền chung cho cả mạng Actor và Critic.
  3. **Giải mã hành động khả thi `33 chiều` (`decode_aspor_action`):** Tự động kết nối toàn bộ tập User khả thi $N(t) = \{j : \rho_j(t)=1 \land \Gamma_j(t) \ge 15\text{ dB}\}$ và phân bổ phổ tần bằng hàm **Channel-Guided Masked Softmax** kết hợp logit của mạng nơ-ron với hiệu suất phổ Shannon.

---

## 4. Kết Quả Thực Nghiệm Đối Chứng (`3.000` Episodes / Mô Hình)

Toàn bộ 4 mô hình học sâu (`ASPOR`, `SPOR`, `PPO`, `DDPG`) được huấn luyện công bằng **`300.000` bước (`3.000` episodes)** và kiểm thử tất định trên cùng bộ hạt giống ngẫu nhiên độc lập ([evaluation.json](ppo/results/evaluation.json)).

### 4.1. Bảng đối chứng chuẩn trên 30 tập kiểm thử độc lập ($J = 30$ User, $P_i = 0.5$)
*(Tính trung bình toàn tập 100 bước kể từ lúc UAV xuất phát ở góc Helipad `(350, 350, 75 m)` bay vào tâm vùng thảm họa)*:

| Phương pháp | Reward TB / Bước | Tổng Return / Tập | Tốc Độ Truyền OFDMA | Chỉ Số $r^{\text{dtr}}$ | Tỷ Lệ Phục Vụ $R_s$ | K/c Phục Vụ TB $\bar{d}$ | Hiệu Suất NL |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **🚀 ASPOR *(Đề xuất)*** | **`0.7729`** | **`77.29`** | **`83.42 Mbps`** | **`0.9274`** | **`73.11%`** *(~95.8% tại tâm)* | **`724.09 m`** | **`0.5690 Mbit/J`** |
| **📘 SPOR *(Baseline)*** | `0.6873` | `68.73` | `73.61 Mbps` | `0.8204` | `63.69%` *(~91.7% tại tâm)* | `764.66 m` | `0.4992 Mbit/J` |
| **🤖 PPO Chuẩn** | `0.5853` | `58.53` | `73.96 Mbps` | `0.8240` | `39.30%` | `811.93 m` | `0.5203 Mbit/J` |
| **⚡ DDPG** | `0.4715` | `47.15` | `71.46 Mbps` | `0.7905` | `22.66%` | `1083.02 m` | `0.5211 Mbit/J` |
| **📍 Fixed-Position (FP)** | `0.3067` | `30.67` | `19.65 Mbps` | `0.2190` | `38.24%` | `1071.01 m` | `0.1166 Mbit/J` |

> **Tổng kết mức cải thiện của `ASPOR`:**
> - **So với Baseline `SPOR` (*Chu et al., 2026*):** Tăng **`+13.32%`** tốc độ dữ liệu OFDMA, tăng **`+14.79%`** tỷ lệ phục vụ khẩn cấp, giảm **`-5.31%`** khoảng cách phục vụ trung bình và tăng **`+13.98%`** hiệu suất năng lượng.
> - **So với `PPO` chuẩn (không có SFE):** Tăng **`+86.03%`** tỷ lệ phục vụ và **`+12.78%`** tốc độ truyền dữ liệu.

### 4.2. Khả năng mở rộng theo quy mô người dùng ($J \in \{20, 40, 60, 80\}$, $P_i = 0.5$)

| Quy mô User ($J$) | `ASPOR` (Mbps / $R_s$) | `SPOR` (Mbps / $R_s$) | `PPO` (Mbps / $R_s$) | `DDPG` (Mbps / $R_s$) | `FP` (Mbps / $R_s$) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **$J = 20$** | **`79.73 Mbps` / `70.80%`** | `73.62 Mbps` / `66.91%` | `71.98 Mbps` / `29.76%` | `67.87 Mbps` / `31.69%` | `17.30 Mbps` / `35.63%` |
| **$J = 40$** | **`84.71 Mbps` / `65.94%`** | `74.22 Mbps` / `62.81%` | `70.58 Mbps` / `36.78%` | `73.66 Mbps` / `27.53%` | `17.78 Mbps` / `34.96%` |
| **$J = 60$** | **`84.71 Mbps` / `61.68%`** | `73.51 Mbps` / `61.13%` | `71.85 Mbps` / `36.79%` | `72.76 Mbps` / `32.94%` | `19.01 Mbps` / `38.47%` |
| **$J = 80$** | **`89.78 Mbps` / `51.11%`** | `77.89 Mbps` / `50.56%` | `73.97 Mbps` / `31.37%` | `76.89 Mbps` / `28.84%` | `18.68 Mbps` / `36.46%` |

### 4.3. Độ bền vững theo xác suất phát sinh nhu cầu Poisson ($P_i \in \{0.2, 0.4, 0.6, 0.8\}$, $J = 30$)

| Xác suất $P_i$ | `ASPOR` (Mbps / $R_s$) | `SPOR` (Mbps / $R_s$) | `PPO` (Mbps / $R_s$) | `DDPG` (Mbps / $R_s$) | `FP` (Mbps / $R_s$) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **$P_i = 0.2$** | **`89.28 Mbps` / `71.08%`** | `74.54 Mbps` / `63.79%` | `75.70 Mbps` / `40.16%` | `68.37 Mbps` / `25.10%` | `15.05 Mbps` / `45.32%` |
| **$P_i = 0.4$** | **`83.12 Mbps` / `74.06%`** | `73.51 Mbps` / `66.40%` | `73.13 Mbps` / `39.83%` | `67.51 Mbps` / `26.88%` | `18.49 Mbps` / `39.75%` |
| **$P_i = 0.6$** | **`84.47 Mbps` / `73.24%`** | `73.60 Mbps` / `65.04%` | `73.86 Mbps` / `39.68%` | `70.14 Mbps` / `25.09%` | `21.15 Mbps` / `39.95%` |
| **$P_i = 0.8$** | **`85.21 Mbps` / `72.06%`** | `72.21 Mbps` / `62.72%` | `71.01 Mbps` / `36.36%` | `71.31 Mbps` / `24.78%` | `20.95 Mbps` / `36.57%` |

### 4.4. Biểu đồ kết quả huấn luyện & Quỹ đạo tối ưu

![Đường cong hội tụ huấn luyện 3000 episodes](ppo/results/convergence_curves.png)

![Khả năng mở rộng theo số lượng User và xác suất nhu cầu Poisson](ppo/results/scalability_and_demand.png)

![Quỹ đạo 3D của UAV và phân bổ liên kết OFDMA của ASPOR](ppo/results/ppo_trajectories.png)

---

## 5. Cấu Trúc Thư Mục Dự Án

```text
uav_relay_ros2_ns3/
├── documents/
│   └── drones-10-00233.pdf                # Bài báo baseline gốc (Chu et al., MDPI Drones 2026)
├── models/                                # Các mô hình 3D SDF cho Gazebo Sim 8
│   ├── realistic_valley/                  # Địa hình đô thị thảm họa mở rộng 280m×280m & PBR texture
│   ├── x500_base/                         # Mô hình vật lý quadrotor UAV Aerial BS (4 cánh quạt)
│   ├── emergency_user_demand/             # Avatar 3D người dùng cần cứu hộ/dịch vụ (Đỏ, ρ_j = 1)
│   ├── emergency_user_idle/               # Avatar 3D người dùng rảnh (Tím, ρ_j = 0)
│   └── ground_base_station/               # Tổ hợp Sở Chỉ Huy cứu hộ mặt đất
├── worlds/
│   └── uav_iot_relay_world.sdf            # Thế giới 3D Gazebo tích hợp UAV, Sở Chỉ Huy & 80 cặp User
├── ns3_sim/
│   ├── uav_iot_ns3_server.cc              # Mã nguồn C++ NS-3 (Al-Hourani A2G Loss + OFDMA 10 MHz)
│   └── uav_iot_ns3_server                 # File thực thi nhị phân C++ liên kết thư viện ns-3-dev
├── ppo/                                   # Phân hệ Học tăng cường sâu Stable-Baselines3
│   ├── uav_bs_env.py                      # Mô hình công suất bay cánh quạt quay (Zeng et al., 2019)
│   ├── uav_relay_env.py                   # Lõi vật lý A2G/OFDMA & môi trường Gym (Baseline / ASPOR)
│   ├── spor_models.py                     # Kiến trúc PyTorch SPORFeaturesExtractor, ASPORAttention & SGDR
│   ├── ppo_bridge.py                      # Cầu nối suy luận vòng kín, kiểm tra SHA-256 & VecNormalize
│   ├── train_ppo.py                       # Kịch bản huấn luyện song song 3.000 episodes cho 4 mô hình
│   ├── evaluate_ppo.py                    # Đánh giá chéo 30 seeds, độ mở rộng J=20..80 & xuất đồ thị
│   ├── models/                            # Trọng số .zip, vecnorm_*.pkl & hợp đồng ppo_model_meta.json
│   └── results/                           # Báo cáo evaluation.json, lịch sử hội tụ & biểu đồ PNG
├── ros2_ws/src/uav_iot_relay/             # Gói điều phối ROS 2 (ament_python)
│   ├── launch/full_simulation.launch.py   # Launch file khởi chạy đồng bộ toàn bộ ROS 2 + Gazebo Bridge
│   └── uav_iot_relay/
│       ├── iot_network_node.py            # Di động Maxwell–Boltzmann, nhu cầu Poisson & Pose_V Gazebo 10 Hz
│       ├── uav_fleet_controller.py        # Bộ điều khiển bay 3D cho uav_1 (20 Hz)
│       ├── ppo_policy_node.py             # Node suy luận SB3 đóng vòng thời gian thực (2 Hz)
│       ├── ns3_co_sim_bridge.py           # Cầu nối đồng mô phỏng UDP JSON ROS 2 <-> C++ NS-3
│       └── live_dashboard_node.py         # Máy chủ HTTP API & truyền luồng trạng thái ra trình duyệt
├── web_dashboard/
│   ├── index.html                         # Giao diện trung tâm điều hành bản đồ vệ tinh & bảng chỉ số OFDMA
│   └── valley_aerial.png                  # Ảnh bản đồ vệ tinh đô thị thảm họa 2048×2048 đồng bộ Gazebo
├── scripts/
│   ├── start_live.sh                      # Khởi chạy 1 chạm toàn bộ hệ thống (NS-3 + Gazebo + ROS 2 + Web)
│   ├── stop_live.sh                       # Dừng sạch toàn bộ tiến trình nền
│   ├── generate_realistic_map_assets.py   # Sinh địa hình SDF 280m×280m & ảnh vệ tinh valley_aerial.png
│   ├── build_ns3_server.sh                # Biên dịch uav_iot_ns3_server.cc với thư viện C++ ns-3-dev
│   ├── train_ppo.sh                       # Huấn luyện lại bộ 4 mô hình SB3 & tự động đánh giá
│   ├── eval_ppo.sh                        # Chạy kiểm thử định lượng & vẽ lại biểu đồ
│   └── verify_system.py                   # Kiểm thử tích hợp tự động đầu cuối (SDF + SHA-256 + NS-3)
├── PLAN.md                                # Kế hoạch thiết kế & lộ trình phát triển kỹ thuật
├── HUONG_DAN_CHAY_VA_XEM_LOG.md           # Sổ tay lệnh khởi chạy & xem log nhanh
└── README.md                              # Tài liệu tổng quan dự án
```

---

## 6. Hướng Dẫn Khởi Chạy, Điều Khiển & Huấn Luyện Lại

### 6.1. Khởi chạy trực tiếp toàn bộ hệ thống (1 câu lệnh)
```bash
~/uav_relay_ros2_ns3/scripts/start_live.sh
```
Sau khoảng 5 giây khi cửa sổ **Gazebo Sim 8** hiện lên:
1. Mở trình duyệt tại **`http://localhost:8080`** (nhấn **`Ctrl + Shift + R`** nếu vừa cập nhật bản đồ).
2. Nhấn nút **`🚀 ASPOR (Đề xuất)`** (hoặc `📘 SPOR`, `🤖 PPO Chuẩn`, `⚡ DDPG`, `📍 Fixed-Pos`) trên thanh điều khiển để UAV tự động cất cánh rời bãi đáp Helipad, bay vào tâm cụm người dùng đang phát tín hiệu cầu cứu (màu Đỏ) và phân bổ băng thông OFDMA 10 MHz theo thời gian thực.
3. Thay đổi trực tiếp **Số User ($J \in \{20, 30, 40, 60, 80\}$)** hoặc **Xác suất nhu cầu Poisson ($P_i \in \{0.2 \dots 0.8\}$)** ngay dưới bản đồ để quan sát cả Gazebo 3D lẫn Web Dashboard thích nghi tức thì.
4. Click chuột vào bất kỳ vị trí nào trên bản đồ để chuyển sang chế độ `manual` điều động UAV tới khảo sát điểm đó.

Để dừng toàn bộ tiến trình mô phỏng sạch sẽ:
```bash
~/uav_relay_ros2_ns3/scripts/stop_live.sh
```

### 6.2. Điều khiển & Quan sát qua dòng lệnh ROS 2 (tùy chọn)
```bash
source /opt/ros/humble/setup.bash
source ~/uav_relay_ros2_ns3/ros2_ws/install/setup.bash

# Chuyển sang thuật toán tối ưu đề xuất ASPOR
ros2 topic pub --once /uav_fleet/command std_msgs/msg/String '{data: "{\"mode\": \"aspor\"}"}'

# Đổi quy mô kịch bản sang 60 User di động với xác suất nhu cầu P_i = 0.6
ros2 topic pub --once /emergency/config std_msgs/msg/String '{data: "{\"num_users\": 60, \"demand_prob\": 0.6, \"mobility_enabled\": true}"}'

# Xem trực tiếp log đánh giá kênh A2G & OFDMA từ C++ NS-3
~/uav_relay_ros2_ns3/scripts/watch_ns3_log.sh
```

### 6.3. Kiểm thử tích hợp, Sinh lại bản đồ & Huấn luyện lại SB3
```bash
# 1. Kiểm thử tự động toàn hệ thống (Gazebo SDF + SHA-256 Models + C++ NS-3 Closed-Loop)
python3 ~/uav_relay_ros2_ns3/scripts/verify_system.py

# 2. Sinh lại địa hình thảm họa 3D 280m×280m & ảnh vệ tinh 2048×2048
python3 ~/uav_relay_ros2_ns3/scripts/generate_realistic_map_assets.py

# 3. Biên dịch lại C++ NS-3 Server (khi chỉnh sửa ns3_sim/uav_iot_ns3_server.cc)
~/uav_relay_ros2_ns3/scripts/build_ns3_server.sh

# 4. Đánh giá lại trên 30 tập kiểm thử độc lập & xuất biểu đồ PNG
~/uav_relay_ros2_ns3/scripts/eval_ppo.sh

# 5. Huấn luyện lại từ đầu cả 4 mô hình SB3 (mặc định 300.000 bước = 3.000 episodes / mô hình)
~/uav_relay_ros2_ns3/scripts/train_ppo.sh 300000
```
