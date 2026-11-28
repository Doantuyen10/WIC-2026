# Kế Hoạch Thiết Kế, Triển Khai & Lộ Trình Nghiên Cứu — `uav_relay_ros2_ns3`

**Tên đề tài:** Tối ưu hóa kết hợp quỹ đạo bay 3D và phân bổ tài nguyên phổ tần OFDMA cho mạng truyền thông khẩn cấp hỗ trợ bởi UAV trên nền tảng đồng mô phỏng **Gazebo Sim 8 + ROS 2 + C++ NS-3 + Stable-Baselines3 (`ASPOR` vs `SPOR`)**.

**Bài báo Baseline đối chứng:**
> Chu et al., *"Trajectory Optimization and Resource Allocation for UAV-Assisted Emergency Communication Networks"*, **MDPI Drones**, Vol. 10, No. 233, 2026 ([drones-10-00233.pdf](documents/drones-10-00233.pdf)).

---

## 1. Mục Tiêu Tổng Thể & Giá Trị Đóng Góp Của Dự Án

Dự án kế thừa bài toán toán học của bài báo *Chu et al. (2026)* và nâng cấp toàn diện trên **cả khía cạnh thuật toán học tăng cường sâu (DRL) lẫn kiến trúc đồng mô phỏng vật lý – mạng thời gian thực**:

1. **Chuyển từ mô phỏng giải tích tĩnh sang Đồng mô phỏng vòng kín 4 tầng (Closed-Loop Co-Simulation):**
   - Kết nối trực tiếp động lực học bay 3D của UAV `x500` và chuyển động của tối đa **80 người dùng mặt đất** trên **Gazebo Sim 8**, hệ điều hành robot **ROS 2**, bộ mô phỏng mạng khả trình **C++ NS-3 (`ns-3-dev`)** và trung tâm điều hành **Live Web Dashboard (`http://localhost:8080`)**.
2. **Đề xuất kiến trúc tác nhân `ASPOR` (*Attention & Channel-Aware SFE-PPO with Feasibility-Guided OFDMA*):**
   - Thay thế mạng MLP phẳng `256×256` của `SPOR` bằng bộ trích xuất đặc trưng **Shared Per-User Encoder + Multi-Head Self-Attention (4 heads) + Cross-Attention Pooling** nhận biết trực tiếp hình học tương đối và chất lượng kênh SNR từ NS-3.
   - Rút gọn không gian hành động từ `63` chiều xuống **`33` chiều**, loại bỏ hiện tượng rớt kết nối ngẫu nhiên do nhị phân hóa ngưỡng Gaussian của `SPOR`/`PPO`, đồng thời phân bổ băng thông qua **Channel-Guided Masked Softmax** bảo toàn ràng buộc $\sum_{j \in M(t)} b_j(t) = 1$.
3. **Đạt hiệu năng vượt trội có kiểm chứng thống kê:**
   - Trên 30 tập kiểm thử độc lập ($J=30, P_i=0.5$), `ASPOR` đạt **`83.42 Mbps`** và **`73.11%`** tỷ lệ phục vụ trung bình toàn hành trình (`~95.8%` khi tiếp cận tâm vùng thảm họa), vượt trực tiếp baseline `SPOR` **`+13.32%` tốc độ dữ liệu** và **`+14.79%` tỷ lệ phục vụ khẩn cấp**.

---

## 2. Tổng Kết Các Giai Đoạn Đã Hoàn Thành (Giai Đoạn 1 – 5)

### Giai đoạn 1: Xây dựng Bản đồ Đô thị Thảm họa 3D Mở rộng (`280m × 280m`) & Đồng bộ Thực thể Động — *Hoàn thành*
- [x] Thiết kế trình sinh địa hình và kịch bản thảm họa tự động [generate_realistic_map_assets.py](scripts/generate_realistic_map_assets.py), xuất mô hình [model.sdf](models/realistic_valley/model.sdf) (**499 thực thể visual 3D**) và bản đồ vệ tinh độ phân giải cao `2048×2048` ([valley_aerial.png](web_dashboard/valley_aerial.png)).
- [x] Mở rộng mặt đất vật lý Gazebo lên **`280m × 280m` (`[-140, +140] m`)** bao gồm:
  - **Khu đô thị trung tâm 16 ô phố (`[-90, +90] m`)** bao bọc bởi **Đại lộ Vành đai (`[-94, +94] m`)** và đại lộ cứu hộ chéo nối từ Sở Chỉ Huy & Helipad `(-65, -65)`.
  - **Bối cảnh thiên tai chân thực:** 30 công trình (nhà đổ sập hoàn toàn có mảng bê tông gãy nghiêng & cột trụ lộ thiên, nhà nứt vỡ mất tầng, bệnh viện dã chiến), đống đổ nát, vết nứt đứt gãy địa chất, 26 cây đổ/bật gốc, cột điện nghiêng, vùng bùn lũ quét, đám cháy – cột khói, xe cứu hỏa, xe cứu thương và **8 ngọn đồi bao quanh vành đai `±118..128 m`**.
- [x] Xây dựng cặp mô hình 3D người dùng mặt đất [emergency_user_demand](models/emergency_user_demand/model.sdf) (Đỏ — cần dịch vụ $\rho_j=1$) và [emergency_user_idle](models/emergency_user_idle/model.sdf) (Tím — rảnh $\rho_j=0$), tích hợp `80` cặp thực thể vào [uav_iot_relay_world.sdf](worlds/uav_iot_relay_world.sdf).
- [x] Đồng bộ vị trí 3D trực tiếp ở tần số `10 Hz` qua dịch vụ `gz.transport13` (`/world/uav_iot_relay_world/set_pose_vector`) trong [iot_network_node.py](ros2_ws/src/uav_iot_relay/uav_iot_relay/iot_network_node.py), kèm biên phản xạ đàn hồi **`[90, 1910] m`** (`[-91, +91] m` trong Gazebo) để đảm bảo **100% người dùng di chuyển gọn trong lòng Đại lộ Vành đai**, cách mép bản đồ `49 m` vùng đệm an toàn.

### Giai đoạn 2: Server Đồng mô phỏng Kênh A2G & OFDMA bằng C++ NS-3 — *Hoàn thành*
- [x] Phát triển và biên dịch server C++ [uav_iot_ns3_server.cc](ns3_sim/uav_iot_ns3_server.cc) liên kết trực tiếp với các module lõi `core`, `network`, `mobility`, `propagation` của `ns-3-dev` ([build_ns3_server.sh](scripts/build_ns3_server.sh)).
- [x] Hiện thực hóa lớp suy hao `ns3::AlHouraniEmergencyLossModel` kết hợp xác suất LoS/NLoS phụ thuộc góc ngẩng ($\eta = 9.61, \varsigma = 0.16$), suy hao đường truyền tự do và che khuất ngẫu nhiên (Log-normal shadowing).
- [x] Đánh giá thời gian thực kênh OFDMA băng thông $B = 10\text{ MHz}$, công suất phát $P_t = 0.5\text{ W}$ (`26.99 dBm`), nhiễu nền $\sigma^2 = -105\text{ dBm}$, ngưỡng phủ sóng khả thi $\delta = 15\text{ dB}$ cho 1 UAV và tối đa 80 User qua giao thức JSON/UDP tốc độ cao (cổng `9999`).

### Giai đoạn 3: Chuẩn hóa MDP, Thiết kế `ASPOR` & Huấn luyện Bộ 4 Mô hình SB3 — *Hoàn thành*
- [x] Xây dựng lõi vật lý dùng chung `EmergencyWirelessCore` và hai môi trường chuẩn Gymnasium `BaselineEmergencyEnv` (`93` obs / `63` act) & `ASPOREmergencyEnv` (`187` obs / `33` act) trong [uav_relay_env.py](ppo/uav_relay_env.py), tích hợp mô hình công suất tiêu thụ cánh quạt quay Zeng et al. ([uav_bs_env.py](ppo/uav_bs_env.py)).
- [x] Thiết kế các kiến trúc PyTorch tùy biến kế thừa `BaseFeaturesExtractor` của Stable-Baselines3 trong [spor_models.py](ppo/spor_models.py):
  - `SPORFeaturesExtractor`: Tái hiện chính xác kiến trúc SFE `256 -> 256 ReLU` dùng chung giữa Actor và Critic của bài báo gốc.
  - `ASPORAttentionExtractor`: Mã hóa từng User (`6 -> 64` LayerNorm + GELU), tự chú ý đa đầu `MultiheadAttention(embed_dim=64, num_heads=4)` và gom cụm có trọng số theo truy vấn trạng thái UAV.
  - `make_sgdr_schedule`: Lịch điều chỉnh tốc độ học tuần hoàn Cosine Annealing with Warm Restarts (`SGDR`).
- [x] Huấn luyện đầy đủ **`300.000` bước (`3.000` episodes)** cho từng mô hình (`ASPOR`, `SPOR`, `PPO`, `DDPG`) bằng [train_ppo.py](ppo/train_ppo.py) trên 8 môi trường song song (`DummyVecEnv` + `VecNormalize`).
- [x] Đóng băng hợp đồng triển khai `emergency_uav_ofdma_spor_v1` kèm kiểm tra mã băm **SHA-256** nghiêm ngặt trong [ppo_model_meta.json](ppo/models/ppo_model_meta.json) và đánh giá chéo đa kịch bản bằng [evaluate_ppo.py](ppo/evaluate_ppo.py).

### Giai đoạn 4: Tích hợp Vòng kín ROS 2 & Trung tâm Điều hành Web Dashboard — *Hoàn thành*
- [x] Hoàn thiện gói ROS 2 `uav_iot_relay` gồm 5 node chuyên biệt ([full_simulation.launch.py](ros2_ws/src/uav_iot_relay/launch/full_simulation.launch.py)):
  1. `iot_network_node`: Sinh chuyển động Maxwell–Boltzmann 2D, nhu cầu Poisson và đồng bộ 3D Gazebo `10 Hz`.
  2. `uav_fleet_controller`: Điều khiển động học 3D cho `uav_1` (`20 Hz`) qua các chế độ `standby`, `takeoff`, `hover`, `patrol`, `manual`, `land` và 5 chế độ tối ưu mạng (`aspor`, `spor`, `ppo`, `ddpg`, `fp`).
  3. `ppo_policy_node`: Vòng lặp suy luận SB3 (`2 Hz`) qua `PPOFleetBridge`, xuất mục tiêu bay `/uav_fleet/ppo_targets` và phân bổ phổ tần `/uav_fleet/resource_alloc`.
  4. `ns3_co_sim_bridge`: Cầu nối đồng bộ hai chiều ROS 2 $\leftrightarrow$ C++ NS-3 (`5 Hz`).
  5. `live_dashboard_node`: Máy chủ HTTP REST API & giao diện bản đồ vệ tinh/radar tương tác [index.html](web_dashboard/index.html) tại `http://localhost:8080`.

### Giai đoạn 5: Kiểm thử Tích hợp Đầu cuối Tự động — *Hoàn thành*
- [x] Xây dựng kịch bản kiểm định tự động [verify_system.py](scripts/verify_system.py) xác thực đồng thời: (1) cấu trúc XML SDF và tài nguyên đồ họa, (2) chữ ký SHA-256 của toàn bộ mô hình SB3 & bộ chuẩn hóa `VecNormalize`, và (3) vòng lặp đóng trực tiếp với C++ NS-3 cho cả 5 chiến lược điều khiển.

---

## 3. Lộ Trình Nghiên Cứu & Mở Rộng Tiếp Theo (Giai Đoạn 6 – 8)

Để tiếp tục phát triển dự án thành các hướng nghiên cứu chuyên sâu hơn (phù hợp cho khóa luận tốt nghiệp hoặc bài báo khoa học mở rộng), lộ trình kỹ thuật tiếp theo gồm 3 giai đoạn:

### Giai đoạn 6: Bất định Vị trí GNSS & Quan sát Cục bộ (POMDP với `RecurrentPPO`)
- **Vấn đề thực tế:** Trong vùng sập đổ đô thị nặng, tín hiệu GPS trên thiết bị người dùng có thể bị sai số đa đường ($\pm 10\text{--}25\text{ m}$) hoặc một số thiết bị yếu pin chỉ phát được gói SOS Beacon tầm ngắn.
- **Giải pháp dự kiến:**
  1. Bổ sung mô hình nhiễu đo lường tọa độ $\tilde{\mathbf{p}}_j(t) = \mathbf{p}_j(t) + \boldsymbol{\epsilon}_j(t)$ và bán kính thu nhận kênh điều khiển $R_{\text{ctrl}}$ vào `EmergencyWirelessCore`.
  2. Tích hợp `RecurrentPPO` (sử dụng tầng nhớ `LSTM` từ `sb3-contrib`) kết hợp với `ASPORAttentionExtractor` để UAV ghi nhớ lịch sử phân bố người dùng khi bay tuần tra qua các vùng khuất sóng.
- **Tiêu chí nghiệm thu (DoD):** Giữ mức suy giảm tỷ lệ phục vụ $R_s$ dưới `5%` ngay cả khi nhiễu vị trí GPS có độ lệch chuẩn $\sigma_{\text{gps}} = 15\text{ m}$.

### Giai đoạn 7: Liên đoàn Đa UAV Hợp tác & Quản lý Nhiễu Đồng kênh (Multi-UAV MARL)
- **Vấn đề thực tế:** Khi mật độ nạn nhân tăng cao ($J \ge 80\text{--}150$) trên vùng thảm họa rộng, 1 UAV duy nhất bị giới hạn bởi công suất phát và bán kính phủ sóng `15 dB`.
- **Giải pháp dự kiến:**
  1. Mở rộng `uav_iot_ns3_server.cc` để tính toán **SINR (Signal-to-Interference-plus-Noise Ratio)** giữa $K \in \{2, 3\}$ trạm phát UAV dùng chung hoặc chia phân đoạn băng tần $10\text{ MHz}$.
  2. Huấn luyện theo mô hình **CTDE (*Centralized Training with Decentralized Execution* — MAPPO)** kèm điều kiện phạt tránh va chạm không gian 3D ($\|\mathbf{p}_{u_1} - \mathbf{p}_{u_2}\| \ge d_{\text{safe}}$).
- **Tiêu chí nghiệm thu (DoD):** Nâng tỷ lệ phục vụ ở kịch bản $J = 80$ User từ `51.1%` (1 UAV) lên `> 88%` (2 UAV hợp tác) mà không xảy ra xung đột quỹ đạo.

### Giai đoạn 8: Tối ưu hóa Ràng buộc Năng lượng Cứng & Tự động Quay về Nạp Pin (Safe/Constrained RL)
- **Vấn đề thực tế:** UAV cứu hộ thực tế cần đảm bảo dự trữ đủ năng lượng $E_{\text{return}}(\mathbf{p}_{\text{uav}})$ để quay về Helipad `(-65, -65)` hạ cánh an toàn trước khi cạn pin.
- **Giải pháp dự kiến:**
  1. Áp dụng nhân tử Lagrange tự thích nghi (**PPO-Lagrangian**) cho ràng buộc năng lượng $E(t) - P_{\text{prop}}(v(t))\Delta t \ge E_{\text{return}}(\mathbf{p}_{\text{uav}}(t))$.
  2. Tự động kích hoạt chuyển trạng thái nhiệm vụ sang quy trình quay về Helipad khi pin đạt ngưỡng dự phòng động.

---

## 4. Quy Trình Kiểm Tra Chất Lượng (QA Checklist)

Trước khi đóng gói báo cáo hoặc sau bất kỳ chỉnh sửa nào trên mã nguồn, thực hiện tuần tự 4 bước kiểm định chuẩn sau:

1. **Sinh lại địa hình 3D & kiểm tra nạp Gazebo Headless:**
   ```bash
   python3 ~/uav_relay_ros2_ns3/scripts/generate_realistic_map_assets.py
   GZ_SIM_RESOURCE_PATH=~/uav_relay_ros2_ns3/models gz sim -s -r --iterations 5 ~/uav_relay_ros2_ns3/worlds/uav_iot_relay_world.sdf
   ```
2. **Biên dịch lại C++ NS-3 Server (nếu thay đổi `ns3_sim/uav_iot_ns3_server.cc`):**
   ```bash
   ~/uav_relay_ros2_ns3/scripts/build_ns3_server.sh
   ```
3. **Chạy kiểm thử tích hợp tự động đầu cuối (SDF + SHA-256 + NS-3 Closed-Loop):**
   ```bash
   python3 ~/uav_relay_ros2_ns3/scripts/verify_system.py
   ```
4. **Đánh giá lại bộ chỉ số Benchmark & xuất biểu đồ khoa học (nếu huấn luyện lại SB3):**
   ```bash
   ~/uav_relay_ros2_ns3/scripts/eval_ppo.sh
   ```
