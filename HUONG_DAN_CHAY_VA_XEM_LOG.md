# Hướng Dẫn Chạy Hệ Thống, Đổi Thuật Toán SB3 & Xem Log Chi Tiết

## 1. Khởi Chạy & Dừng Toàn Bộ Hệ Thống Đồng Mô Phỏng

### 1.1. Bật toàn bộ hệ thống (Gazebo 3D + ROS 2 + NS-3 + SB3 + Web Dashboard)
```bash
~/uav_relay_ros2_ns3/scripts/start_live.sh
```
Hệ thống tự động khởi chạy:
1. **Cửa sổ 3D Gazebo Sim 8**: Bản đồ đô thị cứu hộ sau thảm họa `200m × 200m` (tương ứng vùng mạng `2000m × 2000m`), 1 Drone `x500` (`uav_1`) đỗ tại Helipad Sở Chỉ Huy `(-65, -65)` $\leftrightarrow$ `(350, 350)`.
2. **Server C++ NS-3 (`uav_iot_ns3_server`)**: Lắng nghe cổng UDP `9999`, tính kênh A2G LoS/NLoS và tốc độ OFDMA `10 MHz` cho 30 User di động.
3. **Các Node ROS 2**: `iot_network_node` (Maxwell–Boltzmann + Poisson), `uav_fleet_controller`, `ppo_policy_node`, `ns3_co_sim_bridge`, `live_dashboard_node`.
4. **Giao diện Web Dashboard**: Truy cập **`http://localhost:8080`**.

### 1.2. Dừng toàn bộ hệ thống
```bash
~/uav_relay_ros2_ns3/scripts/stop_live.sh
```

---

## 2. Điều Khiển & Đối Chứng Trực Tiếp Trên Web Dashboard (`http://localhost:8080`)

- **Chế độ bay cơ bản**: `🛫 Cất cánh`, `🔄 Tuần tra`, `⏸ Đứng yên`, `🛬 Hạ cánh`, hoặc **Click chuột bất kỳ lên bản đồ** để điều khiển UAV bay tới điểm đó.
- **Chuyển đổi trực tiếp 5 thuật toán tối ưu mạng không dây (SB3)**:
  - **`🚀 ASPOR (Đề xuất)`**: Attention SFE-PPO + phân bổ OFDMA định hướng kênh.
  - **`📘 SPOR (Baseline)`**: Thuật toán SFE-PPO `256×256` + SGDR của bài báo `drones-10-00233.pdf`.
  - **`🤖 PPO Chuẩn`**: SB3 PPO không có khối SFE.
  - **`⚡ DDPG`**: SB3 Off-Policy DDPG.
  - **`📍 Fixed-Pos (FP)`**: Giữ cố định tại Helipad `(350, 350, 75m)`.
- **Thay đổi kịch bản động ngay khi đang chạy** (thanh công cụ dưới bản đồ):
  - Đổi **Số User ($J$)**: `20`, `30`, `40`, `60`, `80`.
  - Đổi **Xác suất nhu cầu dịch vụ Poisson ($P_i$)**: `0.2`, `0.4`, `0.5`, `0.6`, `0.8`.
  - Bật / tắt **Di động Maxwell–Boltzmann**.

---

## 3. Lệnh Kiểm Thử Tự Động, Huấn Luyện Lại & Xem Log

- **Kiểm thử tích hợp đầu cuối (SDF + SHA-256 + C++ NS-3 UDP vòng kín):**
  ```bash
  python3 ~/uav_relay_ros2_ns3/scripts/verify_system.py
  ```
- **Xem trực tiếp log mạng OFDMA của NS-3:**
  ```bash
  ~/uav_relay_ros2_ns3/scripts/watch_ns3_log.sh
  ```
- **Huấn luyện lại toàn bộ bộ mô hình SB3 (`300.000` bước = `3.000` episodes mỗi thuật toán) & vẽ biểu đồ:**
  ```bash
  ~/uav_relay_ros2_ns3/scripts/train_ppo.sh 300000
  ```
- **Chỉ chạy đánh giá & xuất lại biểu đồ từ checkpoint đã lưu:**
  ```bash
  ~/uav_relay_ros2_ns3/scripts/eval_ppo.sh
  ```
