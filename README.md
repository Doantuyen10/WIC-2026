# WIC-2026: UAV-gNB 5G NR Emergency Communication Network (Gazebo + ROS 2 + NS-3 + SPOR)

Hệ thống tối ưu hóa quỹ đạo bay 3D và phân bổ tài nguyên vô tuyến **5G NR** cho trạm phát sóng bay không người lái (**UAV-gNB**) phục vụ mạng truyền thông khẩn cấp sau thảm họa, tích hợp nền tảng đồng mô phỏng vòng kín thời gian thực **Gazebo Sim 8 + ROS 2 Humble + C++ NS-3 + Stable-Baselines3 (`SPOR`) + Web Live Dashboard**.

---

## 1. Tổng quan kiến trúc hệ thống

Khi hạ tầng viễn thông mặt đất bị phá hủy do thiên tai, UAV-gNB mang bộ thu phát **5G NR (3GPP n78, 3.5 GHz, 20 MHz)** được điều động từ bãi đáp khẩn cấp (`Helipad: (350, 350, 75 m)`) để phục vụ các người dùng di động trên mặt đất trong vùng thảm họa `2000 m × 2000 m`.

Hệ thống gồm 4 lớp đồng mô phỏng vòng kín:
1. **Mô phỏng vật lý 3D (Gazebo Sim 8 + `worlds/`)**: Mô phỏng động lực học UAV quadrotor 3D và bản đồ đô thị thảm họa tỷ lệ `1:10` (`[-100, 100]² m`).
2. **Điều phối phân tán (ROS 2 Humble — `ros2_ws/`)**:
   - `uav_fleet_controller.py`: Bộ điều khiển bám quỹ đạo `20 Hz` với động học quán tính và chuyển đổi chế độ bay.
   - `ppo_policy_node.py`: Node suy luận chính sách DRL (`2 Hz`) với kiểm tra toàn vẹn `SHA-256` (`PPOFleetBridge`).
   - `ns3_co_sim_bridge.py`: Cầu nối UDP giao tiếp thời gian thực với máy chủ vô tuyến C++ NS-3.
   - `live_dashboard_node.py`: Máy chủ Web Dashboard theo dõi & điều khiển trực tiếp.
3. **Mô phỏng kênh truyền 5G NR (C++ NS-3 — `ns3_sim/`)**: `uav_iot_ns3_server.cc` cài đặt mô hình suy hao xác suất LoS/NLoS Air-to-Ground 5G NR n78 (`AlHouraniEmergencyLossModel`) qua UDP socket.
4. **Tác tử Học tăng cường sâu (Stable-Baselines3 — `ppo/`)**:
   - **SPOR (Thuật toán chính)**: Shared Feature Extraction PPO (`256 → 256` ReLU SFE trunk dùng chung giữa Actor và Critic) kết hợp lịch học **SGDR** (*Cosine Annealing with Warm Restarts*).
   - **Các thuật toán đối chứng**: **PPO** chuẩn (MLP tách rời, không SFE), **DDPG** (Off-policy) và **FP** (Fixed-Position tại Helipad).

---

## 2. Tham số mô hình 5G NR & Môi trường

| Tham số | Ký hiệu | Giá trị |
|---|---|---|
| Vùng hoạt động 3D | $\Omega$ | `2000 × 2000 m`, độ cao UAV $h \in [50, 100]\text{ m}$ |
| Vận tốc tối đa & bước thời gian | $v_{\max}, \Delta t$ | `15 m/s`, `2.0 s` (`100 slots/episode = 200 s`) |
| Số người dùng & vận tốc RMS | $J, v_{\mathrm{rms}}$ | `30` (mở rộng `20–80`), `2.2 m/s` (Maxwell–Boltzmann) |
| Nhu cầu dịch vụ Poisson | $P_i, [T_{\min}, T_{\max}]$ | `0.5` (`0.2–0.8`), $\mathcal{U}\{2, 6\}$ slots |
| Chuẩn & băng tần 5G NR | Band, $B$ | **3GPP 5G NR n78** (`3.5 GHz`), `20 MHz` |
| Công suất phát & nhiễu nền | $P_t, \sigma^2$ | `4.0 W` (`36.02 dBm`), `-101 dBm` |
| Ngưỡng SNR giải mã | $\delta$ | `15 dB` |
| Tham số kênh A2G (3.5 GHz) | $\alpha_{\mathrm{LoS}}, \alpha_{\mathrm{NLoS}}, \sigma_{\mathrm{sh}}$ | `44.32 dB`, `63.32 dB`, `1.0 dB` ($\eta=9.61, \varsigma=0.16$) |
| Trọng số hàm thưởng | $k_1, k_2, k_3$ | `0.40` (tốc độ), `0.40` (tỷ lệ phục vụ), `0.20` (khoảng cách) |

---

## 3. Kết quả đánh giá thực nghiệm (5G NR)

### Đánh giá chuẩn 30 tập độc lập (`J = 30, P_i = 0.5`)

| Thuật toán | Step Reward | Tốc độ tổng (Mbps) | Tỷ lệ phục vụ $R_s$ (%) | Khoảng cách TB $\bar{d}$ (m) | Hiệu suất NL (Mbit/J) |
|---|---:|---:|---:|---:|---:|
| **FP (Fixed-Pos)** | `0.3129 ± 0.0698` | `40.24 ± 10.95` | `39.26 ± 8.51%` | `1071.0 ± 101.1` | `0.2388 ± 0.0650` |
| **DDPG** | `0.5546 ± 0.0687` | `152.13 ± 16.41` | `37.55 ± 7.69%` | `1077.3 ± 103.0` | `0.9037 ± 0.0974` |
| **PPO (No SFE)** | `0.5885 ± 0.0503` | `148.04 ± 13.56` | `40.04 ± 5.36%` | `811.9 ± 89.2` | `1.0415 ± 0.0967` |
| **SPOR (Chính)** | **`0.6925 ± 0.0435`** | `147.30 ± 7.31` | **`64.94 ± 7.46%`** | **`764.7 ± 59.2`** | `0.9989 ± 0.0499` |

- **SPOR** tăng **+62.19%** tỷ lệ phục vụ $R_s$ so với PPO chuẩn và **+72.94%** so với DDPG, đồng thời giảm **29.02%** khoảng cách phục vụ trung bình so với DDPG.
- Trong đồng mô phỏng vòng kín C++ NS-3 (`200 s`), **SPOR** đạt tốc độ steady-state **157.40 Mbps**, tỷ lệ phục vụ **82.85%**, độ trễ suy luận CPU **0.39 ms** (`ns-3` UDP RTT **0.25 ms**) và sai số bám quỹ đạo **1.46 m**.

---

## 4. Cấu trúc thư mục

```text
WIC-2026/
├── ns3_sim/            # Mã nguồn & binary máy chủ kênh truyền 5G NR C++ NS-3
├── ppo/                # Môi trường Gymnasium, kiến trúc SPOR, huấn luyện, đánh giá & model đã lưu
├── ppo_retrain_new/    # Kết quả huấn luyện lại độc lập để đối chiếu
├── ros2_ws/            # Workspace ROS 2 (uav_iot_relay: controller, policy node, NS-3 bridge, launch)
├── scripts/            # Các script build NS-3, kiểm thử hệ thống, huấn luyện & khởi chạy live
├── web_dashboard/      # Giao diện Web Live Dashboard theo dõi & chuyển đổi thuật toán trực tiếp
├── worlds/             # Bản đồ 3D Gazebo Sim 8 (khu đô thị thảm họa)
├── models/             # Mô hình 3D UAV & vật thể Gazebo
└── documents/          # Tài liệu tham khảo kỹ thuật
```

---

## 5. Hướng dẫn cài đặt và chạy nhanh

### Bước 1: Biên dịch máy chủ 5G NR NS-3
```bash
bash scripts/build_ns3_server.sh
```

### Bước 2: Kiểm tra toàn vẹn hệ thống (Gazebo SDF + SHA-256 Model + C++ NS-3)
```bash
python3 scripts/verify_system.py
```

### Bước 3: Chạy đánh giá lại mô hình & xuất kết quả CSV
```bash
python3 ppo/evaluate_ppo.py
python3 scripts/export_all_csv.py
```

### Bước 4: Huấn luyện lại bộ mô hình DRL (`SPOR`, `PPO`, `DDPG`) *(tùy chọn)*
```bash
bash scripts/train_ppo.sh
```

### Bước 5: Khởi chạy đồng mô phỏng trực tiếp & Web Dashboard
```bash
bash scripts/start_live.sh
```
Sau khi khởi chạy, mở trình duyệt tại địa chỉ Web Dashboard để quan sát bản đồ 3D, thông số 5G NR theo thời gian thực và chuyển đổi nóng giữa các chế độ `SPOR`, `PPO`, `DDPG`, `FP`.
