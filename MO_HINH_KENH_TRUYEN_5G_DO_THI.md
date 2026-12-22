# Ghi chú Kỹ thuật: Mô hình Kênh truyền 5G NR 3D (3GPP TR 36.777 UMa-AV + TR 38.901 UMa + Massive MIMO 16×4)

Tài liệu này mô tả chi tiết mô hình kênh truyền Air-to-Ground (A2G) và mặt đất **5G NR n78 (`3.5 GHz`, `20 MHz`)** đang chạy trong [uav_iot_5glena_server.cc](ns3_sim/uav_iot_5glena_server.cc) cho bối cảnh **khu dân cư thấp tầng ngập lụt miền Trung / ngoại ô**, phân biệt chính xác góc ngẩng 3D giữa **UAV-gNB (`50–100 m`)** và **Xe thông tin mặt đất (`25 m`)**.

---

## 1. Những điểm đã khắc phục so với mô hình cũ

| Thành phần suy hao | Mô hình cũ | Mô hình mới (**3GPP TR 36.777 UMa-AV / TR 38.901 UMa + Massive MIMO 16×4**) | Ý nghĩa vật lý |
|---|---|---|---|
| **Hệ số suy hao khoảng cách LoS ($\beta_{\mathrm{LoS}}$)** | `20.0` ($n = 2.0$) | **`22.0`** ($n = 2.2$) | Suy hao LoS trong đô thị thực tế theo 3GPP UMa |
| **Hệ số suy hao khoảng cách NLoS ($\beta_{\mathrm{NLoS}}$)** | `20.0` ($n = 2.0$, quá nhẹ) | **`39.08`** ($n \approx 3.91$) | Phản ánh nhiễu xạ & phản xạ đa đường qua nhà cửa, tán cây và công trình che chắn |
| **Hằng số suy hao gốc @ 3.5 GHz** | $\alpha_{\mathrm{LoS}}=44.32$, $\alpha_{\mathrm{NLoS}}=63.32$ | **$\alpha_{\mathrm{LoS}}=38.88$**, **$\alpha_{\mathrm{NLoS}}=24.42$** | Đúng công thức chuẩn 3GPP TR 38.901 UMa ($28+20\log_{10}f_c$ và $13.54+20\log_{10}f_c$) |
| **Tổn hao tán cây & vật cản ($L_{\mathrm{clutter}}$)** | `0.0 dB` (chưa có) | **`+4.0 dB`** trên nhánh NLoS | Mô phỏng suy hao qua tán cây và vật cản đô thị ở `3.5 GHz` |
| **Shadowing Log-Normal ($\sigma_{\mathrm{sh}}$)** | `2.0 dB` chung | **LoS: `4.0 dB` · NLoS: `6.0 dB`** | Tách riêng biến thiên che khuất cho LoS và NLoS theo 3GPP UMa |
| **Ăng-ten & Beamforming** | SISO `1×1` (`41.02 dBm` EIRP) | **Massive MIMO `2×4×2` (16e/4p) × `1×2×2` (4e/2p)** | Mảng PCB `~9×17 cm` gắn gọn trên UAV, `DirectPathBeamforming`, `Rank ≤ 2` (`+9.03 dB` array gain) |
| **Xác suất LoS Access** | Al-Hourani / TR 38.901 cố định | **`ThreeGppUmaAvChannelConditionModel`** | **UAV (`h > 30 m`):** TR 36.777 Table B-1 (`UMa-AV`) · **Xe (`h ≤ 25 m`):** TR 38.901 Table 7.4.2-1 (`UMa`) |
| **Suy hao đường truyền 2 đoạn** | 1 đoạn $\beta_{\mathrm{LoS}}=22$ | **3GPP Breakpoint $d_{\mathrm{BP}}$** | `UAV 75m`: $d_{\mathrm{BP}}\approx 1727\text{ m}$ · `Xe 25m`: $d_{\mathrm{BP}}\approx 560\text{ m}$ (nhánh NLoS `+4 dB` clutter) |
| **Xác suất LoS Backhaul (UAV $\leftrightarrow$ Xe)** | Al-Hourani đơn giản | **3GPP TR 36.777 UMa-AV** | Mô hình chuẩn cho UAV bay cao kết nối cột ăng-ten `25 m` (`40 MHz`, `Donor 10 W / 40 dBm`, ăng-ten định hướng `+24 dBi` phủ trọn vùng lũ `5×5 km`) |

---

## 2. Công thức Toán học Đầy đủ

Với tần số sóng mang $f_c = 3.5\text{ GHz}$, khoảng cách 3D giữa trạm phát (UAV-gNB hoặc cột ăng-ten Xe quân sự) và user $j$ là $d_{3\mathrm{D},j} = \sqrt{d_{h,j}^2 + \Delta h_j^2}$ (mét), góc ngẩng $\phi_j = \arcsin(\Delta h_j / d_{3\mathrm{D},j})$ (độ):

### 2.1. Xác suất đường truyền thẳng 3D (`ThreeGppUmaAvChannelConditionModel`)
Gắn trực tiếp vào `SpectrumChannel` của **5G-LENA** (cho tầng `FG`) và hàm `ComputeUmaBgSnrDb` (cho tầng `BG`):
- **UAV-gNB ($h_{\mathrm{BS}} > 30\text{ m}$) — 3GPP TR 36.777 Table B-1 (`UMa-AV`):** với $h_{\mathrm{eff}} = \mathrm{clamp}(h_{\mathrm{BS}}, 22.5, 100)$:
  $$d_1 = \max(460\log_{10} h_{\mathrm{eff}} - 700, 18), \quad p_1 = \max(100, 4300\log_{10} h_{\mathrm{eff}} - 3800)$$
  $$P_{\mathrm{LoS}}^{\mathrm{AV}}(d_{2\mathrm{D}}) = \begin{cases} 1, & d_{2\mathrm{D}} \le d_1 \\ \dfrac{d_1}{d_{2\mathrm{D}}} + \exp\!\left(-\dfrac{d_{2\mathrm{D}}}{p_1}\right)\left(1 - \dfrac{d_1}{d_{2\mathrm{D}}}\right), & d_{2\mathrm{D}} > d_1 \end{cases}$$
- **Xe mặt đất ($h_{\mathrm{BS}} \le 25\text{ m}$) — 3GPP TR 38.901 Table 7.4.2-1 (`UMa-Terrestrial`):** bị che chắn đô thị nên chỉ đạt LoS cao khi $d_{2\mathrm{D}}$ nhỏ ($\sim 2\text{–}3.6\%$ ở `500 m`).

*(Môi trường huấn luyện Python `ppo/uav_relay_env.py` đã được đồng bộ hoàn toàn sang đúng **`3GPP TR 36.777 Table B-1 UMa-AV`** + công thức breakpoint `3GPP` + độ lợi beamforming `16e/4p` trên vùng lũ **`5000 × 5000 m`**, và mô hình `SPOR` đã được huấn luyện lại `300.000` bước kèm cập nhật 5 mã băm `SHA-256` trong `ppo/models/ppo_model_meta.json`.)*

### 2.2. Suy hao đường truyền Breakpoint 3GPP TR 38.901 UMa + Clutter & Beamforming
Với $d_{\mathrm{BP}} = 4 (h_{\mathrm{BS}}-1)(h_{\mathrm{UT}}-1) f_c / c$, $\alpha_{\mathrm{LoS}} = 38.88$, $\alpha_{\mathrm{NLoS}} = 24.42$, $L_{\mathrm{clutter}} = 4.0\text{ dB}$:
- **Nhánh LoS:** $L^{\mathrm{LoS}} = \alpha_{\mathrm{LoS}} + 22\log_{10}(d_{3\mathrm{D}})$ khi $d_{2\mathrm{D}} \le d_{\mathrm{BP}}$, và $\alpha_{\mathrm{LoS}} + 40\log_{10}(d_{3\mathrm{D}}) - 9\log_{10}(d_{\mathrm{BP}}^2 + \Delta h^2)$ khi $d_{2\mathrm{D}} > d_{\mathrm{BP}}$.
- **Nhánh NLoS:** $L^{\mathrm{NLoS}} = \max(L^{\mathrm{LoS}},\; \alpha_{\mathrm{NLoS}} + 39.08\log_{10}(d_{3\mathrm{D}}) + L_{\mathrm{clutter}})$.
- **Suy hao trung bình & SNR (`16e/4p` gNB × `4e/2p` UE, $G_{\mathrm{BF}} = 9.03\text{ dB}$):**
  $$G_{\mathrm{BF,eff}} = P_{\mathrm{LoS}} G_{\mathrm{BF}} + (1 - P_{\mathrm{LoS}})(0.55\,G_{\mathrm{BF}}), \qquad \Gamma_j = (36.02 + G_{\mathrm{BF,eff}}) - L_j^{\mathrm{avg}} - N_0 B\,\text{NF}$$

### 2.3. Xác suất LoS Tuyến Backhaul 5G IAB (3GPP TR 36.777 Table B-1 UMa-AV)
Giữa **UAV-gNB** (độ cao $h_u \in [50, 100]\text{ m}$) và **cột ăng-ten rút trên Xe quân sự** ($h_{\mathrm{mast}} = 25\text{ m}$ tại $(600, 600\text{ m})$), với $h_{\mathrm{eff}} = \max(22.5, h_u)$:
$$d_1 = \max\big(460\log_{10}(h_{\mathrm{eff}}) - 700,\; 18\big), \qquad p_1 = \max\big(100,\; 4300\log_{10}(h_{\mathrm{eff}}) - 3800\big)$$
$$P_{\mathrm{BH}}^{\mathrm{LoS}} = \begin{cases} 1, & d_{2\mathrm{D}} \le d_1 \\ \dfrac{d_1}{d_{2\mathrm{D}}} + \exp\!\left(-\dfrac{d_{2\mathrm{D}}}{p_1}\right)\left(1 - \dfrac{d_1}{d_{2\mathrm{D}}}\right), & d_{2\mathrm{D}} > d_1 \end{cases}$$
Tuyến Backhaul dùng kênh `40 MHz` ($\sigma^2_{\mathrm{BH}} = -97.99\text{ dBm}$), công suất phát Donor $P_{\mathrm{BH}} = 40.0\text{ dBm}$ (`10 W`) và ăng-ten định hướng bám mục tiêu $G_{\mathrm{IAB}} = +24\text{ dBi}$, đạt dung lượng **`353–467 Mbps`** (`26.4–35.1 dB`) trên toàn vùng lũ `5 × 5 km`.

---

## 3. Số liệu Kiểm chứng Thực tế từ Server C++ NS-3

Đo trực tiếp theo mô hình kênh giải tích/tầng nền (`ComputeUmaBgSnrDb` trong `ns3_sim/uav_iot_5glena_server.cc`, đồng bộ 100% với `ppo/uav_relay_env.py`) ở chế độ tất định (`deterministic: true`). Song song đó, tầng trọng tâm `FG = 8` UE chạy full-stack **5G-LENA v5.3** qua `NrChannelHelper ("UMa", "Default", "ThreeGpp")`:

### 3.1. Bán kính vùng phủ thực (`3.5 GHz`, `20 MHz`, `4 W`, Massive MIMO `2×4×2` 16e/4p)
| Mô hình kênh | Bối cảnh triển khai | UAV (`75 m`) `R_5dB` | Xe mặt đất (`25 m`) `R_5dB` | LoS @ `500 m` (UAV / Xe) |
|---|---|---:|---:|---:|
| **`3GPP TR 36.777 UMa-AV`** *(chính)* | **Ngoại ô / vùng lũ lụt thấp tầng miền Trung (`1–2.5 km`)** | **`~1.8–2.23 km`** (`~2176 m` @ `75 m`) | **`~487 m`** | **`92.5%` / `3.6%`** |
| `ITU-R Suburban` *(đối chiếu)* | Đô thị vừa / KCN (`300–800 m`) | `~760 m` | `~526 m` | `47.8%` / `7.4%` |
| `ITU-R Urban` *(đối chiếu)* | Đô thị đông đúc (`300–800 m`) | `~527 m` | `~482 m` | `7.9%` / `3.3%` |

*(Vòng phủ `Phủ 5dB` và vòng lõi tốc độ cao `Lõi 15dB` được `uav_iot_5glena_server` tính bằng binary search 24 bước mỗi tick và gửi trực tiếp lên `web_dashboard/index.html`.)*

### 3.2. Kết quả kiểm thử & Đối chứng 4 bậc trên vùng lũ liên xã `5 km × 5 km` (`16e/4p` + `TR 36.777 UMa-AV`)
- **Kiểm thử tích hợp khép kín (`scripts/verify_system.py`, `J = 60`):**
  - **UAV-gNB + `SPOR`**: `67.74 Mbps` · **`R_s = 96.9% (31/32)`** · `MIMO = 2x4x2(16e/4p)x1x2x2`, `RI = 1.38/2`, `SNR(FG=19.7 dB, BG=14.4 dB)`, `LoS = 74.9%`, `Delay = 6.83 ms`, `PDR = 83.8%`, `Sticky = 7/8 Reassign = 0`, `compute = 92.3 ms`.
  - **Đối chứng song song 2 Worker (`Wall = 104.5 ms`)**: UAV **`81.2%` (`55.81 Mbps`, `R_5dB = 2176 m`)** vs Xe **`9.4%` (`4.99 Mbps`, `R_5dB = 487 m`, `LoS = 1.3%`)**.
- **Chứng minh vai trò AI `SPOR` (pha xác lập `t ≥ 25`, 5 tập × `J = 60`, `P_i = 0.5`):**
  - `VEH_direct (25 m)`: `R_s = 0.43%` · `0.49 Mbps` · `SNR 0.9 dB` · `Dist 3036.0 m` · `Delay 43.02 ms`
  - `FP_helipad (875, 875)`: `R_s = 35.62%` · `35.16 Mbps` · `SNR 13.3 dB` · `Dist 2689.4 m` · `Delay 25.30 ms`
  - `FP_center (2500, 2500)`: `R_s = 81.62%` · `70.10 Mbps` · `SNR 17.2 dB` · `Dist 1449.8 m` · `Delay 9.35 ms`
  - **`SPOR (AI bay bám cụm)`**: **`R_s = 84.22%`** · **`79.92 Mbps`** (`+14.0%` vs `FP_center`) · **`SNR 22.0 dB`** · **`Dist 1355.3 m`** · **`Delay 8.68 ms`**
- **Benchmark đa tập 5 episodes/mức (`comparison_results/comparison_summary.csv`, `P_i = 0.5`, `58.1 s`):**
  - `J = 30`: Xe `0.34%` (`0.21 Mbps`) vs UAV+SPOR **`72.27%`** (`37.62 Mbps`, `7.05 ms`, IAB `463.20 Mbps / 34.84 dB`).
  - `J = 60`: Xe `0.25%` (`0.18 Mbps`) vs UAV+SPOR **`80.95%`** (`77.67 Mbps`, `8.50 ms`, IAB `466.78 Mbps / 35.11 dB`).
  - `J = 80`: Xe `0.04%` (`0.05 Mbps`) vs UAV+SPOR **`73.83%`** (`69.25 Mbps`, `14.01 ms`, IAB `352.67 Mbps / 26.40 dB`).

---

## 4. Danh sách File đã Đồng bộ

- `ns3_sim/uav_iot_5glena_server.cc` (Massive MIMO `2×4×2` 16e/4p + `ThreeGppUmaAvChannelConditionModel` + Sticky FG `1600 m / +350 m` + vùng phủ thực `R_5dB`/`R_15dB` + IAB `10 W / +24 dBi`)
- `models/x500_base/model.sdf` & `scripts/generate_realistic_map_assets.py` (UAV gắn mảng phẳng 16 anten + bản đồ ngập lụt nhà thấp tầng `2.8–8.4 m` tỷ lệ `1:25` ↔ `5 × 5 km`)
- `ppo/uav_relay_env.py` & `ppo/models/ppo_model_meta.json` (đồng bộ `5 × 5 km` + `TR 36.777 UMa-AV` + `16e/4p`, tái huấn luyện `SPOR` `300.000` steps & cập nhật 5 mã `SHA-256`)
- `ros2_ws/src/uav_iot_relay/` & `scripts/compare_vehicle_vs_uav.py` (2 Parallel Shadow NS-3 Workers `:9998` & `:9999`, `req_step_id`, đối chứng song song)
- `web_dashboard/index.html` (vòng phủ `Phủ 5dB` / `Lõi 15dB` động, panel Massive MIMO & Shadow NS-3 #2, nút tải CSV Live & Đa Tập)
- `README.md` (Bảng tham số kỹ thuật 5G NR & hướng dẫn cài đặt chi tiết)
