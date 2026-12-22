# Kiến trúc Multi-Fidelity / Split-UE cho 5G-LENA Co-Simulation (WIC-2026)

Tài liệu này mô tả thiết kế và kết quả đo hiệu năng kiến trúc **Multi-Fidelity / Split-UE** được triển khai trong [uav_iot_5glena_server.cc](ns3_sim/uav_iot_5glena_server.cc) trên nền **5G-LENA (`cttc-lena/nr` v5.3)** và `ns-3-dev` (`optimized -O3`, Eigen3), giúp chạy song song full-stack 3GPP NR tới **80 user** ở tốc độ **`~24–25 Hz` (chế độ SISO)** và **`~92 ms/bước` (`~104.5 ms` song song 2 Worker ở cấu hình Massive MIMO `2×4×2` 16e/4p)**, nằm gọn trong chu kỳ `150 ms` của vòng đồng mô phỏng **Gazebo + ROS 2 + AI SPOR**.

---

## 1. Cài đặt & Kiểm tra Gốc `5G-LENA` (Bước 0)
- **Mã nguồn `nr`:** `/home/doantuyen/ns-3-dev/contrib/nr` (`cttc-lena/nr`, nhánh `5g-lena-v5.3.y`, tag `v5.3`, commit `54a4bfa`).
- **Biên dịch tối ưu (`-O3`, tắt debug/assert):**
  ```bash
  cd /home/doantuyen/ns-3-dev
  ./ns3 configure --build-profile=optimized \
    --enable-modules=nr,core,network,mobility,propagation,spectrum,antenna,buildings,internet,applications,point-to-point,flow-monitor,stats,config-store,lte,tap-bridge
  ./ns3 build -j8
  ```
- **Thư viện liên kết:** `/home/doantuyen/ns-3-dev/build/lib/libns3-dev-nr-optimized.so` (`15 MB`, có `Eigen3`).

---

## 2. Phân tích Nghẽn Cổ Chai & Kiến trúc Multi-Fidelity Split-UE

### Vì sao mô hình nguyên khối (Monolithic) chậm ở 60–80 UE?
Khi gắn toàn bộ `60–80` thực thể `NrUeNetDevice` full-stack vào một cell 5G-LENA duy nhất trên luồng sự kiện đơn nhân của NS-3:
- Mỗi khe thời gian (`1 ms` ở $\mu=0$, `0.5 ms` ở $\mu=1$), gNB MAC Scheduler (`NrMacSchedulerOfdmaPF`) phải sắp xếp, tính toán PRB/TBS/HARQ và cập nhật ma trận kênh đa đường 3GPP TR 38.901 cho tất cả `N` UE đồng thời.
- Thời gian mô phỏng tăng phi tuyến theo `N`: ở `J = 60`, mỗi cửa sổ `20 ms` tốn **`740.1 ms`** (`p95 = 1037.3 ms`, `1.4 Hz`); ở `J = 80`, khởi động warm-up tốn **`2.27 s`** và mỗi bước tốn **`489.2 ms`** (`p95 = 733.2 ms`, `2.0 Hz`).

### Thiết kế Split-UE (`--fg-users=8 --max-users=80`)
Thay vì đưa cả `80` UE vào ngăn xếp MAC/PHY của 5G-LENA, hệ thống tách làm **2 tầng trung thực (Multi-Fidelity)**:

1. **Tầng Trọng tâm Full-Stack 3GPP (`K = fg_users = 8` UE mặc định, Massive MIMO `2×4×2` 16e/4p):**
   - Duy trì đúng `K` thực thể `NrUeNetDevice` pre-attached qua **5G-LENA v5.3** đầy đủ (`NrGnbPhy`/`NrUePhy`, `DirectPathBeamforming`, `NrCbTypeOneSp`, `NrPmSearchFast`, `Rank ≤ 2`, `ThreeGppUmaAvChannelConditionModel`, `NrMacSchedulerOfdmaPF`, HARQ, RLC, PDCP, `NrPointToPointEpcHelper`, UDP `SeqTsHeader`).
   - Áp dụng **Sticky FG với ngưỡng bàn giao theo khoảng cách (`kFgStickyMaxDistM = 1600 m`, `kFgHysteresisM = 350 m`)** trên bản đồ vùng lũ liên xã **`5 km × 5 km` (`1:25`)**: giữ nguyên slot FG của user đang hoạt động để không gây churn `RLC/CQI/RI`, tự động bàn giao khi UAV bay xa; khi đổi slot luôn cập nhật `g_slotResetSimTime[k]` để lọc bỏ gói UDP cũ còn kẹt trong hàng đợi RLC/HARQ và reset cache `SINR/CQI/RI`.
   - Xuất kèm `fg_slot`, `metric_source` (`5G_LENA_MEASURED` / `5G_LENA_WARMUP` / `BG_ANALYTICAL`), `req_step_id`, `fg_sticky_count`, `fg_reassign_count`, `fg_avg_snr_db`, `bg_avg_snr_db`, `coverage_radius_m`, `high_rate_radius_m`.
   - Tắt `EnableRlfDetection` (`false`) để tránh ngắt kết nối RRC vĩnh viễn khi chuyển pha tức thời từ `Xe trực tiếp` sang `UAV`.

2. **Tầng Nền Tổng hợp (`N_bg = J - K` UE nền, độ phức tạp $O(N_{\mathrm{bg}}) \approx 39\text{–}74\;\mu\text{s}$):**
   - Tính kênh truyền **`3GPP TR 36.777 Table B-1 (UMa-AV)`** cho UAV (`h > 30 m`) / **`3GPP TR 38.901 Table 7.4.2-1 (UMa-Terrestrial)`** cho Xe (`h ≤ 25 m`) kèm khoảng cách breakpoint $d_{\mathrm{BP}}$ và độ lợi tạo chùm **`16e/4p` (`9.03 dB`)** cho từng user nền (`ComputeUmaBgSnrDb`), xác định số user nền phủ được ($\Gamma_b \ge 5\text{ dB}$) và tải yêu cầu.
   - **Chiếm dụng PRB/RBG trực tiếp trong MAC Scheduler của 5G-LENA:**
     Tính hệ số chiếm dụng $\rho_{\mathrm{bg}} \in [0, 0.85]$ và số RBG bị tải nền chiếm $M_{\mathrm{occ}} = \min(\text{totalRbgs} - 2,\; \lfloor \rho_{\mathrm{bg}} \cdot \text{totalRbgs} \rfloor)$, trải đều thành mặt nạ `dlMask` rồi gọi API gốc **`NrMacSchedulerNs3::SetDlNotchedRbgMask(dlMask)`**. Nhờ đó, bộ lập lịch `NrMacSchedulerOfdmaPF` và `NrMacSchedulerHarqRr` của 5G-LENA thực sự bị thu hẹp băng thông khả dụng chỉ còn $\text{totalRbgs} - M_{\mathrm{occ}}$ RBG cho `K` UE trọng tâm. *(Luôn giữ lại $\ge 2$ RBG trống để không vi phạm `NS_ASSERT(!remainingRbgSet.empty())` của OFDMA scheduler).*
   - **Tiêm nhiễu nền Interference-over-Thermal (`IoT`) trực tiếp vào PHY 5G-LENA:**
     Tính mức tăng nền nhiễu:
     $$\Delta\text{NF}_{\mathrm{bg}} = 10\log_{10}\!\left(1 + \alpha_{\mathrm{iot}} \cdot \rho_{\mathrm{bg}} \cdot \frac{n_{\mathrm{bg,act}}}{20.0}\right)$$
     và cập nhật **`NrUePhy::SetNoiseFigure(baseUeNfDb + deltaNfDb)`**, tác động thẳng vào `NrSpectrumPhy::SetNoisePowerSpectralDensity` và `NrInterference` để làm thay đổi thực sự **SINR, CQI, MCS và BLER** của `K` UE trọng tâm.

---

## 3. Kết quả Đo Đạc Thực tế

### 3.1. Benchmark tăng tốc `Monolithic` vs. `Split-UE` (lịch sử SISO `--mimo=0`, `2 × 2 km`, `comparison_results/split_ue_benchmark.json`)

Chạy trên `uav_iot_5glena_server` (`scripts/benchmark_5glena_split_ue.py`, chế độ SISO `--mimo=0`, `20 MHz`, `3.5 GHz`, `UMa`, $\mu=0$, `106 RBG`, cửa sổ `20 ms`, biên dịch `optimized -O3`) để chứng minh hệ số tăng tốc kiến trúc `Split-UE` so với `Monolithic`:

| Kịch bản | Warm-up | Bước TB (`p95`) | Tần số tối đa | Tăng tốc bước | BG Model ($\mu\text{s}$) | RBG nền chiếm | IoT Nền | $R_s$ (%) | Tốc độ (Mbps) | Delay (ms) | PDR (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Monolithic J=30 (UAV)** | `0.39 s` | `209.5 ms` (`240.4`) | `4.8 Hz` | 1.00× | `57.0 µs` | `0 / 106` | `+0.00 dB` | `71.7%` | `23.86` | `17.43` | `55.4%` |
| **Split-UE J=30 (FG=8, BG=22)** | **`0.06 s`** | **`42.0 ms`** (`44.0`) | **`23.8 Hz`** | **4.98×** | `39.0 µs` | `36.8 / 106` | `+0.44 dB` | `79.4%` | `34.18` | `6.59` | `95.3%` |
| **Monolithic J=60 (UAV)** | `1.24 s` | `740.1 ms` (`1037.3`) | `1.4 Hz` | 1.00× | `192.8 µs` | `0 / 106` | `+0.00 dB` | `61.3%` | `20.52` | `54.99` | `27.7%` |
| **Split-UE J=60 (FG=8, BG=52)** | **`0.07 s`** | **`39.7 ms`** (`43.9`) | **`25.2 Hz`** | **18.65×** | `56.7 µs` | `73.4 / 106` | `+2.33 dB` | `64.1%` | `45.96` | `6.96` | `85.0%` |
| **Monolithic J=80 (UAV)** | `2.27 s` | `489.2 ms` (`733.2`) | `2.0 Hz` | 1.00× | `189.0 µs` | `0 / 106` | `+0.00 dB` | `23.0%` | `4.84` | `66.74` | `4.9%` |
| **Split-UE J=80 (FG=8, BG=72)** | **`0.06 s`** | **`40.8 ms`** (`47.3`) | **`24.5 Hz`** | **11.98×** | `74.3 µs` | `84.1 / 106` | `+2.93 dB` | `57.3%` | `48.91` | `11.24` | `95.0%` |
| **Split-UE J=80 (`Pi=0.2`)** | `0.06 s` | `46.5 ms` (`50.3`) | `21.5 Hz` | — | `60.1 µs` | `12.2 / 106` | `+0.05 dB` | `70.1%` | `18.76` | `11.33` | `88.2%` |
| **Split-UE J=80 (`Xe trực tiếp`)** | `0.06 s` | `21.1 ms` (`30.2`) | `47.4 Hz` | — | `60.2 µs` | `0.0 / 106` | `+0.00 dB` | `4.8%` | `1.26` | `103.83` | `14.7%` |

- Độ phức tạp mô phỏng đạt **$O(1)$ (~40 ms/bước, >24 Hz ở SISO)** bất kể tăng lên 60 hay 80 user, dư sức chạy **real-time** cùng Gazebo + ROS 2 (`6.7 Hz`) mà không cần bỏ nhịp.
- Khởi động giảm từ `2.27 s` xuống **`0.06 s`** (**nhanh hơn 36.63×**).
- Dữ liệu thô được lưu tại [split_ue_benchmark.json](comparison_results/split_ue_benchmark.json) và biểu đồ trực quan tại [split_ue_benchmark_chart.png](comparison_results/split_ue_benchmark_chart.png).

### 3.2. Hiệu năng bản hiện hành (`Massive MIMO 16e/4p`, `5 km × 5 km`, `2 Parallel Shadow Workers`)
- **Kiểm thử tích hợp (`scripts/verify_system.py`, `J = 60`):** `UAV + SPOR` đạt **`67.74 Mbps`**, `R_s = 96.9% (31/32)`, `MIMO = 2x4x2(16e/4p)x1x2x2`, `RI = 1.38/2`, `RBG = 88/106`, `IoT = +3.86 dB`, `Sticky = 7/8 Reassign = 0`, `SNR(FG=19.7 dB, BG=14.4 dB)`, `LoS = 74.9%`, `Delay = 6.83 ms`, `PDR = 83.8%`, `compute = 92.3 ms`.
- **Đối chứng song song 2 Worker:** `Wall = 104.5 ms` — `UAV` **`81.2%` (`55.81 Mbps`, `R_5dB = 2176 m`)** vs `Xe` **`9.4%` (`4.99 Mbps`, `R_5dB = 487 m`, `LoS = 1.3%`)**.
- **Benchmark đa tập (`comparison_results/comparison_summary.json`, 5 episodes × 3 mật độ `30/60/80`):** hoàn tất trong **`58.1 s`**.

---

## 4. Vì sao dùng 2 Parallel Shadow Workers thay vì chia 1 cell 20 MHz thành 4 tiến trình?
- **1 UAV-gNB `20 MHz` (`2×4×2` = 16 anten, 4 ports)** vẫn chỉ là **1 cell duy nhất** (chung dải tần, chung tổng công suất `4 W`, chung MAC scheduler và phối hợp pha tạo chùm sóng chung) — chia 4 tiến trình NS-3 độc lập cho 1 cell sẽ biến thành 4 trạm phát sai vật lý.
- Cách dùng đa tiến trình đúng vật lý (đã triển khai): **2 Parallel Shadow NS-3 Workers** (`:9998` cho `UAV SPOR` và `:9999` cho `Xe trực tiếp`, đồng bộ theo `req_step_id`) để đánh giá đối chứng tức thời trong **`104.5 ms`** (`verify_system.py`) và rút ngắn thời gian chạy `compare_vehicle_vs_uav.py` (`5 episodes × 3 mật độ = 58.1 s`).

## 5. Tùy chỉnh tham số
- Mặc định qua launch/worker: `LENA_FG_USERS=8`, `LENA_MIMO=1`, `LENA_GNB_ROWS=2`, `LENA_GNB_COLS=4` (16 anten), `LENA_SHADOW_ENABLED=1`, `LENA_SHADOW_PORT=9999`.
- Nếu muốn đối chứng ngược lại bản Monolithic hoặc SISO: truyền `--fg-users=80 --max-users=80` hoặc `--mimo=0` (hay đặt biến môi trường tương ứng).
