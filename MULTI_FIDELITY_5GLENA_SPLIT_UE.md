# Kiến trúc Multi-Fidelity / Split-UE cho 5G-LENA Co-Simulation (WIC-2026)

Tài liệu này mô tả thiết kế và kết quả đo hiệu năng kiến trúc **Multi-Fidelity / Split-UE** được triển khai trong [uav_iot_5glena_server.cc](file:///home/doantuyen/WIC-2026/ns3_sim/uav_iot_5glena_server.cc) trên nền **5G-LENA (`cttc-lena/nr` v5.3)** và `ns-3-dev` (`optimized -O3`, Eigen3), giúp chạy song song full-stack 3GPP NR ở tốc độ **~24–25 Hz** cho tới **80 user** mà không làm nghẽn vòng đồng mô phỏng **Gazebo + ROS 2 + AI SPOR**.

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

1. **Tầng Trọng tâm Full-Stack 3GPP (`K = fg_users = 8` UE mặc định):**
   - Duy trì đúng `K` thực thể `NrUeNetDevice` pre-attached qua **5G-LENA v5.3** đầy đủ (`NrGnbPhy`/`NrUePhy`, `NrChannelHelper` UMa ThreeGpp, `NrMacSchedulerOfdmaPF`, HARQ, RLC, PDCP, `NrPointToPointEpcHelper`, UDP `SeqTsHeader`).
   - Ở mỗi bước UDP từ ROS 2, chọn động `K` user trọng tâm đang có nhu cầu (`demand == 1`), ưu tiên **URLLC cứu hộ** trước rồi đến **eMBB** theo khoảng cách tới trạm phục vụ (`UAV-gNB` hoặc `Xe quân sự`), cập nhật tọa độ 3D và bật/tắt luồng dữ liệu tức thời (`OnDemandUdpSender::SetDemand`).
   - Tắt `EnableRlfDetection` (`false`) để tránh ngắt kết nối RRC vĩnh viễn khi chuyển pha tức thời từ `Xe trực tiếp` sang `UAV`.

2. **Tầng Nền Tổng hợp (`N_bg = J - K` UE nền, độ phức tạp $O(N_{\mathrm{bg}}) \approx 39\text{–}74\;\mu\text{s}$):**
   - Tính kênh truyền 3GPP TR 38.901 UMa + Al-Hourani Dense Urban cho từng user nền (`ComputeUmaBgSnrDb`), xác định số user nền phủ được ($\Gamma_b \ge 5\text{ dB}$) và tải yêu cầu.
   - **Chiếm dụng PRB/RBG trực tiếp trong MAC Scheduler của 5G-LENA:**
     Tính hệ số chiếm dụng $\rho_{\mathrm{bg}} \in [0, 0.85]$ và số RBG bị tải nền chiếm $M_{\mathrm{occ}} = \min(\text{totalRbgs} - 2,\; \lfloor \rho_{\mathrm{bg}} \cdot \text{totalRbgs} \rfloor)$, trải đều thành mặt nạ `dlMask` rồi gọi API gốc **`NrMacSchedulerNs3::SetDlNotchedRbgMask(dlMask)`**. Nhờ đó, bộ lập lịch `NrMacSchedulerOfdmaPF` và `NrMacSchedulerHarqRr` của 5G-LENA thực sự bị thu hẹp băng thông khả dụng chỉ còn $\text{totalRbgs} - M_{\mathrm{occ}}$ RBG cho `K` UE trọng tâm. *(Luôn giữ lại $\ge 2$ RBG trống để không vi phạm `NS_ASSERT(!remainingRbgSet.empty())` của OFDMA scheduler).*
   - **Tiêm nhiễu nền Interference-over-Thermal (`IoT`) trực tiếp vào PHY 5G-LENA:**
     Tính mức tăng nền nhiễu:
     $$\Delta\text{NF}_{\mathrm{bg}} = 10\log_{10}\!\left(1 + \alpha_{\mathrm{iot}} \cdot \rho_{\mathrm{bg}} \cdot \frac{n_{\mathrm{bg,act}}}{20.0}\right)$$
     và cập nhật **`NrUePhy::SetNoiseFigure(baseUeNfDb + deltaNfDb)`**, tác động thẳng vào `NrSpectrumPhy::SetNoisePowerSpectralDensity` và `NrInterference` để làm thay đổi thực sự **SINR, CQI, MCS và BLER** của `K` UE trọng tâm.

---

## 3. Kết quả Đo Đạc Thực tế (`scripts/benchmark_5glena_split_ue.py`)

Chạy trên `uav_iot_5glena_server` (`20 MHz`, `3.5 GHz`, `UMa`, $\mu=0$, `106 RBG`, cửa sổ `20 ms`, biên dịch `optimized -O3`):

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

- Độ phức tạp mô phỏng đạt **$O(1)$ (~40 ms/bước, >24 Hz)** bất kể tăng lên 60 hay 80 user, dư sức chạy **real-time** cùng Gazebo + ROS 2 (`6.7 Hz`) mà không cần bỏ nhịp.
- Khởi động giảm từ `2.27 s` xuống **`0.06 s`** (**nhanh hơn 36.63×**).
- Dữ liệu thô được lưu tại [split_ue_benchmark.json](file:///home/doantuyen/WIC-2026/comparison_results/split_ue_benchmark.json).

---

## 4. Tùy chỉnh tham số
- Mặc định qua launch/worker: `LENA_FG_USERS=8` (cờ `--fg-users=8 --max-users=80`).
- Nếu muốn đối chứng ngược lại bản Monolithic trên máy trạm mạnh hoặc khi benchmark offline: truyền `--fg-users=80 --max-users=80` (hoặc đặt biến môi trường `LENA_FG_USERS=80`).
