# Ghi chú Kỹ thuật: Mô hình Tổn hao Kênh truyền 5G NR trong Đô thị (3GPP TR 38.901 UMa + Foliage/Clutter)

Tài liệu này ghi lại chi tiết các nâng cấp đã bổ sung vào mô hình kênh truyền Air-to-Ground (A2G) 5G NR n78 (`3.5 GHz`, `20 MHz`) cho dự án **WIC-2026** (đồng bộ giữa C++ NS-3, môi trường Python/DRL và Web Dashboard) nhằm phản ánh chính xác suy hao trong môi trường thành phố dày đặc nhà cao tầng và cây xanh.

---

## 1. Những điểm đã khắc phục so với mô hình cũ

| Thành phần suy hao | Mô hình cũ | Mô hình mới (**3GPP TR 38.901 UMa + Đô thị**) | Ý nghĩa vật lý |
|---|---|---|---|
| **Hệ số suy hao khoảng cách LoS ($\beta_{\mathrm{LoS}}$)** | `20.0` ($n = 2.0$) | **`22.0`** ($n = 2.2$) | Suy hao LoS trong đô thị thực tế theo 3GPP UMa |
| **Hệ số suy hao khoảng cách NLoS ($\beta_{\mathrm{NLoS}}$)** | `20.0` ($n = 2.0$, quá nhẹ) | **`39.08`** ($n \approx 3.91$) | Phản ánh nhiễu xạ & phản xạ đa đường qua các khối nhà cao tầng |
| **Hằng số suy hao gốc @ 3.5 GHz** | $\alpha_{\mathrm{LoS}}=44.32$, $\alpha_{\mathrm{NLoS}}=63.32$ | **$\alpha_{\mathrm{LoS}}=38.88$**, **$\alpha_{\mathrm{NLoS}}=24.42$** | Đúng công thức chuẩn 3GPP TR 38.901 UMa ($28+20\log_{10}f_c$ và $13.54+20\log_{10}f_c$) |
| **Tổn hao tán cây & vật cản ($L_{\mathrm{clutter}}$)** | `0.0 dB` (chưa có) | **`+4.0 dB`** trên nhánh NLoS | Mô phỏng suy hao qua tán cây và vật cản đô thị ở `3.5 GHz` |
| **Shadowing Log-Normal ($\sigma_{\mathrm{sh}}$)** | `2.0 dB` chung | **LoS: `4.0 dB` · NLoS: `6.0 dB`** | Tách riêng biến thiên che khuất cho LoS và NLoS theo 3GPP UMa |
| **Độ lợi anten UAV-gNB ($G_{\mathrm{ant}}$)** | `0.0 dBi` | **`+5.0 dBi`** (`EIRP = 41.02 dBm`) | Anten patch/sector 5G NR gắn dưới bụng UAV (`Pt = 4.0 W`) |
| **Ngưỡng giải mã 5G NR ($\delta$)** | `15.0 dB` | **`5.0 dB`** | Chuẩn 3GPP TS 38.214 cho điều chế QPSK (`CQI ≥ 4`) |
| **Xác suất LoS Backhaul (UAV $\leftrightarrow$ Xe)** | Al-Hourani đơn giản | **3GPP TR 36.777 UMa-AV** | Mô hình chuẩn cho UAV bay cao kết nối cột ăng-ten `25 m` |

---

## 2. Công thức Toán học Đầy đủ

Với tần số sóng mang $f_c = 3.5\text{ GHz}$, khoảng cách 3D giữa trạm phát (UAV-gNB hoặc cột ăng-ten Xe quân sự) và user $j$ là $d_{3\mathrm{D},j} = \sqrt{d_{h,j}^2 + \Delta h_j^2}$ (mét), góc ngẩng $\phi_j = \arcsin(\Delta h_j / d_{3\mathrm{D},j})$ (độ):

### 2.1. Xác suất đường truyền thẳng (Dense Urban Al-Hourani)
$$P_j^{\mathrm{LoS}} = \frac{1}{1 + \eta \exp\big(-\varsigma(\phi_j - \eta)\big)}, \qquad P_j^{\mathrm{NLoS}} = 1 - P_j^{\mathrm{LoS}}$$
với hằng số đô thị dày đặc & cây xanh: $\eta = 12.08,\; \varsigma = 0.11$.

### 2.2. Suy hao đường truyền 3GPP TR 38.901 UMa + Clutter & Shadowing
- **Nhánh LoS:**
  $$L_j^{\mathrm{LoS}} = 28.0 + 20\log_{10}(f_c) + 22.0\log_{10}(d_{3\mathrm{D},j}) + G_{\mathrm{LoS}} = 38.88 + 22.0\log_{10}(d_{3\mathrm{D},j}) + G_{\mathrm{LoS}}$$
  với $G_{\mathrm{LoS}} \sim \mathcal{N}(0,\; 4.0^2)\text{ dB}$.
- **Nhánh NLoS (kèm tổn hao tán cây/vật cản $L_{\mathrm{clutter}} = 4.0\text{ dB}$):**
  $$L_j^{\mathrm{NLoS,mean}} = \max\!\Big(L_j^{\mathrm{LoS,mean}},\;\; 13.54 + 20\log_{10}(f_c) + 39.08\log_{10}(d_{3\mathrm{D},j}) + L_{\mathrm{clutter}}\Big)$$
  $$L_j^{\mathrm{NLoS}} = L_j^{\mathrm{NLoS,mean}} + G_{\mathrm{NLoS}}$$
  với $24.42 = 13.54 + 20\log_{10}(3.5)$ và $G_{\mathrm{NLoS}} \sim \mathcal{N}(0,\; 6.0^2)\text{ dB}$.
- **Suy hao kỳ vọng & SNR thu:**
  $$L_j^{\mathrm{avg}} = P_j^{\mathrm{LoS}}\, L_j^{\mathrm{LoS}} + P_j^{\mathrm{NLoS}}\, L_j^{\mathrm{NLoS}}$$
  $$\Gamma_j\text{ (dB)} = \underbrace{(P_{t,\mathrm{dBm}} + G_{\mathrm{ant}})}_{41.02\text{ dBm EIRP}} - L_j^{\mathrm{avg}} - \underbrace{\sigma^2_{-101\text{ dBm}}}_{\text{Nhiễu nền } 20\text{ MHz}}$$

### 2.3. Xác suất LoS Tuyến Backhaul 5G IAB (3GPP TR 36.777 Table B-1 UMa-AV)
Giữa **UAV-gNB** (độ cao $h_u \in [50, 100]\text{ m}$) và **cột ăng-ten rút trên Xe quân sự** ($h_{\mathrm{mast}} = 25\text{ m}$ tại $(240, 240)$), với $h_{\mathrm{eff}} = \max(22.5, h_u)$:
$$d_1 = \max\big(460\log_{10}(h_{\mathrm{eff}}) - 700,\; 18\big), \qquad p_1 = \max\big(100,\; 4300\log_{10}(h_{\mathrm{eff}}) - 3800\big)$$
$$P_{\mathrm{BH}}^{\mathrm{LoS}} = \begin{cases} 1, & d_{2\mathrm{D}} \le d_1 \\ \dfrac{d_1}{d_{2\mathrm{D}}} + \exp\!\left(-\dfrac{d_{2\mathrm{D}}}{p_1}\right)\left(1 - \dfrac{d_1}{d_{2\mathrm{D}}}\right), & d_{2\mathrm{D}} > d_1 \end{cases}$$
Tuyến Backhaul dùng kênh `40 MHz` ($\sigma^2_{\mathrm{BH}} = -97.99\text{ dBm}$) với độ lợi MIMO beamforming $G_{\mathrm{IAB}} = 12\text{ dBi}$.

---

## 3. Số liệu Kiểm chứng Thực tế từ Server C++ NS-3

Đo trực tiếp qua gói UDP tới `uav_iot_ns3_server` ở chế độ tất định (`deterministic: true`):

### 3.1. Quỹ đường truyền (Link Budget) theo khoảng cách ngang
| Khoảng cách ngang | UAV-gNB `(1000, 1000, 95m)` | Xe phát trực tiếp `(240, 240, 25m)` | Vùng phủ `SNR ≥ 5 dB` |
|---:|---|---|---|
| **100 m** | $P_{\mathrm{LoS}}=72.5\%$ · **SNR `+48.89 dB`** · `CQI 15 (256QAM)` | $P_{\mathrm{LoS}}=9.3\%$ · **SNR `+37.15 dB`** · `CQI 15 (256QAM)` | Đạt |
| **300 m** | $P_{\mathrm{LoS}}=13.2\%$ · **SNR `+20.22 dB`** · `CQI 11 (64QAM)` | $P_{\mathrm{LoS}}=3.6\%$ · **SNR `+17.87 dB`** · `CQI 10 (64QAM)` | Đạt |
| **500 m** | $P_{\mathrm{LoS}}=6.7\%$ · **SNR `+10.21 dB`** · `CQI 7 (16QAM)` | $P_{\mathrm{LoS}}=2.9\%$ · **SNR `+9.14 dB`** · `CQI 7 (16QAM)` | Đạt |
| **700 m** | $P_{\mathrm{LoS}}=4.9\%$ · **SNR `+4.12 dB`** · `CQI 5 (QPSK)` | $P_{\mathrm{LoS}}=2.7\%$ · **SNR `+3.42 dB`** · `CQI 3 (QPSK)` | Ngoài vùng |
| **900 m** | $P_{\mathrm{LoS}}=4.1\%$ · **SNR `-0.31 dB`** · `CQI 1 (QPSK)` | $P_{\mathrm{LoS}}=2.5\%$ · **SNR `-0.84 dB`** · `CQI 1 (QPSK)` | Ngoài vùng |

- **Backhaul 5G IAB** từ UAV `(1000, 1000, 95 m)` về Xe quân sự `(240, 240, 25 m)` (`d3D = 1077.1 m`):
  $P_{\mathrm{BH}}^{\mathrm{LoS}} = \mathbf{83.6\%}$, **SNR = `+33.63 dB`**, **`CQI 15 (MCS 27, 256QAM)`**, dung lượng **`446.85 Mbps` (`CONNECTED`)**.

### 3.2. Kết quả kiểm thử hệ thống đầu-cuối (`scripts/verify_system.py`)
- **UAV-gNB + `SPOR`**: `101.94 Mbps` · **`ServiceRatio = 58.3% (14/24)`**
- **Xe phát trực tiếp (`vehicle_direct`)**: `133.36 Mbps` · **`ServiceRatio = 16.7% (4/24)`**
  *(UAV bay vào tâm vùng thảm họa phục vụ được số nạn nhân gấp **3.5 lần** so với chỉ phát cố định từ xe ở góc bản đồ dưới điều kiện suy hao thành phố 3GPP UMa).*

---

## 4. Danh sách File đã Đồng bộ (trong `WIC-2026` & `WIC-2026-local`)

- `ns3_sim/uav_iot_ns3_server.cc` (và binary `ns3_sim/uav_iot_ns3_server` đã biên dịch lại)
- `ppo/uav_relay_env.py` (Python twin khớp 100% hằng số và công thức C++ NS-3)
- `ppo/models/ppo_model_meta.json` (đã cập nhật lại `env_sha256`)
- `web_dashboard/index.html` (hiển thị `ngưỡng ≥ 5 dB · 3GPP UMa` và bán kính vòng phủ tương ứng)
- `README.md` (cập nhật Bảng tham số kỹ thuật 5G NR)
