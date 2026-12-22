# Hồ sơ Dự thi WIC-2026: Hệ thống Truyền thông Khẩn cấp 5G NR trên UAV-gNB Phối hợp Xe Thông tin Cơ động 6×6

Tài liệu này được cấu trúc bám sát **8 tiêu chí chấm điểm (tổng 100 điểm)** của cuộc thi **WIC-2026**, tổng hợp đầy đủ cơ sở kỹ thuật, số liệu thực nghiệm xác thực từ nền tảng đồng mô phỏng **Gazebo + ROS 2 + 5G-LENA + AI SPOR**, cùng các khung `[CẦN BỔ SUNG]` để nhóm điền thêm dữ liệu thực địa, phỏng vấn người dùng và dự toán triển khai trước khi nộp hồ sơ hoặc thuyết trình.

> **Lưu ý về độ trung thực dữ liệu:** Mọi thông số kỹ thuật, tên thành phần mã nguồn và số liệu đo đạc trong tài liệu này đều được trích xuất trực tiếp từ mã nguồn và kết quả benchmark hiện có của dự án `WIC-2026`. Các số liệu bên ngoài (thống kê cơ quan nhà nước, phiếu khảo sát/phỏng vấn, dự toán chi phí, thông tin nhân sự đội thi) được đặt trong khung `[CẦN BỔ SUNG]` để đội thi điền có nguồn kiểm chứng.

---

## Bảng kiểm Khung Chấm điểm (Tổng: 100 điểm)

| STT | Tiêu chí chấm điểm | Trọng số | Trạng thái nội dung trong tài liệu | Liên kết nhanh |
|:---:|---|:---:|---|---|
| 1 | Hiểu vấn đề thực tiễn và bối cảnh Việt Nam | **15** | Đã có phân tích bối cảnh thiên tai & hạn chế COW; cần bổ sung trích dẫn số liệu cơ quan quản lý | [Phần 1](#phan-1) |
| 2 | Hiểu người dùng và bằng chứng xác thực vấn đề | **15** | Đã có chân dung 3 nhóm người dùng + bằng chứng mô phỏng `5G-LENA`; cần bổ sung phỏng vấn thực tế | [Phần 2](#phan-2) |
| 3 | Tác động xã hội, tính hòa nhập và bền vững | **15** | Đã có phân tích cơ chế kỹ thuật (công bằng, slicing, năng lượng, Digital Twin); cần bổ sung KPI mục tiêu | [Phần 3](#phan-3) |
| 4 | Giải pháp kỹ thuật và sự phù hợp của công nghệ 5G | **15** | Đầy đủ kiến trúc 4 lớp, tham số 3GPP `n78`/`UMa`/`IAB`, kiểm định AI `SPOR` | [Phần 4](#phan-4) |
| 5 | Tính sáng tạo và nguyên bản | **15** | Đầy đủ 4 trụ cột sáng tạo (nổi bật là `Split-UE` trên `5G-LENA v5.3` tăng tốc tới `18.65×`) | [Phần 5](#phan-5) |
| 6 | Đạo đức, an toàn và AI có trách nhiệm | **10** | Đã có cơ chế HITL, an toàn bay, `SHA-256` integrity, fairness; cần bổ sung quy trình pháp lý VN | [Phần 6](#phan-6) |
| 7 | Kế hoạch phát triển tiếp theo, trình bày và phản biện | **10** | Đã có lộ trình 3 giai đoạn, khung Pitch Deck, bộ Q&A phản biện; cần bổ sung ngân sách/nhân sự | [Phần 7](#phan-7) |
| 8 | Demo/PoC: mô phỏng, thử nghiệm hoặc nguyên mẫu | **5** | Đầy đủ kịch bản Demo 3–5 phút trên hệ thống chạy thật, lệnh kiểm thử & danh sách ảnh minh chứng | [Phần 8](#phan-8) |
| | **TỔNG ĐIỂM** | **100** | | |

---

<a id="phan-1"></a>
## Phần 1. Hiểu vấn đề thực tiễn và bối cảnh Việt Nam (15 điểm)

### 1.1. Bối cảnh thiên tai và đứt gãy hạ tầng viễn thông tại Việt Nam
- Việt Nam nằm trong vùng chịu ảnh hưởng thường xuyên của bão mạnh, mưa lũ cực đoan, ngập lụt đô thị và sạt lở đất (đặc biệt tại khu vực Bắc Bộ và miền Trung; điển hình như siêu bão Yagi năm 2024 và các đợt mưa lũ diện rộng).
- Khi thiên tai xảy ra, hạ tầng viễn thông mặt đất thường bị gián đoạn dây chuyền theo 3 nguyên nhân:
  1. **Mất điện lưới diện rộng:** Ắc quy/máy phát dự phòng tại các trạm BTS chỉ duy trì được trong thời gian ngắn, sau đó trạm ngừng phát sóng hàng loạt.
  2. **Đứt cáp quang truyền dẫn (Backhaul):** Sạt lở đất, cây đổ, ngập lụt làm đứt tuyến cáp quang liên kết trạm BTS về mạng lõi.
  3. **Hư hỏng vật lý trạm mặt đất:** Gió bão làm gãy cột ăng-ten, ngập nước làm hỏng tủ thiết bị BTS/trạm biến áp, tạo ra các **"vùng trắng thông tin"** đúng vào **"giờ vàng cứu nạn"**.

### 1.2. Hạn chế của giải pháp xe phát sóng cơ động truyền thống (COW) trong địa hình Việt Nam
Hiện nay, phương án ứng cứu phổ biến của các nhà mạng và lực lượng chức năng là điều động **xe phát sóng cơ động (COW — Cell on Wheels)** tới rìa vùng thảm họa. Tuy nhiên, thực tiễn triển khai gặp 3 điểm nghẽn lớn:
1. **Suy hao che khuất mặt đất nặng (NLoS):** Tại các vùng lũ lụt liên xã nhà thấp tầng miền Trung (`5 × 5 km`, `2.8–8.4 m` kèm tán cây) cũng như khu đô thị nhiều nhà cao tầng, cột ăng-ten trên xe cơ động chỉ cao khoảng `20–25 m` nên tia sóng phần lớn bị chặn tầm nhìn thẳng theo **3GPP TR 38.901 `UMa-Terrestrial`** (`LoS ~1.3–3.6%`, bán kính phủ chỉ **`R_5dB ≈ 487 m`**).
2. **Không thể tiến sâu vào tâm vùng thảm họa:** Đường sá bị ngập sâu, chia cắt do lũ hoặc sạt lở khiến xe cơ giới nặng không thể tiếp cận khu vực dân cư bị cô lập, buộc xe phải đỗ ở bãi chỉ huy an toàn ngoài rìa.
3. **Thiếu liên kết truyền dẫn và ưu tiên lưu lượng khẩn cấp:** Khi mật độ thiết bị trong vùng cô lập tăng cao đột biến (người dân đồng loạt gọi cứu trợ, gửi vị trí), mạng không phân tách ưu tiên dễ bị nghẽn cục bộ, làm chậm liên lạc chỉ huy của lực lượng cứu hộ.

### 1.3. Sự phù hợp với bối cảnh chuyển đổi số và thương mại hóa 5G tại Việt Nam
- Việt Nam đang triển khai thương mại hóa mạng **5G NR** trên băng tần trung tâm **n78 (3.5 GHz / Sub-6 GHz)**; các thiết bị đầu cuối 5G ngày càng phổ biến trên thị trường.
- Việc nghiên cứu **trạm phát sóng bay không người lái (UAV-gNB)** cất cánh từ **Xe thông tin cơ động 6×6** cho phép vượt qua vật cản cao tầng lên độ cao `50–100 m`, thiết lập lại tầm nhìn thẳng (LoS) với người dân và lực lượng cứu nạn, đồng thời dùng **5G IAB Backhaul** nối không dây về xe chỉ huy mà không cần xe phải đi vào vùng ngập/sạt lở.

> **[CẦN BỔ SUNG — Số liệu bối cảnh Việt Nam có nguồn trích dẫn chính thức]**
> - *Thống kê thiệt hại viễn thông trong bão/lũ gần đây (ví dụ: số trạm BTS mất liên lạc, số km cáp quang đứt, thời gian khôi phục trung bình theo báo cáo của Bộ Thông tin và Truyền thông / Cục Viễn thông hoặc các nhà mạng Viettel, VNPT, MobiFone).*
> - *Số liệu thiên tai (số người bị ảnh hưởng/cô lập, vùng ngập lụt trọng điểm theo Cục Quản lý đê điều và Phòng, chống thiên tai).*
> - *Bản đồ hoặc ảnh thực tế một khu vực đô thị/miền Trung từng bị chia cắt thông tin để minh họa bài toán "vùng lõm NLoS" mà dự án nhắm tới.*

---

<a id="phan-2"></a>
## Phần 2. Hiểu người dùng và bằng chứng xác thực vấn đề (15 điểm)

### 2.1. Phân tích các nhóm người dùng mục tiêu (Target Users)

| Nhóm người dùng | Bối cảnh & Nỗi đau (Pain Points) | Nhu cầu kết nối cốt lõi | Đáp ứng trong kiến trúc WIC-2026 |
|---|---|---|---|
| **1. Lực lượng cứu hộ, cứu nạn & y tế tuyến đầu** | Tiến vào vùng ngập sâu/đổ nát không có sóng; cần truyền tọa độ GPS, trạng thái nạn nhân, lệnh điều phối liên tục; dễ bị nghẽn băng thông bởi lưu lượng dân sự. | Độ tin cậy cao (PDR cao), độ trễ thấp, được bảo vệ đường truyền ưu tiên tuyệt đối. | **Slice `URLLC`** (`NrQosFlow::NGBR_LOW_LAT_EMBB`, trọng số lập lịch `×1.35`, gói `256 B / 2 ms`, luôn ưu tiên vào tầng `FG` full-stack). |
| **2. Người dân mắc kẹt trong vùng thiên tai** | Bị cô lập trong nhà cao tầng/khu ngập, điện thoại mất sóng hoàn toàn; di chuyển tìm nơi trú ẩn, cần gửi tin báo vị trí an toàn và nhận cảnh báo thiên tai. | Kết nối 5G ổn định trên điện thoại phổ thông (không cần thiết bị chuyên dụng), phủ sóng công bằng cả vùng khuất sóng. | **Slice `eMBB`** (`NrQosFlow::GBR_CONV_VOICE`, gói `768 B / 2 ms`, chia sẻ OFDMA động); AI `SPOR` tối ưu tỷ lệ người dùng được phục vụ ($R_s$). |
| **3. Đơn vị vận hành & chỉ huy** *(Ban chỉ đạo PCTT, Quân đội, Nhà mạng)* | Không thể đưa xe COW vào tâm vùng lũ; thiếu công cụ trực quan để điều động UAV và đánh giá chất lượng mạng 5G theo thời gian thực. | Đứng tại bãi chỉ huy an toàn, giám sát KPI mạng (CQI, tốc độ, độ trễ, Backhaul), chuyển đổi chế độ AI tự động/thủ công linh hoạt. | **Xe thông tin cơ động 6×6** tại bãi chỉ huy `(600, 600 m)` với cột ăng-ten `25 m` + **5G IAB Backhaul** (`40 MHz`, Donor `10 W / +24 dBi`) + **2 Parallel Shadow NS-3 Workers** + **Web Dashboard (`:8080`)**. |

### 2.2. Bằng chứng kỹ thuật xác thực vấn đề (Đo đạc trên 5G-LENA Full-Stack)
Để chứng minh vấn đề mất vùng phủ của xe phát sóng mặt đất trong thiên tai không chỉ là giả định lý thuyết, nhóm đã dựng kịch bản đối chứng trực tiếp **`Xe Phát Trực Tiếp` (`vehicle_direct`)** vs **`UAV-gNB SPOR`** trên máy chủ mô phỏng chuẩn 3GPP **`5G-LENA nr v5.3` Split-UE** ([uav_iot_5glena_server.cc](ns3_sim/uav_iot_5glena_server.cc)):

#### A. Thực nghiệm đa tập bản hiện hành — Vùng lũ liên xã `5 km × 5 km` (`comparison_results/comparison_summary.csv`, `16e/4p`, `TR 36.777 UMa-AV`, `2 Parallel NS-3 Workers`)
Kết quả chạy so sánh 5 tập/mức user trên `5G-LENA Split-UE` (`2×4×2` 16 anten/4 ports, `DirectPathBeamforming`, kênh 3D `TR 36.777 UMa-AV` cho UAV vs `TR 38.901 UMa-Terrestrial` cho Xe, **AI `SPOR` đã huấn luyện lại cho `5×5 km`**, `P_i = 0.5`, `58.1 s`):

| Mật độ (`J`) | Chế độ | Tỷ lệ phục vụ TB ($R_s$) | Tốc độ (Mbps) | Độ trễ TB (ms) | SNR / CQI TB | K/c TB (m) | Backhaul 5G IAB (Mbps / SNR) |
|:---:|---|---:|---:|---:|---:|---:|---:|
| **30** | `vehicle_direct` (`25 m`) | `0.34%` (±0.37%) | `0.21` | `43.2` | `0.6 dB` / `0.6` | `2790.3` | *(chỉ Access)* |
| **30** | `uav_spor` (`50–100 m`) | **`72.27%`** (±5.93%) | **`37.62`** | **`7.1`** | **`20.1 dB` / `11.6`** | **`1580.4`** | **`463.20` / `34.84 dB`** |
| **60** | `vehicle_direct` (`25 m`) | `0.25%` (±0.27%) | `0.18` | `43.4` | `0.0 dB` / `0.5` | `2558.7` | *(chỉ Access)* |
| **60** | `uav_spor` (`50–100 m`) | **`80.95%`** (±2.74%) | **`77.67`** | **`8.5`** | **`20.7 dB` / `11.2`** | **`1449.7`** | **`466.78` / `35.11 dB`** |
| **80** | `vehicle_direct` (`25 m`) | `0.04%` (±0.05%) | `0.05` | `44.8` | `0.0 dB` / `0.1` | `3328.9` | *(chỉ Access)* |
| **80** | `uav_spor` (`50–100 m`) | **`73.83%`** (±2.81%) | **`69.25`** | **`14.0`** | **`14.1 dB` / `8.7`** | **`1888.8`** | **`352.67` / `26.40 dB`** |

#### B. Chứng minh vai trò tối ưu quỹ đạo của AI `SPOR` (đối chứng 4 bậc, pha xác lập `t ≥ 25`, 5 tập × `J = 60`, `P_i = 0.5`)
| Chiến lược trên vùng lũ `5 km × 5 km` | $R_s$ (%) | Tốc độ (Mbps) | SNR TB | K/c TB (m) | Delay (ms) |
|---|---:|---:|---:|---:|---:|
| 1. `VEH_direct` (`25 m`, `(600, 600)`) | `0.43%` | `0.49` | `0.9 dB` | `3036.0` | `43.02` |
| 2. `FP_helipad` (UAV đứng yên `(875, 875)`) | `35.62%` | `35.16` | `13.3 dB` | `2689.4` | `25.30` |
| 3. `FP_center` (UAV đứng yên tâm `(2500, 2500)`) | `81.62%` | `70.10` | `17.2 dB` | `1449.8` | `9.35` |
| **4. `SPOR` (AI bay tự hành bám cụm)** | **`84.22%`** | **`79.92`** (`+14.0%`) | **`22.0 dB`** | **`1355.3`** | **`8.68`** |

#### C. Kiểm thử tích hợp khép kín (`scripts/verify_system.py` ở `J = 60`, `16e/4p` + `2 Parallel NS-3 Workers`)
- `UAV + SPOR`: **`67.74 Mbps`**, $R_s = \mathbf{96.9\%}\;(31/32)$, `MIMO = 2x4x2(16e/4p)x1x2x2`, `RI = 1.38/2`, `RBG = 88/106`, `IoT = +3.86 dB`, `LoS = 74.9%`, `SNR(FG=19.7 dB, BG=14.4 dB)`, `Delay = 6.83 ms`, `PDR = 83.8%`, `Sticky = 7/8 Reassign = 0`, `compute = 92.3 ms`.
- Đối chứng song song 2 Worker (`Wall = 104.5 ms`): `UAV` **`81.2%` (`55.81 Mbps`, `R_5dB = 2176 m`)** vs `Xe` **`9.4%` (`4.99 Mbps`, `R_5dB = 487 m`, `LoS = 1.3%`)**.

#### D. Tham khảo lịch sử — Thực nghiệm SISO `2 × 2 km` & Nhật ký Live `20/12/2026`
*(Giữ lại để đối chứng tính nhất quán khi tách biệt nâng cấp `Split-UE` và `Massive MIMO 16e/4p`)*:
- **Benchmark tăng tốc `Split-UE` (*lịch sử SISO `--mimo=0`, `2 × 2 km`, `comparison_results/split_ue_benchmark.json`*, `J = 80, P_i = 0.5`):**

| Chỉ số đo (`5G-LENA Split-UE`, SISO lịch sử) | `Xe Phát Trực Tiếp` (`25 m`) | `UAV-gNB` (`50–100 m`) | Mức cải thiện thực nghiệm |
|---|---:|---:|---|
| **Tỷ lệ phục vụ ($R_s$)** | `4.8%` | **`57.3%`** | **Gấp ~11.9 lần** |
| **Tổng thông lượng (`Rate`)** | `1.26 Mbps` | **`48.91 Mbps`** | **Gấp ~38.8 lần** |
| **Độ trễ gói (`Delay`)** | `103.83 ms` | **`11.24 ms`** | **Giảm ~9.2 lần** |
| **Tỷ lệ nhận gói (`PDR`)** | `14.7%` | **`95.0%`** | **Tăng +80.3 điểm %** |
| **SNR trung bình** | `-9.7 dB` | **`+12.4 dB`** | Vượt ngưỡng giải mã `5.0 dB` |

- **Nhật ký đo So Sánh Live 2 phút/pha (*phiên SISO trước nâng cấp, `20/12/2026`*, `wic2026_live_summary_2026-12-20T08-19-56.csv`, `600` mẫu/pha):**

| Kịch bản (Live `20/12/2026`) | Số mẫu | $R_s$ (%) | User PV / Nhu cầu | Tốc độ (Mbps) | K/c TB (m) | Delay (ms) | PDR (%) | Backhaul IAB |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **Xe Phát Trực Tiếp** | `600` | `19.01%` | `3.87 / 20.38` | `10.37` | `1186.0` | `49.17` | `45.33%` | `DIRECT_TX` |
| **UAV-gNB + SPOR (Toàn pha)** | `600` | `25.60%` | `5.12 / 20.19` | `13.37` | `852.3` | `40.43` | `61.86%` | `528.52 Mbps` (`39.77 dB`) |
| **UAV-gNB + SPOR (Xác lập >10s)** | `550` | **`25.88%`** | **`5.15 / 20.07`** | **`13.40`** | **`831.2`** | **`38.77`** | **`62.53%`** | **`509.52 Mbps`** (`38.34 dB`) |

> **[CẦN BỔ SUNG — Bằng chứng thực địa & phỏng vấn người dùng thực tế]**
> Để đạt điểm tối đa phần *"Hiểu người dùng và bằng chứng xác thực"*, nhóm cần bổ sung kết quả khảo sát/phỏng vấn từ ít nhất 2–3 nhóm đối tượng:
>
> | Đối tượng phỏng vấn / Khảo sát | Số lượng | Kênh thực hiện | Vấn đề thực tế xác nhận được | Nhu cầu ưu tiên (SLA/Thao tác) |
> |---|---:|---|---|---|
> | *Kỹ sư vận hành trạm/xe cơ động nhà mạng* | `[...]` | `[...]` | `[Thời gian dựng cột, tầm phủ NLoS thực tế...]` | `[...]` |
> | *Cán bộ PCTT / Lực lượng cứu hộ* | `[...]` | `[...]` | `[Khó khăn liên lạc tại điểm sạt lở/ngập...]` | `[...]` |
> | *Người dân vùng từng chịu bão lũ* | `[...]` | `[...]` | `[Thời gian mất sóng, nhu cầu gửi SOS...]` | `[...]` |

---

<a id="phan-3"></a>
## Phần 3. Tác động xã hội, tính hòa nhập và bền vững (15 điểm)

### 3.1. Tác động xã hội (Social Impact)
- **Bảo vệ "giờ vàng cứu nạn":** Khôi phục tức thời kênh liên lạc chỉ huy và định vị nạn nhân khi hạ tầng mặt đất tê liệt, trực tiếp rút ngắn thời gian tiếp cận và ứng cứu.
- **Giảm rủi ro tính mạng cho nhân lực vận hành:** Kỹ sư viễn thông không cần lái xe COW hoặc mang thiết bị đi vào vùng ngập sâu, sạt lở hoặc mất an toàn công trình; toàn bộ thao tác chỉ huy thực hiện tại bãi an toàn qua Web Dashboard.

### 3.2. Tính hòa nhập (Inclusivity)
- **Công bằng hóa khả năng tiếp cận sóng (Fairness-by-Design):** Trong [uav_relay_env.py](ppo/uav_relay_env.py), hàm thưởng đa mục tiêu của `SPOR` có dạng:
  $$r_t = 0.4\,r_{\mathrm{dtr}} + 0.4\,r_{\mathrm{ser}} - 0.2\,r_{\mathrm{dis}}$$
  Với trọng số `0.4` cho tỷ lệ người dùng được phục vụ ($r_{\mathrm{ser}}$) và phạt khoảng cách ($-0.2\,r_{\mathrm{dis}}$), AI không cho phép UAV "đứng yên phục vụ một nhóm nhỏ ở gần để ăn điểm thông lượng", mà buộc phải cơ động bám theo cụm xã cô lập: giảm khoảng cách phục vụ trung bình xuống **`1556.13 m`** so với **`3012.43 m`** của `FP` trong `ppo_model_meta.json` (`1355.3 m` so với `1449.8 m` của `FP_center` và `3036.0 m` của `VEH` trên `5G-LENA` live; ở bản tiền chuẩn hóa `evaluation.json`: `764.66 m` vs `1077.25 m` của `DDPG`).
- **Hòa nhập đa đối tượng trên cùng hạ tầng:** Cơ chế **5G Network Slicing** bảo vệ luồng cứu hộ `URLLC` nhưng vẫn phân bổ băng thông động `OFDMA` cho người dân (`eMBB`) qua bộ lập lịch tỷ lệ công bằng `NrMacSchedulerOfdmaPF`.
- **Không đòi hỏi phần cứng đầu cuối đặc thù:** Người dân sử dụng trực tiếp điện thoại 5G thương mại hỗ trợ băng tần `n78 (3.5 GHz)` thay vì phải trang bị máy bộ đàm hay thiết bị vệ tinh đắt đỏ.

### 3.3. Tính bền vững (Sustainability)
- **Tối ưu hiệu suất năng lượng bay (Energy Efficiency):** Dự án tích hợp mô hình công suất đẩy cánh quạt vật lý (*Zeng et al., 2019*) `propulsion_power(velocity)` trong [uav_bs_env.py](ppo/uav_bs_env.py) và theo dõi mức tiêu hao pin (`E_MAX_JOULES = 40000.0`, `ee_kbit_per_j`, `battery_pct`) trong [ppo_bridge.py](ppo/ppo_bridge.py). `SPOR` đạt hiệu suất năng lượng **`0.4634 Mbit/J`** trên vùng lũ **`5 × 5 km`** (`TR 36.777 UMa-AV`, `v_max = 25 m/s`) và **`0.9989 Mbit/J`** ở tập kiểm định tiền chuẩn hóa.
- **Tận dụng hạ tầng sẵn có, giảm lãng phí xây dựng:** Kiến trúc **5G IAB Backhaul** sử dụng liên kết không dây tới xe thông tin cơ động sẵn có của lực lượng chức năng/nhà mạng, không cần kéo cáp tạm hay dựng cột cố định gây phát sinh rác thải công nghiệp sau thảm họa.
- **Diễn tập và huấn luyện không phát thải qua Digital Twin:** Hệ thống đóng gói bằng `Dockerfile` và `docker-compose.yml` cho phép huấn luyện AI, diễn tập kịch bản thiên tai nhiều lần trên môi trường số mà không tiêu tốn nhiên liệu bay, không gây tiếng ồn hay rủi ro hư hỏng UAV thật.

> **[CẦN BỔ SUNG — Bảng chỉ số KPI tác động (Impact Metrics)]**
>
> | Nhóm tác động | Chỉ số đo lường (KPI) | Kết quả hiện tại trên PoC | Mục tiêu triển khai thực tế (1–3 năm) |
> |---|---|---|---|
> | *Xã hội* | Thời gian khôi phục phủ sóng vùng lõm | `[Mô phỏng cất cánh tức thời]` | `[VD: < 15 phút từ khi xe tới bãi chỉ huy]` |
> | *Hòa nhập* | Tỷ lệ người dùng có sóng trong vùng phủ (`R_s`) | `80.95%` (`J=60`) / `73.83%` (`J=80`) vs `0.25%` / `0.04%` xe trực tiếp | `[Mục tiêu theo mật độ dân cư...]` |
> | *Bền vững* | Hiệu suất năng lượng bay (`EE`) & giảm chi phí diễn tập | `0.4634–0.9989 Mbit/J` | `[Mục tiêu thời gian bay/tái sử dụng pin...]` |

---

<a id="phan-4"></a>
## Phần 4. Giải pháp kỹ thuật và sự phù hợp của công nghệ 5G (15 điểm)

### 4.1. Kiến trúc hệ thống đồng mô phỏng vòng kín 4 lớp
Hệ thống là một vòng lặp điều khiển thời gian thực khép kín gồm 4 lớp:

```text
┌─────────────────────────────────────────────────────────────────────────┐
│ LỚP 4: Web Live Dashboard (:8080) — web_dashboard/index.html            │
│  • Chuyển kịch bản (Xe Trực Tiếp ↔ SPOR UAV), chỉnh J (20–80), P_i      │
│  • Điều khiển bay thủ công, So Sánh Live (R_s(t), CSV), Benchmark đa tập │
└───────────────────────────────▲───────────────────────┬─────────────────┘
                                │ HTTP/JSON             │ Lệnh điều phối
┌───────────────────────────────┴───────────────────────▼─────────────────┐
│ LỚP 2: Điều phối phân tán ROS 2 Humble — ros2_ws/src/uav_iot_relay/     │
│  • iot_network_node: Di động Maxwell-Boltzmann + Nhu cầu Poisson        │
│  • ppo_policy_node (2 Hz): Suy luận SPOR 80-user (SHA-256 verified)     │
│  • uav_fleet_controller (20 Hz): Bám quỹ đạo 3D, hạ cánh Helipad an toàn│
│  • ns3_co_sim_bridge (~6.7 Hz / 150 ms): Giao tiếp UDP tới 5G-LENA      │
│  • live_dashboard_node: Cầu nối ROS 2 ↔ Web & chạy benchmark            │
└───────────▲───────────────────────────────────────────▲─────────────────┘
            │ Gazebo Transport (ros_gz_bridge)          │ UDP (:9998 + Shadow :9999)
┌───────────┴───────────────────────┐   ┌───────────────┴─────────────────┐
│ LỚP 1: Mô phỏng vật lý 3D         │   │ LỚP 3: Lõi 5G NR Full-Stack     │
│ Gazebo Sim 8 (worlds/, models/)   │   │ C++ ns-3-dev + 5G-LENA nr v5.3  │
│  • Khu dân cư thấp tầng ngập lụt  │   │  • Multi-Fidelity Split-UE      │
│    (2.8–8.4 m, mái tôn, vùng ngập)│   │  • Massive MIMO 2×4×2 (16e/4p)  │
│  • UAV x500_base (mảng 16 anten)  │   │  • TR 36.777 UMa-AV + 2 Workers │
└───────────────────────────────────┘   └─────────────────────────────────┘
```

### 4.2. Vì sao công nghệ 5G NR là phù hợp và thiết yếu?
So sánh nhanh với các lựa chọn thay thế cho thấy **5G NR** giải quyết đúng các điểm nghẽn của bài toán cứu nạn:

| Tiêu chí kỹ thuật | Wi-Fi trên UAV | 4G LTE truyền thống | Vệ tinh (NTN) thuần trực tiếp | **5G NR trên UAV-gNB (`WIC-2026`)** |
|---|---|---|---|---|
| **Tương thích điện thoại người dân** | Cần bắt SSID thủ công, tầm phủ hẹp | Tương thích tốt | Đa số điện thoại phổ thông chưa hỗ trợ trực tiếp hoặc tốc độ rất thấp | **Kết nối trực tiếp thiết bị 5G `n78` phổ thông** |
| **Ưu tiên lưu lượng cứu hộ** | Không có QoS Slicing chuẩn viễn thông | Hạn chế ở QCI cơ bản | Băng thông chia sẻ, trễ truyền dẫn lớn | **5G Network Slicing (`URLLC` vs `eMBB`) qua `NrQosFlow` & `NrMacSchedulerOfdmaPF`** |
| **Truyền dẫn ngược không dây** | Phải tự thiết kế relay riêng, dễ nhiễu | Cần tuyến microwave/cáp riêng | Chi phí thiết bị đầu cuối bay cao | **5G IAB Backhaul chuẩn 3GPP (`40 MHz`, Donor `10 W / +24 dBi`) nối UAV ↔ Xe 6×6** |
| **Thích ứng kênh đô thị NLoS** | CSMA/CA dễ sụp đổ khi đông user | Điều chế tối đa thấp hơn 5G | Bị suy hao nặng khi vào trong nhà/che khuất | **OFDMA + AMC 3GPP TS 38.214 (`QPSK`–`256QAM`, `CQI 1–15`, `HARQ`)** |

### 4.3. Chi tiết thông số chuẩn 3GPP & Mô hình AI đã hiện thực hóa

1. **Thông số Vô tuyến 5G NR (`ns3_sim/uav_iot_5glena_server.cc` & `ppo/uav_relay_env.py`):**
   - **Băng tần & Massive MIMO:** 3GPP 5G NR **Band n78 (`3.5 GHz`)**, băng thông `20 MHz` ($\mu = 0$, `106 RBG`), **gNB `2×4×2` (16 phần tử phân cực chéo, 4 cổng CSI-RS, ~`9×17 cm` PCB)** × **UE `1×2×2` (4e/2p)**, `DirectPathBeamforming`, `NrCbTypeOneSp` + `NrPmSearchFast`, `Rank ≤ 2`, `TxPower = 36.02 dBm (4.0 W)`, `NF = 5 dB` (+IoT), ngưỡng giải mã `SNR ≥ 5.0 dB`.
   - **Mô hình kênh 3D theo độ cao (`ThreeGppUmaAvChannelConditionModel`):** gắn thẳng vào `SpectrumChannel` của `5G-LENA` và tầng `BG` — **UAV (`50–100 m`)** dùng **3GPP TR 36.777 Table B-1 (`UMa-AV`, `R_5dB ≈ 1.8–2.2 km`, `LoS ~85–93%`)** phù hợp vùng lũ lụt ngoại ô/nhà thấp tầng miền Trung; **Xe mặt đất (`25 m`)** dùng **3GPP TR 38.901 Table 7.4.2-1 (`UMa-Terrestrial`, `R_5dB ≈ 487 m`, `LoS ~2%`)**.
   - **Sticky FG & 2 Parallel Shadow NS-3 Workers:** giữ ổn định slot FG với ngưỡng bàn giao khoảng cách (`1600 m / +350 m` trên vùng **`5 km × 5 km`**), lọc gói cũ `g_slotResetSimTime`, và chạy song song 2 tiến trình NS-3 (`:9998` UAV chính + `:9999` Xe đối chứng tức thời theo `req_step_id`).
   - **Network Slicing & Đo PHY thực:** Tách `URLLC` (`NrQosFlow::NGBR_LOW_LAT_EMBB`, ưu tiên `×1.35`, gói `256 B / 2 ms`) và `eMBB` (`NrQosFlow::GBR_CONV_VOICE`, trọng số `×1.0`, gói `768 B / 2 ms`); đọc trực tiếp trace `DlDataSinr` và `CqiFeedbackTrace` để ánh xạ `CQI (1–15)`, `MCS (0–27)`, điều chế `QPSK → 16QAM → 64QAM → 256QAM`.
   - **Tuyến 5G IAB Backhaul:** Theo chuẩn **3GPP TR 36.777 (`UMa-AV`)** giữa UAV-gNB (`50–100 m`) và cột ăng-ten xe quân sự (`25 m` tại `(600, 600 m)`), băng thông `40 MHz`, Donor `10 W (40 dBm)`, ăng-ten định hướng **`+24 dBi`** (`353–467 Mbps`, `26.4–35.1 dB`).

2. **Tác tử AI `SPOR` (`ppo/spor_models.py`, `ppo/results/evaluation.json`, `ppo/models/ppo_model_meta.json`):**
   - Kiến trúc **SFE-PPO + SGDR** (*Shared Feature Extraction `256 → 256 ReLU`* dùng chung cho Actor và Critic + lịch học *Cosine Annealing with Warm Restarts*), hỗ trợ tối đa `80` user (`MODEL_USER_SLOTS = 80`), suy luận `2 Hz` trên CPU.
   - **Kết quả chọn thuật toán (*lịch sử tiền chuẩn hóa*, `evaluation.json`, 30 tập held-out, `J=30, P_i=0.5`):** `SPOR` đạt `mean_step_reward = 0.6925` và `service_ratio = 64.94%`, **vượt `+62.19%` về tỷ lệ phục vụ so với `PPO` (`40.04%`)** và **`+72.94%` so với `DDPG` (`37.55%`)**, đồng thời giảm khoảng cách phục vụ trung bình **`29.02%`** so với `DDPG` (`764.66 m` vs `1077.25 m`).
   - **Kiểm định mô hình `SPOR` 80-user tái huấn luyện trên vùng lũ `5 × 5 km` (`TR 36.777 UMa-AV` + `16e/4p`, `ppo_model_meta.json`, 300.000 bước / `169.4 s`, `v_max = 25 m/s`):** `mean_step_reward = 0.6703`, `norm_dtr = 0.9161`, `sum_rate_mbps = 166.175`, `service_ratio = 47.57%` (vs `FP` `30.56%`), `avg_service_dist_m = 1556.13 m` (vs `FP` `3012.43 m`), `ee_mbit_per_j = 0.4634 Mbit/J`.

---

<a id="phan-5"></a>
## Phần 5. Tính sáng tạo và nguyên bản (15 điểm)

Dự án sở hữu **4 điểm sáng tạo kỹ thuật cốt lõi** được hiện thực hóa đầy đủ trong mã nguồn:

### 5.1. Kiến trúc Multi-Fidelity / Split-UE trên 5G-LENA v5.3 (`ns3_sim/uav_iot_5glena_server.cc`)
- **Bài toán nghẽn cổ chai gốc:** Khi mô phỏng nguyên khối (`Monolithic`) `60–80` thực thể `NrUeNetDevice` full-stack trong luồng đơn nhân của NS-3, mỗi bước `20 ms` tốn tới `740.1 ms` (`1.4 Hz` ở `J=60`) và `489.2 ms` (`2.0 Hz` ở `J=80`, thời gian warm-up `2.27 s`), khiến đồng mô phỏng real-time với Gazebo + ROS 2 bị đứng/vỡ nhịp.
- **Giải pháp sáng tạo Split-UE (`--fg-users=8 --max-users=80`):**
  1. Tách `K = 8` UE trọng tâm (`FG`, ưu tiên `URLLC` cứu hộ trước rồi đến `eMBB` gần trạm phát) chạy **100% full-stack 3GPP** (`NrGnbPhy`, `NrUePhy`, `NrChannelHelper` UMa, `NrMacSchedulerOfdmaPF`, `HARQ`, `RLC`, `PDCP`, `NrPointToPointEpcHelper`, UDP).
  2. Tính kênh **`3GPP TR 36.777 UMa-AV / TR 38.901 UMa + breakpoint + độ lợi tạo chùm 16e/4p`** cho `N - 8` UE nền (`BG`) với chi phí chỉ `~39–74 µs`, sau đó **tiêm trực tiếp** hai tác động vật lý thật vào ngăn xếp 5G-LENA:
     - Gọi `NrMacSchedulerNs3::SetDlNotchedRbgMask()` để chiếm dụng thật các RBG tải nền trên `106 RBG` của bộ lập lịch MAC.
     - Gọi `NrUePhy::SetNoiseFigure()` để tiêm mức tăng nhiễu nền IoT ($\Delta\text{NF}_{\mathrm{bg}}$) vào `NrInterference`, làm thay đổi thực sự SINR, CQI, MCS và BLER của các UE `FG`.
- **Hiệu quả định lượng (`comparison_results/split_ue_benchmark.json` — lịch sử SISO `--mimo=0`, & bản hiện hành `16e/4p`):**
  - Tăng tốc bước mô phỏng (SISO vs `Monolithic`): **`4.98×` (`J=30`)**, **`18.65×` (`J=60`)**, **`11.98×` (`J=80`)**.
  - Rút ngắn khởi động warm-up: tới **`36.63×`** (`2.271 s → 0.062 s` ở `J=80`).
  - Tốc độ thực tế: **`~40 ms/bước (~24–25 Hz)`** ở SISO và **`~92 ms/bước` (`~104.5 ms` song song 2 Worker)** ở cấu hình **Massive MIMO `16e/4p`**, đáp ứng dư dả chu kỳ `150 ms (~6.7 Hz)` của vòng ROS 2 + Gazebo.

### 5.2. Mô hình phối hợp lai UAV-gNB + Xe thông tin quân sự 6×6 (5G IAB + NTN) & 2 Parallel Shadow Workers
- Kết hợp ưu thế cơ động tầm cao của UAV-gNB (`x500_base`, gắn mảng `16` anten `2×4×2`) với năng lực nguồn điện, cột ăng-ten `25 m` và đường truyền NTN/Core của xe quân sự `ground_base_station` tại vùng an toàn **`(600, 600 m)`**, liên kết bằng **5G IAB Backhaul `10 W / +24 dBi`**.
- Cho phép chuyển đổi nóng trên cùng một hệ thống giữa `vehicle_direct` (UAV tự bay về Helipad `(875, 875 m)` hạ cánh tắt motor) và `SPOR (UAV 5G NR)`, đồng thời đánh giá song song cả hai qua **2 Parallel Shadow NS-3 Workers (`:9998` & `:9999`)**.

### 5.3. Tối ưu hóa liên hợp (Joint Optimization) bằng AI `SPOR` cho 80 user di động
- Đồng thời tối ưu **quỹ đạo bay 3D `(x, y, h)`** (`v_max = 25 m/s`), **liên kết người dùng (User Association)** và **phân bổ băng thông OFDMA** trong môi trường cụm xã ngập lụt **`5 × 5 km`** (`20–80` user di động Maxwell–Boltzmann $v_{\mathrm{rms}} = 4.0\text{–}4.5\text{ m/s}$ + nhu cầu Poisson) thay vì tối ưu rời rạc từng bài toán.

### 5.4. Kiến trúc đồng mô phỏng phân tán qua LAN & Đóng gói chuẩn hóa
- Hỗ trợ tách riêng động cơ nặng `5G-LENA` sang máy thứ 2 qua mạng LAN bằng `scripts/start_5glena_worker.sh` và đổi `Host:Port` nóng ngay trên Web Dashboard (`ns3_co_sim_bridge.py` nhận qua `/emergency/config`).
- Đóng gói hoàn chỉnh với `Dockerfile`, `docker-compose.yml`, `docker-compose.gui.yml` để tái lập môi trường ở bất kỳ máy Linux nào.

### 5.5. Bảng so sánh tính mới với các hướng tiếp cận hiện có

| Phương pháp hiện có | Hạn chế chính | Khác biệt nguyên bản của `WIC-2026` |
|---|---|---|
| Xe phát sóng cơ động COW thuần túy | Che khuất NLoS nặng ở đô thị, không vào được vùng ngập | Phối hợp UAV-gNB tầm cao + 5G IAB Backhaul về xe chỉ huy |
| Nghiên cứu DRL thuần toán học (Python tĩnh) | Thiếu kiểm chứng vật lý bay 3D và stack giao thức 5G thật | Vòng kín **Gazebo 3D + ROS 2 + 5G-LENA Full-Stack C++** |
| Mô phỏng NS-3 5G-LENA nguyên khối (`Monolithic`) | Chậm ở 60–80 UE (`1.4–2.0 Hz`), không chạy real-time được | Kiến trúc **Split-UE** tiêm `SetDlNotchedRbgMask` + `SetNoiseFigure`, đạt **`24–25 Hz`** |

---

<a id="phan-6"></a>
## Phần 6. Đạo đức, an toàn và AI có trách nhiệm (10 điểm)

### 6.1. Quyền giám sát của con người (Human-in-the-Loop — HITL)
- AI `SPOR` **không nắm quyền kiểm soát tuyệt đối không thể hủy**. Người vận hành tại Xe chỉ huy luôn có quyền ghi đè tức thời từ Web Dashboard (`web_dashboard/index.html`) thông qua các lệnh `/uav_fleet/command` trong [uav_fleet_controller.py](ros2_ws/src/uav_iot_relay/uav_iot_relay/uav_fleet_controller.py):
  - `standby`, `takeoff`, `hover` (treo giữ vị trí khẩn cấp), `patrol`, `land` (hồi hương hạ cánh), `manual` (click trực tiếp tọa độ bất kỳ trên bản đồ), và `vehicle_direct` (thu hồi UAV về Helipad).

### 6.2. An toàn bay và giới hạn vật lý (Physical & Flight Safety)
Trong [uav_fleet_controller.py](ros2_ws/src/uav_iot_relay/uav_iot_relay/uav_fleet_controller.py) và [uav_relay_env.py](ppo/uav_relay_env.py):
- **Khóa vùng hoạt động 3D & giới hạn động học:** Tọa độ bay bị kẹp trong vùng **`[0, 5000]² m`** (vùng cơ động tích cực `[225, 4775]² m`), độ cao hoạt động `50–100 m`, vận tốc tối đa **`v_max = 25 m/s` (`90 km/h`)**, bộ điều khiển bám quỹ đạo `20 Hz` có làm mượt vận tốc (`_smooth_v` trong `ppo_bridge.py`).
- **Quy trình cất/hạ cánh an toàn:**
  - Khi bay chế độ `spor` hoặc `manual` mà UAV đang thấp (`z < 8.5 m` hoặc `< 7.0 m`), bộ điều khiển tự động giữ thăng bằng nâng độ cao trước khi di chuyển ngang vào khu dân cư ngập lụt có nhà cửa (`2.8–8.4 m`), trạm y tế (`8.2 m`) và `96` tán cây xanh.
  - Khi nhận lệnh `land` hoặc chuyển sang `vehicle_direct`, UAV bay về tọa độ Helipad `(-65, -65)` ở độ cao an toàn (`≥ 12.0 m`) trước khi hạ xuống; khi `z < 2.5 m`, vận tốc hạ được hãm trong khoảng `[-0.85, 0.5] m/s`, và motor chỉ tắt (`motors_enabled = False`) khi `z ≤ 0.50 m` và sai số ngang tới Helipad `≤ 2.0 m`.
- **Liên kết không ngắt kết nối đột ngột (Fail-safe RRC):** Trong `uav_iot_5glena_server.cc`, thuộc tính `EnableRlfDetection` được đặt `false` để tránh rớt phiên kết nối RRC vĩnh viễn khi UAV cơ động hoặc chuyển chế độ khẩn cấp.

### 6.3. Toàn vẹn mô hình, chống giả mạo và tính giải trình AI (AI Integrity & Transparency)
- **Kiểm tra toàn vẹn SHA-256 bắt buộc (`ppo/ppo_bridge.py` & `ppo/models/ppo_model_meta.json`):** Trước khi nạp chính sách `SPOR`, `PPOFleetBridge(..., verify_hashes=True)` kiểm tra khớp hợp đồng `uav_emergency_5g_sb3_v2` và đối chiếu **5 mã băm `SHA-256`** gồm:
  1. `spor_uav.zip` (trọng số mạng neural)
  2. `vecnorm_spor.pkl` (bộ chuẩn hóa quan sát)
  3. `uav_relay_env.py` (hằng số vật lý & kênh truyền)
  4. `spor_models.py` (kiến trúc mạng `SFE`)
  5. `uav_bs_env.py` (mô hình công suất đẩy cánh quạt)
  Nếu bất kỳ tệp nào bị sửa đổi trái phép hoặc sai lệch, hệ thống từ chối nạp mô hình.
- **Suy luận tất định & nhật ký kiểm chứng:** Chính sách suy luận ở chế độ đánh giá (`training = False`), xuất đầy đủ telemetry (tọa độ mục tiêu, vận tốc lệnh, công suất `power_w`, mức pin `battery_pct`, `ee_kbit_per_j`, trạng thái phản hồi NS-3) ra ROS 2 và CSV để hậu kiểm sau nhiệm vụ.

### 6.4. Công bằng thuật toán, quyền riêng tư và tuân thủ pháp lý Việt Nam
- **Công bằng & không thiên vị dữ liệu cá nhân:** Quyết định phân bổ PRB/OFDMA và liên kết người dùng chỉ dựa trên **vai trò khẩn cấp (`URLLC` cứu hộ vs `eMBB` dân sự)**, **trạng thái nhu cầu (`demand`)** và **chất lượng kênh vô tuyến (SNR/CQI)** — hoàn toàn không thu thập hay phân biệt danh tính, nhân khẩu học của người dùng.
- **Bảo mật tầng 5G:** Dựa trên kiến trúc chuẩn 3GPP 5G NR hỗ trợ ẩn danh thuê bao (`SUCI` / mã hóa `5G-AKA`), tránh lộ IMSI/vị trí thô như mạng thế hệ cũ.

> **[CẦN BỔ SUNG — Quy trình tuân thủ pháp lý tại Việt Nam khi triển khai thực tế]**
> - *Quy định cấp phép bay UAV/Flycam (Nghị định 36/2008/NĐ-CP, quy trình xin phép vùng bay khẩn cấp của Cục Tác chiến — Bộ Tổng Tham mưu / Bộ Quốc phòng khi ứng cứu thiên tai).*
> - *Quy định cấp phép sử dụng tạm thời tần số vô tuyến điện băng tần `3.5 GHz (n78)` trong tình huống khẩn cấp (Cục Tần số Vô tuyến điện — Bộ TT&TT).*
> - *Cơ chế xử lý dữ liệu vị trí/tọa độ nạn nhân tuân thủ Nghị định 13/2023/NĐ-CP về bảo vệ dữ liệu cá nhân (lưu trữ tối thiểu, tự động xóa sau chiến dịch cứu hộ).*

---

<a id="phan-7"></a>
## Phần 7. Kế hoạch phát triển tiếp theo, trình bày và phản biện (10 điểm)

### 7.1. Lộ trình phát triển tiếp theo (3 giai đoạn)

#### Giai đoạn 1 — Ngắn hạn (Mở rộng ngay trên nền tảng mô phỏng hiện có, trích từ `plan.md`)
1. **Bộ cấu hình đa kịch bản thiên tai (`configs/scenarios.json`) & bản đồ ngập nước:**
   - Mở rộng từ `suburban_flood_5km` (`5 × 5 km` đang chạy) sang `urban_flood_dense` (đô thị nhà cao tầng), `rural_flood` (**3GPP RMa**, vùng rộng `3.5 × 3.5 km`), `high_interference` (nguồn nhiễu đồng kênh), `severe_storm` (suy hao mưa **ITU-R P.838**, `50–100 mm/h`), và `sos_surge` (bão kết nối `80–150+` thiết bị).
   - Cập nhật `generate_realistic_map_assets.py` sinh lớp mặt nước ngập trong Gazebo (`urban_flood_world.sdf`, `rural_flood_world.sdf`).
2. **Nâng cấp nghiệp vụ cứu nạn & đối chứng đa công nghệ:**
   - Vòng đời bản tin SOS 2 chặng (`NO_SIGNAL → SOS_PENDING → SOS_DELIVERED`) trong `iot_network_node.py` khi cả Access và IAB Backhaul thông suốt.
   - Bổ sung mô-đun đối chứng `4G LTE` (`ns-3 lte`) và `Wi-Fi` (`ns-3 wifi`) ngay trong `uav_iot_5glena_server.cc`, tùy chọn UAV thứ 2 trung chuyển Multi-hop (`uav_2`), và script `scripts/benchmark_scenarios.py` xuất báo cáo ma trận tự động.

#### Giai đoạn 2 — Trung hạn (Thử nghiệm bán thực tế HITL & Nguyên mẫu phần cứng)
- Kết nối phần mềm điều khiển UAV thật (**PX4 / ArduPilot SITL → phần cứng thực**) thay thế lớp Gazebo thuần.
- Thử nghiệm phát sóng 5G thử nghiệm trên **SDR (USRP + OpenAirInterface / srsRAN)** phối hợp drone công nghiệp tải trọng lớn, kháng gió/mưa nhẹ; đánh giá thực tế tiêu hao pin và tầm phủ.

#### Giai đoạn 3 — Dài hạn (Triển khai thực tế & Mô hình vận hành)
- Hợp tác thử nghiệm với **nhà mạng viễn thông / đơn vị thông tin quân đội / Ban chỉ đạo PCTT địa phương** dưới mô hình **B2G hoặc PPP (hợp tác công - tư)** tích hợp sẵn bộ module UAV-gNB lên đội xe thông tin cơ động hiện có.

> **[CẦN BỔ SUNG — Dự toán nguồn lực, chi phí & đối tác triển khai]**
> - *Dự toán chi phí nguyên mẫu phần cứng (UAV công nghiệp, payload gNB/SDR nhẹ, module 5G IAB, pin dự phòng).*
> - *Mốc thời gian cụ thể theo từng tháng/quý (Tháng 1–3, 4–6, 7–12) và phân công vai trò từng thành viên trong đội thi.*
> - *Danh sách đối tác/cố vấn chuyên môn dự kiến kết nối để thử nghiệm thực địa.*

### 7.2. Cấu trúc bài thuyết trình gợi ý (Pitch Deck 8–10 slide)

| Slide | Nội dung trọng tâm | Tiêu chí chấm điểm tương ứng |
|---|---|---|
| **1. Mở đầu & Hook** | Ảnh/video thiên tai mất sóng + câu hỏi: *"Làm sao khôi phục 5G trong 15 phút khi xe COW bị chặn ngoài vùng ngập?"* | Bối cảnh VN (15đ) |
| **2. Vấn đề & Người dùng** | 3 nhóm người dùng (`URLLC` cứu hộ, `eMBB` dân, Chỉ huy) + số liệu `Xe trực tiếp` chỉ đạt **`0.25%` (`J=60`) / `0.04%` (`J=80`)** trên vùng lũ `5 × 5 km` (vs `80.95% / 73.83%` UAV+SPOR) | Bối cảnh + Người dùng (30đ) |
| **3. Giải pháp `WIC-2026`** | Kiến trúc phối hợp Xe 6×6 + UAV-gNB (`16e/4p`) + 5G IAB (`10 W / +24 dBi`) + Slicing `URLLC/eMBB` | Giải pháp 5G (15đ) |
| **4. Công nghệ lõi & Sáng tạo** | Sơ đồ **Split-UE + Massive MIMO `2×4×2` (16e/4p) + 2 Parallel Shadow Workers** (`18.65×` speedup) + đối chứng 4 bậc AI `SPOR` (`+14.0%` tốc độ vs `FP_center`) | Giải pháp + Sáng tạo (30đ) |
| **5. Demo Live / Video PoC** | Chạy **So Sánh Live** trên Web Dashboard (`Xe Trực Tiếp → SPOR UAV`) + Gazebo 3D | Demo/PoC (5đ) |
| **6. Tác động & AI có trách nhiệm** | Công bằng phủ sóng, tối ưu năng lượng `Zeng 2019`, HITL override, `SHA-256`, an toàn bay | Tác động + Đạo đức (25đ) |
| **7. Lộ trình & Mô hình triển khai** | Mở rộng đa kịch bản (`severe_storm`, `sos_surge`) → HITL SDR → Tích hợp đội xe cơ động | Kế hoạch phát triển (10đ) |

### 7.3. Bộ câu hỏi phản biện trọng tâm (Q&A với Ban Giám khảo)

1. **Hỏi:** *Kiến trúc Split-UE chỉ chạy full-stack cho 8 UE trọng tâm (`FG`), vậy kết quả với 72 UE nền (`BG`) có bị "ảo" không?*
   - **Gợi ý trả lời:** Không ảo. `FG = 8` chạy full-stack 3GPP từ ứng dụng UDP đến PHY/Channel **`ThreeGppUmaAvChannelConditionModel`** và **Massive MIMO `2×4×2` (16e/4p)** thật (giữ ổn định bằng **Sticky FG `1600 m / +350 m`** + lọc gói cũ `g_slotResetSimTime` và gắn rõ nhãn nguồn `5G_LENA_MEASURED` vs `BG_ANALYTICAL`); còn tải của UE nền được **tiêm trực tiếp vào MAC Scheduler của 5G-LENA** qua `NrMacSchedulerNs3::SetDlNotchedRbgMask()` (chiếm **`88/106 RBG`** ở `verify_system.py` `J=60`; `84.1/106 RBG` ở benchmark SISO `J=80`) và **tiêm nhiễu nền IoT vào PHY** qua `NrUePhy::SetNoiseFigure()` (**`+3.86 dB`** ở `verify_system.py` `J=60`; `+2.93 dB` ở SISO `J=80`). Thời gian tính bản MIMO `16e/4p` đạt **`92.3 ms`** (**`104.5 ms`** khi chạy song song 2 Worker), vẫn nằm gọn trong chu kỳ `150 ms` của ROS 2 (tăng tốc `11.98×–18.65×` so với bản nguyên khối SISO). Khi cần benchmark offline không cần real-time, chỉ cần đặt `--fg-users=80`.

2. **Hỏi:** *Thời lượng pin UAV hạn chế (thường 25–40 phút), khi hết pin vùng phủ sóng lại mất thì xử lý thế nào?*
   - **Gợi ý trả lời:** Trong hệ thống đã mô hình hóa công suất đẩy cánh quạt (*Zeng et al., 2019*) để tối ưu năng lượng bay (`ee_kbit_per_j`) và hỗ trợ cơ chế quay về Helipad trên xe để hạ cánh an toàn. Trong triển khai thực tế tại bãi chỉ huy có xe 6×6 đi kèm nguồn điện/pin thay thế, giải pháp vận hành theo cơ chế **luân phiên thay pin hoặc cấp nguồn qua dây dẫn nhẹ (tethered UAV)** khi UAV hoạt động gần xe, hoặc triển khai cặp 2 UAV thay phiên nhau.

3. **Hỏi:** *Trong điều kiện bão lũ có mưa to và gió lớn, UAV bay được không và sóng 3.5 GHz có bị suy hao mạnh không?*
   - **Gợi ý trả lời:**
     - Về sóng vô tuyến: Băng tần **Sub-6 GHz (`n78`, `3.5 GHz`)** chịu suy hao mưa ít hơn rất nhiều so với sóng mmWave (`28 GHz`). Trong lộ trình GĐ 4–5 của `plan.md`, nhóm đã thiết kế kịch bản `severe_storm` mô phỏng trực tiếp suy hao mưa chuẩn **ITU-R P.838 (`50–100 mm/h`)** để kiểm chứng.
     - Về bay thực tế: UAV ứng cứu thiên tai không bay xuyên tâm mắt bão mà cất cánh ngay trong **"giờ vàng ngay sau bão tan / trong vùng ngập lụt chia cắt"**, sử dụng khung UAV công nghiệp chuẩn kháng nước/kháng gió (IP54+, chịu gió cấp 6–7).

4. **Hỏi:** *Tại sao không dùng luôn vệ tinh Starlink/NTN phát thẳng xuống điện thoại người dân cho đơn giản?*
   - **Gợi ý trả lời:** Vệ tinh NTN rất hữu ích cho **đường truyền dẫn ngược (Backhaul)** và đó chính là lý do **Xe thông tin 6×6** trong mô hình của nhóm có trang bị chảo **5G NTN**! Tuy nhiên, điện thoại phổ thông của đa số người dân trong nhà hoặc khu che khuất khó thu sóng vệ tinh trực tiếp ở băng thông cao. Dùng **UAV-gNB phát 5G NR n78** tại tầm thấp `50–100 m` làm lớp Access kết hợp **IAB + NTN trên xe** là mô hình bổ trợ tối ưu nhất.

5. **Hỏi:** *Tại sao lại dùng AI (`SPOR`) thay vì cho UAV bay cố định ở giữa bản đồ `(2500, 2500 m)`?*
   - **Gợi ý trả lời:** Trong thảm họa vùng lũ liên xã **`5 × 5 km`**, người dân và đội cứu hộ không đứng yên tại tâm bản đồ mà **tập trung theo 1–2 cụm xã ngập lụt và di chuyển liên tục** (Maxwell–Boltzmann $v_{\mathrm{rms}} = 4.0\text{–}4.5\text{ m/s}$ + nhu cầu Poisson). Đối chứng 4 bậc trực tiếp trên `5G-LENA` (pha xác lập `t ≥ 25`, 5 tập × `J=60`) cho thấy UAV đứng yên ở tâm **`FP_center (2500, 2500)`** đạt `81.62%` / `70.10 Mbps` / `SNR 17.2 dB` / `Dist 1449.8 m`, trong khi **`SPOR`** bay bám cụm đạt **`84.22%`** / **`79.92 Mbps` (+14.0%)** / **`SNR 22.0 dB`** / **`Dist 1355.3 m`** / **`Delay 8.68 ms`**, đồng thời giữ vững tuyến Backhaul về xe ở **`(600, 600 m)`** *(ngoài ra trên tập tiền chuẩn hóa `ppo/results/evaluation.json`, `SPOR` đạt `64.94%` vs `FP` `39.26%`)*.

---

<a id="phan-8"></a>
## Phần 8. Demo / PoC: Mô phỏng, thử nghiệm hoặc nguyên mẫu (5 điểm)

### 8.1. Mức độ sẵn sàng của PoC hiện tại
Dự án đã có **PoC đồng mô phỏng 4 lớp chạy thực thời gian thực** (không phải slide tĩnh hay giả lập mockup), có thể chạy trên Ubuntu Host hoặc đóng gói `Docker` (`docker compose up --build`), đồng thời hỗ trợ chia tải `5G-LENA` sang máy thứ 2 qua LAN.

### 8.2. Quy trình kiểm tra trước giờ Demo (Pre-flight Checklist)
1. **Build ROS 2 workspace** (nếu thư mục `ros2_ws/install/` chưa được build trên máy trình diễn):
   ```bash
   source /opt/ros/humble/setup.bash
   cd /home/doantuyen/WIC-2026/ros2_ws
   colcon build --packages-select uav_iot_relay
   cd ..
   ```
2. **Chạy kiểm thử toàn vẹn hệ thống đầu-cuối (`Gazebo SDF` + `SHA-256 SPOR` + `5G-LENA Split-UE`):**
   ```bash
   python3 scripts/verify_system.py
   ```
3. **Khởi động toàn bộ hệ thống Live (Gazebo 3D + ROS 2 + 5G-LENA + Web Dashboard):**
   ```bash
   bash scripts/start_live.sh
   # Hoặc chế độ không mở cửa sổ Gazebo GUI nếu máy trình diễn yếu / qua SSH:
   # HEADLESS=true bash scripts/start_live.sh
   ```
4. **Mở giao diện điều khiển:** `http://localhost:8080`.
5. *(Dự phòng rủi ro khi thuyết trình):* Quay sẵn 1 video màn hình dài ~2 phút ghi lại trọn vẹn quá trình **So Sánh Live** trên Gazebo 3D + Web Dashboard để phát ngay nếu máy chiếu/mạng gặp sự cố.

### 8.3. Kịch bản Demo Live 3–5 phút trước Ban Giám khảo

| Thời gian | Thao tác thực hiện trên Demo | Điểm nhấn cho Ban Giám khảo quan sát |
|---|---|---|
| **0:00 – 0:45** | Mở song song cửa sổ **Gazebo 3D** và **Web Dashboard (`:8080`)**; chỉ rõ **Xe thông tin 6×6** tại góc `(600, 600 m)`, **UAV-gNB** (gắn mảng phẳng **`16` anten `2×4×2`**) trên Helipad `(875, 875 m)`, bản đồ ngập lụt liên xã `5 × 5 km` (`1:25`, nhà `2.8–8.4 m`, `10` vùng ngập, `96` cây xanh) và vòng phủ **`Phủ 5dB` / `Lõi 15dB`**. | Thấy PoC đồng mô phỏng 3D + mạng 5G chạy thật, có phân tách `URLLC` (cứu hộ) và `eMBB` (dân). |
| **0:45 – 1:30** | Chỉnh tải lên `J = 60` hoặc `80` user, bấm **`▶ Chạy So Sánh Live (30s/pha)`**. Pha 1 chạy **`🚚 Xe Phát Trực Tiếp`**: chỉ rõ UAV hạ cánh ở Helipad, vòng phủ `Xe 25m` chỉ **`R_5dB ≈ 487 m`**, chỉ số $R_s$, thông lượng, delay trên Dashboard rất thấp. | Chứng minh trực quan điểm nghẽn thực tế của xe phát sóng cơ động truyền thống. |
| **1:30 – 2:30** | Hệ thống tự chuyển sang Pha 2 **`🚀 SPOR (UAV 5G NR)`**: chỉ UAV tự động cất cánh trên Gazebo 3D, bay vào cụm xã ngập lụt; quan sát vòng phủ mở rộng **`~2.2 km`**, đồ thị $R_s(t)$ vọt lên, bảng **`📡 Động Cơ 5G-LENA Full-Stack`** (`FG=8`, `MIMO 2×4×2`, `RBG`, `IoT +dB`, `Delay`, `PDR`, `compute_ms ~92 ms`), dòng **`Đối Chứng Song Song (NS-3 #2 · Xe 25m)`** và trạng thái **5G IAB Backhaul (`353–467 Mbps`)**. | Chứng minh hiệu quả vượt trội của UAV-gNB + AI `SPOR` + 5G-LENA real-time. |
| **2:30 – 3:30** | Tải nhanh **`⬇ Tải CSV Chi Tiết`** / **`⬇ Tải CSV Tóm Tắt`** (luôn hiển thị và tải được ngay cả khi đang chạy; hoặc **`⬇ Tải CSV Đa Tập`** ở mục Benchmark); thử bấm nút **`Manual`** và click một điểm trên bản đồ để chứng minh **Human-in-the-Loop**, sau đó bấm **`Hạ cánh`** để cho thấy quy trình hạ cánh an toàn về Helipad. | Thể hiện tính minh bạch số liệu và **AI có trách nhiệm / an toàn bay**. |

### 8.4. Tài nguyên ảnh, slide & số liệu minh chứng có sẵn để gắn vào Báo cáo / Slide
Các biểu đồ, bộ slide và tệp kết quả đã được sinh sẵn trong repository:
- [WIC_2026_Slide_Ky_Thuat.pdf](WIC_2026_Slide_Ky_Thuat.pdf) & [WIC_2026_Slide_Ky_Thuat.html](WIC_2026_Slide_Ky_Thuat.html) — Bộ slide thuyết trình kỹ thuật tối giản 15 trang (PDF & HTML5 tương tác).
- [split_ue_benchmark_chart.png](comparison_results/split_ue_benchmark_chart.png) — Biểu đồ thời gian xử lý & hệ số tăng tốc `Monolithic` vs `Split-UE`.
- [comparison_vehicle_vs_uav.png](comparison_results/comparison_vehicle_vs_uav.png) — Biểu đồ đối chứng trực tiếp Xe Quân Sự vs UAV-gNB `SPOR` qua các mật độ user.
- [convergence_curves.png](ppo/results/convergence_curves.png) — Đường cong hội tụ huấn luyện `SPOR` so với `PPO`, `DDPG`, `FP`.
- [ppo_trajectories.png](ppo/results/ppo_trajectories.png) — Quỹ đạo bay 3D tối ưu của `SPOR` bám cụm user di động.
- [scalability_and_demand.png](ppo/results/scalability_and_demand.png) — Đánh giá khả năng mở rộng theo mật độ user (`20–80`) và xác suất nhu cầu (`0.2–0.8`).
- [split_ue_benchmark.json](comparison_results/split_ue_benchmark.json), [comparison_summary.csv](comparison_results/comparison_summary.csv) & [wic2026_live_summary_2026-12-20T08-19-56.csv](wic2026_live_summary_2026-12-20T08-19-56.csv) — Dữ liệu thô phục vụ kiểm chứng và vẽ lại biểu đồ nếu cần.
