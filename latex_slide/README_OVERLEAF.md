# Hướng dẫn biên dịch Slide LaTeX trên Overleaf (`PBL3_MMT_LaTeX_Slide.zip`)

Bộ mã nguồn LaTeX Beamer này được thiết kế chuẩn tỷ lệ `16:9` (22 slides) theo đúng form mẫu `PBL3_MMT_LaTeX_Slide`, cập nhật toàn diện cho hệ thống hiện tại (**Gazebo Sim 8 + ROS 2 + C++ NS-3 + Stable-Baselines3 `ASPOR`**).

## Cách biên dịch trên Overleaf (1 chạm)
1. Truy cập [Overleaf](https://www.overleaf.com/), chọn **New Project** $\rightarrow$ **Upload Project**.
2. Tải lên tệp **`PBL3_MMT_LaTeX_Slide.zip`**.
3. Trình biên dịch mặc định của Overleaf là **`pdfLaTeX`** (đã khai báo sẵn `% !TEX program = pdflatex` ở dòng đầu `main.tex`). Nhấn **Recompile** để xuất bản PDF 22 trang hoàn chỉnh.

## Cấu trúc bên trong gói `.zip`
- `main.tex`: Toàn bộ mã nguồn 22 slides Beamer (bảng màu Navy/Mint, sơ đồ khối TikZ, hộp công thức toán học, bảng đối chứng định lượng).
- `figures/fig_a2g_coverage.png`: Minh họa mở rộng miền phủ sóng A2G 15 dB theo độ cao UAV (Slide 7).
- `figures/fig_env_map.png`: Bản đồ vệ tinh khu đô thị thảm họa mở rộng `280m × 280m` đồng bộ Gazebo 3D (Slide 13).
- `figures/fig_dashboard_live.png`: Giao diện trung tâm điều hành trực tuyến Web Live Dashboard `:8080` (Slide 13).
- `figures/fig_trajectories_compare.png`: Quỹ đạo 3D và phân bổ liên kết OFDMA giữa `SPOR` (Baseline) và `ASPOR` (Đề xuất) (Slide 15).
- `figures/fig_convergence_vn.png`: Đường cong hội tụ tốc độ OFDMA và tỷ lệ phục vụ $R_s$ qua 3.000 tập huấn luyện (Slide 16).
- `figures/fig_scalability_vn.png`: Khả năng mở rộng theo quy mô User $J \in \{20, 30, 40, 60, 80\}$ (Slide 17).
- `figures/fig_energy_tradeoff_vn.png`: Hiệu suất năng lượng (`Mbit/J`) và khoảng cách phục vụ trung bình $\bar{d}$ (Slide 19).
