# Automated Valet Parking (AVP) – Phát triển thuật toán lập kế hoạch đường đi

Dự án thực tập **Intern Automotive** – Automated Valet Parking.

**Nhánh phát triển:** [`feature/reverse-parking`](https://github.com/dihon1701/Intern-Automotive---AVP-Parking/tree/feature/reverse-parking)  
**Mốc thuật toán:** [R8 – `fe360c2`](https://github.com/dihon1701/Intern-Automotive---AVP-Parking/commit/fe360c2bb9605c3e86d1a8edde0f996549e84590)

## 1. Giới thiệu dự án

Mục tiêu của dự án là xây dựng một hệ thống lập kế hoạch đường đi cho xe tự động đỗ vào ô được chỉ định. Từ vị trí xuất phát (Drop-off), hệ thống tính toán đường đi phù hợp với động học xe, tránh vật cản tĩnh và đưa xe đến vị trí, hướng đỗ yêu cầu.

Phiên bản hiện tại là một Proof of Concept (PoC) sử dụng ROS 2 và RViz2, hỗ trợ:

- Chọn vị trí xuất phát tại một trong hai vùng Drop-off và chọn ô đỗ mục tiêu.
- Thay đổi các ô đỗ bị chiếm dụng để tạo vật cản tĩnh.
- **Forward Parking:** xe chỉ di chuyển tiến để đỗ.
- **Reverse Parking:** xe có thể tiến/lùi khi tìm đường và kết thúc bằng thao tác lùi vào ô đỗ.
- Làm mượt đường đi, so sánh đường gốc (Baseline) và đường tối ưu (Optimized).
- Mô phỏng chuyển động theo đường đi, hiển thị vị trí, hướng, vận tốc mô phỏng, góc lái và các chỉ số chất lượng đường đi trên RViz2.

Bản đồ Lanelet2 AVP V1 gồm 10 road lanelet, 12 ô đỗ vuông góc và hai vùng Drop-off. Kịch bản mặc định có các ô P02, P04, P08, P11 bị chiếm dụng.

## 2. Ý tưởng phát triển thuật toán

Ở giai đoạn đầu, dự án nghiên cứu mô phỏng MetaDrive, chuyển đổi bản đồ sang Lanelet2 và tìm tuyến đường trên road lanelet. Để tập trung vào bài toán đỗ xe, giai đoạn hiện tại sử dụng bản đồ Lanelet2 được tạo trực tiếp, thay vì phụ thuộc vào quá trình chuyển đổi từ MetaDrive.

Thuật toán được phát triển trên nền Hybrid A*, kết hợp những ý tưởng tham khảo từ mã nguồn freespace planning của Autoware như cách xây dựng trạng thái tìm kiếm, chi phí chuyển động, heuristic khoảng cách, motion primitive và kết nối giải tích Reeds–Shepp.

Đây là **triển khai AVP độc lập lấy cảm hứng từ Autoware**, không phải bản sao toàn bộ Autoware planner và chưa tích hợp trực tiếp vào hệ thống Autoware.

| Thành phần | Vai trò trong bài toán AVP |
|---|---|
| Lanelet2 / Global Planning | Biểu diễn bản đồ, tìm tuyến đường và khu vực tiếp cận ô đỗ. |
| Kinematic Bicycle Model | Tính chuyển động xe theo pose, góc lái, chiều dài cơ sở và quãng đường. |
| Hybrid A* | Tìm đường trong không gian trạng thái gồm vị trí và hướng xe, có xét khả năng chuyển động của ô tô. |
| Reeds–Shepp / Analytic Expansion | Thử kết nối giải tích đến đích bằng các đoạn thẳng và cung tròn; kiểm tra chính sách tiến/lùi và va chạm trước khi chấp nhận. |
| Steering-aware Search / Distance Heuristic | Cải thiện đánh giá trạng thái tìm kiếm và chất lượng góc lái; sử dụng ý tưởng chi phí và heuristic từ Autoware. |
| Forward/Reverse Search | Mở rộng tìm kiếm để hỗ trợ cả chuyển động tiến và lùi trong Reverse Parking. |
| Continuous Collision Checking | Kiểm tra footprint xe đối với vật cản và vùng được phép di chuyển dọc theo đường đi, không chỉ tại các waypoint. |
| Path Smoothing | Tối ưu cục bộ các cung chuyển động bằng SciPy, giảm biến thiên độ cong và góc lái; kiểm chứng ứng viên trước khi sử dụng. |

### Luồng xử lý

```mermaid
flowchart TD
    A["RViz2: chọn Drop-off, ô đỗ, chế độ và vật cản"] --> B["Tạo Planning Request từ Lanelet2 và trạng thái xe"]
    B --> C{"Parking Mode"}
    C -->|"Forward"| D["Steering-aware Hybrid A* và các nhánh fallback"]
    C -->|"Reverse"| E["Hybrid A* hỗ trợ tiến/lùi"]
    D --> F["Kiểm tra động học, va chạm và đích đến"]
    E --> F
    F --> G["Baseline Path hợp lệ"]
    G --> H{"Bật Path Smoothing?"}
    H -->|"Có"| I["Tối ưu theo chế độ và kiểm chứng ứng viên"]
    H -->|"Không"| J["Baseline"]
    I -->|"Cải thiện hợp lệ"| K["Optimized"]
    I -->|"Không cải thiện hoặc hết thời gian"| J
    J --> L["Lựa chọn đường đi, hiển thị và playback"]
    K --> L
    G -.->|"Đường tham chiếu"| L
```

Ở chế độ Reverse Parking, R8 giới hạn vùng di chuyển thành hợp của road lanelet và ô đỗ được nhiệm vụ cấp quyền. Toàn bộ footprint an toàn của xe phải nằm trong vùng này. Chính sách Forward Parking trước đó được giữ nguyên. Quy tắc hình học trên không đồng nghĩa với việc đã kiểm chứng đầy đủ hướng lưu thông của từng lanelet.

## 3. Cấu trúc thư mục tổng quát

```text
Intern-Automotive---AVP-Parking/
├── docs/                       # Thiết kế, kiểm chứng, handoff kỹ thuật
├── experiments/                # Demo thuật toán, benchmark, RViz2
│   ├── interactive_planning/    # Demo hiện tại: forward/reverse và playback
│   ├── path_quality/            # Phân tích chất lượng đường đi
│   ├── path_smoothing/          # Các thử nghiệm tối ưu đường đi
│   ├── phase6/                  # Thực nghiệm topology bản đồ trước đây
│   └── vehicle_pose_demo/       # Demo pose xe ROS2 giai đoạn đầu
├── map_conversion/             # Pipeline chuyển MetaDrive → Lanelet2
├── patches/                    # Bản vá MetaDrive
├── planning/                   # Global route planner giai đoạn đầu
├── ros2_ws/src/
│   ├── avp_planning_core/      # THUẬT TOÁN AVP CHÍNH
│   ├── avp_planning/           # ROS2 nodes, adapters, cấu hình, hiển thị
│   ├── avp_rviz_plugins/       # Panel điều khiển và trạng thái trên RViz2
│   ├── avp_interfaces/         # ROS2 messages
│   ├── avp_map_visualizer/     # Hiển thị bản đồ/xe giai đoạn trước
│   └── avp_bridge/             # Cầu nối MetaDrive–ROS2 giai đoạn trước
├── scripts/map_generation/     # Script tạo bản đồ Lanelet2 AVP V1
├── simulation/
│   ├── maps/                   # Bản đồ OSM và kịch bản
│   └── metadrive/              # Thành phần mô phỏng MetaDrive cũ
└── .gitignore
```

### Các module thuật toán chính

Đường dẫn: [`ros2_ws/src/avp_planning_core/avp_planning_core/`](ros2_ws/src/avp_planning_core/avp_planning_core/)

| Thư mục | Trách nhiệm |
|---|---|
| `models/`, `config/` | Kiểu dữ liệu và cấu hình planning. |
| `map/`, `mission/`, `scenario/` | Xử lý Lanelet2, xác định mục tiêu và xây dựng yêu cầu planning. |
| `kinematics/`, `collision/` | Động học xe, footprint, va chạm và vùng di chuyển. |
| `global_planner/` | Tìm tuyến đường tổng thể trên map. |
| `parking_planner/` | Hybrid A*, Reeds–Shepp, heuristic, motion cost. |
| `path_smoothing/` | Làm mượt và đánh giá đường Baseline/Optimized. |
| `planning/`, `validation/` | Điều phối planning, quản lý kết quả và kiểm chứng path. |

### Các file nên đọc trước

| File (đường dẫn tương đối đến core) | Vai trò |
|---|---|
| [`parking_planner/steering_aware_hybrid_astar_planner.py`](ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/steering_aware_hybrid_astar_planner.py) | Hybrid A* cải tiến cho Forward Parking. |
| [`parking_planner/bidirectional_hybrid_astar_planner.py`](ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/bidirectional_hybrid_astar_planner.py) | Hybrid A* hỗ trợ tiến/lùi. |
| [`parking_planner/reeds_shepp_solver.py`](ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/reeds_shepp_solver.py) | Giải bài toán Reeds–Shepp. |
| [`collision/collision_geometry.py`](ros2_ws/src/avp_planning_core/avp_planning_core/collision/collision_geometry.py) | Footprint, vật cản và chính sách drivable region. |
| [`path_smoothing/local_arc_optimizer.py`](ros2_ws/src/avp_planning_core/avp_planning_core/path_smoothing/local_arc_optimizer.py) | Tối ưu đường chỉ tiến. |
| [`path_smoothing/bidirectional_local_arc_optimizer.py`](ros2_ws/src/avp_planning_core/avp_planning_core/path_smoothing/bidirectional_local_arc_optimizer.py) | Tối ưu đường có tiến/lùi, bảo toàn điểm đổi chiều và kiểm chứng ứng viên. |
| [`planning/runtime_planning_pipeline.py`](ros2_ws/src/avp_planning_core/avp_planning_core/planning/runtime_planning_pipeline.py) | Điều phối tìm đường, kiểm chứng và làm mượt. |
| [`planning/runtime_planning_session.py`](ros2_ws/src/avp_planning_core/avp_planning_core/planning/runtime_planning_session.py) | Quản lý kết quả và lựa chọn đường để playback. |

Demo chính nằm tại [`experiments/interactive_planning/`](experiments/interactive_planning/), tham số tại [`ros2_ws/src/avp_planning/config_interactive/`](ros2_ws/src/avp_planning/config_interactive/) và bản đồ tại [`simulation/maps/avp_parking_v1/`](simulation/maps/avp_parking_v1/).

## 4. Hướng dẫn chạy thuật toán trên ROS 2/RViz2

### 4.1. Môi trường

Môi trường đã được sử dụng trong quá trình phát triển:

- Ubuntu 24.04 (WSL2 trên Windows, có hỗ trợ giao diện đồ họa).
- ROS 2 Jazzy, RViz2, Lanelet2 Python.
- Python 3.12; các thư viện NumPy, SciPy, Shapely và PyYAML.
- Git, colcon, CMake, trình biên dịch C++17 và Qt5 Widgets để biên dịch RViz2 plugin.

Không cần chạy MetaDrive hoặc Autoware để sử dụng demo R8.

Sau khi cài đặt ROS 2 Jazzy cùng các dependency, có thể kiểm tra nhanh môi trường:

```bash
source /opt/ros/jazzy/setup.bash
python3 --version
python3 -c "import rclpy, lanelet2, numpy, scipy, shapely, yaml; print('Python dependencies: OK')"
ros2 pkg prefix rviz2
command -v colcon
```

Nếu thiếu các thư viện Python hệ thống trên Ubuntu 24.04, cài đặt bằng:

```bash
sudo apt update
sudo apt install python3-numpy python3-scipy python3-shapely python3-yaml
```

Cần cài ROS 2 Jazzy, RViz2, Lanelet2 và toolchain ROS2/C++ trước khi tiếp tục. Có thể sử dụng rosdep để giải quyết dependency của package nếu môi trường đã được cấu hình rosdep; Qt5 development headers cũng cần có để biên dịch panel.

### 4.2. Lấy nhánh phát triển thuật toán

Nếu chưa có repository:

```bash
git clone --branch feature/reverse-parking --single-branch \
  https://github.com/dihon1701/Intern-Automotive---AVP-Parking.git \
  Automated-Valet-Parking-Dev

cd Automated-Valet-Parking-Dev
git log -1 --oneline
```

Nếu đã có repository phát triển ở thư mục quen thuộc thì dùng trực tiếp:

```bash
cd ~/Automated-Valet-Parking-Dev
git branch --show-current
git log -1 --oneline
```

Checkpoint thuật toán được kiểm chứng là `fe360c2`. Nếu sau này có thêm commit tài liệu hoặc phát triển, kết quả HEAD có thể khác. Để tái lập chính xác mốc cũ, có thể checkout commit đó trong một bản clone riêng sạch.

### 4.3. Build RViz2 plugin (chỉ cần khi chưa có bản build phù hợp)

Tại thư mục gốc của repository, trong terminal đã source ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
BUILD="$HOME/avp_builds/avp_r8_readme"
mkdir -p "$BUILD"

colcon --log-base "$BUILD/log" build \
  --base-paths ros2_ws/src/avp_rviz_plugins \
  --packages-select avp_rviz_plugins \
  --build-base "$BUILD/build" \
  --install-base "$BUILD/install"

source "$BUILD/install/local_setup.bash"
ros2 pkg prefix avp_rviz_plugins
```

Bản build này đặt ngoài repository để tránh đưa file biên dịch vào Git. Với môi trường đã có bản plugin R8 tương thích, có thể bỏ qua bước build và source đúng thư mục install của bản đó ở terminal RViz2.

### 4.4. Terminal 1 – Khởi động Interactive Planning Node

Mở terminal tại thư mục gốc của repository (ví dụ: `~/Automated-Valet-Parking-Dev`).

```bash
cd ~/Automated-Valet-Parking-Dev

source /opt/ros/jazzy/setup.bash

export ROS_DOMAIN_ID=199
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD/experiments/interactive_planning:$PWD/ros2_ws/src/avp_planning_core:$PWD/ros2_ws/src/avp_planning${PYTHONPATH:+:$PYTHONPATH}"

python3 -u experiments/interactive_planning/interactive_planning_node.py
```

Node này nạp bản đồ, tạo yêu cầu planning, gọi thuật toán và cung cấp dịch vụ ROS2 để điều khiển trên RViz2. Giữ terminal này chạy.

### 4.5. Terminal 2 – Khởi động RViz2

Mở terminal khác tại cùng thư mục repository:

```bash
cd ~/Automated-Valet-Parking-Dev

source /opt/ros/jazzy/setup.bash
source "$HOME/avp_builds/avp_r8_readme/install/local_setup.bash"

export ROS_DOMAIN_ID=199
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

ros2 pkg prefix avp_rviz_plugins
rviz2 -d "$PWD/experiments/interactive_planning/drop_off_interactive.rviz"
```

**Lưu ý:** Nếu sử dụng lại bản plugin R8 đã build trong môi trường phát triển ban đầu, thay dòng source plugin bằng:

```bash
source "$HOME/avp_builds/r88_reverse_smoothing_panel_WsmSC1/install/local_setup.bash"
```

Tên thư mục trên là của bản build đã dùng để kiểm chứng R8, không phải đường dẫn bắt buộc trên máy mới.

Hai terminal phải dùng chung `ROS_DOMAIN_ID`. Có thể thay 199 bằng một domain chưa được sử dụng, nhưng phải thay đồng nhất ở cả hai terminal. Nếu repository nằm ở thư mục khác, điều chỉnh các lệnh `cd` tương ứng. Dừng các phiên interactive node/RViz2 cũ trước khi chạy lại.

### 4.6. Sử dụng giao diện

1. Chọn ô đỗ mục tiêu; có thể chỉnh các ô bị chiếm dụng bằng **Edit Obstacles**.
2. Chọn hoặc thiết lập start pose hợp lệ tại vùng Drop-off. Hai pose tham chiếu là (4, 8, 0°) và (30.5, 12, −180°), tính theo tâm trục sau.
3. Trong **Parking Options**, chọn **Forward Parking** hoặc **Reverse Parking**.
4. Bật **Enable Path Smoothing** nếu muốn so sánh đường gốc và đường tối ưu.
5. Nhấn **Plan Path**, đợi trạng thái **READY**. Nếu không có đường hợp lệ, không phát lại chuyển động; kiểm tra lý do thất bại.
6. Chọn **Baseline** hoặc **Optimized** tại panel Vehicle State khi playback cho phép. Optimized chỉ khả dụng khi ứng viên đạt các điều kiện kiểm chứng.
7. Nhấn **Start / Resume** để mô phỏng xe đi theo đường; dùng **Pause**, **Reset** hoặc **Replay** để điều khiển.

| Màu trên RViz2 | Ý nghĩa |
|---|---|
| Xanh lá | Đoạn tiến của đường đang được chọn. |
| Cam | Đoạn lùi của đường đang được chọn. |
| Đỏ (điểm trên path) | Cusp – điểm đổi chiều tiến/lùi. |
| Xám | Đường còn lại để tham chiếu, nếu có. |

Khi tắt smoothing hoặc không tìm được cải thiện khả thi, hệ thống có thể sử dụng Baseline đã qua kiểm chứng. Chuyển đổi Baseline/Optimized không yêu cầu chạy lại planner.

Nếu RViz2 không thấy dữ liệu, kiểm tra terminal node, kiểm tra hai terminal đã dùng cùng domain và chạy `ros2 service list` trong môi trường đã source ROS. Nếu không nạp được panel, kiểm tra kết quả `ros2 pkg prefix avp_rviz_plugins` và bản build plugin.

## 5. Kết quả kiểm chứng tại mốc R8

| Hạng mục | Kết quả |
|---|---|
| Reverse Planning trên vùng di chuyển giới hạn | 16/16 kịch bản có đường hợp lệ theo các điều kiện kiểm chứng. |
| Reverse Smoothing | 16/16 đường tối ưu đạt điều kiện chấp nhận trong benchmark. |
| Steering Total Variation (Reverse) | Giảm trung bình khoảng 36.93%, trong khoảng 17.88–58.08% trên 16 kịch bản. |
| Forward Regression so với S8 | 6/6 trường hợp giống đường đi và chỉ số steering của phiên bản đối chứng (smoothing tắt). |
| ROS2/RViz2 | Đã kiểm thử runtime và xác nhận hiển thị, chọn đường và playback trong các trường hợp được ghi nhận. |

Ví dụ: Reverse Parking từ DROP_OFF_01 đến P03.

| Chỉ số | Baseline | Optimized |
|---|---:|---:|
| Chiều dài (m) | 23.627 | 23.819 |
| Max steering jump (°) | 80.214 | 21.508 |
| Steering total variation (°) | 280.749 | 134.876 |
| Steering count (ngưỡng 2°) | 5 | 3 |

Các số liệu trên lấy từ các đợt kiểm chứng đã thực hiện trong quá trình phát triển R8 với bản đồ AVP V1 và vật cản tĩnh mặc định. Benchmark baseline/smoothing và hồi quy Forward là các nhóm kiểm thử riêng; không hàm ý toàn bộ bài kiểm thử ROS2 trước đó đã được chạy lại sau mọi thay đổi cuối.

Tài liệu thiết kế và các handoff đã commit nằm trong [`docs/`](docs/). Log và CSV kiểm chứng R8 chi tiết được lưu riêng trong môi trường phát triển; không phải tất cả đã được đưa lên GitHub.

## 6. Phạm vi hiện tại và hướng phát triển

Phiên bản này tập trung vào lập kế hoạch đường đi hình học và mô phỏng playback trong bãi đỗ có vật cản tĩnh. Các kết quả không phải chứng nhận an toàn cho xe thật, không bảo đảm tối ưu toàn cục hay khả năng tìm được đường trong mọi tình huống.

Các hướng tiếp theo:

- Phát triển Vehicle Retrieval/Unparking: lập đường từ ô đỗ đến vị trí Pickup được yêu cầu.
- Nghiên cứu tích hợp hệ thống planning với Autoware.
- Phát triển và kiểm chứng điều khiển bám đường, lập kế hoạch vận tốc, xử lý vật cản động và vận hành thực tế.

