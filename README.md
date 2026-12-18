# Automated Valet Parking (AVP)

Repository này lưu trữ quá trình nghiên cứu và phát triển hệ thống
**Automated Valet Parking (AVP)**, tích hợp **MetaDrive**, **Lanelet2**,
**ROS 2 Jazzy** và các thành phần thử nghiệm về điều khiển, trực quan
hóa bản đồ và lập kế hoạch đường đi.

> **Trạng thái dự án:** Đây là dự án nghiên cứu và phát triển
> (prototype). Repository bao gồm pipeline chuyển đổi bản đồ, tích hợp
> ROS 2, các thử nghiệm mô phỏng và mã nguồn thử nghiệm cho
> planning/visualization. Dự án chưa phải một hệ thống xe tự hành hoàn
> chỉnh sẵn sàng triển khai thực tế.

## Mục lục

-   [1. Tổng quan dự án](#1-tổng-quan-dự-án)
-   [2. Cấu trúc repository](#2-cấu-trúc-repository)
-   [3. Môi trường phát triển](#3-môi-trường-phát-triển)
-   [4. Pipeline chuyển đổi MetaDrive sang
    Lanelet2](#4-pipeline-chuyển-đổi-metadrive-sang-lanelet2)
-   [5. ROS 2 workspace](#5-ros-2-workspace)
-   [6. Kết nối MetaDrive với ROS 2](#6-kết-nối-metadrive-với-ros-2)
-   [7. Trực quan hóa bản đồ và phương
    tiện](#7-trực-quan-hóa-bản-đồ-và-phương-tiện)
-   [8. Thử nghiệm Vehicle Pose](#8-thử-nghiệm-vehicle-pose)
-   [9. Global Route Planning
    prototype](#9-global-route-planning-prototype)
-   [10. MetaDrive source patch](#10-metadrive-source-patch)
-   [11. Kết quả kiểm thử và giới hạn](#11-kết-quả-kiểm-thử-và-giới-hạn)
-   [12. Quy trình chạy tổng quát](#12-quy-trình-chạy-tổng-quát)

## 1. Tổng quan dự án

Các công việc trong repository được chia thành những nhóm chính:

1.  **Chuyển đổi bản đồ:** trích xuất hình học đường/làn từ MetaDrive,
    phân loại lane, xây dựng Lanelet2 Lanelet và Area cho khu vực đỗ xe,
    phân tích topology, xuất bản đồ OSM và kiểm tra tính hợp lệ.
2.  **Tích hợp ROS 2:** xây dựng các package, interface và node phục vụ
    trao đổi lệnh điều khiển, trạng thái phương tiện và dữ liệu trực
    quan hóa.
3.  **Kết nối mô phỏng:** trao đổi dữ liệu điều khiển và trạng thái giữa
    MetaDrive và ROS 2 thông qua TCP trên máy local.
4.  **Trực quan hóa:** xuất bản marker của bản đồ và phương tiện để hiển
    thị bằng RViz2.
5.  **Thử nghiệm và planning:** lưu trữ chương trình minh họa pose/TF
    của phương tiện và prototype lập kế hoạch đường đi toàn cục.

## 2. Cấu trúc repository

``` text
.
├── docs/
│   ├── experiments/
│   │   └── phase6/          # Tài liệu đặc tả và kiểm toán Phase 6
│   └── pipeline/            # Thiết kế pipeline, test matrix, báo cáo và quyết định các phase
├── experiments/
│   ├── phase6/              # Báo cáo, dữ liệu kiểm chứng, log và script thử nghiệm Phase 6
│   └── vehicle_pose_demo/   # Ví dụ ROS 2 độc lập về pose phương tiện và TF2
├── map_conversion/
│   └── pipeline_v2/          # Pipeline 10 stage chuyển MetaDrive sang Lanelet2
├── patches/
│   └── metadrive/            # Các thay đổi mã nguồn MetaDrive được lưu dưới dạng patch
├── planning/                 # Prototype global route planner và các tiện ích liên quan
├── ros2_ws/
│   └── src/
│       ├── avp_bridge/           # ROS 2 node giao tiếp TCP với MetaDrive
│       ├── avp_interfaces/       # Các ROS 2 message/interface tùy chỉnh
│       └── avp_map_visualizer/   # Các node trực quan hóa bản đồ và phương tiện
├── simulation/               # Tài nguyên liên quan đến mô phỏng
└── .gitignore
```

### Ý nghĩa các thư mục

  -----------------------------------------------------------------------
  Thư mục                             Chức năng
  ----------------------------------- -----------------------------------
  `docs/pipeline/`                    Tài liệu kiến trúc pipeline, ma
                                      trận kiểm thử bản đồ, tổng kết các
                                      phase và đặc tả kiểm toán topology.

  `docs/experiments/phase6/`          Tài liệu thiết kế, tiêu chí và đặc
                                      tả kiểm toán Phase 6.

  `map_conversion/pipeline_v2/`       Mã nguồn pipeline chuyển đổi bản
                                      đồ, file cấu hình JSON, các tiện
                                      ích dùng chung và script chạy
                                      pipeline.

  `experiments/phase6/`               Báo cáo kiểm chứng, bản đồ OSM đại
                                      diện, log end-to-end và các script
                                      thử nghiệm/tích hợp Phase 6.

  `experiments/vehicle_pose_demo/`    Ví dụ ROS 2 độc lập về cập nhật
                                      pose phương tiện và phát TF2
                                      `map → base_link`.

  `ros2_ws/src/avp_interfaces/`       Định nghĩa các message/interface
                                      được những package ROS 2 khác sử
                                      dụng.

  `ros2_ws/src/avp_bridge/`           Node ROS 2 trao đổi lệnh điều khiển
                                      và trạng thái phương tiện qua TCP.

  `ros2_ws/src/avp_map_visualizer/`   Các node xuất bản marker bản đồ và
                                      marker phương tiện.

  `planning/`                         Prototype lập kế hoạch đường đi
                                      toàn cục và các tiện ích xử
                                      lý/matching Lanelet.

  `patches/metadrive/`                Patch chứa các thay đổi cần thiết
                                      trên mã nguồn MetaDrive.

  `simulation/`                       Tài nguyên phục vụ các thử nghiệm
                                      mô phỏng.
  -----------------------------------------------------------------------

## 3. Môi trường phát triển

Môi trường đã sử dụng trong quá trình phát triển:

-   Ubuntu 24.04 chạy trên WSL2.
-   ROS 2 Jazzy.
-   Python 3.12.
-   MetaDrive 0.4.3, cài trong Python virtual environment riêng.
-   Lanelet2 từ bộ cài ROS 2 Jazzy.
-   RViz2 để trực quan hóa (không bắt buộc khi chỉ kiểm tra TCP bridge).

Các câu lệnh bên dưới giả định repository được clone tại
`~/Automated-Valet-Parking`, MetaDrive nằm ở `~/avp_ws/metadrive` và
virtual environment nằm ở `~/avp_ws/metadrive_env`. Nếu môi trường của
bạn khác, hãy điều chỉnh lại đường dẫn.

Clone repository:

``` bash
git clone https://github.com/dihon1701/Intern-Automotive---AVP-Parking.git
cd Intern-Automotive---AVP-Parking
```

Trong mỗi terminal cần sử dụng ROS 2, nạp môi trường:

``` bash
source /opt/ros/jazzy/setup.bash
```

## 4. Pipeline chuyển đổi MetaDrive sang Lanelet2

**Vị trí:** `map_conversion/pipeline_v2/`

Đây là thành phần chính của dự án về chuyển đổi bản đồ. Pipeline gồm 10
stage, sử dụng cấu hình JSON. Các công việc chính gồm:

-   Trích xuất hình học road/lane từ bản đồ MetaDrive.
-   Phân loại các lane theo vai trò.
-   Xây dựng Lanelet2 Lanelet và Area cho khu vực đỗ xe.
-   Phân tích topology và các quan hệ kết nối.
-   Xuất bản đồ OSM.
-   Kiểm tra kết quả và tạo báo cáo.

### Chạy pipeline

``` bash
cd ~/Automated-Valet-Parking/map_conversion/pipeline_v2

# Chạy với cấu hình mặc định và một thư mục output mới
./run_pipeline.sh "$HOME/avp_pipeline_output"
```

Cú pháp tổng quát:

``` bash
./run_pipeline.sh <output_directory> [config_json]
```

Ví dụ chỉ định file cấu hình:

``` bash
./run_pipeline.sh "$HOME/avp_pipeline_custom" ./configs/default.json
```

Kiểm tra các file cấu hình:

``` bash
find configs -maxdepth 2 -type f -name '*.json' -print
```

Pipeline hỗ trợ các biến môi trường cấu hình:

``` bash
export AVP_CONFIG_FILE="$PWD/configs/default.json"
export AVP_OUTPUT_DIR="$HOME/avp_pipeline_output"
```

**Lưu ý:** Mỗi lần chạy nên sử dụng một thư mục output mới. Pipeline
được thiết kế để tránh ghi đè dữ liệu đã tồn tại một cách âm thầm.

### Dependency và đường dẫn runtime

Cấu hình pipeline tham chiếu đến môi trường MetaDrive và ROS/Lanelet2
được sử dụng khi phát triển. Các đường dẫn trong môi trường phát triển:

``` text
MetaDrive source:       ~/avp_ws/metadrive
MetaDrive environment:  ~/avp_ws/metadrive_env
ROS 2 setup:            /opt/ros/jazzy/setup.bash
```

Nếu pipeline không import được dependency, hãy kiểm tra
`configs/default.json` và tài liệu trong `docs/pipeline/` trước khi
chỉnh sửa mã nguồn.

### Công việc tổng quát hóa bản đồ (Phase 2)

Pipeline đã được điều chỉnh để không còn phụ thuộc vào một số lượng lane
cố định như phiên bản ban đầu. Ma trận thử nghiệm bao gồm các thay đổi
như số lượng parking space, bán kính/chiều dài khu vực đỗ xe, lane
width, vị trí bắt đầu và cấu trúc nhiều cụm parking liên tiếp. Một số
cấu hình bị từ chối có chủ đích nếu vi phạm ràng buộc của MetaDrive
ParkingLot.

## 5. ROS 2 workspace

**Vị trí:** `ros2_ws/`

Workspace hiện có ba package:

-   `avp_interfaces`: định nghĩa các message/interface tùy chỉnh.
-   `avp_bridge`: node giao tiếp TCP giữa ROS 2 và MetaDrive.
-   `avp_map_visualizer`: các node trực quan hóa bản đồ và phương tiện.

### Cài dependency và build

``` bash
cd ~/Automated-Valet-Parking/ros2_ws
source /opt/ros/jazzy/setup.bash

rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install

source install/setup.bash
```

Nếu `rosdep` chưa được khởi tạo trên máy mới, hãy thực hiện bước khởi
tạo theo hướng dẫn cài đặt ROS 2 Jazzy trước khi chạy lại.

Liệt kê package và executable:

``` bash
ros2 pkg list | grep '^avp_'
ros2 pkg executables avp_bridge
ros2 pkg executables avp_map_visualizer
```

### Chạy bridge node

``` bash
source /opt/ros/jazzy/setup.bash
source ~/Automated-Valet-Parking/ros2_ws/install/setup.bash

ros2 run avp_bridge bridge_node
```

Bridge sử dụng TCP endpoint local:

``` text
127.0.0.1:5000
```

Các topic ROS 2 được sử dụng:

``` text
/vehicle/cmd
/vehicle/state
```

Kiểm tra topic và dữ liệu trạng thái:

``` bash
ros2 topic list
ros2 topic echo /vehicle/state
ros2 topic info /vehicle/cmd
```

Package trực quan hóa cung cấp các node xuất bản marker. Để xem chính
xác tên executable được cài đặt:

``` bash
ros2 pkg executables avp_map_visualizer
```

Các topic marker được sử dụng trong dự án:

``` text
/avp/map_markers
/avp/vehicle_marker
```

## 6. Kết nối MetaDrive với ROS 2

Script TCP server phía mô phỏng được đặt riêng ngoài repository:

``` text
~/avp_metadrive_bridge.py
```

Script này kết nối điều khiển/trạng thái phương tiện MetaDrive với ROS 2
thông qua TCP tại `127.0.0.1:5000`.

### Terminal 1 -- Chạy MetaDrive

``` bash
source ~/avp_ws/metadrive_env/bin/activate
env -u PYTHONPATH python ~/avp_metadrive_bridge.py
```

Giữ terminal này hoạt động trong suốt quá trình kiểm tra.

### Terminal 2 -- Chạy ROS 2 bridge

``` bash
source /opt/ros/jazzy/setup.bash
source ~/Automated-Valet-Parking/ros2_ws/install/setup.bash

ros2 run avp_bridge bridge_node
```

### Terminal 3 -- Theo dõi trạng thái phương tiện

``` bash
source /opt/ros/jazzy/setup.bash
source ~/Automated-Valet-Parking/ros2_ws/install/setup.bash

ros2 topic echo /vehicle/state
```

Lệnh điều khiển được gửi qua topic `/vehicle/cmd`, với kiểu message được
định nghĩa trong `avp_interfaces`. Trước khi publish, kiểm tra chính xác
cấu trúc message:

``` bash
ros2 interface list | grep avp
ros2 interface show <package_name>/<interface_name>
ros2 topic info /vehicle/cmd
```

Bridge có watchdog: khi không nhận được lệnh mới trong khoảng hơn 1
giây, các giá trị throttle/steering/brake được đưa về trạng thái trung
tính an toàn. Khi TCP bị ngắt kết nối, điều khiển phương tiện cũng được
reset.

**Gợi ý:** Không cần mở RViz2 khi chỉ kiểm tra kết nối và điều khiển
MetaDrive qua ROS 2. Chỉ cần chạy MetaDrive và ROS 2 bridge; terminal
thứ ba dùng để echo trạng thái khi cần.

## 7. Trực quan hóa bản đồ và phương tiện

**Vị trí:** `ros2_ws/src/avp_map_visualizer/`

Package này cung cấp các thành phần trực quan hóa ROS 2:

-   Xuất bản marker bản đồ trên `/avp/map_markers`.
-   Xuất bản marker phương tiện trên `/avp/vehicle_marker`.

Build workspace theo hướng dẫn ở mục ROS 2, sau đó liệt kê executable:

``` bash
source /opt/ros/jazzy/setup.bash
source ~/Automated-Valet-Parking/ros2_ws/install/setup.bash

ros2 pkg executables avp_map_visualizer
```

Có thể kiểm tra source, launch file và cấu hình của package bằng lệnh:

``` bash
find ~/Automated-Valet-Parking/ros2_ws/src/avp_map_visualizer \
  -maxdepth 4 -type f -print
```

Mở RViz2 ở terminal khác:

``` bash
source /opt/ros/jazzy/setup.bash
rviz2
```

Trong RViz2:

1.  Đặt **Fixed Frame** là `map`.
2.  Thêm display Marker hoặc MarkerArray tương ứng với topic mà node
    đang xuất bản.
3.  Kiểm tra QoS của subscriber nếu không nhận được marker.

Map visualizer sử dụng QoS transient-local cho dữ liệu marker bản đồ. Vì
vậy subscriber khởi động sau vẫn có thể nhận dữ liệu đã xuất bản nếu QoS
tương thích.

## 8. Thử nghiệm Vehicle Pose

**Vị trí:** `experiments/vehicle_pose_demo/`

Đây là ví dụ ROS 2 độc lập, không phụ thuộc vào TCP bridge MetaDrive.
Nội dung minh họa:

-   Cập nhật pose phương tiện.
-   Mô hình động học bicycle model.
-   Phát TF2 transform từ `map` đến `base_link`.

Package này nằm ngoài `ros2_ws/src`, do đó không tự động được build khi
chạy `colcon build` ở workspace chính.

Kiểm tra cấu trúc package và entry point:

``` bash
find ~/Automated-Valet-Parking/experiments/vehicle_pose_demo \
  -maxdepth 4 -type f -print

grep -R "console_scripts\\|entry_points\\|<name>" -n \
  ~/Automated-Valet-Parking/experiments/vehicle_pose_demo
```

Để build/chạy package này như một ROS 2 package riêng, hãy căn cứ vào
`package.xml`, `setup.py`/`setup.cfg` và các file launch có trong thư
mục. Không xem package này là một phần của lệnh build workspace chính.

## 9. Global Route Planning prototype

**Vị trí:** `planning/`

Thư mục này chứa prototype Global Route Planner, các tiện ích xây dựng
đường đi và matching với Lanelet, cùng những file kiểm thử tương ứng.

Đây là phần thử nghiệm riêng, không phải một thành phần đã được tích hợp
thành hệ thống planning hoàn chỉnh.

Liệt kê các file:

``` bash
cd ~/Automated-Valet-Parking
find planning -maxdepth 2 -type f -print
```

Chỉ chạy từng test sau khi đã cài dependency Python cần thiết và xác
nhận đúng đường dẫn bản đồ đầu vào. Các test trong `planning/` không mặc
định thuộc bộ test `colcon` của ROS 2 workspace.

## 10. MetaDrive source patch

**Vị trí:** `patches/metadrive/`

Thư mục lưu patch cho các thay đổi đã thực hiện trên mã nguồn MetaDrive.
Patch gắn với một base commit cụ thể. Không áp dụng trực tiếp lên phiên
bản MetaDrive khác hoặc source tree đã có sẵn các thay đổi này.

Kiểm tra nội dung patch và thông tin revision:

``` bash
cd ~/Automated-Valet-Parking
sed -n '1,50p' patches/metadrive/avp_metadrive_changes.patch
```

Trước khi áp dụng, kiểm tra patch có thể áp dụng lên source tree hiện
tại hay không:

``` bash
git -C ~/avp_ws/metadrive apply --check \
  ~/Automated-Valet-Parking/patches/metadrive/avp_metadrive_changes.patch
```

Chỉ khi lệnh kiểm tra thành công và MetaDrive source đang ở đúng base
revision được ghi nhận, mới áp dụng:

``` bash
git -C ~/avp_ws/metadrive apply \
  ~/Automated-Valet-Parking/patches/metadrive/avp_metadrive_changes.patch
```

Nếu patch đã được áp dụng trước đó, lệnh kiểm tra theo chiều thuận có
thể thất bại. Không áp dụng patch lần thứ hai.

## 11. Kết quả kiểm thử và giới hạn

Repository lưu tài liệu và bằng chứng từ quá trình tổng quát hóa bản đồ
và kiểm chứng Phase 6.

Một số kết quả đã ghi nhận:

-   **Trường hợp baseline:** 48 geometry lanes được lấy mẫu, 40
    Lanelets, 4 parking Areas và 38 following edges Lanelet-to-Lanelet
    có thẩm quyền.
-   **Trường hợp repeated parking:** 92 geometry lanes, 76 Lanelets, 8
    parking Areas và 74 following edges Lanelet-to-Lanelet có thẩm
    quyền.
-   **Phase 6 M00--M08:** 9/9 trường hợp bản đồ đạt các kiểm tra được
    định nghĩa trong báo cáo tương ứng.
-   **Thử nghiệm tích hợp DSU trên NEW_MAP_02:** hoàn tất quy trình
    end-to-end 10 stage với 76 Lanelets, 8 Areas và 74 following edges
    kỳ vọng/thu được.

Các kết quả trên chỉ áp dụng cho những trường hợp đã được kiểm thử và
ghi lại; không đảm bảo mọi bản đồ MetaDrive bất kỳ đều được hỗ trợ.

### Các giới hạn cần lưu ý

-   Đây là prototype phục vụ nghiên cứu và phát triển, chưa phải sản
    phẩm AVP hoàn chỉnh.
-   Một số lần chạy pipeline thử nghiệm có thể đưa ra trạng thái
    `REVIEW_REQUIRED` tại stage topology, dù các bước chẩn đoán hoặc
    kiểm tra phía sau vẫn hoàn tất. Cần đọc report của từng lần chạy,
    không mặc định mọi lần chạy đều PASS.
-   Workspace ROS 2 từng build thành công, tuy nhiên lần `colcon test`
    được ghi nhận có lỗi liên quan đến lint. Không nên mô tả bộ test
    lịch sử là hoàn toàn sạch.
-   Visualization, route planning và tích hợp mô phỏng có mức độ kiểm
    chứng khác nhau. Build thành công hoặc publish được message không
    đồng nghĩa hệ thống tự hành đã hoạt động đầy đủ.
-   Chưa có bằng chứng về một quy trình cài đặt sạch hoàn chỉnh trên máy
    mới. Cần cấu hình dependency và đường dẫn local phù hợp với môi
    trường thực tế.

Để xem phương pháp, ma trận kiểm thử, tiêu chí audit và bằng chứng theo
từng trường hợp, tham khảo `docs/` và `experiments/phase6/`.

## 12. Quy trình chạy tổng quát

Thứ tự gợi ý cho một phiên làm việc:

1.  Cài đặt và source ROS 2 Jazzy.
2.  Chuẩn bị MetaDrive và Python virtual environment.
3.  Build ROS 2 workspace.
4.  Chạy pipeline chuyển đổi bản đồ với một thư mục output mới.
5.  Kiểm tra file OSM và báo cáo validation được tạo ra.
6.  Chạy MetaDrive TCP bridge và ROS 2 bridge ở hai terminal riêng.
7.  Theo dõi topic `/vehicle/state`; chỉ mở RViz2 và visualizer khi cần.
8.  Thực hiện các thử nghiệm vehicle pose và planning độc lập với luồng
    bridge chính.

## License và sử dụng

Repository hiện chưa khai báo license ở cấp root. Các license của
package hoặc thành phần bên thứ ba (nếu có) vẫn tuân theo điều khoản
riêng của chúng. Hãy kiểm tra license của từng package và dependency
trước khi tái sử dụng hoặc phân phối.


## 7.1. Các lệnh ROS 2 điều khiển phương tiện

Sau khi đã khởi động MetaDrive TCP bridge và ROS 2 bridge như hướng dẫn ở mục [Kết nối MetaDrive với ROS 2](#6-kết-nối-metadrive-với-ros-2), có thể gửi lệnh điều khiển xe thông qua topic `/vehicle/cmd`.

Kiểu message được sử dụng:

```text
avp_interfaces/msg/VehicleCommand
```

Các trường điều khiển:

| Trường | Ý nghĩa | Miền giá trị |
|---|---|---|
| `steering` | Góc lái chuẩn hóa | `-1.0` đến `1.0` |
| `throttle` | Mức ga | `0.0` đến `1.0` |
| `brake` | Mức phanh | `0.0` đến `1.0` |
| `gear` | Số tiến/lùi | `D` hoặc `R` |

Trong các lệnh dưới đây, `--once` gửi đúng một message. Đây là cách phù hợp để thử từng lệnh điều khiển riêng lẻ.

**1. Cho xe tiến về phía trước**

```bash
ros2 topic pub --once /vehicle/cmd avp_interfaces/msg/VehicleCommand \
"{header: {frame_id: 'base_link'}, steering: 0.0, throttle: 0.3, brake: 0.0, gear: 'D'}"
```

**2. Cho xe tiến và đánh lái**

Ví dụ đánh lái với `steering = 0.3`:

```bash
ros2 topic pub --once /vehicle/cmd avp_interfaces/msg/VehicleCommand \
"{header: {frame_id: 'base_link'}, steering: 0.3, throttle: 0.2, brake: 0.0, gear: 'D'}"
```

Có thể thay `steering` bằng giá trị âm để thử đánh lái theo chiều ngược lại. Giá trị tuyệt đối càng lớn thì góc lái yêu cầu càng lớn.

**3. Cho xe chạy lùi**

```bash
ros2 topic pub --once /vehicle/cmd avp_interfaces/msg/VehicleCommand \
"{header: {frame_id: 'base_link'}, steering: -0.3, throttle: 0.4, brake: 0.0, gear: 'R'}"
```

**4. Phanh xe**

```bash
ros2 topic pub --once /vehicle/cmd avp_interfaces/msg/VehicleCommand \
"{header: {frame_id: 'base_link'}, steering: 0.0, throttle: 0.0, brake: 1.0, gear: 'D'}"
```

**5. Gửi lệnh ga liên tục với tần số 10 Hz**

Lệnh sau liên tục gửi lệnh tiến với mức ga `0.3` và giữ góc lái ở giữa:

```bash
ros2 topic pub -r 10 /vehicle/cmd avp_interfaces/msg/VehicleCommand \
"{header: {frame_id: 'base_link'}, steering: 0.0, throttle: 0.3, brake: 0.0, gear: 'D'}"
```

Nhấn `Ctrl+C` để dừng việc publish. Khi không còn lệnh mới, watchdog của bridge sẽ đưa các giá trị điều khiển về trạng thái trung tính sau khoảng hơn 1 giây.

**6. Theo dõi trạng thái phương tiện**

Mở một terminal khác:

```bash
ros2 topic echo /vehicle/state
```

Kiểm tra kiểu message của topic:

```bash
ros2 topic info /vehicle/cmd
ros2 topic info /vehicle/state
ros2 interface show avp_interfaces/msg/VehicleCommand
```

**Lưu ý an toàn khi thử nghiệm:**

- Chỉ chạy các lệnh điều khiển trong môi trường mô phỏng MetaDrive, không áp dụng trực tiếp lên phương tiện thật.
- Nên bắt đầu với mức ga thấp và thử từng lệnh một.
- Không publish nhiều lệnh điều khiển xung đột từ nhiều terminal cùng lúc.
- Lệnh `--once` chỉ gửi một message; nếu muốn duy trì điều khiển, dùng `-r 10` và nhấn `Ctrl+C` khi muốn dừng.
- Watchdog là cơ chế dự phòng khi mất lệnh, không thay thế một lệnh phanh chủ động trong mọi tình huống.
