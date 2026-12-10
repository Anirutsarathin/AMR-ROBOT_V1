# สร้างแผนที่โรงงานด้วย SLAM Toolbox

AMR-011 ใช้ `slam_toolbox` 2.6.10 โหมด online asynchronous บน ROS 2 Humble และ Gazebo Fortress 6.18.0 ฐานอ้างอิงคือ `v0.0.7` จาก AMR-010 ดูผังและพิกัดใน [FACTORY_WORLD.md](FACTORY_WORLD.md)

## เปิดโปรแกรม

สร้าง workspace ครั้งแรกหรือหลังแก้การตั้งค่าในแพ็กเกจ

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amr_description amr_gazebo amr_localization amr_mapping
source install/setup.bash
```

Terminal 1 เปิด Gazebo GUI พร้อม RViz2 หลังปิด Simulation เดิมที่ใช้ ROS domain เดียวกัน

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch amr_mapping mapping.launch.py
```

ใช้ `ros2 launch amr_mapping mapping.launch.py gui:=false` สำหรับ Gazebo server และ RViz2 โหมดนี้ยังใช้ X11 สำหรับจำลอง LiDAR สำหรับ VMware ใช้ X11 session ที่ `DISPLAY` เข้าถึงได้ คง `software_rendering:=true` ตามค่าเริ่มต้น การใช้ EGL headless เคยทำให้ LiDAR ได้ข้อมูลใช้การไม่ได้บน VMware ใน AMR-010 ปิด RViz2 ได้ด้วย `rviz:=false` สำหรับเก็บข้อมูลอัตโนมัติ

Terminal 2 เปิดคีย์บอร์ด

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  --params-file "$(ros2 pkg prefix --share amr_gazebo)/config/keyboard_teleop.yaml" \
  -r cmd_vel:=/cmd_vel
```

ใช้ `i` เดินหน้า `,` ถอย `j` หมุนซ้าย `l` หมุนขวา `u` / `o` เดินหน้าโค้ง และ `k` หยุด กด Ctrl+C เพื่อออก เมื่อไม่มีคำสั่งใหม่ watchdog ส่งศูนย์ตามค่าตั้ง 0.35 วินาทีจริง รถอาจเคลื่อนต่อเล็กน้อยจากฟิสิกส์ ดู [KEYBOARD_CONTROL.md](KEYBOARD_CONTROL.md) RViz2 เปิดมุมมองด้านบนในเฟรม `map` แสดงแผนที่ โมเดลรถ สแกนด้านหน้า และ odometry จาก EKF ส่วน raw scan และ TF ปิดไว้ในค่าเริ่มต้น

## การตั้งค่า SLAM และการไหลของข้อมูล

| พารามิเตอร์ | ค่าเริ่มต้น | ความหมาย |
| --- | --- | --- |
| `mode`, `use_sim_time` | `mapping`, `true` | สร้างแผนที่ระหว่างวิ่ง อ้างเวลา Gazebo |
| `map_frame`, `odom_frame`, `base_frame` | `map`, `odom`, `base_footprint` | เฟรมแผนที่ เฟรมเคลื่อนที่ต่อเนื่อง และจุดอ้างอิงระนาบพื้น |
| `scan_topic`, `resolution` | `/scan_filtered`, 0.05 m/cell | รับเฉพาะด้านหน้า 180° และกำหนดขนาดเซลล์ |
| `min_laser_range`, `max_laser_range` | 0.12, 10.0 m | ช่วงใช้งาน LiDAR ใน simulation จาก AMR-010 |
| `minimum_travel_distance`, `minimum_travel_heading` | 0.30 m, 0.20 rad | การเปลี่ยน pose สำหรับเพิ่ม scan เข้า pose graph |
| `minimum_time_interval`, `map_update_interval` | 0.5 s, 2.0 s | ระยะเวลาขั้นต่ำของ scan ตามพารามิเตอร์ และรอบสร้าง occupancy grid |
| `do_loop_closing`, `loop_search_maximum_distance` | true, 3.0 m | เปิดค้นหาการกลับมาบริเวณเดิมและจำกัดรัศมีค้นหา |
| `loop_match_minimum_chain_size` | 10 | จำนวน scan ขั้นต่ำในกลุ่มที่ใช้ค้นหา loop |
| `loop_match_minimum_response_coarse`, `loop_match_minimum_response_fine` | 0.35, 0.45 | เกณฑ์คะแนนจับคู่หยาบและละเอียด ปรับได้ใน YAML |

ส่งไฟล์อื่นด้วย `slam_params_file:=/absolute/path/to/slam_toolbox.yaml` เมื่อต้องเปรียบเทียบการตั้งค่า ชุดเริ่มต้นอยู่ที่ [slam_toolbox.yaml](../ros2_ws/src/amr_mapping/config/slam_toolbox.yaml)

| หัวข้อ | ชนิด ROS 2 | ผู้ส่งหลักและ QoS |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo clock bridge, reliable/volatile |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | teleop, reliable/volatile ส่งเข้า velocity guard |
| `/amr_sim/cmd_vel` | `geometry_msgs/msg/Twist` | velocity guard, reliable/volatile ก่อน bridge เข้าสู่ DiffDrive |
| `/joint_states` | `sensor_msgs/msg/JointState` | bridge จาก Gazebo, reliable/volatile |
| `/odom` | `nav_msgs/msg/Odometry` | wheel odometry, reliable/volatile ให้ EKF |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF, reliable/volatile |
| `/scan`, `/scan_filtered` | `sensor_msgs/msg/LaserScan` | เซนเซอร์และตัวกรองด้านหน้า, best effort/volatile |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | เซนเซอร์จำลอง, best effort/volatile ให้ EKF |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM Toolbox, reliable/transient local |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | TF แบบเคลื่อนที่ reliable/volatile และ TF คงที่ reliable/transient local |

SLAM Toolbox ดูแล `map → odom` EKF ดูแล `odom → base_footprint` และ Robot State Publisher ดูแล `base_footprint → base_link` กับเฟรมภายในรถ Wheel Odometry ส่ง `/odom` โดยปิด odom TF เมื่อ EKF ทำงาน ตัวกรองสแกนส่งเข้า SLAM เพียง `/scan_filtered` จาก LiDAR ด้านหน้า Ground Truth แยกไว้ใช้คำนวณผลเท่านั้น

## บันทึกและเปิดแผนที่กลับ

เมื่อสำรวจและรอให้ RViz2 อัปเดต ทำตามคำสั่งใน Terminal 3

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run amr_mapping save_factory_map --output "$PWD/maps" --pose-graph
```

ค่าเริ่มต้นใช้ชื่อ `factory_v1` ภายใน `maps/factory_v1/occupancy/` มี YAML กับ PGM ส่วน `maps/factory_v1/pose_graph/` เก็บ `.posegraph` กับ `.data` แยกกัน เพิ่ม `--name factory_v2` เพื่อใช้ชื่ออื่น ใช้คำสั่งโดยตัด `--pose-graph` ออกหากต้องการเฉพาะ occupancy script จะหยุดเมื่อมีโฟลเดอร์ชื่อเดียวกันอยู่แล้ว หากบันทึกได้บางส่วน ให้ใช้ชื่อใหม่หลังตรวจผลของรอบก่อน

สคริปต์ตั้ง `free_thresh: 0.15` และ `occupied_thresh: 0.65` สำหรับ PGM แบบ trinary ค่าสี 205 ของเซลล์ unknown คิดเป็น occupancy ประมาณ 0.196 เมื่อโหลดกลับ จึงยังเป็น unknown ด้วยเกณฑ์นี้ ค่าเริ่มต้น 0.25 ของ Nav2 ทำให้เซลล์ดังกล่าวถูกอ่านเป็น free จากไฟล์รูปแบบนี้ [ซอร์ส Nav2 Humble ส่วนอ่านและเขียนแผนที่](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_io.cpp)

เปิด PGM ผ่าน Nav2 map server ใน ROS graph แยกหรือหลังหยุดการทำแผนที่ Terminal แรก

```bash
ros2 run nav2_map_server map_server --ros-args \
  -r __node:=factory_map_server -p yaml_filename:="$PWD/maps/factory_v1/occupancy/factory_v1.yaml" \
  -p topic_name:=/map_reloaded
```

Terminal ที่สองซึ่ง source workspace แล้ว

```bash
ros2 lifecycle set /factory_map_server configure
ros2 lifecycle set /factory_map_server activate
ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
  /map_reloaded nav_msgs/msg/OccupancyGrid
```

## แนวทางตรวจรับด้วยตนเอง

1. เปิด Terminal 1 และ 2 ตรวจว่ามีโมเดลรถ จุดสแกนด้านหน้า และแผนที่เริ่มปรากฏใน RViz2
2. ขับรอบผนัง ผ่านทางเดินแนวนอนและแนวตั้ง และหยุดก่อนหมุนเมื่ออยู่ใกล้สิ่งกีดขวาง
3. กลับใกล้จุดเริ่มต้นและหันกลับไปทิศเดียวกับตอนเริ่ม รอให้แผนที่อัปเดตและตรวจแนวผนัง
4. กด `k` และลองปล่อยปุ่มระหว่างเคลื่อนที่เพื่อทดสอบ watchdog จากนั้นบันทึกแผนที่และทดลองเปิดกลับ
5. ยืนยันผลการตรวจรับ TC15 หลังทดลองเอง ขั้นตอนนี้ใช้ซ้ำได้สำหรับการตรวจแผนที่รอบต่อไป

## วิธีตรวจสอบ

รอบสำรวจอัตโนมัติใช้ EKF odometry เพื่อเลี้ยวไปตามจุดที่กำหนด วิ่งรอบขอบโรงงานหนึ่งรอบก่อนตัดทางเดินกลางทั้งสองแนว คำสั่งเคลื่อนที่เข้า `/cmd_vel` เดิมทั้งหมด การทดสอบคีย์บอร์ดส่งอักขระผ่าน pseudo-terminal ให้ `teleop_twist_keyboard` จากนั้นแยกช่วงทดสอบ watchdog โดยหยุดส่งคำสั่งและวัดเวลาจริงจนตัวกรองส่งศูนย์

Ground Truth จาก Gazebo ใช้วัดตำแหน่งปิดรอบและระยะห่างสิ่งกีดขวางหลังการวิ่ง ใช้ footprint วงกลมครอบขนาดบรรทุกเพื่อประเมินระยะเผื่อทุกมุมหัน การตรวจ LiDAR เทียบช่วงจากหัวสแกนกับจุดตัดกล่องใน SDF โดยจับคู่เวลาสแกนกับ Gazebo pose ใกล้ที่สุด เปรียบเทียบขอบผนังทั้งแบบยึดตำแหน่ง A และแบบปรับตำแหน่งกับ yaw แบบ rigid fit ครั้งเดียวเพื่อวัดความคลาดด้านรูปทรง ค่า fit สำหรับรายงานไม่ถูกส่งเข้า SLAM และไฟล์แผนที่ยังคงผลจริงเดิม

ตรวจ loop closure จากลิงก์ระหว่างรอบสำรวจและการขยับของ pose เก่าใน `/slam_toolbox/graph_visualization` ร่วมกับ log ของ mapper ตำแหน่งจริงเมื่อรถกลับจุด A ใช้ประเมินการปิดเส้นทางแยกต่างหาก ตัวแสดงกราฟของ SLAM Toolbox ใช้พิกัด corrected pose เดียวกันสำหรับจุดปลายเส้นและ node marker [ซอร์ส ROS 2 Humble ของ SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/loop_closure_assistant.cpp#L164-L233)

เมื่อเปิด Terminal จาก VS Code Snap ตัว `slam_toolbox` ที่ติดตั้งผ่าน ROS อาจนำ `SNAP_COMMON` มาต่อหน้าพาธ pose graph โดยอัตโนมัติ Launch ของ AMR ล้างตัวแปรดังกล่าวในขอบเขตของ SLAM Toolbox เพื่อให้ไฟล์ถูกเขียนในโฟลเดอร์ที่เลือก

## ผลทดสอบ AMR-011

ผลอัตโนมัติ **PASS 14/14** ผู้ใช้ยืนยันการควบคุมด้วยคีย์บอร์ดด้วยตนเองและตรวจรับ Simulation เมื่อวันที่ 2026-12-09 จึงบันทึก **TC15 User Manual Acceptance PASS** ตามขอบเขตที่ยืนยัน

| กรณี | ผล | หลักฐาน |
| --- | --- | --- |
| TC01 เปิดโลกโรงงาน | PASS | Gazebo Fortress 6.18.0 โหลด SDF โรงงานและเริ่มเผยแพร่เวลาจำลอง |
| TC02 Spawn รถ | PASS | พิกัด Gazebo เริ่มต้น (−4.8, −3.1) ม. ทดสอบพิกัดกำหนดเอง (0, 0), yaw 1.5707963 rad และการปฏิเสธจุดซ้อนชั้นวางฝั่งเหนือ |
| TC03 วิ่งผ่านทางเดิน | PASS | วิ่งครบ 12 ช่วง รวมรอบผนังและทางเดินกลางทั้งสองแกน ระยะเผื่อต่ำสุด 0.155 ม. หลังหักรัศมี footprint จาก Ground Truth |
| TC04 LiDAR เห็นสิ่งกีดขวาง | PASS | เทียบรังสีกับ SDF พบผนังครบสี่ด้าน ชั้นวาง เครื่องจักร พาเลตและเสาทั้งสองฝั่ง ค่า median ของความคลาดระยะประมาณ 4.2 มม. และ p95 ประมาณ 21.5 มม. |
| TC05 สแกนด้านหน้า | PASS | 360 ลำแสงที่ขั้น 0.5° ครอบคลุม −89.56° ถึง +89.94° ในเฟรมรถ ใช้ค่าหมุนจุดติดตั้งจริงและการกลับแกนจาก roll ของ LiDAR |
| TC06 EKF และ TF | PASS | วัด GID ได้ authority เดียวต่อทรานส์ฟอร์ม `map → odom` และ `odom → base_footprint` เซนเซอร์และข้อต่ออยู่ใต้ Robot State Publisher |
| TC07 เผยแพร่แผนที่ | PASS | `/map` จาก SLAM Toolbox เป็น OccupancyGrid เฟรม `map` แบบ reliable/transient local |
| TC08 แผนที่อัปเดตขณะขับ | PASS | จาก 2,103 free cells ในแผนที่แรก เป็น 38,334 ในแผนที่ที่บันทึก |
| TC09 ตำแหน่งผนังและสิ่งกีดขวาง | PASS | รูปผนังและทางเดินครบ รูปทรงผนังมี p95 หลัง rigid fit 0.035–0.173 ม. เฟรมแผนที่มีความเอียงทั่วทั้งแผนที่ตามรายละเอียดด้านล่าง |
| TC10 สำรวจรอบและ loop closure | PASS | รอบแรกกลับห่าง A 0.098 ม. ที่ 132.975 s ที่ประมาณ 176 s เกิดลิงก์ 19 ↔ 75 และมีการปรับตำแหน่ง 55 โหนดเดิม มากสุด 0.057 ม. |
| TC11 บันทึกแผนที่และ pose graph | PASS | สร้าง `factory_v1.yaml`, `factory_v1.pgm`, `.data` และ `.posegraph` จากการสำรวจจริง บริการ serialize ตอบ `result=0` |
| TC12 เปิดแผนที่กลับ | PASS | Nav2 configure และ activate ได้ ทุกเซลล์ตรงกับ PGM และ SHA-256 คงเดิมเมื่อลองบันทึกชื่อซ้ำ |
| TC13 คีย์บอร์ดและ watchdog | PASS | ส่ง `i` ผ่าน PTY ได้ 0.15 m/s ล้อทั้งสองประมาณ 2.31 rad/s กด `k` ได้ศูนย์ ล้อหยุด เมื่อหยุดส่งคำสั่ง watchdog ส่งศูนย์หลัง 362.1 ms และรถเคลื่อนต่อประมาณ 7.1 มม. |
| TC14 เปิด LiDAR ต่อเนื่อง 5 นาทีจำลอง | PASS | สำรวจ 328.882 s ตั้งแต่ 3.568 ถึง 332.450 s เปิด LiDAR ตลอดและรับ 1,011 ข้อความแผนที่ถึงจุดจบการสำรวจ ช่วงห่างสูงสุดระหว่างสแกน 0.142 s จำลอง |
| TC15 การตรวจรับด้วยตนเอง | PASS | ผู้ใช้ยืนยันการควบคุมด้วยคีย์บอร์ดและตรวจรับ Simulation |

Xacro, `check_urdf`, SDF ทั้งสองโลก และ `colcon build` สี่แพ็กเกจผ่าน `colcon test` ทำงานสำเร็จและพบ **0 tests** ตรวจเทียบกับ `v0.0.7` แล้ว URDF, โมเดลรถ, ตำแหน่งเซนเซอร์, friction, มวลและ inertia, collision, odometry, EKF, ตัวกรอง LiDAR, velocity guard และ calibration ตรงกับฐานอ้างอิง โลกว่างตรงกันระดับไบต์ โรงงานใช้ subtree ฟิสิกส์และพื้นชุดเดิม [Build](../ros2_ws/log/amr011/run.QX5l7w/final-build.log), [Regression](../ros2_ws/log/amr011/run.QX5l7w/regression.log), [World regression](../ros2_ws/log/amr011/run.QX5l7w/world-regression.log)

ยืนยันการเปิดทั้ง Gazebo GUI + RViz2 และ Gazebo server + RViz2 รวมทั้งการส่งออกไฟล์ผ่านสคริปต์จาก launch ที่แก้เรื่อง Snap แล้วทั้งสองโหมด รอบสำรวจยาวเปิดก่อนแก้ launch จึงส่งออก pose graph จากบริการ SLAM ด้วยพาธสัมพัทธ์จากไดเรกทอรี Snap ในรอบนั้นและได้ `result=0` ตัวส่งออกเดิมที่ยังทำงานในรอบเดียวกันล้มเหลวเมื่อส่งพาธสัมบูรณ์ [ทดสอบทั้งสองโหมดหลังแก้](../ros2_ws/log/amr011/run.QX5l7w/post-run.log), [ส่งออก pose graph ของรอบยาว](../ros2_ws/log/amr011/run.QX5l7w/final-live-graph.log)

## คุณภาพของ factory_v1

แผนที่บันทึกได้ 259 × 206 เซลล์ ที่ 0.05 m/cell และ origin ใน YAML คือ (−2.07, −1.57, 0) ในเฟรม `map` มี free 38,334 เซลล์, occupied 2,250 เซลล์ และ unknown 12,770 เซลล์ เมื่อเปิดกลับแล้ว occupancy ตรงกับ PGM ทุกเซลล์ และ PGM ตรงกับกริดที่ SLAM เผยแพร่ ความต่าง origin มากสุดจากการปัดเศษของ Nav2 คือ 2.1 มม. [ผลเปิดกลับ](../ros2_ws/log/amr011/run.QX5l7w/reload-final-live.log), [เทียบกริดต้นฉบับ](../ros2_ws/log/amr011/run.QX5l7w/final-pgm-source.json)

เมื่อเทียบแผนที่ที่ยึดจุด A โดยตรง พบความต่างแนวผนังในเฟรมโลก Gazebo การ fit เพื่อวัดรูปทรงใช้การหมุน −6.31° และเลื่อนประมาณ (−0.040, +0.006) ม. กริดฝั่งพื้นที่เดินได้ของ SDF 98.65 m² มี unknown ประมาณ 14.05 m² เมื่อเทียบตรงกับแกนโลก และ 0.075 m² หลังจัดแนว ความต่างนี้แสดงผลของการเอียงของกรอบแผนที่ต่อการวัด coverage ขอบเขตกริดยังครอบบริเวณนอกผนังและภายในสิ่งกีดขวาง ซึ่งตามปกติมีเซลล์ unknown อยู่ แผนที่จาก RViz2 แสดงชั้นวาง เครื่องจักร พาเลต เสา และทางเดินเชื่อมกันโดยไม่เห็นแนวผนังซ้ำเป็นสองแนวยาว [กราฟเส้นทางและ occupancy](../ros2_ws/log/amr011/run.QX5l7w/map-quality.png)

| ผนัง | Median ของความคลาดแบบมีเครื่องหมายหลัง fit | p95 ของความคลาดสัมบูรณ์ |
| --- | --- | --- |
| ตะวันตก | +0.013 ม. | 0.049 ม. |
| ตะวันออก | −0.013 ม. | 0.173 ม. |
| ใต้ | −0.002 ม. | 0.042 ม. |
| เหนือ | +0.002 ม. | 0.035 ม. |

VMware ที่ใช้ X11 software rendering มีอัตราเวลาจำลองเฉลี่ยประมาณ 0.164 เท่าของเวลาจริงในรอบสำรวจ ผนังด้านตะวันออกมีความคลาดมากสุดตามตาราง การนำแผนที่ไปเทียบกับพิกัดโลกภายนอกต้องตรวจกรอบอ้างอิงและการเอียงที่วัดได้ การทดสอบรอบนี้ใช้เฉพาะ Simulation

## ไฟล์และหลักฐาน

- [RViz2 ระหว่างเริ่มสร้างแผนที่](../ros2_ws/log/amr011/run.QX5l7w/partial-map.png), [หลังจบรอบแรก](../ros2_ws/log/amr011/run.QX5l7w/first-loop-map.png), [แผนที่จบการสำรวจ](../ros2_ws/log/amr011/run.QX5l7w/completed-map.png)
- [Factory V1 YAML](../ros2_ws/log/amr011/run.QX5l7w/final-maps/factory_v1/occupancy/factory_v1.yaml), [PGM](../ros2_ws/log/amr011/run.QX5l7w/final-maps/factory_v1/occupancy/factory_v1.pgm), [pose graph](../ros2_ws/log/amr011/run.QX5l7w/final-maps/factory_v1/pose_graph/factory_v1.posegraph), [ข้อมูล pose graph](../ros2_ws/log/amr011/run.QX5l7w/final-maps/factory_v1/pose_graph/factory_v1.data)
- [ROS graph](../ros2_ws/log/amr011/run.QX5l7w/ros-graph.json), [TF authority](../ros2_ws/log/amr011/run.QX5l7w/tf-authority.log), [สแกน](../ros2_ws/log/amr011/run.QX5l7w/scans.csv), [Ground Truth](../ros2_ws/log/amr011/run.QX5l7w/ground-truth.csv)
- [เหตุการณ์ขับทดสอบ](../ros2_ws/log/amr011/run.QX5l7w/events.json), [กราฟก่อน loop closure](../ros2_ws/log/amr011/run.QX5l7w/graph-0174.json), [กราฟหลัง loop closure](../ros2_ws/log/amr011/run.QX5l7w/graph-0176.json), [สถิติและผลเทียบ](../ros2_ws/log/amr011/run.QX5l7w/quality.json)
- [คำสั่งจากคีย์บอร์ดและตัวทดสอบ](../ros2_ws/log/amr011/run.QX5l7w/keyboard-raw.csv), [ค่าหลัง velocity guard](../ros2_ws/log/amr011/run.QX5l7w/filtered.csv), [ความเร็วล้อ](../ros2_ws/log/amr011/run.QX5l7w/wheels.csv), [สคริปต์สำรวจ](../ros2_ws/log/amr011/run.QX5l7w/explore.py), [สคริปต์วิเคราะห์](../ros2_ws/log/amr011/run.QX5l7w/analyze.py)

ไฟล์หลักฐานและแผนที่ทดสอบในหัวข้อนี้อยู่ใน `ros2_ws/log/` ซึ่ง Git ละเว้น

## ประวัติการตรวจแผนที่ R01

**Release validation FAIL** แนวสิ่งกีดขวางซ้อนใน occupancy grid ทำให้ทางเดินกลางแนวเหนือ–ใต้ไม่มีเส้นทางที่รองรับ footprint ขณะบรรทุก 0.85 × 0.78 ม. แผนที่รอบก่อนผ่านการตรวจเดียวกัน จึงระงับการบรรจุแผนที่ การ commit, tag และ push ของ `v0.0.8` ผล AMR-011 ก่อนรอบ release ยังคง **PASS 14/14** ตามหลักฐานเดิม

ก่อนเริ่มรอบ release ไม่พบ `/map` หรือบริการ SLAM Toolbox ใน ROS domain เดิมของผู้ใช้ และไม่พบไฟล์แผนที่ผู้ใช้ในตำแหน่งที่ตรวจ จึงไม่มี `factory_user_v1` จากเซสชันก่อนหน้า

รอบ release เปิด Gazebo GUI และ RViz2 ใน ROS domain แยก ใช้เส้นทาง 12 ช่วงที่ทดสอบไว้ ผ่านรอบนอก แนวชั้นวางและเครื่องจักร ทางเดินกลางทั้งสองแกน และกลับจุด A ตัวขับทดสอบใช้ pose จาก EKF และส่ง Twist ผ่าน velocity guard เดิม การประเมินแผนที่หลังสำรวจใช้ SDF และ Ground Truth จาก Gazebo ประกอบการวัดเท่านั้น

ไฟล์ `factory_v1` รอบนี้เก็บเป็น candidate แยกจากแพ็กเกจ จุด A และ B ใช้อ้างอิงผลตรวจ candidate ในเฟรม `map` ตามตารางในเอกสารโรงงาน พาธเป้าหมายสำหรับ AMR-012 เมื่อมีแผนที่ที่ตรวจผ่านคือ `$(ros2 pkg prefix --share amr_mapping)/maps/factory_v1/occupancy/factory_v1.yaml` โดย CMake ติดตั้งทรัพยากรจากโฟลเดอร์ `maps/` อยู่แล้ว [พิกัดในเอกสารโรงงาน](FACTORY_WORLD.md#พิกัดในแผนที่ที่ตรวจรอบ-release)

### ผลสำรวจและคุณภาพแผนที่

| ตัวชี้วัด | แผนที่ทดสอบ AMR-011 | Candidate รอบ release |
| --- | --- | --- |
| เวลาสำรวจพร้อม LiDAR (s จำลอง) | 328.882 | 328.906 |
| ขนาดกริดที่ความละเอียด 0.05 ม./เซลล์ | 259 × 206 | 264 × 208 |
| Free / occupied / unknown ในกริดทั้งหมด (เซลล์) | 38,334 / 2,250 / 12,770 | 38,272 / 3,604 / 13,036 |
| Unknown ในพื้นที่เข้าถึงได้หลังจัดแนว (m²) | 0.075 | 0.225 |
| Free cells ที่เชื่อมถึงจุดเริ่ม | 38,312 | 37,925 |
| ระยะเผื่อจากสิ่งกีดขวางต่ำสุดหลังหัก footprint (m) | 0.155 | 0.154 |
| มุมที่ใช้หมุนแผนที่เพื่อเทียบกับโลก (°) | -6.31 | -6.21 |

| ผนัง | p95 ความคลาดหลังจัดแนวของแผนที่ทดสอบ (m) | p95 ของ candidate (m) |
| --- | --- | --- |
| เหนือ | 0.035 | 0.101 |
| ใต้ | 0.042 | 0.075 |
| ตะวันออก | 0.173 | 0.133 |
| ตะวันตก | 0.049 | 0.127 |

รอบ release เห็นผนังทั้งสี่ด้าน ชั้นวาง เครื่องจักร พาเลต และเสา ทางเดินกลางและรอบนอกเชื่อมกัน พบแนว occupied ซ้อนตามผนังตะวันตกและขอบวัตถุ โดยเฉพาะใกล้ทางเดินกลางแนวเหนือ–ใต้ การนับ unknown ในพื้นที่เข้าถึงได้เมื่อเทียบตรงกับแกนโลกให้ 12.240 m² และหลังจัดแนวให้ 0.225 m² ค่าในคอลัมน์กริดทั้งหมดครอบขอบเขตนอกผนังและภายในวัตถุด้วย การจัดแนวใช้สำหรับวิเคราะห์และแปลงพิกัดในเอกสารเท่านั้น

กลับจุด A รอบแรกห่าง 0.089 ม. และรอบสุดท้ายก่อนทดสอบหยุดห่าง 0.095 ม. พบ loop closure ที่ประมาณ 175 s จากลิงก์ระหว่างโหนด 19 กับ 75 และการปรับโหนดเดิม 68 โหนด สูงสุด 0.038 ม. คำสั่งขับอัตโนมัติอยู่ในช่วง 0–0.28 m/s และหมุนไม่เกิน 0.80 rad/s ช่วงหยุดส่งคำสั่ง watchdog ส่งศูนย์ใน 387.2 ms ยืนยันคำสั่งศูนย์และความเร็วล้อต่ำกว่า 0.01 rad/s ก่อนจบรอบ

ตรวจทางเดินจาก occupancy ที่บันทึกโดยจัดแนวกับพิกัดจริง แล้วทดสอบเส้นทางที่อยู่ภายในแถบของแต่ละทางเดินด้วยทั้งหน้าตัดสี่เหลี่ยมและวงกลมครอบ footprint

| ทางเดิน | เซลล์ว่างเชื่อมกันใน candidate | Footprint บรรทุก 0.85 × 0.78 ม. ใน candidate | Footprint เดียวกันในแผนที่รอบก่อน |
| --- | --- | --- | --- |
| ตะวันออก–ตะวันตก | PASS | PASS | PASS |
| เหนือ–ใต้ | PASS | **FAIL** ทั้งรูปสี่เหลี่ยมและวงกลมครอบ | PASS |

กริด candidate แทนทางเดินเหนือ–ใต้แคบกว่าที่พบใน Gazebo โดยตรง รถทดสอบวิ่งผ่านตำแหน่งจริงได้และมีระยะเผื่อจากสิ่งกีดขวางตามตารางด้านบน สาเหตุที่ SLAM ให้แนวซ้อนยังไม่ได้ยืนยัน การตรวจไฟล์กับ Nav2 และการอ่าน pose graph ผ่านตามรายละเอียดด้านล่าง แต่ผลตรวจทางเดินเป็นตัวหยุด release [ผลตรวจ footprint ในทางเดิน](../ros2_ws/log/amr011/release.XFTMSL/aisle-footprint.json)

### ตรวจไฟล์ของ candidate

- Nav2 อ่านกริด 264 × 208 ที่ origin (-2.220, -1.550, 0.000) และตรงกับ PGM ทุกเซลล์ ไฟล์อ้างอิงคือ `factory_v1.pgm`
- SLAM Toolbox อีกเซสชันอ่านไฟล์ pose graph และสร้างกริดกลับมาได้ตรงกับ occupancy 54,912/54,912 เซลล์
- Origin ใน YAML ปัดเศษจากข้อความ `/map` มากสุด 4.9 มม. และเทียบกริดกับข้อความต้นฉบับได้ตรงทุกเซลล์
- Xacro, `check_urdf`, SDF ทั้งสองโลก และ `colcon build` สี่แพ็กเกจผ่าน ส่วน `colcon test` พบ 0 tests กฎ CMake ครอบคลุมโฟลเดอร์ `maps/` แล้ว รอบนี้ระงับการบรรจุ candidate ลงในแพ็กเกจ

VMware ใช้ X11 software rendering โดยรอบสำรวจมีอัตราเวลาจำลองเฉลี่ย 0.144 เท่าของเวลาจริง กรอบทิศของ SLAM ยังมีความต่างจากแกนโลก และต้องตรวจ yaw ของจุดเริ่มและจุดหมายอีกครั้งหลังมีแผนที่ที่ผ่านการตรวจทางเดิน

- [Gazebo หลังบันทึกแผนที่](../ros2_ws/log/amr011/release.XFTMSL/saved-gazebo-clean.png) · [RViz2 หลังบันทึกแผนที่](../ros2_ws/log/amr011/release.XFTMSL/saved-rviz2-clean.png) · [ภาพ PGM พร้อมจุด A/B และเส้นทาง](../ros2_ws/log/amr011/release.XFTMSL/saved-map-preview.png) · [เส้นทาง Ground Truth และกริด](../ros2_ws/log/amr011/release.XFTMSL/map-quality.png)
- [YAML](../ros2_ws/log/amr011/release.XFTMSL/final-maps/factory_v1/occupancy/factory_v1.yaml) · [PGM](../ros2_ws/log/amr011/release.XFTMSL/final-maps/factory_v1/occupancy/factory_v1.pgm) · [Pose graph](../ros2_ws/log/amr011/release.XFTMSL/final-maps/factory_v1/pose_graph/factory_v1.posegraph) · [ข้อมูล pose graph](../ros2_ws/log/amr011/release.XFTMSL/final-maps/factory_v1/pose_graph/factory_v1.data)
- [pose graph ตอน loop closure](../ros2_ws/log/amr011/release.XFTMSL/graph-0175.json) · [สถิติคุณภาพและประวัติ loop closure](../ros2_ws/log/amr011/release.XFTMSL/quality.json) · [ผลตรวจแปลงพิกัด A/B](../ros2_ws/log/amr011/release.XFTMSL/handover.json)
- [Nav2 reload](../ros2_ws/log/amr011/release.XFTMSL/reload-release.log) · [SLAM Toolbox graph reload](../ros2_ws/log/amr011/release.XFTMSL/graph-reload-release.log) · [ตรวจโมเดลและ build](../ros2_ws/log/amr011/release.XFTMSL/final-validation.log)

ผลตรวจ R02 แยกความเบี่ยงของรถจริง การหมุนของแผนที่ และการวางสแกนที่คลาดเฉพาะจุดไว้ใน [รายงานตรวจเส้นทางและคุณภาพแผนที่](TRAJECTORY_MAP_INVESTIGATION.md)

AMR-011-R03 เปลี่ยนเฟรมของ `/scan_filtered` เป็น `navigation_scan_frame` ที่ตั้งตรงและอยู่ที่จุดกำเนิด LiDAR เดิม ส่วน `/scan` ยังใช้ `laser_frame` ดูวิธีจัดมุม ผลทดสอบสี่ทิศ และผล A/B ใน [LASER_SCAN_CORRECTION.md](LASER_SCAN_CORRECTION.md)

## R04 แผนที่ Simulation ทางการของ v0.0.8

ผู้ใช้อนุมัติ AMR-011-R03 สำหรับ Simulation พร้อมข้อจำกัด แผนที่ `factory_v2` มาจากการ replay สแกนดิบเต็มชุดในแขน B ของ R03 ซึ่งผ่านการตรวจ footprint ทั้งสองทางเดินและพื้นที่เลี้ยวทั้งเก้าจุด Git เก็บชุด occupancy และ pose graph ใน [`amr_mapping/maps/factory_v2`](../ros2_ws/src/amr_mapping/maps/factory_v2/README.md) ข้อมูล PGM, `.posegraph` และ `.data` มีไบต์ตรงกับ candidate เดิม ส่วน YAML เปลี่ยนชื่อภาพอ้างอิงเป็น `factory_v2.pgm` แผนที่และหลักฐานก่อนหน้าอยู่ใน `ros2_ws/log/` ตามเดิม

หลัง source workspace ใช้คำสั่งนี้เพื่อเปิดแผนที่ที่ติดตั้งด้วย Nav2 map server

```bash
map_yaml="$(ros2 pkg prefix --share amr_mapping)/maps/factory_v2/occupancy/factory_v2.yaml"
ros2 run nav2_map_server map_server --ros-args \
  -r __node:=factory_map_server -p yaml_filename:="$map_yaml" -p topic_name:=/map_reloaded
```

ในอีก Terminal ที่ source workspace แล้ว ใช้ lifecycle `configure` และ `activate` ตามขั้นตอนเปิดกลับด้านบน กริดมี 241 × 182 เซลล์ ความละเอียด 0.05 ม./เซลล์ และ origin (−1.20 ม., −1.48 ม., 0 rad) ในเฟรม `map`

| จุด | Gazebo X, Y, yaw (m, m, rad) | Factory v2 X, Y, yaw ใน `map` (m, m, rad) | ระยะเผื่อสำหรับการหมุน (m) |
| --- | --- | --- | ---: |
| A | −4.800, −3.100, 0.000 | 0.050, −0.005, 0.000 | 0.563 |
| B | 4.800, 3.100, 0.000 | 9.650, 6.195, 0.000 | 0.563 |

แปลง A/B ด้วย rigid transform ของขอบผนังใน R03 แล้วใช้ origin ใน YAML ที่ติดตั้ง จุดทั้งสองอยู่ในเซลล์ free ระยะเผื่อคำนวณจากเซลล์ occupied หรือ unknown ที่ใกล้ที่สุด หลังเผื่อขอบเซลล์และหักวงกลมครอบ footprint บรรทุก 0.85 × 0.78 ม. พิกัดนี้เป็นพิกัดแผนที่ Simulation สำหรับการตรวจรับชุดนี้

### ผลตรวจ release

- Nav2 map server โหลด `factory_v2` จากแพ็กเกจที่ติดตั้ง และเซลล์ตรงกับ PGM ทั้ง 43,862 เซลล์ SLAM Toolbox อ่าน pose graph จาก install space และสร้างกริดกลับได้ตรงกันทุกเซลล์
- Gazebo เผยแพร่ TF ครบจาก `map → odom → base_footprint → base_link` ถึงล้อ IMU, `laser_frame` และ `navigation_scan_frame` ยืนยันว่า `slam_toolbox` เป็นเจ้าของ `map → odom` และ `amr_ekf` เป็นเจ้าของ `odom → base_footprint` อย่างละหนึ่ง publisher สำหรับ edge นั้น
- เทียบสแกนดิบกับสแกนที่แก้แล้วที่ timestamp เดียวกัน 5 คู่ ได้ 721 และ 360 รังสีตามลำดับ ลำดับค่าระยะและมุมใน `/scan_filtered` ตรงกับผลฉายผ่าน TF มุมคลาดจากการคำนวณต่ำกว่า 0.000001 rad
- Xacro, `check_urdf`, SDF ของโลกว่างและโลกโรงงาน และ `colcon build` ทั้งสี่แพ็กเกจผ่าน URDF ที่สร้างได้ตรงกับรุ่นก่อนแก้ scan convention

### ข้อจำกัดที่รับทราบ

- Replay จาก archive R01 ในแขน B ยังพบผนังซ้อนและไม่ผ่านทางเดินเหนือ–ใต้ แม้การแก้ convention ทำให้มุมแผนที่ดีขึ้น
- ยังไม่ได้ยืนยัน SLAM repeatability สำหรับการสำรวจซ้ำทุกสภาพ
- ยังไม่ได้ทดสอบ physical YDLIDAR X4 Pro และพฤติกรรมเวลาใน driver จริง
- `colcon test` พบ 0 registered tests ผลรับรองอ้างอิงจากการ build และการทดสอบ Simulation, TF และไฟล์แผนที่ที่รายงานไว้
