# AMR-012 — ระบุตำแหน่งด้วย AMCL ใน Gazebo

ใช้ ROS 2 Humble, Nav2 AMCL 1.1.20 และ Gazebo Fortress 6.18.0 อ้างอิงแผนที่ Simulation `factory_v2` จาก `v0.0.8` (`000be8d86aa4d6446d7ecf62200557363df852ae`) ใช้ footprint ขณะบรรทุก 0.85 × 0.78 ม. สำหรับตรวจระยะเผื่อในการทดสอบ

## สถาปัตยกรรม

`amr_mapping/localization.launch.py` เปิดโลกโรงงานจาก launch เดิมพร้อม DiffDrive, velocity guard, เซนเซอร์, Wheel Odometry และ EKF แล้วเรียก `amr_localization/amcl.launch.py` เพื่อเปิด Nav2 Map Server, AMCL และ Lifecycle Manager เฉพาะ localization ตัวจัดการ lifecycle โหลดแผนที่ก่อนเปิด AMCL โหมดนี้ใช้แผนที่คงที่และเปิดเฉพาะส่วนระบุตำแหน่งของ Nav2 เปิดเพียงหนึ่งโหมดต่อ ROS domain

| TF | ผู้เผยแพร่ |
|---|---|
| `map → odom` | AMCL หลังรับ initial pose |
| `odom → base_footprint` | EKF จาก Wheel Odometry และ IMU |
| `base_footprint → base_link → laser_frame` และข้อต่อ/เฟรมอุปกรณ์ภายในรถ | Robot State Publisher |
| `base_link → navigation_scan_frame` | ตัวกรองสแกน AMR-011 เฟรมเสมือนตั้งตรงที่จุดกำเนิด LiDAR เดิม |

| Topic | Message type | การใช้งาน |
|---|---|---|
| `/map` | `nav_msgs/msg/OccupancyGrid` | Map Server ส่งแผนที่เฟรม `map` แบบ reliable/transient local |
| `/scan_filtered` | `sensor_msgs/msg/LaserScan` | AMCL รับสแกนด้านหน้าผ่าน Sensor Data QoS |
| `/odom` | `nav_msgs/msg/Odometry` | Wheel Odometry ส่งความเร็วให้ EKF และปิดการส่ง odom TF |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF ส่ง pose/twist ส่วน AMCL อ่านการเคลื่อนที่จาก EKF ผ่าน TF |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL ส่ง pose และ covariance ใน `map` เมื่ออัปเดตตัวกรอง |
| `/particle_cloud` | `nav2_msgs/msg/ParticleCloud` | อนุภาคพร้อมน้ำหนักสำหรับ RViz2 |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | ผู้ใช้ส่ง pose โดยประมาณพร้อม covariance ใน `map` |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | TF แบบเคลื่อนที่และแบบคงที่ |
| `/clock` | `rosgraph_msgs/msg/Clock` | เวลา Gazebo สำหรับ Map Server, AMCL, EKF, RViz2 และส่วนจำลองที่อ่าน stamp |

พิกัดอ้างอิงในแผนที่คือ A = `(0.050, −0.005, 0.000)` และ B = `(9.650, 6.195, 0.000)` หน่วย m, m, rad ระยะเผื่อสำหรับการหมุนทุก yaw ในกริดอยู่ที่ประมาณ 0.563 ม. ทั้งสองจุด ส่วน world pose ใน Gazebo คือ A = `(−4.800, −3.100, 0)` และ B = `(4.800, 3.100, 0)` แผนที่ติดตั้งมี 241 × 182 เซลล์ ความละเอียด 0.05 ม./เซลล์ และ origin `(−1.20, −1.48, 0)` ในเฟรม `map` [หลักฐานการจัดแนวจาก AMR-011](SLAM_MAPPING.md#r04-แผนที่-simulation-ทางการของ-v008)

## พารามิเตอร์ AMCL

| กลุ่ม | ค่าเริ่มต้น | เหตุผล |
|---|---|---|
| เฟรมและอินพุต | `map`, `odom`, `base_footprint`, `/scan_filtered` | ตรงกับ EKF, ต้นไม้ TF และ scan convention ที่ตรวจแล้ว |
| TF | `tf_broadcast: true`, `transform_tolerance: 0.30` s | ให้ AMCL เป็นเจ้าของ TF แผนที่และเผื่อช่วงสแกนประมาณ 0.143 s กับการจัดคิว |
| Motion model | `nav2_amcl::DifferentialMotionModel`, `alpha1–4 = 0.10, 0.05, 0.05, 0.10` | ให้โมเดลระยะและมุมของรถ differential drive เผื่อความไม่แน่นอนสูงขึ้นในช่วงหมุน ค่า alpha เป็นสัมประสิทธิ์เริ่มต้นของ Simulation |
| รอบอัปเดต | `update_min_d: 0.05` m, `update_min_a: 0.05` rad | อัปเดตเมื่อขยับประมาณหนึ่งเซลล์หรือหมุน 2.86° เมื่อจอดใช้คำสั่งอัปเดตพิเศษได้ |
| Particle filter | 500–3000 อนุภาค, `pf_err: 0.05`, `pf_z: 0.99`, `resample_interval: 1` | จำกัดภาระ CPU พร้อมให้เพิ่มจำนวนอนุภาคตามการกระจายของสมมติฐาน และ resample ทุกครั้งที่อัปเดต |
| โมเดลสแกน | `likelihood_field`, สูงสุด 90 ลำแสงจากด้านหน้า | ใช้ระยะถึงเซลล์ occupied จากปลายรังสี กระจายตัวอย่างข้ามหน้าต่างประมาณ 180° |
| โมเดลระยะ | 0.12–10.0 m, `laser_likelihood_max_dist: 2.0` m, `sigma_hit: 0.12` m | ช่วงตรงกับเซนเซอร์จำลอง จำกัดระยะใน likelihood field และเผื่อความคลาดจากกริด ผนัง และสแกน |
| น้ำหนัก | `z_hit: 0.90`, `z_rand: 0.10` | ให้น้ำหนักหลักกับปลายรังสีใกล้สิ่งกีดขวาง และเผื่อการวัดที่ไม่ตรงกับแผนที่ |
| เริ่มใหม่และกู้คืน | `set_initial_pose: false`, `always_reset_initial_pose: true`, `save_pose_rate: -1.0` Hz, recovery alpha ทั้งคู่ 0 | ต้องระบุ pose ใหม่หลังเริ่มหรือ reset ให้ผู้ใช้เป็นผู้ยืนยัน landmark ตอนกู้คืนและหลีกเลี่ยงการนำ pose เก่ากลับมาเอง |

พารามิเตอร์เป็นค่าตั้งต้นสำหรับ Gazebo และแก้ได้ผ่านไฟล์ YAML ทางเลือกเมื่อรันการทดลอง AMCL [ไฟล์พารามิเตอร์](../ros2_ws/src/amr_localization/config/amcl.yaml) · [การทำงานของ AMCL ใน Humble](https://api.nav2.org/nav2-humble/html/amcl__node_8cpp_source.html)

## วิธีเปิดและตรวจรับด้วยตนเอง

Terminal 1 จาก desktop ที่เข้าถึง X11 ได้ ใช้ ROS domain และ Gazebo partition สำหรับรอบทดสอบโดยเฉพาะ

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amr_description amr_localization amr_gazebo amr_mapping
source install/setup.bash
export ROS_DOMAIN_ID=183 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=amr012_manual
ros2 launch amr_mapping localization.launch.py
```

ใช้ `gui:=false` เพื่อเปิดเฉพาะ Gazebo server กับ RViz2 ตัวเรนเดอร์ LiDAR ยังใช้ X11 คง `software_rendering:=true` เมื่อใช้ VMware เพิ่ม `rviz:=false` เมื่อต้องการลดภาระ GUI ระหว่างเก็บข้อมูล สามารถเปิด Gazebo GUI ภายหลังด้วย `ign gazebo -g` ใน partition เดียวกัน และเปิด RViz2 ด้วย ROS domain และเวลาเดียวกัน

```bash
rviz2 -d "$(ros2 pkg prefix --share amr_localization)/rviz/localization.rviz" \
  --ros-args -p use_sim_time:=true
```

Terminal 2 หลัง source workspace ให้ตั้ง ROS domain และ Gazebo partition ชุดเดียวกัน

```bash
export ROS_DOMAIN_ID=183 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=amr012_manual
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 topic info /scan_filtered --verbose
ros2 topic info /particle_cloud
ros2 run tf2_ros tf2_echo map base_footprint --ros-args -p use_sim_time:=true
```

1. ตรวจว่า map server และ AMCL เป็น `active` เปิด RViz2 และใช้ **2D Pose Estimate** คลิกจุด A ใกล้ `(0.050, −0.005)` แล้วลากตามแกน +X เพื่อกำหนด yaw ใกล้ศูนย์ กรณีทดสอบเริ่มที่จุดอื่น ให้ใช้ landmark ใกล้รถในแผนที่
2. ตรวจว่าโมเดล จุดสแกนด้านหน้า และอนุภาคปรากฏบนแผนที่ รอสังเกต 2 s จำลอง แล้วขออัปเดตนิ่งด้วย `ros2 service call /request_nomotion_update std_srvs/srv/Empty '{}'` ในพื้นที่ที่หมุนได้ ให้หมุนตามเข็มประมาณ 90° ทวนเข็มประมาณ 180° แล้วหมุนกลับประมาณ 90° และหยุดสังเกตอีก 9 s จำลอง ตรวจว่าแนวจุดสแกนทาบผนังและ pose มีทิศสอดคล้องกับ Gazebo
3. เปิดคีย์บอร์ดด้วยคำสั่งด้านล่าง ทดสอบหน้า/ถอยและหมุนทั้งสองทิศ หยุดด้วย `k` ระหว่างทางเลือกเดินจาก A ผ่านปลายทางเดินกลางด้านใต้ `(4.850, −0.005)` และด้านเหนือ `(4.850, 6.195)` ไป B แล้วกลับตามทางเดิม ตรวจด้านหลังด้วย Gazebo ก่อนถอย
4. ถ้า pose ผิด ให้หยุดรถ ระบุตำแหน่งใหม่ด้วย **2D Pose Estimate** ใกล้ landmark ที่ยืนยันได้ แล้วสังเกตและหมุนช้า ๆ ซ้ำ หากยังไม่เข้าที่ภายใน 30 s จำลอง ให้หยุดการทดสอบและเก็บหลักฐาน
5. ก่อนทดสอบ restart ให้หยุดรถ แล้วเรียก lifecycle `RESET` ตามด้วย `STARTUP` ใช้คำสั่งด้านล่าง จากนั้นส่ง initial pose ใหม่ ถ้า `/clock` ย้อน ให้ปิดและเปิด launch ทั้งชุดตาม clock guard เดิม

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  --params-file "$(ros2 pkg prefix --share amr_gazebo)/config/keyboard_teleop.yaml" \
  -r cmd_vel:=/cmd_vel

ros2 service call /lifecycle_manager_localization/manage_nodes \
  nav2_msgs/srv/ManageLifecycleNodes '{command: 3}'
ros2 service call /lifecycle_manager_localization/manage_nodes \
  nav2_msgs/srv/ManageLifecycleNodes '{command: 0}'
```

เมื่อใช้สคริปต์ทดสอบ ให้ส่งคำสั่งผ่าน `/cmd_vel` เพียงตัวเดียวเพื่อให้ velocity guard และ watchdog เดิมควบคุมผลลัพธ์ Ground Truth อ่านด้วย Gazebo Transport เพื่อวัดผลออฟไลน์และหยุดการทดสอบหากระยะเผื่อไม่พอ

## วิธีวัดผลใน Gazebo

- เก็บ world pose ของ `amr_v2` จาก Gazebo Transport และแปลงเข้า `map` ด้วยการจัดแนวผนังที่บันทึกใน AMR-011-R04 ก่อนการทดสอบนี้ สำหรับแผนที่ที่ติดตั้ง การแปลงสุทธิใช้การเลื่อนประมาณ (+4.850, +3.095) ม. และมุมหมุนประมาณ 0 rad ตรวจสมการที่จุด A และ B แล้ว ใช้ชุดเดียวกันตลอดทุกการทดลอง
- คำนวณ Ground Truth ที่ stamp ของ `/amcl_pose` และ TF `map → base_footprint` ด้วย linear interpolation ของ X/Y และ unwrapped yaw ใช้คู่ Ground Truth ที่คร่อมเวลาไม่เกิน 0.15 s คลาดตำแหน่งใช้ระยะ Euclidean ส่วนคลาดมุมใช้ผลต่างมุมแบบ wrap ไปช่วง ±180°
- ถือว่าลู่เข้าเมื่อค่าคลาดตำแหน่งไม่เกิน 0.10 ม. และ yaw ไม่เกิน 3° ต่อเนื่องอย่างน้อย 5 s จำลอง รายงานเวลายืนยันนับจากการส่ง `/initialpose` และใช้เกณฑ์เดิมในขณะขับหลังลู่เข้า
- การสังเกตรอบหลักส่งตำแหน่งโดยประมาณ `(0.20, −0.125, 0.12)` พร้อมส่วนเบี่ยงเบนมาตรฐานตำแหน่ง 0.22 ม. และ yaw 0.18 rad สังเกต 2 s ขอ no-motion update หมุน −0.45 rad/s 3.5 s, +0.45 rad/s 7 s และ −0.45 rad/s 3.5 s จากนั้นหยุดสังเกต 9 s การหมุนไปสองด้านทำให้สแกนด้านหน้าเห็นข้อจำกัดจากผนังเพิ่มขึ้น
- การขับ A → B → A ใช้ waypoint คงที่ใน `map` ผ่านทางเดินกลางตามขั้นตอนตรวจรับ สคริปต์อ่าน pose จาก TF ของ AMCL และ EKF แล้วส่ง `/cmd_vel` ความเร็วเดินหน้าสูงสุดของการทดสอบ 0.25 m/s และอัตราหมุนสูงสุด 0.60 rad/s ตัวกรองความเร็วและ watchdog เดิมทำงานอยู่ตลอด
- ระบบหยุดทดสอบเมื่อ clearance จาก Ground Truth ต่ำกว่า 0.15 ม. หลังหักรัศมีภายนอกของ footprint ขณะบรรทุกประมาณ 0.577 ม. หรือเมื่อข้อมูล Ground Truth ไม่ทันเวลา ตัวตรวจระยะมีสิทธิ์หยุดคำสั่งเพียงอย่างเดียว การบังคับเลี้ยวและการประมาณตำแหน่งใช้ TF กับสแกนเท่านั้น การทดสอบคงการเคลื่อนที่ต่อเนื่องจริงของ Gazebo ตลอดรอบ

## ผลจากรอบก่อนทดสอบเต็ม

| กรณี | สถานะรอบก่อนหน้า | เงื่อนไขที่พบ |
|---|---|---|
| TC06 ลู่เข้าใน 30 s | FAIL | ขั้นตอนหมุนสั้นลู่เข้าที่ประมาณ 95.50 s หลังตั้ง pose |
| TC07 คลาดตำแหน่งสูงสุด ≤0.10 ม. | FAIL | รอบทางเดินกลางที่ถูกตัด วัดค่าสูงสุด 0.10085 ม. |
| TC12 เส้นทางริมตะวันออก | หยุดเพื่อความปลอดภัย | ระยะเผื่อ 0.1491 ม. ต่ำกว่าเกณฑ์ทดสอบ 0.15 ม. |
| TC12 และ TC15 รอบทางเดินกลางครั้งแรก | ผลไม่สมบูรณ์ | เซสชันสิ้นสุดที่ 232.5 s จำลอง ขณะรถอยู่ขากลับ |

- รอบหมุนสั้นประมาณ ±20° ที่ A ยังคลาดตำแหน่ง 0.1769 ม. หลังขั้นตอนสังเกต จึงไม่ผ่านเงื่อนไขลู่เข้าภายใน 30 s เมื่อเริ่มขับภายหลังจึงเข้าเกณฑ์ต่อเนื่องที่ประมาณ 95.50 s หลังส่ง pose ในรอบเดียวกันเครื่องมือทดสอบหยุดก่อนผ่านเสาตะวันออกเมื่อระยะเผื่อลดถึง 0.1491 ม. ใช้เกณฑ์หยุดเดิมในการเปลี่ยนทางไปเดินกลางโรงงาน [บันทึกรอบแรก](../ros2_ws/log/amr012/live.RbYluz/test.log) · [ตัวเลข](../ros2_ws/log/amr012/live.RbYluz/metrics.json)
- ทดสอบการสังเกตแบบหมุนกว้างที่ A ด้วย initial pose สามชุด `(0.20, −0.125, 0.12)`, `(−0.10, 0.115, −0.12)`, `(0.16, 0.09, 0.20)` ยืนยันการลู่เข้าที่ 11.66, 8.15 และ 9.10 s ตามลำดับ ปลายแต่ละรอบคลาดตำแหน่ง 0.0248–0.0347 ม. และ yaw สูงสุด 0.53° ทดสอบโดยตั้ง initial pose ใหม่ใน Gazebo session เดียว [ผลสามรอบ](../ros2_ws/log/amr012/sweeps.0jCpGm/metrics.json) · [กราฟการลู่เข้า](../ros2_ws/log/amr012/sweeps.0jCpGm/convergence-comparison.png)
- รอบเส้นทางผ่านทางเดินกลางครั้งแรกถึง B และผ่านทางเดินกลางขากลับ แต่เซสชันเครื่องมือสิ้นสุดที่ 232.5 s จำลองก่อนกลับถึง A จึงใช้รอบนี้เป็นหลักฐานบางส่วน หลังลู่เข้า `/amcl_pose` คลาดสูงสุด 0.10085 ม. เทียบกับเกณฑ์ 0.10 ม. [บันทึกการวิ่ง](../ros2_ws/log/amr012/validated.DP9obK/test.log) · [ตัวเลข](../ros2_ws/log/amr012/validated.DP9obK/metrics.json) · [Gazebo ที่ B](../ros2_ws/log/amr012/validated.DP9obK/gazebo.png) · [RViz2 ที่ B](../ros2_ws/log/amr012/validated.DP9obK/rviz.png)

ช่วงเตรียมการทดสอบมีรอบที่เรียก launch จาก install space ก่อน build เสร็จ รอบที่ตัวเก็บข้อมูลใช้ callback ไม่ตรงกับ rclpy ใน Humble และรอบเปิด GUI ที่รอ scan จนหมดเวลา รอบเหล่านี้ไม่ถูกนับใน 15/15 การตรวจการเปิด GUI ค่าเริ่มต้นภายหลังผ่านพร้อมข้อมูลสแกนและผล AMCL [Install startup](../ros2_ws/log/amr012/run.auR9U9/launch.log) · [ตัวเก็บข้อมูล](../ros2_ws/log/amr012/live.cvcrwY/test.log) · [GUI startup timeout](../ros2_ws/log/amr012/live.ahs0Ye/test.log) · [GUI smoke test](../ros2_ws/log/amr012/gui-smoke.0qXCTH/results.json)

## ผลทดสอบ TC01–TC15

**รอบเต็มผ่าน 15/15 ใน Gazebo ผู้ใช้ตรวจรับสำหรับ Simulation Prototype** ผลรอบก่อนหน้าด้านบนยังคงเป็นส่วนหนึ่งของหลักฐาน โดยเฉพาะ TC06 และ TC07 ที่ให้ผลต่างกันตามลำดับสังเกตและรอบทดสอบ

| กรณี | ผลรอบเต็ม | หลักฐาน |
|---|---|---|
| TC01 โหลด map ทางการ | PASS | Nav2 Map Server อ่าน YAML จาก install space, เฟรม `map`, 241 × 182 และตรง PGM ทั้ง 43,862 เซลล์ |
| TC02 lifecycle | PASS | `map_server` และ `amcl` เป็น `active` ทดสอบเปิด launch พร้อม Gazebo GUI และ RViz2 แยกอีกครั้งแล้ว |
| TC03 TF | PASS | พบ chain ถึง `navigation_scan_frame` และล้อ ตรวจ DDS publisher GID ของ `map → odom` และ `odom → base_footprint` ได้ AMCL และ EKF อย่างละหนึ่งราย ROS graph ไม่มี SLAM Toolbox |
| TC04 LaserScan | PASS | 2,561 สแกน `navigation_scan_frame` สแกนละ 360 ลำแสง ช่วง 179.5° stamp เพิ่มต่อเนื่อง ช่วงห่างมากสุด 0.143 s และพบ TF ไป `odom` ที่ stamp ของสแกนในจังหวะตรวจ 3,429 ครั้ง |
| TC05 initial pose | PASS | ก่อนส่ง pose ยังไม่มีผล AMCL หลังส่งในเฟรม `map` ได้ `/amcl_pose`, `map → odom` และ particle cloud |
| TC06 ลู่เข้าภายใน 30 s | PASS | ยืนยันที่ 9.483 s จำลองหลังส่ง pose รอบเสริมสามรอบยืนยันที่ 8.154–11.660 s |
| TC07 คลาดตำแหน่งหลังลู่เข้า ≤0.10 ม. | PASS | รอบเต็ม `/amcl_pose` สูงสุด 0.09548 ม. ส่วน TF สูงสุด 0.09541 ม. รอบที่ถูกตัดกลางทางก่อนหน้าสูงสุด 0.10085 ม. จึงเกินเกณฑ์ในรอบนั้น |
| TC08 คลาด yaw หลังลู่เข้า ≤3° | PASS | รอบเต็ม `/amcl_pose` สูงสุด 1.182° ส่วน TF สูงสุด 1.252° |
| TC09 จอด ≥60 s | PASS | จอด 61.001 s ตำแหน่ง TF คงที่ภายในความละเอียดการวัด และ yaw เปลี่ยนสูงสุด 0.170° |
| TC10 เดินหน้าและถอย | PASS | Ground Truth เคลื่อนตามแกนหน้ารถ +0.341 ม. และ −0.256 ม. จากคำสั่ง +0.12 และ −0.10 m/s อย่างละ 3 s |
| TC11 หมุนทั้งสองทิศ | PASS | Ground Truth หมุน +46.02° และ −45.82° จากคำสั่ง +0.28 และ −0.28 rad/s อย่างละ 3 s |
| TC12 A → B → A | PASS | ไปกลับผ่านทางเดินกลางครบ Ground Truth จอดห่างเป้า B 0.041 ม. และ A 0.060 ม. ทิศคลาดจากเป้า 0.52° และ 1.22° ระยะเผื่อต่ำสุดจากสิ่งกีดขวางหลังหักรัศมี footprint 0.183 ม. |
| TC13 กู้คืน initial pose ผิด | PASS | ตั้ง `(0.75, 0.45, 0.45)` ขณะอยู่ใกล้ A พบคลาดสูงสุด 0.779 ม. และ 23.59° หยุดรถและตั้ง pose ใกล้ landmark A ใหม่หนึ่งครั้ง ลู่เข้าที่ 5.556 s หลังตั้งใหม่ เมื่อสิ้นสุดขั้นตอนคลาด 0.039 ม. และ yaw สูงสุด 0.961° ใน 2 s สุดท้าย |
| TC14 restart localization | PASS | Lifecycle `RESET → STARTUP` เปลี่ยนทั้งสอง node จาก `unconfigured` เป็น `active` ส่ง initial pose ใหม่แล้วลู่เข้าที่ 5.151 s ทดสอบต่อโดย EKF ใช้ GID เดิมและ AMCL ใช้ GID ใหม่เพียงรายเดียว |
| TC15 ทำงานต่อเนื่อง ≥300 s จำลอง | PASS | ขั้นตอนยาว 302.000 s มี TF ที่จับเวลาได้ต่อเนื่องตลอดช่วงตัวอย่าง 301.569 s ช่องว่างตัวอย่าง TF มากสุด 0.398 s |

| สัญญาณเทียบ Ground Truth หลังลู่เข้า | ตัวอย่าง | RMS ตำแหน่ง (ม.) | สูงสุด (ม.) | RMS yaw (°) | สูงสุด (°) |
|---|---:|---:|---:|---:|---:|
| `/amcl_pose` | 671 | 0.05219 | 0.09548 | 0.3755 | 1.1819 |
| TF `map → base_footprint` | 2,895 | 0.05039 | 0.09541 | 0.5001 | 1.2515 |

มัธยฐาน covariance แนวทแยงของ `/amcl_pose` หลังลู่เข้าสำหรับ X, Y และ yaw เท่ากับ `[0.001810, 0.001018, 0.001174]` หน่วย m², m², rad² ตามลำดับ ค่าสูงสุดรายแกนคือ `[0.013709, 0.004462, 0.003106]` ช่วงหลักจบก่อนจงใจส่ง pose ผิดสำหรับ TC13 กราฟแสดงช่วงนั้นแยกตามเวลา

Xacro, `check_urdf`, การตรวจ SDF ทั้งสองโลก, `colcon build` ทั้งสี่แพ็กเกจ และ `git diff --check` ผ่าน `colcon test` ทำงานสำเร็จและพบ **0 tests ที่ลงทะเบียน** ผล TC01–TC15 มาจากการรัน Gazebo จริงโดยตรง URDF ที่สร้างและไฟล์แผนที่ทางการตรงกับฐานอ้างอิง รวมถึง EKF, สแกนที่แก้จาก AMR-011, watchdog และ physics ที่ใช้ชุดเดิม

รอบเตรียมปิดงานตรวจซ้ำด้วย SHA-256 และเทียบไฟล์ใน install space แล้ว occupancy map และ pose graph ของ factory_v2 ตรงกับ v0.0.8 ทั้งสี่ไฟล์ สร้าง URDF จากทั้ง tag และ working tree แล้วเทียบ XML ได้ตรงกัน ผลต่างในไฟล์ข้อความอยู่ที่พาธต้นทางใน comment ที่ Xacro สร้าง และ check_urdf ผ่าน ตรวจ Git diff แล้ว Robot Geometry, Firmware ที่ติดตามใน Git, EKF, Sensor Configuration และการตั้งค่า Simulation เดิมตรงกับฐานอ้างอิง

สถานะการปิดงาน **Completed / User Accepted** ผู้ใช้อนุมัติ AMR-012 สำหรับ Simulation Prototype และอนุมัติ release v0.0.9 ดู [Release Notes v0.0.9](RELEASE_NOTES_v0.0.9.md)

### หลักฐานและข้อจำกัด

- [กราฟ Ground Truth, AMCL และ TF](../ros2_ws/log/amr012/complete.Bnsopq/trajectory-comparison.png) · [กราฟสามรอบลู่เข้า](../ros2_ws/log/amr012/sweeps.0jCpGm/convergence-comparison.png) · [Gazebo](../ros2_ws/log/amr012/complete.Bnsopq/gazebo.png) · [RViz2](../ros2_ws/log/amr012/complete.Bnsopq/rviz.png)
- [ผลและ ROS graph](../ros2_ws/log/amr012/complete.Bnsopq/results.json) · [สถิติ](../ros2_ws/log/amr012/complete.Bnsopq/metrics.json) · [AMCL เทียบ Ground Truth CSV](../ros2_ws/log/amr012/complete.Bnsopq/amcl-aligned.csv) · [TF เทียบ Ground Truth CSV](../ros2_ws/log/amr012/complete.Bnsopq/tf-pose-aligned.csv) · [เหตุการณ์และคำสั่ง](../ros2_ws/log/amr012/complete.Bnsopq/test.log)
- [TF ก่อน restart](../ros2_ws/log/amr012/complete.Bnsopq/tf-authority.log) · [TF หลัง restart](../ros2_ws/log/amr012/complete.Bnsopq/tf-after-restart.log) · [ตรวจ build และ regression](../ros2_ws/log/amr012/complete.Bnsopq/regression.log) · [การเปิด GUI ค่าเริ่มต้น](../ros2_ws/log/amr012/gui-smoke.0qXCTH/results.json)
- [สคริปต์รัน](../ros2_ws/log/amr012/complete.Bnsopq/run.sh) · [สคริปต์ทดสอบ](../ros2_ws/log/amr012/complete.Bnsopq/test.py) · [สคริปต์วิเคราะห์](../ros2_ws/log/amr012/complete.Bnsopq/analyze.py) · [บันทึก launch](../ros2_ws/log/amr012/complete.Bnsopq/launch.log)
- AMCL ต้องการ initial pose จากผู้ใช้และขึ้นกับมุมมองของ LiDAR ด้านหน้า ผลกู้คืนที่รายงานใช้ landmark A และการตั้ง pose ใหม่หนึ่งครั้ง การทดสอบยังครอบคลุมเฉพาะแผนที่และโลกโรงงานจำลองนี้
- AMCL บันทึกคำเตือน extrapolation ตอน stamp ของ initial pose ใหม่กว่า TF จาก EKF เล็กน้อยขณะจอด ในรอบทดสอบยังรับ pose และเผยแพร่ผลได้ ส่วน RViz2 บันทึกคำเตือน shader เมื่อเปิดแผนที่บนเครื่องนี้ ภาพยืนยันว่าแผนที่ สแกน และ pose แสดงผลได้
- ความแม่นยำ 0.10 ม. มีระยะเผื่อน้อยในการทดสอบนี้ รอบก่อนหน้าเคยเกินอยู่ประมาณ 0.85 มม. ผลรอบเต็มจึงบอกประสิทธิภาพในเงื่อนไขที่ทดสอบ และการทดสอบยังไม่ครอบคลุมการเปลี่ยนผังโรงงาน การเคลื่อนย้ายรถฉับพลัน หรือ LiDAR บนฮาร์ดแวร์จริง
