# AMR-010 — LiDAR และ IMU ใน Gazebo Fortress

Baseline คือ `v0.0.6` (`d3e71f3`) ใช้ ROS 2 Humble, Gazebo Fortress 6.18.0 และ Geometry V0.5 ผลเดิม AMR-009 **PASS 9/12** คงเดิม

ผลด้านล่างอ้างอิงพฤติกรรมตอนทดสอบ AMR-010 ตั้งแต่ AMR-011 รุ่น `v0.0.8` ใช้ `navigation_scan_frame` สำหรับ `/scan_filtered` และคง `laser_frame` สำหรับ `/scan` การทดสอบใน Gazebo ครอบคลุมสี่ทิศและเฟรม TF ใหม่ ส่วนลำดับข้อมูลและเวลาใน driver YDLIDAR จริงยังรอการทดสอบ [การแก้ convention และผล regression](LASER_SCAN_CORRECTION.md)

ผู้ใช้ตรวจรับด้วยตนเอง **PASS 8/8** สถานะ AMR-010 คือ **Accepted with Known Limitations** ใน `v0.0.7` ผลอัตโนมัติ **PASS 17/18** โดย **TC12 ยัง FAIL** ตามเกณฑ์ความคลาดระยะ 2% ผลสูงสุดคือ wheel-only 2.54% และ EKF 2.60% ส่วนความคลาด yaw ของ EKF สูงสุด 0.14%

## การเชื่อมต่อและพิกัด

Gazebo สร้าง GPU LiDAR และ IMU ตามเฟรม URDF ที่อนุมัติไว้ แล้วส่งเข้า `ros_gz_bridge` ทางเดียว โมเดลที่ส่งให้ Gazebo เพิ่มองค์ประกอบ sensor บนสำเนา URDF ส่วน `robot_state_publisher` ยังใช้คำอธิบายหุ่นยนต์เดิม

| เฟรม จาก `base_link` | XYZ (m) | RPY (rad) | ROS interface |
|---|---|---|---|
| `laser_frame` | (0.280, 0.000, 0.180) | (3.14159, 0.000, 0.060) | `/scan`, `/scan_filtered` เป็น `sensor_msgs/msg/LaserScan` |
| `imu_link` | (0.2275, 0.105, 0.207) | (0, 0, 0) | `/imu/data_raw` เป็น `sensor_msgs/msg/Imu` |

ROS topics ของเซนเซอร์ใช้ Sensor Data QoS แบบ best effort และ volatile อินเทอร์เฟซเดิมยังใช้ `geometry_msgs/msg/Twist` ที่ `/cmd_vel`, `sensor_msgs/msg/JointState` ที่ `/joint_states`, `rosgraph_msgs/msg/Clock` ที่ `/clock` และ `tf2_msgs/msg/TFMessage` ที่ `/tf` กับ `/tf_static` ทั้ง EKF และ adapter รับเวลาจำลองจาก `/clock`

`sim_sensors` แปลงชื่อเฟรมจาก scoped name ของ Gazebo เป็นเฟรม URDF และรักษาเวลา Simulation ตัวกรอง `front_scan_filter` รับ `/scan` จากอินเทอร์เฟซสาธารณะและใช้ TF คำนวณแนวรังสีที่ฉายไปด้าน +X ของ `base_link` ดังนั้น roll กลับด้านและ yaw 0.06 rad ยังถูกนำมาคิด คงเฟรมเดิมและแก้ metadata ให้ตรงกับดัชนีที่เก็บ หาก scan มีช่วงเวลาแต่ละรังสีจะเลื่อน stamp ไปยังรังสีแรกที่เก็บ สำหรับ GPU LiDAR ซึ่งคำนวณพร้อมกันทั้งรอบ ค่า `time_increment` คือศูนย์และ `scan_time` ใช้เวลาระหว่างรอบที่สังเกตในขอบเขตใกล้อัตราที่กำหนด

ค่าระยะ +Inf คือไม่มีผลสะท้อน, −Inf คือใกล้เกินช่วง และ NaN คือ invalid คงค่าเหล่านี้ไว้ตามความหมายของ LaserScan ค่า finite นอกช่วงเปลี่ยนเป็น NaN ตัวกรองต้องใช้ scan ที่เรียงลำดับโดยภาคหน้าเป็นช่วงต่อเนื่องในอาร์เรย์ ตรวจแล้วใช้ได้กับเฟรมและช่วง raw scan ของโครงการ รุ่น Humble ในเครื่องนี้ไม่มี `laser_filters`

## สเปกและค่า Simulation

| เซนเซอร์ | สเปกหรือข้อมูลที่ยืนยันได้ | ค่าจำลองเริ่มต้น |
|---|---|---|
| YDLIDAR X4 Pro | Datasheet ระบุ 360°, 6–12 Hz, 0.12–10 m ในอาคารที่ค่าการสะท้อนตามเงื่อนไข และความละเอียดประมาณ 0.50° ที่ 7 Hz | 7 Hz, 721 รังสีรวมปลายทั้งสอง, ระยะ 0.12–10 m, Gaussian noise σ 0.005 m เป็นสมมติฐาน ไม่ได้แปลง tolerance ผู้ผลิตเป็น noise |
| MPU6050 GY-521 | เร่ง 3 แกน หมุน 3 แกน ไม่มี magnetometer | 50 Hz, gyro σ 0.004 rad/s, accelerometer σ 0.03 m/s², bias เริ่มต้นศูนย์ทั้งสองชุด, seed 205 เป็นค่าจำลอง |

[YDLIDAR X4 Pro Datasheet](https://www.ydlidar.com/static/upload/file/20260615/1781510224793974.pdf#page=4) · [TDK InvenSense MPU-6050 Product Specification](https://invensense.tdk.com/wp-www.invensense.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf)

YAML ชื่อ `X4-Pro.yaml` ใน legacy ใช้ช่วง ±180°, 10 Hz, ระยะ 0.10–3.5 m และทั้ง `inverted` กับ `reversion` เป็น true ค่าเหล่านี้เป็นค่าที่เคยตั้งใน driver พารามิเตอร์ Simulation จึงอิงช่วง datasheet และตรวจทิศจาก TF ส่วน firmware legacy อ่าน accelerometer/gyroscope และลบ gyro bias จากการตั้งต้น เอกสารนี้ใช้ชื่อโมดูล GY-521 ตามการยืนยันของผู้ใช้ [LEGACY_ASSESSMENT.md](LEGACY_ASSESSMENT.md)

ปรับค่า Simulation ที่ `amr_gazebo/config/sensors.yaml` หรือส่ง `sensor_config:=/absolute/path.yaml` ค่า IMU noise ใช้ PRNG ฝั่ง adapter และทำซ้ำได้เมื่อ seed กับลำดับข้อความตรงกัน Gazebo เป็นผู้สร้างสัญญาณ IMU ที่ตำแหน่งเซนเซอร์ แล้ว adapter เพิ่ม noise และ bias ใน frame ของอุปกรณ์ Diagonal covariance ใช้ σ² หน่วย (rad/s)² และ (m/s²)² ค่า bias แยกจาก covariance เมื่อจอดนิ่งบนพื้นราบ accelerometer วัด specific force โดย +Z ประมาณ +9.81 m/s² ไม่มีข้อมูล orientation ที่ใช้งานได้ เพราะ `orientation_covariance[0]=-1` และ quaternion ในข้อความเป็นค่า placeholder

## การเปิดและตรวจรับ

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amr_description amr_localization amr_gazebo
source install/setup.bash
export ROS_DOMAIN_ID=151 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=amr010_manual
ros2 launch amr_gazebo simulation.launch.py sensors:=true ekf:=true gui:=false rviz:=true software_rendering:=true
```

เปิดหน้าต่างที่สองด้วย ROS domain เดียวกันสำหรับ teleop

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=151 ROS_LOCALHOST_ONLY=1
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  --params-file "$(ros2 pkg prefix --share amr_gazebo)/config/keyboard_teleop.yaml" \
  -r cmd_vel:=/cmd_vel
```

ใช้ `ros2 topic echo --qos-reliability best_effort /imu/data_raw` ใน terminal อื่นที่ตั้ง domain เดียวกันเพื่อดูค่า IMU ในระบบนี้ไม่พบแพ็กเกจ RViz สำหรับ IMU โดยเฉพาะ RViz ใช้ Fixed Frame `odom` แสดงโมเดล TF scan ทั้งสองและประวัติ pose ของ wheel/EKF เลือก `gui:=true` เมื่อต้องการเห็นหน้าต่าง Gazebo ด้วย ส่วน `lidar:=false` เหมาะกับการทดสอบ IMU/EKF แบบไม่เรนเดอร์ LiDAR ถ้าใช้ไฟล์ world เอง ให้รวมระบบ Gazebo Sensors และ Imu ตาม `empty_world.sdf`

ทดลองเป้าตั้งต้นแยกที่ด้านหน้า หน้าเยื้องซ้ายและขวา ขอบ ±90° และด้านหลัง เทียบ intersection ของรังสีในโลกที่ pose ของรถ ณ stamp เดียวกัน ตรวจจุดสะท้อนขณะจอดและวิ่งในรอบแยก การบังลำแสงตามตัวถังเป็นส่วนหนึ่งของการจำลอง และยังคง visual/collision เดิม

## ผล LiDAR และอินเทอร์เฟซรวม

| กรณี | ผล |
|---|---|
| TC01 | **PASS** raw 721 รังสี ครอบคลุม 360° ช่วง 0.12–10 m และเฟรม `laser_frame` |
| TC02 | **PASS** filtered 360 รังสี ช่วงภาคหน้า ±90° ตาม `base_link` ภายในความละเอียด 0.50° |
| TC03 | **PASS** ได้รังสีตรงเป้าหน้า หน้าเยื้อง และเป้าขอบใน raw ทั้งจอดและเคลื่อนที่ เมื่อเป้าขอบเคลื่อนออกนอกภาคหน้าจากมุมมองรถ ตัวกรองตัดรังสีเหล่านั้น |
| TC04 | **PASS** raw มี 238 รังสีด้านหลังที่เจอตัวถังในระยะต่ำกว่า 0.50 m เป้าหลังถูกบังตามโมเดลเดิมและไม่มีใน filtered scan |
| TC05 | **PASS** จอด 60 วินาทีจำลอง อ่าน +Z มัธยฐาน 9.809 m/s² และ yaw rate ใกล้ 0 ตั้ง orientation covariance เป็น −1 และ covariance ของ accel/gyro เป็นบวก |
| TC06 | **PASS** yaw gyro ให้เครื่องหมายถูกต้องทั้งซ้ายและขวา คลาดอัตราหมุนช่วงคงตัวเทียบ Ground Truth สูงสุด 0.338% ในหกรอบ การเร่งเริ่มเดินหน้าและถอยมีค่า X เป็นบวกและลบตามลำดับ โดยพบยอดชั่วคราว +7.80 และ −9.76 m/s² |
| TC07 | **PASS** raw / filtered 7.04 / 7.04 Hz, IMU 50.01 Hz, stamp ของ scan ที่กรองตรงกับ raw เมื่อ `time_increment=0` |

ใน VMware รอบ EGL ส่งข้อมูลแต่ได้ระยะ +Inf ทั้งหมด รอบที่ใช้ X11 software rendering เห็นผลสะท้อนและบันทึกภาพได้ จึงใช้ X11 เป็นค่าเริ่มต้นของ LiDAR ใน launch นี้ หากใช้เครื่องที่รองรับ EGL ให้ลอง `headless_rendering:=true` และยืนยันผลสะท้อนด้วยเป้าทดสอบ

- [ภาพ RViz2](../ros2_ws/log/amr010/run.2otcbZ/rviz.png), [ภาพหลังเคลื่อนที่](../ros2_ws/log/amr010/run.2otcbZ/rviz-motion.png)
- [world เป้าทดสอบ](../ros2_ws/log/amr010/run.2otcbZ/sensor-targets.sdf), [scan ดิบและกรอง](../ros2_ws/log/amr010/run.2otcbZ/rviz/scans.jsonl), [metadata และเวลารับ](../ros2_ws/log/amr010/run.2otcbZ/rviz/scan-metadata.csv), [ROS graph](../ros2_ws/log/amr010/run.2otcbZ/rviz/graph.json)
- [SDF และพิกัด regression](../ros2_ws/log/amr010/run.2otcbZ/regression-model.txt), [ผลรวม](../ros2_ws/log/amr010/run.2otcbZ/summary.json)
- [ทดสอบ roll/yaw, timestamp ของรังสีแรก, intensity และสถานะระยะ](../ros2_ws/log/amr010/run.2otcbZ/filter-check.txt)


## การย้ายไปฮาร์ดแวร์

อุปกรณ์จริงเผยแพร่ `/scan` และ `/imu/data_raw` ในเฟรมเดิม ปิด bridge และ adapter ของ Gazebo แล้วใช้ `front_scan_filter` รับ scan จาก driver ตั้ง time base ให้ตรงกันและยืนยันการกลับแกนของ driver เทียบกับ TF จากเป้าจริงก่อนใช้ หลีกเลี่ยงการพลิกซ้ำในทั้ง driver และ TF วัด bias กับ covariance ของ IMU ใน SI units จากรถจริงก่อนนำค่าจำลองไปใช้งาน
