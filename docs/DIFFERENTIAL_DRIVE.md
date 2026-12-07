# AMR-007 — Differential Drive ใน Gazebo Fortress

## การเชื่อมต่อ

`/cmd_vel` → `amr_sim_cmd_guard` → `/amr_sim/cmd_vel` → `ros_gz_bridge` → `/model/amr_v2/cmd_vel` → Gazebo DiffDrive

`simulation.launch.py` ขยาย Xacro จาก `amr_description` และแนบ DiffDrive กับ JointStatePublisher ให้เฉพาะ XML ที่ใช้ spawn ใน Gazebo เมื่อ `drive:=true` รูปทรงและตำแหน่ง joint ในแพ็กเกจ description ใช้ baseline `v0.0.3` รวมมวล R02, Collision R04 และ Legacy Calibration โมเดล simulation ขับเฉพาะ `left_wheel_joint` กับ `right_wheel_joint` ล้อพยุงยังเป็น passive joints

## พารามิเตอร์

| ค่า | ค่าเริ่มต้น | ความหมาย |
|---|---:|---|
| รัศมีล้อ | 0.065 m | ครึ่งหนึ่งของ `simulation.drive_wheels.diameter` ใน `amr_description/config/robot_parameters.yaml` ตรวจเทียบกับกระบอก collision |
| ระยะล้อ | 0.445 m | `simulation.drive_wheels.separation` ตรวจจากผลต่าง Y ของ joint ที่ +0.2225 และ −0.2225 m และตรวจการวางแนวเพลาก่อน spawn |
| `max_linear_velocity` | 0.30 m/s | จำกัด `linear.x` แบบสมมาตร หน้าเป็นบวกตาม REP-103 |
| `max_angular_velocity` | 1.00 rad/s | จำกัด `angular.z` แบบสมมาตร หมุนซ้ายเป็นบวก |
| `command_timeout` | 0.35 s | เวลาจริงแบบ monotonic นับจากคำสั่งที่รับล่าสุด ไม่ขึ้นกับเวลาจำลองหรือการ Pause |
| `publish_rate` | 40 Hz | ความถี่ส่งคำสั่งรวมถึงคำสั่งศูนย์เมื่อหมดเวลา |

ค่าขีดจำกัดและเวลาอยู่ใน `amr_gazebo/config/drive_sim.yaml` เลือกไฟล์อื่นด้วย `drive_config:=/absolute/path.yaml` ทุกองค์ประกอบของ Twist ต้อง finite ตัวกรองส่งเฉพาะ `linear.x` และ `angular.z` เมื่อรับคำสั่งศูนย์หรือข้อมูลไม่ finite จะส่งศูนย์ทันที เมื่อขาดคำสั่งจะส่งศูนย์ในรอบ timer ถัดไปและส่งศูนย์ซ้ำ

## ROS 2 topics

| Topic | ประเภท | หน้าที่ |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | คำสั่งขับเข้าตัวกรอง |
| `/amr_sim/cmd_vel` | `geometry_msgs/msg/Twist` | คำสั่งที่ผ่านตัวกรองสำหรับ bridge ไป Gazebo เท่านั้น |
| `/joint_states` | `sensor_msgs/msg/JointState` | สถานะล้อขับและ caster จาก Gazebo ไปยัง ROS 2 |
| `/clock` | `rosgraph_msgs/msg/Clock` | เวลาจำลองจาก Gazebo |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | `robot_state_publisher` เผยแพร่ TF ภายในตัวหุ่นยนต์ |

Odometry และ TF ที่ DiffDrive สร้างใน Gazebo ไม่ถูก bridge ไปยัง ROS 2 งานนี้จึงยังไม่ได้กำหนดสถาปัตยกรรม `odom` หรือ `odom → base_link`

## เปิดและทดสอบด้วยคำสั่ง

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amr_description amr_gazebo
source install/setup.bash
export ROS_DOMAIN_ID=109 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=amr007_validation
ros2 launch amr_gazebo simulation.launch.py
```

ใช้ `gui:=false` เมื่อต้องการเปิดเฉพาะ server หรือ `drive:=false` เพื่อเปิดโหมด static เหมือน AMR-006 เปิด terminal อีกหน้าต่างด้วย ROS domain และ Gazebo partition เดียวกัน

```bash
cd ~/AMR-V2/ros2_ws
source install/setup.bash
export ROS_DOMAIN_ID=109 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=amr007_validation
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.20}}'
```

กด Ctrl+C เพื่อทดสอบ timeout หรือส่งศูนย์ด้วย `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'` หากเปิดค้างไว้ สังเกตชุดคำสั่งผ่าน `ros2 topic echo /amr_sim/cmd_vel` และอ่านความเร็วล้อจาก `/joint_states` ส่วน ground truth ใช้ Gazebo `/world/amr_empty/pose/info`

## ผลทดสอบจริง

ทดสอบ Gazebo Fortress 6.18.0 พื้นราบ ปิดแร็ค ใช้ไฟล์ baseline `v0.0.3` สำหรับมวลและ collision ขยาย Xacro และ `check_urdf` ผ่าน Build สำเร็จทั้ง `amr_description` และ `amr_gazebo` ทดสอบว่า XML เปลี่ยนเฉพาะการแทรกปลั๊กอินลงในสำเนาที่ส่งไป Gazebo และปฏิเสธการเริ่มเมื่อระยะเพลาใน YAML ต่างจากตำแหน่ง joint

| การทดสอบ | คำสั่งที่ส่ง (m/s, rad/s) | ล้อซ้าย / ขวาที่วัดได้ (rad/s) | Ground truth จาก Gazebo | ผล |
|---|---:|---:|---|---|
| เดินหน้า | (+0.20, 0) | +3.077 / +3.077 | +0.414 m ตามหัวรถเริ่มต้น | PASS |
| ถอยหลัง | (−0.20, 0) | −3.077 / −3.077 | −0.414 m ตามหัวรถเริ่มต้น | PASS |
| หมุนซ้าย | (0, +0.50) | −1.712 / +1.712 | yaw +56.49° | PASS |
| หมุนขวา | (0, −0.50) | +1.712 / −1.712 | yaw −56.98° | PASS |
| เดินหน้าและหมุนซ้าย | (+0.15, +0.40) | +0.938 / +3.677 | +0.280 m ตามหัวรถเริ่มต้น และ yaw +45.18° | PASS |
| คำสั่งศูนย์ | (0, 0) หลังทุกการเคลื่อนที่ | ≈0 / ≈0 ช่วงท้าย | รถหยุดหลังคายการเคลื่อนที่ช่วงเปลี่ยน ก่อนนิ่งเคลื่อนเพิ่มได้ถึง 8.9 มม. ตามแกนหัวรถเริ่มต้น | PASS |
| ขาดคำสั่ง | หยุดส่งหลัง (+0.20, 0) | ≈0 / ≈0 ช่วงท้าย | ตัวกรองส่งศูนย์หลัง 0.370 s ตามนาฬิกาจริง รถเคลื่อนหน้าอีก 0.067 m ในเฟสนี้ก่อนหยุด | PASS |
| ขีดจำกัดบวก | (+0.75, +1.80) → (+0.30, +1.00) | +1.192 / +8.038 | +0.277 m ตามหัวรถเริ่มต้น และ yaw +115.99° | PASS |
| ขีดจำกัดลบ | (−0.75, −1.80) → (−0.30, −1.00) | −1.192 / −8.038 | −0.284 m ตามหัวรถเริ่มต้น และ yaw −113.25° | PASS |
| ปฏิเสธ NaN | (NaN, +0.50) ขณะเดินหน้า | ≈0 / ≈0 ช่วงท้าย | ได้คำสั่งศูนย์ภายใน 0.016 s และรถหยุด | PASS |

ค่าล้อในช่วงเคลื่อนที่เป็นค่ามัธยฐานเมื่อผ่านช่วงเริ่มต้น อ่านจาก `/joint_states` ค่าระยะในตารางคือการฉายการเปลี่ยนตำแหน่งลงบนแกนหน้ารถ ณ ต้นช่วง ความเร็วตัวรถช่วงคงตัวในการเดินตรงได้ประมาณ ±0.200 m/s ในการหมุนอยู่กับที่วัด yaw rate ได้ประมาณ ±0.4785 rad/s เทียบกับคำสั่ง ±0.500 และกรณีผสมได้ประมาณ (+0.150 m/s, +0.3828 rad/s) เทียบกับ (+0.150, +0.400) ความต่างเชิงมุมราว 4.3% คือความคลาดของการเคลื่อนที่จาก kinematics ของล้อ ผลทดสอบนี้ไม่ได้แยกสัดส่วนที่มาจาก slip, caster หรือ contact solver

**Physics regression แบบสถิต PASS** ตั้งแต่เวลา 0.003 ถึง 60.003 s โดยไม่ส่งคำสั่งก่อนเริ่ม รถอยู่ในท่าระดับ การตรวจจาก pose ครอบคลุมช่วงเคลื่อนและหยุด พบ Collision ตัวถังต่ำสุด **59.125 มม. เหนือพื้น** จึงไม่พบหลักฐานว่าตัวถังชนพื้นในตัวอย่างที่บันทึก ล้อขับอยู่ใกล้พื้นภายในประมาณ 0.30 มม. ล้อพยุงหมุนและปรับแนวแบบ passive และยกจากพื้นชั่วคราวสูงสุดประมาณ **4.59 มม.** พบ pitch ชั่วคราวสูงสุดประมาณ **0.79°** ในการทดสอบขีดจำกัดทิศลบ รถกลับมานิ่งหลังหยุด การวัดช่องว่างใช้ geometry และ pose จาก Gazebo ผลนี้ยังไม่ใช่การวัดแรงสัมผัสหรือการรับรองว่าล้อพยุงแตะพื้นตลอดเวลา

ตรวจ ROS graph แล้ว `/tf` และ `/tf_static` มีผู้เผยแพร่เพียง `robot_state_publisher` และไม่มีผู้เผยแพร่ ROS `/odom` ในการทดสอบนี้

### หลักฐานและรันซ้ำ

เก็บผลไว้ที่ `ros2_ws/log/amr007/final/` ซึ่ง Git ignore ไว้

- [คำสั่งที่ส่ง](../ros2_ws/log/amr007/final/commands.csv), [คำสั่งหลังกรอง](../ros2_ws/log/amr007/final/filtered.csv), [ความเร็วล้อและ caster](../ros2_ws/log/amr007/final/wheels.csv)
- [Ground-truth pose](../ros2_ws/log/amr007/final/ground-truth.csv), [สรุปผลรายกรณี](../ros2_ws/log/amr007/final/summary.json), [ความสูงล้อจากพื้น](../ros2_ws/log/amr007/final/wheel-ground.txt), [ROS graph](../ros2_ws/log/amr007/final/ros-graph.txt)
- [ภาพก่อนเคลื่อนที่](../ros2_ws/log/amr007/final/settled.png), [ภาพหลังผ่านชุดคำสั่งเคลื่อนที่](../ros2_ws/log/amr007/final/movement.png)
- [สคริปต์ส่งชุดทดสอบ](../ros2_ws/log/amr007/final/exercise.py), [ตัวอ่าน pose จาก Gazebo](../ros2_ws/log/amr007/final/sample.cc), [สคริปต์วิเคราะห์](../ros2_ws/log/amr007/final/analyze.py)

สำหรับไฟล์หลักฐานที่มีสคริปต์ครบ สามารถรันชุดทดสอบซ้ำโดยเปิด launch ใหม่ใน domain และ partition แยกแล้วรัน `python3 -B log/amr007/final/exercise.py <โฟลเดอร์ผลทดสอบใหม่>` ที่มีอยู่ก่อนแล้ว สคริปต์จอดนิ่ง 60 s และส่งคำสั่งจริงให้ simulation จึงควรใช้กับโลกทดสอบที่ว่างเท่านั้น

## ข้อจำกัด

- อัตราหมุนจริงในชุดทดสอบหมุนอยู่กับที่ต่ำกว่าคำสั่งประมาณ **4.3%** ยังใช้คำสั่งเชิงมุมตามเดิมและยังไม่ปรับค่าชดเชย Angular Velocity
- ล้อพยุงยกจากพื้นชั่วคราวสูงสุดประมาณ **4.59 มม.** ตามการคำนวณจาก pose ของ Gazebo ผลการทดสอบนี้ใช้พื้นราบและปิดแร็ค
- มวลที่ใช้ใน Simulation **ยังไม่ได้ยืนยันกับฮาร์ดแวร์จริง** และคุณสมบัติการเสียดทานของล้อยังไม่ได้สอบเทียบ
- ตัวกรองตรวจการขาดคำสั่งเมื่อ node, bridge และ Gazebo ยังทำงาน การหยุดเมื่อโปรเซสใดโปรเซสหนึ่งขัดข้องยังไม่ได้ทดสอบ และระบบนี้ยังไม่ใช่อินเทอร์เฟซสำหรับฮาร์ดแวร์
