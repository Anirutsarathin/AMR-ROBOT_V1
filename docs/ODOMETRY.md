# AMR-009 — Wheel Odometry และ TF

Baseline คือ `v0.0.5` (`e8623fb`) งานนี้ใช้ ROS 2 Humble และ Gazebo Fortress 6.18.0

| การตรวจรับ | ผล |
|---|---|
| AMR-009 | **Accepted with Known Limitations** สำหรับ Wheel Odometry, การตรวจสมการอิสระ, ROS 2 interfaces, TF, timestamp, QoS และ reset/restart |
| เกณฑ์ความแม่นยำเดิม | **PASS 9/12** โดย **TC07, TC08 และ TC09 ยัง FAIL** ตามเกณฑ์เดิม |

## สถาปัตยกรรม

| ทางเลือก | ผลประเมิน |
|---|---|
| A. Gazebo DiffDrive → ROS–Gazebo bridge | คำนวณจากตำแหน่ง joint ของล้อจริงใน Simulation จึงใช้ wheel odometry ได้ทันที ตรวจ topic `/model/amr_v2/odometry` และ `/model/amr_v2/tf` จากตัวติดตั้งแล้ว ข้อมูล native ใช้ชื่อเฟรมที่มีคำนำหน้าโมเดลและไม่มี covariance สำหรับการใช้งานนี้ หลังขับและ reset โลก เวลาเปลี่ยนจาก 6.060 s เป็น 0.160 s แต่ค่า odometry X ค้างที่ 0.8094 m |
| B. `/joint_states` → Wheel Odometry | ใช้ตำแหน่งล้อที่ Gazebo วัดและ bridge เดิม ควบคุม reset, covariance, ชื่อเฟรม และ TF authority ได้ใน ROS ใช้อินเทอร์เฟซเดียวกันกับ encoder ในอนาคต ต้องดูแลการอินทิเกรตและเงื่อนไข timestamp เพิ่ม |

เลือก **B** เพราะผล reset ของ Fortress หลังเคลื่อนที่ไม่ตรงกับการเริ่ม epoch ใหม่ ระบบ DiffDrive เดิมยังควบคุมล้อและส่ง odometry ของตัวเองภายใน Gazebo ส่วน ROS ใช้ `amr_wheel_odometry` เป็นผู้เผยแพร่ odometry รายเดียว การตรวจเปรียบเทียบใช้ pose จาก Gazebo Transport แยกจากอินพุตของ estimator [ซอร์ส DiffDrive ของ Gazebo Fortress](https://raw.githubusercontent.com/gazebosim/gz-sim/ign-gazebo6/src/systems/diff_drive/DiffDrive.cc)

## การคำนวณและเวลา

ตำแหน่ง `left_wheel_joint` และ `right_wheel_joint` ใช้หน่วย rad จาก `sensor_msgs/msg/JointState` ค้นดัชนีตามชื่อ joint ค่า +X ไปหน้า +Y ไปซ้าย และ yaw บวกรอบ +Z ตาม REP-103

```text
dL = rL × ΔθL               dR = rR × ΔθR
ds = (dR + dL) / 2          dψ = (dR − dL) / track
h = dψ / 2                  chord = ds × sin(h)/h  (ใช้ ds เมื่อ h = 0)
X += chord × cos(ψ + h)     Y += chord × sin(ψ + h)
ψ = ψ + dψ
q = (0, 0, sin(ψ/2), cos(ψ/2))
v = Σds / Δt                ω = Σdψ / Δt
```

อินทิเกรตทุก joint sample ที่ใช้ได้และหา twist จากผลรวมในช่วง publish อ้างเวลาจาก stamp ของ joint ไม่ใช้เวลาจริงหรือเวลาที่ข้อความมาถึง ข้าม stamp ศูนย์/ซ้ำ ตำแหน่งหาย และค่าที่ไม่ finite เมื่อ stream เดียวส่ง stamp ย้อน ให้ตั้งตำแหน่งปัจจุบันของล้อเป็นจุดเริ่มและเริ่ม odom ใหม่เป็นศูนย์ Gazebo ส่งมุมสะสมต่อเนื่อง หากอินพุตเป็นมุม wrap ให้เปิด `wrapped_angles` และต้องรับข้อมูลถี่พอให้ล้อหมุนต่ำกว่า π rad ต่อช่วง ตัวรับ TF/odometry ที่ถือข้อมูลช่วงก่อน reset ต้องล้างข้อมูล epoch เก่าด้วย

## อินเทอร์เฟซและ TF

| Topic | หน้าที่ |
|---|---|
| `/joint_states` | Gazebo JointStatePublisher → bridge → estimator และ robot_state_publisher ตัวรับ estimator ใช้ SensorData QoS และอ่านเฉพาะล้อขับ |
| `/odom` | `nav_msgs/msg/Odometry` จาก `amr_wheel_odometry` ใช้ reliable / volatile, keep-last 10 โดย pose อ้าง `odom` และ twist อ้าง `base_footprint` |
| `/tf` | estimator เผยแพร่ `odom → base_footprint` ด้วย pose/stamp เดียวกับ `/odom` robot_state_publisher เผยแพร่ joint TF ภายในรถ |
| `/tf_static` | robot_state_publisher เผยแพร่ fixed joints รวม `base_footprint → base_link` |
| `/clock` | Gazebo → ROS 2 โดย estimator และ robot_state_publisher ใช้ `use_sim_time=true` |
| `/world/amr_empty/pose/info` | Gazebo Transport สำหรับ ground truth ของการทดสอบ แยกจาก ROS `/odom` |

TF สำหรับงานนี้เริ่มที่ `odom → base_footprint → base_link` ตาม REP-105 ตั้ง `publish_odom_tf:=false` เมื่อต้องการสงวน authority ให้ EKF ในอนาคต และเก็บ wheel odometry เป็นอินพุต โดย remap topic ถ้า EKF ใช้ชื่อ `/odom` เป็นเอาต์พุต ตั้ง `wheel_odometry:=false` หากต้องการปิด node ทั้งตัว

## พารามิเตอร์ Simulation

| ค่า | หน่วยและแหล่งอ้างอิง |
|---|---|
| รัศมีล้อซ้าย / ขวา | 0.065 / 0.065 m จากครึ่งหนึ่งของ `simulation.drive_wheels.diameter` และตรวจรัศมี collision ของล้อทั้งสองใน URDF |
| ระยะล้อ | 0.445 m จาก `simulation.drive_wheels.separation` ตรวจเทียบตำแหน่ง Y ของ joint ที่ +0.2225 และ −0.2225 m |
| `publish_rate` | 40 Hz เป้าหมายตามเวลาจำลอง ความถี่จริงขึ้นกับช่วงเวลาของ joint state |
| `wrapped_angles` | false ไม่มีหน่วย ใช้มุมสะสมของ Gazebo |
| `pose_variance` | [0.0025, 0.0025, 1000, 1000, 1000, 0.01] แนวทแยง X/Y/Z หน่วย m² และ roll/pitch/yaw หน่วย rad² |
| `twist_variance` | [0.0025, 1000, 1000, 1000, 1000, 0.01] แนวทแยงเชิงเส้นหน่วย (m/s)² และเชิงมุมหน่วย (rad/s)² |

ขนาดล้ออ่านจาก YAML ของโมเดลชุดเดียวกับ DiffDrive ส่วนอัตราเผยแพร่และ covariance แยกใน `amr_gazebo/config/wheel_odometry.yaml` covariance เป็นค่า provisional ค่ามากใช้กับแกนที่ล้อวัดไม่ได้ และใช้ศูนย์นอกแนวทแยงเป็นสมมติฐานว่าไม่มี cross-correlation ยังไม่มีการประมาณ covariance จาก residual ของรถจริง

สำหรับฮาร์ดแวร์ในอนาคต ให้ bridge encoder ส่งมุมสะสมหน่วย rad และ timestamp การวัดของล้อทั้งสองใน JointState ใช้ทิศบวกไปหน้า ยืนยัน ticks/rev, อัตราทด, polarity, รัศมีกลิ้งแยกซ้าย–ขวา และ effective track จากการวัดก่อนใช้งาน ค่า legacy 0.415 m ยังเป็นประวัติและคงอยู่ใน `hardware_calibration` ค่าจำลองยังเป็น 0.445 m

## เปิด Gazebo และดูใน RViz2

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amr_description amr_gazebo
source install/setup.bash
export ROS_DOMAIN_ID=126 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=amr009_odom
ros2 launch amr_gazebo simulation.launch.py drive:=true wheel_odometry:=true publish_odom_tf:=true
```

เลือก ROS domain สำหรับ Simulation และใช้ค่าเดียวกันทุก terminal ใช้ `gui:=false` สำหรับ headless และใช้คำสั่ง teleop เดิมเมื่อต้องการขับ [KEYBOARD_CONTROL.md](KEYBOARD_CONTROL.md)

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=126 ROS_LOCALHOST_ONLY=1
rviz2 --ros-args -p use_sim_time:=true
```

- ตั้ง Fixed Frame เป็น `odom` เพิ่ม RobotModel โดยเลือก Description Topic `/robot_description` จาก simulation
- เพิ่ม TF เพื่อดู `odom`, `base_footprint` และ `base_link`
- เพิ่ม Odometry เลือก `/odom` ตั้ง Shape เป็น Arrow หรือ Axes และเปิด covariance เมื่อต้องการตรวจค่า
- สำหรับแนวเส้นทาง ตั้ง Keep เช่น 500 และ Position Tolerance เช่น 0.03 m ใน Odometry display เพื่อเก็บรอย pose ย้อนหลัง ดูเส้นต่อเนื่องเทียบ ground truth จากกราฟการทดสอบด้านล่าง

## วิธีทดสอบและเกณฑ์

ใช้คำสั่งคงที่ผ่าน `/cmd_vel` ให้ตัวกรอง/Watchdog ของ AMR-007 ทำงาน ขับตามเวลา simulation แล้วส่งศูนย์ตามแผน เช่น 0.20 m/s × 5 s และ 0.50 rad/s × π s สำหรับเป้าหมาย 1 m และ 90° การสั่งหยุดใช้ระยะเวลาที่กำหนดไว้ การอ่าน pose ของ Gazebo ใช้เฉพาะวัดผล ทำซ้ำเดินหน้า ถอย หมุนทั้งสองด้าน และวิ่งโค้งอย่างละสามรอบ

เทียบโดยเลื่อนจุดเริ่มและแกน yaw ของแต่ละแหล่งเข้าสู่ frame เริ่มต้นเดียวกัน แล้ว interpolate Ground Truth และ joint position/velocity ที่ stamp ของ odometry แยก epoch หลัง reset มุมเต็มรอบใช้ unwrapped yaw ความคลาดของการขับวัดจากเป้าหมายเทียบ Ground Truth ส่วนความคลาด odometry วัดจากระยะทางหรือมุมสะสมที่ประมาณได้เทียบ Ground Truth ที่ timestamp เดียวกัน คำนวณ velocity error จากผลต่างกับความเร็วที่หาจาก pose ตามเวลา

เกณฑ์เดิมคือ ระยะทางผิดพลาด ≤ 2%, มุมผิดพลาด ≤ 5%, square endpoint odom เทียบ Ground Truth ≤ 0.10 m, drift เมื่อจอด ≤ 0.005 m ใน 60 s, ความถี่ 30–50 Hz และ stamp, quaternion และ TF authority ถูกต้อง รายงาน square closure ของแต่ละแหล่งแยกจาก endpoint error

## ผลทดสอบ

**PASS 9/12** ตามเกณฑ์เดิม Xacro, `check_urdf` และ `colcon build` ผ่านทั้งสองแพ็กเกจ เทียบ URDF ที่สร้างใหม่กับ `v0.0.5` ตรงกันแบบไบต์ต่อไบต์ ตรวจ exact arc, ค่า NaN, stamp ศูนย์/ซ้ำ, มุม wrap และ reset เพิ่มด้วยข้อมูลทดสอบ

| กรณี | คำสั่ง/การตรวจ | Ground Truth หรือหลักฐานอิสระ | Wheel Odometry และความคลาด | ผล |
|---|---|---|---|---|
| TC01 | จอด 60.000 s | Ground Truth drift 0.000097 m | Odometry drift **0.000128 m** | PASS |
| TC02 | เดินหน้า +1 m ที่ ±0.20 m/s เป็นเวลา 5 s × 3 | ระยะตามแกนหน้า 0.993 ถึง 0.997 m | 0.995 ถึง 0.999 m คลาดระยะสะสม 0.01 ถึง 0.09% | PASS |
| TC03 | ถอย −1 m ที่ ±0.20 m/s เป็นเวลา 5 s × 3 | ระยะตามแกนหน้า -1.001 ถึง -0.997 m | -1.000 ถึง -0.999 m คลาดระยะสะสม 0.12 ถึง 0.19% | PASS |
| TC04 | หมุนซ้าย +90° ที่ ±0.50 rad/s เป็นเวลา 3.142–3.143 s × 3 | yaw 85.71 ถึง 86.05° | yaw 89.47 ถึง 89.81° คลาด 4.30 ถึง 4.77% | PASS |
| TC05 | หมุนขวา −90° ที่ ±0.50 rad/s เป็นเวลา 3.142–3.143 s × 3 | yaw -86.06 ถึง -85.70° | yaw -89.81 ถึง -89.41° คลาด 3.89 ถึง 4.61% | PASS |
| TC06 | หมุน +360° ที่ +0.50 rad/s เป็นเวลา 12.567 s × 3 | yaw แบบ unwrapped 344.56 ถึง 346.43° | yaw 359.62 ถึง 359.90° คลาด 3.81 ถึง 4.40% | PASS |
| TC07 | โค้ง +0.15 m/s, +0.40 rad/s เป็นเวลา 3 s × 3 เป้าหมายระยะทาง 0.45 m, yaw 68.75° | ระยะสะสม 0.438 ถึง 0.448 m, yaw 64.95 ถึง 67.97° | ระยะสะสมคลาด 0.39 ถึง 2.22%, yaw คลาด 0.64 ถึง 5.05% | FAIL |
| TC08 | สี่เหลี่ยม 1 m ต่อด้าน × 3 | Ground Truth closure 0.178 ถึง 0.216 m | Odometry closure 0.005 ถึง 0.011 m และ endpoint ต่าง 0.168 ถึง 0.206 m | FAIL |
| TC09 | หน้า 1 m แล้วถอย 1 m × 3 | Ground Truth closure 0.021 ถึง 0.039 m | Odometry closure 0.000 ถึง 0.003 m และ endpoint ต่าง 0.020 ถึง 0.039 m ความคลาดระยะขาถอย 1.03 ถึง 2.47% | FAIL |
| TC10 | TF และ publisher | พบบน ROS graph 1 publisher ของ /odom และ 18 TF edges | stamp และ pose ตรงกัน 8,107/8,107 ข้อความ ทดสอบ `publish_odom_tf:=false` แล้ว /odom ยังส่งและเหลือ robot_state_publisher บน /tf | PASS |
| TC11 | stamp, quaternion และ QoS | nearest Ground Truth stamp ห่างสูงสุด 9 ms | 39.99 Hz ตามเวลา Simulation, คาบมัธยฐาน 25 ms, quaternion norm คลาดสูงสุด 1.1e-16 | PASS |
| TC12 | reset โลกและเปิด Gazebo ใหม่ | /clock ย้อน 198.192 → 0.000 s | Odom เริ่มที่ X=Y=0 และ stamp 0.001 s หลัง reset เปิดใหม่เริ่มจากศูนย์ที่ 0.003 s และขับต่อถึง X=0.399 m | PASS |

แต่ละช่วงขับส่งคำสั่งศูนย์ตามแผนและรอให้รถหยุด 0.7–0.8 s ในชุดมาตรฐาน เกณฑ์หยุดของการวิเคราะห์ใช้ความเร็วล้อทั้งสองต่ำกว่า 0.02 rad/s ในท้ายช่วง ช่วงทดสอบย่อยทั้งหมดและเวลาส่งคำสั่งจริงอยู่ใน `events.json` ตารางใช้ผลต่าง ตำแหน่ง/yaw ในกรอบเริ่มต้นของแต่ละกรณี ส่วน aligned CSV ใช้จุดเริ่มร่วมต่อ epoch เพื่อให้เห็น drift ที่สะสมทั้งรอบ

TC07 คลาดเกินเกณฑ์อย่างน้อยหนึ่งซ้ำทั้งด้านระยะและมุม ในโค้งรอบแรกค่ามัธยฐานของ yaw rate อยู่ที่ 0.3828 rad/s เทียบ odom 0.4000 rad/s ส่วนโค้งรอบสองความเร็วเดินหน้าจริงมัธยฐาน 0.1463 m/s เทียบ odom 0.1500 m/s ผลต่างในช่วงเคลื่อนที่สอดคล้องกับการลื่นไถลและการเปลี่ยนสภาพสัมผัสของล้อ แต่ข้อมูลนี้ยังแยกผลของ friction แต่ละคู่ไม่ได้

สำหรับ TC08 การหมุนหลายมุมสะสม yaw error ทำให้ path closure ของ odom ดูดีกว่า Ground Truth ตัวอย่างรอบหลัก odom สะสม 359.04° แต่ Ground Truth สะสม 345.79° TC09 รอบหลักมีความคลาดระยะขาถอย 2.47% ช่วงถอยและเปลี่ยนทิศมีผลต่างระยะ แม้ล้อทั้งสองยังทำตามคำสั่งหลังผ่านช่วงเปลี่ยน

ทดสอบวัดล้อพยุงแยก พบยอดยก 3.25 มม. ช่วงเปลี่ยนไปถอย ในช่วงหมุนอยู่กับที่ซึ่งพื้นผิวล้อพยุงอยู่ใกล้พื้นในระยะ 0.20 มม. ยังวัดความต่าง yaw rate มัธยฐานได้ 0.0215 rad/s ความคลาดเชิงมุมจึงยังเกิดได้แม้ไม่เห็นการยกของล้อพยุง การวัดนี้อิงตำแหน่งเรขาคณิตและไม่ได้วัดแรงกดที่ล้อ

### หลักฐานในเครื่อง

- [รายงาน JSON รอบหลัก](../ros2_ws/log/amr009/run.j2TFn7/summary.json), [รอบซ้ำ 2](../ros2_ws/log/amr009/run.j2TFn7/repeat2/summary.json), [รอบซ้ำ 3](../ros2_ws/log/amr009/run.j2TFn7/repeat3/summary.json), [ช่วงทดสอบและเวลา](../ros2_ws/log/amr009/run.j2TFn7/main/events.json)
- [CSV เทียบ odometry และ ground truth ที่เวลาเดียวกัน](../ros2_ws/log/amr009/run.j2TFn7/main/aligned.csv), [CSV รอบซ้ำ 2](../ros2_ws/log/amr009/run.j2TFn7/repeat2/aligned.csv), [CSV รอบซ้ำ 3](../ros2_ws/log/amr009/run.j2TFn7/repeat3/aligned.csv), [คำสั่ง](../ros2_ws/log/amr009/run.j2TFn7/main/commands.csv), [คำสั่งผ่านตัวกรอง](../ros2_ws/log/amr009/run.j2TFn7/main/filtered.csv), [สถานะล้อ](../ros2_ws/log/amr009/run.j2TFn7/main/joints.csv), [Gazebo ground truth](../ros2_ws/log/amr009/run.j2TFn7/main/ground-truth.csv)
- [กราฟเส้นทางหลัก](../ros2_ws/log/amr009/run.j2TFn7/trajectories.png), [กราฟ yaw เต็มรอบ](../ros2_ws/log/amr009/run.j2TFn7/full-rotation.png), [กราฟเส้นทางรอบซ้ำ 2](../ros2_ws/log/amr009/run.j2TFn7/repeat2/trajectories.png), [กราฟเส้นทางรอบซ้ำ 3](../ros2_ws/log/amr009/run.j2TFn7/repeat3/trajectories.png)
- [ROS graph](../ros2_ws/log/amr009/run.j2TFn7/main/graph.json), [TF edges](../ros2_ws/log/amr009/run.j2TFn7/main/tf-edges.json), [ROS parameters/QoS](../ros2_ws/log/amr009/run.j2TFn7/live-parameters.txt), [ปิด odom TF](../ros2_ws/log/amr009/run.j2TFn7/tf-disabled-graph.txt), [reset และ restart](../ros2_ws/log/amr009/run.j2TFn7/main/time-jumps.json)
- [DiffDrive ก่อน reset](../ros2_ws/log/amr009/run.j2TFn7/native-before-reset.txt), [DiffDrive หลัง reset](../ros2_ws/log/amr009/run.j2TFn7/native-after-reset.txt), [หลักฐาน caster lift](../ros2_ws/log/amr009/run.j2TFn7/diagnostic/caster/caster-summary.json), [CSV ระดับ caster](../ros2_ws/log/amr009/run.j2TFn7/diagnostic/caster/caster-height.csv)
- [Build](../ros2_ws/log/amr009/run.j2TFn7/build.txt), [check_urdf](../ros2_ws/log/amr009/run.j2TFn7/check-urdf.txt), [เทียบ URDF baseline](../ros2_ws/log/amr009/run.j2TFn7/baseline-verification.txt), [smoke test](../ros2_ws/log/amr009/run.j2TFn7/estimator-smoke.txt)

บันทึกอยู่ใน `ros2_ws/log/amr009/` ซึ่ง Git ignore ไว้

### ตรวจซ้ำก่อนออก v0.0.6

สร้าง URDF จาก Xacro ของปัจจุบันและจาก `v0.0.5` ได้ไฟล์เหมือนกันทุกไบต์ `check_urdf` และ `colcon build` ผ่านทั้ง `amr_description` และ `amr_gazebo` การตั้งค่า DiffDrive และ JointStatePublisher ที่สร้างตอน launch ตรงกับ baseline และตัวกรองคำสั่ง, watchdog และการตั้งค่าคีย์บอร์ดคงเดิม การขับและหยุดใน Gazebo รอบตรวจซ้ำพบผู้เผยแพร่ `/odom` รายเดียวและ TF `odom → base_footprint` ตรงกับ pose และ stamp ของ `/odom` ครบ **201/201** ตัวอย่าง การตรวจรอบนี้คงผลความแม่นยำเดิม **PASS 9/12**

## ผลวิเคราะห์ AMR-009-R01 และข้อจำกัด

- คำนวณ odometry อิสระจาก Joint State CSV เทียบกับ `/odom` **8,107 ข้อความ** ตำแหน่ง XY ต่างสูงสุด **2.26e-12 m** และ yaw ต่างสูงสุด **3.33e-12 rad** ผลนี้รองรับความถูกต้องของการอินทิเกรตในข้อมูลที่ทดสอบ
- การหมุนซ้ายและขวาที่ 0.10, 0.20, 0.30 และ 0.50 rad/s เงื่อนไขละสามรอบรวม **24 รอบ** พบว่าอัตราหมุน Ground Truth ช่วงคงตัวต่ำกว่าที่มุมล้อบอก **4.30%** ระยะศูนย์ล้อ **0.445 m** เทียบกับระยะระหว่างขอบนอก **0.465 m** การวัดพบความเร็วลื่นตามแนวยาวที่ขอบนอกใกล้ศูนย์และที่ขอบในประมาณ 9.57 mm/s ขณะหมุน พฤติกรรมนี้สนับสนุนสมมติฐานว่าระยะสัมผัสที่ขอบนอกอธิบายความคลาดเชิงมุม การกระจายแรงสัมผัสยังไม่ได้ยืนยัน
- **TC07 FAIL** ความคลาดระยะสูงสุด **2.22%** และมุมสูงสุด **5.05%**
- **TC08 FAIL** จุดปลาย odometry ต่างจาก Ground Truth **0.168–0.206 m** ระยะปิดวงของ Ground Truth เองอยู่ที่ **0.178–0.216 m**
- **TC09 FAIL** ความคลาดระยะขาถอยของรอบที่ไม่ผ่านสูงสุด **2.47%** การสังเกตในรอบกลับทิศแยกพบล้อพยุงยกสูงสุด **18.41 mm** ความสัมพันธ์กับความคลาดของ TC09 รอบเดิมยังไม่ยืนยัน
- การทดลองคำนวณ TC08 ออฟไลน์คูณเฉพาะ Δyaw ด้วย 0.957 จาก Joint State ชุดเดิม จุดปลายต่างจาก Ground Truth ลดจาก **0.1676 m** เหลือ **0.0329 m** หรือลดลง **80.4%** เป็นผลของการคำนวณออฟไลน์แบบ wheel-only และไม่มี EKF ในการทดลองนี้ เส้นทางที่รถจำลองวิ่งจริงคงเดิม

- มวล การเสียดทาน effective track และ covariance ยังต้องยืนยันกับรถจริง การทดลองใช้ Visual Geometry, มวล R02, collision R04 และค่าคาลิเบรตเดิม
- เมื่อเวลาจำลองย้อน estimator เริ่ม epoch ใหม่บน joint sample แรก การประมวลผลปลายทางที่อาศัย TF ย้อนหลังต้องล้างข้อมูลเก่าตามการ reset

### วิธีทำซ้ำและหลักฐาน R01

เปิดโลกพื้นราบแยก ROS domain และ Gazebo partition ด้วย launch ในคู่มือนี้ เก็บ `/joint_states`, `/odom`, `/cmd_vel`, คำสั่งหลังกรอง และ pose โมเดลจาก Gazebo Transport การหมุนแต่ละรอบส่งคำสั่งคงที่ 3 s ตามเวลาจำลองผ่าน guard เดิม แล้วส่งศูนย์ 0.85 s หาค่าช่วงคงตัวตั้งแต่ 0.75 s หลังเริ่มจนถึง 0.15 s ก่อนสั่งหยุด แยก epoch เมื่อเวลาย้อนและ interpolate Ground Truth ที่ joint/odom stamp คำนวณ pose อิสระจากผลต่างมุมล้อด้วย complex exponential ของ body twist การตรวจ contact ใช้สำเนา SDF ชั่วคราวที่เพิ่มเฉพาะเซนเซอร์วัดตำแหน่งสัมผัส

ผู้ที่มีหลักฐานใน workspace เดิมสามารถรันสคริปต์ที่ลิงก์ด้านล่างได้ โฟลเดอร์บันทึกอยู่ใต้ `ros2_ws/log/` ซึ่ง Git ignore

```bash
cd ~/AMR-V2
base="$PWD/ros2_ws/log/amr009/run.j2TFn7"
r01="$PWD/ros2_ws/log/amr009-r01/run.DB8R11"
OPENBLAS_NUM_THREADS=1 MPLCONFIGDIR="$r01/mpl" python3 -B "$r01/analysis.py" "$base" "$r01"
python3 -B "$r01/contact-analysis.py" "$r01"
```

- [รายงาน R01](../ros2_ws/log/amr009-r01/run.DB8R11/REPORT_TH.md), [สคริปต์วิเคราะห์อิสระ](../ros2_ws/log/amr009-r01/run.DB8R11/analysis.py), [ผลเทียบกับ odometry CSV](../ros2_ws/log/amr009-r01/run.DB8R11/main-offline.csv)
- [Angular sweep 24 รอบ](../ros2_ws/log/amr009-r01/run.DB8R11/sweep-cases.csv), [กราฟ angular sweep](../ros2_ws/log/amr009-r01/run.DB8R11/angular-sweep.png), [หลักฐานจุดสัมผัส](../ros2_ws/log/amr009-r01/run.DB8R11/contact-summary.json)
- [TC07 แยกช่วง](../ros2_ws/log/amr009-r01/run.DB8R11/combined-breakdown.csv), [TC08 แปดช่วง](../ros2_ws/log/amr009-r01/run.DB8R11/square-breakdown.csv), [กราฟ TC08 เปรียบเทียบออฟไลน์](../ros2_ws/log/amr009-r01/run.DB8R11/square-comparison.png), [TC09 แยกช่วง](../ros2_ws/log/amr009-r01/run.DB8R11/return-original-breakdown.csv), [การกลับทิศพร้อมข้อมูล caster](../ros2_ws/log/amr009-r01/run.DB8R11/returns-cases.csv)

## ส่งต่องาน AMR-010

ฮาร์ดแวร์ที่ผู้ใช้ยืนยันแล้ว

| อุปกรณ์ | ข้อมูลสำหรับการทดสอบถัดไป |
|---|---|
| LiDAR | YDLIDAR X4 Pro, raw `/scan` และสแกนกรองด้านหน้า 180° ทาง `/scan_filtered` |
| IMU | MPU6050 GY-521 มี accelerometer 3 แกนและ gyroscope 3 แกน ไม่มี magnetometer |

เปรียบเทียบ **Wheel-only Odometry**, **Wheel Odometry + IMU EKF** และ **Independent Ground Truth** บนชุดคำสั่งและช่วงเวลาเดียวกัน อ่าน Ground Truth เฉพาะในเครื่องมือวัดผล เมื่อทดสอบ EKF ให้เปิด wheel odometry พร้อม `publish_odom_tf:=false` ส่ง wheel odometry ทาง topic อินพุตเฉพาะ (เช่น `/wheel/odom`) และให้ EKF เป็นผู้เผยแพร่ `odom → base_footprint` เพียงรายเดียว ส่วน `base_footprint → base_link` ยังมาจาก robot_state_publisher กำหนด covariance และตรวจหน่วย ทิศแกน เวลา และ gyro bias ก่อนเปรียบเทียบผล
