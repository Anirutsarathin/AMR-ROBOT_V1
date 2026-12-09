# AMR-010 — Wheel Odometry + IMU EKF

Baseline `v0.0.6` (`d3e71f3`) ผล Wheel Odometry เดิม AMR-009 **PASS 9/12** และได้รับการตรวจรับแบบมีข้อจำกัด

ผู้ใช้ตรวจรับด้วยตนเอง **PASS 8/8** สถานะ AMR-010 คือ **Accepted with Known Limitations** ใน `v0.0.7` ผลอัตโนมัติ **PASS 17/18** โดย **TC12 ยัง FAIL** ตามเกณฑ์ความคลาดระยะ 2% ผลสูงสุดคือ wheel-only 2.54% และ EKF 2.60% ส่วนความคลาด yaw ของ EKF สูงสุด 0.14%

## การตั้งค่าและ TF authority

`amr_localization` ใช้ `robot_localization` 3.5.5 ในโหมด 2D ที่ 40 Hz และ timeout 0.12 s `config/ekf.yaml` กำหนด measurement masks และปรับอัตรา/timeout ได้

| อินพุต | ใช้ใน EKF | เหตุผล |
|---|---|---|
| `/odom` | ความเร็วเดินหน้า `vx` เท่านั้น | ใช้ covariance ที่ Wheel Odometry เผยแพร่ (σ² 0.0025 (m/s)²) และเลี่ยงการนำ pose กับ twist จาก encoder ชุดเดียวกันมาฟิวส์เสมือนเป็นอิสระ |
| `/imu/data_raw` | `angular_velocity.z` | IMU ไม่มีทิศสัมบูรณ์ ในชุด nominal σ² ของ gyro เป็น 0.000016 (rad/s)² ค่า fixed angular scale ยังเท่าเดิม |
| Ground Truth | ใช้เปรียบเทียบออฟไลน์ | อ่าน world pose จาก Gazebo Transport ไม่มีเส้นทางเข้าสู่ EKF |

ยังไม่เพิ่มข้อบังคับ `vy=0` จาก measurement และยังไม่รวม accelerometer เพราะแรงโน้มถ่วง การเปลี่ยน pitch และ bias ต้องแยกให้ชัดก่อน ค่า angular velocity จากล้อไม่ใช้ใน EKF เนื่องจากมี bias ที่ตรวจพบใน AMR-009 ค่าความแปรปรวนนี้เป็นค่าเริ่มต้นสำหรับ Simulation และยังไม่ยืนยันบนรถจริง

`world_frame=odom`, `odom_frame=odom`, `base_link_frame=base_footprint`, `map_frame=map` ชื่อ `map` เป็นพารามิเตอร์ของ engine โดยไม่มี TF `map → odom` โหมด wheel-only ให้ estimator เดิมเผยแพร่ `odom → base_footprint` ส่วน `ekf:=true` ปิดการส่ง TF ของ wheel node โดยอัตโนมัติ Wheel node ยังคงส่ง `/odom` และ EKF เผยแพร่ `/odometry/filtered` กับ `odom → base_footprint` ส่วน TF ภายในรถมาจาก `robot_state_publisher`

## วิธีเปิดและรีเซ็ต

ใช้คำสั่ง Simulation และ RViz2 ใน [SENSOR_INTEGRATION.md](SENSOR_INTEGRATION.md) สำหรับ wheel-only ใช้ `sensors:=true ekf:=false` EKF ที่เปิดแยกด้วย `ros2 launch amr_localization ekf.launch.py use_sim_time:=true` ต้องปิด odom TF จาก wheel node ก่อน ส่วน hardware adapter ต้องใช้ time base เดียวกันกับ EKF

การทดสอบ Fortress พบว่า `robot_localization` รุ่นที่ติดตั้งยังเผยแพร่ pose จาก epoch เก่าหลัง `/clock` ย้อน แม้เปิด `reset_on_time_jump` จึงมีตัวเฝ้า `/clock` ที่สั่งปิด launch เมื่อพบเวลาย้อน การเปิดระบบใหม่ต้องทำจาก launch ทั้งชุดเพื่อเริ่ม Gazebo, wheel odometry, EKF และ TF buffers พร้อมกัน

1. หยุด teleop และรถก่อนรีเซ็ตตามแผน
2. ปิด launch ด้วย Ctrl+C หากเกิดการ reset โลกแล้ว ให้รอข้อความจาก `amr_ekf_clock_guard` และการปิดทั้งชุดให้เสร็จ
3. รันคำสั่ง launch เดิมและตรวจว่า `/clock`, `/odom` และ `/odometry/filtered` เริ่ม epoch ใหม่และ TF มี authority รายเดียวก่อนกลับมาขับ

## วิธีทดสอบ

นับเวลาจาก `/clock` ส่งคำสั่งคงที่ผ่าน `/cmd_vel` โดยใช้ตัวกรองและ watchdog เดิม ใช้ 0.20 m/s × 5 s สำหรับ 1 m และ 0.50 rad/s × π s สำหรับ 90° แล้วส่งศูนย์ การเดินหน้า ถอย หมุนทั้งสองทิศและโค้งทำซ้ำสามรอบ อ่าน /odom, /odometry/filtered, joint states, IMU และ Gazebo Ground Truth ในการขับรอบเดียวกัน จัดเวลาและหมุนเฟรมจาก pose เริ่มต้นของแต่ละกรณี ใช้ unwrapped yaw วัดความคลาดวงเต็ม ระยะทาง/มุมของคำสั่ง, ค่าจริง, ผลประมาณ และ closure ของ Ground Truth รายงานแยกกัน

การทดสอบ EKF ระยะยาวบนเครื่องสองคอร์ใช้ `lidar:=false` เพื่อลดภาระเรนเดอร์ การทดสอบ LiDAR และอินเทอร์เฟซรวมเปิด LiDAR ในโลกเป้าอีกชุดหนึ่ง ชุดทดสอบ bias เพิ่ม +0.02 rad/s ที่แกน Z ใน YAML สำเนานอก production เพื่อดูผลของ bias ที่ไม่มี absolute heading มาช่วยแก้

สำหรับรันซ้ำด้วยหลักฐานใน workspace เดิม ใช้ `runner.sh` และ `exercise.py` ใต้โฟลเดอร์ผลทดสอบที่ลิงก์ด้านล่าง แยก ROS domain และ Gazebo partition จากงานอื่นเสมอ ตัวอ่าน Ground Truth เป็นโปรแกรม Gazebo Transport สำหรับการวัดผล แหล่งอินพุตของ EKF มีเฉพาะ wheel และ IMU

**ผลรวม 17/18 PASS** เกณฑ์เดิมของ AMR-009 **PASS 9/12** คงเดิม ผลในตารางนี้เป็นการทดสอบ AMR-010 แบบจับคู่ estimator ทั้งสองจากการวิ่งเดียวกัน

| กรณี | สถานการณ์ | Wheel-only | Wheel + IMU EKF | ผล AMR-010 |
|---|---|---|---|---|
| TC08 | จอด 60 s | drift 0.000000 m | drift 0.000000 m | PASS |
| TC09 | เดินหน้าและถอย 1 m × 3 | linear error 0.019–0.212% | linear error 0.048–0.288% | PASS |
| TC10 | หมุนซ้ายและขวา 90° × 3 | yaw error 4.287–4.676% | yaw error 0.017–0.133% | PASS |
| TC11 | หมุนเต็มรอบ | yaw 359.87° | yaw 345.79° เทียบ Ground Truth 345.80° | PASS |
| TC12 | โค้ง × 3 | linear สูงสุด 2.54%, yaw สูงสุด 5.04% | linear สูงสุด 2.60%, yaw สูงสุด 0.14% | FAIL |
| TC13 | สี่เหลี่ยม 1 m ต่อด้าน | endpoint error 0.187 m | endpoint error 0.007 m, Ground Truth closure 0.188 m | PASS |
| TC14 | หน้าแล้วถอยกลับ | linear error สูงสุด 0.16% | linear error สูงสุด 0.14%, Ground Truth closure 0.004 m | PASS |
| TC15 | TF และ interfaces | ผ่านโหมด wheel-only | EKF TF authority รายเดียว, stamp ตรง 12,627 ตัวอย่าง | PASS |
| TC16 | reset และ restart | Wheel node เริ่มใหม่ร่วมกับ simulation | clock guard ปิด launch และเริ่มจากศูนย์เมื่อเปิดใหม่ | PASS |
| TC17 | IMU dropout และ recovery | Wheel `/odom` ยังทำงาน | ช่วงตัด IMU รับข้อมูล 0 ข้อความในหน้าต่างทดสอบ, EKF ส่ง 41 ข้อความและกลับมาที่ 0.286 rad/s | PASS |
| TC18 | ทำงานต่อเนื่อง ≥300 s | อ่าน wheel และ IMU โดยปิดเฉพาะ LiDAR rendering | 303.008 simulation seconds, 12,117 ข้อความ EKF, ช่วงห่างสูงสุด 50 ms | PASS |

ก่อนเริ่มแต่ละช่วงให้ทั้งสอง estimator และ Ground Truth มี origin และหัวรถที่สอดคล้องกัน มี CSV แยกคำสั่ง raw/filtered, wheel states, estimated pose และ Ground Truth ต่อ stamp เป้าหมายหมุน TC11 คือ 360° ส่วนความคลาด estimator คิดเทียบมุมจริง ใน TC13 ระยะปิดวงของ wheel/EKF เท่ากับ 0.002/0.191 m ส่วน Ground Truth closure เป็นค่าที่วัดจากตัวรถและแยกจาก endpoint estimation error

ค่าคลาด yaw rate คงตัวสูงสุดของ EKF ในหกช่วงหมุน 90° คือ **0.283%** เทียบเกณฑ์ **2%** โดย publish rate ของ EKF อยู่ที่ **39.99 Hz** และ quaternion norm ต่างสูงสุด 1.1e-16 ไม่พบ stamp ซ้ำใน epoch หลัก ตัวกรองความเร็วยังส่งศูนย์เมื่อหยุดป้อนคำสั่งในรอบทดสอบ watchdog

TC12 รอบที่สองยังคลาดระยะแม้ wheel-only และ EKF มีความคลาด yaw ต่ำในรอบนั้น ผลสอดคล้องกับความต่างระหว่างระยะจากการหมุนของล้อและระยะที่ตัวรถเคลื่อนจริง เพราะ EKF ยังรับ `vx` จาก wheel stream เดิม การทดสอบนี้ไม่ได้วัดแรงสัมผัสระหว่างโค้ง จึงยังแยกสัดส่วนของ slip กับ contact transient ไม่ได้ การหมุนเต็มรอบ สี่เหลี่ยม และไปกลับในตารางใช้หนึ่งรอบต่อกรณี

กรณี gyro bias +0.02 rad/s ในชุดแยกทำให้ yaw ของ EKF ขณะจอด 10 s เปลี่ยน **11.63°** เทียบ Ground Truth **0.00°** ผลยืนยันความจำเป็นของการระบุ gyro bias ก่อนใช้งาน ระบบไม่ใช้ absolute heading และไม่ใช้ Ground Truth แก้ bias

### หลักฐานและตรวจซ้ำ

- [ผลการทดสอบและตัวเลขรายกรณี](../ros2_ws/log/amr010/run.2otcbZ/summary.json), [CSV เปรียบเทียบที่เวลาเดียวกัน](../ros2_ws/log/amr010/run.2otcbZ/main-aligned.csv), [CSV ผลการเคลื่อนที่รายกรณี](../ros2_ws/log/amr010/run.2otcbZ/movement-results.csv), [กราฟเส้นทาง](../ros2_ws/log/amr010/run.2otcbZ/trajectory-comparison.png), [กราฟหมุนเต็มรอบ](../ros2_ws/log/amr010/run.2otcbZ/yaw-comparison.png), [CSV ทดสอบ bias](../ros2_ws/log/amr010/run.2otcbZ/bias-aligned.csv)
- [กราฟผู้เผยแพร่](../ros2_ws/log/amr010/run.2otcbZ/main/graph.json), [TF edges](../ros2_ws/log/amr010/run.2otcbZ/main/tf-edges.json), [การตรวจโหมด wheel-only](../ros2_ws/log/amr010/run.2otcbZ/wheel-mode-check.txt), [หลักฐาน clock guard และ restart](../ros2_ws/log/amr010/run.2otcbZ/guard-result.txt)
- [Xacro และ SDF regression](../ros2_ws/log/amr010/run.2otcbZ/regression-model.txt), [check_urdf](../ros2_ws/log/amr010/run.2otcbZ/check-urdf.txt), [build](../ros2_ws/log/amr010/run.2otcbZ/build.log), [ผล colcon test](../ros2_ws/log/amr010/run.2otcbZ/test-result.txt) ไม่มี unit test ที่ลงทะเบียนในสามแพ็กเกจ
- [สคริปต์ทดสอบ](../ros2_ws/log/amr010/run.2otcbZ/exercise.py), [runner](../ros2_ws/log/amr010/run.2otcbZ/runner.sh), [ตัวอ่าน Gazebo Ground Truth](../ros2_ws/log/amr010/run.2otcbZ/ground_truth.cc), [ตัววิเคราะห์](../ros2_ws/log/amr010/run.2otcbZ/analyze.py)

```bash
cd ~/AMR-V2
run="$PWD/ros2_ws/log/amr010/run.2otcbZ"
# ใช้โฟลเดอร์ใหม่ถ้าต้องการเก็บผลเดิม
out="$(mktemp -d "$PWD/ros2_ws/log/amr010/repeat.XXXXXX")"
cp "$run"/{exercise.py,ground_truth} "$out/"
bash "$run/runner.sh" "$out" main 160 lidar:=false
```

ไฟล์ข้อมูลดิบและภาพอยู่ในโฟลเดอร์ log ที่ Git ignore ไว้

## ข้อจำกัดและการย้ายไปฮาร์ดแวร์

Wheel + IMU ไม่สามารถสังเกต slip แนวเดินหน้าได้ด้วยชุด measurement นี้ gyro bias สะสมเป็นมุมและทำให้เส้นทางประมาณเอียง ในการวิ่งแบบ open-loop การปรับสถานะประมาณไม่เปลี่ยนเส้นทางจริง ก่อนย้ายไปฮาร์ดแวร์ให้ยืนยันการซิงค์เวลา แกน SI bias และ covariance ของ MPU6050 GY-521 หลีกเลี่ยงผู้เผยแพร่ odom TF ซ้ำเมื่อเปลี่ยนจาก wheel-only เป็น EKF
