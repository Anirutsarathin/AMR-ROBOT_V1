# AMR-005 — Approved Geometry V0.5

โมเดล `amr_description` ใช้ Geometry V0.5 ซึ่งเป็นรูปทรงที่ได้รับอนุมัติสำหรับการแปลงครั้งนี้ ค่าที่อนุมัติเป็นรูปทรงสำหรับแสดงผลและยังต้องสอบเทียบกับฮาร์ดแวร์

| รายการ | สถานะ |
|---|---|
| AMR-005 | **Visual Model Accepted** — ผู้ใช้อนุมัติ Geometry V0.5 และผลตรวจ R10 |
| Physics Validation | **PASS สำหรับ R04 Static Stability และ Joint Rotation แบบยึดโมเดล** — ยังไม่ได้ทดสอบการวิ่ง |
| Hardware Calibration | **Pending** — ยังต้องวัดค่ากับรถจริง |

## แหล่งข้อมูลและการเปรียบเทียบ

- [AMR_V2_3D_v05.html](reference/robot/AMR_V2_3D_v05.html) ใช้สูตรใน `draw()`, `box()`, `cyl()` และ `panel()` สำหรับรูปทรง สี ขนาด และพิกัด แร็คไม่ได้เป็นส่วนหนึ่งของรูปทรงหน้า HTML ที่เปิดโดยค่าเริ่มต้น
- [amr_geometry_v04 (1).json](<reference/robot/amr_geometry_v04 (1).json>) ระบุหน่วย m, reference `base_link`, รูปทรง 5 ค่า, XYZ ของอุปกรณ์ 9 ตัว, RPY ของเซนเซอร์ 5 ตัว, ระยะล้อ 0.445 m และสถานะ `provisional_visual_geometry_not_hardware_calibration`
- ค่าเริ่มต้นของ HTML ตรงกับ JSON ในทุกรายการที่ซ้ำกัน JSON มี version 0.4 ส่วน HTML มี version 0.5 และ export JSON ด้วย version 0.5 JSON ไม่มี RPY ของล้อ จึงรักษา origin rotation ศูนย์เดิม ส่วนสีและมิติเรือนชิ้นส่วนใช้ค่าจาก HTML
- ใช้ [robot_parameters.yaml](../ros2_ws/src/amr_description/config/robot_parameters.yaml) สำหรับตัวเลขใน Xacro ส่วนประวัติ calibration ใน YAML มีไว้เทียบหลังวัดฮาร์ดแวร์

## สูตรและมิติ

ใช้แกน +X หน้า, +Y ซ้าย, +Z ขึ้น และรักษา `base_footprint → base_link` ที่ identity ตาม reference เดิม โครงสร้าง TF ภายในคงชื่อเฟรมเดิม คำอธิบายโมเดลเผยแพร่เฉพาะ TF ภายในรถ

| ค่าจาก JSON | เมตร |
|---|---:|
| `cabinetLength` | 0.300 |
| `cabinetHeight` | 0.700 |
| `baseHeight` | 0.080 |
| `liftHeight` | 0.290 |
| `slope` (ความต่างระดับ) | 0.050 |

| ส่วน | สูตร HTML และผลที่ใช้ |
|---|---|
| ตัวถัง | ยาว 0.850 m กว้าง 0.520 m จุดแบ่งหน้า–ท้าย `x0 = 0.425 − cabinetLength = 0.125` |
| ตู้หน้า | Profile ในแกน XZ คือ (0.125, 0.193), (0.425, 0.193), (0.425, 0.650), (0.340, 0.700), (0.125, 0.700) extrude ไปที่ y=±0.260 มุม bevel ใช้ `min(0.085, cabinetLength × 0.45)` |
| การสร้าง bevel | สองกล่องและปริซึมสามเหลี่ยมปิดที่ triangulate แล้วประกอบเป็นรูปทรงตาม profile ปริซึมหน่วยมี 6 จุดและ 8 สามเหลี่ยม โดย Xacro scale ตาม bevel, ความกว้าง และ slope |
| ฐานหน้ากับช่อง LiDAR | ฐานหน้าช่วง z=0.065–0.145 m ตู้เริ่ม z=0.193 m ช่องหน้า 0.048 m |
| ตัวถังท้ายกับแท่นยก | ตัวถังท้ายช่วง x=−0.425 ถึง 0.125 m, z=0.065 ถึง 0.290 m แท่นดำ 0.538 × 0.500 × 0.016 m ผิวบน z=0.306 m |
| แผงควบคุม | ใช้ช่วง x/y และสมการระนาบจาก `panel()` เรขาคณิตพื้นผิวหนา 0.2 มม. และจอซ้อนสูงเพิ่ม 0.3 มม. เพื่อให้แสดงผลโดยไม่เกิดการสลับพื้นผิว |
| ล้อขับและ caster | ล้อขับรัศมี 0.065 m หนา 0.020 m ดุมรัศมี 0.034 m หนา 0.024 m ล้อ caster รัศมี 0.032 m หนา 0.025 m ขายึด caster 0.045 × 0.035 × 0.050 m |
| เรือนเซนเซอร์ | LiDAR รัศมี 0.035 m สูง 0.026 m, IMU 0.020 × 0.020 × 0.005 m, ultrasonic รัศมี 0.022 m หนา 0.012 m โดยวางกึ่งกลางที่ origin ตาม HTML |
| แร็ค | เป็นตัวเลือกเดิม ปิดโดยค่าเริ่มต้น ความกว้าง 0.780 m และวางเหนือระดับตู้เมื่อเปิด |

ใช้สีตัวถัง `#aaaaaa`, โครง caster `#69747d`, แท่นและดุม `#252b30`, ล้อ `#ed7832`, จอ `#648ca0`, ปุ่มแดง `#c82c32`, LiDAR `#16191c`, IMU `#16a085` และ ultrasonic `#263238` แสงใน RViz2 ทำให้สีบนจอแตกต่างจาก Canvas ได้

## พิกัดจาก JSON

| อุปกรณ์ / TF | XYZ (m) | RPY (rad) |
|---|---|---|
| IMU / `imu_link` | (0.2275, 0.105, 0.207) | (0, 0, 0) |
| LiDAR / `laser_frame` | (0.280, 0, 0.180) | (3.14159, 0, 0.06) |
| US-L / `ultrasonic_left_link` | (−0.240, 0.260, 0.220) | (0, 0, π/2) |
| US-R / `ultrasonic_right_link` | (−0.240, −0.260, 0.220) | (0, 0, −π/2) |
| US-Rear / `ultrasonic_back_link` | (−0.425, 0, 0.198) | (0, 0, π) |
| Drive-L / `left_wheel_link` | (0, 0.2225, 0.065) | (0, 0, 0) เดิม |
| Drive-R / `right_wheel_link` | (0, −0.2225, 0.065) | (0, 0, 0) เดิม |
| Caster-L / `rear_caster_left_link` | (−0.340, 0.200, 0.032) | (0, 0, 0) เดิม |
| Caster-R / `rear_caster_right_link` | (−0.340, −0.200, 0.032) | (0, 0, 0) เดิม |

ล้อขับและลูกล้อ caster มี joint continuous รอบ +Y ส่วน swivel ของ caster หมุนรอบ +Z ระยะล้อขับ 0.445 m เฟรม mount ของ ultrasonic รุ่นเดิมยังอยู่ใน tree และใช้เฉพาะอ้างอิง TF โมเดล RViz อาจมี fixed links สำหรับแยกสีเพิ่มเติมในโหมดแสดงผล

## ผลตรวจรับและข้อขัดแย้ง

| การตรวจ | ผล |
|---|---|
| Xacro และ `check_urdf` | PASS ทั้งค่าเริ่มต้นและโหมดเปิดแร็ค |
| `colcon build --packages-select amr_description` | PASS — 1 package finished |
| เทียบสูตร HTML และค่าจาก JSON | PASS — ตรวจพิกัด 9 ชุด, RPY เซนเซอร์, สี, มิติ, รูปปริซึมปิด และ single-root TF ทั้งสองโหมด |
| RViz2 | PASS — เปิด launch จริง โหลด bevel mesh และตรวจภาพทั้งหกมุม เห็นทรงตู้ ขอบ bevel ช่องหน้าและแท่นยก |
| TF ขณะรัน | PASS — รับ 17 edges เดิมทาง `/tf` และ `/tf_static` ตรวจ parent, translation และ rotation ตรงกับ URDF |
| Clearance และแกน ultrasonic | PASS — ตัวถังต่ำสุด z=0.065 m ล้อทั้งสี่แตะ z=0 และแกน +X ของ ultrasonic ทั้งสามชี้ออกจากตัวถัง |
| ล้อขับกับตัวถัง | R04 แก้ Collision ที่ซ้อนกับครึ่งบนของล้อขับด้วยกล่อง 4 ชิ้น ระยะหลบล้อขับ 10 มม. และล้อพยุง 1 มม. เรขาคณิต Visual และตำแหน่งเซนเซอร์ยังใช้ V0.5 |
| แนวสแกน LiDAR | CONFLICT — ช่องด้านหน้าเปิดที่ระดับสแกน แต่ rear body เริ่มที่ x=0.125 และครอบ z=0.180 ทำให้บังแนวสแกนด้านหลังประมาณ 118.4° จากการคำนวณ ray กับรูปทรงในระนาบ |
| Gazebo dynamics และรถจริง | ทดสอบจอดนิ่งและ Joint Rotation แยกผ่านใน R04 การวิ่งและค่ารถจริงยังไม่ได้ทดสอบ |

Collision แยกจาก visual โดยใช้กล่องและกระบอกแบบย่อ ส่วน bevel แสดงเป็น mesh เฉพาะ visual จึงไม่มี collision ที่ผิวเอียง R04 แทนเฉพาะ Collision ตัวถังท้ายเดิมด้วยกล่อง 4 ชิ้นเพื่อเว้นช่วงเพลาขับ ตาม `geometry.rear_collision_proxy` ซึ่งเป็น Provisional Simulation Collision Proxy มวลรวม 16.84 kg, CoM และ inertia จาก R02 คงเดิม ดูมิติและหลักฐานใน [GAZEBO_SIMULATION.md](GAZEBO_SIMULATION.md#amr-006-r04--collision-proxy-และ-physics-regression)

## ประเด็นค้างก่อนนำโมเดลไปจำลองการวิ่งหรือใช้กับรถจริง

- Geometry V0.5 คงรูปทรงที่อนุมัติไว้ ส่วน collision proxy ผ่านการทดสอบจอดนิ่งและการหมุนบนแท่นจำลอง ขนาดซุ้มล้อจริงและการวิ่งบนพื้นยังต้องยืนยัน การตรวจมุมบัง LiDAR 118.4° เป็นผลเชิงเรขาคณิตแบบสถิต ต้องยืนยันพื้นที่สแกนและ ultrasonic FoV จากข้อมูลจริง
- ระยะศูนย์ล้อตามแบบ 0.445 m ต่างจากค่าประวัติ bridge 0.415 m วัด effective track และเส้นผ่านศูนย์กลางกลิ้งใต้โหลดก่อนใช้กับ odometry เก็บค่าประวัติซ้าย/ขวา 0.12747/0.12760 m และ encoder 310/301 ticks/rev ใน `hardware_calibration` โดยคง `verified: false`
- มวล จุดศูนย์ถ่วง inertia และ caster trail ยังต้องวัดตามสภาพโหลดจริง ดูขั้นตอนใน [คู่มือวัดรถภาษาไทย](ROBOT_MEASUREMENT_GUIDE_TH.md)

## สร้างและเปิด

```bash
cd /home/ubuntu/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amr_description
source install/local_setup.bash
xacro src/amr_description/urdf/amr.urdf.xacro -o build/amr_description/amr.urdf
check_urdf build/amr_description/amr.urdf
ros2 launch amr_description display.launch.py
```

ใช้ `enable_loading_rack:=true` เพื่อแสดงแร็ค และ `transparent:=true` เพื่อตรวจด้านใน

## ภาพจาก RViz2

- [มุมเฉียง](../ros2_ws/build/amr_description/r06/isometric.png) · [หน้า](../ros2_ws/build/amr_description/r06/front.png) · [หลัง](../ros2_ws/build/amr_description/r06/rear.png)
- [ซ้าย](../ros2_ws/build/amr_description/r06/left.png) · [ขวา](../ros2_ws/build/amr_description/r06/right.png) · [บน](../ros2_ws/build/amr_description/r06/top.png)
- URDF ที่สร้างและตรวจแล้ว [ค่าเริ่มต้น](../ros2_ws/build/amr_description/r06/amr.urdf) · [เปิดแร็ค](../ros2_ws/build/amr_description/r06/amr-rack.urdf)
