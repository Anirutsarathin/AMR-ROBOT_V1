# AMR-006 — Gazebo Simulation และการตรวจฟิสิกส์แบบสถิต

| รายการ | สถานะปิดงาน |
|---|---|
| Physics Validation | **PASS** — R04 จอดนิ่งบนพื้นราบ 60.000 วินาทีจำลองและหมุนทั้งหก joint ในชุดทดสอบแยก |
| Hardware Calibration | **Pending** — ยังต้องยืนยันมวล การกระจายมวล ระยะหลบ และค่าคาลิเบรตกับรถจริง |

Baseline คือ Geometry V0.5 จาก `v0.0.2` (`73d3194`) แพ็กเกจ `amr_gazebo` เปิด Gazebo Fortress 6.18.0, ขยาย Xacro จาก `amr_description` โดยใช้ `robot_parameters.yaml` เดิม และ spawn รถด้วย `ros_gz_sim create` มี `ros_gz_bridge` ส่งเวลาโลกสู่ ROS 2 ทาง `/clock` และ `robot_state_publisher` ใช้ `use_sim_time=true` สำหรับ TF ของโมเดล ส่วนการทดสอบนี้ใช้ pose ของ Gazebo เป็นหลักฐานฟิสิกส์

## โครงสร้างและวิธีเปิด

| ไฟล์ใน `ros2_ws/src/amr_gazebo/` | หน้าที่ |
|---|---|
| `package.xml`, `CMakeLists.txt` | ระบุ dependencies และติดตั้งทรัพยากร |
| `launch/simulation.launch.py` | เริ่ม server, GUI, clock bridge, robot state publisher และ spawn |
| `worlds/empty_world.sdf` | พื้นราบ z=0, แสง, แรงโน้มถ่วง และ physics systems |
| `config/clock_bridge.yaml` | กำหนด clock bridge ทิศทาง Gazebo → ROS 2 |
| `README.md` | วิธี build และเปิด Simulation |

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amr_description amr_gazebo
source install/setup.bash
ros2 launch amr_gazebo simulation.launch.py
```

ใช้ `gui:=false` เพื่อเปิดเฉพาะ server หรือ `software_rendering:=false` เพื่อใช้การตั้งค่ากราฟิกตามปกติ แร็คปิดโดยค่าเริ่มต้น ใช้ `world:=/absolute/path/to/world.sdf` หากต้องการเปลี่ยน physics โดยคงชื่อโลก `amr_empty` และใช้ `params_file:=/absolute/path/to/robot_parameters.yaml` เพื่อชี้ YAML ที่ต้องการ

| พารามิเตอร์ | ค่าและความหมาย |
|---|---|
| `gravity` | (0, 0, −9.81) m/s² ตามแกนโลก |
| `max_step_size` | 0.001 s ต่อ physics step |
| `real_time_factor` | เป้าหมาย 1.0 เท่าของเวลาจริง |
| พื้นราบ | plane ที่ z=0 พื้นระบุ `mu=1.0`, `mu2=1.0` ค่าการสัมผัสของล้อใช้ค่าที่ simulator ตีความจากโมเดลปัจจุบัน |
| `spawn_z` | 0.010 m ให้ล้ออยู่เหนือพื้นก่อนเดิน physics |

## AMR-006-R02 — การกระจายมวล

ตั้งมวลตัวถังที่ **10 kg รวมแบตเตอรี่โดยประมาณแล้ว** จึงห้ามเพิ่มมวลแบตเตอรี่ซ้ำ ตั้งตู้ควบคุมหน้า **3 kg** และคงแท่นยก **2 kg** รวมถึงมวลชิ้นส่วนอื่นตามเดิม ค่าที่ผู้ใช้ให้เป็นข้อมูลสำหรับ Simulation ตำแหน่ง CoM ของแต่ละชิ้นยังใช้จุดอ้างอิงเดิมใน URDF จนกว่าจะวัดได้แยกจากรถจริง

มวลรวมเมื่อปิดแร็ค **16.84 kg** เท่าเดิม CoM ของรถทั้งคันในแกน `base_link` เปลี่ยนจาก **(+0.060583, +0.000312, 0.309115) m** เป็น **(−0.065604, +0.000312, 0.229245) m** ภาพฉาย CoM อยู่ใน support polygon ของล้อทั้งสี่และอยู่หลังขอบหน้าประมาณ 65.6 มม.

เทนเซอร์โมเมนต์ความเฉื่อยรวมรอบ CoM ในแกนขนานกับ `base_link` หน่วย kg·m² คำนวณจาก inertia แต่ละชิ้น หมุนตามเฟรม และใช้ทฤษฎีแกนขนาน ผลตรงกับ `ign sdf --inertial-stats` ที่ความละเอียดการแสดงผล

```text
[ 0.74008683  -0.00153880  -0.26608905 ]
[-0.00153880   1.51465426   0.00011679 ]
[-0.26608905   0.00011679   1.59225686 ]
```

## ผลทดสอบ

การทดสอบหลักใช้โมเดลจาก launch ปกติใน ROS domain แยก การตรวจคู่สัมผัสใช้ diagnostic run แยกและติด contact sensors ในสำเนา SDF ชั่วคราว โดยใช้ geometry มวล และ collision ชุดเดียวกัน

| รายการ | ผลและหลักฐาน |
|---|---|
| Xacro, `check_urdf` และ build | PASS ขยาย Xacro และ parse URDF ได้ และ build สำเร็จทั้งสองแพ็กเกจ |
| การเทียบ baseline | PASS เทียบ XML กับ R06 แล้วต่างเฉพาะมวลและ inertia ของฐานกับตู้หน้า ตำแหน่ง inertial, visual, collision, sensor TF และ joint คงเดิม ค่าคาลิเบรต Legacy คงเดิม |
| Spawn, `/clock` และเวลา ROS | PASS `ros_gz_sim` ตอบ `OK creation of entity` อ่าน `/clock` ที่ 34.128 s ได้ และ `use_sim_time=true` |
| ล้อสัมผัสพื้น | PASS diagnostic run พบ contact ระหว่างพื้นกับล้อขับซ้าย 4,354, ล้อขับขวา 4,407, caster ซ้าย 4,384 และ caster ขวา 4,449 ข้อความในหน้าต่างเก็บข้อมูลประมาณ 5 s ตรวจฐานหน้าแล้วไม่พบ contact ช่วงเดียวกัน |
| ความนิ่ง 60 s | PASS บันทึก pose 3,602 ตัวอย่าง ตั้งแต่ 0.020 ถึง 60.033 s รวม 60.013 s โหมดปิดแร็ค ที่ 10 s สุดท้ายไม่พบการเปลี่ยน XYZ ที่ความละเอียดของข้อมูล |
| การเอียง จม ลอย หรือเคลื่อนที่ | รถลงมาจากจุด spawn ตามคาด ตำแหน่ง Z หลังนิ่งประมาณ −1.16×10⁻⁷ m ใกล้ระนาบพื้น การเคลื่อนด้านข้างรวมใน XY สูงสุดประมาณ 2.04×10⁻⁹ m ค่า roll/pitch หลังนิ่งใกล้ 0° |
| Gazebo GUI | เปิดหน้าต่างและบันทึกภาพได้ คำเตือนกราฟิกอาจเกิดจากการตั้งค่า Qt/EGL, anti-aliasing และ OBJ ที่ไม่มี material ในตัว |

| Pose โมเดล | เวลา (s) | XYZ (m) | Roll/Pitch/Yaw (°) |
|---|---:|---|---|
| คำสั่ง spawn | 0 | (0, 0, 0.010) | (0, 0, 0) |
| ตัวอย่างแรก | 0.020 | (≈0, ≈0, 0.0079399) | (≈0, ≈0, ≈0) |
| ตัวอย่างสุดท้าย | 60.033 | (−2.04×10⁻⁹, ≈0, −1.16×10⁻⁷) | (≈0, 5.25×10⁻⁷, ≈0) |

รอบ R01 ที่ใช้มวลเดิมก้มหน้า 8.797° เคลื่อนถอย 52.0 มม. และยก caster หลัง 52.4 มม. รอบ R02 ยืนยันสมดุลแบบสถิตของมวลชุดใหม่ในโลกทดสอบ ไฟล์หลักฐานอยู่ใต้ `ros2_ws/log/amr006/r02/` ซึ่ง Git ignore ไว้

- [Gazebo screenshot](../ros2_ws/log/amr006/r02/gazebo.png)
- [ข้อมูล pose](../ros2_ws/log/amr006/r02/poses.csv)
- [สถิติ inertia จาก SDF](../ros2_ws/log/amr006/r02/inertial-stats.txt)
- [บันทึก launch](../ros2_ws/log/amr006/r02/launch.log)

## ข้อจำกัดและงานค้าง

การผ่านรอบ R02 ครอบคลุมเฉพาะการจอดนิ่งกับพื้นราบ การซ้อนทับของ collision ตัวถังกับครึ่งบนของล้อขับยังอยู่ตาม V0.5 และระนาบ LiDAR ด้านท้ายยังถูกบังประมาณ 118.4° ตามการตรวจสถิต ข้อเสนอเรื่อง wheel wells หรือการปรับ collision ต้องได้รับอนุมัติก่อนแก้ จุด CoM ของแต่ละชิ้น, caster trail, friction, effective wheel separation และผลภายใต้โหลดจริงยังต้องยืนยันกับรถจริง ยังไม่ได้ทดสอบการเคลื่อนที่ ระบบขับ หรือฮาร์ดแวร์

## AMR-006-R04 — Collision proxy และ Physics Regression

แทนกล่อง Collision ตัวถังท้ายเดิมด้วยกล่อง 4 ชิ้นตาม R03 ผู้ใช้อนุมัติให้ใช้เป็น **Provisional Simulation Collision Proxy** ค่ากำหนดอยู่ที่ `geometry.rear_collision_proxy` ใน `robot_parameters.yaml` โดย `size` คือความยาวตาม [X,Y,Z] และ `xyz` คือศูนย์กลางกล่องจาก `base_link` ทั้งสองใช้หน่วย m

| ชิ้นส่วน | ขนาด X × Y × Z (m) | ศูนย์กลาง XYZ (m) |
|---|---|---|
| ฐานหน้าที่คงไว้ | 0.300 × 0.520 × 0.080 | (+0.275, 0, 0.105) |
| ตัวถังท้ายเดิม | 0.550 × 0.520 × 0.225 | (−0.150, 0, 0.1775) |
| R04 ชิ้นบนเต็มความกว้าง | 0.550 × 0.520 × 0.150 | (−0.150, 0, 0.215) |
| R04 ชิ้นล่างหลังช่องล้อ | 0.350 × 0.520 × 0.075 | (−0.250, 0, 0.1025) |
| R04 ชิ้นล่างกลางช่องล้อ | 0.150 × 0.400 × 0.075 | (0, 0, 0.1025) |
| R04 ชิ้นล่างหน้าช่องล้อ | 0.050 × 0.520 × 0.075 | (+0.100, 0, 0.1025) |

URDF/SDF คง Visual V0.5, ฐานหน้า, collision ส่วนอื่น, ชื่อเฟรม, ตำแหน่งล้อและเซนเซอร์ และ Legacy Calibration ไว้ การลดรูป fixed joints ใน SDF ทำให้ชื่อ collision ที่สร้างอัตโนมัติบางรายการเปลี่ยนลำดับ จึงเทียบตาม geometry และ pose ด้วย มวลรวม **16.84 kg**, CoM **(−0.0656042, 0.000311758, 0.229245) m** และ inertia รวมตรงกับ R02 ระยะหลบขั้นต่ำที่ตรวจจากเรขาคณิตและช่วงหมุนเต็มรอบคือ **10.000 มม.** สำหรับล้อขับทั้งสอง และ **1.000 มม.** สำหรับล้อพยุงทั้งสอง รวม swivel

### ผล Regression แบบสถิต

| การตรวจ | ผล |
|---|---|
| Xacro, `check_urdf`, `ign sdf -k` และ build | PASS ทั้ง `amr_description` และ `amr_gazebo` |
| Gazebo spawn และ ROS 2 clock | PASS `OK creation of entity` และอ่าน `/clock` ได้ |
| บันทึก pose แบบปิดแร็ค | PASS 4,747 ตัวอย่าง เวลา **0.002–60.002 s** รวม **60.000 simulation seconds** |
| Pose เริ่มต้น → สุดท้าย | XYZ (≈0, ≈0, 0.00997057) → (−2.04×10⁻⁹, ≈0, −1.16×10⁻⁷) m; roll/pitch สุดท้าย +6.72×10⁻¹¹ / +5.25×10⁻⁷ ° |
| เทียบ R02 | Pose สุดท้ายตรงกันที่ความละเอียดที่บันทึก ไม่พบการแกว่งของ XYZ ใน 10 s สุดท้าย รถลงจากความสูง spawn ตามคาดและไม่พบการเคลื่อนในแนวราบที่มีนัยสำคัญ |
| Ground contact | PASS ในรอบ diagnostic แยก ล้อขับซ้าย/ขวาและล้อพยุงซ้าย/ขวาพบ contact กับพื้น 1,797 / 1,825 / 1,823 / 1,867 รายการตามลำดับ ไม่พบ contact ที่ collision ฐานหน้าในช่วงที่เก็บข้อมูล |

### ผล Joint Rotation แยกจากการทดสอบแบบสถิต

ยึดโมเดลทดสอบชั่วคราวเหนือพื้นด้วย fixed joint กับโลก ตั้ง self-collision ในสำเนาทดสอบและใช้ Gazebo JointController แยกทีละแกนที่ 2 rad/s ร่วมกับ JointStatePublisher และ contact probe ไม่มี controller หรือ world ทดสอบนี้ในแพ็กเกจจริง

| Joint | องศาที่วัดได้ | ผล |
|---|---:|---|
| ล้อขับซ้าย | 360.161° | PASS |
| ล้อขับขวา | 362.224° | PASS |
| Caster roll ซ้าย | 362.568° | PASS |
| Caster roll ขวา | 360.620° | PASS |
| Caster swivel ซ้าย | 361.766° | PASS |
| Caster swivel ขวา | 360.047° | PASS |

ทุกแกนหมุนเกินหนึ่งรอบก่อนหยุดตามตัวอย่าง telemetry และไม่พบข้อความ contact จาก probe ล้อทั้งสี่ การตรวจไม่อาศัยผล contact เพียงอย่างเดียว เพราะ simulator อาจกรองคู่ collision ของ link ที่เชื่อมกัน ใช้ผลตรวจ clearance จากรูปทรงที่อ่านออกจาก URDF/SDF ประกอบด้วย ระยะ caster 1 มม. ผ่านในโมเดล rigid ที่ทดสอบ แต่ยังไม่มีเผื่อความคลาดเคลื่อนของฮาร์ดแวร์ การยุบตัวหรือความฝืดภายใต้โหลด ค่าเดิมยังใช้ต่อ หากการวัดจริงพบระยะไม่พอ ให้เสนอช่องหลบ caster เฉพาะจุดพร้อมมิติที่วัดได้ก่อนปรับเพิ่ม

ข้อจำกัด R04 คือการหมุนขณะยึดกับโลกยังไม่ทดสอบการวิ่งบนพื้น ส่วนมุมอับ LiDAR ตาม V0.5 และค่าคาลิเบรตฮาร์ดแวร์ยังรอยืนยัน

หลักฐานใน `ros2_ws/log/amr006/r04/` ได้แก่ [ภาพ Gazebo](../ros2_ws/log/amr006/r04/gazebo.png), [ภาพแสดง collision](../ros2_ws/log/amr006/r04/collision.png), [สรุปการเทียบโมเดล](../ros2_ws/log/amr006/r04/model-verification.txt), [ข้อมูล pose](../ros2_ws/log/amr006/r04/poses.csv), [ผลเทียบ R02](../ros2_ws/log/amr006/r04/static-result.txt), [มุม joint](../ros2_ws/log/amr006/r04/joints.csv), [ผลหมุนและ contact](../ros2_ws/log/amr006/r04/joint-result.txt) และ [บันทึก launch](../ros2_ws/log/amr006/r04/static-launch.log) ไฟล์หลักฐานอยู่ในโฟลเดอร์ที่ Git ignore
