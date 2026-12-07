# AMR-005-R10 — คู่มือวัดรถและตรวจพารามิเตอร์ใน RViz2

ใช้ [robot_parameters.yaml](../ros2_ws/src/amr_description/config/robot_parameters.yaml) เป็นรายการบันทึกพารามิเตอร์อ้างอิง รูปทรงและพิกัด V0.5 ผ่านการอนุมัติสำหรับโมเดลแสดงผลและใช้เป็นข้อมูล geometry ของ Simulation การรับรอง collision, dynamics และค่าคาลิเบรตต้องอาศัยข้อมูลวัดแยกต่างหาก มวล ขายึด และค่าคาลิเบรตเดิมที่ยังไม่ยืนยันระบุไว้ใน YAML

## วิธีวัดรถจริง

1. จอดบนพื้นราบและป้องกันการเคลื่อนที่ก่อนวัด จดรุ่นฮาร์ดแวร์ วันที่ สภาพบรรทุก และระดับแท่นยก ถ่ายภาพตำแหน่งปลายสายวัดหรือจุดอ้างอิงไว้คู่กับค่า
2. ตั้งแกนตามโมเดล `base_link` โดย +X ไปหน้า, +Y ไปซ้ายเมื่อมองไปในทิศหน้า และ +Z ขึ้น จุดกำเนิดอยู่บนพื้นบนเส้นกึ่งกลางรถ ณ กึ่งกลางความยาวตัวถังตามแบบ สำหรับ V0.5 แนวเพลาขับอยู่ที่ X=0 ใช้ลูกดิ่งหรือฉากช่างถ่ายตำแหน่งลงพื้นเพื่อวัด X/Y และวัด Z ในแนวดิ่งจากพื้นเดียวกัน หาก datum บนรถจริงคลาดจากแบบ ให้จดระยะเยื้องและตำแหน่งที่ใช้วัดไว้
3. วัดตัวถังจากขอบนอกสุดตาม X/Y และวัดระยะใต้ท้องถึงพื้น แยกความหนาฐานหน้า ระดับใต้ตู้ ระดับยอดตู้ และความต่างระดับ bevel วัดแท่นยกทั้งความหนา ความกว้าง และความยาวที่สั้นกว่าตัวถังท้าย บันทึกระดับผิวล่างแผ่นกับผิวบนแยกกัน วัดส่วนยื่นแร็คซ้ายและขวาถึงขอบนอกของแร็คแต่ละด้าน
4. วัดศูนย์เพลาและสัมผัสพื้นของล้อขับแต่ละข้าง วัดเส้นผ่านศูนย์กลางผ่านศูนย์เพลาและความกว้างตามแนวเพลา แยกความกว้างดุม วัดศูนย์ลูกล้อพยุงและแกน swivel แยกกัน เพราะโมเดลปัจจุบันวางไว้แนวเดียวกัน วัดระยะเยื้องระหว่างแกนทั้งสองแม้ YAML ยังไม่มีค่าดังกล่าว
5. วัด XYZ ของ LiDAR ที่จุดอ้างอิงการสแกนและบันทึกระนาบสแกน สำหรับ IMU ใช้จุดอ้างอิงตัวรับรู้จากผู้ผลิตถ้าระบุไว้ พร้อมทำเครื่องหมายทิศแกนบนตัวเรือน สำหรับ ultrasonic วัดทั้งกึ่งกลางเรือนที่ใช้ใน URDF และตำแหน่งหน้ารับสัญญาณ ระบุทิศที่หน้ารับหันออก วัด RPY เทียบกับแกน `base_link` ตามลำดับ [roll รอบ X, pitch รอบ Y, yaw รอบ Z] ใช้ m และ rad โดย mm ÷ 1,000 เป็น m และองศา × π ÷ 180 เป็น rad
6. ชั่งมวลเป็น kg แยกฐาน ตู้ แท่น แร็ค ล้อ และเซนเซอร์ตามกลุ่มใน YAML บันทึกตำแหน่งศูนย์ถ่วงจาก CAD หรือการวัดที่เหมาะสม ค่า inertia ใน URDF มีหน่วย kg·m² และคำนวณจาก primitive กับมวลปัจจุบัน
7. หา footprint โดยฉายขอบนอกสุดของรถและส่วนยื่นลงระนาบพื้น แล้วบันทึกจุด [X,Y] จาก `base_link` แยกกรณีบรรทุกและไม่บรรทุก ค่า legacy ของล้อและ encoder ให้เก็บแยกไว้จนกว่าจะยืนยันผลวัด ระยะกลิ้งต่อรอบหารด้วย π ให้เส้นผ่านศูนย์กลางกลิ้งสมมูล และจำนวน count ต่อรอบล้อจริงใช้หน่วย ticks/rev การทดสอบที่ต้องสั่งงานรถต้องได้รับอนุมัติแยกต่างหาก

## สิ่งที่แก้ผ่าน YAML ได้

| กลุ่ม | การนำไปใช้ |
|---|---|
| ตัวถัง ตู้ และแท่นยก | ความยาว ความกว้าง ระดับ Z ช่วง bevel และมวลมาจาก YAML ตำแหน่งตู้ ฐาน และแท่นคำนวณจากสูตร V0.5 |
| ล้อขับ ล้อพยุง และเซนเซอร์ | XYZ, RPY ของเซนเซอร์, มิติเรือน, มิติล้อและมวลมาจาก YAML แกน joint และการวาง primitive บางส่วนกำหนดใน Xacro |
| มวลและ inertia | แก้มวลและมิติ primitive ได้ Xacro คำนวณ inertia ให้เอง YAML ยังไม่รับเทนเซอร์ inertia หรือ CoM ที่วัดแยกเป็นรายชิ้น |
| `simulation.drive_wheels.separation` | เป็นค่าอ้างอิงใน YAML การเปลี่ยนตำแหน่งล้อต้องใช้ `left_xyz` และ `right_xyz` โดยผลต่าง Y ต้องสัมพันธ์กับระยะล้อที่บันทึก |
| Footprint และ Legacy Calibration | อยู่ใน YAML เพื่ออ้างอิง Xacro ไม่ใช้สร้างรูปทรง การแก้ footprint ที่นี่ไม่ได้ตั้งค่า Nav2 |
| แร็ค | มิติและมวลอยู่ใน YAML เปิดด้วย launch argument `enable_loading_rack:=true` ส่วน `transparent:=true` ใช้ตรวจภายใน |

## ค่าที่กำหนดใน Xacro หรือ mesh

| ตำแหน่ง | ค่าปัจจุบันและวิธีปรับหากได้รับอนุมัติ |
|---|---|
| [control_cabinet.xacro](../ros2_ws/src/amr_description/urdf/control_cabinet.xacro#L11) บรรทัด 11, 36–43 | ผิวประกอบจอ/ปุ่มหนา 0.0002 m จอยกซ้อน 0.0003 m และขอบจอ/ปุ่มใช้ช่วง Y กับสัดส่วน bevel ตาม X ที่กำหนดในไฟล์ หากต้องการปรับจากผลวัด ให้ย้ายความหนา offset และช่วงขอบแต่ละชิ้นเข้า YAML แล้วส่งให้ macro `panel_patch` |
| [bevel.obj](../ros2_ws/src/amr_description/meshes/bevel.obj#L3) และ [control_cabinet.xacro](../ros2_ws/src/amr_description/urdf/control_cabinet.xacro#L31) บรรทัด 31–34 | OBJ กำหนด topology ของปริซึมหน่วยตายตัว ขนาดจริงปรับได้ผ่าน scale ตาม bevel, width และ slope ใน YAML หากต้องเปลี่ยนหน้าตัดหรือจำนวนผิว ต้องแก้หรือสร้าง mesh ใหม่ |
| [chassis.xacro](../ros2_ws/src/amr_description/urdf/chassis.xacro#L4), [lift_platform.xacro](../ros2_ws/src/amr_description/urdf/lift_platform.xacro#L5), [loading_rack.xacro](../ros2_ws/src/amr_description/urdf/loading_rack.xacro#L18) | ฐานและตู้คำนวณตำแหน่งด้วยความยาวแบบสมมาตรจาก origin ส่วนแท่นและแร็คใช้สูตรผูกกับตัวถังและตู้ หากผลวัดต้องการเลื่อนชิ้นงานอย่างอิสระ ต้องเพิ่ม offset เฉพาะชิ้นใน YAML โดยคง datum `base_link` |
| [drive_wheels.xacro](../ros2_ws/src/amr_description/urdf/drive_wheels.xacro#L5), [rear_casters.xacro](../ros2_ws/src/amr_description/urdf/rear_casters.xacro#L7), [sensors.xacro](../ros2_ws/src/amr_description/urdf/sensors.xacro#L12) | แกนล้อ +Y และแกน swivel +Z เป็นข้อตกลงของโมเดล รูปทรง ultrasonic หันตาม local +X ส่วน offset ของลูกล้อจาก swivel กำหนดเป็นศูนย์ หากวัดได้ว่าล้อพยุงมี trail ให้เพิ่ม XYZ ของลูกล้อเทียบ swivel ใน YAML และปรับจุดอ้างอิงตามผลวัด |
| [inertial_macros.xacro](../ros2_ws/src/amr_description/urdf/inertial_macros.xacro#L3), [chassis.xacro](../ros2_ws/src/amr_description/urdf/chassis.xacro#L18), [control_cabinet.xacro](../ros2_ws/src/amr_description/urdf/control_cabinet.xacro#L46) | กำหนดสูตร inertia ของกล่อง/กระบอก จุด CoM แบบประมาณ และพจน์นอกแนวทแยงเป็นศูนย์ หากมีผลวัดหรือ CAD ให้เพิ่ม CoM, RPY และเทนเซอร์ inertia แยกใน YAML พร้อมตรวจความถูกต้องทางฟิสิกส์ |
| [amr.urdf.xacro](../ros2_ws/src/amr_description/urdf/amr.urdf.xacro#L12) บรรทัด 12–22 | สีและ alpha เป็นค่าการแสดงผลที่กำหนดใน Xacro หากต้องการตั้งค่าจาก YAML ให้เพิ่มกลุ่มวัสดุแยกจาก geometry |

## หลังแก้ Parameter ต้องทำอะไร

1. ตรวจว่าหน่วยและเครื่องหมายถูกต้อง รักษาชื่อ key และตำแหน่งปัจจุบันของไฟล์ จดแหล่งค่าที่วัดและเปรียบเทียบการเปลี่ยนแปลงก่อนเปิดโมเดล
2. สร้าง URDF ชั่วคราวและตรวจว่าอ่านได้ จากนั้น build ใหม่เพื่อคัดลอก YAML ไปยังแพ็กเกจที่ติดตั้ง แล้ว source workspace และเปิด RViz2 ใหม่

```bash
cd ~/AMR-V2/ros2_ws
source /opt/ros/humble/setup.bash
urdf_check=$(mktemp --suffix=.urdf)
xacro src/amr_description/urdf/amr.urdf.xacro -o "$urdf_check" &&
  check_urdf "$urdf_check"
```

เมื่อการตรวจข้างต้นผ่าน ให้ปิด launch รุ่นเดิมก่อนเปิดรุ่นใหม่

```bash
colcon build --packages-select amr_description
source install/setup.bash
ros2 launch amr_description display.launch.py
```

หาก build แพ็กเกจไว้แล้ว สามารถทดลองอ่าน YAML จาก source โดยตรงผ่าน `params_file` แล้วเปิด launch ใหม่ได้ คำสั่งนี้ใช้ Xacro และ mesh จากแพ็กเกจที่ติดตั้ง

```bash
ros2 launch amr_description display.launch.py \
  params_file:="$PWD/src/amr_description/config/robot_parameters.yaml"
```

ใน RViz2 ให้ตรวจว่า RobotModel ขึ้นสถานะ OK หมุนดูด้านหน้า ด้านข้าง และด้านบน เปิด TF เมื่อจะตรวจทิศของเซนเซอร์ และสลับ Visual/Collision เพื่อเทียบขอบเขต ระยะหลบล้อ และช่อง LiDAR การ parse URDF ผ่านและเห็นโมเดลใน RViz2 ยังไม่ยืนยันการสัมผัสพื้น Dynamics หรือมุมตรวจจับจริง
