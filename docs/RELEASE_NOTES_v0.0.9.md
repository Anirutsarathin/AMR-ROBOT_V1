# v0.0.9 — AMR-012 AMCL Localization

**Completed / User Accepted สำหรับ Simulation Prototype** ฐานอ้างอิง v0.0.8 ที่ commit 000be8d86aa4d6446d7ecf62200557363df852ae

## การเปลี่ยนแปลง

- เพิ่มโหมดระบุตำแหน่งใน Gazebo ด้วย Nav2 Map Server, AMCL และ Localization Lifecycle Manager เปิดด้วย `ros2 launch amr_mapping localization.launch.py` และโหลดแผนที่ factory_v2 จากแพ็กเกจที่ติดตั้ง
- AMCL ใช้สแกนหน้า `/scan_filtered` ใน `navigation_scan_frame` และดูแล `map → odom` ส่วน EKF ดูแล `odom → base_footprint`
- เพิ่ม RViz2 สำหรับดูแผนที่ โมเดล จุดสแกน และผล AMCL พร้อมขั้นตอนตั้ง initial pose กู้คืน และตรวจรับด้วยตนเอง
- เพิ่ม AMR-012A ใน Roadmap โดยรออนุมัติ Geometry Specification ก่อนเริ่ม Implementation

## ผลทดสอบและข้อจำกัด

- รอบเต็มใน Gazebo ผ่าน **15/15** ลู่เข้าที่ 9.483 วินาทีจำลอง ขับ A → B → A ผ่านทางเดินกลาง และทำงานต่อเนื่อง 302.000 วินาทีจำลอง ระยะเผื่อสิ่งกีดขวางต่ำสุด 0.183 ม. เมื่อเผื่อ footprint ขณะบรรทุก
- หลังลู่เข้า `/amcl_pose` มี RMS ตำแหน่ง 0.05219 ม. และค่าสูงสุด 0.09548 ม. ส่วน yaw มี RMS 0.3755° และค่าสูงสุด 1.1819°
- **TC06 รอบก่อนหน้า FAIL** การหมุนสั้นยังคลาด 0.1769 ม. และลู่เข้าเกิน 30 s ระหว่างการวิ่งรอบนั้น ตัวตรวจระยะหยุดรถที่ระยะเผื่อ 0.1491 ม. ก่อนผ่านเสาตะวันออก
- **TC07 รอบก่อนหน้า FAIL** คลาดสูงสุด 0.10085 ม. เทียบเกณฑ์ 0.10 ม. เซสชันรอบเดียวกันสิ้นสุดที่ 232.5 s จำลอง ผล A → B → A และการทำงานครบ 300 s ของรอบนั้นจึงไม่สมบูรณ์
- ต้องระบุ initial pose ในพื้นที่ที่ตรวจสอบ landmark ได้ การกู้คืนอาศัยการตั้ง pose ใหม่โดยผู้ใช้ ผลจำกัดอยู่ที่แผนที่และโลกจำลองชุดนี้ การเปลี่ยนผัง การเคลื่อนย้ายรถฉับพลัน และ LiDAR จริงยังอยู่นอกขอบเขตที่ตรวจ
- พบคำเตือน extrapolation ขณะตั้ง initial pose ตอนรถจอดและคำเตือน shader ใน RViz2 รอบที่รายงานยังรับ pose และแสดงแผนที่ได้ `colcon test` พบ 0 registered tests ผล 15/15 มาจากการรันทดสอบใน Gazebo โดยตรง

[รายงาน TC01–TC15 ข้อจำกัด และหลักฐาน](AMCL_LOCALIZATION.md) · [Roadmap](ROADMAP.md)

## ฐานสำหรับ Regression และ Rollback

AMCL ใช้ factory_v2 และ AMR-012A จะเก็บแผนที่รุ่นนี้ไว้สำหรับ Regression Test และ Rollback การเปรียบเทียบกับ v0.0.8 ยืนยันว่าไฟล์แผนที่ Robot Geometry, Firmware, EKF, Sensor Configuration, SLAM และการตั้งค่าฟิสิกส์ตรงกับฐานอ้างอิง

## Commit Message

```text
AMR-012: Complete AMCL localization and Gazebo validation
```
