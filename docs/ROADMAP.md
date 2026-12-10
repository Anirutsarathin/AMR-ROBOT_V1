# AMR V2.0 Roadmap

| งาน | สถานะ | ผลส่งมอบ |
|---|---|---|
| AMR-011 — Factory Mapping | ออกใน v0.0.8 | แผนที่ Simulation factory_v2 |
| AMR-012 — AMCL Localization | Completed / User Accepted สำหรับ Simulation Prototype | AMCL บน factory_v2 ผลทดสอบรอบเต็มผ่าน 15/15 ใน v0.0.9 |
| AMR-012A — Prototype Factory Map & Operational Boundary | รออนุมัติ Geometry Specification | แผนที่ factory_v3 และขอบเขตปฏิบัติงานตามกรอบสีแดงใน Layout ที่ผู้ใช้กำหนด |

## AMR-012A — Prototype Factory Map & Operational Boundary

- ใช้ Layout ของผู้ใช้เป็นข้อมูลอ้างอิงสำหรับ Geometry Specification พื้นที่อนุญาตให้ปฏิบัติงานใน factory_v3 ต้องอยู่ภายในกรอบสีแดงที่ผู้ใช้กำหนด ตำแหน่งและขนาดของขอบเขตให้ยึดตามสเปกที่ผู้ใช้อนุมัติ
- เก็บ factory_v2 ทั้ง occupancy map และ pose graph เป็นชุดอ้างอิงสำหรับ Regression Test และ Rollback ภายใต้ path และชื่อเดิม
- เริ่ม Implementation หลังผู้ใช้อนุมัติ Geometry Specification เท่านั้น

### R01 — Factory Layout & Operational Boundary Design

R01 เตรียม Geometry Specification จาก Layout ฉบับที่ผู้ใช้กำหนด โดยระบุมาตราส่วนและจุดอ้างอิงพิกัด แนวขอบเขตตามกรอบสีแดง และระยะเผื่อสำหรับ footprint ขณะบรรทุก 0.85 × 0.78 ม. ส่งสเปกให้ผู้ใช้ตรวจและอนุมัติก่อนสร้าง Gazebo World หรือแก้ Source Code สำหรับ factory_v3

[ผล AMR-012](AMCL_LOCALIZATION.md) · [Release Notes v0.0.9](RELEASE_NOTES_v0.0.9.md)
