# amr_gazebo

โลกทดสอบฟิสิกส์แบบสถิตของ AMR V2 บน Gazebo Fortress ใช้ Xacro จาก `amr_description` และส่งเวลา Gazebo ไปยัง ROS 2 ทาง `/clock` ตั้ง `use_sim_time` ให้ robot state publisher

```bash
source /opt/ros/humble/setup.bash
cd ~/AMR-V2/ros2_ws
colcon build --packages-select amr_description amr_gazebo
source install/setup.bash
ros2 launch amr_gazebo simulation.launch.py
```

ใช้ `gui:=false` สำหรับ server อย่างเดียว และ `software_rendering:=false` เพื่อให้ desktop เลือกตัวเร่งกราฟิกตามปกติ ปรับ physics ใน SDF อีกไฟล์แล้วส่ง `world:=/absolute/path/to/world.sdf` โดยคงชื่อ world เป็น `amr_empty` แร็คปิดโดยค่าเริ่มต้น

ผลตรวจและข้อจำกัดอยู่ใน `docs/GAZEBO_SIMULATION.md` ที่ root ของโปรเจกต์
