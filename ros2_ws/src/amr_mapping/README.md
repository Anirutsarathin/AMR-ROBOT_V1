# AMR factory mapping

เปิด Gazebo และ RViz2 ด้วย `ros2 launch amr_mapping mapping.launch.py` ใช้ `gui:=false` สำหรับ Gazebo server ที่ยังส่ง LiDAR ผ่าน X11 วิธีขับและบันทึกแผนที่อยู่ใน `docs/SLAM_MAPPING.md` ที่ราก workspace

แผนที่ Simulation ที่ตรวจรับแล้วอยู่ใน [maps/factory_v2](maps/factory_v2/README.md) หลัง source workspace ใช้ `$(ros2 pkg prefix --share amr_mapping)/maps/factory_v2/occupancy/factory_v2.yaml` เพื่ออ้างถึงแผนที่ที่ติดตั้ง ส่วน pose graph อยู่ในโฟลเดอร์ `pose_graph/` ของแผนที่เดียวกัน
