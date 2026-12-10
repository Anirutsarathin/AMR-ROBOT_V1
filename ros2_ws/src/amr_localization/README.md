# AMR Localization

ใช้ `robot_localization` รวมความเร็วเดินหน้าและอัตราหมุน yaw ในระนาบ วิธีเปิดและการจัดการ TF อยู่ใน `docs/SENSOR_FUSION.md` เปิด `ekf.launch.py` แยกได้เมื่อระบบต้นทางไม่มีผู้เผยแพร่ `odom → base_footprint` และใช้เวลาเดียวกัน

สำหรับ AMCL ในโรงงานจำลอง ใช้ `ros2 launch amr_mapping localization.launch.py` หลัง source workspace โหมดนี้โหลด `factory_v2` และรอรับ **2D Pose Estimate** ดูขั้นตอนตรวจรับใน `docs/AMCL_LOCALIZATION.md`
