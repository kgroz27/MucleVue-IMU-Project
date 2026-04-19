import serial
import numpy as np
from scipy.spatial.transform import Rotation as R
import time

# ===== SERIAL =====
ser = serial.Serial('COM5', 115200)
ser.setDTR(False)
time.sleep(1)
ser.setDTR(True)

# ===== FUNCTIONS =====
def quat_to_rot(q):
    return R.from_quat([q[1], q[2], q[3], q[0]])

print("Waiting for ZERO COMPLETE...")

while True:
    line = ser.readline().decode(errors='ignore').strip()
    if "ZERO COMPLETE" in line:
        break

print("ZERO COMPLETE — start moving now")

# ===== ZERO OFFSET =====
zeroed = False
flex0 = abd0 = rot0 = 0

try:
    while True:
        line = ser.readline().decode(errors='ignore').strip()

        try:
            vals = list(map(float, line.split(",")))
        except:
            continue

        if len(vals) != 12:
            continue

        # ===== GET ROTATIONS =====
        scapula_quat = vals[4:8]
        bicep_quat   = vals[8:12]

        R_scap = quat_to_rot(scapula_quat)
        R_bicep = quat_to_rot(bicep_quat)

        # ===== 🔥 KEY FIX: RELATIVE ROTATION =====
        R_rel = R_scap.inv() * R_bicep

        # ===== 🔥 EXTRACT EULER ANGLES =====
        # Order chosen to reduce cross-talk
        angles = R_rel.as_euler('YXZ', degrees=True)

        flexion   = angles[0]   # shoulder flexion
        abduction = angles[1]   # shoulder abduction
        rotation  = angles[2]   # internal/external

        # ===== ZERO OFFSET =====
        if not zeroed:
            flex0 = flexion
            abd0  = abduction
            rot0  = rotation
            zeroed = True

        flexion   -= flex0
        abduction -= abd0
        rotation  -= rot0

        # ===== OUTPUT =====
        print(f"GH Flexion: {flexion:.2f} | GH Abduction: {abduction:.2f} | GH Rotation: {rotation:.2f}")

except KeyboardInterrupt:
    print("Stopped")