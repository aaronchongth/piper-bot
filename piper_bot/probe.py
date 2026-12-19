"""Read-only check of every motor on velma_arm. Writes nothing to the bus."""
from .config import connect

REGS = ["Present_Position", "Goal_Position", "Torque_Enable", "Present_Voltage",
        "Present_Temperature", "Present_Load", "Present_Current", "Status",
        "Operating_Mode", "Homing_Offset", "Min_Position_Limit", "Max_Position_Limit",
        "Max_Torque_Limit", "Torque_Limit", "P_Coefficient", "Protection_Current",
        "Overload_Torque"]

bus = connect()
try:
    names = list(bus.motors)
    print(f"{'register':22}" + "".join(f"{n:>15}" for n in names))
    for reg in REGS:
        vals = []
        for n in names:
            try:
                vals.append(bus.read(reg, n, normalize=False))
            except Exception as e:
                vals.append(type(e).__name__)
        print(f"{reg:22}" + "".join(f"{v!s:>15}" for v in vals))
    print("calibration matches motors:", bus.is_calibrated)
    print("normalised:", {k: round(v, 1) for k, v in bus.sync_read("Present_Position").items()})
finally:
    bus.disconnect(disable_torque=False)
