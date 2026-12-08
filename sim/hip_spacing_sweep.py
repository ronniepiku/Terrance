"""Hip roll torque in single-leg stance versus hip half-spacing (Gate 1).

Rebuilds the MuJoCo model with the hip yaw joints moved to +-h and runs the
step-up study on each. Foot-flat band only (joint limits respected).
Usage: python hip_spacing_sweep.py Terrance.urdf out_dir [h_mm ...]
"""
import sys, os, tempfile
import numpy as np
import stair_study as ss
from urdf_to_mjcf import convert

def main(urdf, out_dir, hs):
    print(f"{'h (mm)':>7} {'mass kg':>8} {'hip roll N·m':>13} {'x2 moving':>10} {'vs peak 12':>11} {'vs cont 3.6':>12} {'knee N·m':>9} {'lowest pelvis above sole mm':>28} {'adduction at lowest deg':>24}")
    rows_out = []
    for h in hs:
        ss.Y_FOOT = h / 1000
        xml = os.path.join(tempfile.mkdtemp(), f"t{h}.xml")
        convert(urdf, xml, hip_y_mm=h)
        import io, contextlib
        with contextlib.redirect_stdout(io.StringIO()):
            summary = ss.run(xml, tempfile.mkdtemp(), [200])
        rows = [r for r in summary[0][1] if not r["limit_violations"]]
        roll = max(abs(r["hip_roll_Nm"]) for r in rows)
        knee = max(abs(r["knee_Nm"]) for r in rows)
        low = min(rows, key=lambda r: r["pelvis_z_mm"])
        print(f"{h:>7} {10.231:>8.3f} {roll:>13.2f} {2*roll:>10.1f} {100*2*roll/12:>10.0f}% {100*roll/3.6:>11.0f}% {knee:>9.2f} {low['pelvis_z_mm']-200:>28} {low['hip_roll_deg']:>24}")
        rows_out.append((h, roll, knee, low['pelvis_z_mm'] - 200))
    return rows_out

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], [float(v) for v in sys.argv[3:]] or [35, 45, 55, 65])
