"""Pinch pad for drive fork v2 (so101-grinder-drive-v2).

Sits in the 9 x 6 x 3 mm pocket in the fork's -v jaw; the M3x12 pinch screw pushes it up to 0.82 mm out onto the
grinder's taller knob, so the screw's tip never touches the wood. 0.1 mm smaller than the pocket each way so it slides.
Printed flat, its face to the knob up.
"""
from build123d import Axis, Box, GeomType, Pos, chamfer

POCKET = (9.0, 6.0, 3.0)        # u, w, depth (so101-grinder-drive-v2 PAD_U, PAD_W, PAD_T)
FIT = 0.1                        # per side in u and w
PAD = (POCKET[0] - 2 * FIT, POCKET[1] - 2 * FIT, POCKET[2])
part = Pos(0, 0, PAD[2] / 2) * Box(*PAD)
part = chamfer(part.edges().filter_by_position(Axis.Z, -0.01, 0.01), 0.4)
part = chamfer(part.edges().filter_by_position(Axis.Z, PAD[2] - 0.01, PAD[2] + 0.01), 0.3)   # eases it into the pocket
bb = part.bounding_box()
print(f"pad {bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f} mm (pocket {POCKET[0]} x {POCKET[1]} x {POCKET[2]}): "
      f"{FIT} mm clear each side, flush with the jaw's face when the screw is back")
bed = [f for f in part.faces() if f.geom_type == GeomType.PLANE and abs(f.center().Z) < 1e-6]
print(f"on the bed: {sum(f.area for f in bed):.1f} mm2 for {bb.size.Z:.1f} mm of height")
intent = {"material_at": {"pad": (0, 0, 1.5)}, "empty_at": {"beside the pad": (6.0, 0, 1.5)}}
