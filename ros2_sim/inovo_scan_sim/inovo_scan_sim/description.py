"""
Builds the robot_description (URDF) for RViz.

Starts from the Inovo 990 mm URDF and adds:
  * the table the robot is bolted to (top surface at z = 0)
  * optionally, the Polyga Compact scanner on the flange, with a
    `scanner_tcp` frame at the scanner's focus point

Used by both the launch file and the planning node, so RViz and the planner
always agree on the geometry.
"""
import os
import xml.etree.ElementTree as ET

# Scanner housing sizes (m) and weights (kg) from Polyga's published specs.
#   width  = long side, across the two cameras (flange X)
#   height = thin side (flange Y)
#   depth  = mounting face to lenses (flange Z)
#   standoff = clearance distance from the lenses to the focus point
SCANNER_MODELS = {
    "Compact S1":   dict(width=0.270, height=0.058, depth=0.158, standoff=0.220, weight=2.0),
    "Compact L6":   dict(width=0.400, height=0.055, depth=0.129, standoff=0.680, weight=2.0),
    "Compact C210": dict(width=0.190, height=0.049, depth=0.146, standoff=0.164, weight=1.7),
    "Compact C506": dict(width=0.170, height=0.049, depth=0.136, standoff=0.087, weight=1.52),
    "Compact C504": dict(width=0.178, height=0.049, depth=0.152, standoff=0.0515, weight=1.77),
}
MOUNT_PLATE_THICKNESS = 0.010

# Table (m). Robot base sits on the table top at the origin.
TABLE_TOP_Z = 0.0
TABLE_SIZE = (1.6, 1.2)
TABLE_CENTRE_XY = (0.35, 0.0)
TABLE_THICKNESS = 0.04
TABLE_LEG_HEIGHT = 0.70

FLANGE_LINK = "robot"   # last link of the Inovo URDF


def _package_share():
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("inovo_scan_sim")
    except Exception:  # running outside ROS (e.g. tests)
        return os.path.join(os.path.dirname(__file__), "..")


def _material(name, rgba):
    return f'<material name="{name}"><color rgba="{rgba}"/></material>'


def _box_link(name, size, xyz, material, rgba):
    sx, sy, sz = size
    x, y, z = xyz
    return f"""
  <link name="{name}">
    <visual>
      <origin xyz="{x} {y} {z}" rpy="0 0 0"/>
      <geometry><box size="{sx} {sy} {sz}"/></geometry>
      {_material(material, rgba)}
    </visual>
  </link>"""


def _fixed_joint(name, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    return f"""
  <joint name="{name}" type="fixed">
    <parent link="{parent}"/>
    <child link="{child}"/>
    <origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}" rpy="{rpy[0]} {rpy[1]} {rpy[2]}"/>
  </joint>"""


def table_xml():
    L, W = TABLE_SIZE
    cx, cy = TABLE_CENTRE_XY
    t, h = TABLE_THICKNESS, TABLE_LEG_HEIGHT
    leg = 0.05
    wood, metal = "0.55 0.40 0.25 1", "0.35 0.35 0.38 1"
    visuals = [f"""
    <visual>
      <origin xyz="{cx} {cy} {TABLE_TOP_Z - t / 2}" rpy="0 0 0"/>
      <geometry><box size="{L} {W} {t}"/></geometry>
      {_material("table_wood", wood)}
    </visual>"""]
    for sx in (-1, 1):
        for sy in (-1, 1):
            x = cx + sx * (L / 2 - leg)
            y = cy + sy * (W / 2 - leg)
            visuals.append(f"""
    <visual>
      <origin xyz="{x} {y} {TABLE_TOP_Z - t - h / 2}" rpy="0 0 0"/>
      <geometry><box size="{leg} {leg} {h}"/></geometry>
      {_material("table_metal", metal)}
    </visual>""")
    return f"""
  <link name="table">{''.join(visuals)}
  </link>""" + _fixed_joint("table_joint", "world", "table")


def scanner_xml(model="Compact S1", show_beam=True):
    s = SCANNER_MODELS[model]
    W, H, D, S = s["width"], s["height"], s["depth"], s["standoff"]
    t = MOUNT_PLATE_THICKNESS
    front = t + D
    lens_r = min(0.014, H * 0.3)
    parts = [
        _box_link("scanner_mount", (0.09, 0.09, t), (0, 0, t / 2), "mount_grey", "0.6 0.6 0.62 1"),
        _fixed_joint("scanner_mount_joint", FLANGE_LINK, "scanner_mount"),
        _box_link("scanner_body", (W, H, D), (0, 0, t + D / 2), "scanner_black", "0.12 0.12 0.14 1"),
        _fixed_joint("scanner_body_joint", FLANGE_LINK, "scanner_body"),
    ]
    lenses = []
    for x, rgba, r in ((-0.38 * W, "0.1 0.3 0.6 1", lens_r), (0.38 * W, "0.1 0.3 0.6 1", lens_r),
                       (0.0, "0.9 0.9 0.95 1", lens_r * 1.2)):
        lenses.append(f"""
    <visual>
      <origin xyz="{x} 0 {front + 0.004}" rpy="0 0 0"/>
      <geometry><cylinder radius="{r}" length="0.008"/></geometry>
      {_material("lens_blue" if x else "projector_white", rgba)}
    </visual>""")
    if show_beam:
        lenses.append(f"""
    <visual>
      <origin xyz="0 0 {front + S / 2}" rpy="0 0 0"/>
      <geometry><cylinder radius="0.002" length="{S}"/></geometry>
      {_material("beam_green", "0.2 1.0 0.3 0.6")}
    </visual>""")
    parts.append(f"""
  <link name="scanner_optics">{''.join(lenses)}
  </link>""")
    parts.append(_fixed_joint("scanner_optics_joint", FLANGE_LINK, "scanner_optics"))
    # Focus point (TCP) frame, no geometry
    parts.append('\n  <link name="scanner_tcp"/>')
    parts.append(_fixed_joint("scanner_tcp_joint", FLANGE_LINK, "scanner_tcp", (0, 0, front + S)))
    return "".join(parts)


def build_urdf(with_scanner=True, scanner_model="Compact S1", show_beam=True, base_urdf=None):
    """Return the full URDF as a string."""
    if base_urdf is None:
        base_urdf = os.path.join(_package_share(), "urdf", "inovo_990mm.urdf")
    with open(base_urdf) as f:
        urdf = f.read()
    extra = table_xml()
    if with_scanner:
        extra += scanner_xml(scanner_model, show_beam)
    urdf = urdf.replace("</robot>", extra + "\n</robot>")
    ET.fromstring(urdf.encode())   # fail early if the XML is broken
    return urdf
