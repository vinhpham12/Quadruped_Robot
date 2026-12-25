#!/usr/bin/env python3
"""Build MuJoCo MJCF models (flat, multi-terrain training, and 5-robot obstacle arena) from URDF."""

from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

try:
    from simulation.terrain import ARENA_ROBOTS as ARENA_SPECS, TerrainBox, arena_terrain_boxes, training_terrain_boxes
except ImportError:
    from terrain import ARENA_ROBOTS as ARENA_SPECS, TerrainBox, arena_terrain_boxes, training_terrain_boxes


REPO_ROOT = Path(__file__).resolve().parent.parent
URDF_PATH = REPO_ROOT / "full_robot_servo_direct_v12" / "urdf" / "full_robot_servo_direct_v12.urdf"
DEFAULT_OUTPUT = Path(__file__).resolve().parent / "build" / "quadruped_v12.xml"
TERRAIN_OUTPUT = DEFAULT_OUTPUT.parent / "quadruped_v12_terrain.xml"
ARENA_OUTPUT = DEFAULT_OUTPUT.parent / "quadruped_v12_arena.xml"

LEGS = ("FR", "FL", "BR", "BL")
JOINT_ORDER = [
    "shoulder_FR_joint", "hip_FR_joint", "knee_FR_joint",
    "shoulder_FL_joint", "hip_FL_joint", "knee_FL_joint",
    "shoulder_BR_joint", "hip_BR_joint", "knee_BR_joint",
    "shoulder_BL_joint", "hip_BL_joint", "knee_BL_joint",
]

# Real-dog CoM-centered symmetric stance (ALL 4 legs identical backward knees, shoulder ±15°, hip ±70°, knee ±125°):
# Front: (+0.5650, -0.9574), Rear: (+0.5716, -0.9282), shoulder=±0.065 rad, centered under CoM (-0.014 m).
Q_HOME = np.array([
    -0.065, +0.5650, -0.9574,
    +0.065, +0.5650, -0.9574,
    -0.065, +0.5716, -0.9282,
    +0.065, +0.5716, -0.9282,
], dtype=np.float64)

ARENA_ROBOTS: list[tuple[str, float, float, str]] = [
    (spec.prefix, spec.x0, spec.y0, spec.coat) for spec in ARENA_SPECS
]


def _rpy_to_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    return (
        np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        @ np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        @ np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    )


def _mat_to_quat(R: np.ndarray) -> str:
    """Convert 3x3 rotation matrix to MuJoCo (w, x, y, z) quaternion string."""
    quat = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(quat, R.ravel())
    return " ".join(f"{v:.10g}" for v in quat)


def _fmt(vals) -> str:
    return " ".join(f"{float(v):.10g}" for v in vals)


def _fullinertia_str(inertia_el) -> str:
    a = inertia_el.attrib
    return _fmt([a["ixx"], a["iyy"], a["izz"], a["ixy"], a["ixz"], a["iyz"]])


def _emit_terrain_boxes(wb: ET.Element, boxes: list[TerrainBox], lane_stripes: bool = False) -> None:
    if lane_stripes:
        # 5 horizontal rows + 3 column boundaries for the 15-robot parkour & turn yard
        for yi, y_line in enumerate((-2.25, -1.35, -0.45, 0.45, 1.35, 2.25)):
            ET.SubElement(
                wb, "geom",
                name=f"lane_stripe_{yi}", type="box",
                pos=f"1.55 {y_line:.2f} 0.0005", size="4.95 0.014 0.0005",
                contype="0", conaffinity="0", group="1", rgba="0.85 0.90 0.98 0.45",
            )
        for xi, x_line in enumerate((-3.35, -0.25, 3.15, 6.45)):
            ET.SubElement(
                wb, "geom",
                name=f"col_stripe_{xi}", type="box",
                pos=f"{x_line:.2f} 0.0 0.0005", size="0.014 2.25 0.0005",
                contype="0", conaffinity="0", group="1", rgba="0.95 0.95 0.95 0.50",
            )
    for b in boxes:
        attrs = {
            "name": f"obs_{b.name}",
            "type": "box",
            "pos": _fmt([b.cx, b.cy, b.cz]),
            "size": _fmt([b.hx, b.hy, b.hz]),
            "contype": "1" if b.solid else "0",
            "conaffinity": "2" if b.solid else "0",
            "condim": "3",
            "friction": "0.95 0.005 0.0001",
            "rgba": b.rgba,
        }
        if abs(b.pitch_deg) > 1e-6:
            # compiler angle="radian" uses radians in MJCF euler attributes
            attrs["euler"] = f"0 {float(np.radians(b.pitch_deg)):.8f} 0"
        ET.SubElement(wb, "geom", **attrs)


def build_mjcf(
    output_path: Path = DEFAULT_OUTPUT,
    terrain_boxes: list[TerrainBox] | None = None,
    robots: list[tuple[str, float, float, str | None]] | None = None,
    floor_half: float = 12.0,
    lane_stripes: bool = False,
) -> Path:
    """Build single-robot or multi-robot MJCF model from URDF and optional terrain boxes."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    urdf_root = ET.parse(URDF_PATH).getroot()
    links = {l.attrib["name"]: l for l in urdf_root.findall("link")}
    joints_by_name = {j.attrib["name"]: j for j in urdf_root.findall("joint")}
    joints_by_child = {j.find("child").attrib["link"]: j for j in urdf_root.findall("joint")}
    children: dict[str, list[ET.Element]] = {}
    for j in urdf_root.findall("joint"):
        children.setdefault(j.find("parent").attrib["link"], []).append(j)

    robot_specs = robots or [("", 0.0, 0.0, None)]
    rel_meshdir = Path("../../full_robot_servo_direct_v12/meshes")

    mj = ET.Element("mujoco", model="quadruped_v12")
    ET.SubElement(mj, "compiler", angle="radian", meshdir=str(rel_meshdir), inertiafromgeom="false")
    ET.SubElement(mj, "option", timestep="0.002", integrator="implicitfast", iterations="20", ls_iterations="10")
    ET.SubElement(mj, "size", nkey="1")
    visual = ET.SubElement(mj, "visual")
    if len(robot_specs) > 1:
        ET.SubElement(visual, "global", azimuth="140", elevation="-26")
        ET.SubElement(mj, "statistic", center="1.2 0 0.14", extent="1.8")
    else:
        ET.SubElement(visual, "global", azimuth="135", elevation="-22")
        ET.SubElement(mj, "statistic", center="0 0 0.12", extent="0.40")

    # Defaults for fast GPU simulation, compliant shock absorption & MG996R servo dynamics
    default = ET.SubElement(mj, "default")
    ET.SubElement(default, "joint", armature="0.004", damping="0.08", frictionloss="0.02")
    ET.SubElement(
        default, "position",
        kp="15.0", kv="0.90", ctrllimited="true", forcelimited="true", forcerange="-1.5 1.5",
    )

    asset = ET.SubElement(mj, "asset")
    ET.SubElement(
        asset, "texture",
        name="floor_tex", type="2d", builtin="checker",
        rgb1="0.18 0.21 0.25", rgb2="0.28 0.32 0.37",
        width="256", height="256",
    )
    ET.SubElement(
        asset, "material",
        name="floor_mat", texture="floor_tex",
        texrepeat=f"{int(2 * floor_half)} {int(2 * floor_half)}", texuniform="true",
    )
    ET.SubElement(asset, "material", name="cad_gray", rgba="0.68 0.70 0.73 1")
    ET.SubElement(asset, "material", name="cad_silver", rgba="0.86 0.89 0.92 1")
    ET.SubElement(asset, "material", name="col_vis", rgba="0.2 0.8 0.4 0.35")
    ET.SubElement(asset, "material", name="coat_cyan", rgba="0.14 0.82 0.92 1")
    ET.SubElement(asset, "material", name="coat_magenta", rgba="0.90 0.28 0.78 1")
    ET.SubElement(asset, "material", name="coat_red", rgba="0.92 0.24 0.24 1")
    ET.SubElement(asset, "material", name="coat_teal", rgba="0.16 0.72 0.68 1")
    ET.SubElement(asset, "material", name="coat_lime", rgba="0.58 0.90 0.22 1")
    ET.SubElement(asset, "material", name="coat_blue", rgba="0.26 0.58 0.95 1")
    ET.SubElement(asset, "material", name="coat_orange", rgba="0.95 0.50 0.18 1")
    ET.SubElement(asset, "material", name="coat_green", rgba="0.25 0.80 0.48 1")
    ET.SubElement(asset, "material", name="coat_gold", rgba="0.94 0.76 0.20 1")
    ET.SubElement(asset, "material", name="coat_violet", rgba="0.70 0.48 0.95 1")
    ET.SubElement(asset, "material", name="coat_indigo", rgba="0.38 0.42 0.95 1")
    ET.SubElement(asset, "material", name="coat_coral", rgba="0.98 0.46 0.42 1")
    ET.SubElement(asset, "material", name="coat_emerald", rgba="0.18 0.72 0.58 1")
    ET.SubElement(asset, "material", name="coat_pink", rgba="0.96 0.50 0.74 1")
    ET.SubElement(asset, "material", name="coat_ice", rgba="0.74 0.86 0.96 1")

    for lname in links:
        ET.SubElement(asset, "mesh", name=lname, file=f"{lname}.STL")

    wb = ET.SubElement(mj, "worldbody")
    ET.SubElement(wb, "light", pos="0.8 -0.6 2.2", dir="-0.15 0.25 -1", directional="true", diffuse="0.9 0.9 0.9")
    ET.SubElement(
        wb, "geom",
        name="floor", type="plane", size=f"{floor_half:.1f} {floor_half:.1f} 0.1",
        material="floor_mat", contype="1", conaffinity="2", condim="3", friction="0.95 0.005 0.0001",
    )
    if terrain_boxes:
        _emit_terrain_boxes(wb, terrain_boxes, lane_stripes=lane_stripes)

    def add_collision_geoms(body_el: ET.Element, lname: str, prefix: str):
        common = {"group": "3", "contype": "2", "conaffinity": "1", "condim": "3", "friction": "0.95 0.005 0.0001", "material": "col_vis"}
        if lname == "base_link":
            ET.SubElement(body_el, "geom", name=f"{prefix}col_base_spine", type="box", pos="0 0 0.0103", size="0.125 0.038 0.016", **common)
            ET.SubElement(body_el, "geom", name=f"{prefix}col_base_front", type="box", pos="0.102 0 0.0103", size="0.023 0.078 0.016", **common)
            ET.SubElement(body_el, "geom", name=f"{prefix}col_base_rear", type="box", pos="-0.102 0 0.0103", size="0.023 0.078 0.016", **common)
        elif lname.startswith("shoulder_"):
            y_off = 0.006 if lname.endswith(("FL", "BR")) else -0.006
            ET.SubElement(body_el, "geom", name=f"{prefix}col_{lname}", type="box", pos=f"0 {y_off} 0.032", size="0.012 0.018 0.032", **common)
        elif lname.startswith("thigh_"):
            ET.SubElement(body_el, "geom", name=f"{prefix}col_{lname}", type="capsule", fromto="0.005 0 0 0.100 0 -0.015", size="0.016", **common)
        elif lname.startswith("lower_leg_"):
            leg = lname.split("_")[-1]
            ET.SubElement(body_el, "geom", name=f"{prefix}col_{lname}_shin", type="capsule", fromto="0.005 0 -0.024 0.095 0 -0.016", size="0.015", **common)
            ET.SubElement(body_el, "geom", name=f"{prefix}foot_{leg}", type="sphere", pos="0.1034 0 -0.01428", size="0.015", **common)

    def add_body(parent_el: ET.Element, lname: str, prefix: str, base_xy: tuple[float, float], coat_mat: str | None, is_root: bool = False):
        ul = links[lname]
        if is_root:
            b = ET.SubElement(parent_el, "body", name=f"{prefix}{lname}", pos=_fmt([base_xy[0], base_xy[1], 0.21]))
            ET.SubElement(b, "freejoint", name=f"{prefix}floating_base")
            ET.SubElement(b, "site", name=f"{prefix}imu_site", pos="0 0 0.01", size="0.005")
        else:
            j = joints_by_child[lname]
            orig = j.find("origin")
            xyz = [float(v) for v in orig.attrib["xyz"].split()]
            rpy = [float(v) for v in orig.attrib["rpy"].split()]
            b = ET.SubElement(parent_el, "body", name=f"{prefix}{lname}", pos=_fmt(xyz), quat=_mat_to_quat(_rpy_to_mat(*rpy)))
            lim = j.find("limit").attrib
            ax = j.find("axis").attrib["xyz"]
            ET.SubElement(
                b, "joint",
                name=f"{prefix}{j.attrib['name']}",
                type="hinge", pos="0 0 0", axis=ax,
                range=f"{lim['lower']} {lim['upper']}", limited="true",
            )

        iner = ul.find("inertial")
        ET.SubElement(
            b, "inertial",
            pos=iner.find("origin").attrib["xyz"],
            mass=iner.find("mass").attrib["value"],
            fullinertia=_fullinertia_str(iner.find("inertia")),
        )
        default_mat = ul.find("visual/material").attrib.get("name", "cad_gray")
        mat_name = coat_mat if (coat_mat and not lname.startswith("lower_leg_")) else default_mat
        ET.SubElement(
            b, "geom",
            name=f"{prefix}{lname}_visual", type="mesh", mesh=lname,
            material=mat_name, contype="0", conaffinity="0", group="1",
        )
        add_collision_geoms(b, lname, prefix)
        for child_j in children.get(lname, []):
            add_body(b, child_j.find("child").attrib["link"], prefix, base_xy, coat_mat, is_root=False)

    root_bodies: list[tuple[ET.Element, float, float]] = []
    actuator = ET.SubElement(mj, "actuator")
    sensor = ET.SubElement(mj, "sensor")

    for prefix, bx, by, coat in robot_specs:
        add_body(wb, "base_link", prefix, (bx, by), coat, is_root=True)
        root_bodies.append((wb.find(f"body[@name='{prefix}base_link']"), bx, by))
        for jname in JOINT_ORDER:
            lim = joints_by_name[jname].find("limit").attrib
            extra = {"kp": "19.0", "kv": "1.10"} if jname.startswith("shoulder_") else {}
            ET.SubElement(
                actuator, "position",
                name=f"act_{prefix}{jname}", joint=f"{prefix}{jname}",
                ctrlrange=f"{lim['lower']} {lim['upper']}", **extra,
            )
        ET.SubElement(sensor, "gyro", name=f"{prefix}imu_gyro", site=f"{prefix}imu_site")
        ET.SubElement(sensor, "accelerometer", name=f"{prefix}imu_acc", site=f"{prefix}imu_site")

    # Save temporarily to resolve meshes and compute exact settled Z for Q_HOME
    ET.indent(mj, space="  ")
    output_path.write_text('<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(mj, encoding="unicode") + "\n", encoding="utf-8")

    m_tmp = mujoco.MjModel.from_xml_path(str(output_path))
    d_tmp = mujoco.MjData(m_tmp)
    p0 = robot_specs[0][0]
    for ri in range(len(robot_specs)):
        off_q = 19 * ri
        d_tmp.qpos[off_q : off_q + 3] = [0.0, 0.0, 0.25]
        d_tmp.qpos[off_q + 3 : off_q + 7] = [1.0, 0.0, 0.0, 0.0]
        d_tmp.qpos[off_q + 7 : off_q + 19] = Q_HOME
    mujoco.mj_forward(m_tmp, d_tmp)
    min_foot_z = min(
        d_tmp.geom_xpos[mujoco.mj_name2id(m_tmp, mujoco.mjtObj.mjOBJ_GEOM, f"{p0}foot_{leg}"), 2]
        - m_tmp.geom_size[mujoco.mj_name2id(m_tmp, mujoco.mjtObj.mjOBJ_GEOM, f"{p0}foot_{leg}"), 0]
        for leg in LEGS
    )
    home_z = 0.25 - min_foot_z + 0.0005

    qpos_home: list[float] = []
    ctrl_home: list[float] = []
    for body_el, bx, by in root_bodies:
        body_el.attrib["pos"] = _fmt([bx, by, home_z])
        qpos_home.extend([bx, by, home_z, 1.0, 0.0, 0.0, 0.0, *Q_HOME.tolist()])
        ctrl_home.extend(Q_HOME.tolist())

    kf = ET.SubElement(mj, "keyframe")
    ET.SubElement(kf, "key", name="home", qpos=_fmt(qpos_home), ctrl=_fmt(ctrl_home))
    ET.indent(mj, space="  ")
    output_path.write_text('<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(mj, encoding="unicode") + "\n", encoding="utf-8")
    return output_path


def build_all() -> tuple[Path, Path, Path]:
    p_flat = build_mjcf(DEFAULT_OUTPUT, terrain_boxes=None, robots=None, floor_half=5.0)
    p_train = build_mjcf(TERRAIN_OUTPUT, terrain_boxes=training_terrain_boxes(), robots=None, floor_half=12.0)
    p_arena = build_mjcf(ARENA_OUTPUT, terrain_boxes=arena_terrain_boxes(), robots=ARENA_ROBOTS, floor_half=10.0, lane_stripes=True)
    return p_flat, p_train, p_arena


if __name__ == "__main__":
    for label, p in zip(("flat", "terrain_train", "arena_15robots"), build_all()):
        m = mujoco.MjModel.from_xml_path(str(p))
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        for _ in range(500):
            mujoco.mj_step(m, d)
        print(f"[{label:14s}] {p.name}: mass={m.body_mass.sum():.4f}kg ngeom={m.ngeom} nq={m.nq} nu={m.nu} max_qv={np.max(np.abs(d.qvel)):.5f}")