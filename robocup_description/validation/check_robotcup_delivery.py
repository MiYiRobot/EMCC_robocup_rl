"""Read-only model audit; path relocation and ground are applied in memory only.

Run from the project root: python validation/check_robotcup_delivery.py
Requires numpy, scipy, trimesh, mujoco and ROS check_urdf.
"""
import csv
import hashlib
import json
import platform
import subprocess
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).with_name("robotcup_delivery_results.json")


def vector(element, attribute, default="0 0 0"):
    return np.fromstring(element.get(attribute, default), sep=" ")


def transform(origin):
    result = np.eye(4)
    if origin is not None:
        result[:3, :3] = Rotation.from_euler("xyz", vector(origin, "rpy")).as_matrix()
        result[:3, 3] = vector(origin, "xyz")
    return result


def inertia(link):
    a = link.find("inertial/inertia").attrib
    xx, yy, zz, xy, xz, yz = [float(a[k]) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
    rotation = transform(link.find("inertial/origin"))[:3, :3]
    return rotation @ np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]) @ rotation.T


def forward(joints, q):
    frames = {"pelvis": np.eye(4)}
    for j, angle in zip(joints, q):
        axis = vector(j.find("axis"), "xyz")
        motion = np.eye(4)
        motion[:3, :3] = Rotation.from_rotvec(axis / np.linalg.norm(axis) * angle).as_matrix()
        frames[j.find("child").get("link")] = frames[j.find("parent").get("link")] @ transform(j.find("origin")) @ motion
    return frames


def inspect(name):
    urdf_path = ROOT / name / "urdf" / f"{name}.urdf"
    mjcf_path = ROOT / name / "mjcf" / f"{name}.xml"
    urdf = ET.parse(urdf_path).getroot()
    links, joints = urdf.findall("link"), urdf.findall("joint")
    mesh_dir = urdf_path.parent / "meshes"
    mesh_files = sorted(mesh_dir.glob("*.stl"))
    check = subprocess.run(["check_urdf", str(urdf_path)], capture_output=True, text=True)
    result = {
        "check_urdf": {"returncode": check.returncode, "stdout": check.stdout, "stderr": check.stderr},
        "source_sha256": {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in [urdf_path, mjcf_path]},
        "links": len(links), "joints": len(joints),
        "joint_types": sorted(set(j.get("type") for j in joints)),
        "visual_count": len(urdf.findall(".//visual")),
        "collision_count": len(urdf.findall(".//collision")),
        "mesh_files": len(mesh_files),
        "mesh_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in mesh_files},
        "missing_mesh_references": [e.get("filename") for e in urdf.findall(".//mesh") if not (urdf_path.parent / e.get("filename")).is_file()],
        "mass_kg": sum(float(l.find("inertial/mass").get("value")) for l in links),
    }
    result["mesh_checks"] = []
    for path in mesh_files:
        mesh = trimesh.load(str(path), process=False, force="mesh")
        result["mesh_checks"].append({"file": path.name, "vertices": len(mesh.vertices), "faces": len(mesh.faces), "finite": bool(np.isfinite(mesh.vertices).all()), "nonzero_extent": bool((mesh.extents > 0).all())})
    result["inertia_checks"] = []
    for link in links:
        eig = np.linalg.eigvalsh(inertia(link))
        result["inertia_checks"].append({"link": link.get("name"), "principal": eig.tolist(), "positive": bool((eig > 0).all()), "triangle": bool(eig[0] + eig[1] > eig[2])})
    lower = np.array([float(j.find("limit").get("lower")) for j in joints])
    upper = np.array([float(j.find("limit").get("upper")) for j in joints])
    default = np.array([-.2, 0, 0, .42, -.23, 0, -.2, 0, 0, .42, -.23, 0, 0])
    result["limits_ordered"] = bool((lower < upper).all())
    result["zero_in_limits"] = bool(((lower <= 0) & (upper >= 0)).all())
    result["documented_default_in_limits"] = bool(((default >= lower) & (default <= upper)).all())
    result["axis_norm_max_error"] = max(abs(np.linalg.norm(vector(j.find("axis"), "xyz")) - 1) for j in joints)
    result["original_loads"] = {}
    for path in [urdf_path, mjcf_path]:
        try:
            model = mujoco.MjModel.from_xml_path(str(path))
            result["original_loads"][path.suffix] = {"ok": True, "nq": model.nq, "nv": model.nv}
        except Exception as error:
            result["original_loads"][path.suffix] = {"ok": False, "error": str(error)}
    relocated_urdf = ET.fromstring(ET.tostring(urdf))
    relocated_urdf.find("mujoco/compiler").set("meshdir", str(mesh_dir))
    urdf_model = mujoco.MjModel.from_xml_string(ET.tostring(relocated_urdf, encoding="unicode"))
    result["relocated_urdf_load"] = {"ok": True, "nq": urdf_model.nq, "nv": urdf_model.nv, "nbody": urdf_model.nbody, "ngeom": urdf_model.ngeom, "nmesh": urdf_model.nmesh}
    mjcf = ET.parse(mjcf_path).getroot()
    mjcf.find("compiler").set("meshdir", str(mesh_dir))
    model = mujoco.MjModel.from_xml_string(ET.tostring(mjcf, encoding="unicode"))
    data = mujoco.MjData(model)
    result["relocated_mjcf_load"] = {"ok": True, "nq": model.nq, "nv": model.nv, "nu": model.nu, "nbody": model.nbody, "ngeom": model.ngeom, "nmesh": model.nmesh, "mass_kg": float(model.body_mass.sum())}
    result["joint_checks"] = []
    rows = list(csv.DictReader((ROOT / "joint_id_table.csv").open()))
    for i, j in enumerate(joints):
        name_j = j.get("name")
        jid = model.joint(name_j).id
        row = rows[i]
        result["joint_checks"].append({"name": name_j, "mjcf_joint_id": jid, "urdf_order": i, "qpos_adr": int(model.jnt_qposadr[jid]), "qvel_adr": int(model.jnt_dofadr[jid]), "csv_matches": row["joint_name"] == name_j and int(row["urdf_id"]) == i and int(row["mjcf_qpos_adr"]) == model.jnt_qposadr[jid] and int(row["mjcf_qvel_adr"]) == model.jnt_dofadr[jid] and row["parent_link"] == j.find("parent").get("link") and row["child_link"] == j.find("child").get("link"), "axis_max_error": float(np.max(np.abs(model.jnt_axis[jid] - vector(j.find("axis"), "xyz")))), "limit_max_error_rad": float(np.max(np.abs(model.jnt_range[jid] - [lower[i], upper[i]]))), "effort_max_error": float(np.max(np.abs(model.jnt_actfrcrange[jid] - np.array([-1, 1]) * float(j.find("limit").get("effort")))))})
    result["mjcf_inertia_reconstruction"] = []
    for link in links:
        body = model.body(link.get("name"))
        rotation = Rotation.from_quat(body.iquat[[1, 2, 3, 0]]).as_matrix()
        reconstructed = rotation @ np.diag(body.inertia) @ rotation.T
        expected = inertia(link)
        result["mjcf_inertia_reconstruction"].append({"link": link.get("name"), "absolute_max_error": float(np.max(np.abs(reconstructed - expected))), "relative_frobenius_error": float(np.linalg.norm(reconstructed - expected) / np.linalg.norm(expected))})
    result["fk_pose_comparison"] = []
    poses = [("zero", np.zeros(13)), ("documented_default", default)]
    poses.extend((j.get("name") + "_positive_0.1rad", np.eye(13)[i] * .1) for i, j in enumerate(joints))
    for label, q in poses:
        mujoco.mj_resetData(model, data)
        data.qpos[7:] = q
        mujoco.mj_forward(model, data)
        frames = forward(joints, q)
        errors = []
        for link_name, frame in frames.items():
            body = model.body(link_name)
            errors.append((np.max(np.abs(data.xpos[body.id] - frame[:3, 3])), np.max(np.abs(data.xmat[body.id].reshape(3, 3) - frame[:3, :3]))))
        entry = {"pose": label, "position_max_error_m": float(max(e[0] for e in errors)), "rotation_matrix_max_error": float(max(e[1] for e in errors)), "contacts": data.ncon, "max_penetration_m": float(max([0] + [-c.dist for c in data.contact]))}
        if label == "zero":
            entry["joint_frame_positions_m"] = {key: value[:3, 3].tolist() for key, value in frames.items()}
        if label in ("zero", "documented_default"):
            entry["contact_details"] = []
            for contact in data.contact:
                bodies = [int(model.geom_bodyid[g]) for g in contact.geom]
                entry["contact_details"].append({"geom_ids": contact.geom.tolist(), "body_names": [model.body(b).name for b in bodies], "mesh_names": [model.mesh(int(model.geom_dataid[g])).name if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else None for g in contact.geom], "distance_m": float(contact.dist)})
        result["fk_pose_comparison"].append(entry)
    # Reproduce the README's unactuated drop with a temporary floor, without changing source XML.
    ET.SubElement(mjcf.find("worldbody"), "geom", {"name": "audit_floor", "type": "plane", "size": "2 2 0.1", "pos": "0 0 -0.55"})
    drop_model = mujoco.MjModel.from_xml_string(ET.tostring(mjcf, encoding="unicode"))
    drop_data = mujoco.MjData(drop_model)
    finite = True
    for _ in range(2000):
        mujoco.mj_step(drop_model, drop_data)
        finite = finite and bool(np.isfinite(drop_data.qpos).all() and np.isfinite(drop_data.qvel).all())
    result["drop_diagnostic"] = {"steps": 2000, "timestep_s": drop_model.opt.timestep, "initial_pose": "model qpos0 (all hinges zero)", "ground_z_m": -.55, "finite_qpos_qvel_all_steps": finite, "final_max_abs_qvel": float(np.max(np.abs(drop_data.qvel))), "warning_counts": drop_data.warning.number.tolist(), "note": "Unactuated drop; finite values alone do not establish standing stability or mechanical correctness."}
    return result


results = {"date_local": "2026-10-23", "timezone": "Asia/Shanghai", "environment": {"python": platform.python_version(), "mujoco": mujoco.__version__, "numpy": np.__version__, "trimesh": trimesh.__version__}, "method": "Source files unchanged by this check. Original-path loading tested first; compiler meshdir then resolved in memory for independent diagnostics. Link masses were supplied by the user on 2026-10-23; COM and inertias retain the previous CAD geometry values and require separate verification.", "expected_total_mass_kg": 32.6565507, "models": {}}
for model_name in ["robotcup", "robotcupmini"]:
    results["models"][model_name] = inspect(model_name)
OUT.write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n")
for model_name, r in results["models"].items():
    print(model_name, json.dumps({k: r[k] for k in ["links", "joints", "mesh_files", "missing_mesh_references", "mass_kg", "original_loads", "relocated_urdf_load", "relocated_mjcf_load", "drop_diagnostic"]}, ensure_ascii=False))
    print("csv_all_match", all(j["csv_matches"] for j in r["joint_checks"]), "inertia_max_relative_error", max(i["relative_frobenius_error"] for i in r["mjcf_inertia_reconstruction"]), "fk_max_position_error_m", max(p["position_max_error_m"] for p in r["fk_pose_comparison"]))
print("Saved:", OUT)
