"""Part loading with IP protection in mind.

Three ways to bring a part into the cell:

1. ``placeholder``: built-in parametric proxy parts (no customer data at all).
2. ``mesh``: a local STL / OBJ / (STEP if `cascadio` is installed) file.
3. ``mesh`` + ``encrypted: true``: a Fernet-encrypted mesh. The key comes from
   the ``ROBOTSIM_PART_KEY`` environment variable, the file is decrypted in
   memory and handed to MuJoCo as an in-memory asset, so plaintext geometry
   never touches disk.

Any mesh part can also be run as ``proxy: bbox`` or ``proxy: hull`` so a
scenario can be shared with a robot vendor without the real geometry.

Task-relevant *features* (bolt positions, hole positions, cleaning regions,
obstacles) are given in the part's local frame in the scenario YAML. Reports
refer to parts by alias and SHA-256 fingerprint only, never by geometry.
"""
from __future__ import annotations

import hashlib
import io
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np


def _rotz(yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


@dataclass
class Pose:
    pos: np.ndarray
    yaw: float = 0.0  # rad

    def apply(self, p_local) -> np.ndarray:
        return self.pos + _rotz(self.yaw) @ np.asarray(p_local, float)

    def offset(self, dx=0.0, dy=0.0, dyaw=0.0) -> "Pose":
        return Pose(self.pos + np.array([dx, dy, 0.0]), self.yaw + dyaw)


@dataclass
class Part:
    alias: str
    kind: str                     # placeholder | mesh
    pose: Pose
    shape: str = ""               # placeholder shape name
    params: Dict = field(default_factory=dict)
    features: Dict = field(default_factory=dict)
    fingerprint: str = "placeholder"
    _mesh_bytes: Optional[bytes] = None
    _mesh_ext: str = "stl"

    # ------------------------------------------------------------------ xml
    def to_xml(self, pose: Pose, idx: int) -> tuple[str, str, Dict[str, bytes]]:
        """Return (body xml, asset xml, assets dict) for the given *actual* pose."""
        p = pose.pos
        head = f'<body name="part_{idx}_{self.alias}" pos="{p[0]} {p[1]} {p[2]}" euler="0 0 {pose.yaw}">'
        if self.kind == "mesh":
            name = f"mesh_{idx}"
            fname = f"{name}.{self._mesh_ext}"
            s = self.params.get("scale", 1.0)
            asset = f'<mesh name="{name}" file="{fname}" scale="{s} {s} {s}"/>'
            geoms = f'<geom class="env" type="mesh" mesh="{name}" rgba="0.7 0.7 0.75 1"/>'
            return head + geoms + self._feature_geoms() + "</body>", asset, {fname: self._mesh_bytes}
        geoms = PLACEHOLDERS[self.shape](self.params, self.features)
        return head + geoms + "</body>", "", {}

    def _feature_geoms(self) -> str:
        # For real meshes we still draw bolt heads / obstacles as simple
        # primitives so contact behaviour at features is well defined.
        out = []
        for b in self.features.get("bolts", []):
            out.append(_bolt_geom(b))
        return "".join(out)

    # ------------------------------------------------------------- features
    def feature_points(self, key: str, pose: Pose) -> List[np.ndarray]:
        return [pose.apply(f) for f in self.features.get(key, [])]


def _bolt_geom(b) -> str:
    x, y, z = b
    return (f'<geom class="env" type="box" size="0.008 0.008 0.004" pos="{x} {y} {z-0.004}" rgba="0.8 0.75 0.3 1"/>'
            f'<geom class="env" type="cylinder" size="0.005 0.01" pos="{x} {y} {z-0.016}" rgba="0.6 0.6 0.6 1"/>')


# ----------------------------------------------------------- placeholders
def _flange_plate(p, f):
    L, W, T = p.get("size", [0.30, 0.20, 0.02])
    g = [f'<geom class="env" type="box" size="{L/2} {W/2} {T/2}" pos="0 0 {T/2}" rgba="0.55 0.6 0.65 1"/>']
    for b in f.get("bolts", []):
        g.append(_bolt_geom(b))
    for ob in f.get("obstacles", []):  # [x, y, half_x, half_y, height]
        x, y, hx, hy, h = ob
        g.append(f'<geom class="env" type="box" size="{hx} {hy} {h/2}" pos="{x} {y} {T + h/2}" rgba="0.45 0.5 0.55 1"/>')
    return "".join(g)


def _pin_block(p, f):
    T = p.get("base_thickness", 0.02)
    clearance = p.get("clearance", 0.0006)     # diametral, m
    peg_half = p.get("peg_half", 0.008)
    depth = p.get("depth", 0.03)
    W = p.get("cell_half", 0.03)
    L, Wd = p.get("size", [0.25, 0.15])
    g = [f'<geom class="env" type="box" size="{L/2} {Wd/2} {T/2}" pos="0 0 {T/2}" rgba="0.55 0.6 0.65 1"/>']
    h = peg_half + clearance / 2
    zc = T + depth / 2
    for (x, y, _z) in f.get("holes", []):
        walls = [((h + W) / 2, 0, (W - h) / 2, W), (-(h + W) / 2, 0, (W - h) / 2, W),
                 (0, (h + W) / 2, h, (W - h) / 2), (0, -(h + W) / 2, h, (W - h) / 2)]
        for (dx, dy, hx, hy) in walls:
            g.append(f'<geom class="env" type="box" size="{hx} {hy} {depth/2}" pos="{x+dx} {y+dy} {zc}" rgba="0.4 0.45 0.5 1" friction="0.25 0.005 0.0001"/>')
    return "".join(g)


def _panel(p, f):
    L, W, T = p.get("size", [0.30, 0.24, 0.012])
    g = [f'<geom class="env" type="box" size="{L/2} {W/2} {T/2}" pos="0 0 {T/2}" rgba="0.6 0.62 0.66 1" friction="0.5 0.005 0.0001"/>']
    for ob in f.get("obstacles", []):
        x, y, hx, hy, h = ob
        g.append(f'<geom class="env" type="box" size="{hx} {hy} {h/2}" pos="{x} {y} {T + h/2}" rgba="0.45 0.5 0.55 1"/>')
    return "".join(g)


PLACEHOLDERS = {"flange_plate": _flange_plate, "pin_block": _pin_block, "panel": _panel}


# ----------------------------------------------------------------- loading
def _load_mesh_bytes(path: str, encrypted: bool) -> tuple[bytes, str]:
    with open(path, "rb") as fh:
        raw = fh.read()
    ext = os.path.splitext(path[:-4] if path.endswith(".enc") else path)[1].lower().lstrip(".")
    if encrypted:
        key = os.environ.get("ROBOTSIM_PART_KEY")
        if not key:
            raise RuntimeError("encrypted part requested but ROBOTSIM_PART_KEY is not set")
        from cryptography.fernet import Fernet
        raw = Fernet(key.encode()).decrypt(raw)
    if ext in ("step", "stp"):
        import trimesh  # needs `pip install cascadio` for STEP
        mesh = trimesh.load(io.BytesIO(raw), file_type=ext, force="mesh")
        raw, ext = mesh.export(file_type="stl"), "stl"
    if ext not in ("stl", "obj"):
        raise ValueError(f"unsupported mesh format: {ext}")
    return raw, ext


def _proxy(raw: bytes, ext: str, mode: str) -> bytes:
    import trimesh
    mesh = trimesh.load(io.BytesIO(raw), file_type=ext, force="mesh")
    out = mesh.bounding_box if mode == "bbox" else mesh.convex_hull
    return out.export(file_type=ext)


def load_part(spec: Dict) -> Part:
    pose = Pose(np.array(spec.get("pos", [0.5, 0, 0]), float), np.deg2rad(spec.get("yaw_deg", 0.0)))
    alias = spec.get("alias", spec.get("shape", "part"))
    feats = {k: [list(map(float, v)) for v in vs] for k, vs in spec.get("features", {}).items()}
    if spec.get("source", "placeholder") == "placeholder":
        return Part(alias, "placeholder", pose, spec["shape"], spec.get("params", {}), feats)
    raw, ext = _load_mesh_bytes(spec["path"], spec.get("encrypted", False))
    fp = hashlib.sha256(raw).hexdigest()[:16]
    if spec.get("proxy"):
        raw = _proxy(raw, ext, spec["proxy"])
    part = Part(alias, "mesh", pose, "", spec.get("params", {}), feats, fingerprint=fp)
    part._mesh_bytes, part._mesh_ext = raw, ext
    return part


def encrypt_file(src: str, dst: str, key: Optional[str] = None) -> str:
    """Helper: encrypt a CAD mesh for storage. Returns the key used."""
    from cryptography.fernet import Fernet
    key = key or Fernet.generate_key().decode()
    with open(src, "rb") as fh:
        data = Fernet(key.encode()).encrypt(fh.read())
    with open(dst, "wb") as fh:
        fh.write(data)
    return key
