#!/usr/bin/env python3
"""Convert the Jackal's STL CAD meshes into GLB files the Rumoca viewer can load.

The browser viewer (Three.js) loads glTF/GLB, not STL, so this script:
  1. reads the binary STLs from jackal_description/meshes,
  2. applies the SAME visual origins the URDF uses (jackal.urdf.xacro),
  3. converts ROS axes (x fwd, y left, z up = "FLU") to Three.js axes with
     three = (y, z, x), a proper rotation. (The Rumoca viewer itself uses
     (-y, z, x), a mirror; the scenario feeds it -y/-psi to undo that, see
     JackalSkidSteer.mo.) Robot left is Three +x.
  4. writes jackal_body.glb (chassis + both fenders, origin = base_link) and
     jackal_wheel.glb (one wheel, origin = wheel centre, axle along Three x).

No dependencies beyond numpy. Re-run it if the meshes change:
    python3 tools/stl_to_glb.py
"""
import json
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS_SRC = os.path.abspath(os.path.join(HERE, "..", ".."))
MESHES = os.path.join(WS_SRC, "jackal", "jackal_description", "meshes")
OUT = os.path.join(HERE, "..", "assets", "models")

# Colours from jackal.urdf.xacro (<material>), as linear RGBA.
DARK_GREY = [0.2, 0.2, 0.2, 1.0]
YELLOW = [0.8, 0.8, 0.0, 1.0]
BLACK = [0.15, 0.15, 0.15, 1.0]


def read_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack("<I", data[80:84])[0]
    if len(data) != 84 + 50 * n:
        sys.exit(f"{path}: not a binary STL")
    rec = np.frombuffer(data[84:84 + 50 * n],
                        dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].reshape(-1, 3).astype(np.float64)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx  # URDF convention: R = Rz(yaw) Ry(pitch) Rx(roll)


def place(verts, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    return verts @ rpy_matrix(*rpy).T + np.asarray(xyz)


def flu_to_three(verts):
    return np.stack([verts[:, 1], verts[:, 2], verts[:, 0]], axis=1)


def face_normals(tri_verts):
    t = tri_verts.reshape(-1, 3, 3)
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return np.repeat(n, 3, axis=0)


def write_glb(path, parts):
    """parts: list of (name, vertices[N*3,3] in Three axes, rgba)."""
    bin_chunks, accessors, views, meshes, materials, nodes = [], [], [], [], [], []
    offset = 0
    for i, (name, verts, rgba) in enumerate(parts):
        pos = verts.astype("<f4")
        nrm = face_normals(verts).astype("<f4")
        for arr in (pos, nrm):
            raw = arr.tobytes()
            views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(raw), "target": 34962})
            bin_chunks.append(raw)
            offset += len(raw)
        accessors.append({"bufferView": 2 * i, "componentType": 5126, "count": len(pos), "type": "VEC3",
                          "min": pos.min(0).tolist(), "max": pos.max(0).tolist()})
        accessors.append({"bufferView": 2 * i + 1, "componentType": 5126, "count": len(nrm), "type": "VEC3"})
        materials.append({"name": name + "_mat",
                          "pbrMetallicRoughness": {"baseColorFactor": rgba, "metallicFactor": 0.1,
                                                   "roughnessFactor": 0.6}})
        meshes.append({"name": name, "primitives": [{"attributes": {"POSITION": 2 * i, "NORMAL": 2 * i + 1},
                                                     "material": i}]})
        nodes.append({"name": name, "mesh": i})
    blob = b"".join(bin_chunks)
    gltf = {"asset": {"version": "2.0", "generator": "agbot_rumoca stl_to_glb.py"},
            "scene": 0, "scenes": [{"nodes": list(range(len(nodes)))}], "nodes": nodes,
            "meshes": meshes, "materials": materials, "accessors": accessors,
            "bufferViews": views, "buffers": [{"byteLength": len(blob)}]}
    js = json.dumps(gltf).encode()
    js += b" " * (-len(js) % 4)
    blob += b"\0" * (-len(blob) % 4)
    total = 12 + 8 + len(js) + 8 + len(blob)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total))
        f.write(struct.pack("<I4s", len(js), b"JSON") + js)
        f.write(struct.pack("<I4s", len(blob), b"BIN\0") + blob)


def main():
    os.makedirs(OUT, exist_ok=True)
    m = lambda f: read_stl(os.path.join(MESHES, f))
    # Visual origins from jackal.urdf.xacro (all relative to base_link = chassis_link).
    base = place(m("jackal-base.stl"), (0, 0, -0.0655), (np.pi / 2, 0, np.pi / 2))
    front_fender = place(m("jackal-fender.stl"))
    rear_fender = place(m("jackal-fender.stl"), rpy=(0, 0, np.pi))
    body = [("chassis", flu_to_three(base), DARK_GREY),
            ("front_fender", flu_to_three(front_fender), YELLOW),
            ("rear_fender", flu_to_three(rear_fender), YELLOW)]
    write_glb(os.path.join(OUT, "jackal_body.glb"), body)
    wheel = place(m("jackal-wheel.stl"), rpy=(np.pi / 2, 0, 0))
    write_glb(os.path.join(OUT, "jackal_wheel.glb"), [("wheel", flu_to_three(wheel), BLACK)])
    allb = np.concatenate([p[1] for p in body])
    print("body bounds (three x=left, y=up, z=fwd):", allb.min(0).round(3), allb.max(0).round(3))
    print("wrote", os.path.abspath(OUT))


if __name__ == "__main__":
    main()
