import argparse
import base64
import gzip
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

parser = argparse.ArgumentParser(
    description="Regenerate the local physics XML and WebGL asset from MuJoCo Menagerie's unitree_go2 directory."
)
parser.add_argument("source", type=Path)
source = parser.parse_args().source
model_dir = Path(__file__).resolve().parents[1] / "model"
robot = ET.parse(source / "go2.xml")
root = robot.getroot()
root.find("compiler").attrib.pop("meshdir")
root.remove(root.find("asset"))
root.find("worldbody").append(
    ET.Element(
        "geom", name="floor", type="plane", size="0 0 .1", friction=".85 .01 .001"
    )
)
root.find("option").set("timestep", "0.002")
root.find('default/default/default[@class="collision"]/default/geom').attrib.update(
    {"solimp": ".95 .99 .001", "solref": ".006 1", "condim": "3", "margin": "0"}
)
root.find("default/default/joint").attrib.update(damping="0.55", frictionloss="0.08")
root.find("default/default").remove(
    root.find('default/default/default[@class="visual"]')
)
root.remove(root.find("keyframe"))
meshes = {}
parts = []
for b in root.iter("body"):
    for g in list(b.findall("geom")):
        if g.get("class") != "visual":
            continue
        b.remove(g)
        key = g.get("mesh")
        parts.append(
            [
                b.get("name"),
                key,
                g.get("material"),
                list(map(float, g.get("pos", "0 0 0").split())),
                list(map(float, g.get("quat", "1 0 0 0").split())),
            ]
        )
        if key in meshes:
            continue
        mesh = trimesh.load(source / "assets" / (key + ".obj"), process=True)
        mesh = trimesh.Trimesh(vertices=mesh.vertices, faces=mesh.faces, process=True)
        mesh.merge_vertices(digits_vertex=6, merge_norm=True, merge_tex=True)
        f = len(mesh.faces)
        target = int(min(f, max(500, min(11500, f * 0.105))))
        if target < f:
            mesh = mesh.simplify_quadric_decimation(face_count=target, aggression=5)
        v = np.round(mesh.vertices * 60000)
        assert abs(v).max() < 32767 and len(v) <= 65536
        n = np.round(mesh.vertex_normals * 127)
        print(key, f, len(mesh.faces), len(v), flush=True)

        def pack(arr):
            return base64.b64encode(arr.tobytes()).decode()

        meshes[key] = [
            pack(v.astype("<i2")),
            pack(n.astype("i1")),
            pack(mesh.faces.astype("<u2")),
        ]
ET.indent(robot)
robot.write(model_dir / "go2.xml", encoding="unicode")
dat = json.dumps({"meshes": meshes, "parts": parts}, separators=(",", ":")).encode()
(model_dir / "visual.b64").write_text(
    base64.b64encode(gzip.compress(dat, mtime=0)).decode() + "\n"
)
