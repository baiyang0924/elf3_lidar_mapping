"""从机器人描述构建连杆局部包围盒，所有变换均为目标系 ← 源系。"""

from pathlib import Path
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh


def matrix(xyz=(0, 0, 0), rotation=None):
    out = np.eye(4)
    if rotation is not None:
        out[:3, :3] = rotation
    out[:3, 3] = xyz
    return out


def transform(points, pose):
    return np.asarray(points) @ pose[:3, :3].T + pose[:3, 3]


def vector(node, key, default):
    return np.array([float(v) for v in node.get(key, default).split()])


def mesh_path(name, base):
    if name.startswith("package://"):
        from ament_index_python.packages import get_package_share_directory

        pkg, rest = name[10:].split("/", 1)
        return Path(get_package_share_directory(pkg)) / rest
    if name.startswith("file://"):
        from urllib.request import url2pathname

        return Path(url2pathname(urlparse(name).path))
    return (base / unquote(name)).resolve()


def visual_description(path):
    root = ET.parse(path).getroot()
    for mesh in root.findall(".//mesh"):
        mesh.set(
            "filename", mesh_path(mesh.get("filename"), Path(path).parent).as_uri()
        )
    return ET.tostring(root, encoding="unicode")


def bounds(shape, base):
    if shape.tag == "mesh":
        mesh = trimesh.load_mesh(
            mesh_path(shape.attrib["filename"], base), process=False
        )
        scaled = mesh.bounds * vector(shape, "scale", "1 1 1")
        return np.sort(scaled, axis=0)
    if shape.tag == "box":
        half = vector(shape, "size", "") / 2
    elif shape.tag == "sphere":
        half = np.full(3, float(shape.attrib["radius"]))
    elif shape.tag == "cylinder":
        r = float(shape.attrib["radius"])
        half = np.array([r, r, float(shape.attrib["length"]) / 2])
    else:
        raise ValueError("未知几何体 " + shape.tag)
    return np.stack([-half, half])


def link_boxes(path):
    boxes = []
    for link in ET.parse(path).getroot().findall("link"):
        # 厂商部分活动连杆只有可视网格，必须纳入，否则摆动的手臂会被误认为障碍。
        for element in link.findall("collision") or link.findall("visual"):
            geom = element.find("geometry")
            if geom is None or not len(geom):
                continue
            origin = element.find("origin")
            if origin is None:
                origin = ET.Element("origin")
            pose = matrix(
                vector(origin, "xyz", "0 0 0"),
                Rotation.from_euler("xyz", vector(origin, "rpy", "0 0 0")).as_matrix(),
            )
            lo, hi = bounds(geom[0], Path(path).parent)
            boxes.append((link.attrib["name"], pose, lo, hi))
    if not boxes:
        raise ValueError("模型缺少可用几何体")
    return boxes


def crop(points, torso_sensor, torso_links, boxes, near=0.12, padding=0.018):
    raw = np.asarray(points, dtype=float).reshape(-1, 3)
    keep = np.isfinite(raw).all(axis=1) & (np.linalg.norm(raw, axis=1) > near)
    torso = transform(raw, torso_sensor)
    for name, link_box, lo, hi in boxes:
        # 在几何体局部坐标系执行 CropBox；世界系轴对齐会误删手臂附近的墙面。
        box = torso_links[name] @ link_box
        local = (torso - box[:3, 3]) @ box[:3, :3]
        keep &= ~((local >= lo - padding) & (local <= hi + padding)).all(axis=1)
    return keep, torso


def voxel(points, resolution):
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(axis=1)]
    _, index = np.unique(
        np.floor(pts / resolution).astype(np.int64), axis=0, return_index=True
    )
    return pts[np.sort(index)]
