"""以官方视觉网格生成带真值标签的运动连杆和环境点，独立评价滤波。"""

from pathlib import Path
import argparse, json, sys
from xml.etree import ElementTree as ET
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "src/elf3_map"))
from elf3_map.geometry import matrix, transform, crop, link_boxes, vector, mesh_path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("model", type=Path)
    cfg = ap.parse_args()
    robot = ET.parse(cfg.model)
    boxes = link_boxes(cfg.model)
    rng = np.random.default_rng(18)
    result = []
    draws = []
    for angle in [0.0, 0.55, 1.05]:
        frames = {"torso_link": np.eye(4)}
        joints = list(robot.findall("joint"))
        while joints:
            n = len(joints)
            for joint in joints[:]:
                parent = joint.find("parent").get("link")
                if parent not in frames:
                    continue
                origin = joint.find("origin")
                local = matrix(
                    vector(origin, "xyz", "0 0 0"),
                    Rotation.from_euler(
                        "xyz", vector(origin, "rpy", "0 0 0")
                    ).as_matrix(),
                )
                if joint.get("type") != "fixed":
                    axis = vector(joint.find("axis"), "xyz", "1 0 0")
                    a = (
                        angle
                        if joint.get("name")
                        in ("l_shoulder_y_joint", "l_elbow_y_joint", "head_y_joint")
                        else 0.0
                    )
                    local = local @ matrix(
                        rotation=Rotation.from_rotvec(a * axis).as_matrix()
                    )
                frames[joint.find("child").get("link")] = frames[parent] @ local
                joints.remove(joint)
            if n == len(joints):
                raise ValueError("URDF 关节树不完整")
        skin = []
        for link in robot.findall("link"):
            for vis in link.findall("visual"):
                mesh = vis.find("geometry/mesh")
                if mesh is None:
                    continue
                origin = vis.find("origin")
                pose = matrix(
                    vector(origin, "xyz", "0 0 0"),
                    Rotation.from_euler(
                        "xyz", vector(origin, "rpy", "0 0 0")
                    ).as_matrix(),
                )
                geom = trimesh.load_mesh(
                    mesh_path(mesh.get("filename"), cfg.model.parent), process=False
                )
                points = trimesh.sample.sample_surface(geom, 220, seed=rng)[0] * vector(
                    mesh, "scale", "1 1 1"
                )
                skin.append(transform(points, frames[link.get("name")] @ pose))
        self_points = np.vstack(skin)
        # 在肢体外侧 8 mm 放置已知环境薄板，专门暴露包围盒外扩引起的误删。
        y = self_points[:, 1].max() + 0.008
        plate = np.column_stack(
            [
                rng.uniform(-0.45, 0.45, 5500),
                np.full(5500, y),
                rng.uniform(-0.78, 0.64, 5500),
            ]
        )
        floor = np.column_stack(
            [
                rng.uniform(-2, 2, 7000),
                rng.uniform(-2, 2, 7000),
                np.full(7000, self_points[:, 2].min() - 0.012),
            ]
        )
        scene = np.vstack([plate, floor])
        all_pts = np.vstack([self_points, scene])
        tf = frames["mid360_link"]
        keep, _ = crop(transform(all_pts, np.linalg.inv(tf)), tf, frames, boxes)
        n = len(self_points)
        result.append(
            {
                "关节角rad": angle,
                "连杆点": n,
                "漏删": int(sum(keep[:n])),
                "环境点": len(scene),
                "误删": int(sum(~keep[n:])),
                "误删率": float(np.mean(~keep[n:])),
            }
        )
        draws.append((self_points, scene, keep))
    dest = root / "evidence"
    dest.mkdir(exist_ok=True)
    (dest / "self-filter.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    # 可独立打开的二维投影；滤前、滤后采用同一比例。
    body, scene, keep = draws[1]
    panels = []
    for i, title in enumerate(["滤波前", "滤波后"]):
        paths = []
        for pts, mask, color in [
            (scene, keep[len(body) :], "#6eb2cd"),
            (body, keep[: len(body)], "#e8ad68"),
        ]:
            dots = pts[(mask if i else np.ones(len(pts), bool))][::3]
            x = 182 + 165 * (dots[:, 1] + 0.35 * dots[:, 0])
            y = 170 - 150 * dots[:, 2]
            paths.append(
                '<path fill="none" stroke="'
                + color
                + '" stroke-width="1.6" d="'
                + " ".join(f"M{a:.1f},{b:.1f}h1" for a, b in zip(x, y))
                + '"/>'
            )
        panels.append(
            f'<g transform="translate({i * 385} 0)"><text x="20" y="30">{title}</text>'
            + "".join(paths)
            + "</g>"
        )
    (dest / "filter-comparison.svg").write_text(
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 770 340"><rect width="770" height="340" fill="#162427"/><g font-family="sans-serif" font-size="18" fill="#dbe9e6">'
        + "".join(panels)
        + '<text x="20" y="326">合成标注 · 橙色为机器人表面，蓝色为地面和近身薄板</text></g></svg>',
        encoding="utf-8",
    )
    print(result)


if __name__ == "__main__":
    main()
