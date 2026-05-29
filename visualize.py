import argparse
import numpy as np
import viser
import viser.transforms as vtf
from plyfile import PlyData
from PIL import Image
import time
from pathlib import Path

import numpy as np

_SEMANTIC: dict[str, np.ndarray] = {
    "right":    np.array([ 1,  0,  0], dtype=np.float64),
    "left":     np.array([-1,  0,  0], dtype=np.float64),
    "up":       np.array([ 0,  1,  0], dtype=np.float64),
    "down":     np.array([ 0, -1,  0], dtype=np.float64),
    "front":    np.array([ 0,  0,  1], dtype=np.float64),
    "forward":  np.array([ 0,  0,  1], dtype=np.float64),
    "back":     np.array([ 0,  0, -1], dtype=np.float64),
    "backward": np.array([ 0,  0, -1], dtype=np.float64),
}


def coord_transform(mapping: dict, size: int = 3) -> np.ndarray:
    """Return the rotation matrix that converts vectors from source to target frame.

    Parameters
    ----------
    mapping : dict with keys "source" and "target", each a dict mapping
              "x", "y", "z" to a semantic direction string.
    size    : 3 for a 3×3 matrix, 4 for a 4×4 homogeneous matrix.

    Returns
    -------
    np.ndarray of shape (size, size), dtype float64.
    """
    src = mapping["source"]
    tgt = mapping["target"]

    # Columns = basis axes expressed in the canonical semantic space
    S = np.column_stack([_SEMANTIC[src["x"]], _SEMANTIC[src["y"]], _SEMANTIC[src["z"]]])
    T = np.column_stack([_SEMANTIC[tgt["x"]], _SEMANTIC[tgt["y"]], _SEMANTIC[tgt["z"]]])

    # v_semantic = S @ v_src  →  v_tgt = T^T @ v_semantic  →  R = T^T @ S
    R = T.T @ S

    if size == 4:
        M = np.eye(4, dtype=np.float64)
        M[:3, :3] = R
        return M

    return R


parser = argparse.ArgumentParser()
parser.add_argument("--data_path", default="/home/anurag/codes/DeltaReality/ComputerVisionAssignment_Data_backup")
args = parser.parse_args()

base       = Path(args.data_path) / "StreamingAssets"
POINTS_DIR = base / "Points"
TRAJ_PATH  = base / "traj.txt"

ply_convention = {"x": "left",  "y": "up",   "z": "front"}
traj_convention = {"x": "right", "y": "back", "z": "down"}
viser_convention = {"x": "right", "y": "down",  "z": "front"}

# PLY (x=left, y=up, z=front) → traj (x=front, y=right, z=down)
R_ply_to_traj = coord_transform({
    "source": ply_convention,    # PLY
    "target": traj_convention,    # traj
})

# viser (x=right, y=down, z=front) → traj (x=front, y=right, z=down)
R_viser_to_traj = coord_transform({
    "source": viser_convention,    # viser
    "target": traj_convention,    # traj
})

# Load camera-to-world poses (traj: x=front, y=right, z=down)
poses = []
with open(TRAJ_PATH) as f:
    for line in f:
        line = line.strip()
        if not line:
            continue
        poses.append(np.array(line.split(), dtype=np.float64).reshape(4, 4))
print(f"Loaded {len(poses)} camera poses")

server = viser.ViserServer()


for i in range(3):
    T    = poses[i]
    R_cw = T[:3, :3]   # traj → viser rotation
    t_w  = T[:3,  3]   # camera position in traj

    # ── point cloud ──────────────────────────────────────────────────────────
    ply   = PlyData.read(f"{POINTS_DIR}/image{i+1}.ply")
    verts = ply['vertex'].data
    pts   = np.stack([verts['x'], verts['y'], verts['z']], axis=1)  # (N,3) PLY
    rgb   = np.stack([verts['red'], verts['green'], verts['blue']], axis=1)

    # PLY-local → traj → viser
    pts_world = (R_cw @ R_ply_to_traj @ pts.T).T + t_w

    server.scene.add_point_cloud(
        f"/cloud/{i}",
        points=pts_world.astype(np.float32),
        colors=rgb.astype(np.uint8),
        point_size=0.01,
    )

    # ── camera axes (traj: x=front red, y=right green, z=down blue) ─────
    wxyz_cam = vtf.SO3.from_matrix(R_cw).wxyz
    server.scene.add_frame(
        f"/cam/{i}/axes",
        wxyz=wxyz_cam,
        position=t_w,
        axes_length=0.3,
        axes_radius=0.01,
    )

    # ── camera frustum with image (viser OpenCV +z forward) ──────────────────
    img    = np.array(Image.open(f"{POINTS_DIR}/image{i+1}.png"))
    aspect = img.shape[1] / img.shape[0]

    # Compose: viser → traj → viser
    R_frustum = R_cw @ R_viser_to_traj
    wxyz_frust = vtf.SO3.from_matrix(R_frustum).wxyz

    server.scene.add_camera_frustum(
        f"/cam/{i}/frustum",
        fov=np.deg2rad(60.0),
        aspect=aspect,
        scale=0.4,
        wxyz=wxyz_frust,
        position=t_w,
        image=img,
    )

print("Viser server running at http://localhost:8080")
while True:
    time.sleep(0.1)
