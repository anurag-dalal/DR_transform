import argparse
import shutil
from pathlib import Path

import numpy as np
from plyfile import PlyData, PlyElement


_SEMANTIC: dict[str, np.ndarray] = {
	"right": np.array([1.0, 0.0, 0.0], dtype=np.float64),
	"left": np.array([-1.0, 0.0, 0.0], dtype=np.float64),
	"up": np.array([0.0, 1.0, 0.0], dtype=np.float64),
	"down": np.array([0.0, -1.0, 0.0], dtype=np.float64),
	"front": np.array([0.0, 0.0, 1.0], dtype=np.float64),
	"forward": np.array([0.0, 0.0, 1.0], dtype=np.float64),
	"back": np.array([0.0, 0.0, -1.0], dtype=np.float64),
	"backward": np.array([0.0, 0.0, -1.0], dtype=np.float64),
}


def coord_transform(mapping: dict, size: int = 3) -> np.ndarray:
	"""Return the rotation matrix that converts vectors from source to target frame."""
	src = mapping["source"]
	tgt = mapping["target"]

	source_basis = np.column_stack([
		_SEMANTIC[src["x"]],
		_SEMANTIC[src["y"]],
		_SEMANTIC[src["z"]],
	])
	target_basis = np.column_stack([
		_SEMANTIC[tgt["x"]],
		_SEMANTIC[tgt["y"]],
		_SEMANTIC[tgt["z"]],
	])

	rotation = target_basis.T @ source_basis

	if size == 4:
		matrix = np.eye(4, dtype=np.float64)
		matrix[:3, :3] = rotation
		return matrix

	return rotation


PLY_CONVENTION = {"x": "left", "y": "up", "z": "front"}
TRAJ_CONVENTION = {"x": "right", "y": "back", "z": "down"}
UNITY_CONVENTION = {"x": "left", "y": "up", "z": "front"}

R_PLY_TO_UNITY = coord_transform({"source": PLY_CONVENTION, "target": UNITY_CONVENTION})
R_TRAJ_TO_UNITY = coord_transform({"source": TRAJ_CONVENTION, "target": UNITY_CONVENTION})
H_TRAJ_TO_UNITY = coord_transform(
	{"source": TRAJ_CONVENTION, "target": UNITY_CONVENTION},
	size=4,
)


def convert_traj_pose(matrix: np.ndarray) -> np.ndarray:
	"""Re-express a camera-to-world pose in Unity coordinates."""
	return H_TRAJ_TO_UNITY @ matrix @ H_TRAJ_TO_UNITY.T


def convert_ply_file(source_path: Path, destination_path: Path) -> None:
	ply_data = PlyData.read(source_path)
	vertex_data = ply_data["vertex"].data.copy()

	points = np.stack([vertex_data["x"], vertex_data["y"], vertex_data["z"]], axis=1)
	points_unity = (R_PLY_TO_UNITY @ points.T).T

	vertex_data["x"] = points_unity[:, 0]
	vertex_data["y"] = points_unity[:, 1]
	vertex_data["z"] = points_unity[:, 2]

	converted_elements = []
	for element in ply_data.elements:
		if element.name == "vertex":
			converted_elements.append(PlyElement.describe(vertex_data, "vertex"))
		else:
			converted_elements.append(element)

	converted_ply = PlyData(
		converted_elements,
		text=ply_data.text,
		byte_order=ply_data.byte_order,
		comments=ply_data.comments,
		obj_info=ply_data.obj_info,
	)
	converted_ply.write(destination_path)


def convert_traj_file(source_path: Path, destination_path: Path) -> None:
	converted_lines: list[str] = []
	with source_path.open("r", encoding="utf-8") as handle:
		for raw_line in handle:
			stripped = raw_line.strip()
			if not stripped:
				continue

			values = np.fromstring(stripped, sep=" ", dtype=np.float64)
			if values.size != 16:
				raise ValueError(f"Expected 16 values per trajectory line, got {values.size} in {source_path}")

			matrix = values.reshape(4, 4)
			converted_matrix = convert_traj_pose(matrix)
			converted_lines.append(" ".join(f"{value:.18e}" for value in converted_matrix.reshape(-1)))

	destination_path.write_text("\n".join(converted_lines) + ("\n" if converted_lines else ""), encoding="utf-8")


def copy_tree(source_root: Path, destination_root: Path) -> None:
	if source_root.resolve() == destination_root.resolve():
		return

	shutil.copytree(source_root, destination_root, dirs_exist_ok=True)


def main() -> None:
	parser = argparse.ArgumentParser(description="Convert the dataset to Unity convention.")
	parser.add_argument(
		"--input_dir",
		default="/home/anurag/codes/DeltaReality/ComputerVisionAssignment_Data_backup",
		help="Path to the source ComputerVisionAssignment_Data folder.",
	)
	parser.add_argument(
		"--output_dir",
		default="/home/anurag/codes/DeltaReality/ComputerVisionAssignment_Data",
		help="Path to the destination ComputerVisionAssignment_Data folder.",
	)
	args = parser.parse_args()

	input_root = Path(args.input_dir).expanduser().resolve()
	output_root = Path(args.output_dir).expanduser().resolve()

	if not input_root.exists():
		raise FileNotFoundError(f"Input directory does not exist: {input_root}")

	source_streaming_assets = input_root / "StreamingAssets"
	source_points_dir = source_streaming_assets / "Points"
	source_traj_path = source_streaming_assets / "traj.txt"

	if not source_points_dir.is_dir():
		raise FileNotFoundError(f"Missing point cloud directory: {source_points_dir}")
	if not source_traj_path.is_file():
		raise FileNotFoundError(f"Missing trajectory file: {source_traj_path}")

	copy_tree(input_root, output_root)

	destination_streaming_assets = output_root / "StreamingAssets"
	destination_points_dir = destination_streaming_assets / "Points"
	destination_traj_path = destination_streaming_assets / "traj.txt"

	for source_path in sorted(source_points_dir.glob("*.ply")):
		destination_path = destination_points_dir / source_path.name
		convert_ply_file(source_path, destination_path)

	convert_traj_file(source_traj_path, destination_traj_path)

	print(f"Converted dataset written to {output_root}")


if __name__ == "__main__":
	main()
