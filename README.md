# DR_transform

## AI Disclosure
For actual readme read [readme.txt](readme.txt). Claude made a proper readme from the notes. Claude was used to write the helper function, for mapping one coordinate axes to another, and for cleanig and beautifying.

## Introduction
This project documents the coordinate conventions used by the point clouds, trajectory files, and viewer, then provides a small Viser-based tool to inspect the data and verify the transforms.

The core idea is to start from a known viewer, infer the dataset conventions from visualization, and then derive the transforms between the point cloud frame, the trajectory frame, and the viewer frame.

## Coordinate Systems

There are three relevant conventions in this dataset:

1. PLY point cloud convention
2. Trajectory file convention
3. Viewer convention

The conventions inferred from the visualizations are summarized below.

| Color | Axis | Point Cloud | Trajectory | Unity | Viser |
| --- | --- | --- | --- | --- | --- |
| Red | x | left | right | right (left 😉) | right |
| Green | y | up | back | up | down |
| Blue | z | front | down | front | front |

### PLY convention

The PLY point clouds use:

- x: left
- y: up
- z: front

These screenshots show the point cloud orientation in a viewer:

<p align="center">
    <img src="images/ply1_vis.png" alt="PLY visualization 1" width="240">
    <img src="images/ply2_vis.png" alt="PLY visualization 2" width="240">
    <img src="images/ply3_vis.png" alt="PLY visualization 3" width="240">
</p>

### Trajectory convention

From the raw pose visualization and scene geometry, the trajectory file uses:

- x: right
- y: back
- z: down

The raw poses were visualized with Viser and the camera axes were plotted directly. The blue axes, which correspond to z, are almost aligned in the same direction across the trajectory, which is consistent with z pointing downward.

The scene also shows that the camera views are mostly of walls, with the horizon kept close to level. That means there is not much roll or pitch variation, which further supports the interpretation that the trajectory z axis is down.

![Trajectory axes visualization](images/traj_axes.gif)

### Viewer convention

The viewer convention used for Viser is:

- x: right
- y: down
- z: front

This is the convention used when composing the visualization code in [visualize.py](visualize.py).

## Mathematical Reasoning

The coordinate transform can be thought of as:

PLY <-> trajectory <-> viewer

Once the source and destination conventions are known, the transform matrices are straightforward to derive.

The table above captures the final axis meanings across the three frames.

## Coordinate Transforms

The scene can be described by two transforms:

1. PLY -> trajectory
2. Viser -> trajectory

The rotation matrices used in [visualize.py](visualize.py) are:

```python
R_ply_to_traj = np.array([
    [-1.0,  0.0,  0.0],
    [ 0.0,  0.0, -1.0],
    [ 0.0, -1.0,  0.0],
], dtype=np.float64)

R_viser_to_traj = np.array([
    [ 1.0,  0.0,  0.0],
    [ 0.0,  0.0, -1.0],
    [ 0.0,  1.0,  0.0],
], dtype=np.float64)
```

The helper in [visualize.py](visualize.py) can also return a 4x4 homogeneous matrix when needed.

These matrices are used to transform point coordinates and camera frustums into the same world frame before visualization.

## Coding

The coordinate transform helper in [visualize.py](visualize.py) was written to take a source convention and a destination convention and return either a 3x3 rotation matrix or a 4x4 homogeneous transform.

The Viser visualization code then uses those transforms to:

- load the three point clouds
- load the raw trajectory poses
- place camera axes in the scene
- draw camera frustums and images
- verify that the math matches the visual evidence



## Usage

### Python environment

Tested on Ubuntu 22.04.5 LTS with Python 3.10.19 and these packages:

- viser
- numpy
- Pillow
- plyfile

Install conda or miniconda

```
conda create -n myenv python=3.10.19
conda activate myenv
pip install numpy viser pillow plyfile
```
### Visualize the data
Note visualization should be run before using [convert.py](convert.py)<br>
Run:

```bash
python visualize.py --data_path /path/to/ComputerVisionAssignment_Data
```

The path should point to the folder containing `StreamingAssets/Points` and `StreamingAssets/traj.txt`.

Example output:

![Viser visualization](images/viser_vis.gif)

### Conversion utility
When viewed in the viewer provided, it was found that the render is coming as mirror image, thus the x convention is taken as left im convert.py

```bash
python convert.py --input_dir /path/to/input_dir --output_dir /path/to/output_dir
```

The intended behavior is that the input and output paths both point to a `ComputerVisionAssignment_Data` folder. If the same path is supplied for both, the files are replaced in place.

![Viewer visualization](images/viewer.png)
## Implementation Notes

The main ideas are:

- use Viser as a known viewer to inspect the scene
- infer the coordinate systems from the point clouds and raw trajectory poses
- convert between PLY, trajectory, and viewer frames with small rotation matrices
- visualize both the point cloud and camera frustums to verify the math
- write converter for the desired output

The core transform helper lives in [visualize.py](visualize.py).
