## Mathematics
The problem has 3 coordinate systems or conventions
    1. ply file convention
    2. the trajectory file convention
    3. the viewer convention

since none of the conventions are known, its good to start with a known viewer
for this purpose, python based viser is used

now lets come to the ply file first
upon visualizing the ply files in any point cloud viewer it can be easily seen that that
x left
y up
z front

add images/ply1_vis.png, images/ply2_vis.png, and images/ply3_vis.png, 

now the hardest part is to find the coordinate axis convention of the trajectory file, what are the x,y, and z axes

for this also visualization can help, so plotting raw poses from the trajectory with viser in python we can see that the blue axis lines aka the z axis are all in almost same direction
add visualization images/traj_axes.gif
from the pointcloud visualization we can see that the pictures are of walls and mostly pictures are taken with horizon level almost maaintained
in other words there is not much rotation along the pitch axis and roll axis

so it can be concluded that z in trajectories is down

for the other 2 axes we need to consider that the overlap among the images taken is very less,
so if we take the red axes aka the x axis and try to visualize a frustrum projection, then the overlap will be huge
so the green axes aka y axes must be the front/back, if we take green axis and front, then again there will be huge overlap
so the green axes aka y axes represent back in trajectory

that leaves the red axes aka x axes, which is the right axes


for unity, it is:
x right
y up
z front

and this can be summarized in the table
add table heading: color, axis, pointcloud, trajectory, unity, viser 

now coming to the mathematical part
the coordinate transform can be
ply <-----> traj <-----> viewer

we need 2 coordinate transformation matrices which can be easily found, now that coordinate convention is known

add the two metrices from visualzie.py


## Coding
Claude is used to write the coord_transform function
it takes what is the source coordinates represent, and what does destination coordinate represent
and can return a 3x3 rotation or 4x4 tranformation matrix

viser code to view the mathematics, and verify is modified with the help of Claude

### python enviornment
Ubuntu 22.04.5 LTS
Python 3.10.19
pip packages
- viser
- numpy
- PIL
- plyfile

### visulaization viser
python visulaize.py --data_dir '/path/to/data_dir' 
expects ComputerVisionAssignment_Data folder path

remap point coordinates with a basis-change matrix, and basis-transform the 4x4 trajectory poses as well for conversion
show images/viser_vis.gif

### to convert use 
python convert.py --input_dir '/path/to/input_dir' --output_dir '/path/to/output_dir'
expects ComputerVisionAssignment_Data folder path
if same is given it replaces the original files

its mirror image so flip x to left