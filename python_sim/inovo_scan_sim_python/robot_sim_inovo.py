import numpy as np
import roboticstoolbox as rtb
from pathlib import Path
from xacrodoc import packages

here = Path(__file__).parent

# The URDF refers to meshes as package://inovo_description/...
# Tell the loader that "inovo_description" is this project folder.
packages.update_package_cache({"inovo_description": str(here)})

robot = rtb.Robot.URDF(str(here / "inovo_990mm_fixed.urdf"))
print(robot)

# Home pose: all 6 joints at 0 rad (like show(robot) in MATLAB)
q_home = np.zeros(robot.n)

# 3D view with meshes in your browser. If this fails, change "swift" to "pyplot".
robot.plot(q_home, backend="swift", block=True)