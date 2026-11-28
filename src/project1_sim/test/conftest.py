import sys
from pathlib import Path

# memungkinkan `pytest` dijalankan langsung dari source tree (tanpa colcon build / ROS)
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
