#!/bin/bash
# One-time setup and sensor check on the AgileX LIMO Pro (run from this repository, in a ROS 2 terminal).
# Start the robot drivers in another terminal first:  ros2 launch limo_bringup limo_start.launch.py
# Then:  bash limo_setup.sh        and send the whole output back.
set -u
cd "$(dirname "$0")"
echo "== system"; lsb_release -ds 2>/dev/null; python3 --version; uname -m
echo "== branch"; git rev-parse --abbrev-ref HEAD 2>/dev/null; git log -1 --oneline 2>/dev/null
source /opt/ros/foxy/setup.bash 2>/dev/null || { echo "ROS 2 Foxy not found at /opt/ros/foxy"; exit 1; }
echo "== ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0 (unset)}"
if ! python3 -c "import numpy, scipy, numba, cv2" 2>/dev/null || [ ! -d ~/agentic_site ]; then
  echo "== installing packages into ~/agentic_site (once)"
  python3 -m pip --version >/dev/null 2>&1 || { echo "pip missing: run  sudo apt install -y python3-pip  then re-run"; exit 1; }
  python3 -m pip install --target ~/agentic_site -r requirements-foxy.txt || exit 1
fi
export PYTHONPATH=~/agentic_site:${PYTHONPATH:-}
grep -q agentic_site ~/.bashrc || echo 'export PYTHONPATH=~/agentic_site:$PYTHONPATH' >> ~/.bashrc
python3 -c "import numpy, scipy, numba, cv2, rclpy; print('== packages', numpy.__version__, scipy.__version__, numba.__version__, cv2.__version__)" || exit 1
echo "== topics"; timeout 10 ros2 topic list
echo "== sensor check (nothing near the robot)"; python3 ros2_main.py --check
echo
echo "Now hold a box about 0.5 m straight in front of the robot and run:  python3 ros2_main.py --check"
