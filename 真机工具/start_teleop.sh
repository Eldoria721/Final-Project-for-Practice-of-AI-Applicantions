#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/.robotrc >/dev/null 2>&1
export DISPLAY=:0
exec xterm -title "ROBOT TELEOP - click here, then hold keys" -geometry 70x10+30+30 -bg "#001a33" -fg "#ffee88" -fn 10x20 -e python3 /home/ubuntu/maps/teleop_safe.py
