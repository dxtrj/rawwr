#!/bin/bash
source ~/thesis_ws/.venv/bin/activate
export PYTHONPATH=$HOME/thesis_ws/.venv/lib/python3.12/site-packages:$PYTHONPATH
source /opt/ros/jazzy/setup.bash
source ~/thesis_ws/install/setup.bash
exec bash
