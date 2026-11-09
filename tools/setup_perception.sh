#!/usr/bin/env bash
# Create the Python environment for follow_perception (YOLO + PyTorch).
#
# It lives outside the workspace and sees ROS's system packages. PyTorch must
# not be installed system-wide: its dependencies would replace the NumPy 1.26
# that ROS 2 Jazzy's binaries are built against.
set -euo pipefail

VENV="${1:-$HOME/.venvs/follow_perception}"

# --without-pip + the system pip: no need for the python3.12-venv apt package.
python3 -m venv --without-pip --system-site-packages "$VENV"
# "numpy<2" keeps the system NumPy in place.
python3 -m pip --python "$VENV/bin/python" install "numpy<2" torch torchvision ultralytics

# Fetch the detector weights into models/ (not stored in the repo).
mkdir -p "$VENV/models"
cd "$VENV/models"
"$VENV/bin/python" - <<'PY'
import numpy, torch, ultralytics
print('numpy', numpy.__version__, '| torch', torch.__version__,
      '| ultralytics', ultralytics.__version__, '| cuda', torch.cuda.is_available())
ultralytics.YOLO('yolov8n.pt')
PY
