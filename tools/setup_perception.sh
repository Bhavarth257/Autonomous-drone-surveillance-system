#!/usr/bin/env bash
# Create the Python environment for follow_perception (YOLO + PyTorch).
#
# It lives outside the workspace and sees ROS's system packages. PyTorch must
# not be installed system-wide: its dependencies would replace the NumPy 1.x
# that ROS 2's binaries are built against (1.26 on Jazzy, 1.21 on Humble).
# "numpy<2" keeps the environment on the same ABI as the ROS message modules.
#
# Works on Ubuntu 24.04 (Jazzy, Python 3.12) and 22.04 (Humble, Python 3.10).
set -euo pipefail

VENV="${1:-$HOME/.venvs/follow_perception}"

if python3 -c 'import ensurepip' 2>/dev/null; then
    # python3-venv is installed (the usual case on 22.04): the venv gets its own pip.
    python3 -m venv --system-site-packages "$VENV"
    "$VENV/bin/python" -m pip install --upgrade pip
    "$VENV/bin/python" -m pip install "numpy<2" torch torchvision ultralytics
else
    # No python3.X-venv package: borrow the system pip, which needs pip >= 22.3
    # for --python (Ubuntu 24.04 has it; 22.04's 22.0 does not).
    python3 -m venv --without-pip --system-site-packages "$VENV"
    python3 -m pip --python "$VENV/bin/python" install "numpy<2" torch torchvision ultralytics
fi

# Fetch the detector weights into models/ (not stored in the repo).
mkdir -p "$VENV/models"
cd "$VENV/models"
"$VENV/bin/python" - <<'PY'
import numpy, torch, ultralytics
print('numpy', numpy.__version__, '| torch', torch.__version__,
      '| ultralytics', ultralytics.__version__, '| cuda', torch.cuda.is_available())
ultralytics.YOLO('yolov8n.pt')
PY
