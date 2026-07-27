#!/usr/bin/env bash
# build_ros2_packages.sh
# Sets up a colcon workspace for feather_ros2_msgs and feather_ros2,
# builds them, and verifies the install.

set -e  # exit on any error

export PATH="/usr/bin:$PATH"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$HOME/Workspace/feather_ros2_ws"
ROS_SETUP="/opt/ros/humble/setup.bash"

echo "==> Sourcing ROS Humble..."
source "$ROS_SETUP"

echo "==> Setting up workspace at $WS..."
mkdir -p "$WS/src"

# Symlink packages if not already present
for pkg in feather_ros2_msgs feather_ros2; do
    if [ ! -e "$WS/src/$pkg" ]; then
        echo "    Linking $pkg..."
        ln -s "$SCRIPT_DIR/$pkg" "$WS/src/$pkg"
    else
        echo "    $pkg already linked, skipping."
    fi
done

echo "==> Building packages..."
cd "$WS"
# Force CMake to use system Python 3.10 — archiconda's python3 (3.7) is on PATH
# and gets picked up otherwise, causing rosidl code generation to fail.
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3.10

echo "==> Sourcing workspace install..."
source "$WS/install/setup.bash"

echo ""
echo "==> Verifying install..."
PASS=true

# Check install directories exist
for pkg in feather_ros2_msgs feather_ros2; do
    if [ -d "$WS/install/$pkg" ]; then
        echo "    [OK] $pkg install directory found"
    else
        echo "    [FAIL] $pkg install directory NOT found"
        PASS=false
    fi
done

# Check ros2 pkg list can find them
for pkg in feather_ros2_msgs feather_ros2; do
    if ros2 pkg list | grep -q "^$pkg$"; then
        echo "    [OK] $pkg visible to ros2 pkg list"
    else
        echo "    [FAIL] $pkg NOT visible to ros2 pkg list"
        PASS=false
    fi
done

# Check Python can import the generated message types
if /usr/bin/python3.10 -c "
from feather_ros2_msgs.srv import NavigationOrientAndMove, NavigationSetSpeed, TriggerSafeStop
from feather_ros2_msgs.srv import NavigationRotateInPlace
print('    [OK] feather_ros2_msgs Python imports OK')
" 2>&1; then
    :
else
    echo "    [FAIL] feather_ros2_msgs Python imports failed"
    PASS=false
fi

echo ""
if [ "$PASS" = true ]; then
    echo "==> All checks passed! To use in a new terminal, run:"
    echo "      source /opt/ros/humble/setup.bash"
    echo "      source $WS/install/setup.bash"
else
    echo "==> Some checks failed. Review the output above."
    exit 1
fi
