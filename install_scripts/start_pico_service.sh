#!/usr/bin/env bash
# Launch the bundled ARM64 PC Service on this Ubuntu 24.04 Thor.
# ICU 70 is extracted separately; Ubuntu's system ICU remains unchanged.
set -euo pipefail

PICO_SERVICE_DIR=/opt/apps/roboticsservice
PICO_ICU_LIB="$HOME/.local/share/sonic-pico/icu70/usr/lib/aarch64-linux-gnu"

if [[ ! -x "$PICO_SERVICE_DIR/RoboticsServiceProcess" ]]; then
    echo "PC Service is missing. Install the roboticsservice ARM64 deb first." >&2
    exit 1
fi
if [[ ! -f "$PICO_ICU_LIB/libicuuc.so.70" ]]; then
    echo "ICU 70 is missing from $PICO_ICU_LIB." >&2
    echo "Extract the Ubuntu Jammy ARM64 libicu70 package into $HOME/.local/share/sonic-pico/icu70." >&2
    exit 1
fi

# Use the service's Qt libraries, without inheriting ROS/venv library overrides.
export LD_LIBRARY_PATH="$PICO_ICU_LIB:$PICO_SERVICE_DIR:$PICO_SERVICE_DIR/lib:$PICO_SERVICE_DIR/SDK/arm64:/usr/lib/aarch64-linux-gnu/nvidia"
export QT_PLUGIN_PATH="$PICO_SERVICE_DIR/plugins"
export QT_QML_PATH="$PICO_SERVICE_DIR/qml"
export QML2_IMPORT_PATH="$PICO_SERVICE_DIR/qml"
cd "$PICO_SERVICE_DIR"
exec ./RoboticsServiceProcess "$@"
