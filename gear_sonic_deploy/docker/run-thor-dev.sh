#!/usr/bin/env bash
# Thor CUDA 13 / TensorRT 10.13 environment, with isolated build artifacts.
set -euo pipefail

THOR_DOCKER_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
THOR_REPO_DIR="$(cd "$THOR_DOCKER_DIR/../.." && pwd)"
THOR_IMAGE=sonic-thor-dev:cuda13
THOR_REBUILD=false
THOR_BUILD_ONLY=false
THOR_USER_COMMAND=()
while (($#)); do
    case "$1" in
        --rebuild|-r) THOR_REBUILD=true ;;
        --build-only) THOR_BUILD_ONLY=true ;;
        --) shift; THOR_USER_COMMAND=("$@"); break ;;
        --help|-h)
            echo "Usage: bash docker/run-thor-dev.sh [--rebuild] [--build-only] [-- COMMAND...]"
            echo "Mounts TensorRT_ROOT (default: ~/TensorRT) and /opt/onnxruntime."
            echo "Default: configure and open a shell; --build-only: compile and exit;"
            echo "-- COMMAND: configure, then run COMMAND in /workspace/g1_deploy (interactive TTY)."
            echo "Set THOR_CONTAINER_NAME to name the container."
            echo "This Thor image uses ZMQ without ROS2 or visualization packages."
            exit 0 ;;
        *) echo "Unsupported Thor option: $1 (use --help)" >&2; exit 2 ;;
    esac
    shift
done

THOR_TRT_DIR="$(realpath "${TensorRT_ROOT:-$HOME/TensorRT}")"
if [[ ! -f "$THOR_TRT_DIR/include/NvInferVersion.h" ]] || \
   [[ ! -f "$THOR_TRT_DIR/lib/libnvinfer.so.10.13.3" ]] || \
   [[ ! -f "$THOR_TRT_DIR/lib/libnvinfer_builder_resource.so.10.13.3" ]]; then
    echo "Set TensorRT_ROOT to the complete ARM64 TensorRT 10.13.3 TAR directory." >&2
    exit 1
fi
if [[ ! -f /opt/onnxruntime/lib/libonnxruntime.so ]]; then
    echo "ONNX Runtime is missing from /opt/onnxruntime." >&2
    exit 1
fi

if [[ "$THOR_REBUILD" == true ]] || ! docker image inspect "$THOR_IMAGE" >/dev/null 2>&1; then
    docker build --network host -f "$THOR_DOCKER_DIR/Dockerfile.thor" \
        -t "$THOR_IMAGE" "$THOR_DOCKER_DIR"
fi

THOR_RUN_FLAGS=(--rm --runtime=nvidia --gpus all --network host)
if [[ -n "${THOR_CONTAINER_NAME:-}" ]]; then
    THOR_RUN_FLAGS+=(--name "$THOR_CONTAINER_NAME")
fi
THOR_COMMAND=(bash)
if [[ "$THOR_BUILD_ONLY" == true ]]; then
    THOR_COMMAND=(cmake --build build -j4)
else
    THOR_RUN_FLAGS+=(-it)
    if ((${#THOR_USER_COMMAND[@]})); then
        THOR_COMMAND=("${THOR_USER_COMMAND[@]}")
    fi
fi

exec docker run "${THOR_RUN_FLAGS[@]}" \
    --mount "type=bind,source=$THOR_REPO_DIR/gear_sonic_deploy,target=/workspace/g1_deploy" \
    --mount "type=bind,source=$THOR_REPO_DIR/gear_sonic,target=/workspace/gear_sonic" \
    --mount "type=bind,source=$THOR_TRT_DIR,target=/opt/TensorRT,readonly" \
    --mount type=bind,source=/opt/onnxruntime,target=/opt/onnxruntime,readonly \
    --mount type=volume,source=sonic-thor-cuda13-build,target=/workspace/g1_deploy/build,volume-nocopy \
    --mount type=volume,source=sonic-thor-cuda13-target,target=/workspace/g1_deploy/target,volume-nocopy \
    "$THOR_IMAGE" bash -c '
        set -e
        cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
            -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=/usr/src/googletest \
            -DTensorRT_INCLUDE_DIR=/opt/TensorRT/include \
            -DTensorRT_nvinfer_LIBRARY=/opt/TensorRT/lib/libnvinfer.so \
            -DTensorRT_nvinfer_plugin_LIBRARY=/opt/TensorRT/lib/libnvinfer_plugin.so \
            -DTensorRT_nvonnxparser_LIBRARY=/opt/TensorRT/lib/libnvonnxparser.so
        exec "$@"
    ' -- "${THOR_COMMAND[@]}"
