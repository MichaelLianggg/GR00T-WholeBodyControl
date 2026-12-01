FROM nvcr.io/nvidia/cuda:13.0.0-devel-ubuntu24.04

# PICO and recording use ZMQ; ROS2 is not required for this Thor image.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential clang cmake git just pkg-config ca-certificates iproute2 \
    libyaml-cpp-dev libeigen3-dev libmsgpack-dev libzmq3-dev cppzmq-dev \
    nlohmann-json3-dev zlib1g-dev libgtest-dev python3 \
    && rm -rf /var/lib/apt/lists/*

ENV TensorRT_ROOT=/opt/TensorRT \
    CUDAToolkit_ROOT=/usr/local/cuda \
    IS_THOR=true \
    HAS_ROS2=0
ENV LD_LIBRARY_PATH=/opt/TensorRT/lib:/opt/onnxruntime/lib:/usr/local/cuda/lib64:/usr/local/nvidia/lib:/usr/local/nvidia/lib64
WORKDIR /workspace/g1_deploy
