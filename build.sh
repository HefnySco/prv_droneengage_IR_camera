#!/bin/bash

# Default build type is DEBUG
BUILD_TYPE="DEBUG"
ADDITIONAL_DEFINES=""

# Check for RELEASE parameter
if [ "$1" = "RELEASE" ]; then
    BUILD_TYPE="RELEASE"
    shift  # Remove RELEASE from arguments
fi

# Add any additional defines from remaining parameters
for arg in "$@"; do
    ADDITIONAL_DEFINES="$ADDITIONAL_DEFINES -D$arg"
done

# OpenCV selection (dev PC): /usr/local may hold a CUDA-built OpenCV whose
# config cannot be consumed by find_package. Override with OPENCV_DIR=<dir with
# OpenCVConfig.cmake>. Otherwise, if the distro OpenCV exists (x86_64 dev PC),
# use it. On Pi/ARM that path does not exist, so nothing changes there.
if [ -z "$OPENCV_DIR" ] && [ -f /usr/lib/x86_64-linux-gnu/cmake/opencv4/OpenCVConfig.cmake ]; then
    OPENCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4
fi
if [ -n "$OPENCV_DIR" ]; then
    echo "build.sh: using OpenCV_DIR=$OPENCV_DIR"
    ADDITIONAL_DEFINES="$ADDITIONAL_DEFINES -DOpenCV_DIR=$OPENCV_DIR"
fi

rm -rf ./build
mkdir build
cd build
cmake -D CMAKE_BUILD_TYPE=$BUILD_TYPE -D CMAKE_VERBOSE_MAKEFILE:BOOL=ON $ADDITIONAL_DEFINES ../
make

