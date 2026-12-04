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

# Prefer the distro OpenCV package when the caller did not choose one.
# A broken or incompatible OpenCV in /usr/local must not make the default
# build fail; callers can still override this with OpenCV_DIR.
if [ -z "$OpenCV_DIR" ]; then
    for opencv_dir in /usr/lib/*/cmake/opencv4 /usr/lib/cmake/opencv4; do
        if [ -f "$opencv_dir/OpenCVConfig.cmake" ]; then
            export OpenCV_DIR="$opencv_dir"
            break
        fi
    done
fi

rm -rf ./build
mkdir build
cd build
cmake -D CMAKE_BUILD_TYPE=$BUILD_TYPE -D CMAKE_VERBOSE_MAKEFILE:BOOL=ON $ADDITIONAL_DEFINES ../
make

