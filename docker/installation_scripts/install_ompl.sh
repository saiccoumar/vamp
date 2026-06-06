#!/usr/bin/env bash
set -e  # Exit immediately if a command fails

# Directories
OMPL_DIR="$HOME/ompl"
OMPL_INSTALL="$HOME/ompl_install"
WORKSPACE="/workspace"  # Mounted workspace from host

echo "Cloning OMPL"
cd "$HOME"
if [ ! -d "$OMPL_DIR" ]; then
    git clone https://github.com/ompl/ompl.git
fi

echo "Building OMPL"
cd "$OMPL_DIR"
cmake -Bbuild -GNinja \
    -DCMAKE_INSTALL_PREFIX="$OMPL_INSTALL" \
    -DOMPL_REGISTRATION=Off \
    -DOMPL_BUILD_DEMOS=Off \
    -DOMPL_BUILD_TESTS=Off \
    .
cmake --build build
cmake --install build

echo "Building workspace"

# Use workspace if it exists
if [ -d "$WORKSPACE" ]; then
    cd "$WORKSPACE"
else
    echo "Warning: /workspace does not exist, building in $HOME instead"
    cd "$HOME"
fi

# Only run cmake if CMakeLists.txt exists
if [ -f "CMakeLists.txt" ]; then
    cmake -Bbuild -GNinja \
        -DVAMP_BUILD_OMPL_DEMO=On \
        -DVAMP_OMPL_PATH="$OMPL_INSTALL" \
        .
    cmake --build build
else
    echo "No CMakeLists.txt found in $(pwd), skipping workspace build"
fi

echo "Install complete"
