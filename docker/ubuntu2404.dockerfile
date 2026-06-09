FROM ubuntu:noble

ENV DEBIAN_FRONTEND=noninteractive

# Install required packages
RUN apt-get update && \
    apt-get install -y \
        git \
        cmake \
        clang \
        libstdc++6 \
        python3 \
        python3-dev \
        python3-pip \
        libeigen3-dev \
        build-essential \
        ninja-build \
        libboost-all-dev \
        wget \
        ca-certificates \
        lsb-release \
        curl && \
    rm -rf /var/lib/apt/lists/*

# Add robotpkg apt repository and install Pinocchio
RUN mkdir -p /etc/apt/keyrings && \
    curl http://robotpkg.openrobots.org/packages/debian/robotpkg.asc \
        | tee /etc/apt/keyrings/robotpkg.asc && \
    echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/robotpkg.asc] http://robotpkg.openrobots.org/packages/debian/pub $(lsb_release -cs) robotpkg" \
        | tee /etc/apt/sources.list.d/robotpkg.list && \
    apt-get update && \
    apt-get install -qqy robotpkg-py3*-pinocchio && \
    rm -rf /var/lib/apt/lists/*

# Configure environment variables for /opt/openrobots
ENV PATH=/opt/openrobots/bin:$PATH
ENV PKG_CONFIG_PATH=/opt/openrobots/lib/pkgconfig:$PKG_CONFIG_PATH
ENV LD_LIBRARY_PATH=/opt/openrobots/lib:$LD_LIBRARY_PATH
ENV PYTHONPATH=/opt/openrobots/lib/python3.12/site-packages:$PYTHONPATH
ENV CMAKE_PREFIX_PATH=/opt/openrobots:$CMAKE_PREFIX_PATH

# Set working directory
WORKDIR /root

# Copy install script into container
COPY docker/installation_scripts/install_ompl.sh /root/install_ompl.sh

# Make it executable
RUN chmod +x /root/install_ompl.sh

# Run the OMPL install script
RUN /root/install_ompl.sh

# install json
# git clone https://github.com/nlohmann/json.git
# cd json
# cmake -B build -DJSON_BuildTests=OFF
# cmake --build build
# cmake --install build

cmake -Bbuild -GNinja -DCMAKE_BUILD_TYPE=Release -DVAMP_BUILD_CPP_DEMO=On -DVAMP_BUILD_OMPL_DEMO=On -DVAMP_OMPL_PATH=~/ompl_install
cmake --build build --target benchmark_maze_marker_ompl_pinocchio && LD_LIBRARY_PATH="$HOME/ompl_install/lib:$LD_LIBRARY_PATH" ./build/benchmark_maze_marker_ompl_pinocchio 
cmake --build build --target benchmark_maze_marker_ompl_pinocchio_prm && LD_LIBRARY_PATH="$HOME/ompl_install/lib:$LD_LIBRARY_PATH" ./build/benchmark_maze_marker_ompl_pinocchio_prm
