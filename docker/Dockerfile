ARG REMIBOT_BASE_IMAGE=osrf/ros:humble-desktop-jammy

FROM osrf/ros:humble-desktop-jammy AS realsense-builder

ARG BUILD_JOBS=6
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential ca-certificates cmake curl git libusb-1.0-0-dev \
        pkg-config python3-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /usr/src/librealsense
RUN curl --fail --silent --show-error --location \
        https://codeload.github.com/realsenseai/librealsense/tar.gz/refs/tags/v2.59.2 \
        --output /tmp/librealsense.tar.gz \
    && echo 'a41a1533795c582ea12ba652ac6fe7cb97eed08fe9c91ba4fefed5bc044bc88c  /tmp/librealsense.tar.gz' \
        | sha256sum --check \
    && tar -xzf /tmp/librealsense.tar.gz --strip-components=1 \
    && rm /tmp/librealsense.tar.gz

RUN cmake -S . -B /tmp/realsense-build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF \
        -DPYTHON_EXECUTABLE=/usr/bin/python3 \
        -DPYTHON_INSTALL_DIR=/usr/local/lib/python3.10/dist-packages/pyrealsense2 \
        -DFORCE_RSUSB_BACKEND=ON \
        -DBUILD_PYTHON_BINDINGS=ON \
        -DBUILD_EXAMPLES=OFF \
        -DBUILD_GRAPHICAL_EXAMPLES=OFF \
        -DBUILD_GLSL_EXTENSIONS=OFF \
        -DBUILD_TOOLS=OFF \
        -DCHECK_FOR_UPDATES=OFF \
        -DENABLE_AI_ASSISTANT=OFF \
        -DENABLE_STATS=OFF \
    && cmake --build /tmp/realsense-build --parallel "${BUILD_JOBS}" \
    && DESTDIR=/tmp/realsense-install cmake --install /tmp/realsense-build --strip

FROM ${REMIBOT_BASE_IMAGE}

RUN apt-get update \
    && apt-get install -y --no-install-recommends libusb-1.0-0 libxkbfile1 usbutils \
    && rm -rf /var/lib/apt/lists/* \
    && if /usr/bin/python3 -m pip show pyrealsense2 >/dev/null 2>&1; then \
        /usr/bin/python3 -m pip uninstall -y pyrealsense2; \
    fi

COPY --from=realsense-builder /tmp/realsense-install/usr/local/ /usr/local/
RUN ldconfig && /usr/bin/python3 -c 'import pyrealsense2 as rs; print(rs.__version__)'

WORKDIR /root/kitchen_arm_ws
