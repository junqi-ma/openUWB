FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    ninja-build \
    pkg-config \
    libvolk2-dev \
    libboost-test-dev \
    python3 \
    python3-pip \
    ccache \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace/openUWB
COPY . .

RUN env -u LD_LIBRARY_PATH cmake --preset no-uhd -DUWB_ENABLE_WARNINGS=ON \
    && env -u LD_LIBRARY_PATH cmake --build --preset no-uhd -j"$(nproc)"

CMD ["env", "-u", "LD_LIBRARY_PATH", "ctest", "--preset", "no-uhd", "-LE", "heavy|legacy_diag", "--output-on-failure", "-j"]
