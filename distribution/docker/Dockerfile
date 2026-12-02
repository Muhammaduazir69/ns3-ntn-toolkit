# syntax=docker/dockerfile:1.7
#
# ns3-ntn-toolkit: pre-built ns-3.49 + 5G-LENA v5.2 + toolkit contrib modules + Python utilities
#
# Build:  docker build -t uzairdocker69/ns3-ntn-toolkit:latest -f distribution/docker/Dockerfile .
# Run:    docker run --rm -it -p 8090:8090 -p 3000:3000 uzairdocker69/ns3-ntn-toolkit:latest
#
# Maintainer: Muhammad Uzair, Independent Researcher
# License:    GPL-2.0-only for the toolkit and ns-3; the image also carries SNS3 (GPL-3.0 LICENSE file),
#             see the license label in the runtime stage

# ns-3.49 needs CMake >= 3.25 (Ubuntu 22.04 ships 3.22) and Python >= 3.10.
ARG UBUNTU_VERSION=24.04
ARG NS3_VERSION=3.49

# -----------------------------------------------------------------------------
# Stage 1: builder: clone, configure, build ns-3 + contrib modules
#
# IMPORTANT: the builder and runtime stages share the SAME absolute install
# path (/home/ntn/ns-3-dev) and the SAME UID (1000). ns-3 bakes absolute
# paths into `.lock-ns3_*` and `cmake-cache/CMakeCache.txt` at configure time,
# so building under one path and copying to another silently breaks
# `./ns3 run` (it'll look for binaries under the builder path and report
# "Executable has not been built yet"). See
# https://github.com/Muhammaduazir69/ns3-ntn-toolkit/issues/2.
# -----------------------------------------------------------------------------
FROM ubuntu:${UBUNTU_VERSION} AS builder

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake ninja-build pkg-config \
        g++ gcc \
        python3 python3-dev python3-venv python3-pip \
        libgsl-dev libxml2-dev libsqlite3-dev libpcap-dev \
        libboost-all-dev \
        pybind11-dev \
        protobuf-compiler libprotobuf-dev \
        libabsl-dev \
        libeigen3-dev \
        libsctp-dev \
        ca-certificates git \
        wget curl \
    && rm -rf /var/lib/apt/lists/*

# Match the runtime UID/GID so the copied tree and the user agree without a
# chown sweep at the end of the build.
# Ubuntu 24.04 images ship a default "ubuntu" user holding UID/GID 1000.
RUN (userdel --remove ubuntu 2>/dev/null || true) \
    && (groupdel ubuntu 2>/dev/null || true) \
    && groupadd --gid 1000 ntn \
    && useradd --uid 1000 --gid 1000 --create-home --shell /bin/bash ntn

USER ntn
WORKDIR /home/ntn/ns-3-dev

# Copy the toolkit source tree into the image.
# (The .dockerignore at repo root excludes build artefacts and venvs.)
COPY --chown=ntn:ntn ns-3-dev/ /home/ntn/ns-3-dev/

# Configure libraries + tests + examples. As of v2 the image ships with
# examples built so every reference scenario (TTE-aware CHO, orbital RRC,
# SAGIN flight-LEO, O-RAN full scenario, THz, the new cross-module
# *-traffic examples, …) is runnable out of the box with `./ns3 run "<name>"`.
# The multi-bss WiFi VR-app under ns3-ai-ntn pulls in Abseil, hence the
# `libabsl-dev` dependency installed above.
# Profile "release" (-O3, asserts and logging off) and NOT "optimized": ns-3's
# "optimized" profile adds -march=native -mtune=native, which ties every binary
# to the CPU of the machine that built the image. On an older x86-64 CPU, a
# cloud VM with a different instruction set, or Apple Silicon running the amd64
# image, those binaries die with "Illegal instruction". "release" targets the
# generic x86-64 baseline, so the image runs on every amd64 host. Built files
# have no profile suffix (libns3.49-ntn-cho.so, ns3.49-<example>).
RUN ./ns3 configure \
        --enable-tests \
        --enable-examples \
        --build-profile=release \
    && grep -q 'NS3_NATIVE_OPTIMIZATIONS:BOOL=OFF' cmake-cache/CMakeCache.txt \
    && ./ns3 build -j"$(nproc)"

# Post-build housekeeping for a lean, fast-to-push image:
#  1) drop runtime-irrelevant cruft (ns-3 docs, leaked sim outputs);
#  2) move the large, INVARIANT SNS3 satellite TLE corpus out of the tree so the
#     runtime stage can COPY it as its own layer (pushed once, cached forever),
#     keeping the volatile toolkit+build layer small. See SCOPE/Docker notes.
#  3) strip symbol tables from the built libraries and programs. `strip -p` keeps
#     each file's timestamp, so ninja still sees the tree as up to date and a
#     user's `./ns3 build` / `./ns3 run` does not relink anything. Object files
#     stay: without them the first `./ns3 build` would recompile everything.
RUN rm -f *.pcap *_kpm_series.* 2>/dev/null || true \
    && rm -rf doc docs Roadmap visualization ntn-cho-figures contrib/*/papers contrib/*/paper 2>/dev/null || true \
    && find build -type f \( -name '*.so' -o -perm -u+x \) -size +16k \
         -exec sh -c 'for f; do strip -p --strip-unneeded "$f" 2>/dev/null || true; done' sh {} + \
    && mv /home/ntn/ns-3-dev/contrib/satellite /home/ntn/satellite-stable

# -----------------------------------------------------------------------------
# Stage 2: runtime: slim image with the built ns-3 + Python utilities
# -----------------------------------------------------------------------------
FROM ubuntu:${UBUNTU_VERSION} AS runtime

ARG DEBIAN_FRONTEND=noninteractive

LABEL org.opencontainers.image.title="ns3-ntn-toolkit"
LABEL org.opencontainers.image.description="Open-source ns-3.49 distribution for 6G non-terrestrial network research: 14 integrated modules + vendored 5G-LENA nr v5.2 (dual mmwave/FR1 radio backend), covering SGP4 LEO constellations, 3GPP NR-NTN (FR1 15/30 kHz + TR 38.811 channel/beam), O-RAN + FlexRIC, measured in-band QoS-flow KPIs, multi-tier RIC, sub-THz physics, NVIDIA Sionna, SAGIN, V2X, slicing, AI/ML, digital twin."
LABEL org.opencontainers.image.url="https://muhammaduazir69.github.io/ns3-ntn-toolkit/"
LABEL org.opencontainers.image.source="https://github.com/Muhammaduazir69/ns3-ntn-toolkit"
LABEL org.opencontainers.image.documentation="https://muhammaduazir69.github.io/ns3-ntn-toolkit/"
LABEL org.opencontainers.image.authors="Muhammad Uzair <muhammaduzairr69@gmail.com>"
# License label: the toolkit's own code and ns-3 are GPL-2.0-only. The image also carries the
# SNS3 satellite module (contrib/satellite), whose LICENSE file is GPL-3.0 while most of its
# source headers state GPL version 2. The SPDX expression therefore names both licenses;
# it describes what is in the image and is not a relicensing of either part.
LABEL org.opencontainers.image.licenses="GPL-2.0-only AND GPL-3.0-only"
LABEL org.opencontainers.image.version="ns3.49-lena5.2"

# Runtime deps: note this is intentionally NOT a slim "runtime-only" set.
# ns-3's `./ns3 run` wrapper unconditionally invokes the CMake build system
# to perform an incremental rebuild check before launching a scenario (see
# Muhammaduazir69/ns3-ntn-toolkit#2). That step:
#   1. requires cmake + ninja + g++ on PATH, otherwise every `./ns3 run …`
#      aborts with "Error:  CMake not found; please install …";
#   2. re-runs every `find_package(...)` from contrib modules' CMakeLists
#     : so removing dev headers (Boost, GSL, libxml2, sqlite, libpcap,
#      protobuf, pybind11) makes the reconfigure fail with errors like
#      "Could NOT find Boost: Found unsuitable version 0.0.0".
# Mirroring the builder's apt install in the runtime stage is the only way
# to keep the documented `./ns3 run …` UX working AND to let users opt back
# into examples with `./ns3 configure --enable-examples` inside the
# container. Cost: ~300 MB of headers/toolchain on top of the runtime libs.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake ninja-build pkg-config \
        g++ gcc \
        python3 python3-dev python3-venv python3-pip \
        libgsl-dev libxml2-dev libsqlite3-dev libpcap-dev \
        libboost-all-dev \
        pybind11-dev \
        protobuf-compiler libprotobuf-dev \
        libabsl-dev \
        libeigen3-dev \
        libsctp-dev \
        ca-certificates git \
        wget curl \
    && rm -rf /var/lib/apt/lists/*

# Non-root user for the runtime container: same UID/GID as builder so the
# tree we COPY --from=builder keeps its ownership and the embedded absolute
# paths in .lock-ns3 / CMakeCache.txt stay valid.
# Ubuntu 24.04 images ship a default "ubuntu" user holding UID/GID 1000.
RUN (userdel --remove ubuntu 2>/dev/null || true) \
    && (groupdel ubuntu 2>/dev/null || true) \
    && groupadd --gid 1000 ntn \
    && useradd --uid 1000 --gid 1000 --create-home --shell /bin/bash ntn

USER ntn
WORKDIR /home/ntn

# Copy the built ns-3 tree in TWO layers so `docker push` is fast:
#  - Layer 1 (stable): the ~5 GB SNS3 satellite TLE corpus. It never changes, so
#    after the first upload the registry serves it from cache ("Layer already
#    exists") and it is NEVER re-pushed on a code change.
#  - Layer 2 (volatile, ~1.3 GB): the rest of the built tree (toolkit modules +
#    build output). Only this layer re-uploads when source changes.
# (Previously the whole tree was a single ~6.3 GB layer, so any edit re-pushed
#  all of it. Splitting drops incremental pushes from ~6.3 GB to ~1.3 GB.)
COPY --from=builder --chown=ntn:ntn /home/ntn/satellite-stable /home/ntn/ns-3-dev/contrib/satellite
COPY --from=builder --chown=ntn:ntn /home/ntn/ns-3-dev /home/ntn/ns-3-dev

# Install Python utilities (in-tree, editable).
RUN python3 -m venv /home/ntn/.venv \
    && /home/ntn/.venv/bin/pip install --no-cache-dir --upgrade pip wheel setuptools \
    && /home/ntn/.venv/bin/pip install --no-cache-dir \
        /home/ntn/ns-3-dev/contrib/ntn-constellation \
        /home/ntn/ns-3-dev/contrib/ntn-digital-twin \
    && /home/ntn/.venv/bin/pip install --no-cache-dir -e /home/ntn/ns-3-dev/contrib/ns3-ai-ntn/python_utils \
    && /home/ntn/.venv/bin/pip install --no-cache-dir numpy gymnasium matplotlib \
    && /home/ntn/.venv/bin/pip install --no-cache-dir protobuf==4.21.12 \
        -e /home/ntn/ns-3-dev/contrib/ns3-ai-ntn/model/gym-interface/py \
    && /home/ntn/.venv/bin/pip install --no-cache-dir torch --index-url https://download.pytorch.org/whl/cpu

ENV PATH="/home/ntn/.venv/bin:/home/ntn/ns-3-dev:${PATH}"
# ns-3's `./ns3 run` wrapper sets LD_LIBRARY_PATH for its child processes,
# but users invoking the built binaries directly (e.g. with `gdb` or
# `valgrind`, or scripting them from outside ns-3) need this on their
# environment. Setting it image-wide is cheap and removes a footgun.
ENV LD_LIBRARY_PATH="/home/ntn/ns-3-dev/build/lib"
ENV PYTHONUNBUFFERED=1
# ns3-ai Python side: ns3ai_utils, and the Gym bridge with its generated messages_pb2 and
# binding module, which sit beside the ns3ai_gym_env package (protobuf 4.21 matches protoc 3.21).
ENV PYTHONPATH="/home/ntn/ns-3-dev/contrib/ns3-ai-ntn/python_utils:/home/ntn/ns-3-dev/contrib/ns3-ai-ntn/model/gym-interface/py"

# Useful default workdir for users.
WORKDIR /home/ntn/ns-3-dev

# Smoke test (lightweight): ns-3 reports its version/profile, contrib modules
# are linked into libraries, and the Python utilities are importable.
# We intentionally don't run a full scenario here: scenario failures should
# surface in the user's `docker run`, not as an image-build failure (so users
# can still pull the image, drop into a shell, and debug).
#
# The Eigen gate is deliberate: without libeigen3-dev, contrib/nr silently
# compiles model/nr-mimo-matrices-no-eigen.cc, whose bodies are
# NS_FATAL_ERROR("MIMO channel normalization requires Eigen matrix library.").
# The image still builds and rank-1 scenarios still pass, so the breakage only
# surfaces later as an environment-only crash for a user driving MIMO rank >= 2.
# Fail the BUILD here instead of shipping that trap.
RUN ./ns3 show version \
    && ./ns3 show profile \
    && { ./ns3 show config | grep -q 'Eigen3 support.*ON' \
         || { echo 'FATAL: Eigen3 support is OFF - nr would ship the no-eigen MIMO stub'; exit 1; }; } \
    && ./ns3 show profile | grep -qi release \
    && test -e build/lib/libns3.49-ntn-cho.so \
    && test -e build/lib/libns3.49-oran-ntn.so \
    && test -e build/lib/libns3.49-thz-ntn.so \
    && test -e build/contrib/ntn-constellation/examples/ns3.49-ntn-constellation-walker-traffic \
    && test -e build/contrib/ntn-fapi/examples/ns3.49-ntn-fapi-leo-pass-slotloop \
    && test ! -e contrib/ntn-v2x/papers && test ! -e contrib/ntn-constellation/papers \
    && python3 -c "import ntn_constellation, ntn_digital_twin, ns3ai_utils, torch, gymnasium; print('Python utilities OK')"

# Ports:
#   8090: ntn-twin-api (FastAPI)
#   3000: Grafana (when observability stack is brought up)
EXPOSE 8090 3000

# Default: drop into a shell. Users can override with `docker run … cmd`.
CMD ["/bin/bash"]
