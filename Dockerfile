# syntax=docker/dockerfile:1.7
# Programming_Project runtime: ROS 2 Humble + Autoware 1.9.0 (universe 0.52.0)
# + the six local autoware_carla_interface changes + CasADi/IPOPT NMPC.
#
# Build context is docker/ and the project scripts are a named context, so the
# 2.7 GB results/ tree is never sent to the daemon. Use compose or
# docker/scripts/build_image.sh; the plain CLI form is
#   docker buildx build -f Dockerfile --build-context project_scripts=scripts \
#     --target project -t programming-project/nmpc:local docker
#
# Targets
#   project        Autoware + project runtime. CARLA server comes from the
#                  `carla` compose service or a host CARLA mount.
#   project-carla  project + CARLA 0.9.16 package copied from CARLA_IMAGE at
#                  /opt/carla (needed when the comparison runner itself
#                  launches the server; +~19 GB).
#
# Verification state is tracked in docker/README.md. Nothing here changes
# the native ~/autoware, ~/carla or the checkout: the checkout is bind
# mounted at runtime and every container write path is a private mount.

ARG AUTOWARE_DEVEL_IMAGE=ghcr.io/autowarefoundation/autoware:universe-devel-humble-1.9.0@sha256:a852d894c44f5c8193aa3c345b4cfe38b501febe27e293b36c5906b1eb207bd4
ARG CARLA_IMAGE=carlasim/carla:0.9.16@sha256:aaf1df22702780ece072069e23d03c4879b002ae028c79744b09c4c7ddbae953

############################################################################
# Base: the official Autoware 1.9.0 Humble development image. Fail closed if
# its package versions are not the ones used by the native validation PC.
FROM ${AUTOWARE_DEVEL_IMAGE} AS autoware-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
USER root
ENV ROS_DISTRO=humble DEBIAN_FRONTEND=noninteractive
COPY autoware/expected_versions.txt autoware/verify_autoware_versions.sh /opt/project/docker/autoware/
RUN /opt/project/docker/autoware/verify_autoware_versions.sh /opt/project/docker/autoware/expected_versions.txt

############################################################################
# Pinned autoware_universe sources: carla interface (+ 6 local changes) and
# the two unchanged planner plugins the Main stack loads from an -O2 overlay.
FROM autoware-base AS universe-source
ARG AUTOWARE_UNIVERSE_URL=https://github.com/autowarefoundation/autoware_universe.git
ARG AUTOWARE_UNIVERSE_TAG=0.52.0
ARG AUTOWARE_UNIVERSE_COMMIT=6e477c645efec33f7909095eea684474e97f5e3d
RUN apt-get update && apt-get install -y --no-install-recommends git patch ca-certificates \
    && rm -rf /var/lib/apt/lists/*
COPY autoware/ /opt/project/docker/autoware/
RUN AUTOWARE_UNIVERSE_URL=${AUTOWARE_UNIVERSE_URL} AUTOWARE_UNIVERSE_TAG=${AUTOWARE_UNIVERSE_TAG} \
    AUTOWARE_UNIVERSE_COMMIT=${AUTOWARE_UNIVERSE_COMMIT} \
    /opt/project/docker/autoware/fetch_and_patch.sh /opt/autoware_src/src/universe/autoware_universe

############################################################################
# Patched autoware_carla_interface as a separate underlay overlay (copy
# install, so installed bytes are the verified patched bytes).
FROM autoware-base AS interface-overlay
COPY --from=universe-source /opt/autoware_src /opt/autoware_src
RUN source /opt/ros/humble/setup.bash && source /opt/autoware/setup.bash \
    && colcon --log-base /tmp/underlay_log build \
         --base-paths /opt/autoware_src/src/universe/autoware_universe/simulator/autoware_carla_interface \
         --build-base /tmp/underlay_build --install-base /opt/project_underlay/install \
         --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf /tmp/underlay_build /tmp/underlay_log

############################################################################
# Main planner overlay, built and C++-tested by the project's own script
# (unchanged plugins, -O2), exactly as on the native PC.
FROM autoware-base AS planner-overlay
COPY --from=universe-source /opt/autoware_src /opt/autoware_src
COPY --from=project_scripts main_mission_planner.py build_main_planner_overlay.py /opt/project_build/scripts/
RUN source /opt/ros/humble/setup.bash && source /opt/autoware/setup.bash \
    && test -d /opt/ros/humble/src/gtest_vendor/include \
    && cd /opt/project_build \
    && python3 scripts/build_main_planner_overlay.py --autoware-root /opt/autoware_src \
    && rm -rf /opt/project_build/build/main_planner_overlay/*/build

############################################################################
FROM autoware-base AS project
LABEL org.opencontainers.image.title="programming-project-nmpc" \
      org.opencontainers.image.description="CARLA 0.9.16 + Autoware 1.9.0 + Context-Adaptive NMPC runtime" \
      project.autoware.meta="1.9.0 (10718787ba6e28f038a0cb29ff99cc627b5abfd2)" \
      project.autoware.universe="0.52.0 (6e477c645efec33f7909095eea684474e97f5e3d)" \
      project.autoware.local_changes="docker/autoware/autoware_carla_interface_local.patch"

# Runtime tools; CARLA client/server libraries (Vulkan loader, OpenMP, SDL)
# as in the CARLA 0.9.16 package Dockerfile. Matplotlib/PyYAML/psutil come
# from apt with the same versions as the native PC.
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip python3-venv python3-matplotlib python3-yaml python3-psutil \
      libvulkan1 libomp5 libsdl2-2.0-0 xdg-user-dirs \
      iproute2 procps psmisc util-linux gosu \
    && rm -rf /var/lib/apt/lists/*
COPY requirements-system.txt requirements-nmpc-venv.txt /opt/project/docker/
RUN python3 -m pip install --no-cache-dir -r /opt/project/docker/requirements-system.txt \
    && python3 -m venv --system-site-packages /opt/nmpc-venv \
    && /opt/nmpc-venv/bin/python -m pip install --no-cache-dir -r /opt/project/docker/requirements-nmpc-venv.txt

COPY --from=universe-source /opt/autoware_src /opt/autoware_src
COPY --from=interface-overlay /opt/project_underlay/install /opt/project_underlay/install
COPY --from=planner-overlay /opt/project_build /opt/project_build
COPY autoware/ /opt/project/docker/autoware/
COPY scripts/ /opt/project/docker/scripts/
COPY entrypoint.sh /opt/project/docker/entrypoint.sh

# Native runners source "$HOME/autoware/install/setup.bash" and look for
# ~/autoware_data/maps/Town05 and $CARLA_ROOT (default ~/carla).
COPY --chown=aw:aw setup/autoware_setup.bash /home/aw/autoware/install/setup.bash
RUN mkdir -p /home/aw/autoware_data/maps /opt/carla \
    && ln -sfn /opt/carla /home/aw/carla \
    && chown -R aw:aw /home/aw/autoware /home/aw/autoware_data \
    && chmod +x /opt/project/docker/entrypoint.sh /opt/project/docker/scripts/*.sh

# Image-level self check (no checkout needed): underlay precedence, patched
# installed bytes, planner overlay manifest, pinned Python packages.
RUN source /opt/ros/humble/setup.bash && source /home/aw/autoware/install/setup.bash \
    && python3 /opt/project/docker/scripts/check_container.py --image-only

ENV HOME=/home/aw \
    CARLA_ROOT=/opt/carla \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTEST_ADDOPTS="-p no:cacheprovider" \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    ROS_DOMAIN_ID=42 \
    ROS_LOCALHOST_ONLY=0
ENTRYPOINT ["/opt/project/docker/entrypoint.sh"]
CMD ["sleep", "infinity"]

############################################################################
FROM ${CARLA_IMAGE} AS carla-dist

FROM project AS project-carla
ARG CARLA_IMAGE_ROOT=/workspace
COPY --from=carla-dist ${CARLA_IMAGE_ROOT}/ /opt/carla/
RUN test -x /opt/carla/CarlaUE4.sh \
    && test -x /opt/carla/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping \
    && grep -qx '0.9.16' /opt/carla/VERSION
