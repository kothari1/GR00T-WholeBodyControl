#!/usr/bin/env bash
# Build and run the route-(d) equivalence harness in a THROWAWAY container.
#
#   run_in_docker.sh <fixture.bin> <out.csv>      (paths on the host)
#
# --network none: the harness opens a DDS participant and a ZMQ socket, and
# neither may reach a running sim deploy or the robot. The container is removed
# on exit (--rm) and never touches another container. Image: the deploy image
# (`g1-deploy-dev:latest` unless $DEPLOY_IMAGE says otherwise).
set -euo pipefail
FIXTURE=$(realpath "$1"); OUT=$(realpath -m "$2")
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(git -C "$HERE" rev-parse --show-toplevel)  # GR00T-WholeBodyControl checkout
REL=${HERE#"$REPO"/}
IMAGE=${DEPLOY_IMAGE:-g1-deploy-dev:latest}
mkdir -p "$(dirname "$OUT")"
docker run --rm --name "w9-build-$$" --network none \
  -v "$REPO":/w9 -v "$FIXTURE":/io/fixture.bin:ro -v "$(dirname "$OUT")":/io/out \
  "$IMAGE" bash -lc "
    set -e
    source /opt/ros/humble/setup.bash
    export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    cmake -S /w9/$REL -B /tmp/build -DCMAKE_BUILD_TYPE=Release > /tmp/cmake.log || { cat /tmp/cmake.log; exit 1; }
    cmake --build /tmp/build -j8 2>&1 | tail -n 30
    /tmp/build/route_d_equivalence /io/fixture.bin /io/out/$(basename "$OUT")
  "
