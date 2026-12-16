#!/bin/bash
# Headless SERPENT demo:
#   1. gtest suites of eigen_ext, eigen_ros, pointcloud_tools and serpent (the serpent suite checks the C++
#      point-to-point / point-to-plane ICP covariance derivatives against the MATLAB symbolic results of
#      degeneracy_analysis/, plus the GTSAM graph manager / iSAM2 optimisation)
#   2. synthetic room/corridor ICP covariance demo (docker/serpent_covariance_demo)
# Prints "[demo] RESULT: PASS" only if everything passes.
set -u
OUT_DIR="${DEMO_OUTPUT_DIR:-$(mktemp -d)}"
mkdir -p "${OUT_DIR}"
status=0

run_tests() {
    local bin="$1"
    local name
    name="$(basename "${bin}")"
    echo "[demo] running ${name}"
    if "${bin}" --gtest_output="xml:${OUT_DIR}/${name}.xml" > "${OUT_DIR}/${name}.log" 2>&1; then
        echo "[demo]   ${name}: $(grep -E '^\[  PASSED  \]' "${OUT_DIR}/${name}.log")"
    else
        echo "[demo]   ${name}: FAILED"
        grep -E '^\[  (FAILED|PASSED)  \]' "${OUT_DIR}/${name}.log"
        status=1
    fi
}

for bin in /catkin_ws/devel/lib/eigen_ext/test_eigen_ext \
           /catkin_ws/devel/lib/eigen_ros/test_* \
           /catkin_ws/devel/lib/pointcloud_tools/test_pointcloud_tools \
           /catkin_ws/devel/lib/serpent/test_serpent; do
    if [ -x "${bin}" ]; then
        run_tests "${bin}"
    else
        echo "[demo] missing test binary ${bin}"
        status=1
    fi
done

echo "[demo] serpent covariance-model tests:"
grep -E '^\[ +(OK|FAILED) +\] point_to_(point|plane)' "${OUT_DIR}/test_serpent.log"

/catkin_ws/devel/lib/serpent_covariance_demo/covariance_demo | tee "${OUT_DIR}/covariance_demo.log"
if ! grep -q '^\[demo\] RESULT: PASS' "${OUT_DIR}/covariance_demo.log"; then
    status=1
fi

echo "[demo] logs in ${OUT_DIR}"
if [ "${status}" -eq 0 ]; then
    echo "[demo] RESULT: PASS (unit tests + covariance demo)"
else
    echo "[demo] RESULT: FAIL"
fi
exit "${status}"
