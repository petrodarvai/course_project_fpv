#!/usr/bin/env bash
# Unit tests with coverage. Inside the container:  bash scripts/run_tests.sh
# Output: results/tests/{pytest.txt, coverage.txt, junit.xml}
set -o pipefail
# ROS 2 environment for the tests of the ROS layer (skipped without it)
source /opt/ros/humble/setup.bash 2>/dev/null
source /opt/ardu_ws/install/setup.bash 2>/dev/null
cd "$(dirname "$0")/../src/fpv_coursework"
OUT=../../results/tests
mkdir -p "$OUT"
python3 -m pytest test -v -p no:cacheprovider \
  --cov=fpv_coursework --cov-config=.coveragerc --cov-report=term-missing \
  --junitxml="$OUT/junit.xml" 2>&1 | tee "$OUT/pytest.txt"
STATUS=${PIPESTATUS[0]}
python3 -m coverage report --omit='fpv_coursework/ros/*' > "$OUT/coverage_core.txt"
python3 -m coverage report > "$OUT/coverage_all.txt"
rm -f .coverage
echo "Coverage without ROS wrappers: $(grep TOTAL "$OUT/coverage_core.txt")"; echo "Coverage of all own code:     $(grep TOTAL "$OUT/coverage_all.txt")"
exit $STATUS
