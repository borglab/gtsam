#!/bin/bash
# Shows cpplint's own findings, plus suggested fixes for the subset of
# GTSAM rules that have one, on this branch's C++ changes vs origin/develop.
correct_cpp_lint() {
  set -o pipefail
  local header_diff
  header_diff=$(mktemp)
  trap 'rm -f "$header_diff"' RETURN
  git diff --merge-base origin/develop --no-ext-diff --no-color --unified=0 \
    --diff-filter=AMR -- ':(glob)**/*.cpp' ':(glob)**/*.h' ':(glob)**/*.hpp' \
    ':(exclude)gtsam/3rdparty' ':(exclude)wrap' ':(exclude)CppUnitLite' \
    > "$header_diff"

  python3 scripts/cpplint_diff.py --diff < "$header_diff"
  local cpplint_status=$?
  python3 scripts/check_code_quality.py --diff --suggest < "$header_diff"
  local gtsam_status=$?

  [[ $cpplint_status == 0 && $gtsam_status == 0 ]]
}

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  correct_cpp_lint "$@"
fi
