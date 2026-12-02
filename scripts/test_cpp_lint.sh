#!/bin/bash
# Runs Clang-Tidy, cpplint, and GTSAM's own checks on this branch's C++
# changes vs origin/develop.
test_cpp_lint() {
  set -o pipefail
  local header_diff
  header_diff=$(mktemp)
  trap 'rm -f "$header_diff"' RETURN

  git diff --merge-base origin/develop --no-ext-diff --no-color --unified=0 \
    --diff-filter=AMR -- ':(glob)**/*.cpp' \
    ':(exclude)gtsam/3rdparty' ':(exclude)wrap' ':(exclude)CppUnitLite' |
    clang-tidy-diff.py -p1 -path build-tidy -j 2 -quiet \
      -regex '.*\.cpp' -only-check-in-db -warnings-as-errors '*'
  local clang_tidy_status=$?

  git diff --merge-base origin/develop --no-ext-diff --no-color --unified=0 \
    --diff-filter=AMR -- ':(glob)**/*.cpp' ':(glob)**/*.h' ':(glob)**/*.hpp' \
    ':(exclude)gtsam/3rdparty' ':(exclude)wrap' ':(exclude)CppUnitLite' \
    > "$header_diff"
  python3 scripts/cpplint_diff.py < "$header_diff"
  local cpplint_status=$?
  python3 scripts/check_code_quality.py --diff < "$header_diff"
  local gtsam_status=$?

  [[ $clang_tidy_status == 0 && $cpplint_status == 0 && $gtsam_status == 0 ]]
}

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  test_cpp_lint "$@"
fi
