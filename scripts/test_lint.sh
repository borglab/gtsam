#!/bin/bash
# Runs quality (check_code_quality.py) and linting (Clang-Tidy, cpplint)
# against origin/develop, or an explicit base commit passed as $1.
test_lint() {
  set -o pipefail
  local diff_args=(--merge-base origin/develop)
  [[ -n "$1" ]] && diff_args=("$1")

  git diff "${diff_args[@]}" --no-ext-diff --no-color --unified=0 \
    --diff-filter=AMR -- ':(glob)**/*.cpp' \
    ':(exclude)gtsam/3rdparty' ':(exclude)wrap' ':(exclude)CppUnitLite' |
    clang-tidy-diff.py -p1 -path build-tidy -j 2 -quiet \
      -regex '.*\.cpp' -only-check-in-db -warnings-as-errors '*'
  local clang_tidy_status=$?

  local header_diff
  header_diff=$(mktemp)
  trap 'rm -f "$header_diff"' RETURN
  git diff "${diff_args[@]}" --no-ext-diff --no-color --unified=0 \
    --diff-filter=AMR -- ':(glob)**/*.cpp' ':(glob)**/*.h' ':(glob)**/*.hpp' \
    ':(exclude)gtsam/3rdparty' ':(exclude)wrap' ':(exclude)CppUnitLite' \
    > "$header_diff"

  python3 scripts/cpplint_diff.py --diff < "$header_diff"
  local cpplint_status=$?
  python3 scripts/check_code_quality.py --diff < "$header_diff"
  local quality_diff_status=$?
  python3 scripts/check_code_quality.py
  local quality_full_status=$?

  local passed=0
  local total=4
  [[ $clang_tidy_status == 0 ]] && passed=$((passed + 1))
  [[ $cpplint_status == 0 ]] && passed=$((passed + 1))
  [[ $quality_diff_status == 0 ]] && passed=$((passed + 1))
  [[ $quality_full_status == 0 ]] && passed=$((passed + 1))

  echo "Clang-Tidy: $([[ $clang_tidy_status == 0 ]] && echo PASS || echo FAIL)"
  echo "cpplint: $([[ $cpplint_status == 0 ]] && echo PASS || echo FAIL)"
  echo "GTSAM checks (diff): $([[ $quality_diff_status == 0 ]] && echo PASS || echo FAIL)"
  echo "GTSAM checks (full repo): $([[ $quality_full_status == 0 ]] && echo PASS || echo FAIL)"
  echo "$passed/$total checks passed"

  [[ $passed == $total ]]
}

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  test_lint "$@"
fi
