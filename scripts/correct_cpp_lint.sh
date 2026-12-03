#!/bin/bash
# Shows suggested fixes for violations on this branch's C++ changes vs
# origin/develop, for the subset of GTSAM rules that have one.
correct_cpp_lint() {
  set -o pipefail
  git diff --merge-base origin/develop --no-ext-diff --no-color --unified=0 \
    --diff-filter=AMR -- ':(glob)**/*.cpp' ':(glob)**/*.h' ':(glob)**/*.hpp' \
    ':(exclude)gtsam/3rdparty' ':(exclude)wrap' ':(exclude)CppUnitLite' |
    python3 scripts/check_code_quality.py --diff --suggest
}

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  correct_cpp_lint "$@"
fi
