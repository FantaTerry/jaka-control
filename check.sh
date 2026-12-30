#!/bin/bash
# 只做静态源码检查，不加载 SDK 或连接设备。
set -euo pipefail
cd -P -- "$(dirname -- "$0")"
umask 077
unset PYTHONPATH PYTHONOPTIMIZE JAKA_DEBUG JAKA_RECORD
export PYTHONDONTWRITEBYTECODE=1
cxx=${CXX:-c++}
args=(-Isrc -std=c++17 -O2 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror)
[[ $# == 0 ]] || { echo '用法：bash check.sh' >&2; exit 2; }
for script in *.sh tools/*.sh; do bash -n "$script"; done
python3 -I -S -B - *.py python/*.py skills/*.py tasks/*.py tools/*.py <<'PY'
from pathlib import Path
import sys
for name in sys.argv[1:]:
    compile(Path(name).read_bytes(), name, "exec")
PY
args+=(-fsyntax-only -isystem "$PWD/vendor/include" -pthread)
"$cxx" "${args[@]}" src/arm_api.cpp devices/gripper/pgi.cpp
args+=(-DTRACKING "-DSDK_FULL=\"$PWD/vendor/lib/libjakaAPI.so\"")
"$cxx" "${args[@]}" src/plan_check.cpp src/track_driver.cpp
"$cxx" "${args[@]}" -DENABLE_SERVO_OUTPUT src/track_driver.cpp
echo '核心源码检查通过。未运行设备程序。'
