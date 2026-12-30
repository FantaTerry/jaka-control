#!/bin/bash
# 日常只构建机械臂。复用完整构建的锁、SDK 核验和编译选项。
set -euo pipefail
[[ $# == 0 ]] || { echo '用法：bash build.sh' >&2; exit 2; }
exec /bin/bash "$(dirname -- "$0")/build_jetson.sh" --core
