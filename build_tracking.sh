#!/bin/bash
# Compile only. No SDK login and no device program invocation.
set -euo pipefail
umask 077
cd -P -- "$(dirname -- "$0")"
[[ $# == 0 || ( $# == 1 && ${1-} == --core ) ]] || { echo '用法：bash build_tracking.sh [--core]' >&2; exit 2; }
# 与常驻服务互斥。完整构建调用子脚本时继承同一打开实例。
if [[ ! /proc/$$/fd/9 -ef . ]]; then exec 9<.; fi
flock -n 9 || { echo '工位已占用，拒绝更新' >&2; exit 1; }
for mark in data/.station.pending data/.track-owner data/.station.sock; do
    [[ ! -e "$mark" && ! -L "$mark" ]] || { echo '交还未确认，拒绝更新' >&2; exit 1; }
done
[[ ! -L build && ! -L data && -d data && -f build/vendor.sha256 ]]
cmp -s <(grep -F '  vendor/lib/libjakaAPI.so' tools/vendor.sha256) build/vendor.sha256
sha256sum --quiet -c tools/vendor.sha256
python3 -B -m python.track_config --generate
# 两个原生目标都包含同一配置头。配置变化时先更新普通库，禁止把旧库写入新清单。
if ! sha256sum --quiet -c build/compiled_sources.sha256; then
    bash build_arm.sh
fi
sha256sum --quiet -c build/BIN_SHA256
# 可先在同一台主机的隔离目录构建，运行时只认正式部署路径和原厂库。
lib="$(python3 -B -c 'import arm; print(arm.SITE / "vendor/lib")')"
[[ -f build/libarm_api.so ]] || { echo "请先构建基础库 bash build_arm.sh" >&2; exit 1; }
stage=$(mktemp -d build/track.XXXXXX)
trap 'rm -rf -- "$stage"' EXIT
opts=(-Isrc -std=c++17 -O2 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror)
g++ "${opts[@]}" -MMD -MF "$stage/plan_check.d" -DTRACKING src/plan_check.cpp -o "$stage/plan_check"
nm -uC "$stage/plan_check" >"$stage/plan_check.imports"
if grep -q 'JAKAZuRobot::' "$stage/plan_check.imports"; then exit 1; fi
for bin in track_shadow track_live; do
    flags=(-DTRACKING)
    allow='~?JAKAZuRobot|login_in|login_out|get_[A-Za-z0-9_]+|is_[A-Za-z0-9_]+|kine_forward|kine_inverse|edg_init|edg_stat_details|edg_get_stat'
    if [[ $bin == track_live ]]; then
        flags+=(-DENABLE_SERVO_OUTPUT)
        allow+='|servo_move_enable|servo_move_use_none_filter|edg_servo_j'
    fi
    g++ "${opts[@]}" -MMD -MF "$stage/$bin.d" -pthread "${flags[@]}" -isystem "$PWD/vendor/include" "-DSDK_FULL=\"$lib/libjakaAPI.so\"" \
        src/track_driver.cpp -L"$PWD/vendor/lib" -Wl,--enable-new-dtags,-rpath,'$ORIGIN/../vendor/lib',-z,now,-z,defs \
        -ljakaAPI -ldl -o "$stage/$bin"
    readelf -d "$stage/$bin" | grep -F '(RUNPATH)' | grep -F '[$ORIGIN/../vendor/lib]'
    nm -uC "$stage/$bin" | grep -F 'JAKAZuRobot::' >"$stage/$bin.imports"
    if grep -Ev "JAKAZuRobot::($allow)\\(" "$stage/$bin.imports"; then exit 1; fi
    for name in login_in login_out edg_init edg_get_stat edg_stat_details; do
        grep -Fq "::$name(" "$stage/$bin.imports"
    done
done
for name in servo_move_enable servo_move_use_none_filter edg_servo_j; do
    grep -Fq "::$name(" "$stage/track_live.imports"
done
python3 -B -m python.track_config
# 编译器列出实际参与本次构建的非系统头和源码。只在开发副本保留，不要求运行包带源码。
{
    sha256sum build_tracking.sh tools/vendor.sha256
    awk '{for(i=1;i<=NF;i++) if ($i ~ /^src\//) print $i}' "$stage"/*.d | sort -u | xargs sha256sum
} >"$stage/tracking_sources.sha256"
for src in src/track_driver.cpp src/plan_check.cpp src/track_values.hpp; do
    grep -Fq "  $src" "$stage/tracking_sources.sha256"
done
mv "$stage"/{plan_check,track_shadow,track_live}{,.imports} "$stage/tracking_sources.sha256" build/
# 主入口、任务和执行端共同绑定本次构建；仅供开发的源文件另列。
files=$(python3 -B -c 'from python.trajectory import RUNTIME_FILES; print(*RUNTIME_FILES)')
sha256sum $files >"$stage/tracking.sha256"
mv "$stage/tracking.sha256" build/
python3 -B -c 'from python.trajectory import verify_build; verify_build()'
echo "机械臂控制库已构建。未运行模拟或连接设备。"
