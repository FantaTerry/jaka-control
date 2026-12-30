#!/bin/bash
# Compile and audit two feedback-only observers. Neither binary is executed.
set -euo pipefail
umask 077
cd -P -- "$(dirname -- "$0")"
# 与常驻服务互斥。完整构建调用子脚本时继承同一打开实例。
if [[ ! /proc/$$/fd/9 -ef . ]]; then exec 9<.; fi
flock -n 9 || { echo '工位已占用，拒绝更新' >&2; exit 1; }
for mark in data/.station.pending data/.track-owner data/.station.sock; do
    [[ ! -e "$mark" && ! -L "$mark" ]] || { echo '交还未确认，拒绝更新' >&2; exit 1; }
done
[[ ! -L build && ! -L data && -d data && -f build/vendor.sha256 ]]
cmp -s <(grep -F '  vendor/lib/libjakaAPI.so' tools/vendor.sha256) build/vendor.sha256
sha256sum --quiet -c tools/vendor.sha256
lib="$(python3 -B -c 'import arm; print(arm.SITE / "vendor/lib")')"
stage=$(mktemp -d build/feedback.XXXXXX)
for bin in feedback edg_probe; do
    extra=()
    if [[ "$bin" == edg_probe ]]; then extra+=(-DEDG_PROBE); fi
    g++ -Isrc -std=c++17 -O2 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror \
        -pthread -DFEEDBACK_ONLY "${extra[@]}" -isystem "$PWD/vendor/include" "-DSDK_FULL=\"$lib/libjakaAPI.so\"" \
        src/field.cpp -L"$PWD/vendor/lib" -Wl,--enable-new-dtags,-rpath,'$ORIGIN/../vendor/lib',-z,now,-z,defs \
        -ljakaAPI -o "$stage/$bin"
    readelf -d "$stage/$bin" | grep -F '(RUNPATH)' | grep -F '[$ORIGIN/../vendor/lib]'
    nm -uC "$stage/$bin" | grep -F 'JAKAZuRobot::' >"$stage/$bin.imports"
    # Allow only construction, login, status, local kinematics and EDG data acquisition.
    if grep -Ev 'JAKAZuRobot::(~?JAKAZuRobot|login_in|login_out|get_[A-Za-z0-9_]+|is_[A-Za-z0-9_]+|kine_forward|kine_inverse|edg_init|edg_stat_details|edg_get_stat)\(' "$stage/$bin.imports"; then
        echo "观测程序含非预期 SDK 接口" >&2
        exit 1
    fi
    for name in login_in login_out edg_init edg_get_stat edg_stat_details; do
        grep -Fq "::$name(" "$stage/$bin.imports"
    done
    mv "$stage/$bin" "$stage/$bin.imports" build/
done
sha256sum build/feedback vendor/lib/libjakaAPI.so >"$stage/feedback.sha256"
sha256sum build/edg_probe build/edg_probe.imports vendor/lib/libjakaAPI.so src/* python/edg_link.py python/jaka_edg.py python/edg_probe.py python/runlog.py python/safety.py build_feedback.sh >"$stage/edg_probe.sha256"
mv "$stage/feedback.sha256" "$stage/edg_probe.sha256" build/
rmdir "$stage"
echo "feedback 和 edg_probe 已编译并审查导入。未运行设备程序。"
