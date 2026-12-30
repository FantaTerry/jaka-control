#!/bin/bash
# 在已部署的 Jetson 工程中仅更新普通 SDK 库和链接报告。不创建机器人对象。
set -euo pipefail
umask 077
if [[ ${S5_CLEAN_ARM_BUILD:-} != 1 ]]; then
    exec /usr/bin/env -i HOME="$HOME" PATH=/usr/bin:/bin LC_ALL=C S5_CLEAN_ARM_BUILD=1 /bin/bash "$0" "$@"
fi
cd -P -- "$(dirname -- "$0")"
# 与常驻服务互斥。完整构建调用子脚本时继承同一打开实例。
if [[ ! /proc/$$/fd/9 -ef . ]]; then exec 9<.; fi
flock -n 9 || { echo '工位已占用，拒绝更新' >&2; exit 1; }
for mark in data/.station.pending data/.track-owner data/.station.sock; do
    [[ ! -e "$mark" && ! -L "$mark" ]] || { echo '交还未确认，拒绝更新' >&2; exit 1; }
done
die() { printf '基础库构建失败：%s\n' "$*" >&2; exit 1; }
[[ $# == 0 ]] || die '用法：bash build_arm.sh'
[[ $(uname -s) == Linux && $(uname -m) == aarch64 ]] && grep -qx 'VERSION_ID="22.04"' /etc/os-release \
    || die '需要 AArch64 Ubuntu 22.04'
for tool in g++ python3 sha256sum readelf nm cmp; do
    command -v "$tool" >/dev/null || die "缺少 $tool"
done
[[ -d build && ! -L build && -d data && ! -L data && -f build/vendor.sha256 && ! -L build/vendor.sha256 ]] \
    || die '请先运行 bash build.sh 构建机械臂'
case "$PWD" in
    *:*|*,*|*\"*|*\\*) die '工程路径不能含冒号、逗号、双引号或反斜杠' ;;
esac
lib="$PWD/vendor/lib"
stage=$(mktemp -d "$PWD/build/arm.XXXXXX")
trap 'rm -rf -- "$stage"' EXIT
export TMPDIR="$stage"

# 与完整构建共用一份 SDK 指纹，不重写现场清单。
cmp -s <(grep -F '  vendor/lib/libjakaAPI.so' tools/vendor.sha256) build/vendor.sha256 \
    || die 'SDK 清单与完整构建不一致'
sha256sum --quiet -c tools/vendor.sha256 || die 'SDK 文件校验失败'
readelf -h "$lib/libjakaAPI.so" | grep -E 'Machine:.*AArch64' >/dev/null || die 'SDK 架构不匹配'

so="$stage/libarm_api.so"
report="$stage/libarm_api.dynamic"
python3 -B -m python.track_config
g++ -Isrc -std=c++17 -O2 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror \
    -pthread -fPIC -shared -isystem "$PWD/vendor/include" src/arm_api.cpp devices/gripper/pgi.cpp \
    -L"$lib" -Wl,--enable-new-dtags,-rpath,'$ORIGIN/../vendor/lib',-z,now,-z,defs -ljakaAPI -o "$so"
# 只读 ELF 动态表与符号。不执行动态加载器或厂商初始化函数。
readelf -d "$so" >"$report"
grep -F '(RUNPATH)' "$report" | grep -F '[$ORIGIN/../vendor/lib]' >/dev/null || die 'RUNPATH 不匹配'
grep -F '(NEEDED)' "$report" | grep -F '[libjakaAPI.so]' >/dev/null || die '未链接节卡 SDK'
if grep -F '/opt/ros' "$report"; then die '混入 ROS 环境'; fi

# 审核普通双臂和 PGI 接口。不允许引入 EDG、伺服输出或 TIO 配置写入。
nm -DuC "$so" | grep -F 'JAKAZuRobot::' >"$stage/imports" || die '未发现 SDK 导入'
allow='~?JAKAZuRobot|login_in|login_out|get_[A-Za-z0-9_]+|is_in_servomove|kine_forward|kine_inverse'
allow+='|power_on|power_off|enable_robot|disable_robot|motion_abort|joint_move|set_torque_sensor_mode|send_tio_rs_command'
if grep -Ev "JAKAZuRobot::($allow)\(" "$stage/imports"; then die '基础库包含非预期 SDK 调用'; fi
for sym in login_in login_out power_on power_off enable_robot disable_robot get_sim_enable joint_move motion_abort get_rs485_signal_info send_tio_rs_command; do
    grep -Fq "::$sym(" "$stage/imports" || die "缺少 SDK 导入 $sym"
done
nm -D --defined-only --format=posix "$so" >"$stage/exports"
python3 -I -S -B - "$stage/exports" <<'PY'
from pathlib import Path
import sys
symbols = {line.split()[0] for line in Path(sys.argv[1]).read_text().splitlines()
           if line.startswith(("s5_", "pgi_"))}
expected = set("""s5_new s5_free s5_login s5_logout s5_version s5_status s5_joints s5_tcp
s5_frame s5_payload s5_sensor s5_sensor_on s5_wrench s5_fk s5_ik s5_power_on s5_enable
s5_disable s5_power_off s5_abort s5_idle s5_mode s5_step_v2 pgi_read pgi_feedback pgi_write_v2""".split())
if symbols != expected:
    raise SystemExit(f"基础库导出符号差异 {sorted(symbols ^ expected)}")
PY

# 临时文件和目标位于同一文件系统。通过全部检查后，最后以 rename 切换动态库。
mv -fT -- "$report" build/libarm_api.dynamic
mv -fT -- "$so" build/libarm_api.so
mv -fT -- "$stage/imports" build/libarm_api.imports
sha256sum src/arm_api.cpp src/policy.hpp src/track_values.hpp devices/gripper/pgi.cpp \
    build.sh build_jetson.sh build_arm.sh tools/vendor.sha256 >build/compiled_sources.sha256
sha256sum build/libarm_api.so >build/BIN_SHA256
echo '已更新 build/libarm_api.so 和 build/libarm_api.dynamic，未连接设备。'
