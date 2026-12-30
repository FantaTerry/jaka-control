#!/bin/bash
# 仅构建并核验文件，不打开控制柜。必须从源代码重新构建，不能搬用其他路径的 build 目录。
set -euo pipefail
umask 077
if [[ ${S5_CLEAN_BUILD:-} != 1 ]]; then
    exec /usr/bin/env -i HOME="$HOME" PATH=/usr/bin:/bin LC_ALL=C S5_CLEAN_BUILD=1 /bin/bash "$0" "$@"
fi
cd -P -- "$(dirname -- "$0")"
# 与常驻服务互斥。完整构建调用子脚本时继承同一打开实例。
if [[ ! /proc/$$/fd/9 -ef . ]]; then exec 9<.; fi
flock -n 9 || { echo '工位已占用，拒绝更新' >&2; exit 1; }
for mark in data/.station.pending data/.track-owner data/.station.sock; do
    [[ ! -e "$mark" && ! -L "$mark" ]] || { echo '交还未确认，拒绝更新' >&2; exit 1; }
done
die() { printf '构建失败：%s\n' "$*" >&2; exit 1; }
trap 'printf "构建失败，第 %s 行。请查看上方报错。\n" "$LINENO" >&2' ERR
[[ $# == 0 || ( $# == 1 && ${1-} == --core ) ]] || die '用法：bash build_jetson.sh [--core]'
[[ $(uname -s) == Linux ]] || die '请在 Jetson 或 Linux 电脑上构建'
for tool in g++ python3 sha256sum readelf nm cmp; do
    command -v "$tool" >/dev/null || die "缺少 $tool。Ubuntu 建议安装 build-essential python3 binutils"
done
python3 -c 'import sys; sys.exit(sys.version_info[:2] != (3,10))' || die '需要原 Jetson 的 /usr/bin/python3.10'
[[ ! -L build && ! -L data ]] || die 'build 和 data 不得是符号链接'
[[ -f src/arm_api.cpp && -f devices/gripper/pgi.cpp ]] || die '双臂或夹爪源文件缺失'
# 只使用本工程的输出目录。与普通 Python 入口和 EDG 共用 data 的目录锁。
site_root=$(sed -n 's/^constexpr char root\[\]="\([^"]*\)";.*/\1/p' src/site.hpp)
[[ -n "$site_root" ]] || die '未找到现场路径'
python3 -B -c 'import arm,sys; sys.exit(str(arm.SITE) != sys.argv[1])' "$site_root" \
    || die 'Python 与 EDG 的部署路径不一致'
if [[ "$PWD" != "$site_root" || $(hostname) != helios-desktop ]]; then
    echo "提示：实机控制要求使用 helios-desktop 的 $site_root，移位后请重新编译。"
fi
[[ ! -e build/execute && ! -e build/observe ]] || die '已有旧版设备程序，请在干净副本构建'
mkdir -p build data
sha256sum --quiet -c tools/vendor.sha256 || die '随包的节卡 SDK 不完整或不匹配'
# 开发头文件只在编译时校验。可移交的清单只列实际随包的动态库。
grep -F '  vendor/lib/libjakaAPI.so' tools/vendor.sha256 >build/vendor.sha256
python3 -B -m python.track_config --generate
bash build_arm.sh
if [[ ${1-} == --core ]]; then
    exec /bin/bash build_tracking.sh --core
fi

# 核对两个固定 wheel 并仅解到本项目。静态核验全部解包文件，不导入 SDK。
python3 -B - <<'PY'
import hashlib
from pathlib import Path
from zipfile import ZipFile
from chassis import dependency_manifest

dest = Path("build/chassis_site")
if dest.is_symlink():
    raise SystemExit("底盘依赖目录不能是符号链接")
wheels = {path: digest for digest, path in
          (line.split("  ", 1) for line in Path("SHA256SUMS").read_text().splitlines())
          if path.startswith("devices/chassis/") and path.endswith(".whl")}
if len(wheels) != 2:
    raise SystemExit("项目清单中缺少底盘 wheel")
for name, digest in wheels.items():
    wheel = Path(name)
    if wheel.is_symlink() or hashlib.sha256(wheel.read_bytes()).hexdigest() != digest:
        raise SystemExit(f"底盘 wheel 指纹不符 {name}")
    with ZipFile(wheel) as archive:
        for member in archive.namelist():
            target = dest / member
            if target.resolve() != target.absolute() or not target.resolve().is_relative_to(dest.resolve()):
                raise SystemExit(f"底盘依赖路径异常 {member}")
        archive.extractall(dest)
Path("build/chassis.sha256").write_bytes(dependency_manifest())
PY
echo '基础库和底盘依赖已就绪。继续执行 bash build_tracking.sh。未加载厂商库，未连接设备。'
