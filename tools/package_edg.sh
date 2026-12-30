#!/bin/bash
# 仅限原工位。受检文件白名单 + 空的 data 目录，禁止递归打包现场记录。
set -euo pipefail
umask 077
cd -P -- "$(dirname -- "$0")/.."
[[ $# == 0 && -d build && ! -L build && -d data && ! -L data ]]
exec 9<.
flock -n 9 || { echo '工位已占用，拒绝打包' >&2; exit 1; }
for mark in data/.station.pending data/.track-owner data/.station.sock; do
    [[ ! -e "$mark" && ! -L "$mark" ]] || { echo '交还未确认，拒绝打包' >&2; exit 1; }
done
sha256sum --quiet -c tools/vendor.sha256 build/compiled_sources.sha256 build/tracking_sources.sha256
stage=$(mktemp -d build/edg.XXXXXXXX)
trap 'rm -rf -- "$stage"' EXIT
python3 -I -S -B tools/verify_package.py --list >"$stage/files"
tar --no-recursion -czf "$stage/package" data --verbatim-files-from -T "$stage/files"
python3 -I -S -B tools/verify_package.py "$stage/package"
mv -fT -- "$stage/package" build/robot130-edg.tar.gz
sha256sum build/robot130-edg.tar.gz
echo "已验证运行包，限原工位原路径部署。"
