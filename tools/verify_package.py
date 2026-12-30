"""仅核对归档文件、内容和权限，不运行解包后的程序。"""
from pathlib import Path
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from chassis import dependency_manifest
from python.trajectory import RUNTIME_FILES, verify_build


def release_files():
    verify_build()
    for name in ("plan_check", "track_live", "track_shadow"):
        if not (ROOT / "build" / name).stat().st_mode & 0o100:
            raise ValueError(f"缺少可执行权限 {name}")
    dependencies = dependency_manifest()
    if dependencies != (ROOT / "build/chassis.sha256").read_bytes():
        raise ValueError("底盘依赖清单不符")
    files = (*RUNTIME_FILES, "build/tracking.sha256", "build/chassis.sha256", "activate.sh",
             "README.md", "docs/API.md", "docs/CONTROL.md", "examples/inputs/grasp.json",
             *(row.split("  ", 1)[1] for row in dependencies.decode("ascii").splitlines()))
    for name in files:
        path = ROOT / name
        if path.resolve() != path or not path.is_file():
            raise ValueError(f"发布文件异常 {name}")
    return files


def verify(archive, files):
    pending = set(files) | {"data"}
    with tarfile.open(archive, "r:gz") as package:
        for item in package:
            if item.name not in pending:
                raise ValueError(f"包中出现额外或重复项 {item.name}")
            pending.remove(item.name)
            if item.name == "data" and item.isdir():
                continue
            original = ROOT / item.name
            if not item.isfile() or item.size != original.stat().st_size or item.mode & 0o7000:
                raise ValueError(f"归档文件异常 {item.name}")
            if package.extractfile(item).read() != original.read_bytes() or item.mode != original.stat().st_mode & 0o777:
                raise ValueError(f"归档与构建不符 {item.name}")
    if pending:
        raise ValueError(f"缺少发布文件 {sorted(pending)}")
    print(f"PASS 归档核对 {len(files)} 个文件和空 data/，核心清单 {len(RUNTIME_FILES)} 项")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("用法 python3 -I -B tools/verify_package.py build/robot130-edg.tar.gz")
    if sys.argv[1] == "--list":
        print(*release_files(), sep="\n")
    else:
        verify(sys.argv[1], release_files())
