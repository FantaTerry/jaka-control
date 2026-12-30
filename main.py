"""工位命令行。无参数只显示帮助。"""
import subprocess
import sys

from python.runlog import get_logger
from python.safety import report_failure


def main(argv=None):
    from python.runtime import cli
    return cli(sys.argv[1:] if argv is None else argv)


if __name__ == "__main__":
    try:
        code = main()
        if isinstance(code, int):
            sys.exit(code)
    except KeyboardInterrupt:
        get_logger("main").warning("已中断。涉及实机时请现场核实停稳和控制权。")
        sys.exit(130)
    except (OSError, RuntimeError, ValueError, ImportError, EOFError, subprocess.CalledProcessError) as exc:
        report_failure(get_logger("main"), exc)
        sys.exit(1)
