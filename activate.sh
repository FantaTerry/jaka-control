#!/bin/bash
# 在 Bash 中 source 本文件。只提升当前 shell 的软额度，不改变硬上限、调度策略或系统配置。
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    echo '请在当前 Bash 中执行 source ./activate.sh' >&2
    exit 2
fi

_jaka_activate_project() {
    local root needed soft hard
    root=$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || return 1
    if [[ ${VIRTUAL_ENV:-} != "$root/.venv" ]]; then
        source "$root/.venv/bin/activate" || return 1
    fi
    needed=$(cd "$root" && "$root/.venv/bin/python3" -B -c 'from python.track_config import cfg; print(cfg.rt_priority)') || return 1
    [[ $needed =~ ^[0-9]+$ ]] || return 1
    soft=$(ulimit -Sr) || return 1
    hard=$(ulimit -Hr) || return 1
    if [[ $soft != unlimited ]] && (( soft < needed )); then
        if [[ $hard == unlimited ]] || (( hard >= needed )); then
            ulimit -Sr "$needed" || return 1
        else
            printf 'EDG 实时额度不足，当前软/硬上限 %s/%s，需要 %s。请用新 SSH 登录或重启 VSCode 远程服务。可运行 python3 -B main.py rt 核对。\n' "$soft" "$hard" "$needed" >&2
            return 1
        fi
    fi
}
if _jaka_activate_project; then
    unset -f _jaka_activate_project
else
    unset -f _jaka_activate_project
    return 1
fi
