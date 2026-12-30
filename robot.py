"""工位控制库的公开入口。导入和构造任务均不连接设备。"""
from python.runtime import Robot, Job, JobError

def check(group="core", *, zone=None):
    """默认只读检查系统和双臂，导入不检查设备。"""
    return Robot().check(group, zone=zone)


__all__ = ("check", "Robot", "Job", "JobError")
