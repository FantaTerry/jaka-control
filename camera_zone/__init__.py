"""节卡工位 CameraZone。

基于 XRToolKit/camera_zone 本地工作树，复用 CPU 版 MediaPipe 模型与 S5 显示资源。
相机位置变化须重标。随附地面区域为历史记录，外参旧结果未通过校验，已改作参考。
外部接口见 cameras.py。zone_rerun.py 只作独立可视化，不参与执行。
"""
