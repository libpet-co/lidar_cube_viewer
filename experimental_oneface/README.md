# 逐面实验入口

在 V03 工具目录下运行以下命令，传入待分析的 V03 六包结果目录。机器配置和六个 ROI 从该次报告恢复。

```bash
source /opt/ros/humble/setup.bash
OPENBLAS_NUM_THREADS=1 python3 try_oneface_weights.py /path/to/FLRT_V03_result_report_YYYYMMDD_HHMMSS_ffffff
```

默认从报告上一级目录读取六个原包。原包已迁移时可加 `--data /path/to/machine`，可用 `--output /path/to/results` 设置输出父目录。每次新建 `oneface_trial_<时间戳>`，需要 ROS 环境能解码原始点云的 `channel` 或 `ring` 字段。

初始三面须与报告中的面重新对上。每面至少两张身份票，严格多于最大竞争模式，且二维覆盖达到 8 cm 时获得正权重，其余面记为 0。求解器在加入安装先验前检查有效面能约束的安装自由度。前雷达锁定，左、右、顶合计需要 18 个独立约束方向。详见 `identity.json` 与 `geometry.json`。

每面的不确定度取三项可测数值的最大值：多种子锚点高度散布、相对初始选面的锚点高度差、逐通道剔除后重拟合的位移（mm）。权重为 `1 / (1 + (u / 10)²)`，随后整批统一缩放以恢复原逐面权重总和。通道前后半段残差统计在诊断中保留。

求解后从六个原包重新累计，复验引用求解时固定的逐面权重。检查 `validation.json` 的 `accepted`。通过时可读取 `suggested_extrinsics.yaml`；失败时查看 `reason` 和 `identity.json`、`face_votes.json`、`weights.json` 中的明细。单次通过不能证明跨采集安装重复性。

将同一安装的两个或更多独立采集的 `oneface_trial_*` 结果目录传给 `python3 check_repeat_calibration.py`。输出的 `comparison.json` 在 `results.oneface.local` 保存各批复验，在 `results.oneface.cross` 保存各方向的源权重复验。跨批完整通过并达到三项目标后，`qualified/` 保存通过验收的外参。
