# 8771 自动跟随恢复策略

当前版本把“服务开机启用”和“跟随故障锁定”分开：

- 掉头超时、后方对准超限、侧向搜索超时会停车，等待一次新的定位丢失/恢复和 3 秒冷却，再自动重新获取手环，不需要网页操作。
- 手动停止、急停、底盘模式被接管、底盘通信故障和日志/安全故障仍然持久锁定，需要人工重新允许。
- 当前设备上原有的 `test_rear_alignment_limit` 属于可恢复故障，部署时会清除该故障锁定；人工锁定不会清除。

备份：`/home/cat/uwb8771-releases/before-auto-recovery-20261115`。
回退脚本：`/home/cat/uwb8771-releases/before-auto-recovery-20261115/rollback_auto_recovery.py`。
