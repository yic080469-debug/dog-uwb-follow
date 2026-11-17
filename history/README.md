# 8771最终版之前的历史备份

当前最终版为`m20-uwb-humble:selectable-mode-20261117`，对应Git标签`final-8771-20261117`。此目录保存旧版本供查阅，部署时不应把历史文件覆盖到当前目录。

`8771-before-final-20261117/`保存从狗端历史目录及压缩源码包展开的源码、配置、测试和部署记录。Python缓存及运行日志不重复加入Git；完整备份文件仍保存在Release附件中。

私有Release标签：`8771-history-archive-20261117`。6个分卷附件以SHA-256内容对象去重存储原始2567个备份文件，包含5份完整Docker镜像tar。去重只改变存储方式，恢复后每个文件必须与原始SHA-256一致。分卷大小、顺序及哈希见`8771-history-assets.json`；原始路径及文件哈希见`8771-before-final-20261117/archive-manifest.json`。

将6个Release附件下载到同一目录，然后执行：

```sh
python history/restore_history.py --parts /path/to/downloads --output /path/to/new-history-directory
```

恢复程序只写本地历史文件，不加载镜像、不连接狗、不启动服务。基础镜像重复层被去重后，约4GB原始备份压缩为393870409字节。原始Docker镜像tar可以完整重建。

清理原则：必须先确认Git历史源码和私有Release附件均上传、逐文件或分卷哈希校验成功，才删除狗端列入清单的旧备份、历史构建目录和无容器使用的旧8771镜像标签。当前运行容器、最终版镜像、实际配置、持久模式选择、急停/停止状态、串口服务和运行日志保留。今后不再为8771在狗端新增备份；变更历史存入本私有仓库。
