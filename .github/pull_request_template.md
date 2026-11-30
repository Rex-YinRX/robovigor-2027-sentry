## 1. 关联任务
- Notion Work Log 链接：
- 目标兵种仓库：
  - [x] `robovigor-2027-sentry`（哨兵·双 Orin Nano）
  - [ ] 同步影响 `robovigor-2027-infantry`（步兵通用 `rv_*` 包）
  - [ ] 同步影响 `robovigor-2027-heavy`（重装通用 `rv_*` 包）
- 所属运行端：`[ ] Nano-A 自瞄板` / `[ ] Nano-B 导航决策板` / `[ ] PC 仿真与工具链`

## 2. 改动说明
<!-- 写清楚本次 PR 实现了什么功能 / 修复了什么问题 / 关键算法或状态机改动点 -->
- **改动背景与原因**：
- **核心改动文件与思路**：
- **是否涉及谨慎修改区（`rv_interfaces` / 外参 YAML / 0xA5 协议）**：`[ ] 否` / `[ ] 是（已与队长及电控确认）`

## 3. 新增依赖申报（无则填“无”）
<!-- 严禁自己修改 docker/ 下的 Dockerfile！如需要新包，请写明完整包名、版本、目标镜像（vision/nav/dev）和用途，队长审核后统一更新 Docker -->
- **Python (pip)**：无
- **ROS 2 / apt**：无
- **目标容器**：`[ ] vision` / `[ ] nav` / `[ ] dev`

## 4. 自测情况（必填红线）
- [ ] 在规定环境/Docker 下编译与导入通过（0 语法报错、0 `ModuleNotFoundError`）
- [ ] 已自查 `Files changed`，确认**未触碰** `docker/`、`scripts/host/`、`.github/`、`.gitignore` 等队长专属文件
- [ ] 已确认**未夹带** `build/`、`install/`、`log/`、`*.engine`、`*.pt`、`*.bag`、`*.log` 等禁止入库文件
- [ ] 节点正常启动运行 `>= 10s` 无崩溃，`Ctrl+C` 可干净退出，无本机硬编码绝对路径

### 自测方法与结果证据
<!-- 请贴上你的测试命令、单元测试输出、FPS/延迟统计、终端日志或 Web Monitor / RViz / Gazebo 截图 -->
```text
在此粘贴自测命令与运行输出...
```
