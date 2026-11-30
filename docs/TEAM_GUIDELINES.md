# RoboVigor 视觉与算法组开发协作规范（2027 赛季）

> 本文档为战队视觉、导航与决策组的统一工程规范。所有队员在领取任务、编写代码、提交 PR 前必须阅读并严格遵守。

---

## 1. 仓库分布与目录权限边界（重点）

2027 赛季维护 **3 个独立主仓库**：
- `robovigor-2027-sentry`（哨兵：自瞄 + 双雷达导航 + 行为树决策，**当前主力**）
- `robovigor-2027-infantry`（步兵：直接复用哨兵 `rv_*` 通用包）
- `robovigor-2027-heavy`（重装：复用 `rv_*` 感知前端，后端预留残差 RL）

### `robovigor-2027-sentry` 目录权限分级表

| 权限级别 | 具体目录范围 | 规则要求 |
| :--- | :--- | :--- |
| **队员可自由开发** | `src/rv_camera/`、`src/rv_autoaim/`、`src/sentry_perception/`、`src/sentry_localization/`、`src/sentry_navigation/`、`src/sentry_decision/`、`src/sentry_sim/`、`sim/rm_aim_sim/`、`tools/` | 按认领任务开发，本地通过仿真或录像跑通后再提 PR，由队长上 Orin Nano 验证 |
| **谨慎修改（须先沟通）** | `src/rv_interfaces/`、`src/rv_serial/rv_serial/protocol.py`、`src/sentry_description/config/frames.yaml`、`assets/robot_cad/extrinsics_sheet.yaml` | 涉及跨模块与上下位机接口，修改前须先与队长及电控确认并在 PR 中说明 |
| **队长专属（严禁触碰）** | `docker/`、`scripts/host/`、`scripts/flight_recorder.sh`、`.github/`、`.gitignore` | **队员严禁修改**；PR 中夹带此类改动直接打回 |

> **新增依赖怎么办？**
> 严禁私改 `Dockerfile`！若需新装 Python 包或 ROS 2 包，请在 PR Description 中写明**包名、版本、目标容器 (`vision`/`nav`/`dev`) 与用途**，队长审核后统一更新镜像。

---

## 2. 标准开发工作流（从领任务到合入）

1. **在 Notion Work Log 认领任务**：写明负责人、目标仓库与分支名，避免多人改同一文件撞车。
2. **Fork 主仓库并关联 `upstream`**（首次操作）：
   ```bash
   git clone https://github.com/<你的用户名>/robovigor-2027-sentry.git
   cd robovigor-2027-sentry
   git remote add upstream https://github.com/<队长或战队组织>/robovigor-2027-sentry.git
   ```
3. **同步主干 + 切出独立新分支**（**严禁直接在 `main` 分支写代码！**）：
   ```bash
   git checkout main && git fetch upstream && git merge upstream/main && git push origin main
   git checkout -b feat/autoaim-pose-detector
   ```
   分支命名：`feat/<模块>-<简述>`、`fix/<模块>-<简述>`、`refactor/<模块>-<简述>`、`perf/<模块>-<简述>`。
4. **本地联调自测**（见第 4 节）后按规范写 Commit Message（`feat(模块):` / `fix(模块):` / `docs:`，严禁写 `update`、`111`）。
5. **发起 PR 并填全模板**：说明改了什么、为什么改、有无新增依赖、本地怎么测的，队长审核合入后拉上小电脑实车测试。

### PR 中的 AI 自动审查（CodeRabbit）使用说明
本仓库已接入 **CodeRabbit**，队员发起 PR 后会自动在评论区生成中文改动总结、流程图与逐行修改建议（审查规则见 `.coderabbit.yaml`）。队员请按以下流程配合操作：
1. **查看并处理建议**：逐条阅读 AI 留下的评论，合理的建议可直接点击评论下方的 **`Commit suggestion`** 一键采纳，或在本地修改后重新 `git push`；处理完毕后点击 **`Resolve conversation`**（规则要求所有评论解决后才能合入 `main`）。
2. **常用评论区指令**（在 PR 对话框中直接回复即可触发）：
   - `@coderabbitai review`：改完代码重新 push 后，让 AI 针对最新提交重新审一遍
   - `@coderabbitai summary`：重新生成最新的 PR 总结
   - `@coderabbitai resolve`：一键标记已解决的 AI 评论
   - `@coderabbitai help`：查看全部可用命令
3. **对某条意见有疑问**：可以直接在该条审查评论下方回复追问，AI 会结合代码上下文继续解释。
4. **最终合入**：AI 只负责初审和提建议，不会自动合并；待 CI 变绿且 AI 评论全部处理后，再通知队长最终 Review 与 Merge。

---

## 3. Pull Request（PR）硬性红线

1. **一件事一个分支、一个 PR**：单次改动尽量控制在 **500 行以内**，禁止无关改动混提。
2. **绝不触碰队长专属文件**：提 PR 前检查 `Files changed`。
3. **严禁提交垃圾与硬件绑定大文件**（CI 自动拦截报错）：
   - 编译与日志：`build/`、`install/`、`log/`、`__pycache__/`、`*.log`
   - 大文件与引擎：测试视频、`rosbag`、**TensorRT `.engine` 文件**、**`.pt` 训练权重**（仅允许精简 `.onnx`）。

---

## 4. 提 PR 前本地怎么验证？

- **通用要求**：在 `Dockerfile.dev` 内 `colcon build` 编译无报错；节点启动运行 10 秒以上不崩溃，`Ctrl+C` 能正常退出；代码里没有写死个人电脑绝对路径（如 `/home/zhangsan/...`）。
- **自瞄组**：用本地比赛录像 (`rv_camera` video 模式 + Web Monitor) 或接入 `sim/rm_aim_sim/` 对着 3D 小陀螺靶车跑通，确认无 `NaN`、丢目标时 `fire=0`、符号方向正确。
- **串口组**：用 `tools/virtual_serial/` (`socat` 虚拟串口) 测试打包/解包、断线重连和超时归零。
- **导航与决策组**：在 `Dockerfile.dev` 中启动 Gazebo `sentry_sim/sim_nav_decision.launch.py` 与 `mock_referee_panel.py`，确认 TF 树完整、路径绕开禁区、行为树各状态切换正常。

---

## 5. Jetson Orin Nano 小电脑使用红线

1. **宿主机零污染**：严禁在 Nano 宿主机直接 `pip/apt install` 业务包或私改系统脚本。
2. **严禁 `docker commit`** 生成野镜像。
3. **严禁留“幽灵代码”**：现场调车临时改的参数或代码，当天调试结束前必须提 PR 归档进主仓库。
4. **固定 `ROS_DOMAIN_ID`**：哨兵 `1`、步兵 `2`、重装 `3`，严禁私改防串台。
5. **管好磁盘与无线合规**：录包写进 `data/rosbags/` 及时清理；上检录台前确保 Wi-Fi/蓝牙处于禁用状态。
