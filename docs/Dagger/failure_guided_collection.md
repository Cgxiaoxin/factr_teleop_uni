# Failure-guided DAgger 采集指引（数据团队）

本文档说明如何在 HITL DAgger 现场做 **有目标的失败样本补强**，不包含自动化脚本或代码实现。

## 背景

- 策略在 **AUTONOMOUS** 下持续推理；人工 **接管** 后策略仍推理但不执行轨迹（意图见 `/skye/policy_intention`）。
- **交还** 时 UI 根据 `/skye/handback_status` 提示关节偏差（软警告，不拦交还）。
- **意图弹簧**（在 FACTR 主臂上反映策略意图的力反馈）**暂未实现**，现场靠视觉与经验对齐，勿依赖力引导。

## 建议使用方式

1. **维护失败目录（Failure catalog）**  
   与算法/仿真约定类别：例如抓取滑移、碰撞近距、工具朝向错误、双手协调失败、长时漂移等。每条记录：  
   - 类别 ID / 简述  
   - 典型场景与相机视角  
   - 期望人工修正动作（简短）  
   - 优先级（P0/P1）

2. **定向采集（Directed collection）**  
   每轮 DAgger 只盯 1–2 个类别：  
   - 先让策略在 AUTONOMOUS 跑到该类失败先兆  
   - 操作员 **接管并进入遥操** 做安全修正并完成片段  
   - **交还** 前看 handback 提示，偏差过大可多等几秒或微调后再交还  
   - 录制 metadata 中标注 failure 类别（按你们 recorder 规范）

3. **单臂场景**  
   仅采一侧时，在 Operator UI 配置里设 `side: left` 或 `right`（见 [Operator_UI使用说明.md](../Operator_UI使用说明.md)），不要在 DAgger 面板里尝试关另一侧主臂。

4. **暂不做**  
   - 根据 failure 类别自动切换 playbook  
   - 意图弹簧力反馈  
   - 运行时 leader 单臂开关（DAgger 模式）

## 交接

算法侧提供/更新 failure 表 → 数据团队在会话前选定本轮类别 → 收工后核对各类样本量是否达标。