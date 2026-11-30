# policy_mpc_client

Thor 侧 AUTONOMOUS 执行：ZMQ DEALER（`:5557` RTC）↔ 5090 策略机；`ActionBuffer` + `/control/trajectory`（`source=INFERENCE`）。  
读 `/skye/control_mode`，非 `AUTONOMOUS` 时不 apply、不抢 WBC 模式。

**不要**与 `pnc_gento_thor` 同时运行 `./run_wired.sh mpc`。

- 现场启动：[../../../../docs/Dagger/运控wbc_hitl.md](../../../../docs/Dagger/运控wbc_hitl.md)
- 设计：[../../../../docs/superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md](../../../../docs/superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md)
- 计划：[../../../../docs/superpowers/plans/2026-11-30-hitl-policy-mpc-client.md](../../../../docs/superpowers/plans/2026-11-30-hitl-policy-mpc-client.md)

```bash
ros2 launch policy_mpc_client policy_mpc_client.launch.py
# 或 scripts/run_policy_mpc_client.sh（不 spawn WBC）
```