#!/usr/bin/env bash
# One-time per PC: create the gitignored operator_ui.local.yaml holding the
# Thor / Orin sudo passwords used for clock sync. Re-run to change them.
#
# Usage (repo root):
#   ./docs/script/init_operator_ui_local.sh
# Enter on a prompt keeps the current value (empty on first run).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
CONFIG_DIR="${FACTR_UI_CONFIG_DIR:-${REPO_ROOT}/ros2_ws/src/factr_operator_ui/config}"
TARGET="${CONFIG_DIR}/operator_ui.local.yaml"

echo "== 初始化 ${TARGET}"
echo "   （已 gitignore，不会提交；回车保持当前值）"

read -rsp "Thor sudo 密码 (user@6.6.7.101): " THOR_PW; echo
read -rsp "Orin sudo 密码 (nvidia@6.6.7.100): " ORIN_PW; echo

THOR_PW="${THOR_PW}" ORIN_PW="${ORIN_PW}" python3 - "${TARGET}" <<'PY'
import os
import sys

import yaml

path = sys.argv[1]
data = {}
if os.path.isfile(path):
    with open(path, encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
passwords = data.setdefault("sudo_passwords", {})
for profile, env in (("thor", "THOR_PW"), ("orin", "ORIN_PW")):
    value = os.environ.get(env, "")
    if value:
        passwords[profile] = value
    passwords.setdefault(profile, "")

fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
with os.fdopen(fd, "w", encoding="utf-8") as fh:
    fh.write("# 本机覆盖配置（gitignore）。由 docs/script/init_operator_ui_local.sh 生成。\n")
    yaml.safe_dump(data, fh, allow_unicode=True, sort_keys=False)
os.chmod(path, 0o600)
for profile in ("thor", "orin"):
    state = "已配置" if passwords.get(profile) else "未配置"
    print(f"   {profile}: {state}")
PY

echo "== 完成。启动会话时「运控基座」日志会显示 [clock-sync] sudo OK / 密码错误"
