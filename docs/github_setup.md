# 上传 GitHub

本地项目已经初始化 Git 并创建首次提交。本次没有创建 GitHub 仓库，也没有配置远端或推送。

1. 登录 GitHub，创建仓库，名称建议 `factr_teleop_uni`，选择所属账号及可见性。
2. 创建**空仓库**：不要勾选初始化 README、`.gitignore` 或许可证，本地已经有这些文件。
3. 在本机执行以下命令，把 `YOUR_ACCOUNT` 替换为你的账号或组织名：

```bash
cd ~/projects/factr_teleop_uni
git status
git remote add origin https://github.com/YOUR_ACCOUNT/factr_teleop_uni.git
git push -u origin main
```

HTTPS 推送需要已配置的凭据管理器或访问令牌，不能使用 GitHub 账号密码。如果已经配置 GitHub SSH，也可以将远端地址换成：

```bash
git remote add origin git@github.com:YOUR_ACCOUNT/factr_teleop_uni.git
git push -u origin main
```

HTTPS 和 SSH 两种 `remote add` 只执行其中一种。若 origin 已存在，先用 `git remote -v` 核实地址；确需调整时使用 `git remote set-url origin 新地址`。

天机 SDK 的头文件／动态库和 `config/local/` 原设备配置不会随推送上传。从其他电脑克隆后，需要自行安装 SDK 并提供设备配置。模型原始 BSD 授权材料的待核实项见根目录 THIRD_PARTY_NOTICES；可先使用私有仓库进行开发，但私有仓库并不替代第三方授权要求。
