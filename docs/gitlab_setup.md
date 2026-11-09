# 上传 GitLab

本地项目已经初始化 Git 并创建首次提交。本次没有创建 GitLab 仓库，也没有配置远端或推送。

1. 登录 GitLab，创建仓库，名称建议 `factr_teleop_uni`，选择所属用户或群组及可见性。
2. 创建**空项目**，不要初始化 README，本地已经有代码、许可证和 `.gitignore`。
3. 从 GitLab 项目页面复制仓库克隆地址。以下以 GitLab.com 为例，将 `YOUR_NAMESPACE` 替换为用户或群组路径（可以包含子群组）；自建 GitLab 请使用其实际克隆地址：

```bash
cd ~/projects/factr_teleop_uni
git status
git remote add origin https://gitlab.com/YOUR_NAMESPACE/factr_teleop_uni.git
git push -u origin main
```

HTTPS 身份验证按你的 GitLab 实例配置进行；使用访问令牌时，需要仓库写入权限，不要把令牌写入仓库地址或项目文件。如果已经配置 SSH 密钥，也可以使用 SSH 克隆地址：

```bash
git remote add origin git@gitlab.com:YOUR_NAMESPACE/factr_teleop_uni.git
git push -u origin main
```

HTTPS 和 SSH 两种 `remote add` 只执行其中一种。若 origin 已存在，先用 `git remote -v` 核实地址；确需调整时使用 `git remote set-url origin 新地址`。

天机 SDK 的头文件／动态库不会随推送上传，从其他电脑克隆后需要自行安装 SDK。Device A/B 的串口与控制配置随 Git 维护；使用其他实物或更换 USB 转串口适配器时，需要更新对应配置。模型原始 BSD 授权材料的待核实项见根目录 THIRD_PARTY_NOTICES；可先使用私有仓库进行开发，但私有仓库并不替代第三方授权要求。
