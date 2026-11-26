# GitHub 私有倉庫同步與 Claude Code Cloud 開發

本機（Windows 副本 `E:\电赛\piper_ws`、Mac `/Users/q/piper_ws`）與 Claude Code Cloud 之間以 GitHub **私有**倉庫
`piper-pcb-probe` 同步。倉庫只放自主開發內容；官方原始碼、虛擬環境、建置產物都由腳本恢復。

## 1. 入庫範圍（2026-11-26 盤點）

| 類別 | 路徑 | 處理 |
|---|---|---|
| 自主 ROS 2 套件 | `src/pcb_probe/`、`tests/sim/` | 入庫 |
| Docker / 腳本 | `compose.yaml`、`docker/`、`scripts/` | 入庫 |
| 探針 CAD、STEP / STL / 圖面 | `mechanical/`（`piper_ee/`、`params/`、`export/`） | 入庫（最大單檔 0.7 MB） |
| 文件 | `docs/`、`README.md`、`AGENTS.md`、`CLAUDE.md` | 入庫 |
| 官方 agx_arm_ros（含 agx_arm_urdf submodule） | `src/agx_arm_ros/`（339 MB） | 不入庫，`piper.repos` 釘選 `747d072…`，submodule `680fa92…` |
| AIRBOT 參考碼 | `third_party/`（93 MB） | 不入庫，`third_party.repos` 釘選 commit |
| 虛擬環境 | `mechanical/.venv/`（905 MB）、`.venv/` | 不入庫，`requirements.txt` 恢復 |
| 官方手冊 PDF | `mechanical/vendor/agilex/manuals/`（21 MB） | 不入庫，`mechanical/fetch_vendor.py` 重新下載並核對 SHA-256 |
| 建置產物 | `build/`、`install/`、`log/`、`__pycache__/` | 不入庫 |
| 遷移壓縮包 | `../cloud/`、`../cloud.zip`（562 MB，在專案目錄外） | 不入庫；`.gitignore` 另排除 `*.zip` / `*.7z` / `*.tar*` / `/cloud/` |

PiPER X 的客製化（TCP 偏移 0.110 m、探針工作站、場景、機型設定）全部在 `src/pcb_probe/`。
官方套件在 Windows 副本上顯示的「modified」經核對都只是檔案權限位與 CRLF，沒有內容差異。

檢查結果：
* Git 歷史 5 個 commit、109 個檔案、約 6 MB；最大 blob 0.7 MB，**沒有 ≥100 MiB 的檔案**，不需要 Git LFS，也不需要改寫歷史。
  日後若 STEP / 網格單檔超過 50 MB（GitHub 警告門檻），再對該副檔名啟用 `git lfs track`。
* 全部歷史掃描 API key / token / password / 私鑰樣式：無命中；工作區無 `.env`、`*.pem`、`*.key` 等檔案。
* `.gitattributes` 強制 `*.sh`、`*.py` 為 LF，避免 Windows 簽出後在 Linux 出現 `\r` 錯誤。
* Windows 副本設 `git config --local core.filemode false`（NTFS 無執行位）；倉庫內腳本仍記錄為 100755。

## 2. 建立私有倉庫並上傳（需使用者操作／授權）

```powershell
winget install --id GitHub.cli -e          # 尚未安裝 gh 時
gh auth login --hostname github.com --git-protocol https --web
gh repo create piper-pcb-probe --private --source . --remote origin --description "PiPER X PCB probe (ROS 2 / MoveIt 2 / CadQuery)"
gh repo view piper-pcb-probe --json visibility -q .visibility   # 必須輸出 PRIVATE，否則不要 push
git push -u origin main
```

接著在 claude.ai 的 Claude Code 設定連接 GitHub，安裝 Claude GitHub App 時選 *Only select repositories* → `piper-pcb-probe`。
之後在 Claude Desktop → Code → Cloud（Default 環境）選這個倉庫即可開工。

Mac 副本接上同一個遠端（Mac 目前落後 Windows 的機械設計 commit）：

```bash
cd /Users/q/piper_ws
git remote add origin https://github.com/<帳號>/piper-pcb-probe.git
git fetch origin && git status          # 確認本地沒有未提交修改
git merge --ff-only origin/main         # Mac 若有自己的新 commit，改用 git pull --rebase 或開 PR
```

## 3. 雲端環境恢復

`.claude/settings.json` 的 SessionStart hook 只在 `CLAUDE_CODE_REMOTE=true`（雲端）時執行
`scripts/cloud_setup.sh --lite`，本機不受影響。內容：

| 模式 | 做什麼 | 狀態（2026-11-26 雲端實測，Ubuntu 24.04 / x86_64 / Python 3.13） |
|---|---|---|
| `--lite`（hook 預設） | `/ws` 連結、`.venv`（numpy / pyyaml / pytest / vcstool）、依 `piper.repos` 取回官方碼、pcb_probe 單元測試 | **可用**。首次實測 vcstool 因 setuptools ≥ 81 移除 `pkg_resources` 而取不到官方碼，已改鎖 `setuptools<81`；官方碼 `747d072` / submodule `680fa92` 與釘選一致 |
| `--ros` | Ubuntu 22.04 用 apt 安裝 Humble；其他發行版用 RoboStack；然後 colcon build | **不可用**：雲端是 Ubuntu 24.04（非 jammy）、packages.ros.org 與 ROS apt 鏡像站被網路政策擋下；RoboStack 需下載 micromamba 執行檔，被本機權限分類器擋下 |
| `--mech` | `mechanical/.venv` + build + validate | 未實測 |
| `--third-party` | 取回 AIRBOT 參考碼（只閱讀） | 未實測 |
| `scripts/cloud_docker.sh`（新） | 啟動已安裝的 dockerd、拉 `moveit/moveit2:humble-release`、`--network none` 容器掛載倉庫、colcon build、`probe_test.sh` | **可用**：完整跑完 unit + P1–P7 + S1–S8 + T1–T9（見 PROGRESS.md 第三階段） |

雲端執行既有 `scripts/*.sh` 時：在 `cloud_docker.sh` 的容器內自動視為容器（`/.dockerenv`）；直接在雲端主機執行則先
`export PIPER_IN_CONTAINER=1`。雲端驗證屬於**虛擬驗證**（amd64、MoveIt 2.5.9 / moveit_msgs 2.2.1，比 Mac 容器略舊），
不等同 Mac 容器實測，更不等同真機；正式驗收仍以 Mac 容器 `./scripts/probe_test.sh` 為準。

雲端 Docker 注意事項（實測）：
* `docker run --network host` 會被權限分類器擋下；用 `--network none`（ROS 2 在容器內走 loopback，`ROS_LOCALHOST_ONLY=1`）。
* 映像版本：MoveIt 2.5.9、ros2_control 2.54.0、moveit_msgs 2.2.1（GetCartesianPath 沒有速度比例欄位 → pcb_probe 自動用 chunked 直線路徑；
  第一階段 T9 改為客戶端等比放慢）。缺 `topic_tools`、`warehouse_ros_sqlite`、`ros2controlcli`（官方 launch 實際未使用，不影響）。
* RViz 截圖：宿主機 `apt install xvfb imagemagick`、`Xvfb :99`，另建一個 `--network none` 容器只多掛 `/tmp/.X11-unix`（`DISPLAY=:99`），
  以 `import -window root -display :99` 擷取（docs/images/rviz_seq_*.jpg 即此方式產生）。
* KiCad 7.0.11 可由 Ubuntu archive `apt install kicad` 取得（`tools/kicad/make_demo_board.py` 需要 pcbnew）。

## 4. 雲端開發完成後同步回本地

雲端 session 會在自己的分支（例如 `claude/…`，或使用者指定的 `feature/…`）提交並 push，不直接動 `main`。

```bash
git fetch origin
git branch -r                                  # 找到雲端分支
git log --oneline main..origin/claude/<分支>    # 看有哪些 commit
git diff main...origin/claude/<分支> --stat
```

二選一合併：

* **建議：開 PR 審查後在 GitHub 合併**，本機再 `git switch main && git pull --ff-only`。
* 本機直接合併：`git switch main && git merge --no-ff origin/claude/<分支>`，驗證後 `git push origin main`。

合併後：
1. Mac：`git pull --ff-only` → `./scripts/build.sh && ./scripts/probe_test.sh`（雲端無法跑的完整虛擬驗收）。
2. 只改 `mechanical/`：本機 venv 跑 `build.py` → `validate.py`。
3. `piper.repos` 版本有變時跑 `./scripts/setup_sources.sh`。
4. 刪除已合併的遠端分支：`git push origin --delete claude/<分支>`。

規則：同一時間只讓一邊改核心設定（`compose.yaml`、`docker/Dockerfile`、`piper.repos`）；開工前先 `git pull`，
收工前 commit + push，避免 Windows / Mac / 雲端三方分歧。
