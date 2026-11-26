# CLAUDE.md

Claude Code 的專案指引。完整規則、環境與命令見 AGENTS.md（下方引用），進度見 docs/PROGRESS.md。

@AGENTS.md

## Claude Code 補充

* 宿主機是 macOS（zsh，BSD 工具）：`sed -i ''`、沒有 `timeout` 指令；ROS 相關命令一律在容器內執行
  （`docker compose exec -T ros bash -lc '…'` 或直接呼叫 `./scripts/*.sh`，會自動轉進容器）。
* 長時間命令（鏡像建置、colcon build、演示）用背景執行；演示用 `./scripts/sim.sh --detach`，結束務必 `--stop`。
* 需要看 RViz 畫面時，用瀏覽器開 `http://localhost:6080/vnc.html?autoconnect=1&resize=remote`。
  要存高解析度截圖可在容器內用 PIL：`python3 -c "from PIL import ImageGrab; ImageGrab.grab(xdisplay=':1').save('/ws/log/x.png')"`。
* 第二階段（PCB 探針）入口：`./scripts/probe_demo.sh`、`./scripts/probe_test.sh`，設計見 `docs/PCB_PROBE.md`。
* 第三階段（KiCad 多焊盤序列）入口：`./scripts/sequence_demo.sh [--mode sim]`，驗收併入 `./scripts/probe_test.sh`（S1–S8），
  設計見 `docs/KICAD_SEQUENCE.md`。不需 ROS 的工具：`python3 -m pcb_probe.kicad_cli | calibration_cli | reach_cli`（`PYTHONPATH=src/pcb_probe`）。
* 雲端（Claude Code Cloud）跑 ROS 驗收：`bash scripts/cloud_docker.sh up && bash scripts/cloud_docker.sh build && bash scripts/cloud_docker.sh test`
  （MoveIt 2 映像、`--network none` 容器；`docker run --network host` 會被權限分類器擋下）。
* 末端執行器機械設計：`mechanical/`（CadQuery，宿主機 venv，不經容器），`build.py` → `validate.py`，設計見 `docs/END_EFFECTOR.md`。
  專案也可能在 Windows 副本上開發（Git Bash / PowerShell、無 Docker）；那時只能做 `mechanical/`，ROS 測試要回 Mac 容器跑。
* 回報格式：已完成內容、修改的檔案、實際執行的測試及結果、尚未驗證的功能、已知問題、下一階段建議。
