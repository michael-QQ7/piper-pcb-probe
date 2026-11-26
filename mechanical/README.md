# mechanical/ — PiPER X 末端執行器參數化 CAD

CadQuery（Python）參數化模型 → STEP（給 SolidWorks）/ STL / BOM / 第二階段候選碰撞模型，並附幾何驗證。
設計說明、官方依據、驗證結果與待確認清單見 [docs/END_EFFECTOR.md](../docs/END_EFFECTOR.md)；官方來源見 [vendor/agilex/SOURCES.md](vendor/agilex/SOURCES.md)。

與 ROS / Docker 無關，在宿主機的**專案內虛擬環境**執行，不動系統 Python。

## 安裝（一次）

Windows（PowerShell，於專案根目錄）：

```powershell
python -m venv mechanical\.venv
mechanical\.venv\Scripts\python.exe -m pip install -r mechanical\requirements.txt
```

macOS（zsh；未實測）：

```bash
python3 -m venv mechanical/.venv
mechanical/.venv/bin/pip install -r mechanical/requirements.txt
```

需要第一、二階段已取得的官方原始碼 `src/agx_arm_ros`（含子模組 `agx_arm_urdf`），驗證會讀其中的 PiPER X 網格。

## 使用

```powershell
mechanical\.venv\Scripts\python.exe mechanical\build.py       # 匯出到 mechanical\export\（約 10 s）
mechanical\.venv\Scripts\python.exe mechanical\validate.py    # 驗證，報告 log\mechanical\validate_*.json；FAIL → exit 1
python mechanical\fetch_vendor.py                              # （選用）下載官方手冊並核對 SHA-256
```

`build.py --variant flange|direct --no-preview` 可只建一版、略過預覽圖。改參數後依序跑 build → validate，
validate 會把 `export/` 內的 STEP 與當下重建的幾何比對，檔案過期會 FAIL。

## 目錄

```
mechanical/
├── params/piperx_interface.yaml   官方介面（J6 輸出端 / 殼體 / 官方法蘭），每項標 status 與來源
├── params/probe_tool_v01.yaml     自行設計參數（兩版底座、軸套、探針桿、針座、探針佔位、材料）
├── piper_ee/                      params / geom / interface / probe_tool / assembly / checks
├── build.py  validate.py  fetch_vendor.py
├── requirements.txt               版本鎖定（Windows x64 + Python 3.11.6 實測）
├── piper_ee/frames.py             URDF 獨立 FK、SDK 修正 DH 比對（J6 末端座標系）
├── piper_ee/drawings.py           帶尺寸示意圖（剖面取自 3D 模型）
├── export/                        匯出結果（納入 git）：reference/、flange/、direct/、drawings/
│                                  （reference/official_mesh_link6/ 為官方網格轉 link6 座標，git 忽略）
└── vendor/agilex/                 SOURCES.md（納入 git）；manuals/*.pdf（git 忽略）
```

## 規則

* 座標一律用 URDF `link6`（原點 = J6 輸出端安裝面中心，z 朝工具），單位 mm。
* 新增或修改官方介面尺寸時，必須寫 `status`（manual / mesh / code / pending）與 `source`；手冊與網格都沒有的值寫 `pending`、`value: null`，
  不可自行假設。
* 機型或探針專屬內容只放 `params/*.yaml`；第二階段的 `src/pcb_probe/config/` 不由本目錄自動修改。
