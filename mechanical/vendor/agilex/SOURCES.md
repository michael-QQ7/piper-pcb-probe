# AgileX 官方來源紀錄

取得日期：2026-11-26。PDF 本身不納入 git（`.gitignore`），用 `python mechanical/fetch_vendor.py` 重新下載並核對 SHA-256。

## 1. 手冊

| 本機檔名（`manuals/`） | 官方頁面 | 直接下載網址 | 大小 | SHA-256 |
|---|---|---|---|---|
| `piper_x_user_manual_cn.pdf`（PIPER X 用户手册(CN)，59 頁，PDF 修改日 2026-07-20） | 松灵官网「文档下载 → 机械臂系列 → PIPER-X」<https://www.agilex.ai/more/69a7a6bd0a52fd338d02ab37> | <https://www.agilex.ai/raw/product-documents/1784541480096-696544415.pdf> | 9,077,586 | `aad4f329aae6cd7fdb4bae297fb3b48614c177825b53570e8378b06ad10a8cbf` |
| `piper_x_user_manual_en.pdf`（PIPER X USER MANUAL，56 頁，2026-10-13） | AgileX Global 產品頁 <https://global.agilex.ai/products/piper-x-6-dof-robotic-arm-spherical-wrist> 的「Download Full Specs → Download Manually」，與 Document Center <https://global.agilex.ai/pages/agilex-robotics-document-center> 同一連結 | <https://cdn.shopify.com/s/files/1/0551/0630/6141/files/PIPER_X_USER_MANUAL.pdf?v=1791861496> | 5,144,753 | `2abd961fd391a89cb8f06269ff86912eca4ef71af1139c84016ab1564bee9886` |
| `piper_user_manual_cn.pdf`（PIPER 机械臂用户手册，標準版，41 頁） | 同上松灵官网下载中心「PIPER标准版」 | <https://www.agilex.ai/raw/product-documents/1784301279535-192488761.pdf> | 6,986,724 | `d8658aa5b95f7021f60303ff3cf59af78e63dbdc39ce0c0998ecd0424ad4bdc8` |

下載時沒有填任何表單；Global 站的「Subscribe & Download」表單未使用，只用頁面上的「Download Manually」公開連結。

### 1.1 用到的頁面與圖面（以中文版頁碼為準）

| 代號 | 頁 | 頁面標題 | 實際內容 | 用到的資訊 |
|---|---|---|---|---|
| MX5 | 5 | 2.2 整機參數 | 規格表 | 負載 1.5 kg；J6 ±165°；底座 70×70 M5×4 |
| MX17 | 17–18 | 2.4.2 末端工具安装说明 | 文字 + 爆炸圖 | 限位螺栓 M3×4（頭徑 4.5）裝在 J6 電機左上角；法蘭用 6 顆 M3×8 內六角沉頭鎖上；夾爪／示教器用 M3×14 內六角沉頭 |
| MX55 | 55 | 8.4 法兰尺寸 | **J6 末端安裝面**（輸出端 + 殼體端面） | 殼體 R28.5、PCD50 6×M3↓5、PCD50 2×Ø3 +0.01/+0.03 ↓3.5；輸出端 PCD27 6×M3↓5、PCD24.25 3×Ø4 銷孔↓3；相對角 11.87°、3.13°、30° |
| MX56 | 56 | 8.5 夹爪尺寸图 | **官方法蘭圖**（與 PiPER 標準版手冊第 36 頁「8.6 法兰尺寸」為同一張圖，圖片 MD5 相同） | Ø57×10.5、Ø40 +0.02/+0.04 深 7、底厚 3.5、D 面 18 +0.01/+0.03 R5、6×Ø3.4 沉頭 Ø6.72×90° PCD27、4×Ø3.4↓10 徑向沉頭、限位槽 R22/R27.75、端部 R2.88 |

**頁題錯位（PiPER X 中、英文版都有）**：第 8 章從 8.3 起圖片比標題晚一節——
第 54 頁「8.3 末端安装面」放的是 80×95 板、4×Ø5.4 貫穿、70×70 孔距的圖（與底座 M5 孔型相同，不是 J6 末端）；
第 55 頁「8.4 法兰尺寸」實為 J6 末端安裝面；第 56 頁「8.5 夹爪尺寸图」實為法蘭圖。英文版第 53–55 頁同樣錯位。
本工程依圖面內容引用，不依頁題。

PiPER 標準版手冊第 35 頁的末端安裝面圖（2×Ø4 +0.02/+0.04 ↓4、PCD24.3、2×Ø3 +0.04/−0.02 ↓5）與 PiPER X 不同，**不可套用**到 PiPER X。

## 2. 官方 URDF 網格

`agilexrobotics/agx_arm_urdf`（<https://github.com/agilexrobotics/agx_arm_urdf>），commit `680fa92`，
由本工程 `piper.repos` 釘選的 `agx_arm_ros`（`747d072`）以子模組帶入，路徑
`src/agx_arm_ros/src/agx_arm_description/agx_arm_urdf/piper_x/`：

| 代號 | 檔案 | 用途 |
|---|---|---|
| L6 | `meshes/link6.stl` | J6 輸出端：Ø38、孔位絕對角度、輸出面在 link6 z=0 |
| L5 | `meshes/link5.stl`（以 `joint6` origin `xyz=(0,-0.035,0) rpy=(π/2,0,0)` 轉到 link6 座標） | 殼體端面 z=−0.78、內孔 Ø44、孔位絕對角度 |
| FL | `meshes/flange.stl`（PiPER 全系列共用，MD5 相同） | 法蘭未標註的位置：徑向孔 z=7、45°+90°k；限位槽深 4、圓心角 88.05°→331.89° |
| GR | `urdf/piper_x_with_gripper_description.xacro` | `flange_link` 質量 0.04 kg；夾爪座 `gripper_base` 在法蘭上 z=4.5 mm |
| GM | `../agx_gripper/meshes/gripper_base.stl` | 官方夾爪背蓋止口 Ø40×6、中空 Ø24、D 面 18.02、4×M3 徑向底孔（z=6.98、45°+90°k），印證法蘭徑向孔 |

另外：`agx_arm_moveit/config/agx_arm.urdf.xacro`（`tcp_link` 掛在 `link6`）、`docs/tcp_offset/TCP_OFFSET.md`（tcp_offset 相對法蘭盤中心）；
pyAgxArm（<https://github.com/agilexrobotics/pyAgxArm>，commit `d90e234`，即 `docker/Dockerfile` 釘選版本）
`pyAgxArm/api/constants.py` 的 `ROBOT_MDH_PRESET["piper_x"]`（修正 DH，已抄入 `params/piperx_interface.yaml` 的 `ros_frame.sdk_mdh`）。

網格與手冊交叉核對（`mechanical/validate.py` 的 M1–M6 每次重跑）：孔位偏差 ≤ 13 µm、孔徑偏差 ≤ 2 µm、
手冊相對角度差 ≤ 0.01°；依法蘭圖建出的實體與 `flange.stl` 體積差 0.012%。

## 3. 3D 模型（STEP）

**官方沒有公開 PiPER X 的 STEP。** 2026-11-26 查過：

* AgileX Global Document Center：PiPER-X 只有 User Manual 與 Product Brochure。
* 松灵官网下载中心「机械臂系列」：PIPER-X 只有用户手册。
* GitHub `agilexrobotics` 名下所有公開倉庫（含 `agx_arm_urdf`、`piper_ros`、`piper_sdk`、`agx_arm_sim` 等）：只有 STL / DAE / OBJ 網格，沒有 STEP / IGES。
* 第三方 / 社群：`syswonder/primitive-agilex-piper_with_linkerhand-description-rbnx` 有 PiPER（標準版）+ LinkerHand 的 `adapter.stl`（MulanPSL-2.0，STL）；
  MakerWorld「PiPER workstation」是底座與相機桿列印件（作者註明工具法蘭尺寸未公開）；`KnightOrNot/agilex-adapters` 是 LeRobot 軟體轉接層。皆非官方、非 PiPER X 工具側 STEP，未使用。
* 經銷商頁面（例如 AIFIT Lab）列出 `AgileX_PiPERX_Robotic_Arm_STP.zip`、`AgileX_Flange.STP`，但不是 AgileX 官方來源，**未下載、未使用**；MyBotShop 頁面寫法蘭 STEP「可索取」。

因此本工程的介面參考件與法蘭是依手冊圖面重建（未標註處以官方網格量測補足，並逐項標 `status`）。
若要正式出圖或加工，建議向 AgileX（support@agilex.ai）索取 PiPER X 末端與法蘭 STEP，再用 `validate.py` 的同一套檢查比對。
