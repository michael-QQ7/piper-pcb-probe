"""pytest 共用設定：不需安裝即可匯入 pcb_probe；設定檔一律用原始碼目錄 config/（容器內也不讀 install/）。"""

import os
import sys

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)
os.environ.setdefault("PCB_PROBE_CONFIG_DIR", os.path.join(_PKG, "config"))
