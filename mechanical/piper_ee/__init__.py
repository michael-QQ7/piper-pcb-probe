"""PiPER X PCB 探針末端執行器：參數化 CAD（CadQuery）。

模組：
  params      讀取 mechanical/params/*.yaml（每個數值帶 status / source）
  geom        共用幾何（極座標孔位、徑向孔、沉頭孔、弧槽）
  interface   官方介面參考件：J6 輸出端 / 殼體端面、AgileX 官方法蘭（依手冊圖面建模）
  probe_tool  自行設計零件：底座（flange / direct 兩版）、探針桿、針座、探針佔位件、定位銷
  assembly    組裝與匯出（STEP 組合件 + 單件 STEP / STL、BOM、候選碰撞模型）
  checks      幾何驗證（STEP 重讀、干涉、孔位同軸、TCP、與官方網格比對、質量）
"""

__version__ = "0.1.0"
