"""PCB 單測點探針任務（虛擬 mock 階段）。

模組分工：
  geometry   純數學（不依賴 ROS）：剛體變換、測點 → 針尖位姿、直線偏差、軌跡反轉、URDF FK
  config     讀取並驗證 YAML：機型設定 / 探針工具 / 工作站場景 / 任務參數
  scene      產生 MoveIt 規劃場景（碰撞物件、附著探針、ACM）與 RViz 標記
  moveit_io  MoveIt 2 / ros2_control 公開介面的同步呼叫包裝
  task       單測點任務：規劃 → 驗證 → 執行或拒絕
  cli        命令列入口 probe_task
"""
