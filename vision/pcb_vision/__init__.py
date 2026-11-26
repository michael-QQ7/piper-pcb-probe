"""pcb_vision：PiPER X PCB 探針系統的獨立 YOLO 視覺實驗模組。

與主工程（src/pcb_probe、ROS 2 / MoveIt 2）完全解耦：不 import rclpy，不讀寫主工程設定。
輸出只透過 pcb_vision.interface 定義的 JSON 結構交給未來的 ROS 2 包裝層。

分層：
  L1  PCB 全域目標（板、IC、電阻、電容、連接器、基準點、測試點、其他元件）
  L2  晶片封裝（DIP / SOIC / SSOP / TSSOP / QFP / QFN / SOT / BGA）與可接觸性
  L3  微小目標（外露引腳、焊盤、測試點、探針針尖）＋ OpenCV 幾何精定位

YOLO 框中心不是接觸點：只有經 refine / 關鍵點且通過品質檢查的結果，才可能成為「視覺修正候選」。
"""

__version__ = "0.1.0"
