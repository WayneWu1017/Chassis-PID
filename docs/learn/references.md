# 參考資料

每一階段挑 2–4 筆公開可取得、值得花時間讀的資料。只列書名／文章名與作者；找不到時用書名搜尋即可。

> **關於「先寫、後讀」**：有些資料（特別是 Beauregard 的 PID 系列）直接附了完整程式碼。建議**先自己寫完該階段的函式並通過測試，再去讀**，把它當成「對答案、看別人怎麼想」的材料，而不是起點。

---

## 階段 0：環境與馬達開迴路

- **Karl J. Åström, Richard M. Murray,《Feedback Systems: An Introduction for Scientists and Engineers》**（Princeton University Press；第 1 版 2008、第 2 版 2021）
  前幾章用很直觀的方式講「為什麼需要回授」，以及動態系統的時域行為（穩態、時間常數）。作者提供免費的線上版本。整個學習路徑都會一再回到這本書。
- **Gene F. Franklin, J. David Powell, Abbas Emami-Naeini,《Feedback Control of Dynamic Systems》**
  經典控制教科書。動態模型那一章有直流馬達的電氣＋機械建模，和 `sim/dc_motor.hpp` 的兩條方程式一模一樣，可以對照看推導。
- **University of Michigan 等校，「Control Tutorials for MATLAB and Simulink」（CTMS）的 DC Motor Speed 範例**
  免費網站。從建模到 PID 一步一步做同一顆直流馬達，用的是轉移函數的語言，適合當本階段「延伸閱讀」側欄的下一步。

## 階段 1：輪速估測

- **Roland Siegwart, Illah R. Nourbakhsh, Davide Scaramuzza,《Introduction to Autonomous Mobile Robots》（第 2 版，MIT Press，2011）**，感知（Perception）一章中講輪子／馬達感測器的部分
  說明光學與正交編碼器的原理、解析度與誤差來源，是行動機器人教科書的角度。
- **Steven W. Smith,《The Scientist and Engineer's Guide to Digital Signal Processing》**，Recursive Filters 一章（single pole 低通濾波器）
  作者提供免費線上版。用很少的數學講清楚一階遞迴濾波器的行為、時間常數與雜訊／延遲的取捨。**含濾波器公式，建議寫完 `WheelSpeedEstimator::update` 之後再讀。**
- **cppreference.com：Arithmetic operators（溢位相關段落）與 Implicit conversions（integral conversions）**
  C++ 標準怎麼規定「有號溢位是 UB」「無號運算模 2^N」「超出範圍的無號 → 有號轉換」——寫 `encoder_count_delta` 時最可靠的語言依據。

## 階段 2：輪速 PID

- **Brett Beauregard，「Improving the Beginner's PID」系列部落格文章**（2011，作者是 Arduino PID Library 的作者）
  從一個最天真的 PID 出發，一篇解決一個實務問題：取樣時間、微分突波（derivative kick）、線上改參數、積分飽和（reset windup）、開關模式、初始化、方向。幾乎每一篇都對應到 `Pid::update` 的一條行為約定。**每篇都附程式碼——務必先自己寫完並通過 stage2 測試再讀。**
- **Åström & Murray,《Feedback Systems》，PID Control 一章**
  講 P、I、D 各自的作用、積分飽和與抗飽和、微分濾波、調參方法，以及實作時要注意的事。理論和實務的平衡很好。
- **Karl J. Åström, Tore Hägglund,《Advanced PID Control》（ISA，2006）**
  PID 的專書。想深入了解抗積分飽和的各種做法、設定點加權、調參規則時的參考書。
- **Karl J. Åström, Björn Wittenmark,《Computer-Controlled Systems: Theory and Design》**
  數位（取樣）控制的經典。連續控制器怎麼離散化、取樣與延遲對迴路的影響，對應本階段 2.5 節與延伸閱讀側欄。

## 之後的階段（預告）

- **Siegwart, Nourbakhsh, Scaramuzza,《Introduction to Autonomous Mobile Robots》**，Mobile Robot Kinematics 一章（差速運動學，階段 3）與 Mobile Robot Localization 一章中里程計位置估測與其誤差的部分（階段 4）。
- **Kevin M. Lynch, Frank C. Park,《Modern Robotics: Mechanics, Planning, and Control》（Cambridge University Press，2017）**，Wheeled Mobile Robots 一章。作者提供免費 PDF 與配套影片。
