<div align="center">

# Path Planning｜室內差速 AMR 導航研究

**行人擋住原路徑時，機器人該等，還是繞？**

[![Research checks](https://github.com/Jimmy0108/Path_planning/actions/workflows/evidence.yml/badge.svg)](https://github.com/Jimmy0108/Path_planning/actions/workflows/evidence.yml)
[![Kinematic simulation](https://img.shields.io/badge/Simulation-Kinematic-115E59)](#研究邊界)
[![Control](https://img.shields.io/badge/Control-20_Hz-526F16)](#運算時間)
[![Archive](https://img.shields.io/badge/Archive-52_batches-724A95)](reports/inventory.csv)

[演算法演進](#演算法演進) · [實驗比較](#核心結果) · [控制流程](#控制架構對照) · [重現實驗](#第一次使用) · [研究下載](#研究下載) · [雙人協作](#雙人協作)

</div>

在 90 對完整干擾測試中，**G13 比 G11-J 多通過 30 趟**，全部來自多人交會。兩組在靜態走廊、柱列與螺旋地圖的循跡誤差相同。G13 改變的是出發與受阻時的決策，保留原來的循跡控制器。

![完整干擾合格趟數。雙人穿越兩組均 27，多人交會由 0 增至 30，電梯門兩組均 30。](docs/figures/paired.svg)

> **證據範圍**　這是運動學模擬，行人狀態由模擬器提供。59,244 筆是歷年封存資料的總列數。下列比較只使用指定測試批次，未進行實車量測。

## 演算法演進

[歷代比較工作表](reports/G11J_G13_turn.xlsx) 收錄 20 組搭配。下表依研究問題整理，各組包含平行對照與拆除部分模組的測試。

| 研究問題 | 組別與設計 | 這一步能比較什麼 |
|---|---|---|
| 如何建立基準？ | **G1–G6** 從 NavFn、網格 A* 到 Smac 2D、Smac Hybrid A* | G2、G3、G4 固定網格 A*，分別搭配 RPP、DWB、MPPI，分開觀察追蹤器的影響 |
| 規劃成功就能抵達嗎？ | **G7** 重建 Voronoi A* 與 PID/MPC。**G8、G9** 用距離場與骨架引導 Hybrid A* | G7 全部找到路徑，卻沒有一趟通過完整驗收。G8、G9 用同一規劃架構比較 RPP 與 MPPI |
| 如何分配速度與轉向？ | **G10** 直接用 PID/MPC 追蹤。**G11** 加入 RPP 參考。**G12** 嘗試最多八條五次多項式繞行路徑 | 將循跡控制與受阻時的路徑選擇分開檢查 |
| 如何減少速度突變？ | **G6+、G11+** 補償致動限制。**G6-J、G8-J、G11-J** 加入估測、Jerk 限制與精準停靠 | G8matched 移除 PID/MPC，G11shared 改回共用停靠，協助拆解整套方法的效果 |
| 如何處理持續阻塞？ | **G13** 沿用 G11-J 凍結參數，加入迎面預判、延後出發和局部繞行 | 相同種子比較是否通過，再看等待時間和額外路程。單靠兩組比較無法分離等待與繞行各自的貢獻 |

## 核心結果

[動態任務](#動態任務) · [靜態性能](#靜態性能) · [運算時間](#運算時間) · [架構對照](#控制架構對照) · [重跑測試](#下次接續測試)

### 動態任務

每格為合格趟數／總趟數。逐趟需同時符合 `success` 和 `ground_within_envelope`。完整干擾包含定位延遲、掉訊、雜訊、打滑與致動器延遲。

| 場景 | G11-J | G13 | 如何解讀 |
|---|---:|---:|---|
| M6 雙人穿越 | 27/30 | 27/30 | G13 有 2 趟地面運動超限、1 趟監控停止 |
| Crowd 多人交會 | 0/30 | **30/30** | G13 平均讓行 37.55 秒，延後出發也有貢獻 |
| Door 電梯門 | 30/30 | 30/30 | 兩組均完成門訊號確認與通行 |
| **以上三種完整干擾合計** | **57/90（63.3%）** | **87/90（96.7%）** | **增加 33.3 個百分點** |
| 行人停在路中 | 0/30 | **30/30** | G11-J 等待至逾時，G13 完成繞行 |
| 停 3 秒再走 | 29/30 | 30/30 | 另行測試，不併入前三項 |
| 停 5 秒再走 | 29/30 | 30/30 | 29 對共同合格趟次中，G13 平均多走 0.89 m、少用 2.01 s |
| M6 僅致動延遲 | **30/30** | 29/30 | 此條件下 G13 少通過 1 趟 |

**同場景實例**　[行人停留，種子 9101](records/2026-12-18/verification/pair.json) 中，G11-J 走了 2.53 m 後受阻，任務在 180 秒逾時。G13 繞行一次，走了 10.28 m，24.75 秒抵達。比較距離與時間時，應排除未到達的任務，以免把提早停止當成效率提升。

### 靜態性能

H3 服務走廊、H4 柱列、H5 螺旋各 97 顆種子。下表選列 7 組，每組各跑 291 趟。合格須抵達並停穩、位置誤差 ≤5 cm、航向誤差 ≤2°、無碰撞或監控停止，且符合運動及運算時限。各欄為該組合格趟平均。

| 組別與主要搭配 | 合格 | 實走 m | 導航 s | 偏移 RMSE cm | 線性 Jerk RMS m/s³ | 累計運算 ms | 成本 J ↓ |
|---|---:|---:|---:|---:|---:|---:|---:|
| G6 · Smac Hybrid + RPP | 266 | 25.890 | 57.75 | 0.549 | 1.819 | 616.6 | 0.4664 |
| G7 · Voronoi A* + PID/MPC 重建 | 0 | — | — | — | — | — | — |
| G8 · Hybrid A* + Voronoi + RPP | 268 | 25.366 | 57.22 | 0.519 | 1.590 | 582.2 | 0.4405 |
| G11+ · RPP + PID/MPC 與致動限制 | 289 | 25.922 | 64.61 | 2.145 | 2.440 | 942.8 | 0.5479 |
| G8-J · G8 加估測、平順與停靠 | 291 | 25.011 | 56.02 | 0.578 | 0.660 | 344.1 | **0.4013** |
| **G11-J · RPP + PID/MPC 與平順控制** | **291** | 25.091 | 57.02 | **0.307** | **0.639** | 410.5 | 0.4038 |
| **G13 · G11-J 加預測停讓與繞行** | **291** | 25.091 | 57.02 | **0.307** | **0.639** | 406.9 | 0.4054 |

G7 全域搜尋 291 趟均成功，98 趟抵達但地面角加速度超限，181 趟監控停止，12 趟只有估計位姿達標。因此合格趟平均留白。

**同圖、同種子且雙方均合格時**，用兩組平均值計算相對變化，能更清楚看出選型取捨。

- 相較 G6（266 對），G11-J 偏移降低 **44.19%**，線性 Jerk 降低 **64.83%**，累計運算減少 **32.73%**，導航時間只縮短 0.30%。
- 相較 G8-J（291 對），G11-J 偏移降低 **46.92%**，但平均多花 1.01 秒，累計運算增加 19.32%，J 高 0.63%。若以運算量和靜態 J 為優先，G8-J 仍值得保留。

<details>
<summary>成本 J 與原始數據來源</summary>

`J = 0.20 L/25 + 0.20 T/80 + 0.25 E/0.1 + 0.10 j/8 + 0.05 P/100 + 0.20 R/2000`

L 為平滑後規劃長度（m），與表中實走距離不同。T 為導航時間（s），E 為偏移 RMSE（m），j 為線性 Jerk RMS（m/s³），P 為全域搜尋（ms），R 為搜尋、平滑和累計控制回呼（ms）。主動繞行會增大相對原路徑的偏移，評估動態任務時先看合格率。已公開的測試集只供重現，後續調參須另建訓練與未見測試集。

逐趟 CSV 壓縮檔：[靜態對照](records/2026-12-18/jerk/Confirm.csv.gz) · [G13 靜態](records/2026-12-18/dynamic/G13Confirm.csv.gz) · [動態對照](records/2026-12-18/jerk/Dynamic.csv.gz) · [G13 動態](records/2026-12-18/dynamic/G13Dynamic.csv.gz) · [行人停留與再走](records/2026-12-18/dynamic/Pedestrian.csv.gz)

</details>

### 運算時間

測試 CPU 為 Intel Core i5-1145G7E，控制頻率 20 Hz，每週期預算 50 ms。兩組在 13 種情境共 1,006,162 個模擬控制週期，沒有超過 50 ms 的紀錄。

| 量測範圍 | G11-J | G13 |
|---|---:|---:|
| 全域搜尋，六張地圖平均 | 8.87 ms | 9.28 ms |
| 搜尋＋平滑＋路徑驗證 | 15.85 ms | 16.75 ms |
| 完整動態控制週期 P99 | 1.407 ms | 1.276 ms |
| 選定繞行的 128 個週期，平均／最大 | 無主動繞行 | 6.48 / 13.21 ms |

全域計時每張圖取一筆，重複路線使用快取，未含距離場與 Voronoi 骨架初始化。兩組共用規劃器。繞行計時包含同週期的控制與安全檢查。這些數字未涵蓋實車雷達、ROS 2 通訊及制動延遲。

## 控制架構對照

**兩組共用規劃與循跡控制，差異集中在何時出發、受阻後怎麼走。**

```mermaid
flowchart TD
    A["Hybrid A* ＋ Voronoi → S1 平滑與驗證"]
    A --> B["G11-J · 沿原路追蹤"]
    A --> C["G13 · 出發前預判迎面衝突"]
    B --> D["受阻時減速等待"]
    C --> E["延後出發或評估局部繞行"]
    D --> F["可通行後追蹤原路徑或已驗證的繞行路徑"]
    E --> F
    F --> G["RPP 參考 → PID 線速 ＋ MPC 轉向 → 平順控制與停靠"]
    classDef ref fill:#e1ecfa,stroke:#456588,color:#163049
    classDef alt fill:#d8f5ed,stroke:#08796b,color:#115e59
    class B,D ref
    class C,E alt
```

| 決策時機 | G11-J | G13 |
|---|---|---|
| 出發前 | 依原路徑檢查衝突 | 額外以三種速度預判迎面交會，有衝突時每 0.4 秒重查 |
| 未來 2.6 秒有衝突 | 等待原路恢復通行 | 符合條件時最多評估 8 條候選，無可行解就等待 |
| 再次受阻 | 繼續等待 | 每趟最多主動繞行一次，用完後等待 |

<details>
<summary>展開 G11-J｜循跡與停靠 完整流程</summary>

**驗證目標：** 在相同的全域路徑上，檢查轉彎循跡、線速度平順性與終點停靠。RPP 提供參考，PID 決定線速度，MPC 預測未來 11 步並控制角速度。

```mermaid
flowchart TD
    A["地圖、起點與目標"] --> B["Hybrid A* + Voronoi 距離場與骨架"]
    B --> C["S1 三次 B-spline 平滑與路徑驗證"]
    C --> D{"未來 2.6 秒內有衝突？"}
    E["位姿估測、行人位置與速度"] --> D
    D -->|有| F["減速等待，保留原路徑"]
    F -->|下一週期| D
    D -->|無| G{"進入終點區？"}
    G -->|否| H["RPP 提供追蹤參考"]
    H --> I["縱向 PID + 轉向 MPC"]
    G -->|是| J["精準停靠與車頭對正"]
    I --> K["Jerk 限制與致動器補償"]
    J --> K
    K --> L["差速輪速分配與安全監控"]
    L -->|每 50 ms 回授| E
    L -->|停穩且達標| M["完成"]
    style F fill:#fff0cc,color:#603900
    style I fill:#dcebff,color:#12314b
```

</details>

<details>
<summary>展開 G13｜預判與繞行 完整流程</summary>

**驗證目標：** 保留 G11-J 的循跡控制，加入兩個決策。出發前先檢查迎面衝突，行駛中若受阻則評估局部繞行。圖中綠色為新增模組。

```mermaid
flowchart TD
    A["Hybrid A* + Voronoi → S1 平滑與驗證"] --> B{"出發前：三種速度下有迎面衝突？"}
    B -->|有| C["延後出發，0.4 秒後再查"]
    C --> B
    B -->|無| D{"目前路徑未來 2.6 秒內有衝突？"}
    D -->|無| H["追蹤目前路徑"]
    D -->|有| E{"本趟尚未繞行且符合搜尋條件？"}
    E -->|否| F["減速等待並重新評估"]
    F --> D
    E -->|是| G["生成最多 8 條五次多項式候選路徑"]
    G --> I{"曲率、車體掃掠與動態間距檢查通過？"}
    I -->|無可行解| F
    I -->|有| J["選最低成本路徑，繞過障礙再接回全域線"]
    J --> H
    H --> K["RPP → PID + MPC，近終點切換精準停靠"]
    K --> L["Jerk 限制、致動補償、差速分配與安全監控"]
    L -->|更新位姿與障礙物| D
    L -->|停穩且達標| M["完成"]
    classDef added fill:#d4f3eb,color:#00584a,stroke:#008579
    class B,C,E,G,I,J added
    style F fill:#fff0cc,color:#603900
```

</details>

等待與保護制動優先於平順控制。G13 每趟最多主動繞行一次，後續衝突仍須等待。下次實車驗證應加入連續阻塞、行人突然轉向及感測延遲。

[規劃與地圖](amr_v3/jerk_study/final13/planning.py) · [衝突預測](amr_v3/jerk_study/final13/events.py) · [繞行決策](amr_v3/jerk_study/final13/detour.py) · [估測、控制與停靠](amr_v3/jerk_study/final13/motion.py) · [差速分配](amr_v3/jerk_study/final13/control.py)

## 研究下載

[兩組比較 Excel 與架構圖](reports/G11J_G13_turn.xlsx) · [完整研究 Excel](reports/AMR_review.xlsx) · [底盤參數 PDF](reports/AMR_turn.pdf) · [行人同步回放](reports/ped_replay.html) · [各地圖最佳回放](reports/best_maps.html) · [本次紀錄](records/2026-12-18/README.md)

請下載 Excel 與 HTML 後在本機開啟。Excel 的「歷代比較」列出 20 組搭配，另有「兩組差異」、「G11-J 架構圖」、「G13 架構圖」和「核心結果摘要」。

## 第一次使用

### 只驗證歷史資料

一般 Linux 與 Python 3 標準庫即可。指令從倉庫根目錄執行。

```bash
git clone https://github.com/Jimmy0108/Path_planning.git
cd Path_planning
python3 tools/verify.py
```

預期通過 52 批、59,244 筆摘要、報表完整性與凍結排程檢查。筆數包括離線、調參與失敗紀錄，不等於獨立實車試驗次數。

### 編譯與驗證演算法

已測環境為 Ubuntu 22.04 x86_64、Python 3.10、NumPy 1.21.5、SciPy 1.8.0、ROS 2 Humble、Nav2 1.1.20、MATLAB R2026b Update 3、G++ 與 CMake。使用系統 Python，需先安裝 ROS 2 Humble 並配置其套件來源，MATLAB 須可從命令列啟動並能使用 C++ MEX。重新生成地圖另需 Image Processing Toolbox。

```bash
sudo apt install build-essential cmake python3-dev python3-numpy python3-scipy pybind11-dev util-linux ros-humble-navigation2 ros-humble-tf2-geometry-msgs
./tools/build.sh
./tools/check.sh
./tools/smoke.sh
```

- build 編譯共享的 C++ 模組和 Hybrid A* MEX。倉庫保留原始碼與 MAT 地圖，不提交本機編譯檔。
- check 執行 MATLAB 單元測試、碰撞幾何與規劃驗證，以及 Python 的參考運動、差速限制、平順控制、最佳化及梯度測試。
- smoke 使用第 9101 顆種子重跑一對行人停留模擬。預期 G11-J 在 180 秒模擬時間逾時，G13 繞行一次後約 24.75 秒到達。此處成功重現 G11-J 逾時也算驗證通過。
- 若 MEX 編譯失敗，先在 MATLAB 執行 `mex -setup C++`。若無法載入 amr_nav，確認使用系統 Python、Humble 套件和本機重新編譯的模組。

## 下次接續測試

```bash
cd amr_v3/jerk_study/final13
./run.sh retest.py --help
./run.sh retest.py H3 7101
./run.sh retest.py M6_full 8101
./run.sh retest.py stay 9101 9102
# 需要整批測試時才執行下一行
./run.sh retest.py stay --all
```

| 情境 | 種子 |
|---|---|
| H3、H4、H5 | 7101–7197 |
| M6_full、M6_lag、Crowd_full、Door_full | 8101–8130 |
| blocked_lane、door_stale、door_timeout | 8100 |
| stay、early、late | 9101–9130 |

每次指定一個情境，省略種子時只跑第一對。每對獨立建立 MATLAB 工作程序，整批較慢。相同版本再次執行會跳過已有 pair.json 的完整配對。中斷後重下原指令即可，未完成的舊目錄會保留。版本鍵含程式、編譯結果、凍結設定與地圖雜湊。每對的輸出放在 `final13/results/Retest_*/`，可檢視 pair.json、summary.csv、每趟的 run_config.json、events.json、route.svg 與 ticks.csv.gz。這些新結果預設不進 Git。

## 程式與資料導覽

| 位置 | 用途 |
|---|---|
| [p0p2](p0p2) | 論文原式、修正版、座標、碰撞與差速單元測試 |
| [amr_v3](amr_v3) | G1–G9 基準、規劃、原生 Nav2 介面與早期測試 |
| [local_study](amr_v3/local_study) | G10–G12 與早期控制器比較 |
| [jerk_study](amr_v3/jerk_study) | 平順控制、狀態估測、參數搜尋、凍結排程 |
| [控制器](amr_v3/jerk_study/final13/motion.py) · [動態決策](amr_v3/jerk_study/final13/detour.py) · [模擬](amr_v3/jerk_study/final13/model_sim.py) | 追蹤、停靠、迎面等待與繞行 |
| [凍結參數](amr_v3/jerk_study/results/freeze.json) · [配對重跑入口](amr_v3/jerk_study/final13/retest.py) | G13 沿用 G11J 參數，僅變更決策架構 |
| [報告](reports) · [批次索引](reports/inventory.csv) · [封存紀錄](records/2026-12-18) | 研究輸出、實驗協定、逐趟摘要與驗證證據 |

各研究子目錄保留當期版本與歷史腳本。舊的完整報告產生器和批次腳本依賴原工作區的逐時序檔、歷史建置及資料夾配置。從新副本開始請採用本頁的 tools 與 retest 入口。此版本不包含 4,863 萬筆原始時序、私人機器設定或出版商 PDF。

## 研究邊界

G7 是依 [Cao 等人，IET ITS 2026](https://doi.org/10.1049/itr2.70224) 重建的對照，論文未完整指定局部規劃器。Eq.(24) 使用到骨架的距離，修正版 Eq.(32)–(35) 保留移動參考項。參閱[數學驗證](reports/math_validation_report.md)、[控制方法](reports/algorithm_notes.md)與[車體來源](reports/vehicle_parameters.csv)。輪半徑 0.08 m、輪距 0.47697 m、最大線速 0.8 m/s 由使用者提供。外框、轉向與制動限制仍屬模擬假設。

## 雙人協作

每項演算法改動從最新 `main` 開一個分支。先約定基準、輸入單位和成功條件。單純改種子重跑時，用新的輸出目錄保存結果。

| 任務範例 | 建議分支 | 驗收重點 |
|---|---|---|
| 改善迎面繞行 | `feat/pedestrian-detour` | 同地圖、同種子配對比較成功、碰撞、逾時與繞行次數 |
| 改善停靠平順性 | `feat/docking-jerk` | 固定初速及取樣週期，列出停靠誤差、耗時與 Jerk 算法 |
| 補測試案例 | `test/crossing-regression` | 保留原始基準，記錄失敗種子及重跑指令 |

### 從開分支到合併

在乾淨的本機副本執行以下範例。兩人可分別開發控制器與測試，各自推送。

```bash
git switch main
git pull --ff-only origin main
git switch -c feat/pedestrian-detour
# 編輯程式後，驗證封存資料並檢查本次差異
python3 tools/verify.py
git add -p
git diff --cached
git commit -m "feat: refine pedestrian detour selection"
git push -u origin HEAD
```

1. 新增檔案請另用 `git add 檔案路徑`。到 GitHub **Pull requests → New pull request**，base 選 `main`，compare 選自己的分支。
2. 附上基準與候選版本的 commit、地圖、種子、凍結參數、執行指令及失敗案例。保留 [歷史封存](records/2026-12-18) 與原始校驗清單，新研究另存新版本。
3. **可自行合併，互審選用。** 主線更新時先選 **Update branch**，解決衝突並重測。等 `evidence` 通過、討論解決後選 **Squash and merge**。用 **Delete branch** 清理本次分支，雙方再切回 main 並同步。

**檢查範圍**　PR 先比對主線基準提交的封存目錄和清單所列檔案，再查核歷史證據與 Python 語法。控制器變更另依[第一次使用](#第一次使用)執行建置、測試和配對模擬。區分運動學模擬、離線計算與實車量測，未執行項目請明列。
