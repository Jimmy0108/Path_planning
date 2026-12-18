# Path_planning · 室內差速 AMR 導航實驗

本專案比較室內 AMR 的全域規劃、循跡平順性與動態避障。研究問題是：在保留靜態循跡精度的條件下，預測迎面衝突和產生局部繞行路徑，能否讓車輛完成更多任務？

**目前為運動學模擬。** 行人狀態由模擬器提供。實車驗證前仍需量測底盤、定位、感知與制動延遲。本倉庫的驗證入口不發送實車控制命令。

[兩組比較 Excel 與架構圖](reports/G11J_G13_turn.xlsx) · [完整研究 Excel](reports/AMR_review.xlsx) · [底盤參數 PDF](reports/AMR_turn.pdf) · [行人同步回放](reports/ped_replay.html) · [各地圖最佳回放](reports/best_maps.html) · [本次紀錄](records/2026-12-18/README.md)

請下載 Excel 與 HTML 後在本機開啟。Excel 的「歷代比較」列出 20 組搭配，另有「兩組差異」、「G11-J 架構圖」、「G13 架構圖」和「核心結果摘要」。

## 兩個實車驗證候選

兩組共用 Hybrid A*、Voronoi 距離場與骨架、S1 三次 B-spline、狀態估測、RPP 參考生成、縱向 PID、轉向 MPC、Jerk 限制器與精準停靠。

| 模組 | G11-J（程式代碼 G11J） | G13 |
|---|---|---|
| 行人預測 | 等速外推 2.6 秒，衝突時等待 | 保留相同預測，增加出發前迎面衝突檢查 |
| 局部路徑 | 等待後繼續追蹤原路徑 | 最多 8 條五次多項式候選，選擇安全可行路徑，每趟最多主動繞行一次 |
| 驗證重點 | 建立循跡、平順與停靠基準 | 量測等待、繞行和完成率的取捨 |

| 固定條件的合格趟數 | G11-J | G13 |
|---|---:|---:|
| H3、H4、H5 | 291/291 | 291/291 |
| 雙人穿越（完整干擾） | 27/30 | 27/30 |
| 多人交會 | 0/30 | 30/30 |
| 電梯門 | 30/30 | 30/30 |
| 行人停在路中 | 0/30 | 30/30 |
| 停 3 秒或 5 秒再走，合計 | 58/60 | 60/60 |

多人交會的提升也包含延後出發的效果。靜態測試兩組平均偏移均為 0.307 cm、線性 Jerk RMS 均為 0.639 m/s³。G8-J 的靜態綜合成本較低。合格率優先，平均 J 只計合格趟。不同組合格樣本不同時，請看同種子配對差值。已公開的保留集只作重現，後續調參請另建訓練與未見測試集。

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
