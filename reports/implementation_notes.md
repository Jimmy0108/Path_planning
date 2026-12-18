# 量測與復現備註

## 來源和版本

- 原檔置於上層工作目錄。實驗專區只在 amr_v3。未改 MATLAB 舊程式、兩個底盤專案、PDF 與 protocol。來源沒有 Git；每階段 _sources/sha256.json 記錄實際程式、MATLAB MEX、pybind11 擴充與設定。host 依賴參考 ../audit/dependency_manifest.txt。來源檔也包含 ../車子參數 與工作簿第 02、03、04、06、07、09、11、12、13、14、15、16、17 表。
- 本機 Nav2 1.1.20。只在 localhost、獨立 ROS_DOMAIN_ID 內，經 pluginlib 裝載，傳入標準 ROS pose、path、twist 和 costmap；無實車訂閱、導航命令發布、DDS 往返或硬體在環。ROS 插件的 configure/activate 另計。plugin_actual 記錄實際宣告的參數及預設。NavFn、Smac createPlan 沒有傳回展開節點數，留 null。原生 MPPI 用 xtensor seed，固定同一個 batch，不開重採樣執行緒。同種子多步命令仍可有浮點差異，軌跡不可保證位元一致。
- 數據為模擬平台的 Observed timing、Offline 靜態路徑、Kinematic Simulation 閉迴路。callback_ms 在此表示本機觀測輸入到命令限制與保護檢查完成，未包含外部網路。控制層使用 nice 8、uclamp.max 675，程序內單執行緒數值運算，試次間監測溫度。CPU 百分比以一個邏輯核心為 100%，RSS 包含程序與快取。無 GPU 工作，不推算瓦數。整個快取內的規劃只有首次產生一個計時觀測；執行同一條路徑的不同控制器不可當多次獨立規劃計時。

## 安全性與可比性

- 全域規劃採外接圓半徑 0.5 m + d_safe 0.1 m + 格點與線段安全帶 0.06 m。同一 MATLAB bwdist 場扣除半格對角，封鎖無法證明通行的中心。全域軟成本給能讀 costmap 的插件，Grid 按幾何距離，PaperGrid 使用 Eq.24。Smac 2D 以 smoother.max_iterations=0 和 do_refinement=false 關閉內部平滑，查證原生 XY 格點誤差。Smac Hybrid 用 DUBIN，無原地旋轉，不能保證和允許旋轉的差速 Hybrid 有相同可行集合。
- 先保存原生路徑，API 介面允許一格對角內的端點修正，另存偏移。格點路徑航向依幾何求得。全路徑轉角可視為差速原地旋轉。連續位置與短角插值檢驗完整定向矩形。Hybrid 弧段輸出每 0.025 m 或更細，整體保守圓安全帶與末端檢查並用。控制器收到的是 arc length 間距至多 0.05 m 的共同參考折線，重新驗證，記錄 hash。執行時以實際等速 twist 圓弧和移動圓的相對運動上界做連續保守掃掠。
- 局部 costmap 使用實體外接圓 0.50 m 配合相同衰減，獨立監督器按真值矩形執行 0.1 m 淨空及靜態制動檢查。Lab 的 costmap 每 tick 以相同 5.5 m 視窗更新。RPP、DWB、MPPI 保留原生估價與避障判定，可能在矩形幾何仍可行時提前拒絕。編制 plugin_exception、monitor_stop、clearance_violation、collision 不同指標。任何監督介入或碰撞均不可列成功。
- 三種速度條件分開報告。native 保留控制器命令和共同最終制動。fixed 在跟隨段採用相同的 v(s) 與各控制器的角速度，起始偏角過大時統一對位。shared 保留各控制器巡航，最後 0.32 m 共用低速位置及航向對位。fixed 同樣共用末端規則。各組都經相同的輪速比例限制與耦合 slew limit。只有在停止後同時符合 0.05 m、π/90 rad 判定到達。硬即時替代指標為本機 50 ms callback 期限每次超時率不超過 1%，另存零超時嚴格指標。
- 誤差評估使用真值位置對全參考折線最近線段正交投影，方向由對稱 0.13 m 弦求得；近終點改採指定姿態。橫向 RMSE 取最近距離。每 0.05 s 取樣，jerk 採實際速度二次後向差分、不另濾波；原地旋轉不指定無限曲率，幾何轉向以 0.10 m 等弧折線重算。time series 欄位見各階段 trace_codes.json。nan 表示未適用，inf 表示該時刻動態障礙為空集合。

## 重建假設

- MATLAB 近似 Voronoi 採 EDT 最近像素標籤改變且來源相距 >0.5 m 的交界，3 格 closing、bwskel、0.4 m 短枝修剪。保留原標籤與 8 鄰接圖。若直接對開放區 thinning，M1 只保留 0.75 m，故未採用。Hybrid 行進成本為 ds × [1+λD exp(−max(0,dcell−0.6)/0.75)+λS min(1,dV/1m)]。前進直線、左右圓弧各 0.20 m；旋轉原語一個角度 bin，旋轉代價 0.10 m。32 bins，反向格網提供全圖引導，無最優性宣稱。
- S1/S2 三次 clamped uniform B-spline，弧長等分控制點含端點，S2 採上限 2.5 m 的可見捷徑。S3 對三組控制間距及四組投影 Laplacian 迭代形成 12 個候選，限制移動半徑 0.35 m、曲率抽樣峰值 ≤2.4 /m、完整足跡，最小化長度加 0.15 m² × 峰值曲率。這是有限候選限制平滑。抽樣曲率不構成全參數域上界證明。S0 保留原路徑。原始資料與控制器重新取樣路徑分檔。
- G7 計算遵循原文與修正版的分支。strict_literal 缺 ω_N，明確報阻斷；另以 ω_N=0 的 literal_omegaN0 顯式條件補足，保留 k=1..N 和終端重計，屬重建。corrected 與 corrected_delta 以 R(−θ) 與完整移動參考項、k=0..N−1，S 分別為 0、0.2。右手系左轉正。以投影梯度、伴隨導數、回溯搜尋處理非線性離散模型，限幅可行但未收斂的迭代另計。沒有將求解器或參數歸因為論文原始碼。
- 合成一階響應 0.10 m/s 階躍辨識回 τ=0.2 s，僅做數值回復驗證。PID 取研究起點 Kp=0.5、Ki=Kp/τ、Kd=0.1 Kp τ。速度前饋加 PID 修正，條件積分、積分貢獻上限 0.1 m/s、微分一階低通。MPC 採 20 步與 0.05 s，設計尺度約 0.35 m、0.10 m、0.29 rad 對應 Q 對角 8、100、12，R 與終端倍率是 Proposed 設計值。沒有實車增益辨識。

