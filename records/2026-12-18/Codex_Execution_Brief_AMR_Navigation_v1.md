# Codex 執行任務：AMR 導航規劃與控制比較、消融及數學驗證

你要依照同資料夾中的 `AMR_Navigation_Optimization_Protocol_v3_CodexReady.xlsx` 執行研究實作。**先稽核與提出執行計畫，不要直接覆寫既有程式或啟動長時間 benchmark。** 使用者確認前不得修改既有核心程式、刪除資料或執行高耗時實驗。

## 0. 最高優先級：證據與數學正確性
1. 所有數據必須標記 `Paper`、`Reproduced`、`Proposed`，以及執行層級 `Offline`、`Kinematic Simulation`、`Kinematic Replay`、`Measured`。
2. MATLAB/純運動學結果不得標成 PhysX 或實體 AMR 實測；Kinematic Replay 不得當成閉迴路控制驗證。
3. 不得自行捏造車體尺寸、輪距、輪半徑、最大速度、加速度、PID gains、MPC weights、plugin 版本或量測數據。未知欄位標 `ASSUMED` 或 `TO_BE_IDENTIFIED`。
4. 論文原式與修正版必須分開實作及輸出；不允許默默修正原式後仍稱為 paper reproduction。
5. 全部內部角度用 rad、距離用 m、時間用 s；每個函式 docstring 明確寫出輸入輸出單位。

## 1. 第一步：Repository audit
- 掃描 repo tree、README、現有 MATLAB/Python/C++/ROS 2 程式、設定檔、測試與資料。
- 盤點 MATLAB 版本、toolbox、ROS 2 Humble、Nav2 與各 plugin 實際版本。
- 找出真實底盤 footprint、wheel radius、track width、速度/加速度限制；找不到就列 TODO，不可猜成實測。
- 產生 `audit/repo_audit.md`、`audit/dependency_manifest.txt`、`audit/existing_code_map.md`、`audit/missing_parameters.csv`。
- 先回報現有程式可重用模組、缺失模組、風險及預計新增檔案清單；此階段不要改既有程式。

## 2. 模組架構
採模組化設計，至少拆分：
- `maps/`：地圖讀取、合成場景、座標轉換、seed。
- `geometry/`：SE(2)、footprint、差速運動學、角度 wrap。
- `collision/`：footprint collision、swept collision、clearance。
- `global_planners/`：A*、Smac 對照介面、Hybrid A*、Voronoi-guided variants。
- `voronoi/`：EDT、nearest-obstacle labels、skeleton、topological graph、pruning。
- `smoothers/`：raw、B-spline、shortcut+B-spline、constrained smoother。
- `local_controllers/`：RPP、DWB、MPPI 介面；無法直接使用 Nav2 時須明確標記替代實作。
- `vehicle_model/`：unicycle、differential-drive、actuator response。
- `metrics/`：path、tracking、safety、smoothness、latency、statistics。
- `experiments/`：config-driven runners、seed manager、tuning、holdout。
- `reports/`：CSV/JSON/XLSX/plots、reproducibility manifest。

## 3. 比較組別與公平性
依 Excel `02_G1-G9組別矩陣` 保留 G1–G9：
- G1 NavFn+DWB
- G2 custom A*+RPP
- G3 custom A*+DWB
- G4 custom A*+MPPI
- G5 Smac 2D+RPP（Nav2 baseline）
- G6 Smac Hybrid+RPP
- G7 paper-inspired Voronoi A* + longitudinal PID / lateral MPC
- G8 Hybrid A* + Voronoi Distance Field/Skeleton + RPP（Proposed）
- G9 G8 Global + MPPI（Proposed）

公平比較分三層：
A. 固定 Global / reference path，只比較 Local Controller（G2/G3/G4；G8/G9）。
B. 固定 Local Controller（優先 RPP）比較 Global Planner（G2/G5/G6/G8）。
C. 每組在相同 train/validation map-seed 集合與相同調參評估預算下獨立最佳化，凍結後只在 holdout 評估。
任何插件無法提供相同輸入/輸出或更新率時，記錄 interface mismatch，不得宣稱完全 apples-to-apples。
G7 不可與 G8 混為同一演算法。

## 4. Voronoi 與 smoother 消融
Voronoi：
- V0 Hybrid A* baseline。
- V1 + Distance Field cost。
- V2 + Skeleton guidance。
- V3 + Distance Field + Skeleton。
四組固定 Hybrid A* motion primitives、RPP、footprint、速度限制、碰撞驗證器與地圖/seed。
Smoother：
- S0 raw path。
- S1 cubic B-spline。
- S2 shortcut + B-spline。
- S3 curvature/clearance constrained smoother。
必須對平滑後完整 footprint 做碰撞與 clearance 驗證；失敗回退至已驗證 raw path並記錄 fallback。

## 5. 數學實作要求（不得漏項）
### 論文式 literal implementation
- Eq.(21) obstacle set：動態追蹤障礙物與玻璃障礙物聯集。
- Eq.(22) EDT：`D(p)=min_{o∈O} ||p-o||_2`。
- Eq.(23) raw Voronoi：至少兩個不同最近障礙物等距；離散 nearest-obstacle-label boundary 與 `bwskel` 只能標近似。
- Eq.(24)：`f(n)=g(n)+h(n)+w_v*d_v(n)`；`d_v` 是到最近 Voronoi edge 的距離，不是到 obstacle 的 clearance。論文文字聲稱偏向 skeleton，但該式、拓樸節點搜尋與 `d_v` 的組合有歧義。實作 `paper_literal`，並另外實作清楚定義的 Proposed cost。若 `g,h,d_v` 都以 m 表示，`w_v` 無因次。不得宣稱額外 `w_v*d_v` 一定保有標準 A* admissibility/optimality。
- Eq.(25)：三次 B-spline；knot vector、control point generation、endpoint constraints 需明確寫入 config。
- Eq.(26)：入口長寬判斷；另加旋轉 footprint 投影與安全 margin 的 Proposed version。
- Eq.(27)：`p_entry=K^{-1}[u,v,1]^T*d_entry`；再用外參轉換到 map frame。
- Eq.(28)-(29)：事件觸發路徑更新，另外定義狀態機、timeout、signal validity。

### 控制模型
- Eq.(30)：`xdot=v cos(theta), ydot=v sin(theta), thetadot=omega`。
- Eq.(31)：`e_v=v_ref-v`，連續 PID。離散版必須定義積分法、微分濾波、輸出映射、飽和與 anti-windup。
- Eq.(32) paper literal 必須保留原文矩陣：
  `e = [[cos(theta),-sin(theta),0],[sin(theta),cos(theta),0],[0,0,1]] * [x_ref-x,y_ref-y,theta_ref-theta]^T`
  heading error 做 wrapToPi。
- Eq.(33) paper literal 必須保留：
  `e[k+1]=e[k]+dt*[v[k]cos(e_theta[k]),v[k]sin(e_theta[k]),omega[k]]^T`
  並註明它未明確包含 reference motion terms，且座標慣例須核對；不能直接當成一般移動參考軌跡的完整 tracking error dynamics。
- Corrected model 必須另立版本，採一致的 body-frame error：
  `e_x=cos(theta)*(x_r-x)+sin(theta)*(y_r-y)`
  `e_y=-sin(theta)*(x_r-x)+cos(theta)*(y_r-y)`
  `e_theta=wrapToPi(theta_r-theta)`
  對 reference unicycle `(v_r,omega_r)` 與 actual `(v,omega)` 推導：
  `dot(e_x)=v_r*cos(e_theta)-v+omega*e_y`
  `dot(e_y)=v_r*sin(e_theta)-omega*e_x`
  `dot(e_theta)=omega_r-omega`
  上述三式必須與此 error definition 成對使用，並以有限差分/數值測試驗證符號。
- Corrected MPC objective：
  `J=sum(k=0..N-1)[e_k'Qe_k + omega_k'Romega_k + delta_omega_k'Sdelta_omega_k] + e_N'Q_f e_N`
  `S=0` 時不啟用角速度變化懲罰；`R*omega^2` 是角速度幅值懲罰，不是角速度變化率懲罰。
- 論文 Eq.(34) 的 summation/indexing 顯示可能重複 terminal term，需保留 literal version 並另建 corrected indexing。
- Eq.(35) 論文只列 `|omega|<=omega_max`、`|v|<=v_max`；實作可另加 acceleration、angular acceleration、wheel speed/acceleration limits，但必須標 Proposed。
- Differential drive：
  `omega_R=(v+b*omega/2)/r`
  `omega_L=(v-b*omega/2)/r`
  確認左右輪符號並用正向、原地旋轉測試。
- Minimum clearance 必須由完整 footprint 到障礙物幾何計算；不可用車體中心距離代替。碰撞用 swept footprint 或足夠細 substeps。

## 6. 實驗順序
依 Excel `12_實驗執行順序` P0–P10：
1. Repo/environment audit。
2. Geometry/kinematics/collision unit tests。
3. G2/G5/G6/G8 global planner baseline。
4. V0–V3 Voronoi ablation。
5. S0–S3 smoother ablation。
6. G2/G3/G4 與 G8/G9 local controller comparisons。
7. G7 paper literal / corrected model 分開比較。
8. Closed-loop kinematic simulation：先理想，再逐項加入 noise、latency、dropout、wheel slip。
9. Dynamic obstacle / elevator-door event / safe path switching。
10. LHS pilot → Morris screening → selected continuous params Sobol → NSGA-II Pareto。
11. Freeze config → holdout test → report。

不要一開始就做全因子搜尋。先完成低成本、可解釋的消融。

## 7. 參數最佳化
- 物理參數不可交給 optimizer 任意調整；需由規格或量測取得。
- LHS 每組 20–40 candidates 僅作 pilot 起始建議。
- Morris 10–20 trajectories 作初篩建議。
- Sobol 只對篩選後連續參數做；離散/布林參數分層處理。
- NSGA-II 固定相同 evaluation budget、wall-clock budget、map-seed set。
- Objectives：path length、tracking RMSE、navigation time、runtime/resource cost。
- Hard constraints：collision=0、clearance>=d_safe、actuator constraints、deadline/feasibility。碰撞解不可只靠大 penalty 參與 Pareto。
- Normalization bounds 與代表解權重在正式搜尋前凍結，所有組共用。

## 8. 必須紀錄
每次 run 至少保存：
- metadata：run_id、UTC timestamp、git commit、config hash、group/ablation、evidence tags。
- platform：OS/CPU/GPU/RAM/power mode/clocks/temperature/software/plugin/toolbox versions。
- scenario：map hash/resolution、start/goal、map/dynamic/sensor/optimizer seeds、obstacle truth。
- geometry：footprint polygon、r、b、v/omega/acceleration limits。
- config：planner/controller/smoother/collision checker 完整 YAML/JSON。
- path：raw/final path、length、expanded nodes、planning P50/P95/P99。
- safety：minimum footprint clearance、collision、safety monitor intervention、stop reason。
- tracking：CTE RMSE/P95、heading RMSE、terminal errors、velocity RMSE。
- smoothness：linear/angular acceleration/jerk、peak curvature、wheel acceleration。
- runtime：controller compute P50/P95/P99、callback-to-command latency、deadline misses、solver status/iterations/residual。
- dynamic：TTC（僅在適用假設下）、dynamic clearance、replan count/latency、path switch latency、door state/wait time。
- outcome：success/timeout/failure reason/navigation time/travel distance。
- raw time series：每 control tick 的 pose、reference、v/omega、commands、CTE、clearance、solver status。
- optimizer history：每個 candidate、parameters、objectives、feasibility、constraint violation、eval count、wall time、seed。

失敗樣本不得刪除；summary XLSX 不得取代原始 CSV/JSON。

## 9. 統計與證據
- 靜態 deterministic run：固定 map/start/goal 可重現；多起終點評估空間變化。
- 動態/隨機/雜訊實驗：使用 paired seeds；先至少 30 組 pilot seeds 作初始建議，正式樣本數需依 pilot effect size 或 CI precision 決定。
- 報告 n、mean、SD、median、IQR、95% CI；成功率用 Wilson CI；配對差異用 paired bootstrap CI。
- 不可只報 best run 或只保留成功樣本；outlier 只有在可追溯資料錯誤時才能排除。
- MATLAB Offline、Kinematic Simulation、Isaac Sim PhysX、實體 Measured 分層報告。

## 10. 輸出與交付
- 每次 run：`run_config.json`、`metrics.json`、raw CSV/time series、log、plots。
- 總表：更新 Excel（沿用 v3 sheet 結構），新增每組彙總、paired comparison、Pareto front、holdout results。
- 報告：`experiment_protocol.md`、`math_validation_report.md`、`reproducibility_manifest.md`、`failure_analysis.md`。
- 先完成 P0–P2 並回報結果；正式執行 P3 之後的長時間 benchmark 前，先列出預估運算量與待確認項目。
