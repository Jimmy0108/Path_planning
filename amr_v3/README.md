# AMR 導航實驗結果
兩圖各 97 顆配對種子，Kinematic Simulation，Proposed。G6 的完整可行率最高。G3 僅通過 5/6 驗證任務，保留作診斷。H1、H2 為兩種固定合成場景，比例只描述這兩張圖。
|組別|全域|局部|抵達 /194|可行 /194|可行率|橫偏 cm|時間 s|淨空 cm|
|---|---|---|---:|---:|---:|---:|---:|---:|
|G1|NavFn|DWB|179|178|91.8%|2.35|35.75|63.36|
|G2|自建 A*|RPP|178|178|91.8%|0.96|45.94|28.50|
|G3|自建 A*|DWB|172|172|88.7%|5.13|33.22|27.95|
|G4|自建 A*|MPPI|185|185|95.4%|2.07|39.00|33.50|
|G5|Smac2D|RPP|174|169|87.1%|0.87|35.85|63.03|
|G6|SmacHybrid|RPP|188|188|96.9%|0.54|34.54|62.63|
|G7|Voronoi 加權 A*|PID＋MPC 修正版|131|0|0.0%|3.91|35.81|23.89|
|G8|Hybrid A*＋距離場與骨架|RPP|167|166|85.6%|0.47|35.38|45.49|
|G9|Hybrid A*＋距離場與骨架|MPPI|170|170|87.6%|0.93|42.71|39.89|

均值限抵達任務。G7 的 131 次抵達皆因輪滑模型下的地面角加速度峰值 2.427–2.598 rad/s² 超過假設 2.4 rad/s² 限制。致動命令合規且無回呼超期。其餘 32 次監督停車，31 次僅估計位置或航向達標。訓練和驗證只有一階延遲，保留集加入全部擾動。不得回頭用保留集調參。
MATLAB 與本機 Humble 插件，外框、動態限制待辨識。各次資料位於 results/<run_id>。程式、參數和原始時序見各階段 _sources、run_config.json、ticks.csv.gz。
[完整工作簿](reports/final/AMR_decision.xlsx) · [結果圖](reports/final/AMR_report.pdf) · [數學驗證](reports/math_validation_report.md) · [復現](reports/final/reproducibility_manifest.md) · [失敗原因](reports/final/failure_analysis.md) · [場景](reports/maps/AMR_maps.pdf)