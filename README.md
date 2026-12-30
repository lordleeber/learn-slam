# learn-slam

從剛體轉換、最佳化、相機與 IMU 模型一路做到「SLAM 位姿進 PX4 飛控、關掉 GPS 也能定點」的學習路線。
每個 step 是一個 PR，交付程式碼、驗收證據與一章教學頁。完整規劃見 [`ROADMAP.md`](ROADMAP.md)。

**預設讀者**：會 C++、Python、Linux 與 ROS 2，但沒有系統學過 SLAM 的工程師。

## 進度（照實寫）

| Step | 內容 | 狀態 |
|---|---|---|
| 1 | repo 骨架、環境盤點、評估工具基線 | 完成。基線記錄在雲端容器（Ubuntu 24.04、4 核、15.7 GiB RAM、**無 GPU**）實測的數據 |
| 2 | ORB-SLAM3 重建腳本與 EuRoC 離線基線 | 完成。同一台雲端容器實測：四種模式 × MH_01_easy、V1_02_medium，各 5 次 |
| 3 | EuRoC ROS 2 bag 與 Jazzy wrapper 基線 | 完成。同一台雲端容器實測 40 次；驗收標準依實測改寫過兩條（見 ROADMAP step-3） |
| 4 | PX4 v1.17.0 SITL ＋ Gazebo Harmonic，自建雙目＋IMU 機體，GPS 飛行基線 | 完成。同一台雲端容器（沒有 GPU，軟體算圖）連飛 3 次；GPS 水平誤差中位數 0.61～0.65 m、最大 1.36 m |
| 5 | 完美視覺：Gazebo 真值走 EKF2 外部視覺，關 GPS 定點 | 完成。定點 60 秒連續 5 次，機體漂移中位數 1.8～2.0 mm、最大 4.5 mm（SLAM 版本的上限）；step-4 的 0.12 s 是 `EKF2_GPS_DELAY` 預設 110 ms |
| 6 | SO(3)/SE(3) 手刻與測試 | 完成。10,000 組旋轉向量 `log(exp(φ))` 最大誤差 1.5e-15、和 Sophus 一致；右 Jacobian 對數值微分相對誤差最大 3.7e-11 |
| 7 | 高斯牛頓／LM 手刻，Ceres 解 BAL | 完成。手刻 GN 和 Ceres 的最小平方解差 2.6e-11；BAL 平均重投影誤差 6.72 → 0.42 px。第一條驗收依 poyi 的選擇改成對 Ceres 解比（見 ROADMAP step-7） |
| 8 | GTSAM 位姿圖與邊緣化 | 完成。一圈 2D 里程計加一條迴環邊：終點誤差 0.558 → 0.035 m、終點 σ 0.44 m → 0.02 m；手算 3 變數 Schur 補和程式差 1.7e-15 |
| 9 | 相機模型、標定、兩視圖幾何 | 完成。標定留出影像平均重投影誤差 0.18 px；MH_01 兩影格 26 組 R 全部 < 1°、t 方向中位數 2.1°（92% < 5°）；t 方向那條驗收依實測改寫過（見 ROADMAP step-9）；純旋轉、共平面時哪個模型失敗已記錄 |
| 10 | IMU 積分與預積分 | 完成。MH_01 純積分用真值零偏時 10 秒差 1～2.3 m、60 秒 69～330 m；手寫預積分兩種寫法對 GTSAM 差 ≤ 1e-12；陀螺零偏改 0.01 rad/s，1 秒視窗一階修正對重新積分 Δp 差 4e-5 m |
| 11 | 雙目 VO | 完成。MH_01 全程 3682 幀，ORB、KLT 兩種前端各 5 次都沒有丟追蹤；ATE（SE(3)）中位數 ORB 0.140 m、KLT 0.118 m（ORB-SLAM3 雙目 0.030 m），是 step-13 的對照組 |
| 12 | 單目 VO 與尺度漂移特性化 | 完成。MH_01 單目 5 次全程追到，Sim(3) ATE 中位數 0.70 m（雙目 0.12 m）；每 10 m 的估測／真值距離比 0.88～1.11，有一次中途掉到 1/7（0.64～5.10）；雙目 KLT 不調尺度也在 0.978～0.998。特徵法與直接法的取捨寫在基線 |
| 13 | 滑動視窗局部 BA | 完成。MH_01 同前端、同種子只差 BA：ATE 中位數 ORB 0.108 → 0.083 m（5 對都變小）、KLT 0.108 → 0.067 m（5 對裡 4 對）；追蹤率不變；每幀耗時平均 ORB 16.5 → 40.3 ms、KLT 6.3 → 26.1 ms（懸停時視窗累積到 500 多幀）。順便修了 step-11 PnP 在平面上的另一個解，對照組改成修正後的追蹤器 |
| 14 | 詞袋迴環與重定位 | 完成（迴環「對」的條件由 poyi 選定為位置、傾斜、航向分開判）。MH_01 ORB、KLT 各 5 次：迴環 ATE 中位數 ORB 0.129 → 0.046 m、KLT 0.072 → 0.046 m（10 次都變小）；迴環位置、傾斜、航向分開判時 ORB 49/49、KLT 25/25 正確，recall 0.32、0.26（整個旋轉 < 3° 時 19/49、10/25，差在 MH 真值的航向約 4°）；MH_01 的地圖在 MH_02 第 0 幀就重定位，啟動到成功 4～5 s。ORB-SLAM3 的 `mnFullBAIdx`：舊的全域 BA 結果會被套用，加延遲可重現；這一步不加 patch |
| 15 | VIO 對照基線（OpenVINS；VINS-Fusion 由 poyi 決定跳過） | 完成。OpenVINS 雙目＋IMU、不用 ROS：ATE（SE(3)）V1_01 0.065 m、V2_03 0.117 m，5 次逐次相同；每幀中位數 10.1、8.1 ms。時間偏移 +20 ms、外參 +2° 在線上標定開著時都撐住；關掉線上標定時 +20 ms 讓 V2_03 發散到 5.5 m |
| 16 | Gazebo 影像餵 ORB-SLAM3（不進飛控） | 完成。step-4 的世界沒有紋理，ORB-SLAM3 一個關鍵幀都建不起來，所以加了有紋理的世界重錄方形航線；也修了 step-4 模型 IMU 偏差的換算（漂移快 22 倍）。SE(3) ATE 中位數：離線雙目 0.068 m、雙目＋IMU 0.103 m（各 15 次），即時 0.067、0.096 m（各 5 次）；即時位姿收到率 100%，延遲中位數模擬時間 90～96 ms |
| 17 | SLAM 位姿送進 EKF2，GPS 與外部視覺並存 | 完成。`tools/slam_to_px4.py` 把 ORB-SLAM3 的位姿轉成 FRD、送到 `/fmu/in/vehicle_visual_odometry`，換世界時加 `reset_counter`。融合的 10 次 `cs_ev_pos` 都 100% 為真，PX4 端延遲中位數 96～100 ms；水平誤差 GPS 0.03 m、SLAM 0.08～0.09 m、EKF 不融合 0.042 m、融合雙目＋IMU 0.055 m、融合雙目 0.302 m（EKF2 記住了起飛前約 6° 的航向誤差） |
| 18 | 關 GPS，只靠 SLAM 定點 60 秒（最終鏈路） | 完成。GPS＋SLAM 起飛、定點 30 s 後 `param set EKF2_GPS_CTRL 0`、只靠 SLAM 再定點 60 s：雙目 5/5，水平漂移中位數 0.8～3.2 cm、最大 1.9～5.3 cm；雙目＋IMU 5/5，最大 10.3～13.5 cm（懸停時 IMU 初始化不了，每幾秒重設地圖）。step-5 完美視覺最大 3.6～12.4 mm；全部 < 0.5 m，門檻維持 |
| 19 | 故障注入特性化：時間戳偏移、外參誤差、影像中斷 | 完成。在 step-18 的最終鏈路上每種 3 次，都沒有離開 Position 模式：時間戳 +100 ms 被 PX4 截成「延遲 0」（實際只偏 96 ms），外參 +2° 被 EKF2 的姿態誤差濾波器吸收，兩者懸停時都看不出來；影像中斷 3 s 時 0.55 s 停融合、純慣性推算 2.7 s、只漂 0.8～2.0 cm。要修的 5 項排成 step-21 |
| 20 | （選修）換引擎接進同一鏈路：OpenVINS | 完成。SLAM 節點加 OpenVINS 引擎（`openvins_node`），step-18 腳本原樣、只用 `SLAM_NODE` 換節點：5/5，關 GPS 後最大漂移 2.0～4.4 cm（ORB-SLAM3 雙目 1.9～5.3、雙目＋IMU 10.3～13.5）；不換世界（ORB-SLAM3 雙目＋IMU 整趟 36～43 次）、PX4 端延遲 72 ms（雙目 96）、每幀 12～14 ms（34～41）；降落著地時 OpenVINS 誤差 4～21 cm（試飛一次著地後發散到 2.4 m） |
| 21 | 修整合行為（step-17～20 的發現） | 完成。報告在 PX4 端延遲 ≤ 0 超過 10% 時警告（step-19 的 +100 ms 3/3）；影像中斷 4 s 撐住、5 s 以上 4.6 s 時退到 Altitude 並落地；關 GPS 後飛 1.4 m 小方形時 +100 ms 看得出來（回原點差 8～19 cm）、+2° 看不出來；轉換節點在 EKF 航向收斂後送一次 `reset_counter`（預設 2°），step-17 雙目融合 EKF 誤差 0.302 → 0.044 m；雙目＋IMU 先飛一段可以不換世界、但懸停 50 s 後漂（預設維持雙目）；OpenVINS 加健康檢查，著地後擋下。step-18 的批次重跑 5 次：5/5，最大漂移 2.7～4.3 cm（step-18 1.9～5.3） |

step-1 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `tests/`（pytest，離線） | 雲端容器全過 |
| `scripts/setup_third_party.sh` 在新 clone 跑兩次、第二次全部跳過、弄壞 patch 時非零退出 | 雲端容器驗過 |
| `scripts/check_env.sh` | 雲端容器跑過，輸出在 `docs/baseline.md`（GPU／CUDA／driver 記為未偵測到） |
| `tools/eval_traj.py` 特性化 | 雲端容器在 EuRoC MH_01_easy 與 V1_02_medium 真值上驗過 |
| `scripts/fetch_euroc.sh` | 雲端容器實際下載 MH_01_easy、V1_01_easy、V1_02_medium 並驗過；兩個房間壓縮檔的 sha256 已釘在 `scripts/euroc.sha256` |

step-2 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `scripts/setup_third_party.sh pangolin orbslam3`（Pangolin 0.9.6、ORB-SLAM3 v1.0 加 3 個 patch） | 雲端容器在新 clone 上建兩次：第一次建好、第二次全部跳過 |
| `scripts/run_orbslam3_euroc.sh`（關畫面、限時、收屍、評估） | 雲端容器跑完 40 次；結束後 `pgrep` 沒有殘留；結果在 `docs/baseline.md` step-2 段 |
| ORB-SLAM3 的 Pangolin 畫面（viewer） | 沒驗：容器沒有螢幕，批次一律關畫面 |
| 工作站上的 ORB-SLAM3 基線 | 還沒量（step-4 前在工作站重跑一次，和雲端容器的數字對照） |

step-3 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `scripts/setup_third_party.sh ros2`（ROS 2 Jazzy 官方二進位包） | 雲端容器在新 clone 上跑兩次：第一次 2 分鐘、第二次跳過 |
| `scripts/convert_euroc_bag.sh`（EuRoC → ROS 2 MCAP，逐筆對照） | 雲端容器轉了 MH_01_easy、V1_02_medium |
| `scripts/run_ros2_euroc.sh`（bag play ＋ 節點 ＋ 獨立訂閱端） | 雲端容器跑完 40 次，每次收到＝發出；不相容 QoS 收到 0 筆；結果在 `docs/baseline.md` step-3 段 |
| 即時位姿在 ORB-SLAM3 換座標系時會跳（G16） | 量到了、節點會標記；step-17 起用 `reset_counter` 告訴 EKF2 |
| 工作站上的數字 | 還沒量 |

step-4 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| PX4 v1.17.0、px4_msgs、XRCE agent、ros_gz 照鎖定檔重建（`setup_third_party.sh`、`build_px4_sitl.sh`、`build_px4_msgs.sh`、`build_ros_gz.sh`） | 雲端容器在新 clone 上從零重建過（時間在 `docs/baseline.md` step-4 段） |
| Gazebo Harmonic（apt，`scripts/px4-gz.apt`） | 照 PX4 `ubuntu.sh` 裝；沒有 GPU，相機是軟體算圖，即時倍率約 0.45 |
| `scripts/run_sitl_gps_square.sh`（自動起飛、20 m 方形、降落、錄 bag、自我終結） | Gazebo 連跑 3 次都成功，沒有殘留；GPS 水平誤差中位數 0.61～0.65 m、最大 1.36 m |
| 估計比 Gazebo 真值早約 0.12 s | 量到了；step-5 查到原因是 `EKF2_GPS_DELAY` 預設 110 ms（設 0 後中位數 0.12 m） |
| 工作站與 GPU 上的數字 | 還沒量 |

step-5 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| Gazebo 真值（`x500_vision`）走 EKF2 外部視覺、開機就關 GPS（`scripts/px4_ev.params`） | 從 PX4 的 ULog 確認：EV 四個旗標全真、GPS 三個旗標全假 |
| `scripts/run_sitl_perfect_ev_hold.sh`（起飛、Position 模式定點 60 秒、降落、自我終結） | 連續 5 次成功；機體漂移中位數 1.8～2.0 mm、最大 3.6～4.5 mm |
| 飛行中關 GPS | `failure gps off` 在 Gazebo Harmonic 沒有作用；`param set EKF2_GPS_CTRL 0` 有效（各 1 次） |
| 反例：`EKF2_EV_CTRL 0` | 旗標 0.08 s 變假，4.1 s 後降成 Altitude 模式（1 次） |
| 用 SLAM 代替真值 | step-17 做了 GPS 開著的融合；step-18 關 GPS 定點（連續 5 次） |

step-6 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `lie/`（SO(3)/SE(3) 的 hat、vee、Exp、Log、伴隨、左右 Jacobian 與反 Jacobian） | GoogleTest 16 個全過；對 Sophus 1.24.6、數值微分、long double 冪級數都驗過 |
| Sophus 的 SE(3) Exp 接近 0 時差到 8e-8 | 量到了、找到原因（`docs/baseline.md` step-6 §4） |
| float、自動微分、效能 | 還沒做 |

step-7 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `optim/` 手刻 GN、LM（y = exp(ax² + bx + c)） | GoogleTest 全過；和 Ceres 解同一組殘差差 2.6e-11；cost 曲線由 `curve_fit_run` 輸出 |
| BAL problem-16-22106（Ceres 原始碼附的檔案）用 Ceres 解 | 平均重投影誤差 6.717 → 0.423 px；DENSE_SCHUR、SPARSE_SCHUR、ITERATIVE_SCHUR、SPARSE_NORMAL_CHOLESKY 的耗時記在 `docs/baseline.md` |
| BAL 官網的原檔、更大的 BAL 問題 | 沒驗：官網從雲端容器連不到 |
| Ceres 角軸旋轉在 θ ≈ 1e-10～1e-8 的導數不準 | 量到了（`docs/baseline.md` step-7 §4）；`bal::rotate` 改用級數 |

step-8 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `graph/` 2D 位姿圖（GTSAM LM、`Marginals`、iSAM2） | GoogleTest 全過；協方差對一階傳播、反 Hessian 一致到 1e-9，500 次 Monte Carlo NEES 平均 2.93～2.94 |
| 3 變數 Schur 補手算 | 和程式、GTSAM 差 < 2e-15 |
| 錯誤迴環、robust kernel、公開位姿圖資料集、iSAM2 耗時 | 還沒做 |

step-9 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `scripts/fetch_euroc_calib.sh`（EuRoC 標定序列，4.4 GB） | 雲端容器實際下載並驗過 MD5；SHA-256 已釘在 `scripts/euroc.sha256`；第二次跑會跳過 |
| `vision/` 相機模型、三角化、8 點法、Sampson 精修 | GoogleTest 全過；對 OpenCV 的對應函式驗過 |
| cam0 標定（棋盤格序列） | 留出 60 張平均 0.184 px；fx、fy 比 EuRoC 大約 1.4%，原因沒查 |
| MH_01 兩影格（26 組） | R 全部 < 1°；t 方向 24/26 < 5°，兩組超過的原因查過（轉得快、場景遠）；每 10 幀一組 255 組的分布記在基線 |
| 雙目外參、相機-IMU 標定、Kalibr、AprilGrid 序列、自己的相機 | 還沒做 |

step-10 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `imu/` 純積分、預積分（Manifold、Tangent）、零偏 Jacobian | GoogleTest 全過；對 GTSAM 4.3 的兩個預積分類別、有限差分的重新積分都驗過 |
| MH_01 純積分（5 個起點 × 60 秒） | 誤差曲線記在 `docs/baseline.md` step-10 段 |
| 預積分的雜訊協方差、加速度計零偏在 EuRoC 上的一階修正差距 | 還沒做 |

step-11 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `vo/` 校正、雙目配對、ORB／KLT 追蹤、PnP、關鍵幀 | GoogleTest 全過：校正對 OpenCV 的 `undistortPoints`、追蹤對算圖做出的已知運動 |
| MH_01 全程（ORB、KLT 各 5 次，`scripts/run_vo_euroc.sh`） | 0 幀丟失；ATE、RPE、每幀耗時記在 `docs/baseline.md` step-11 段 |
| step-9 的兩組大誤差（第 1000、1800 幀） | 雙目 VO 的平移方向誤差 0.6°～4.0°（兩影格是 9.9°、6.4°） |
| 其他 EuRoC 序列、BA、迴環、和 ORB-SLAM3 前端逐項比較 | 還沒做（BA 是 step-13） |

step-12 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `vo/` 單目 VO（初始化、三角化、PnP、重新初始化） | GoogleTest 全過：算圖的合成場景，已知運動；靜止、純旋轉不初始化 |
| MH_01 單目 5 次（`scripts/run_vo_euroc.sh --frontends mono`） | Sim(3) ATE、每 10 m 距離比記在 `docs/baseline.md` step-12 段 |
| 特徵法與直接法的取捨 | 寫了；依據是 DSO 論文頁摘要，沒實作直接法 |
| 停著時尺度掉到 1/7、雙目距離系統性短約 1% 的原因 | 還沒查 |

step-13 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `vo/` 局部 BA（Ceres）、接進雙目追蹤器、關掉時和 step-11 一樣 | GoogleTest 全過：合成觀測還原擾動、固定幀不動、Huber 擋外點；算圖場景上 BA 開著不丟追蹤 |
| MH_01 BA 關與開（ORB、KLT 各 5 對，`tools/compare_vo.py` 一對一比） | ATE、追蹤率、每幀耗時、限制位姿數的取捨記在 `docs/baseline.md` step-13 段 |
| step-11 PnP 在平面上的另一個解 | 修了（合成 60 幀 1.5 m → < 5 cm）；MH_01 的 step-11 數字跟著變 |
| 其他序列、變差的兩對與合成場景上 BA 變差的原因、和 ORB-SLAM3 的差距 | 還沒做 |

step-14 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `loop/`（DBoW2＋ORBvoc 詞袋、PnP 雙向驗證、GTSAM 位姿圖、地圖存讀、重定位） | GoogleTest 10 個全過：算圖場景上找到回到起點的迴環且位姿正確、不回頭的路徑沒有迴環、要連續兩次、迴環邊消掉漂移、地圖存讀後重定位 |
| MH_01 迴環（ORB、KLT 各 5 次，`scripts/run_loop_euroc.sh`） | precision、recall、修正前後 ATE 記在 `docs/baseline.md` step-14 段；正確的條件看過結果才改（航向另外判），兩種條件的數字都記了 |
| MH_01 地圖在 MH_02 重定位 | 10 張地圖都在第 0 幀成功，時間、誤差、錯的次數記在基線 |
| ORB-SLAM3 舊的全域 BA 結果被套用 | 在不進 repo 的副本加印訊息與延遲重現；沒有改 patch |
| 其他序列、邊走邊修、重定位接回丟失的追蹤、真值航向漂移的推論（沒排除相機標定）、step-2 V1_02 單目 0.84 m 的原因 | 還沒做 |

step-15 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `scripts/setup_third_party.sh openvins`（OpenVINS master 6948812、不用 ROS、`subdir=ov_msckf`） | 雲端容器建好（約 2.5 分鐘）；v2.7 和 Ceres 2.2 不相容，所以不用 tag |
| `vio/`（EuRoC 讀檔、餵資料的時機、JPL 四元數換成位姿）、`openvins_euroc` | GoogleTest 4 個全過；V1_01、V2_03 各 5 次，ATE 與每幀耗時記在 `docs/baseline.md` step-15 段 |
| 時間偏移 +20 ms、外參 +2°（`tools/perturb_openvins_config.py`），線上標定開與關 | 各 5 次，記在基線 |
| VINS-Fusion、4-DoF 對齊、其他序列、多執行緒或即時播放下的變異、機上電腦的耗時、OpenVINS 的 ROS 2 版 | 還沒做 |

step-16 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| 有紋理的世界（`sim/worlds/learn_slam_arena.sdf`、`sim/models/learn_slam_arena`、`tools/make_arena_textures.py`） | 雲端容器（軟體算圖）飛了 3＋10 次方形航線，全部完成；紋理可重現 |
| ORB-SLAM3 設定（`sim/orbslam3/x500_stereo.yaml`） | 內參對過 camera_info，外參用真值投影對過；離線 30 次、即時 10 次全部追到底 |
| step-4 模型的 IMU 偏差參數 | 照 gz-sensors 8 的公式改正，靜止時和真值差 0.01 m/s² 以內 |
| `scripts/run_ros2_sim_replay.sh`、`run_sitl_gps_square.sh --world arena --slam MODE`、`tools/eval_sim_slam.py`、`summarize_sim_slam.py` | 跑完、結果在 `docs/baseline.md` step-16 段 |
| GPU、真的即時、動態模糊等相機效果、其他航線與世界、工作站上的數字 | 還沒做 |

step-17 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `tools/slam_to_px4.py`（FRD、`timestamp_sample`、`reset_counter`） | 換算對 PX4 GZBridge 的公式測過；雲端容器飛了 10 次融合、5 次對照，全部完成 |
| SLAM 節點的 `world_frame_epochs` | 假引擎測過整條 ROS 2 鏈；實飛時雙目＋IMU 每次 5～6 次換世界都送到 EKF2，沒有被當成移動 |
| `scripts/px4_ev_slam.params`、`px4_params_ev.sh --slam`、`run_sitl_gps_square.sh --ev`、`tools/sitl_slam_ev_report.py` | 跑完、結果在 `docs/baseline.md` step-17 段 |
| 真實 GPS 雜訊下的效果、EKF 起飛前航向誤差的原因、工作站上的數字 | 還沒做 |

step-18 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `scripts/run_sitl_slam_ev_hold.sh`（`run_sitl_gps_square.sh --hold --gps-off-at` 的包裝） | 雙目、雙目＋IMU 各連續 5 次成功，沒有離開 Position 模式、沒有殘留程序 |
| `tools/sitl_slam_hold_report.py`（關 GPS 後的漂移、EKF 估計、旗標） | 跑完、結果在 `docs/baseline.md` step-18 段 |
| 其他定點位置與世界、更長的定點、移動中只靠 SLAM、雙目＋IMU 先運動再懸停、工作站上的數字 | 還沒做 |

step-19 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `tools/slam_to_px4.py` 的 `--fault-dt-ms`、`--fault-rot-deg`、`--fault-drop`（`run_sitl_slam_ev_hold.sh --fault`） | 單元測試；三種各飛 3 次，結果在 `docs/baseline.md` step-19 段 |
| `tools/sitl_slam_hold_report.py` 的延遲、拒收、影像中斷前後 | 跑完三批 |
| 移動中的故障、其他大小與軸、更長的中斷 | 還沒做（ROADMAP step-21） |

step-20 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `openvins_node`（`ros2/learn_slam_orbslam3/src/openvins_engine.cpp`、`sim/openvins/x500_stereo/`） | 測試；step-16 的 bag 重播一次 ATE 0.139 m；step-18 腳本原樣 5 次成功，結果在 `docs/baseline.md` step-20 段 |
| 降落著地時 OpenVINS 誤差變大、發散的原因、方形航線上比 ORB-SLAM3 差的原因、起飛後才送視覺對航向的影響、線 A 的自製 VO | 還沒做 |

step-21 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `tools/sitl_slam_hold_report.py` 的延遲 ≤ 0 警告 | 測試；重算 step-18～20 的批次與本步的移動批次 |
| `tools/px4_hold_mission.py` 的推桿動作（`--square`、`--move`） | 測試；三種故障各飛 3 次小方形，結果在 `docs/baseline.md` step-21 段 |
| `tools/slam_to_px4.py` 的航向同步（`--ev-heading-sync`，預設 2°） | 測試；step-17 雙目融合批次 5 次、step-18 批次 5 次 |
| `feature_health.hpp`、OpenVINS 健康檢查 | 測試（c++ 直接編）；step-16 bag 重播；step-18 腳本 OpenVINS 各 5 次（門檻 10、12） |
| 懸停時 EKF 航向約 6° 的錯、ORB-SLAM3 雙目＋IMU 初始化後懸停漂、OpenVINS 降落中的發散、每種中斷長度多飛幾次、更大的移動 | 還沒做 |

## 快速開始

在 repo 根目錄：

```bash
scripts/check_env.sh                      # 盤點這台機器
scripts/setup_third_party.sh              # 建 evo、Ceres、GTSAM、Sophus（缺 apt 套件會告訴你要裝什麼）
.venv/bin/python -m pytest                # 測試
scripts/fetch_euroc.sh                    # 下載 EuRoC（約 19 GB 壓縮檔，解開約 6 GB）
scripts/baseline_eval_traj.sh             # 評估工具特性化，預設用 MH_01_easy 真值
scripts/setup_third_party.sh pangolin orbslam3   # ORB-SLAM3（GPLv3，只建在 third_party/，不進 repo）
scripts/run_orbslam3_euroc.sh             # ORB-SLAM3 EuRoC 基線：4 種模式 × 2 段序列 × 5 次，約 100 分鐘
scripts/setup_third_party.sh ros2         # ROS 2 Jazzy 官方二進位包（缺 apt 套件會告訴你要裝什麼）
scripts/convert_euroc_bag.sh MH_01_easy V1_02_medium   # EuRoC 轉成 ROS 2 bag
scripts/build_ros2_pkgs.sh                # 編 ros2/learn_slam_orbslam3（ORB-SLAM3 要先照鎖定檔重建）
scripts/run_ros2_euroc.sh                 # ROS 2 基線：同 step-2 的 40 次，在獨立訂閱端量，約 105 分鐘
# step-4：先照 scripts/px4-gz.apt 檔頭加 packages.osrfoundation.org 的 apt 來源，再裝裡面的套件
LEARN_SLAM_PYTHON=python3.12 scripts/setup_third_party.sh px4py px4 px4_msgs xrce_agent \
    gz_tools_vendor gz_msgs_vendor gz_transport_vendor actuator_msgs gps_umd marine_msgs vision_msgs ros_gz
scripts/build_px4_sitl.sh --require-gz    # PX4 SITL，要有 Gazebo bridge
scripts/build_px4_msgs.sh                 # px4_msgs（純 CMake）
scripts/build_ros_gz.sh                   # ros_gz_bridge 與它要的套件（純 CMake）
scripts/run_sitl_gps_square.sh            # GPS 飛行基線：Gazebo 連跑 3 次（--sim sih 不用 Gazebo）
.venv/bin/python tools/sitl_gps_report.py out/sitl_gps_square   # GPS 誤差、感測器頻率與時間戳
scripts/run_sitl_perfect_ev_hold.sh       # step-5：真值當外部視覺、關 GPS，定點 60 秒 × 5
.venv/bin/python tools/sitl_ev_report.py out/sitl_ev_hold        # 融合旗標、漂移、估計誤差（PX4 的 ULog）
scripts/build_lie.sh && build/lie/lie_tests && build/lie/lie_check   # step-6：SO(3)/SE(3) 手刻、對 Sophus 的測試、驗收數字
scripts/build_optim.sh && build/optim/optim_tests && build/optim/curve_fit_run && scripts/run_bal.sh   # step-7：GN／LM 手刻、Ceres 解 BAL
scripts/build_graph.sh && build/graph/graph_tests && build/graph/pose_graph_run && build/graph/schur_check   # step-8：GTSAM 位姿圖、Schur 補
scripts/fetch_euroc_calib.sh cam_checkerboard   # step-9：EuRoC 標定序列（4.4 GB 壓縮檔，只解出棋盤格序列約 1.7 GB）
scripts/build_vision.sh && build/vision/vision_tests && build/vision/degeneracy_run   # step-9：相機模型、兩視圖幾何、退化場景
build/vision/calib_run --seq datasets/euroc/calibration/cam_checkerboard --euroc-yaml datasets/euroc/MH_01_easy/mav0/cam0/sensor.yaml
build/vision/two_view_run --seq datasets/euroc/MH_01_easy   # step-9：兩影格 → R, t → 三角化 → PnP，對真值
scripts/build_imu.sh && build/imu/imu_tests   # step-10：IMU 純積分與預積分，對 GTSAM
build/imu/imu_integrate_run --seq datasets/euroc/MH_01_easy && build/imu/preint_run --seq datasets/euroc/MH_01_easy
scripts/build_vo.sh && build/vo/vo_tests   # step-11：雙目 VO
scripts/run_vo_euroc.sh                    # step-11：MH_01 上 ORB、KLT 各 5 次，約 10 分鐘
scripts/run_vo_euroc.sh --frontends "klt mono" --out out/vo_mono   # step-12：加上單目（Sim(3)、每 10 m 尺度比），約 8 分鐘
scripts/run_vo_euroc.sh --ba-window 3 --out out/vo_ba3              # step-13：局部 BA，約 25 分鐘（--ba-max-frames 30 約 11 分鐘）
scripts/build_loop.sh && build/loop/loop_tests   # step-14：迴環與重定位（要先有 step-2 的 ORB-SLAM3 原始碼與 ORBvoc.txt、step-7 的 Ceres、step-8 的 GTSAM）
scripts/fetch_euroc.sh MH_02_easy        # step-14：重定位用的 MH_02（和 MH_01 同一個壓縮檔）
scripts/run_loop_euroc.sh                # step-14：MH_01 建圖＋迴環、MH_02 重定位，ORB、KLT 各 5 次，約 16 分鐘
scripts/setup_third_party.sh openvins && scripts/build_vio.sh && build/vio/vio_tests   # step-15：OpenVINS（要 libboost-filesystem-dev）
scripts/fetch_euroc.sh V1_01_easy V2_03_difficult   # step-15：兩個 Vicon 房間的序列（V2 要下載 5.7 GB）
scripts/run_openvins_euroc.sh                       # step-15：V1_01、V2_03 各 5 次，約 6 分鐘；--dt-s 0.02、--rot-deg 2、--online-calib off 做擾動
scripts/run_sitl_gps_square.sh --world arena --out out/s16_bags     # step-16：有紋理的世界錄 3 次方形航線 bag，約 5 分鐘
scripts/run_ros2_sim_replay.sh --bags "out/s16_bags/run1/bag out/s16_bags/run2/bag out/s16_bags/run3/bag"   # 離線重播，3 bag × 2 模式 × 5 次，約 55 分鐘
scripts/run_sitl_gps_square.sh --world arena --slam stereo_inertial --runs 5 --out out/s16_live_si   # 即時，約 11 分鐘
scripts/run_sitl_gps_square.sh --world arena --slam stereo_inertial --ev --runs 5 --out out/s17_ev_si   # step-17：SLAM 送進 EKF2（GPS 開著），約 13 分鐘
.venv/bin/python tools/sitl_slam_ev_report.py out/s17_ev_si    # cs_ev_pos、innovation、GPS／SLAM／EKF 對真值（PX4 的 ULog）
scripts/run_sitl_slam_ev_hold.sh --out out/s18_st      # step-18：最終鏈路，雙目 5 次（GPS＋SLAM 起飛、關 GPS、定點 60 s），約 25 分鐘；--slam stereo_inertial 換模式
.venv/bin/python tools/sitl_slam_hold_report.py out/s18_st    # 關 GPS 後的水平漂移（中位數、最大）對 0.5 m
scripts/run_sitl_slam_ev_hold.sh --runs 3 --fault drop=80:3 --out out/s19_drop3   # step-19：故障注入（dt=100、rot=2:y、drop=80:3），每種約 15 分鐘
SLAM_NODE=$PWD/build/ros2/learn_slam_orbslam3/openvins_node scripts/run_sitl_slam_ev_hold.sh --slam stereo_inertial --out out/s20_ov   # step-20：同一腳本換成 OpenVINS，5 次約 20 分鐘
scripts/run_sitl_slam_ev_hold.sh --runs 3 --square 40:3:0.3 --fault dt=100 --out out/s21_mv_dt100   # step-21：關 GPS 後飛小方形時注入故障，約 15 分鐘
scripts/run_sitl_gps_square.sh --world arena --slam stereo --ev --runs 5 --out out/s21_ev_st   # step-21：step-17 的雙目融合，現在預設有航向同步（--ev-heading-sync 0 重現 step-17）
.venv/bin/python tools/compare_vo.py --base out/vo_euroc --test out/vo_ba3 --out-dir out/vo_ba3_compare   # 同種子一對一比
```

評估一條軌跡（對齊方式一定要指定：`none`、`se3`、`sim3`）：

```bash
.venv/bin/python tools/eval_traj.py --est est.tum --est-format tum \
    --ref datasets/euroc/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv --ref-format euroc \
    --align se3 --out-dir out/
```

## 目錄

| 路徑 | 內容 |
|---|---|
| `ROADMAP.md` | 規劃：目標、選型、工作流程規則、20 個 step |
| `CLAUDE.md` | build／測試指令、PR 流程、repo 慣例 |
| `scripts/` | 環境盤點、第三方重建、資料下載、基線編排（含 `run_orbslam3_euroc.sh`） |
| `tools/` | `eval_traj.py`（evo 包裝）、`perturb_traj.py`、`euroc_cam_gt.py`（cam0 真值）、`summarize_orbslam3.py`、`inspect_euroc_bag.py`、`odom_recorder.py`、`odom_stats.py`、`summarize_ros2_euroc.py`、`px4_square_mission.py`／`px4_square_flight.py`（自動飛方形）、`gps_truth_error.py`、`sitl_gps_report.py`、`time_lag.py`、`px4_hold_mission.py`／`px4_hold_flight.py`（Position 模式定點）、`sitl_ev_report.py`、`summarize_vo.py`、`relative_motion.py`（指定幀對的相對運動對真值）、`scale_drift.py`（每 10 m 估測／真值距離）、`compare_vo.py`、`loop_eval.py`（迴環對真值、recall）、`reloc_eval.py`（重定位對真值）、`perturb_openvins_config.py`（OpenVINS 設定加標定誤差）、`summarize_vio.py`、`make_arena_textures.py`（step-16 世界的紋理）、`sim_truth.py`（Gazebo 真值換到相機或 IMU 座標）、`eval_sim_slam.py`、`summarize_sim_slam.py`、`slam_to_px4.py`（SLAM 位姿轉 PX4 外部視覺）、`sitl_slam_ev_report.py`、`sitl_slam_hold_report.py`（step-18 關 GPS 定點） |
| `tests/` | pytest |
| `patches/` | 對第三方原始碼的本地修改：`orbslam3/0001～0005`（GPLv3）、`px4/0001`（airframe 4090，BSD-3） |
| `lie/` | step-6 的 SO(3)/SE(3) 手刻（C++17）：`include/learn_slam/lie.hpp`、`src/lie.cpp`、GoogleTest 測試、`lie_check`、`lie_naive` |
| `optim/` | step-7：手刻 GN／LM（`curve_fit`）與 Ceres 解 BAL（`bal`），C++17；GoogleTest 測試、`curve_fit_run`、`bal_solve` |
| `graph/` | step-8：GTSAM 2D 位姿圖（`pose_graph`）與手刻 Schur 補（`schur`），C++17；GoogleTest 測試、`pose_graph_run`、`schur_check` |
| `vision/` | step-9：相機模型（`camera`）、EuRoC 讀檔（`euroc`）、三角化與 8 點法與 Sampson 精修（`geometry`）、標定（`calib`）、兩影格與退化場景（`two_view`），C++17；GoogleTest 測試、`calib_run`、`two_view_run`、`degeneracy_run` |
| `imu/` | step-10：EuRoC IMU 與真值讀檔、純積分、預積分（Manifold、Tangent 兩種寫法）與零偏一階修正，C++17；GoogleTest 測試、`imu_integrate_run`、`preint_run` |
| `vio/` | step-15：OpenVINS（`third_party/opt/openvins`，GPLv3）在 EuRoC 上的不用 ROS 讀檔程式 `openvins_euroc`，C++17；GoogleTest 測試 |
| `loop/` | step-14：詞袋迴環（DBoW2，編自 ORB-SLAM3 附的那份）、PnP 雙向驗證、GTSAM 位姿圖修正、地圖存讀與重定位，C++17；GoogleTest 測試、`loop_run`、`reloc_run` |
| `vo/` | step-11：雙目 VO（校正、ORB 或 KLT 雙目配對與追蹤、PnP、關鍵幀）；step-12：單目 VO（本質矩陣初始化、三角化、PnP）；step-13：局部 BA（Ceres），C++17；GoogleTest 測試、`vo_run`、`mono_run` |
| `sim/` | Gazebo 模型：`models/x500_stereo`（x500＋雙目＋自己的 IMU）、`models/learn_slam_arena`（有紋理的地面、牆、柱子）；世界 `worlds/learn_slam_arena.sdf`；ORB-SLAM3 設定 `orbslam3/x500_stereo.yaml` |
| `ros2/` | ROS 2 package：`learn_slam_orbslam3`（ORB-SLAM3 薄 wrapper，影像＋IMU 進、odometry 出） |
| `docs/` | `baseline.md`（append-only 基線紀錄）、教學頁 `index.html`、`stepNN.html` |

## 已知坑

見 `docs/baseline.md` 各 step 的「踩坑」段。step-1 最重要的一條：EuRoC 已搬到 ETH Research Collection，
一個房間一個大 zip、沒有官方 checksum（我們第一次下載的值釘在 `scripts/euroc.sha256`），舊的 `robotics.ethz.ch`
逐序列下載網址不能用了；壓縮檔是在 Mac 上做的，裡面的 `__MACOSX/` 與 `.DS_Store` 要排除。
step-2 最重要的兩條：ORB-SLAM3 的單目存的是**左相機**位姿、雙目存的是**校正（rectify）後的左相機**位姿，要比 `tools/euroc_cam_gt.py` 產生的對應真值，
不能直接比 EuRoC 的 IMU 真值；Pangolin 要裝成 `CMAKE_INSTALL_RPATH=$ORIGIN`，否則範例程式載不到 `libpango_windowing.so.0`。
step-3 最重要的兩條：驗收要量在**獨立的訂閱端**（QoS 不相容時節點照發、訂閱端 0 筆，兩邊都不報錯）；ORB-SLAM3 即時發出的位姿在 IMU 初始化與迴環時換座標系、會跳，
`System::MapChanged()` 抓不到 IMU 初始化，`Map::GetMapChangeIndex()` 又每次 local BA 都加，要用 patch 0005 數。

## 授權

本 repo 的程式碼與教學頁採 [MIT](LICENSE)。

[ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) 是 GPLv3。本 repo 只用 `scripts/setup_third_party.sh`
把它抓進 `third_party/`（已列入 `.gitignore`），不放進 repo，所以 repo 內自己寫的程式碼可以用 MIT。
之後若**發布**連結了 ORB-SLAM3 的二進位（例如 ROS 2 wrapper 的編譯成品或容器映像），那部分要遵守 GPLv3；
`patches/` 裡對 ORB-SLAM3 的修改屬於對 GPLv3 程式碼的修改，patch 檔頭會標明適用 GPLv3。
其他第三方（evo GPLv3、Ceres BSD、GTSAM BSD、Sophus MIT）同樣不進 repo，各自依其授權。
