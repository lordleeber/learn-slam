# learn-slam ROADMAP

> 本文件依 project-bootstrap 流程撰寫：**一個 Step = 一個 branch = 一個 PR**。
> 版本與相容性宣稱都附查證來源，標注「(2026-12 時點)」。
> 後續每個 step 的執行者只讀這份 ROADMAP 與 `CLAUDE.md`，所以每個 step 都適用的規則寫在「工作流程規則」一節。

## 0. 專案目標

**最終鏈路（可驗收）**：

```
雙目相機 + IMU（Gazebo Harmonic 模擬）
  → SLAM/VIO（ROS 2 Jazzy 節點）
  → 座標系與時間戳轉換（ROS ENU/FLU → PX4 NED/FRD）
  → uXRCE-DDS：/fmu/in/vehicle_visual_odometry（px4_msgs/VehicleOdometry）
  → 飛控 EKF（PX4 v1.17.0 EKF2，external vision）
  → 關掉 GPS 融合，Position 模式定點 60 秒，相對 Gazebo 真值水平漂移 < 0.5 m
```

**實機延伸（step-22～30，2027-01-02 加）**：同一條鏈路換成真實的雙目＋IMU 相機、機上電腦與飛控，位置對照的參考從 Gazebo 真值換成 RTK GPS 或地面記號（step-26），門檻 0.5 m 在實機上重量（step-29）。

驗收量在**下游輸出端**：PX4 EKF2 真的在融合視覺（看 `estimator_status_flags` 的 `cs_ev_pos` 等旗標與 ulog），位置對照的是 Gazebo 的真值位姿（實機是 step-26 的參考），不是 SLAM 節點自己發出的 topic。

**學習目標**：讀者沿著 step 做完，能從剛體轉換、最佳化、相機與 IMU 模型、前端、後端、VIO 一路理解到上面這條鏈路，而且每一段都有自己寫過、量過、留了基線的程式碼。

**預設讀者**：會 C++、Python、Linux 與 ROS 2，但沒有系統學過 SLAM 的工程師。

## 1. 待決與已定事項（執行 step-1 前要定）

| # | 事項 | 狀態 | 內容 | 為什麼要先定 |
|---|---|---|---|---|
| D1 | 授權 | **已定（2026-12-24）** | **MIT**，涵蓋 repo 內的程式碼與教學頁 | step-1 的 LICENSE 要和之後所有 package 宣告一致 |
| D2 | 教學頁 | **已定（2026-12-24）** | 照 step-execution，每個 step 一份 `docs/stepNN.html` | step-execution 規定 repo 沒有教材慣例要先問 |
| D3 | 環境實測 | **已做（2026-12-24，雲端容器）** | step-1 的 `scripts/check_env.sh` 輸出寫進 `docs/baseline.md`；GPU 相關記為未偵測到。工作站的盤點在 step-4 前追加 | 版本與硬體宣稱要有實測依據 |
| D4 | 實機的飛控與機上電腦 | **飛控已定（2027-01-02，poyi）；機上電腦待決（step-22）** | 機體用 S500 四軸（現在跑 ArduPlane）。原本的飛控在 v1.17.0 `boards/` 沒有 target（2027-01-02 讀過），poyi 決定換 **Pixhawk 6C**（v1.17.0 target `px4_fmu-v6c`，見 §4 決策 7）。機上電腦 Orin Nano 這一級 | 刷不了 PX4 就接不上 step-5 起的飛控一半 |
| D5 | 實機的雙目＋IMU 相機 | **待決（step-22）** | 不綁型號；必要條件是雙目全域快門、IMU 與影像同一個時鐘（step-22 內容） | 這兩點錯了，標定與 VIO 都救不回來 |
| D6 | 實機的量測參考與場地 | **待決（step-22）** | RTK GPS（室外）或地面記號（室內）；防護網、繫繩或合法空域 | 沒有真值，要先知道量法本身可信到多少（step-26） |

**D1 的注意事項**：[ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) 是 GPLv3。本 repo 只用 `scripts/setup_third_party.sh` 把它抓進 `third_party/`（step-1 會把它列入 `.gitignore`），不放進 repo，所以 repo 內自己寫的程式碼可以用 MIT。之後若**發布**連結了 ORB-SLAM3 的二進位（例如 ROS 2 wrapper 的編譯成品或容器映像），那部分要遵守 GPLv3。`patches/` 裡對 ORB-SLAM3 的修改屬於對 GPLv3 程式碼的修改，建議在每個 patch 檔頭標明適用 GPLv3。

已定：飛控用 **PX4 v1.17.0**（2026-12-24 決定，見 §4 決策 1），SITL 機體以 PX4 的 Gazebo x500 為基底（見 §4 決策 5）。

## 2. 硬體／軟體基準表

### 2.1 硬體

以 `docs/baseline.md` 裡 `scripts/check_env.sh` 的輸出為準，本節不抄數字。step-1 的那一段是雲端 Ubuntu 24.04 容器（4 核、15.7 GiB RAM、沒有 GPU；poyi 2026-12-24 決定 step-1 記這台）。要 GPU 的 step（step-4 起）在工作站跑，跑之前在工作站重跑 `check_env.sh` 追加一段。

### 2.2 軟體（2026-12 時點）

| 元件 | 版本 | 狀態 | 查證來源 |
|---|---|---|---|
| OS | Ubuntu 24.04 LTS | stable | — |
| ROS 2 | Jazzy Jalisco | 2024-05-23 發布，EOL 2029-05-31。step-3 起用官方二進位包 `release-jazzy-20260618`（packages.ros.org 在雲端容器連不到），釘在 `scripts/third_party.lock` | [endoflife.date/ros-2](https://endoflife.date/ros-2)、[ros2/ros2 releases](https://github.com/ros2/ros2/releases) |
| ROS 2（後備） | Humble Hawksbill | **EOL 2027-05-31** | [endoflife.date/ros-2](https://endoflife.date/ros-2) |
| Gazebo | Harmonic | LTS，2023-09 發布，EOL 2029-05 | [Gazebo Releases](https://gazebosim.org/docs/all/releases) |
| Gazebo × ROS 2 配對 | Jazzy ↔ Harmonic | 官方建議組合 | [Installing Gazebo with ROS](https://gazebosim.org/docs/all/ros_installation) |
| OpenCV（apt） | 4.6.0 | Ubuntu 24.04 套件 | [packages.ubuntu.com noble opencv](https://packages.ubuntu.com/source/noble/opencv) |
| PX4 | **v1.17.0**（commit `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`），使用者指定 | `Tools/setup/ubuntu.sh` 支援 24.04 並安裝 Gazebo Harmonic（`gz-harmonic`） | [PX4-Autopilot v1.17.0](https://github.com/PX4/PX4-Autopilot/tree/v1.17.0) |
| PX4 Gazebo 機體 | `gz_x500`、`gz_x500_depth`、`gz_x500_vision`、`gz_x500_mono_cam` 等 | v1.17.0 airframe 4001～4021；模型在子模組 PX4-gazebo-models；**沒有現成的原始雙目影像機體**（`x500_depth` 是 OAK-D Lite：一顆 RGB ＋ 模擬深度相機） | [airframes（v1.17.0）](https://github.com/PX4/PX4-Autopilot/tree/v1.17.0/ROMFS/px4fmu_common/init.d-posix/airframes)、[PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models)、[Gazebo Vehicles](https://docs.px4.io/v1.17/en/sim_gazebo_gz/vehicles) |
| PX4 ↔ ROS 2 | uXRCE-DDS；外部視覺 topic `/fmu/in/vehicle_visual_odometry`（`px4_msgs::msg::VehicleOdometry`） | v1.17.0 `dds_topics.yaml`；`UXRCE_DDS_SYNCT` 預設 1（時間戳同步開） | [dds_topics.yaml（v1.17.0）](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.yaml)、[ROS 2 User Guide](https://docs.px4.io/v1.17/en/ros2/user_guide)、[uXRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds) |
| px4_msgs | `release/1.17` 分支（package 版本 2.0.1） | 必須與韌體版本一致 | [PX4/px4_msgs](https://github.com/PX4/px4_msgs/tree/release/1.17) |
| DDS Agent | Micro-XRCE-DDS-Agent | 2026-12 有更新 | [eProsima/Micro-XRCE-DDS-Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent) |
| EKF2 外部視覺參數 | `EKF2_EV_CTRL`（bitmask：0 水平位置、1 垂直位置、2 3D 速度、3 yaw；預設 0＝關）、`EKF2_HGT_REF`（0 氣壓、1 GPS、2 測距、3 視覺；預設 1）、`EKF2_GPS_CTRL`（預設 7）、`EKF2_EV_DELAY`（預設 0 ms）、`EKF2_EV_NOISE_MD` | 讀自 v1.17.0 參數定義檔 | [params_external_vision.yaml](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/params_external_vision.yaml)、[External Position Estimation](https://docs.px4.io/v1.17/en/ros/external_position_estimation.html) |
| ORB-SLAM3 | v1.0（`master` 最後一個 commit `4452a3c4`，2022-02-10；另有 `c++14_comp` 分支最後在 2022-09-27。這一版之前寫的「上游最後更新 2024-07」在 git 歷史裡找不到對應的 commit） | **未在 24.04 官方測過**：README 只寫 16.04/18.04；`CMakeLists.txt` 寫死 `-std=c++11`、`find_package(OpenCV 4.4)`。step-2 實測：OpenCV 4.6 可用，要 3 個 patch（C++17、bool 的 `++`、關畫面開關） | [UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) |
| Pangolin | 0.9.6（2026-08-18，`3667bb76`） | ORB-SLAM3 的 viewer 相依；0.9 的標頭要 C++17。安裝時要設 `CMAKE_INSTALL_RPATH=$ORIGIN`，否則範例程式載不到它的間接相依（step-2） | [stevenlovegrove/Pangolin](https://github.com/stevenlovegrove/Pangolin) |
| ORB-SLAM3 ROS 2 wrapper | 本 repo 的 `ros2/learn_slam_orbslam3`（step-3 起，決策 3 第三選項） | 原定的 Mechazo11 `jazzy` 分支（`0ab45b1`，2026-12-25 讀碼）只有單目、不發任何位姿，見決策 3 | [Mechazo11/ros2_orb_slam3](https://github.com/Mechazo11/ros2_orb_slam3) |
| wrapper（後備） | suchetanrs/ORB-SLAM3-ROS2-Docker | README：Ubuntu 22.04 + Humble，Docker | [suchetanrs/ORB-SLAM3-ROS2-Docker](https://github.com/suchetanrs/ORB-SLAM3-ROS2-Docker) |
| wrapper（參考） | zang09/ORB_SLAM3_ROS2 | README：Ubuntu 22.04 + Humble | [zang09/ORB_SLAM3_ROS2](https://github.com/zang09/ORB_SLAM3_ROS2) |
| VIO 對照 | OpenVINS、VINS-Fusion | 仍維護（OpenVINS 2025-11 有更新；VINS-Fusion 2024-05） | [rpng/open_vins](https://github.com/rpng/open_vins)、[VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion) |
| 最佳化 | Ceres、GTSAM、g2o | 皆在 2026-12 有更新 | [ceres-solver](https://github.com/ceres-solver/ceres-solver)、[gtsam](https://github.com/borglab/gtsam)、[g2o](https://github.com/RainerKuemmerle/g2o) |
| 評估 | evo | 2026-12 有更新；支援 TUM、KITTI、EuRoC 格式 | [MichaelGrupp/evo](https://github.com/MichaelGrupp/evo) |
| bag 轉換 | rosbags（`rosbags-convert`） | EuRoC 官方是 ROS 1 bag，要轉成 ROS 2 | [pypi rosbags](https://pypi.org/project/rosbags/) |
| 資料集 | EuRoC MAV | — | [EuRoC MAV](https://projects.asl.ethz.ch/datasets/euroc-mav/) |

精確 commit 與 apt 版本由 step-1 的 `scripts/setup_third_party.sh` 釘死，並在 `docs/baseline.md` 記錄當時實裝版本。

## 3. 審查式評估（Phase 1）

repo 開始時是空的，沒有既有程式碼可審。審查對象是上一版階段式草稿（`ROADMAP` 初稿）、要用到的上游專案，以及最終鏈路的介面。

### 3.1 同意

- 先用 EuRoC 離線重播，再進 Gazebo：資料有真值，問題可以先和模擬器分開。
- 評估統一用 evo，並寫明對齊方式（SE(3)／Sim(3)／4-DoF）。
- ROS 2 Jazzy 配 Gazebo Harmonic：官方配對，兩者 EOL 都在 2029-05。

### 3.2 不同意（上一版草稿）

- **階段不是 PR**：一個階段塞了好幾件事，出問題沒辦法二分。這一版把每件事拆成單一 step。
- **門檻是拍的**：例如「ATE < 1 m」「漂移 < 0.5 m」沒有先量基線。這一版規定先量現狀、存證容差，再訂門檻；§0 的 0.5 m 是暫定，step-18 前要以 step-5、16、17 的基線重新檢查。（step-18 檢查過，維持 0.5 m，見 §4 決策 6。）
- **有些驗收量在自家輸出端**：例如「錄自己的 odometry topic 再比真值」只證明自己發出了，證明不了下游收到、用了。這一版每個整合 step 的驗收都量在下游（訂閱端收到的訊息、飛控 EKF 的狀態與 log）。
- **沒有後備方案**：ORB-SLAM3 在 24.04 能不能編、wrapper 能不能在 Jazzy 跑都沒保證，上一版沒寫卡住怎麼辦。見 §4。

### 3.3 缺口（都已排進 step）

| # | 缺口 | 類型 | 排在 |
|---|---|---|---|
| G1 | ORB-SLAM3 在 24.04 的建置：C++11 寫死、OpenCV 版本、Pangolin 版本相依 | 相容性 | step-2 |
| G2 | ORB-SLAM3 多執行緒，結果非決定性：基線要多跑幾次取中位數並寫容差 | 基線方法 | step-2 起每個 SLAM step |
| G3 | 無頭執行：Pangolin viewer 在 CI／遠端會卡住或失敗，編排腳本要能關 viewer | lifecycle | step-2 |
| G4 | EuRoC 是 ROS 1 bag，轉 ROS 2 後的 topic 名稱、message 型別、時間戳是否保留 | 資料格式 | step-3 |
| G5 | QoS 不相容（感測器 topic 常用 best-effort，訂閱端用 reliable 會收不到，且不報錯；PX4 的 `/fmu/out/*` 也有自己的 QoS 設定） | 傳輸層 | step-3、16、17 |
| G6 | SLAM 輸出的位姿方向：要從原始碼確認 wrapper 拿到的是 T_cw 還是 T_wc，以及相對相機還是機體 | 座標系 | step-3、17 |
| G7 | 座標系換算：相機光學座標、ROS ENU/FLU、PX4 NED/FRD | 座標系 | step-17 |
| G8 | 時間戳語意：影像曝光時刻 vs 收到時刻；`VehicleOdometry.timestamp_sample` 是否已含處理延遲；uXRCE-DDS 時間戳同步（`UXRCE_DDS_SYNCT`）怎麼換算；若 `timestamp_sample` 已扣過延遲，`EKF2_EV_DELAY` 就不能再扣一次。要讀 v1.17.0 原始碼確認 | 時間戳 | step-5、17、19 |
| G9 | 下游啟用參數：`EKF2_EV_CTRL` 預設 0（不融合視覺）、`EKF2_HGT_REF` 預設 1（GPS 當高度參考）、`EKF2_GPS_CTRL` 預設 7；不改就是靜默不融合 | 下游設定 | step-5、17 |
| G10 | 模擬相機與 IMU 太理想（沒有雜訊、滾動快門、動態模糊）會讓 VIO 結果偏樂觀：要明確設定 IMU 雜訊並記錄 | 模擬可信度 | step-4、16 |
| G11 | 單目尺度不可觀：最終鏈路用雙目＋IMU，單目只在學習線 A 做特性化 | 單位／尺度 | step-12、16 |
| G12 | EKF2 在 GPS 與外部視覺並存、或 GPS 中途消失時的行為（原點、yaw 對齊、重設）沒有特性化 | 整合 | step-5、17、18（已量：飛行中關 GPS 時 EKF2 把位置重設到視覺，0.02～0.23 s 內完成，高度改氣壓計、航向磁力計，`ev_pos_control.cpp`） |
| G13 | `gz_x500_vision` 機體的 OdometryPublisher 會經 GZBridge 把 Gazebo **真值**直接發到 `vehicle_visual_odometry`（v1.17.0 `GZBridge.cpp`）。拿它當「完美視覺」對照很好，但若同時送自己的 SLAM，兩個來源會搶同一個 topic | 資料來源衝突 | step-5、17 |
| G14 | PX4 沒有現成的原始雙目＋IMU 機體，要自建模型（以 x500 為基底） | 模擬模型 | step-4 |
| G15 | `VehicleOdometry` 的 `pose_frame` 選 NED 或 FRD：FRD 表示 yaw 與真北有固定偏差，影響與 GPS 並存時的對齊 | 座標系 | step-17 |
| G16 | （step-3 實測發現）ORB-SLAM3 即時發出的位姿在 IMU 初始化（含兩次細化）與迴環、地圖合併時重新定義世界座標，串流會跳；存檔的軌跡沒有這個問題。wrapper 在統計檔記下座標系變動的幀（地圖 id、`InformNewBigChange` 與 `ApplyScaledRotation` 的次數，patch 0005；`System::MapChanged()` 漏掉 IMU 初始化，`Map::GetMapChangeIndex()` 每次 local BA 都會加） | 座標系／整合 | step-17（已確認：`reset_counter` 一變，EKF2 重設視覺位置偏差與姿態誤差濾波器，v1.17.0 `ev_control.cpp`、`ev_pos_control.cpp`；節點的 `world_frame_epochs` 把換世界寫進 frame_id） |

## 4. 選型決策

### 決策 1：飛控用 PX4 v1.17.0

- **決定**：使用者 2026-12-24 指定 PX4 v1.17.0（commit `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`），全專案的路徑、參數名、預設值、topic 都對照這個 commit。
- **為什麼可行**：v1.17.0 的環境腳本支援 Ubuntu 24.04 並裝 Gazebo Harmonic；ROS 2 走官方的 uXRCE-DDS，外部視覺有現成的 `/fmu/in/vehicle_visual_odometry`；`gz_x500_vision` 可以提供真值當「完美視覺」對照（G13）。
- **升級到更新版本的成本**：px4_msgs 要換到對應分支並重編；參數與 topic 名稱要重新對照；step-4、5、17、18 重跑。只在有明確需求時升級，並當成獨立 step。

### 決策 2：整合用 SLAM 引擎選 ORB-SLAM3 雙目＋IMU，OpenVINS 為後備

- **為什麼**：ORB-SLAM3 有 EuRoC 全模式範例與論文數字可對照，雙目＋IMU 避開單目尺度問題（G11）。
- **後備**：OpenVINS（原生 ROS 2 支援、濾波式較輕）。**觸發條件**：step-2 建置加修補超過 3 個工作天仍無法穩定跑完 EuRoC `MH_01`，或 step-16 在 Gazebo 場景追蹤反覆失敗且原因不在場景紋理。
- **切換成本**：SLAM 節點介面換掉；座標系轉換節點與飛控側不動；step-16 起重跑。

### 決策 3：wrapper 用 Mechazo11 `jazzy` 分支，原生 24.04 建置；Docker Humble 為後備

- **後備**：suchetanrs 的 Docker（22.04 + Humble）。**注意 Humble 在 2027-05-31 EOL**，後備只是過渡，不能當長期方案。
- **觸發條件**：step-3 超過 3 個工作天仍無法讓下游訂閱端穩定收到 odometry。
- **第三選項**：自己寫薄 wrapper（只做影像＋IMU 進、odometry＋tf 出），工作量較大但介面最清楚。
- **step-3 實作中改採第三選項（2026-12-25）**：讀 Mechazo11 `jazzy` 分支（`0ab45b1`）的原始碼：只有單目（`sensorType` 寫死 MONOCULAR）；`TrackMonocular` 的回傳值丟掉、沒有任何發布者；影像由它自己的 Python driver 從磁碟讀 PNG，時間戳另走一個 topic；自帶一份改過的 ORB-SLAM3；Pangolin 視窗寫死打開；要 `cv_bridge`（Jazzy 二進位包沒有）。這些改完等於重寫，而後備（Docker Humble）要 Docker、Humble 2027-05 EOL。第三選項的 wrapper 連 step-2 那一份 ORB-SLAM3，精度差異只會來自 ROS 2 這一層。tf 沒做（step-3 的驗收用不到；之後要時另加）。

### 決策 4：進飛控走 uXRCE-DDS 的 `/fmu/in/vehicle_visual_odometry`，MAVLink `ODOMETRY` 為後備

- **為什麼**：這是 PX4 v1.17.0 ROS 2 的原生路徑，訊息直接是 PX4 內部的 `VehicleOdometry`（有 `timestamp_sample`、`pose_frame`、`velocity_frame` 與變異數欄位），少一層 MAVROS 轉換，時間戳語意也只要對一次（G8）。
- **後備**：經 [MAVROS](https://github.com/mavlink/mavros) 送 MAVLink `ODOMETRY`（PX4 文件建議 30～50 Hz）。**觸發條件**：step-5 或 step-17 中，DDS 路徑的時間戳或 QoS 問題超過 3 個工作天無法讓 EKF2 穩定融合。
- **切換成本**：只換轉換節點的輸出端與 agent／MAVROS 的啟動腳本；SLAM 節點與 EKF2 參數不動。

### 決策 5：SITL 機體自建「x500 ＋ 雙目相機 ＋ IMU 雜訊」模型

- **為什麼**：v1.17.0 沒有原始雙目影像的機體（G14），而最終鏈路要雙目＋IMU（G11）。以 `x500` 為基底，在本 repo 的 `sim/models/` 加兩顆相機 sensor，**不加** OdometryPublisher（避免 G13 的衝突）。
- **後備**：`gz_x500_depth`（一顆 RGB ＋ 深度），SLAM 改用 RGB-D 模式。**觸發條件**：step-4 自建模型超過 3 個工作天無法穩定出圖。
- **切換成本**：SLAM 的感測器模式與設定檔要換；step-16 起重跑。

### 決策 6：§0 的定點門檻維持 0.5 m（step-18，2026-12-30）

- **基線**：模擬裡 SLAM 定點 60 s 的最大水平漂移，雙目 1.9～5.3 cm、雙目＋IMU 10.3～13.5 cm，都遠低於 0.5 m；完美視覺 4.5 mm，GPS＋SLAM 時 9.7 cm。
- **為什麼不改**：這些數字來自幾乎沒有雜訊的模擬（G10：相機沒有動態模糊、滾動快門，GPS、磁力計都很乾淨）、一個有紋理的世界、一個定點位置。拿它收緊門檻，等於把「模擬多理想」寫進專案目標；0.5 m 是給真實機體的。若之後要一條模擬的回歸門檻，可以另訂（例如雙目 0.1 m），不動 §0。
- **何時重看**：step-19（時間戳偏移、外參誤差、影像中斷的故障注入）或換到真實機體時（step-29）。

### 決策 7：實機飛控用 Pixhawk 6C（2027-01-02，poyi）

- **決定**：poyi 2027-01-02 選 Pixhawk 6C，取代 S500 原本的飛控（它在 v1.17.0 `boards/` 沒有 target）。
- **為什麼可行**（讀 v1.17.0 `d6f12ad` 的 `boards/px4/fmu-v6c/`）：有官方 target `px4_fmu-v6c`（建置 `make px4_fmu-v6c_default`）；`default.px4board` 開了 `CONFIG_MODULES_UXRCE_DDS_CLIENT` 與 `CONFIG_MODULES_EKF2`，外部視覺融合是 EKF2 另一個選項 `CONFIG_EKF2_EXTERNAL_VISION`（`src/modules/ekf2/Kconfig` 預設 y，6C 的 `default.px4board` 沒有關掉它；資源少的板子會逐項關，換板時要再查這一項）；序列埠 TELEM1～3 是 `/dev/ttyS5`、`ttyS3`、`ttyS1`。MAVLink 預設只占 TELEM1（`src/modules/mavlink/module.yaml` 的 `MAV_0_CONFIG`），所以 uXRCE-DDS 可以用 TELEM2（`UXRCE_DDS_CFG` 102，`Tools/serial/generate_config.py`）。`default.px4board` 沒有開網路，連機上電腦走 UART，不走 Ethernet。
- **後備**：v1.17.0 有 target 的其他 H743 飛控（例如 `matek/h743`，`uxrce_dds_client`、EKF2 都有）。**觸發條件**：只限這塊硬體本身的問題超過 3 個工作天解不了，例如韌體刷不進去、UART 或接頭不穩、感測器（IMU、磁力計）異常。uXRCE-DDS、時間戳、EKF2 參數這類軟體問題換板子也會跟著走，照決策 4 改用 MAVLink `ODOMETRY` 的後備。
- **切換成本**：換 target 重刷、重新校正、序列埠對照；機上電腦與 SLAM 端不動。

## 5. 工作流程規則（每個 Step 都適用）

1. **一個 Step = 一個 branch = 一個 PR**。branch 名 `step-N`，PR 標題 `step-N: <一句話目標>`。
2. **Definition of Done**：驗收證據（指令、輸出、數據表、圖）貼 PR 描述 ＋ `docs/baseline.md` 追加本 step 一段 ＋ 本 ROADMAP 該 step 打勾。
3. **測試先於實作**：規格已存在的（資料格式、介面、本 ROADMAP 的驗收標準）先寫會紅的測試；門檻要實測才知道的，先把性質寫死、常數留 placeholder。每條測試提交前都要真的紅過一次。跨模組的測試從對方的規格或原始碼長，不從自己的實作長。
4. **驗收量下游輸出端**：
   - SLAM 精度：用 `tools/` 的評估腳本對**真值**算，不看 SLAM 自己的 log。
   - ROS 2 整合：在**訂閱端**量（獨立的訂閱節點記錄收到的筆數、頻率、時間戳），不是 `ros2 topic echo` 自己發的 topic。
   - 飛控整合：看**飛控**回報（`estimator_status_flags` 的 `cs_ev_pos`／`cs_ev_vel`／`cs_ev_hgt`／`cs_ev_yaw`、ulog 裡的 EKF2 innovation），位置對照 **Gazebo 真值**；實機（step-22～30）對照 step-26 的參考（RTK 或地面記號），並附量法誤差。
   - 下游還不存在時才退而量自家輸出，且本 ROADMAP 必須有後續 step 在真下游收口。
5. **基線先於修改，且與修改分開**：特性化現狀的 step（基線 PR）和改變行為的 step（行為 PR）不合併。範圍外發現的缺陷記成清單、排進後續 step，不順手修。
6. **基線紀錄 `docs/baseline.md` 是 append-only 純文字**：每個 step 在最後追加自己那段，不回頭改舊數字。每段要寫：
   - 量了什麼、怎麼量（指令、資料序列、對齊方式）；
   - **對照方法與容差**：非決定性系統（ORB-SLAM3、VIO、模擬）至少跑 5 次，記中位數與最小／最大值；容差（step-2 實測後修正，2026-12-24）：同一組（序列、模式）跑 5 次，ATE 中位數落在基線 5 次的最小～最大之間，或和基線中位數相差 ≤ 1 cm，算一致；失敗次數另外比，基線沒有失敗而新的有，就要查。原本暫定的「±10% 或 ±1 cm 取大者」只對雙目＋IMU 合用，其他模式單純重跑的範圍就到 −50%～+85%（數字與理由見 `docs/baseline.md` step-2 段）；
   - 踩坑：寫「**原本以為**什麼」，再寫正解。
7. **測試編排腳本入庫**（`scripts/`），不寫拋棄式。後續 step 重跑同一套編排對照基線；坑若屬腳本缺陷，修進腳本本體。
8. **腳本自我終結**：背景程序有 timeout 與 `trap` 清理；用 `setsid` 起跑，訊號送整個 process group（`kill -- -$PGID`），或 `pkill` 直接找 binary（不打 launcher 的 PID）；退出前 `pgrep` 確認沒有殘留（gz、px4、MicroXRCEAgent、ros2 節點、SLAM）才准 `exit 0`。
9. **可重建性**：第三方專案不 vendor 進 repo，用 `scripts/setup_third_party.sh` 釘死 commit、套用 `patches/` 下的所有本地修改（哪怕一行），寫明系統相依。腳本冪等且 fail loud：`set -euo pipefail`；「已完成」要用明確條件判斷（patch 用 reverse-check）才跳過；禁止 `A && B || echo 跳過`。標準：新機器照 repo 能完整重建。
10. **合併前自審**：PR 開出後，同一個 session 跑 `/code-review medium`；每條發現回頭讀 code 判斷，分流成「本 step 內當場修並重驗／不採納寫理由／排到後續 Step N」，結果追加到 PR 描述「自審結果」。需要人在硬體旁才能重驗的修正，先問再合併。
11. **時間戳與座標系一律寫明**：任何跨模組傳遞的位姿，在程式碼註解與 `docs/` 寫清楚「哪個座標系、相對誰、什麼時刻」。
12. **文件照實寫**：README 的進度只寫驗證過的；沒實際跑過的結論標明是推論。
13. **實機 step（22～30）的分工與安全**：上電、解鎖、起飛都由 poyi 在場操作，Claude 不遠端下解鎖或起飛指令；Claude 寫腳本、參數檔與分析工具，poyi 跑完把 ULog、bag、照片傳回，再由 Claude 分析寫基線。每次通電前先測 kill switch；裝槳後只在防護網、繫繩或合法的戶外空域飛，遵守當地法規。實機數字都要附量法誤差（step-26）。

## 6. Step 總覽

兩條線可以並行：**線 B（系統整合）** 風險最高，排在前面；**線 A（理論與自製元件）** 不依賴線 B，任意 Linux 機器都能做。step-5 先用 Gazebo 真值當「完美視覺」把飛控那一半鏈路打通，之後 SLAM 接進來出問題時，可以直接二分是 SLAM 還是飛控端。兩線在 step-16 匯流（只需要線 B），線 A 的成果在 step-20 接回最終鏈路。**線 C（實機）** 從 step-22 起，把同一條鏈路搬到真實硬體：先選型（22），再各自在桌上驗機上電腦（23）、飛控連線（24）、相機與標定（25）、量法（26），安全測試與繫繩低空懸停（27）之後才自由飛（28、29），最後在實機上重看 step-21 留下的問題（30）。

| Step | 內容 | 線 | 機器 | 預估 | 前置 |
|---|---|---|---|---|---|
| 1 | repo 骨架、環境盤點、評估工具基線 | — | 工作站 | 2 天 | — |
| 2 | ORB-SLAM3 重建腳本與 EuRoC 離線基線 | B | 工作站 | 6 天（3 天 ×2，24.04 未經官方測試） | 1 |
| 3 | EuRoC ROS 2 bag 與 Jazzy wrapper 基線（量訂閱端） | B | 工作站 | 6 天（4 天 ×1.5，wrapper 的 Jazzy 分支成熟度未知） | 2 |
| 4 | PX4 v1.17.0 SITL ＋ Gazebo Harmonic，自建雙目＋IMU 機體，GPS 飛行基線 | B | 工作站（需 GPU） | 6 天（4 天 ×1.5，自建感測器模型未知） | 1 |
| 5 | 完美視覺：`gz_x500_vision` 真值走 EKF2 外部視覺，關 GPS 定點 | B | 工作站 | 4 天（時間戳語意待讀碼） | 4 |
| 6 | SO(3)/SE(3) 手刻與測試 | A | 任意 Linux | 4 天 | 1 |
| 7 | 高斯牛頓／LM 手刻，Ceres 解 BAL | A | 任意 Linux | 5 天 | 6 |
| 8 | GTSAM 位姿圖與邊緣化 | A | 任意 Linux | 4 天 | 7 |
| 9 | 相機模型、標定、兩視圖幾何 | A | 任意 Linux | 5 天 | 6 |
| 10 | IMU 積分與預積分 | A | 任意 Linux | 4 天 | 6、8 |
| 11 | 雙目 VO | A | 任意 Linux | 5 天 | 9 |
| 12 | 單目 VO 與尺度漂移特性化 | A | 任意 Linux | 3 天 | 11 |
| 13 | 滑動視窗局部 BA | A | 任意 Linux | 5 天 | 8、11 |
| 14 | 詞袋迴環與重定位 | A | 任意 Linux | 5 天 | 13 |
| 15 | VIO 對照基線：OpenVINS（VINS-Fusion 由 poyi 決定跳過） | A | 工作站 | 5 天 | 1、10 |
| 16 | Gazebo 影像餵 ORB-SLAM3，對 Gazebo 真值評估（不進飛控） | 匯流 | 工作站 | 4 天 | 3、4 |
| 17 | SLAM 位姿轉 NED/FRD 送進 EKF2，GPS 與外部視覺並存 | B | 工作站 | 6 天（4 天 ×1.5，兩來源並存的行為未特性化） | 5、16 |
| 18 | 關 GPS，只靠 SLAM 定點 60 秒（最終鏈路） | B | 工作站 | 3 天 | 17 |
| 19 | 故障注入特性化：時間戳偏移、外參誤差、影像中斷 | B | 工作站 | 4 天 | 18 |
| 20 | （選修）把線 A 的自製 VO/VIO 或 OpenVINS 接進同一鏈路，對照 step-18 基線 | 匯流 | 工作站 | 5 天 | 14 或 15、18 |
| 21 | 修整合行為：時間戳防呆、影像中斷極限、移動中的故障、航向誤差、雙目＋IMU 初始化、OpenVINS 健康檢查（step-19、20 排入） | B | 工作站 | 5 天 | 19 |
| 22 | 實機選型定案：飛控、機上電腦、相機、量測參考 | C | 文件 | 3 天 | 21 |
| 23 | 機上電腦重建鏈路，離線量每幀時間 | C | 機上電腦 | 4 天 | 22 |
| 24 | 飛控刷 PX4 v1.17.0，uXRCE-DDS 接機上電腦（桌上） | C | 實機（poyi 在場） | 4 天 | 23 |
| 25 | 相機驅動、時間戳驗證與 Kalibr 標定 | C | 實機（poyi 在場） | 6 天（4 天 ×1.5，Kalibr 安裝與相機時鐘未知） | 23 |
| 26 | 沒有真值時怎麼量誤差：RTK 或地面記號 | C | 實機（poyi 在場） | 4 天 | 25 |
| 27 | 安全設定、拆槳手持測試與繫繩低空懸停 | C | 實機（poyi 在場） | 3 天 | 24、25 |
| 28 | 實機飛行，GPS 與外部視覺並存（step-17 實機版） | C | 實機（poyi 在場） | 4 天 | 26、27 |
| 29 | 實機關 GPS 定點 60 秒，重量 0.5 m 門檻（§0 實機版） | C | 實機（poyi 在場） | 4 天 | 28 |
| 30 | 在實機上重看 step-21 留下的三個問題 | C | 實機（poyi 在場） | 4 天 | 29 |

## 7. 各 Step 詳述

### step-1：repo 骨架、環境盤點、評估工具基線

**目標**：repo 能從零重建環境；之後每個 step 用同一支評估工具，且這支工具本身的行為已經特性化。

**內容**
- [x] `README.md`（進度照實寫）、`ROADMAP.md`、`LICENSE`（MIT，依 D1；ORB-SLAM3 的 GPLv3 注意事項寫進 README）、`.gitignore`（`datasets/`、`third_party/`、`build/`、`install/`、`log/`）
- [x] `CLAUDE.md`：build／test 指令、必要環境變數、測試怎麼跑、PR 流程、repo 慣例（含 D2 的教學頁慣例：每個 step 一份 `docs/stepNN.html`）
- [x] `scripts/check_env.sh`：實際查 OS、kernel、GPU／VRAM、driver、CUDA、RAM、ROS 2、Gazebo、編譯器、CMake、Python 版本，輸出可貼進基線
- [x] `scripts/setup_third_party.sh`：釘 commit、冪等、fail loud（規則 9）；本 step 先放 evo、Ceres、GTSAM、Sophus
- [x] `scripts/fetch_euroc.sh`：下載 `MH_01_easy`、`V1_01_easy`、`V1_02_medium`，校驗檔案
- [x] `tools/eval_traj.py`：包 evo，輸入估測與真值，輸出 ATE RMSE、RPE、軌跡圖，對齊方式必須明確指定
- [x] `docs/baseline.md` 建立，追加第一段

**驗收標準**
- 在乾淨的 24.04 容器或新 clone 上執行 `setup_third_party.sh` 兩次：第二次全部正確跳過，且刻意弄壞一個 patch 時腳本非零退出。
- `eval_traj.py` 特性化：EuRoC `MH_01` 真值每軸加 σ=5 cm 高斯雜訊，固定 10 個亂數種子，ATE（SE(3) 對齊）中位數落在 5√3 ≈ 8.7 cm 附近，記錄 10 次的範圍當容差。
- 同一條真值整體旋轉 30°、縮放 2 倍：`-a` 對齊 ATE 明顯大，`-as`（Sim(3)）對齊 ATE < 1 mm。
- `check_env.sh` 輸出已寫進 `docs/baseline.md`，§2.1 改為引用該段。

**驗收狀態（2026-12-24，雲端容器）**
- [x] 新 clone 上 `setup_third_party.sh` 兩次：第一次 670 s 建好 evo、Ceres、GTSAM、Sophus；第二次全部 `[skip]`；壞 patch exit 1。（「乾淨的 24.04 容器」：容器本身是乾淨的 24.04，apt 相依事先裝好。）
- [x] `eval_traj.py` 特性化在 MH_01 上：10 個種子 ATE 0.086434～0.086880 m、中位數 0.086533 m（理論 0.086603）；決定性。另在 V1_02 上：0.08622～0.08680 m。
- [x] 旋轉 30° ＋縮放 2 倍：MH_01 上 SE(3) ATE 4.31 m，Sim(3) ATE < 1 mm、尺度 0.5。
- [x] `check_env.sh` 輸出已寫進 `docs/baseline.md`，§2.1 改為引用該段。
- [x] `fetch_euroc.sh` 實際下載三段序列並驗過；machine_hall.zip 與 vicon_room1.zip 的 sha256 釘在 `scripts/euroc.sha256`。

**實作中定的事（2026-12-24）**
- evo 用 pip 裝在 repo 的 `.venv`，整套依賴釘在 `scripts/requirements-lock.txt`（Python 3.12 的 `pip freeze`），不用系統的 `python3-*` 套件。
- 編譯選項寫死成跨機器一致：Ceres `USE_CUDA=OFF`；GTSAM `GTSAM_BUILD_WITH_MARCH_NATIVE=OFF`、`GTSAM_USE_SYSTEM_EIGEN=ON`、`GTSAM_WITH_TBB=OFF`、Boost 功能關閉。之後的 step 要開哪個選項，在自己的 PR 改 `scripts/third_party.lock`。
- `setup_third_party.sh` 只**檢查** apt 套件、缺了印出 `apt-get install` 指令，不自己用 sudo 裝。
- `eval_traj.py` 的 `--align` 必填（`none`／`se3`／`sim3`，對應 evo 的不加／`-a`／`-as`）；RPE 的 1 m 分段切在**真值**路徑上（`pairs_from_reference=True`），輸出 `n_pairs`。§3.1 提到的 4-DoF 對齊（只對 yaw 與平移，VIO 常用）evo 不直接支援，排到 step-15（VIO 對照）再決定要不要加。
- EuRoC 從 ETH Research Collection 下載整個房間的 zip；沒有官方 checksum，第一次在可信任網路下載的 sha256 寫進 `scripts/euroc.sha256` 當基準。

### step-2：ORB-SLAM3 重建腳本與 EuRoC 離線基線

**目標**：在 24.04 原生把 ORB-SLAM3 編起來，**不改演算法行為**，量出 EuRoC 基線。

**內容**
- [x] `setup_third_party.sh` 加入 ORB-SLAM3 與 Pangolin，釘 commit
- [x] 讓它在 24.04 編得過的修改（C++ 標準、OpenCV、Pangolin 相關）全部放 `patches/`，每個 patch 一句原因（G1）
- [x] `scripts/run_orbslam3_euroc.sh`：可關 viewer（G3）、有 timeout、自我終結（規則 8）、跑 N 次
- [x] 跑 `MH_01_easy`、`V1_02_medium` 的單目、雙目、單目＋IMU、雙目＋IMU

**驗收標準**
- 每個組合至少 5 次，`docs/baseline.md` 記錄 ATE 中位數／最小／最大、對齊方式、失敗次數（G2）。
- 雙目＋IMU 在 `V1_02_medium` 的 ATE 與 [ORB-SLAM3 論文](https://arxiv.org/abs/2007.11898) 表格同一數量級；差一個數量級以上要在基線段落寫出原因或標為未解。
- 腳本結束後 `pgrep` 無殘留。
- 依實測修正規則 6 的初始容差並寫回本 ROADMAP。

**驗收狀態（2026-12-24，雲端容器，詳見 `docs/baseline.md` step-2 段）**
- [x] 每個組合 5 次（2 段序列 × 4 種模式 × 5 次 ＝ 40 次）：ATE 中位數／最小／最大、對齊方式、失敗次數都在基線段落；40 次 0 次失敗。
- [x] 雙目＋IMU 在 `V1_02_medium`：中位數 0.0173 m（0.0162～0.0186），論文表二 0.014 m，同一數量級。另外七組和論文的比值 0.74～1.81，也都在同一數量級。
- [x] 腳本結束後 `pgrep` 無殘留（批次結束時逐一檢查用過的程序群組；測試另外驗了逾時、留下子程序、被 SIGTERM 三種情況）。
- [x] 依實測修正規則 6 的初始容差並寫回本 ROADMAP（見 §5 規則 6）。

**實作中定的事（2026-12-24）**
- Pangolin 釘 0.9.6（當時最新正式版）。它的標頭要 C++17，所以 ORB-SLAM3 改用 C++17（patch 0001）；C++17 讓上游對 `bool` 做 `++` 的三行變成錯誤，改成 `= true`，行為不變（patch 0002）。上游 `-O3 -march=native` 不動。
- ORB-SLAM3 沒有 install：`setup_third_party.sh` 新增 `kind=orbslam3`，照上游 `build.sh` 在原始碼目錄裡建，以固定的成品清單判斷是否完成；鎖定檔新增 `deps=`，依賴的 stamp 進入自己的 stamp。
- 關 viewer 用環境變數 `LEARN_SLAM_ORBSLAM3_VIEWER`（patch 0003），不設時照上游各範例原本的選擇。
- 評估：mono 的輸出是左相機位姿 T_w_c0，比 `tools/euroc_cam_gt.py` 由 `sensor.yaml` 算出的 cam0 真值；stereo 的輸出是校正（rectify）後的左相機 T_w_r1（中心同 cam0、軸轉了 `cv::stereoRectify` 的 R_r1_u1，EuRoC 上 0.62°），比 `--rectify-with cam1` 的真值（自審發現，ATE 不受影響、RPE 會）；慣性模式的輸出是 IMU 位姿 T_w_b，比 EuRoC 的 `data.csv`。對齊照論文：mono Sim(3)，其他 SE(3)。
- 失敗的定義：沒有 ATE 的執行（timeout、crash、no_trajectory、eval_failed）。結束碼非 0 但軌跡已存好的記成 `crash_after_save`，ATE 照算。
- 範圍外發現、排到 step-14：`LoopClosing::mnFullBAIdx` 是 `bool`，「丟掉過時的全域 BA」的判斷只有第一次有效（讀碼推論）。這是行為改變，不在基線 step 修。

### step-3：EuRoC ROS 2 bag 與 Jazzy wrapper 基線

**目標**：ROS 2 Jazzy 上重播 EuRoC，SLAM 節點輸出的 odometry 在**獨立訂閱端**被收到且精度與 step-2 一致。

**內容**
- [x] `scripts/convert_euroc_bag.sh`：用 `rosbags-convert` 轉 ROS 2 bag，記錄轉換後 topic、型別、時間戳是否保留（G4）
- [x] ~~建置 Mechazo11 wrapper 的 `jazzy` 分支（決策 3），修改放 `patches/`~~ → 讀碼後改走決策 3 第三選項：自寫薄 wrapper `ros2/learn_slam_orbslam3`，連 step-2 的 ORB-SLAM3；對 ORB-SLAM3 的修改放 `patches/orbslam3/0004`、`0005`（拿 IMU 位姿、數座標系變動；不改行為）
- [x] 讀 wrapper 與 ORB-SLAM3 原始碼，寫明輸出位姿是 T_cw 還是 T_wc、相對相機還是機體（G6）
- [x] `tools/odom_recorder`：獨立訂閱節點，記錄收到的每筆 odometry 與到達時間，QoS 設定寫明（G5）
- [x] `scripts/run_ros2_euroc.sh`：bag play ＋ SLAM ＋ recorder，自我終結

**驗收標準**（2026-12-26 依實測改寫，poyi 同意；原本兩條見下方說明）
- 傳輸：每一次執行，訂閱端收到的筆數都等於節點發出的筆數，header.stamp 嚴格遞增，頻率與延遲有統計；coverage（收到 ÷ 影像幀數）不低於 step-2 同組合存檔覆蓋率的最小值減 0.05。
- 精度：節點存的軌跡 ATE 中位數與 step-2 同組合在規則 6 容差內；訂閱端「最後一次座標系變動之後的那一段」佔收到的位姿 30% 以上的組合，也在規則 6 容差內。MH_01_easy stereo 的 step-2 範圍改用同一台不經 ROS 跑 15 次的 0.0283～0.0587 m。雙目與慣性模式 2 m 以上的跳動都要落在節點標記的那一幀；其餘跳動（單目、2 m 以下）記下來，交給 step-17（G16）。
- 刻意把 recorder 改成不相容 QoS，確認收到 0 筆，把這個現象記成坑（證明驗收真的量到下游）。
- 觸發條件（決策 3）沒達成就照後備走，並在基線段落記錄。

**驗收狀態（2026-12-26，雲端容器，第四批 `82b8250`，詳見 `docs/baseline.md` step-3 段）**
- [x] 傳輸：40/40 次收到＝節點發出、時間戳全部嚴格遞增、頻率中位數 19.80～20.01 Hz、延遲有統計；coverage 最小值 0.849～1.000，8 組都不低於 step-2 存檔覆蓋率最小值減 0.05（最接近的 V1_02 mono：0.902 對 0.886）。
- [x] 精度：存檔的軌跡 8/8 組在規則 6 內；最後一段佔 30% 以上的 7 組全部在規則 6 內（V1_02 stereo 只佔 18%，不比）；雙目與慣性模式 2 m 以上的跳動 9 次全部落在標記那一幀。
- [x] 不相容 QoS：節點發 1620 筆，訂閱端 0 筆，incompatible QoS 事件 1 次（DURABILITY）；記成坑。
- [x] 決策 3：首選讀碼後不能用，後備要 Docker 且 Humble 將 EOL，走第三選項（自寫薄 wrapper），已記在決策 3 與基線段落。

**改寫前的兩條（照字面沒過，2026-12-26 改寫）**：「訂閱端收到的筆數 ≥ 影像幀數的 95%」——傳輸一筆不漏，但 ORB-SLAM3 初始化期間不發位姿，4 組只有 0.849～0.947，step-2 存檔也一樣低；「訂閱端記錄的軌跡 ATE 與 step-2 一致」——慣性模式在 IMU 初始化前後換座標系，收到的全部只有 3/8 組一致（G16）。MH_01 stereo 偏高查過是 ORB-SLAM3 每次重跑的變異（基線段 §7）。

### step-4：PX4 v1.17.0 SITL ＋ Gazebo Harmonic，自建雙目＋IMU 機體，GPS 飛行基線

**目標**：有一台帶雙目相機與 IMU 的模擬四軸，用 GPS 正常飛，並把 Gazebo 真值、相機、IMU、PX4 狀態同步錄下來，當後續 step 的對照組。

**內容**
- [x] `setup_third_party.sh` 加入 PX4-Autopilot，釘在 v1.17.0（commit `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`），含子模組；px4_msgs 釘 `release/1.17`；Micro-XRCE-DDS-Agent 釘 commit
- [x] 先跑原生 `gz_x500` 確認環境（`make px4_sitl gz_x500`）
- [x] 在 `sim/models/` 自建機體：以 `x500` 為基底加左右兩顆相機（基線長度、解析度、頻率寫進模型與文件），**不加** OdometryPublisher（G13、G14）；建立對應 airframe 並以 `PX4_SIM_MODEL` 啟動
- [x] IMU 雜訊參數明確設定並記錄（G10）（step-16 修正：偏差的 `dynamic_bias_stddev` 換算錯了，漂移快 22 倍，見 step-16 實作備註）
- [x] [ros_gz](https://github.com/gazebosim/ros_gz) 把雙目影像、IMU、Gazebo 真值位姿帶進 ROS 2；uXRCE-DDS agent 帶出 `/fmu/out/vehicle_local_position`、`/fmu/out/vehicle_odometry`
- [x] `scripts/run_sitl_gps_square.sh`：起 Gazebo、PX4、agent、bridge，經 offboard 或任務自動起飛、飛 20 m 方形、降落、收集資料、自我終結
- [x] 錄成 ROS 2 bag，供 step-16 離線重播

**驗收標準**
- 腳本連續跑 3 次都自動完成並退出，`pgrep` 無殘留。
- PX4 在 GPS 模式下 `vehicle_local_position` 對 Gazebo 真值的水平誤差統計（中位數、最大）記錄成基線。
- 雙目影像、IMU 的實際頻率、時間戳與 Gazebo 模擬時間的關係記錄下來。

**實作備註（2026-12-26）**
- PX4 v1.17 的 DDS topic 名在訊息版本 > 0 時加 `_v<N>`：上面寫的 `/fmu/out/vehicle_local_position` 實際是 `/fmu/out/vehicle_local_position_v1`（`vehicle_odometry` 版本 0，不變）。
- ros_gz 不在 ROS 2 Jazzy 的二進位包裡，從原始碼編（`scripts/build_ros_gz.sh`，版本照 Jazzy 的發行清單）；Gazebo Harmonic 照 PX4 `ubuntu.sh` 從 packages.osrfoundation.org 裝（`scripts/px4-gz.apt`）。
- airframe `4090_gz_x500_stereo` 用 `patches/px4/0001` 加；世界由腳本以 `--headless-rendering` 起（`PX4_GZ_STANDALONE=1`），沒有 GPU 也能出相機畫面（軟體算圖，即時倍率約 0.45）。
- 自動飛行走 offboard（`tools/px4_square_flight.py`）。GPS 誤差用 PX4 的 ULog 算（估計與 GZBridge 真值同一個 lockstep 時鐘）：PX4 經 uXRCE-DDS 發出的時間戳是 agent 的牆鐘，Gazebo 慢於即時時會漂。

**驗收狀態（2026-12-26，雲端容器、沒有 GPU，`789f3d9`，詳見 `docs/baseline.md` step-4 段）**
- [x] 連續 3 次自動完成並退出，`pgrep` 無殘留（3/3）。
- [x] GPS 模式水平誤差記成基線：中位數 0.63 / 0.61 / 0.65 m、最大 1.34 / 1.30 / 1.36 m（離地到開始降落）。誤差和速度的相關係數 0.96：估計比真值早約 0.12 s，挪掉後中位數 0.11～0.14 m；原因排 step-5（G8）。step-5 查到：`EKF2_GPS_DELAY` 預設 110 ms，Gazebo 的 GPS 沒有延遲。
- [x] 雙目 20.0 Hz、IMU 200.0 Hz（Gazebo 時間），時間戳嚴格遞增；影像 stamp 比錄到時的 `/clock` 晚約 50 ms、IMU 約 1 ms。

### step-5：完美視覺：`gz_x500_vision` 真值走 EKF2 外部視覺，關 GPS 定點

**目標**：在 SLAM 還沒接進來之前，先用 Gazebo 真值（`gz_x500_vision` 經 GZBridge 發到 `vehicle_visual_odometry`）把「外部視覺 → EKF2 → 關 GPS 定點」這一半鏈路打通並量出基線。之後 SLAM 版本的表現差，可以直接和這個上限比。

**內容**
- [x] 讀 v1.17.0 的 `GZBridge.cpp` odometry 回呼與 EKF2 外部視覺融合程式碼，寫明真值訊息的 `pose_frame`、`velocity_frame`、時間戳怎麼填（G8、G13）：`pose_frame` NED（世界原點）、`velocity_frame` BODY_FRD、`timestamp_sample` 是 GZBridge 收到的時刻（lockstep 下＝位姿的模擬時間），EKF2 再減 `EKF2_EV_DELAY`，所以設 0
- [x] `scripts/px4_params_ev.sh`：設定 `EKF2_EV_CTRL`、`EKF2_HGT_REF`、`EKF2_GPS_CTRL`、`EKF2_EV_DELAY`、`EKF2_EV_NOISE_MD`，每個值附原因（G9）；參數檔入庫（`scripts/px4_ev.params`，另加 `EKF2_GPS_DELAY`、`EKF2_EV*_NOISE`、`SYS_FAILURE_EN`）
- [x] 兩種關 GPS 方式各做一次並寫明差異：開機就 `EKF2_GPS_CTRL=0`；飛行中用 `failure gps off`（v1.17.0 有這個指令，啟用條件從原始碼確認後寫進腳本）（G12）：啟用條件 `SYS_FAILURE_EN 1`；但 v1.17.0 只有 Gazebo Classic 的模擬器處理 GPS 故障注入，在 Gazebo Harmonic 下**沒有作用**（逾時、GPS 照用）。飛行中有效的關法是 `param set EKF2_GPS_CTRL 0`，也做了一次
- [x] `scripts/run_sitl_perfect_ev_hold.sh`：起飛、進 Position 模式、定點 60 秒、降落、自我終結
- [x] （step-4 實測排過來）查 PX4 估計比 GZBridge 真值早約 0.12 s 的原因（step-4 GPS 誤差和速度的相關係數 0.96）：真值與感測器在 GZBridge 怎麼蓋時間戳，外部視覺的時間戳要怎麼填才不會帶進同樣的偏差（G8）：`EKF2_GPS_DELAY` 預設 110 ms，而 GZBridge 給 GPS 蓋的是收到的時刻、Gazebo 的 GPS 沒有延遲；設 0 重飛，時間差 −0.012 s、水平誤差中位數 0.117 m、最大 0.211 m。外部視覺同理：時間戳是位姿的時刻就 `EKF2_EV_DELAY 0`

**驗收標準**
- 從 PX4 端讀出 `estimator_status_flags.cs_ev_pos`（與所設定的 `cs_ev_vel`／`cs_ev_hgt`／`cs_ev_yaw`）為真，GPS 融合旗標為假；不從 ROS 端推論。
- 定點 60 秒、連續 5 次，水平漂移相對 Gazebo 真值的中位數與最大值記入基線（這是 SLAM 版本的上限）。
- 刻意把 `EKF2_EV_CTRL` 設回 0，確認旗標變假、Position 模式無法維持，把現象記成坑（證明驗收真的量到下游）。

**實作筆記（2026-12-26）**
- 機體用 PX4 自帶的 airframe `4005_gz_x500_vision`；Gazebo 不帶 `--headless-rendering`（沒有相機），模擬約即時速度。
- Position 模式要有手動控制來源：飛行節點（`tools/px4_hold_flight.py`）全程送置中的搖桿到 `/fmu/in/manual_control_input`；定點的 60 秒是模擬時間（`use_sim_time`）。定點中的 PX4 shell 指令在另一條執行緒跑，否則 `failure` 等回應的 1 s 會讓搖桿斷訊（`COM_RC_LOSS_T` 0.5 s）、觸發保護降落。
- 參數經 `PX4_PARAM_*` 傳入後逐一讀回；要重開才生效的讀回不對就判啟動失敗。
- 兩支 SITL 腳本的共用部分抽成 `scripts/sitl_common.sh`。Gazebo 偶爾啟動就段錯誤（gz-transport 的 `getenv`），世界在時鐘出現前死掉會重起，最多 3 次；剛起的程序群組也能停掉（第一批第 4 次卡在這裡）。

**驗收狀態（2026-12-26，雲端容器、沒有 GPU，詳見 `docs/baseline.md` step-5 段）**
- [x] 從 PX4 的 ULog 讀 `estimator_status_flags`：5 次定點範圍內 `cs_ev_pos`／`cs_ev_vel`／`cs_ev_hgt`／`cs_ev_yaw` 100% 為真，`cs_gnss_pos`／`cs_gnss_vel`／`cs_gps_hgt` 100% 為假。
- [x] 定點 60 秒連續 5 次（5/5，自審修正後的 `1f65e09`；第一批 4/5，Gazebo 啟動當掉，修好重跑）：機體相對真值的水平漂移中位數 1.8～2.0 mm、最大 3.6～4.5 mm；估計誤差中位數 0.2～0.3 mm、最大 0.6～0.8 mm。這是 SLAM 版本的上限。
- [x] `EKF2_EV_CTRL` 設回 0：0.08 s 旗標變假、4.1 s `xy_valid` 變假、4.1 s 降成 Altitude 模式（記成坑）。

### step-6：SO(3)/SE(3) 手刻與測試

**目標**：不用函式庫寫出 `exp`、`log`、`hat`、`vee`、伴隨矩陣、左右 Jacobian。

**內容**
- [x] 先以 [Sophus](https://github.com/strasdat/Sophus) 為對方規格寫測試，再實作（`lie/tests/test_lie.cpp`，GoogleTest 16 個；所有函式回傳 0 時 12 個失敗）
- [x] 參考：[A micro Lie theory for state estimation in robotics](https://arxiv.org/abs/1812.01537)、《視覺 SLAM 十四講》第 3～4 講（[slambook2](https://github.com/gaoxiang12/slambook2)／[slambook-en](https://github.com/gaoxiang12/slambook-en)）：公式照 micro Lie theory，SE(3) Jacobian 的 Q 矩陣照 Barfoot《State Estimation for Robotics》；每一條都由測試對 Sophus 或數值微分驗過，沒有逐頁核對式號

**驗收標準**
- 10,000 組隨機旋轉向量（含接近 0 與接近 π）`log(exp(φ))` 誤差 < 1e-9，且與 Sophus 一致。
- 右 Jacobian 對數值微分相對誤差 < 1e-6。

**實作筆記（2026-12-27）**
- C++17，放在 `lie/`（`learn_slam::so3`、`learn_slam::se3`），`scripts/build_lie.sh` 建到 `build/lie`；Eigen 只當矩陣型別。慣例照 Sophus（SE(3) 切空間平移在前）。
- θ < 0.25 用 Taylor 級數；θ > π − 0.25 時 Log 的軸改從 R 的對稱部分取。直接照課本公式算，接近 0 會有消去誤差、接近 π 會把軸弄丟（`lie_naive` 印出誤差）。
- Sophus 1.24.6 自己的 SE(3) Exp 在 θ ≈ 1e-8 時差到 8.1e-8（`(1 − cos θ)/θ²` 照公式算、`cos θ` 捨入成 1）；SE(3) Exp 另用 long double 冪級數當參考。

**驗收狀態（2026-12-27，雲端容器，`0148543`，詳見 `docs/baseline.md` step-6 段）**
- [x] 10,000 組隨機旋轉向量（一般 7,000、接近 0 1,500、接近 π 1,500）：`log(exp(φ))` 最大誤差 1.5e-15；和 Sophus 的 Log 最大差 2.2e-15、Exp 1.5e-15。
- [x] 右 Jacobian 對數值微分相對誤差最大 3.7e-11（SO(3)）；SE(3) 也做了，最大 7.4e-11。

### step-7：高斯牛頓／LM 手刻，Ceres 解 BAL

**目標**：會把估測問題寫成非線性最小平方，理解 GN 與 LM 的差別與 Schur 補。

**內容**
- [x] 手刻 GN、LM 擬合 y = exp(ax² + bx + c)（`optim/src/curve_fit.cpp`；slambook 第 6 講的資料與起點，和 Ceres 解同一組殘差比對）
- [x] 用 [Ceres](https://ceres-solver.readthedocs.io/latest/nnls_tutorial.html) 解 [BAL](https://grail.cs.washington.edu/projects/bal) 小資料集（`optim/src/bal.cpp`、`scripts/run_bal.sh`；BAL 官網連不到，用 Ceres 原始碼附的 `problem-16-22106-pre.txt`，SHA-256 釘在 `scripts/bal.sha256`）

**驗收標準**
- 手刻 GN 每個參數收斂誤差 < 1e-6（對同一組殘差的 Ceres 最小平方解），並輸出 cost 曲線；對真值的差與雜訊造成的標準差記入基線。（2026-12-27 poyi 選定：原本寫「每個參數收斂誤差 < 0.05」，照字面對真值比時量到的是雜訊，slambook 的設定下標準差 0.13～0.18。）
- BAL 最佳化後平均重投影誤差下降一個數量級以上；`DENSE_SCHUR` 與 `SPARSE_SCHUR` 耗時對照記入基線。

**實作筆記（2026-12-27）**
- C++17，放在 `optim/`，`scripts/build_optim.sh` 建到 `build/optim`；測試拿 Ceres 當對方規格（同一組殘差的 Ceres 解、Ceres 附的 BAL 殘差 `snavely_reprojection_error.h`）。
- LM 的阻尼照 Madsen、Nielsen、Tingleff（2004）演算法 3.16。從 (−5, 0, 0) 起，GN 第一步就讓 exp() 溢位；LM 連續拒絕 5 步、μ 加大之後才前進，最後收斂。
- 角軸旋轉在 θ < 0.25 用 Taylor 級數（同 step-6）：一階近似 I + hat(w) 的導數差 O(θ)，Ceres 2.2 的 `AngleAxisRotatePoint` 在 θ ≈ 1e-10～1e-8 的導數也不準（`docs/baseline.md` step-7 §4）。
- 只有 16 台相機，Schur 補後的系統只有 144×144，DENSE_SCHUR 比 SPARSE_SCHUR 快；不做 Schur（SPARSE_NORMAL_CHOLESKY）線性解法慢 4.8 倍。

**驗收狀態（2026-12-27，雲端容器，詳見 `docs/baseline.md` step-7 段）**
- [x] 手刻 GN 對 Ceres 最小平方解的差最大 2.6e-11（門檻 1e-6）；cost 曲線已輸出（11 次，1.6e6 → 60.258）。對真值的差 0.144、0.198、0.059，雜訊造成的標準差 0.127、0.180、0.063，已記入基線。
- [x] BAL 平均重投影誤差 6.717 → 0.423 px（降為 1/15.9，DENSE_SCHUR 與 SPARSE_SCHUR 相同）；耗時（1 執行緒，5 次中位數）DENSE_SCHUR 0.883 s、SPARSE_SCHUR 0.948 s，4 執行緒 0.569 s、0.603 s，已記入基線。

### step-8：GTSAM 位姿圖與邊緣化

**目標**：用因子圖表達 SLAM，理解迴環邊與邊緣協方差。

**內容**
- [x] 參考 [Factor Graphs for Robot Perception](https://www.cs.cmu.edu/~kaess/pub/Dellaert17fnt.html)、[iSAM2](https://www.cs.cmu.edu/~kaess/pub/Kaess12ijrr.html)、[GTSAM 教學](https://doc-gtsam.readthedocs.io/en/latest/Tutorials.html)：用法和 GTSAM 4.3 原始碼附的 `Pose2SLAMExample.cpp` 相同；iSAM2 只拿來和批次結果對照。沒有逐頁核對式號，協方差由測試對一階傳播、反 Hessian 與 Monte Carlo 驗過
- [x] 2D 位姿圖：一圈里程計 ＋ 一條迴環邊（`graph/src/pose_graph.cpp`：半徑 5 m、36 步；`graph/src/schur.cpp`：Schur 補）

**驗收標準**
- 加迴環前後終點誤差與 `Marginals` 協方差的變化記入基線。
- 手算一個 3 變數的 Schur 補，與程式結果一致到 1e-9。

**實作筆記（2026-12-27）**
- C++17，放在 `graph/`，`scripts/build_graph.sh` 建到 `build/graph`；GTSAM 是對方規格，它的 `Marginals` 另用一階傳播、反 Hessian 與 Monte Carlo NEES 對照。
- `scripts/third_party.lock` 的 gtsam 加 `CMAKE_INSTALL_RPATH=$ORIGIN`：原本裝好的 `libgtsam.so` 找不到自己的 `libmetis-gtsam.so`。
- 加迴環後終點的 σ 幾乎等於迴環邊的 σ；最不確定的是半圈處。

**驗收狀態（2026-12-27，雲端容器，詳見 `docs/baseline.md` step-8 段）**
- [x] 終點誤差 0.558 → 0.035 m；`Marginals` 終點 σ 0.442/0.358 m、3.00° → 0.020/0.020 m、0.199°（半圈處 0.308/0.257 m、2.12° → 0.212/0.156 m、1.32°），已記入基線；500 次 Monte Carlo 的 NEES 平均 2.93、2.94。
- [x] 3 變數 Schur 補手算 x3 的邊緣資訊 9/11，程式差 1.7e-15、GTSAM 差 1.8e-15。

### step-9：相機模型、標定、兩視圖幾何

**目標**：會標定、做對極幾何、三角化與 PnP，知道退化情況。

**內容**
- [x] 用 EuRoC 標定序列或自己的相機標定；參考 [Kalibr](https://github.com/ethz-asl/kalibr)、[Multiple View Geometry](https://www.cambridge.org/core_title/gb/237911)：用 EuRoC 的棋盤格序列 `cam_checkerboard` 標定 cam0（`vision/src/calib.cpp`，OpenCV 偵測與標定、自己的相機模型算誤差）。沒跑 Kalibr；Multiple View Geometry 的 8 點法、Sampson 誤差、退化情況照書上的定義寫，沒有逐頁核對式號
- [x] EuRoC 兩影格：匹配 → RANSAC 本質矩陣 → R, t → 三角化 → PnP（`vision/src/two_view.cpp`：ORB、MAGSAC++ 本質矩陣、Sampson 精修、DLT、EPnP）
- [x] 順帶（step-8 自審排過來）：`tests/test_lie.py`、`tests/test_optim.py` 的 GoogleTest 若當掉沒寫出 XML，pytest 只報解析錯誤；改成先確認 XML 存在，否則印出程式輸出（`tests/test_graph.py` 已這樣做）

**驗收標準**
- 標定平均重投影誤差 < 0.5 px。
- 兩視圖（MH_01，跑之前定好的 26 組）R 對真值誤差每組 < 1°；t 方向誤差中位數 < 5°，且至少 80% 的組 < 5°；每 10 幀一組（255 組）的分布記入基線。
  - 2026-12-27 依實測改寫（poyi 選 1）：原文「t 方向誤差 < 5°」照每一組算 24/26；查過兩組超過的原因（見 `docs/baseline.md` step-9 §3），每 10 幀一組時 84% < 5°，每一組都 < 5° 的機率約 1%。
- 純旋轉與共平面兩種退化各做一組，記錄哪個模型失敗。

**實作筆記（2026-12-27）**
- C++17，放在 `vision/`，`scripts/build_vision.sh` 建到 `build/vision`；OpenCV 4.6（apt，step-2 就有）是對方規格。標定資料用 `scripts/fetch_euroc_calib.sh` 從 ETH Research Collection 下載，SHA-256 釘在 `scripts/euroc.sha256`。
- 兩影格的規則在跑之前定好（MH_01 從第 800 幀起每 100 幀一組、間隔 10 幀、第三幀再隔 10 幀，真值基線 < 0.1 m 的另列）。第一次用一般 RANSAC 跑，t 方向中位數 5.3°；看到結果後改成 MAGSAC++ 加 Sampson 精修，中位數 2.1°。兩版都記在 `docs/baseline.md`。
- 共平面時 5 點法也會錯（選到平面的另一組解），要用單應矩陣分解；ORB-SLAM 初始化同時算 H 和 F 就是這個原因。

**驗收狀態（2026-12-27，雲端容器，詳見 `docs/baseline.md` step-9 段）**
- [x] 標定平均重投影誤差：擬合 60 張 0.188 px、留出 60 張 0.184 px。
- [x] 兩視圖 R：26 組全部 < 1°，最大 0.51°。
- [x] 兩視圖 t 方向：中位數 2.07°，24/26 組（92%）< 5°；超過的第 1000 幀 9.85°、第 1800 幀 6.39° 查過原因（轉得快、場景遠、對挑到哪兩幀很敏感）。每 10 幀一組 255 組：中位數 2.32°、84% < 5°。
- [x] 純旋轉：8 點法 26/50、5 點法 9/50 失敗，單應矩陣全對；共平面：8 點法 50/50、5 點法 47/50 失敗，單應矩陣分解全對。

### step-10：IMU 積分與預積分

**目標**：理解 IMU 誤差模型、純積分的發散、預積分與零偏一階修正。

**內容**
- [x] 參考 [On-Manifold Preintegration](https://arxiv.org/abs/1512.02363)、[Kalibr IMU 雜訊模型](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration)：Manifold 寫法照論文的離散式，Tangent 寫法照 GTSAM 4.3 的 `TangentPreintegration`；沒有逐頁核對式號，每個量都由測試對 GTSAM 與重新積分驗過。Kalibr 的雜訊參數（EuRoC `imu0/sensor.yaml`）只拿來設 GTSAM 的協方差，協方差本身沒驗
- [x] EuRoC IMU 從真值起點純積分；實作預積分，以 GTSAM `PreintegratedImuMeasurements` 為對方規格寫測試（`imu/src/imu.cpp`；這個 GTSAM 的 `PreintegratedImuMeasurements` 是 Tangent 版本，所以兩種寫法都做、各自對 GTSAM 的那一個）

**驗收標準**
- 純積分位置誤差隨時間曲線記入基線。
- 預積分 ΔR、Δv、Δp 與 GTSAM 差異 < 1e-6。
- 零偏改 0.01 rad/s 時，一階修正與重新積分的差距記入基線。

**實作筆記（2026-12-27）**
- C++17，放在 `imu/`，`scripts/build_imu.sh` 建到 `build/imu`；SO(3) 用 step-6 的 `lie/`（直接編進來），GTSAM 只在測試與工具裡當對方規格。
- 這個 GTSAM 是用 `GTSAM_TANGENT_PREINTEGRATION` 建的，`PreintegratedImuMeasurements` 是 θ 在切空間累積的 Tangent 版本，和論文的 Manifold 寫法 1 秒差 0.0014°；兩種都寫了。
- 不扣零偏時純積分 10 秒就差 124 m：陀螺零偏讓重力漏進水平，跟 t³ 長。

**驗收狀態（2026-12-27，雲端容器，詳見 `docs/baseline.md` step-10 段）**
- [x] 純積分（MH_01，5 個起點、60 秒）：用真值零偏時 10 秒 0.99～2.29 m、60 秒 69～330 m；不扣零偏 10 秒 124～132 m。曲線記入基線。
- [x] 預積分對 GTSAM：Tangent 對 `PreintegratedImuMeasurements` 最大 2.9e-13，Manifold 對 `ManifoldPreintegration` 最大 1.0e-12（0.1～5 秒視窗）。
- [x] 陀螺零偏改 0.01 rad/s：1 秒視窗一階修正對重新積分 ΔR 3.3e-5°（Tangent）、Δv 1.6e-4 m/s、Δp 4.1e-5 m；0.1～5 秒都記入基線。

### step-11：雙目 VO

**目標**：一個能跑完 EuRoC 的雙目前端。

**內容**
- [x] ORB 匹配與 KLT 光流比較；參考 [Visual Odometry 教學](https://rpg.ifi.uzh.ch/visual_odometry_tutorial.html)、[ORB-SLAM](https://arxiv.org/abs/1502.00956)：兩種前端放在同一個追蹤器裡（`vo/src/vo.cpp`），只換「左右怎麼配對」和「前後幀怎麼關聯」；雙目的次像素視差照 ORB-SLAM 的 SAD＋拋物線
- [x] `scripts/run_vo_euroc.sh` 跑 N 次（預設 5 次 × ORB、KLT；種子只打亂 PnP 對應點的順序）

**驗收標準**
- `MH_01_easy` 全程不丟追蹤；ATE（SE(3) 對齊）中位數記入基線，作為 step-13 的對照組。

**實作筆記（2026-12-28）**
- C++17，放在 `vo/`，`scripts/build_vo.sh` 建到 `build/vo`；相機模型和 EuRoC 讀檔用 step-9 的 `vision/`（直接編進來），OpenCV 4.6（apt）做校正、特徵、光流和 PnP。
- 流程：`cv::stereoRectify`（和 ORB-SLAM3、`tools/euroc_cam_gt.py` 同一個呼叫）→ 左右配對成 3D 點 → 關鍵幀的點和新的左影像關聯 → EPnP RANSAC（2 px）＋ LM 精修 → 內點少於 120 開新關鍵幀；少於 20 算丟失，用等速度模型預測並在那裡開關鍵幀。沒有 BA、沒有地圖、沒有迴環（BA 是 step-13）。
- 「丟失」是 PnP 內點少於 20 的幀。軌跡是校正後左相機（ORB-SLAM3 雙目存的那個座標）。

**驗收狀態（2026-12-28，雲端容器，詳見 `docs/baseline.md` step-11 段）**
- [x] `MH_01_easy` 全程不丟追蹤：ORB、KLT 各 5 次，3682 幀全部追到，0 幀丟失；一幀最少的 PnP 內點 ORB 32、KLT 66。
- [x] ATE（SE(3) 對齊，每次一個 RMSE，取 5 次的中位數）記入基線：ORB 0.140 m（0.072～0.374）、KLT 0.118 m（0.091～0.173）；對照 step-2 ORB-SLAM3 雙目 0.0299 m。
- 順便看了 step-9 留下的兩組（第 1000→1010、1800→1810 幀）：雙目 VO 的平移方向誤差 ORB 0.6°～4.0°、KLT 0.7°～2.3°（step-9 兩影格是 9.9°、6.4°）；雙目有深度，方向不再只靠兩幀的視差定。

### step-12：單目 VO 與尺度漂移特性化

**目標**：親眼看到單目尺度漂移（G11），理解最終鏈路為什麼用雙目＋IMU。

**驗收標準**
- Sim(3) 對齊 ATE 與「每 10 m 估測距離／真值距離」曲線記入基線。
- 參考 [Direct Sparse Odometry](https://arxiv.org/abs/1607.02565) 寫一段特徵法與直接法的取捨。

**實作筆記（2026-12-28）**
- 單目 VO 放在 `vo/`（`mono.hpp`、`mono.cpp`、工具 `mono_run`），用 step-11 同一套校正後的左影像（只用左邊），軌跡座標和 step-11 一樣。前端只做 KLT（step-11 裡 KLT 比 ORB 準、也穩）。
- 流程：參考幀的角點用 KLT 一路追；三角化後的中位數視差到 3° 才用本質矩陣初始化（1.5° 時合成場景上旋轉 60 幀漂 2°，3° 時 0.3°）；尺度任意，第一批點的中位數深度設成 1。之後 PnP 追蹤；每個角點記住第一次被看到的那一幀與位姿，關鍵幀時視差 ≥ 1° 的拿來三角化成新地標。丟失時重新初始化，新的尺度、新的座標，記成另一段（MH_01 上沒有發生）。
- `tools/scale_drift.py`：整條軌跡只對齊一次（單目 Sim(3)、雙目 SE(3)），真值路徑每 10 m 切一段，算同一段時間的估測路徑長／真值路徑長（每 0.5 秒取一個位姿，避免抖動灌長路徑）。`scripts/run_vo_euroc.sh --frontends mono` 跑單目，每次都算。

**驗收狀態（2026-12-28，雲端容器，詳見 `docs/baseline.md` step-12 段）**
- [x] Sim(3) 對齊 ATE 與每 10 m 曲線記入基線：MH_01 單目 5 次全程追到（3682 幀、1 段、0 幀丟失），ATE 中位數 0.696 m（0.326～1.270）；每 10 m 的比值 0.64～5.10，扣掉第 4 次是 0.88～1.11。同一批雙目 KLT（SE(3)，不調尺度）0.978～0.998。
- [x] 特徵法與直接法的取捨：寫在基線 step-12 段與教學章 §6（讀了 DSO 的論文頁摘要；沒讀全文）。

### step-13：滑動視窗局部 BA

**目標**：在 step-11 的 VO 上加局部 BA（行為 PR，對照 step-11 基線）。

**驗收標準**
- ATE 改善量可歸因到 BA（同序列、同前端參數），其餘指標（追蹤率、每幀耗時）的變化記錄並解釋。

**實作筆記（2026-12-28）**
- 局部 BA 放在 `vo/`（`ba.hpp`、`ba.cpp`），用 step-7 已經裝好的 Ceres 2.2（`third_party/install`），沒有裝新東西。Levenberg-Marquardt、DENSE_SCHUR、Huber 2.4477 px、最多 10 次迭代、單執行緒。位姿用 T_c_w（四元數＋平移），地標在世界座標。
- 什麼時候跑：雙目追蹤器（step-11）要開新關鍵幀時。視窗是最後 `ba_window` 個關鍵幀段裡的每一幀（`vo_run --ba-window 3`），最舊的關鍵幀固定（規範自由度）。地標在建立它的關鍵幀有雙目觀測（u、v、右影像 u，3 維殘差），在之後的幀有 PnP 內點的單目觀測（2 維）。只輸出當下這一幀精修後的位姿（因果：已經輸出的位姿不回頭改），它也是新關鍵幀的起點。`--ba-window 0`（預設）時不跑 BA，但 PnP 是下一點的修正版，所以不等於 step-11 的程式。
- 順便修了 step-11 的一個問題（行為改變）：視野幾乎是一個平面時，EPnP＋LM 會落到另一個解（合成 60 幀偏 1.5 m）。現在 RANSAC＋LM 之後，也從等速預測的位姿跑一次 LM，取重投影誤差小的。MH_01 上同種子比 step-11：ORB 中位數 0.140 → 0.108 m、KLT 0.118 → 0.108 m（兩種前端都有變好也有變差的種子）。所以 BA 的對照組是**修正後**的追蹤器、BA 關。
- `tools/compare_vo.py`：兩批同種子一對一比（ATE 比值、丟失、每幀耗時中位數與平均），並檢查兩批的設定只差 BA。`vo_run --ba-max-frames N` 限制一次 BA 的位姿數（關鍵幀一定放，其餘平均抽），`--ba-log` 每次 BA 記一列。

**驗收狀態（2026-12-28，雲端容器，詳見 `docs/baseline.md` step-13 段）**
- [x] ATE 改善量可歸因到 BA：MH_01，同一批修正後的前端、同種子 1～5，只差 `--ba-window 0` 和 `3`。ORB ATE 中位數 0.108 → 0.083 m（範圍 0.072～0.392 → 0.062～0.229），5 對都變小（1 對只小 0.5%），比值中位數 0.65（0.23～1.00）；KLT 0.108 → 0.067 m（0.068～0.142 → 0.038～0.087），4 對變小，比值中位數 0.64（0.32～1.15）。
- [x] 其餘指標記錄並解釋：追蹤率不變（20 次都是 0 幀丟失、關鍵幀數幾乎一樣）。每幀耗時中位數不變（ORB 14～15 ms、KLT 5 ms），平均 ORB 16.5 → 40.3 ms、KLT 6.3 → 26.1 ms：BA 只在關鍵幀跑，而無人機懸停時很久才開一個關鍵幀，視窗累積到 500 多幀，那幾次 BA 要 7～21 s。限制成 30 個位姿後最長 0.17 s、平均 ORB 18.0 ms、KLT 7.8 ms，改善少一些（ORB 4/5、KLT 3/5 對變小）；只放關鍵幀時改善幾乎沒了（各 2/5），因為這個追蹤器每開一個關鍵幀就換一批新地標，地標只被一段裡的幀看到。

### step-14：詞袋迴環與重定位

**目標**：用 [DBoW2](https://github.com/dorian3d/DBoW2) 做迴環偵測、位姿圖修正與跨序列重定位。

**內容**
- [x] 參考 [ORB-SLAM2](https://arxiv.org/abs/1610.06475)
- [x] （step-2 轉來）讀 ORB-SLAM3 `LoopClosing` 的全域 BA：`mnFullBAIdx` 是 `bool`，「跑的期間又開了新一輪就丟掉結果」的判斷只有第一次有效。寫一個會觸發兩次全域 BA 的序列確認這個推論；要不要修另外決定（修了是行為改變，對照 step-2 基線）

**驗收標準**
- 迴環 precision 100%，recall 記入基線。
- 迴環修正前後 ATE 對照。
- 用 `MH_01` 建的地圖在 `MH_02` 重定位成功，時間記入基線。

**實作筆記（2026-12-28）**
- 迴環與重定位放在 `loop/`（`loop.hpp`、`loop.cpp`，工具 `loop_run`、`reloc_run`，`scripts/build_loop.sh`）。DBoW2 用 ORB-SLAM3 附的那份（BSD，編進來），詞袋用它的 `ORBvoc.txt`（執行時讀，約 4 秒）；位姿圖用 step-8 的 GTSAM（Pose3）；VO 是 step-13 的雙目追蹤器（局部 BA，視窗 3、最多 30 個位姿）。沒有裝新東西；MH_02 從 step-1 已下載的機房壓縮檔解出來。
- 偵測：每個關鍵幀算 ORB 雙目點與詞袋，和 20 秒以前的每個關鍵幀比分數（線性掃，幾百個關鍵幀），分數最高的 3 個做幾何驗證：ORB 配對 → PnP RANSAC（只用 8 m 內的點，10 m 外的深度不準，會讓位置偏 0.5～1.4 m）→ 至少 50 個內點 → 反方向（候選的像素對查詢的點）再解一次，兩個位姿差 < 0.1 m、< 1°。連續兩個關鍵幀都驗證到相鄰的候選才算迴環。
- 修正：序列跑完後，關鍵幀之間的 VO 相對運動和迴環一起放進位姿圖，第一個關鍵幀固定；每一幀跟著它所屬的關鍵幀移動。迴環是一邊走一邊找，修正只在最後做一次。
- 重定位：`loop_run` 把修正後的關鍵幀（位姿、雙目點、描述子）存成地圖；`reloc_run` 對另一個序列的幀查詢，用和迴環同一套驗證（雙向 PnP），再搬到地圖座標。
- 評估：`tools/loop_eval.py`（迴環對真值：位置差 < 0.2 m、傾斜差 < 1°、航向差 < 5°；20 秒以前有關鍵幀在 1 m、30° 內的查詢算一次機會，recall = 抓到正確迴環的機會 / 機會），`tools/reloc_eval.py`（MH_01 的軌跡對真值求一個 SE(3)，把重定位的位姿搬到真值座標，和 MH_02 的真值比；位置差 < 0.3 m 算對），`scripts/run_loop_euroc.sh` 批次。
- 航向另外判的原因：隔兩分鐘以上的迴環，位置和真值差 1～4 cm、傾斜差 ≤ 0.6°，但航向一致差 3.4～4.1°，誤差軸都是鉛直方向；ORB-SLAM3 雙目 15 次（有自己的迴環與全域 BA）在同樣的時間對上，和我們的迴環只差 0.05～0.5°、和真值同樣差 3.6～3.9°。機房的真值位置來自雷射追蹤，姿態是估出來的，推論是真值的航向在漂（基線 step-14 段 §4）。

**驗收狀態（2026-12-28，雲端容器，詳見 `docs/baseline.md` step-14 段）**
- [x] 參考 ORB-SLAM2：讀了 arXiv 論文頁的摘要；做法的對照依據的是 ORB-SLAM3 的原始碼（`LoopClosing.cc`、`KeyFrameDatabase.cc`，從 ORB-SLAM2 演變來的），寫在基線 step-14 段 §6 與教學章。
- [x] （step-2 轉來）`mnFullBAIdx`：推論要改：`idx` 是在全域 BA **跑完之後**才讀 `mnFullBAIdx`，所以 `if(idx!=mnFullBAIdx)` 永遠相等，不是「只有第一次有效」而是從來不會丟結果；真正擋舊結果的是 `mbStopGBA`，但新的一輪開跑時把它設回 false。在 ORB-SLAM3 副本加印訊息（不進 repo，diff 在基線證據裡），讓每輪全域 BA 多 5 秒、且這 5 秒不看停止旗標（像一次很長的迭代）：V1_02 雙目 3 次都觸發兩次以上的中止，被中止的舊一輪在新一輪開跑後**仍被套用**（3 次都有）；套用時又把「正在跑」的旗標清掉，下一個迴環就不中止最新那一輪，兩輪同時跑、都被套用（另 2 回）；改成「開跑時記下編號、套用前比對」後 3 次裡丟掉 1 回。ATE 3 次未修 0.049～0.054 m、修後 0.036～0.038 m，但次數少、修後有 2 次只觸發兩輪，不能說是修正的效果。沒有延遲時（V1_02 單目 10 次）每次都只有 1 輪、沒有中止、ATE 0.014～0.148 m，沒有重現 step-2 的 0.84 m。poyi 2026-12-28 決定這一步不加 patch（沒有改 `third_party` 的 patch）。
- [x] 迴環 precision 100%，recall 記入基線（正確的條件看過結果才改；poyi 2026-12-28 選用位置、傾斜、航向分開判，兩種條件的數字都留著）：MH_01，ORB、KLT 各 5 次（種子 1～5），能對真值檢查的迴環 ORB 49/49、KLT 25/25 正確；recall 中位數 ORB 0.32（0.31～0.36）、KLT 0.26（0.25～0.29）。正確的定義含「航向差 < 5°」，原因見上面實作筆記；只看位置與傾斜時，最大誤差 0.11 m、0.6°。
- [x] 迴環修正前後 ATE：ORB 中位數 0.129 → 0.046 m（範圍 0.054～0.384 → 0.043～0.091），KLT 0.072 → 0.046 m（0.053～0.093 → 0.042～0.046），10 次都變小；ORB-SLAM3 雙目 0.030 m（step-11 段）。
- [x] MH_01 的地圖在 MH_02 重定位：10 張地圖都在 MH_02 的第一幀就重定位成功（那時真值還沒開始，第一個能對真值檢查的是第 1.0 s，誤差 < 0.3 m）；從程式啟動到第一次成功 4.1～5.0 s，其中讀詞袋約 4 s；一次查詢 33～42 ms。每 10 幀試一次，約 65% 的幀找得到位置，其中約 97% 誤差 < 0.3 m（中位數 4～7 cm）；10 張地圖合計 11 次錯 0.3 m 以上（最大 0.66 m，其中 7 次在同一張）。重定位和迴環一樣要雙向一致（自審後加的）。

### step-15：VIO 對照基線：OpenVINS（VINS-Fusion 跳過）

**目標**：量出成熟 VIO 在 EuRoC 的基線，也是決策 2 的後備實測。

**範圍變更（2026-12-29，poyi 決定）**：原本是 OpenVINS 與 VINS-Fusion 兩個。VINS-Fusion 上游（`HKUST-Aerial-Robotics/VINS-Fusion`）只支援 ROS 1，Ubuntu 24.04 沒有 ROS 1；它還用了 Ceres 2.2 已拿掉的 `LocalParameterization`（6 個檔）與 OpenCV 4 不認得的舊常數（9 處）。要跑得打 GPLv3 patch 拿掉 ROS、另建一份 Ceres 2.1。poyi 選「只跑 OpenVINS」，VINS-Fusion 先跳過。

**內容**
- [x] 加進 `setup_third_party.sh`；參考 [MSCKF](https://intra.ece.ucr.edu/~mourikis/papers/MourikisRoumeliotis-ICRA07.pdf)、[VINS-Mono](https://arxiv.org/abs/1708.03852)
- [x] `V1_01_easy`、`V2_03_difficult` 各跑 5 次

**驗收標準**
- ATE（寫明 4-DoF 或 SE(3) 對齊）與每幀耗時表格入基線。
- 時間偏移 +20 ms、外參旋轉 +2° 各一組，記錄 OpenVINS 撐不撐得住。

**實作筆記（2026-12-29）**
- OpenVINS 釘在 master `6948812`（2025-11-30），不是最新的 tag v2.7（2023-06）：v2.7 的 `ov_init` 用 Ceres 2.2 已拿掉的 `LocalParameterization`，編不過；`676042f`（2025-08）改成 `ceres::Manifold`。不用 ROS 建（`-DENABLE_ROS=OFF`，`ov_msckf/` 會連 `ov_core`、`ov_init` 一起編成 `libov_msckf_lib.so`），裝在 `third_party/opt/openvins`。為此 `setup_third_party.sh` 的 kind=cmake 多了 `subdir=`。系統套件多了 `libboost-filesystem-dev`（poyi 同意；同時裝的 `libboost-program-options-dev` 原本是給 VINS-Fusion 的，OpenVINS 用不到）。
- `vio/`：`openvins_euroc` 照 OpenVINS 自己的 `ros1_serial_msckf` 的順序餵資料：IMU 一筆一筆餵，雙目影像等到有一筆比它晚的 IMU（在 IMU 時鐘裡，扣掉線上估的時間偏移）才餵；訂閱與發布都關掉多執行緒。軌跡存 IMU 在世界中的位姿、時間用 OpenVINS 狀態自己的時間（IMU 時鐘），直接對 EuRoC 的 `state_groundtruth_estimate0`（也是 IMU）比。設定用 OpenVINS 附的 `config/euroc_mav`。
- 擾動：`tools/perturb_openvins_config.py` 寫一份設定副本：`--dt-s` 把每台相機的 `timeshift_cam_imu` 加上這個誤差（設定沒寫時當 0；不給 `--dt-s` 就不動它）；`--rot-deg` 把整組雙目繞 cam0 的中心、繞 IMU 的軸轉（預設 x 軸），cam0 位置不變、兩台相機的相對位姿不變；`--online-calib off` 關掉外參與時間偏移的線上估計。`scripts/run_openvins_euroc.sh` 批次、`tools/summarize_vio.py` 彙整。
- 對齊：ATE 一律 SE(3)（`eval_traj.py --align se3`），沒有做 4-DoF。

**驗收狀態（2026-12-29，雲端容器，詳見 `docs/baseline.md` step-15 段）**
- [x] ATE 與每幀耗時：SE(3) 對齊，5 次逐次相同（同一份資料、依序餵，結果是確定的）。`V1_01_easy` 0.065 m、`V2_03_difficult` 0.117 m；每幀（`feed_measurement_camera` 一次，不含讀圖）中位數 10.1、8.1 ms，平均 11.1、8.5 ms，最長 45、25 ms。
- [x] +20 ms、+2° 各一組：線上標定開著（OpenVINS 預設）時兩種都撐住，ATE V1_01 0.062、0.070 m，V2_03 0.112、0.105 m；序列結束時時間偏移只差 0.05～0.15 ms，外參旋轉和 Kalibr 的值差 0.18～0.52°（不擾動時也差 0.23～0.48°）。另做了關掉線上標定的對照：+20 ms 時 V1_01 0.177 m、V2_03 發散到 5.48 m（最大 12 m）；+2° 時 0.068、0.170 m。撐住靠的是線上標定。

### step-16：Gazebo 影像餵 ORB-SLAM3（匯流，不進飛控）

**目標**：同一套 SLAM 在模擬場景下的精度基線，下游是 Gazebo 真值。

**內容**
- [x] 重播 step-4 的 bag（離線）與即時兩種：step-4 的 bag 是 PX4 預設世界（整片灰色地面、灰色天空），ORB-SLAM3 一個關鍵幀都建不起來（實測，見實作備註），所以離線重播的是同一支腳本、同一條方形航線在**有紋理的世界**重新錄的 3 個 bag；即時是同一個世界邊飛邊跑
- [x] 依自建雙目機體寫 ORB-SLAM3 設定檔（內參、基線、IMU 雜訊、相機與 IMU 外參）：`sim/orbslam3/x500_stereo.yaml`，每個數字從模型檔推，內參對過 Gazebo 發的 camera_info；外參用真值把柱子的角點投影回影像對過
- [x] 用 step-3 的 recorder 在訂閱端記錄（`tools/odom_recorder.py`，即時模式多記 `/clock`）
- [x] 檢查 ros_gz 與 SLAM 節點的 QoS（G5）：bridge 發 RELIABLE／VOLATILE，節點與 bag 錄製都是 RELIABLE，相容；即時模式在飛完後把 `ros2 topic info -v` 存進每次的 `slam/qos.txt`
- [x] （實測排進來）有紋理的世界：`sim/worlds/learn_slam_arena.sdf`（PX4 `default.sdf` 換掉地面）＋`sim/models/learn_slam_arena`（地面、四面牆、8 根柱子、3 個方塊），紋理由 `tools/make_arena_textures.py` 產生、不進 git
- [x] （實測排進來）修 step-4 模型的 IMU 偏差參數（G10）：Gazebo 的 `dynamic_bias_stddev` 是隨機漫步本身的密度，step-4 誤當成穩態標準差、乘了 √(τ/2)，偏差漂移快 22 倍

**驗收標準**
- 方形航線 ATE 對 Gazebo 真值，5 次中位數記入基線，作為 §0 門檻的依據。
- 即時模式下訂閱端收到率與延遲分布記入基線。

**實作備註（2026-12-29）**
- step-4 的 bag 重播一次（`out/s16_replay_step4bag`）：雙目、雙目＋IMU 都是 0 個關鍵幀、沒有任何位姿；ORB-SLAM3 存空軌跡時當掉（exit 139）。這不是 §4 決策 2 的後備條件（「原因不在場景紋理」），原因就是紋理，所以換世界、不換 SLAM。
- 世界：方形航線在 ENU 的 x 0～20 m、y 0～20 m、高 5 m，PX4 保持起飛航向，前視雙目整趟都朝東（+x）。柱子在方形東邊 4～11 m：基線 0.12 m 時雙目深度只在幾公尺內準（ORB-SLAM3 的近點門檻 60 個基線＝7.2 m）。地面和四面牆各用一張紋理，8 根柱子和 3 個方塊共用 3 張（40 次都沒有迴環或地圖合併；重複紋理的影響沒單獨量），紋理是隨機灰階形狀、可重現（固定種子、sha256 列在 `textures.json`）。
- ORB-SLAM3 設定用 `Camera.type: "PinHole"` 加兩台相機與 `Stereo.T_c1_c2`，不用 `"Rectified"`：v1.0 印設定時會去讀第二台相機，`Rectified` 不建它，啟動就 segmentation fault。對這組理想相機，ORB-SLAM3 自己的校正是恆等，輸出就是左相機。
- 真值：`/model/x500_stereo_0/pose`（ENU，每 12 ms）是**模型座標**，不是 base_link：`x500` 合併引入的 `x500_base` 自己有 `<pose>0 0 .24</pose>`，base_link 在它上方 0.24 m。`tools/sim_truth.py` 照合併的 include 讀出這段，再換到 SLAM 回報的座標（雙目＝左相機光學座標、慣性＝`stereo_link` 上的 IMU），偏移都從模型檔讀，再內插到 Gazebo 的 4 ms 格點：每個影像時間戳都有一筆同時刻的真值，評估用 1 ms 的配對窗。第一版少了 0.24 m（自審抓到），槓桿臂在飛機傾斜時變成位置誤差，ATE 大了約 50%；全部重新評估。影像時間戳對真值：把估計平移 −4 ms 最小、0 ms 次之（差 1～5%），±8、±12 ms 都更差；評估用 0 ms。
- IMU：step-4 模型的 `dynamic_bias_stddev` 是 √(τ/2)·σ_rw（加速度計 0.067、陀螺 4.3e-4）。gz-sensors 8 的 `GaussianNoiseModel.cc` 每步加 N(0, σ_b²·τ/2·(1−e^{−2dt/τ})) ≈ N(0, σ_b²·dt)，σ_b 本身就是隨機漫步密度。實測加速度計偏差 30 秒漂了 0.4 m/s²，雙目＋IMU 的 ATE（0.29 m）比只用雙目（0.12 m）還差。改成 Kalibr 的值（3.0e-3、1.9393e-5）後，地面靜止時偏差在 0.01 m/s² 內。step-4 的 GPS 基線不受影響（PX4 用 x500 自己的 IMU）。
- 跳動：這條航線最快 10 m/s，相鄰兩幀最多差 0.53 m，step-3 的「一步 > 0.5 m 就是換座標系」會把每個快的幀都切開；`tools/eval_sim_slam.py` 改用 1.0 m。
- 即時模式先起 SLAM 節點與 recorder，再起模擬器：試跑時節點載完詞彙表（約 7 s）之前，bridge 已經發了 31 幀。
- 腳本：`scripts/run_sitl_gps_square.sh --world arena` 錄 bag、`--slam MODE` 即時跑；`scripts/run_ros2_sim_replay.sh` 離線重播；`tools/eval_sim_slam.py`、`tools/summarize_sim_slam.py` 評估與彙整（SE(3)，三種看法：訂閱端收到的全部、最後一個座標系段、ORB-SLAM3 存檔的 `f_traj.txt`）。

**驗收狀態（2026-12-29，雲端容器、沒有 GPU，軟體算圖，詳見 `docs/baseline.md` step-16 段）**
- [x] 方形航線 ATE 對 Gazebo 真值，5 次中位數記入基線：離線（3 個 bag × 每種模式 5 次）`f_traj.txt` 的 SE(3) ATE 中位數雙目 0.068 m（0.050～0.259）、雙目＋IMU 0.103 m（0.080～0.114），30 次全部追到底；即時（每種模式 5 次）雙目 0.067 m（0.058～0.100）、雙目＋IMU 0.096 m（0.088～0.162）。訂閱端即時收到的位姿在雙目＋IMU 會跳（IMU 初始化換座標系，G16），全部一起對齊時 ATE 中位數 3.8 m，最後一段 0.057 m。
- [x] 即時模式下訂閱端收到率與延遲分布記入基線：節點發的位姿 recorder 全收到（10 次都 100%）；節點收到的影像 97.4%～100%（少的都在起飛前）；位姿相對影像的延遲中位數牆鐘 100 ms（雙目＋IMU）、92 ms（雙目），模擬時間 96、90 ms（p95 都是 100 ms，其中約 49 ms 是影像到 ROS 之前 Gazebo 自己的，step-4）。即時倍率約 0.40。

### step-17：SLAM 位姿轉 NED/FRD 送進 EKF2，GPS 與外部視覺並存

**目標**：EKF2 真的在融合 SLAM 的位姿，而且量得到。

**內容**
- [x] 轉換節點：相機光學座標 → FLU/ENU → NED/FRD（G7），決定 `pose_frame` 用 NED 還是 FRD 並寫明理由（G15）；時間戳依 step-5 讀碼的結論填 `timestamp_sample`（G8）：`tools/slam_to_px4.py`，FRD（SLAM 世界沒有北）；`timestamp_sample`＝影像的 Gazebo 時間，`UXRCE_DDS_SYNCT 0`、`EKF2_EV_DELAY 0`
- [x] SLAM 重新定義世界座標時的跳動（G16，step-3 量到 IMU 初始化時跳 1～2 m）：轉換節點怎麼處理（丟掉初始化前的位姿、用 `reset_counter` 告訴 EKF2，或其他），讀 v1.17.0 EKF2 處理 reset 的程式碼後決定，對照 step-3 基線：用 `reset_counter`（節點的 `world_frame_epochs` 把世界編號寫進 frame_id）
- [x] 發布到 `/fmu/in/vehicle_visual_odometry`（決策 4），機體改用 step-4 的自建模型（不是 `x500_vision`，避免兩個來源，G13）
- [x] 先寫測試：已知位姿通過轉換節點後的 NED 值與四元數，從 px4_msgs 的欄位定義與 v1.17.0 GZBridge 的換算長，不從自己的實作長
- [x] 參數沿用 step-5 的 `px4_params_ev.sh`，GPS 先保持開啟：加 `--slam`（`scripts/px4_ev_slam.params` 蓋過 4 個值）

**驗收標準**
- `estimator_status_flags.cs_ev_pos` 為真，ulog 的外部視覺 innovation 統計記入基線。
- GPS 與外部視覺並存時，GPS、SLAM、Gazebo 真值三方對照記入基線（G12）。

**實作備註（2026-12-30）**
- 讀 v1.17.0 EKF2 後的決定（`ev_control.cpp`、`ev_pos_control.cpp`、`ev_yaw_control.cpp`、`estimator_interface.cpp`）：
  - `pose_frame` 用 FRD：SLAM 世界的航向是開機時相機看的方向（雙目）或 IMU 初始化時 ORB-SLAM3 選的（雙目＋IMU），和真北無關。FRD 時 EKF2 用姿態誤差濾波器（`q_ekf · q_ev⁻¹`，時間常數 10 s）把位置轉進自己的座標；說成 NED 會讓它直接用錯的航向。
  - GPS 開著時，EKF2 把視覺位置當「相對量」融合：另外估一個視覺位置偏差（`_ev_pos_b_est`），誤差下限是 `EKF2_GPS_P_NOISE`（0.5 m）。所以 GPS 好的時候，視覺的影響很小。
  - `reset_counter` 一變，EKF2 重設視覺位置偏差（GPS 開著）或把自己的位置重設到視覺（GPS 關掉，step-18 要注意），姿態誤差濾波器也重設；不會把跳動當成移動融合。所以 SLAM 節點加了 `world_frame_epochs`：每次 ORB-SLAM3 換世界座標（patch 0005 的計數），frame_id 的尾巴 `/n` 加 1，轉換節點就把 `reset_counter` 加 1。
  - 外部視覺的 yaw 不融合（`EKF2_EV_CTRL 3`，只有水平與垂直位置）：GPS 融合時 `ev_yaw_control.cpp` 不接受非 NED 的 yaw；速度節點沒有給。`velocity_frame` 一定要給一個 EKF2 認得的值，否則整筆被丟掉（`ev_control.cpp` 的 `default: return`）；這裡速度給 NaN、EKF2 自己略過。
  - 時間：`timestamp_sample`＝影像時間戳（Gazebo 時間）。lockstep 下 PX4 的時鐘就是 Gazebo 的（`GZBridge::clockCallback`），但 uXRCE-DDS 預設會減掉 agent 牆鐘的偏移（`msg.h.em`），即時倍率 0.4 時這個偏移一直在變，所以 `UXRCE_DDS_SYNCT 0`。EKF2 的延遲視窗預設 200 ms（`EKF2_DELAY_MAX`），SLAM 的 96 ms 在裡面，`EKF2_EV_DELAY 0`。
- 換算：`T_E_F = T_W_E⁻¹ · T_W_S · T_B_S⁻¹ · T_B_F`，T_B_S 從模型檔讀（`tools/sim_truth.py`，和真值同一份）。雙目的 E 是第一幀時的機體 FRD，雙目＋IMU 的 E 是 ORB-SLAM3 的世界把 y、z 反向。測試的期望值從 GZBridge 的 `odometryCallback`／`rotateQuaternion` 抄來，只允許差一個固定的航向（FRD 的定義）。
- 雙目＋IMU 在 IMU 初始化之前的那段（每次約 2 s、45 筆），ORB-SLAM3 的世界是第一台相機的座標，E 的 z 不朝下（橫倒 90°），嚴格說不符合 FRD 的定義；EKF2 用的是整個姿態誤差（含傾斜），位置照樣轉得對，之後的換世界也有 `reset_counter`。沒有丟掉這段。
- 新的工具：`tools/slam_to_px4.py`、`tools/sitl_slam_ev_report.py`；`scripts/run_sitl_gps_square.sh --ev [--ev-ctrl N]`；`scripts/px4_ev_slam.params`、`px4_params_ev.sh --slam`；`read_back` 移到 `sitl_common.sh`。
- 真值改用 base_link：ULog 的 `vehicle_local_position_groundtruth` 是 GZBridge 抄的模型座標（step-16），用 `vehicle_attitude_groundtruth` 加上模型檔的 0.24 m 移到 base_link（EKF、GPS 天線、轉換節點都是 base_link）。所以這裡的 EKF 水平誤差不能直接和 step-4、step-5 的數字比；同一批條件下不融合的對照組才是比較基準。

**驗收狀態（2026-12-30，雲端容器、沒有 GPU，詳見 `docs/baseline.md` step-17 段）**
- [x] `cs_ev_pos` 為真、innovation 統計記入基線：融合的 10 次（雙目＋IMU 5 次、雙目 5 次）在離地到開始降落之間 `cs_ev_pos` 都是 100% 為真。外部視覺位置 innovation 中位數雙目＋IMU 0.037 m（每次 0.027～0.072）、雙目 0.278 m（0.222～0.289）；fused 98.4%、100%。雙目＋IMU 的最大 innovation 5.3 m（0.98～26 m）全都落在 `reset_counter` 變的那一筆（偏差重設前算的，沒有被融合）；拿掉這幾筆後最大 0.15 m。
- [x] GPS、SLAM、真值三方對照記入基線（水平誤差中位數，對 base_link 真值，每種 5 次）：GPS 定位 0.030～0.034 m（Gazebo 的 GPS 幾乎沒有雜訊）；SLAM（每個世界段各自 SE(3) 對齊）雙目＋IMU 0.077 m、雙目 0.089 m；EKF 估計：不融合 0.042 m、融合雙目＋IMU 0.055 m、融合雙目 0.302 m。融合雙目變差的原因：EKF 起飛前的航向誤差約 6°（三組都一樣），視覺一開始就送，EKF2 的姿態誤差濾波器把這 6° 記下來；之後 EKF 的航向在飛行中修正了，濾波器卻跟得很慢，用來轉視覺位置的航向一直錯 4.7°（中位數），在 20 m 的方形上就是幾十公分。雙目＋IMU 每次在飛行中換 5～6 次世界、濾波器跟著重設，最後一次重設時 EKF 的航向已經修好，只錯 0.19°。

### step-18：關 GPS，只靠 SLAM 定點 60 秒（最終鏈路）

**目標**：§0 的最終鏈路。

**驗收標準**
- `scripts/run_sitl_slam_ev_hold.sh` 自動完成起飛、關 GPS（用 step-5 驗證過的方式）、Position 模式定點 60 秒、降落，連續 5 次。
- 水平漂移相對 Gazebo 真值的中位數與最大值記入基線，並與 step-5 的完美視覺上限並列；與 §0 暫定門檻（0.5 m）比較，若基線顯示門檻不合理，在決策記錄寫明並改門檻。

**實作備註（2026-12-30）**
- 讀 v1.17.0 `ev_pos_control.cpp`：GPS 開著時視覺走偏差估計器（相對量）；`EKF2_GPS_CTRL 0` 之後 `cs_gnss_pos` 變假，偏差估計器跟著停，這一筆算成重設，EKF2 把水平位置直接重設到視覺（`resetHorizontalPositionTo`）。之後每次 `reset_counter` 變也一樣是直接重設位置；Position 模式的設定點跟著 EKF 的重設平移，機體不會被拉過去。高度參考從 GPS 改用氣壓計，航向由磁力計維持（`cs_baro_hgt`、`cs_mag_3d` 10 次都 100%）。
- 做法：GPS 和 SLAM 一起起飛（step-17 的融合）、Position 模式定點 30 s 後 `param set EKF2_GPS_CTRL 0`（step-5 驗證過的飛行中關法），再定點 60 s、降落。量的是關 GPS 之後的 60 s：base_link 真值離關 GPS 那一點的水平距離。`scripts/run_sitl_slam_ev_hold.sh` 是 `run_sitl_gps_square.sh --world arena --slam MODE --ev --hold 90 --gps-off-at 30` 的包裝（`--hold`、`--gps-off-at` 是這一步加的，飛行節點換成 step-5 的 `tools/px4_hold_flight.py`）；評估 `tools/sitl_slam_hold_report.py`。
- 試飛時發現：純懸停時 ORB-SLAM3 雙目＋IMU 的 IMU 初始化一直做不起來（`Not enough motion for initializing`、`bad imu flag`），每 2.5～5 s 重設一次地圖，60 s 裡換 19～25 次世界。所以腳本預設用雙目，兩種模式都各跑 5 次。決策 2 的「整合用雙目＋IMU」沒有改：方形航線（step-16、17）時它初始化得起來；只是「起飛後直接懸停」給不了它需要的運動。

**驗收狀態（2026-12-30，雲端容器、沒有 GPU，詳見 `docs/baseline.md` step-18 段）**
- [x] 自動完成起飛、關 GPS、Position 模式定點 60 秒、降落，連續 5 次：雙目 5/5（`out/s18_st`），雙目＋IMU 也 5/5（`out/s18_si`）；10 次都沒有離開 Position 模式，`cs_ev_pos` 100%，GPS 旗標在指令後 0.02～0.23 s 內變假，結束時沒有殘留程序。
- [x] 水平漂移中位數與最大值記入基線、與 step-5 並列、和 0.5 m 比較：雙目每次的中位數 0.8～3.2 cm、最大 1.9～5.3 cm；雙目＋IMU 中位數 2.6～8.2 cm、最大 10.3～13.5 cm（地圖一直重設）。step-5 的完美視覺：開機就關 GPS 最大 3.6～4.5 mm，飛行中關 GPS 12.4 mm。關 GPS 之前（GPS＋SLAM）的 30 s 最大 5.5～9.7 cm。全部在 0.5 m 以下，最大 0.135 m。
- 門檻維持 0.5 m（決策記錄如下）。

### step-19：故障注入特性化

**目標**：特性化三種最常見的整合失敗（基線 PR，不修）。

**內容**
- [x] 時間戳偏移 +100 ms、相機外參旋轉 +2°、影像中斷 3 秒：`tools/slam_to_px4.py` 的 `--fault-dt-ms`、`--fault-rot-deg`（繞機體 y 軸，相機中心不動）、`--fault-drop AT:DUR`，經 `run_sitl_gps_square.sh --ev-fault`／`run_sitl_slam_ev_hold.sh --fault`；在 step-18 的最終鏈路（雙目、關 GPS 定點 60 s）上每種 3 次

**驗收標準**
- 每種故障下 EKF2 的反應（innovation、拒收、旗標變化、重設）與真值漂移記入基線。
- 發現要修的項目排成後續 step（行為 PR）。

**實作備註（2026-12-30）**
- 讀 v1.17.0：EKF2 不拒收「未來」的視覺時間戳（`setExtVisionData` 只按時間排進緩衝），但 uXRCE-DDS 收訊息時就把 `timestamp_sample` 截成不晚於收到的時刻（`msg.h.em` 的 `math::min(..., hrt_absolute_time())`）。視覺斷超過 2 × `EV_MAX_INTERVAL`（0.4 s），`ev_control.cpp` 停掉所有視覺融合（`vision data stopped`）；純慣性推算超過 `EKF2_NOAID_TOUT`（預設 5 s）才判水平位置無效（`ekf_helper.cpp`）；恢復時沒有 GPS，`startEvPosFusion` 把位置重設到視覺。
- 中斷放在影像時間 80 s（關 GPS 後約 30 s）。對照用 step-18 的無故障批次 `out/s18_st`。

**驗收狀態（2026-12-30，雲端容器、沒有 GPU，詳見 `docs/baseline.md` step-19 段）**
- [x] 每種故障的反應與真值漂移記入基線（各 3/3 成功，都沒有離開 Position 模式）：
  - 時間戳 +100 ms：PX4 端延遲中位數從 96 ms 變成 0 ms（被截成收到的時刻，實際只偏 96 ms）；innovation、拒收（0%）、旗標都和無故障一樣；最大漂移 3.5～5.2 cm（無故障 1.9～5.3 cm）。
  - 外參 +2°：innovation 中位數 2.8～3.4 mm、拒收 0%、沒有重設；最大漂移 1.7～3.2 cm。懸停時固定的外參誤差被 EKF2 的姿態誤差濾波器吸收。
  - 影像中斷 3 s：0.55 s 後 `cs_ev_pos` 變假、純慣性推算約 2.7 s，位置一直有效（`xy_valid` 沒有變假），恢復後 0.2 s 重設到視覺（跳 0.4～2.6 cm）；中斷中機體漂 0.8～2.0 cm，最大漂移 3.3～6.3 cm。
- [x] 要修的項目排成 step-21（下面）。懸停時看不出時間戳與外參的影響，移動中重量也排在那裡。

### step-20（選修）：換引擎接進同一鏈路

**目標**：把線 A 的自製 VIO 或 step-15 的 OpenVINS 接進 step-18 的鏈路，對照基線。

**內容**
- [x] 選 step-15 的 OpenVINS（雙目＋IMU；線 A 的 VO 沒有 IMU、也沒有即時節點）：SLAM 節點本來就把引擎藏在 `Engine` 介面後面，加 `ros2/learn_slam_orbslam3/src/openvins_engine.cpp`，建成另一個執行檔 `openvins_node`（同一個 `node.cpp`、同樣的話題、同樣的輸出），`scripts/build_ros2_pkgs.sh` 在有 `third_party/opt/openvins` 時一起建
- [x] 模擬機體的 OpenVINS 設定 `sim/openvins/x500_stereo/`（內外參、IMU 雜訊照模型檔與 step-16 的 ORB-SLAM3 設定，關線上標定）
- [x] step-18 的腳本原樣，只用它本來就有的 `SLAM_NODE` 換節點：`SLAM_NODE=build/ros2/learn_slam_orbslam3/openvins_node scripts/run_sitl_slam_ev_hold.sh --slam stereo_inertial --out out/s20_ov`

**驗收標準**
- 只改 SLAM 節點，step-18 腳本原樣重跑 5 次；差異可歸因到引擎。

**實作備註（2026-12-30）**
- OpenVINS 輸出的是 IMU 在它的世界（重力對齊、z 朝上、航向是初始化時的）的位姿，和 ORB-SLAM3 雙目＋IMU 一樣（`T_w_b`、子座標 `imu0`），所以 `tools/slam_to_px4.py` 用 `stereo_inertial` 的換法、不用改；OpenVINS 沒有迴環也不換世界，`map_changed` 一直是假。話題名 `/learn_slam/orbslam3/odom` 和 frame_id `orbslam3_world` 照舊（只換節點，不改腳本）。只收 `stereo_inertial`，其他模式啟動就拒絕。
- 每一幀照 step-15 的 `openvins_euroc`：先餵這一幀的 IMU 視窗，再餵雙目；單執行緒訂閱。
- OpenVINS 的靜態初始化等「晃一下」：1 s 內加速度計的樣本標準差超過 `init_imu_thresh`。EuRoC 的 1.5 是手持的值；這台機體站著 0.05 m/s²、PX4 起飛時 0.68～0.85，1.5 要等到方形航線的第一個轉角才觸發（離地後 5.0 s），純懸停永遠不會。改成 0.5，離地後 0.3～0.4 s 就初始化（`tests/test_openvins_sim_config.py` 照 step-16 的 bag 檢查範圍）。

**驗收狀態（2026-12-30，雲端容器、沒有 GPU，詳見 `docs/baseline.md` step-20 段）**
- [x] 只改 SLAM 節點、step-18 腳本原樣 5 次：5/5 成功，都沒有離開 Position 模式；關 GPS 後 60 s 水平漂移中位數 1.0～2.1 cm、最大 2.0～4.4 cm（ORB-SLAM3 雙目 1.9～5.3 cm、雙目＋IMU 10.3～13.5 cm）。
- [x] 差異歸因到引擎（腳本、轉換節點、PX4 參數都相同）：
  - 換世界：整趟 0 次；ORB-SLAM3 雙目＋IMU 整趟 36～43 次、關 GPS 後 60 s 內 19～25 次（懸停時 IMU 初始化一直失敗、重設地圖，step-18），這是它漂移大的原因。OpenVINS 的濾波器只初始化一次、之後不換世界。
  - 延遲：PX4 端中位數 72 ms（68～72），ORB-SLAM3 雙目 96 ms；每幀處理 12～14 ms，ORB-SLAM3 34～41 ms。
  - 起飛前沒有位姿（每次約 6 s、112～128 幀）：OpenVINS 等起飛的加速度才初始化，視覺在離地後 0.3～0.4 s 才開始送（ORB-SLAM3 雙目在地上就送）；這對 step-17 的航向誤差有沒有影響沒量。
  - innovation 中位數 1.5 mm（ORB-SLAM3 雙目 3.2 mm）。
  - 降落與著地：下降時 OpenVINS 的位置誤差長到 2.5～6.3 cm（ORB-SLAM3 雙目 1.1～3.4 cm），著地那一刻再跳一次，到 4～21 cm 後停住（ORB-SLAM3 雙目著地後 0.3～4.0 cm）；試飛那一次著地時 26 cm、之後 4 s 內往下發散到 2.4 m。定點段不受影響；原因沒查（推測是著地的衝擊或相機離地太近）。

### step-21：修整合行為（step-17～20 的發現）

**目標**：把 step-17～20 量到、但當時只記錄不修的整合問題修掉，每一項修完都重跑 step-18 的批次對照基線（行為 PR）。

**內容**（依影響排序；每項先寫會紅的測試或先量出現狀）
- [x] 時間戳偏移的防呆：PX4 會把晚於收到時刻的 `timestamp_sample` 截掉（step-19），偏移比延遲大時從 PX4 端看不出來。轉換節點或報告要在「PX4 端延遲 ≤ 0」時警告
- [x] 影像中斷的極限：3 s 撐得住（step-19），`EKF2_NOAID_TOUT` 5 s 之後位置無效、會離開 Position 模式（step-5 的反例約 4 s）。量出極限，決定中斷時的保護動作
- [x] 移動中的故障：時間戳 +100 ms、外參 +2° 在懸停時被吸收（step-19），在關 GPS 後的移動（例如小方形）中重量
- [x] 視覺在 EKF 航向收斂前就開始送（step-17：EKF2 記住約 6° 的航向誤差，雙目融合後 EKF 誤差 0.30 m）：等航向收斂再送，或之後送一次 `reset_counter`
- [x] 雙目＋IMU 在純懸停時 IMU 初始化不了、每幾秒重設地圖（step-18）：關 GPS 前先飛一段讓它初始化
- [x] OpenVINS 沒有「跟丟」的狀態（step-20）：初始化之後每一幀都送，著地時誤差跳到 4～21 cm、有一次發散到 2.4 m 也照送。節點要有健康檢查（例如位置共變異數、追蹤到的特徵數、速度上限），不健康時不送

**驗收標準**
- 每一項修完，對應的現象在基線上不再出現（或有寫明理由的新數字），step-18 的批次重跑 5 次仍然全部在 0.5 m 以下。

**實作備註（2026-12-30）**
- 時間戳：`tools/sitl_slam_hold_report.py` 算每一次 PX4 端延遲 ≤ 0 的比例（`latency_stats`），超過 10% 就印 WARNING、摘要多一欄 `vision_latency_capped_runs`。放在報告不放轉換節點：轉換節點看不到 PX4 收到的時刻。
- 影像中斷：不加新的保護動作。PX4 自己在位置無效時從 Position 退到 Altitude（`failsafe.cpp` 的 `checkModeFallback`，寫死、沒有參數），定點任務（`tools/px4_hold_mission.py`）看到離開 Position 就下降落地，視覺回來後轉成 AUTO_LAND。極限量在 4～4.6 s 之間。
- 移動：定點任務加 `--move AT:DUR:PITCH:ROLL` 與 `--square AT:LEG:STICK`（Position 模式下推桿：前、右、後、左），`run_sitl_gps_square.sh --hold-square`、`run_sitl_slam_ev_hold.sh --square` 往下傳（方形不能重疊，啟動前就檢查）。關 GPS 後有推桿動作的飛行不算定點，報告的判定寫「moved after the GPS cut」。
- 航向：`tools/slam_to_px4.py` 訂閱 `/fmu/out/vehicle_attitude` 與 `/fmu/out/estimator_status_flags`，記下 EKF2 開始融合 EV 時的「EKF 姿態 × 視覺姿態⁻¹」航向差（EKF2 自己也在那時記住它），之後只要這個差穩定（2 s 內變化 ≤ 1°）而且和記住的值差超過 `--heading-sync-deg`，就送一次 `reset_counter`（`resets` 記 `reason: heading`），讓 EKF2 重新記住；兩次之間至少 3 s。EKF 姿態取送出的 `timestamp_sample` 那一刻（30 ms 內最近的一筆；沒有時間故障時就是影像時刻）。`run_sitl_gps_square.sh --ev-heading-sync DEG` 預設 2°，0 是 step-17～20 的行為。`tools/sitl_slam_ev_report.py` 多報最後一段的航向誤差（`ev_heading_deg_last`）。
- 雙目＋IMU：用 `--square 2:3:0.3`（關 GPS 前先飛小方形）試，關 GPS 後不再換世界，但懸停約 50 s 後 ORB-SLAM3 開始漂。預設維持雙目，懸停要雙目＋IMU 就用 OpenVINS（step-20）。
- OpenVINS 健康檢查：`ros2/learn_slam_orbslam3/include/learn_slam_orbslam3/feature_health.hpp`（只有標頭，`tests/test_feature_health.py` 用 c++ 直接編測試，不用 ROS）。MSCKF＋SLAM 特徵少於 12 個、而且 IMU 靜止（這一幀 IMU 時刻之前 1 s 內加速度計樣本標準差 < 0.3 m/s²，`AccelWindow`）持續 1 s，就回 LOST、不送；特徵恢復 1 s 後再送，送的第一幀標 `map_changed`（轉換節點因此加 `reset_counter`）。`openvins_health.csv` 記每幀的特徵數、位置標準差、速度、健康與否。只看特徵數會在 10 m/s 的轉角誤判（3～8 個特徵 1.2 s，誤差只有 8～15 cm），所以加了靜止條件；懸停也算靜止。

**驗收狀態（2026-12-30，雲端容器、沒有 GPU，詳見 `docs/baseline.md` step-21 段）**
- [x] 時間戳：step-19 的 +100 ms 三次延遲 ≤ 0 的比例 94%、85%、97%，都印出警告；step-18 雙目、step-19 外參與中斷、step-20 OpenVINS 都是 0%。移動中的 +100 ms 也被抓到。
- [x] 影像中斷：4 s 撐住（0.56 s 停融合、恢復 0.20 s，中斷期間漂 2.4 cm、最大 3.7 cm）；5、6、8 s 都在最後一筆視覺後 4.56 s 水平位置無效、4.57～4.62 s 退到 Altitude 模式，任務 0.04 s 後下降，視覺回來 0.7 s 後轉 AUTO_LAND 落地。極限 4～4.6 s，保護動作用 PX4 本來的退回加任務落地。
- [x] 移動中的故障（關 GPS 10 s 後飛約 1.4 m 的小方形，各 3 次，最後的程式）：沒有故障時回原點差 3.3 cm（1.5～7.3），時間戳 +100 ms 9.3 cm（6.8～15.2），看得出來（第一輪 5.4 對 10.5 cm 也一樣），報告 3/3 警告；外參 +2° 6.1 cm（2.1～6.2），和沒有故障同一個範圍，在 1.4 m 的方形上看不出來。EKF 以為的移動之差最大 16～17 cm（約位移的 9%），沒有故障也一樣：懸停時 EKF 航向錯約 5°（下一項只在有加速時收斂）。有寫明理由的新數字：外參 +2° 要更大的移動才看得出來，沒有再加大。
- [x] 航向：step-17 的雙目融合批次（GPS 開著）EKF 水平誤差中位數 0.302 m（0.250～0.311）→ 0.044 m（0.032～0.073），和不融合的 0.042 m、融合雙目＋IMU 的 0.055 m 同一個量級；最後一段視覺的航向誤差 4.7° → 0.37°（−0.08～0.51）。5 次各同步 1～2 次，大的一次在 GPS 方形航線開始加速後（EKF 航向從約 6° 錯收斂到 0），一次在起飛前（EKF 對準磁北，航向從 0 跳到 96°）。
- [x] 雙目＋IMU：關 GPS 前飛小方形 2 次，關 GPS 後 60 s 內換世界 0 次（step-18 19～25 次），但懸停約 50 s 後漂到最大 0.36 m、12.0 m。有寫明理由的新數字：預設維持雙目。
- [x] OpenVINS 健康檢查（step-18 腳本各 5 次）：門檻 10 時 5/5 定點，著地後 3 次發散，擋下 2 次，1 次特徵卡在 10～11 個沒擋到、漂到 3.5 m；改 12 後 5/5 定點（最大漂移 2.7～4.2 cm），著地後發散 1 次，1.41 s 後擋下、之後不再送。有寫明理由的新數字：擋下之前（著地後 1.4～2.1 s，要等著地的衝擊離開 1 s 的靜止視窗再持續 1 s）已經送出 0.5～1.2 m 的誤差；要更早擋得在著地的那一刻看出速度不對，但等速下降也是「靜止、速度 0.7 m/s」，同一條規則會在空中誤判，沒做。定點與降落中都沒有觸發過。
- [x] step-18 的批次（雙目、預設參數，現在包含航向同步）重跑 5 次（`out/s21_final_st2`）：5/5，都沒有離開 Position 模式，關 GPS 後 60 s 漂移最大 2.7～4.3 cm（step-18 1.9～5.3 cm），全部在 0.5 m 以下。第一批有 2 次起飛前失敗，是同時跑的測試佔了 PX4，整批重飛。

### step-22：實機選型定案：飛控、機上電腦、相機、量測參考（基線 PR，不飛）

**目標**：把 §1 的 D4～D6 定下來，每一項規格都附查證來源，買之前先知道「買了能不能接上 step-18 的鏈路」。

**內容**
- [x] 飛控（D4）：讀 PX4 v1.17.0（`d6f12ad`）的 `boards/`，確認現有飛控有沒有對應的 target。2027-01-02 讀過一次：`boards/` 沒有 AeroEggTech 的 target；H743 的 target 有 `matek/h743`、`micoair/h743`、`holybro/kakuteh7`、`px4/fmu-v6c` 等。poyi 2027-01-02 決定換 **Pixhawk 6C**（`px4_fmu-v6c`）：有 `uxrce_dds_client` 與 EKF2，uXRCE-DDS 用 TELEM2，沒有 Ethernet（§4 決策 7）。
- [ ] Pixhawk 6C 裝上 S500：重量、安裝孔位、供電。電源模組要配 6C：v1.17.0 的預設是 `BAT1_V_DIV` 18.1、`BAT1_A_PER_V` 36.367515152（`boards/px4/fmu-v6c/init/rc.board_defaults`），沿用舊的電源模組要重新校正電壓與電流，不然 step-27 的低電量保護會用錯的數字。
- [ ] 機上電腦（D4 一併定）：Orin Nano 這一級。查證它能跑的 OS 版本（JetPack 對應的 Ubuntu 版本）和 ROS 2 Jazzy 能不能原生跑；不行時寫明後備（容器，或 Humble，注意 Humble 2027-05-31 EOL，§2.2）。
- [ ] 相機（D5）：不綁型號，列出必要條件，逐一對候選的規格頁核對：
  - 雙目**全域快門**（捲簾快門在移動時的誤差 ORB-SLAM3／OpenVINS 都不建模，G10）
  - **IMU 與影像用同一個時鐘打時間戳**（最好有硬體觸發或逐幀同步；至少要能由驅動取得裝置時間，並換到機上電腦的時間）
  - 驅動能在機上電腦的 OS 與 ROS 2 版本上跑，輸出原始左右影像（不是只有深度）與原始 IMU
  - 若有紅外線投射器要能關（否則雙目特徵會跟著光斑走）
  - 介面、重量、電源在機體的預算內
  - 候選（2027-01 時點，未驗證）：RealSense D435i（ORB-SLAM3 `4452a3c4` 附 `Examples/Stereo-Inertial/stereo_inertial_realsense_D435i.cc` 與設定檔，2027-01-02 讀過）、OAK-D Pro W（廣角，要自己寫魚眼設定）、ZED X Mini（GMSL2，要擷取卡）。ZED 2i 是捲簾快門，不列入。
- [ ] 量測參考（D6）：室外 RTK GPS（要有 fix 解的精度規格）或室內地面記號＋量尺，先決定在哪裡飛（§5 規則 13）。
- [ ] 重量與電力預算：機體＋飛控＋機上電腦＋相機＋電池的總重、推重比、滯空時間估算，寫進 `docs/baseline.md`。

**驗收標準**
- §1 的 D4、D5、D6 改成「已定」，§4 加對應的決策紀錄（選了什麼、為什麼、後備、觸發條件），每條規格宣稱都附來源連結或實測。
- 相機的兩個必要條件（全域快門、IMU 同時鐘）對選定型號逐條寫出出處；沒有出處的寫「未查證」，並在 step-25 用實測補上。
- 選定的飛控在 v1.17.0 `boards/` 有 target，或寫明移植計畫與成本（由 poyi 決定）。已過：Pixhawk 6C，target `px4_fmu-v6c`（決策 7）。

### step-23：機上電腦重建鏈路，離線量每幀時間（基線 PR，不飛）

**目標**：在機上電腦上重建 step-2、3、15、20 的東西，確認精度和容器一樣、量出每幀時間，知道 20 Hz 跟不跟得上。

**內容**
- [ ] `scripts/setup_third_party.sh`、`scripts/build_ros2_pkgs.sh`、`scripts/build_px4_msgs.sh` 與 Micro-XRCE-DDS Agent 在機上電腦（aarch64）上能完整重建（step-24 要用）；架構相關的修補進 `patches/` 或腳本本體（§5 規則 9）。
- [ ] 重播 EuRoC `MH_01`、`V1_02`（ORB-SLAM3 雙目、雙目＋IMU）與 step-16 的 Gazebo bag（ORB-SLAM3、`openvins_node`），各 5 次。
- [ ] 每幀處理時間（中位數、p95、最大）、CPU、記憶體、溫度與功耗模式一起記；容器上是 ORB-SLAM3 雙目 34～41 ms、OpenVINS 12～14 ms（step-20）。

**驗收標準**
- ATE 與容器基線一致（§5 規則 6 的容差：5 次中位數落在基線最小～最大之間，或和基線中位數差 ≤ 1 cm）；不一致就查原因（例如浮點、執行緒數），寫進基線。
- 每幀處理時間記入基線，並判定：p95 小於相機週期（20 Hz 為 50 ms）才算跟得上；跟不上就寫明要降解析度、降幀率或改用 OpenVINS，以及對 step-18 鏈路的影響（延遲、EKF2 的 `EKF2_DELAY_MAX` 200 ms 視窗）。

### step-24：飛控刷 PX4 v1.17.0，uXRCE-DDS 接機上電腦（桌上，不飛）

**目標**：在真實硬體上重走 step-5 的飛控一半：機上電腦送的 `vehicle_visual_odometry` 進了 EKF2，時間戳對。

**內容**
- [ ] Pixhawk 6C 刷 v1.17.0（`make px4_fmu-v6c_default`）。`third_party/src/px4` 套了 `patches/px4/` 的本地修改（現在只有 SITL 的 airframe 4090，不影響 6C），所以韌體的版本字串會是 `d6f12ad` 加 dirty：在 ULog 的版本資訊記下 commit 與套用的 patch 清單，或改用乾淨的 `d6f12ad` checkout 建，兩者擇一寫進基線。設機架、校正感測器（加速度計、陀螺、磁力計、遙控器）；參數檔入庫（`scripts/` 或 `config/`），和 SITL 的 `scripts/px4_ev_slam.params` 對照差異。
- [ ] uXRCE-DDS 經 UART 連機上電腦：6C 的 TELEM2（`/dev/ttyS3`，`UXRCE_DDS_CFG` 102，MAVLink 預設不占它）接機上電腦的 UART（或 USB 轉 UART），鮑率（`SER_TEL2_BAUD`）、agent 啟動腳本入庫；腳本照 §5 規則 8 自我終結。
- [ ] 時間：SITL 用 `UXRCE_DDS_SYNCT 0`（step-17：PX4 的時鐘就是 Gazebo 的），實機兩台電腦的時鐘不同，要開時間同步（`UXRCE_DDS_SYNCT 1`），並讀 v1.17.0 的同步程式碼確認 `timestamp_sample` 要填機上電腦的哪個時間（G8）。
- [ ] 桌上測試：拆槳，機上電腦送位姿（`timestamp_sample` 填量測那一刻，不是送出那一刻），在 ULog 看 `vehicle_visual_odometry`、`estimator_status_flags`、延遲（`timestamp − timestamp_sample`）。
- [ ] 實機用的 ULog 報告：`tools/sitl_slam_hold_report.py` 要 Gazebo 真值與 `flight.json`，讀不了實機的 ULog。寫一個不需要真值的報告（例如 `tools/hw_ulog_report.py`：收到筆數、延遲統計沿用 step-21 的 `latency_stats`、`estimator_status_flags`、innovation），先寫會紅的測試；step-27～30 沿用並加上 step-26 的參考。

**驗收標準**
- 量下游（§5 規則 4）：送出的筆數與 ULog 裡收到的筆數對得上（遺失率記入基線）；`cs_ev_pos` 在桌上變真。
- PX4 端延遲的中位數與範圍記入基線（用上面的實機報告算）；延遲 ≤ 0 的比例低於 step-21 的警告門檻 10%，而且中位數大於 0（不然表示時間同步或 `timestamp_sample` 填錯）。時間同步本身的誤差記入基線，用來解讀少數 ≤ 0 的樣本。
- 參數檔與連線腳本入庫，新飛控照 repo 能重設到同一組參數。

### step-25：相機驅動、時間戳驗證與 Kalibr 標定（基線 PR，不飛）

**目標**：補上 step-9 只標了 cam0 的缺口：雙目內外參、相機對 IMU 的外參與時間偏移、IMU 雜訊，全部實測，寫進 ORB-SLAM3 與 OpenVINS 的設定。

**內容**
- [ ] 相機的 ROS 2 驅動：左右原始影像與 IMU，時間戳換到機上電腦時間；投射器關掉；在訂閱端量頻率與時間戳間隔（step-3 的方法）。
- [ ] 時間戳驗證：IMU 與影像是不是同一個時鐘，用實測確認（例如快速晃動時 Kalibr 估出的相機-IMU 時間偏移，以及多次之間的散佈）。
- [ ] IMU 雜訊：靜置數小時的資料做 Allan variance，得到陀螺、加速度計的雜訊密度與隨機漫步（step-16 的模擬是照規格設的）。
- [ ] Kalibr：印 AprilGrid，做雙目內外參（`kalibr_calibrate_cameras`）與相機-IMU（`kalibr_calibrate_imu_camera`）。Kalibr 的安裝方式（官方以 ROS 1 為主，是否用 Docker）在這一步查證，要裝東西先問 poyi。
- [ ] 把結果寫進 ORB-SLAM3 與 OpenVINS 的設定檔，手持錄一段 bag 重播，確認兩個引擎都能初始化、追蹤。

**驗收標準**
- 標定重複 3 次（重新錄資料），內參、雙目外參、相機-IMU 外參與時間偏移的散佈記入基線；暫定門檻：重投影誤差 RMS < 1 px、三次之間外參平移差 < 1 cm、旋轉差 < 0.5°、時間偏移差 < 2 ms。量完若不合理，照 §3.2 寫明理由改門檻。
- 相機-IMU 時間偏移的量值寫進基線；若 > 5 ms 或三次之間不穩，回頭檢查 step-22 的「同一時鐘」條件。
- 兩個引擎用新設定重播手持 bag 都初始化成功、全程不丟失（丟失幀數記入基線）。

### step-26：沒有真值時怎麼量誤差（基線 PR，不飛）

**目標**：模擬有 Gazebo 真值，實機沒有。先把量法本身的誤差量出來，之後每個實機數字都知道可信到幾公分。

**內容**
- [ ] 參考一（室外）：RTK GPS。靜置 60 s 以上、fix 解的水平散佈；天線相對 base_link 的位置入庫（像 step-16 的 `tools/sim_truth.py` 一樣）。
- [ ] 參考二（室內或沒有 RTK）：地面記號＋量尺。同一個記號重複放置 10 次的散佈；已知距離的兩個記號之間的量測誤差。
- [ ] 手持或推車帶著機體（槳拆下）沿固定路線走、回到起點記號，ORB-SLAM3 與 OpenVINS 即時跑，各 5 次；回原點誤差、兩記號間距離的誤差。
- [ ] 評估腳本：沿用 `tools/` 的格式，參考換成 RTK 軌跡（對齊方式寫明）或地面記號的離散點。

**驗收標準**
- 兩種參考的量法誤差（散佈）各自記入基線；之後實機的漂移數字都要比量法誤差大才算量得出來，否則寫「在量法誤差內」。
- SLAM 回原點誤差與距離誤差的中位數、最大值（各 5 次）記入基線，並和 step-16 的模擬數字並列。

### step-27：安全設定、拆槳手持測試與繫繩低空懸停

**目標**：飛之前，確認停得下來、失去視覺時的行為和模擬一樣。

**內容**
- [ ] kill switch 設在遙控器上、每次上電先測；失控保護（遙控訊號遺失、數傳遺失、電池低電量、geofence）參數入庫並寫明理由。
- [ ] 場地：防護網、繫繩或合法的戶外空域，照 §5 規則 13。
- [ ] 拆槳：機上鏈路全開（相機 → SLAM → 轉換節點 → EKF2），手拿機體走動，EKF 的位置跟著 SLAM；遮住鏡頭 3 s、4 s（對照 step-19、21 的模擬：撐得住），再遮 5 s（模擬在 4.6 s 退到 Altitude），看 PX4 停融合、恢復與退回。
- [ ] 裝槳、繫繩，離地 0.5 m 以內懸停，GPS 開著，SLAM 只送不關 GPS。

**驗收標準**
- kill switch：每次測試前切一次，在 ULog 量從切開關到馬達輸出歸零的時間（`actuator_armed.kill` 變真、`actuator_outputs` 歸零），記入基線。PX4 的 kill switch 不是馬上解除武裝：`COM_KILL_DISARM`（v1.17.0 預設 5 s）之後才解除，這一段另外驗。
- 拆槳手持：`cs_ev_pos` 融合率、innovation、test ratio 記入基線；遮鏡頭 3 s、4 s 時 EKF2 停融合、恢復的時間和 step-19、21 的模擬數字並列；5 s 時有沒有退回、在第幾秒，和 step-21 的 4.56 s 並列；行為不同就寫明原因。
- 繫繩懸停 3 次：沒有離開 Position 模式，`cs_ev_pos` 一直為真。

### step-28：實機飛行，GPS 與外部視覺並存（step-17 的實機版）

**目標**：在室外（有 RTK 時）或網室，GPS 開著讓 EKF2 同時融合 GPS 與 SLAM，量實機的融合、延遲、航向。

**內容**
- [ ] 起飛、Position 模式定點與小範圍移動（step-21 的 `--square` 的實機等價：遙控器推桿），降落；腳本與操作流程入庫。
- [ ] 航向：實機的磁力計比模擬差，記 EKF 航向與參考（RTK 雙天線，或地面標線）的差；看 step-21 的航向同步在實機什麼時候觸發。
- [ ] 時間戳：用 step-24 的實機報告算延遲，step-21 的「延遲 ≤ 0 超過 10%」警告不應出現。

**驗收標準**
- 5 次：`cs_ev_pos` 融合率、PX4 端延遲、innovation 記入基線；沒有延遲 ≤ 0 的警告。
- EKF 水平位置對參考（step-26）的誤差中位數、最大值記入基線，和 step-17 的模擬數字並列（要 RTK 這種連續的參考；只有地面記號時，記降落點的差，並寫明）。
- 航向同步的次數、時刻與每次的角度記入基線。

### step-29：實機關 GPS，只靠 SLAM 定點 60 秒，重量 0.5 m 門檻（§0 的實機版）

**目標**：§0 的最終鏈路在實機上；決策 6 說「換到真實機體時」重看門檻，這一步重看。

**內容**
- [ ] step-18 的流程：GPS＋SLAM 起飛、定點 30 s、飛行中關 GPS（`EKF2_GPS_CTRL 0`）、再定點 60 s、降落。
- [ ] 參考：RTK（室外，RTK 只記錄、不給 EKF2）給整段 60 s 的連續位置；只有地面記號時只能量起點與終點（回原點的差），量不到過程中的最大漂移。

**驗收標準**
- 連續 5 次，水平漂移對參考的中位數與最大值記入基線，和 step-18 的模擬數字並列；量法誤差（step-26）一起寫。最大值要有連續的參考（RTK）；只有地面記號時，驗收改成回原點的差，並寫明它量不到過程中的最大值（所以不能單靠它判 0.5 m 過）。
- 和 0.5 m 比較，在 §4 決策 6 追加實機的結論（維持、放寬或收緊，寫明理由）；沒過就先回報 poyi，不改門檻硬過。
- 每次都沒有非預期地離開 Position 模式；若 PX4 退到 Altitude（例如影像中斷），操作手接手，記錄原因。

### step-30：在實機上重看 step-21 留下的三個問題

**目標**：step-21 量完決定不修的三件事，在實機上量一次現象還在不在、變大還是變小。

**內容**
- [ ] 懸停時 EKF 航向約 6° 的錯（step-17、21：起飛前就錯、懸停不收斂；原因沒查，推測和模擬的磁力計有關）：實機的航向誤差對參考量一次；移動時它變成約 9% 的位置差（step-21），在 step-28、29 的資料裡量。
- [ ] ORB-SLAM3 雙目＋IMU 懸停會漂（step-21：先飛一段之後約 50 s 開始漂）：實機上先飛一段再懸停，量漂移與換世界次數。
- [ ] OpenVINS 降落時誤差變大、著地後發散（step-20、21：健康檢查著地後 1.4～2.1 s 才擋，擋前已送出 0.5～1.2 m）：實機降落 5 次，量誤差與健康檢查擋下的時刻。

**驗收標準**
- 三項各自的現象在實機上出現或沒出現，都有數字（5 次）記入基線；出現的項目，修掉（行為 PR，另開 step）或寫明不修的理由。

## 8. 里程碑

| 里程碑 | 完成條件 | 意義 |
|---|---|---|
| M1 | step-1～5 | 基線都在：ORB-SLAM3 離線、ROS 2 下游、PX4 SITL GPS 飛行、完美視覺定點；最高風險已前置 |
| M2 | step-6～15 | 線 A 完成：每個核心元件都自己寫過、量過 |
| M3 | step-18 | 最終鏈路：不靠 GPS、靠 SLAM 定點 |
| M4 | step-19、20 | 故障特性化與換引擎對照 |
| M5 | step-21 | 整合行為修正：step-17～20 記錄下來的問題修掉 |
| M6 | step-22～27 | 實機上桌：硬體選定、每一段在桌上或拆槳驗過、量法誤差已知、安全設定完成 |
| M7 | step-28～30 | 實機最終鏈路：不靠 GPS、靠 SLAM 定點 60 秒，門檻在實機上重看 |

## 9. 延伸參考（不在 step 內）

- 綜述：[Past, Present, and Future of SLAM](https://arxiv.org/abs/1606.05830)
- 書：Barfoot, [*State Estimation for Robotics*（第二版）](https://www.cambridge.org/core/books/state-estimation-for-robotics/00E53274A2F1E6CC1A55CA5C3D1C9718)；Thrun, Burgard, Fox, [*Probabilistic Robotics*](https://robots.stanford.edu/probabilistic-robotics/)
- 課程：Cyrill Stachniss（Bonn），[Online Training – Mobile Robotics](https://www.ipb.uni-bonn.de/online-training-robotics/)
- 評估：[A Tutorial on Quantitative Trajectory Evaluation for Visual(-Inertial) Odometry](https://www.zora.uzh.ch/entities/publication/6828e100-1d1b-4059-a25c-dd869831b8b4)
- 其他 VIO：[Kimera-VIO](https://github.com/MIT-SPARK/Kimera-VIO)、[OKVIS](https://github.com/ethz-asl/okvis)、[DSO](https://github.com/JakobEngel/dso)、[SVO Pro](https://github.com/uzh-rpg/rpg_svo_pro_open)、[isaac_ros_visual_slam](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam)
- LiDAR：[LIO-SAM](https://github.com/TixiaoShan/LIO-SAM)、[FAST_LIO](https://github.com/hku-mars/FAST_LIO)、[KISS-ICP](https://github.com/PRBonn/kiss-icp)、[FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)
- 深度學習：[DROID-SLAM](https://arxiv.org/abs/2108.10869)、[MASt3R-SLAM](https://github.com/rmurai0610/MASt3R-SLAM)、[SuperPoint](https://arxiv.org/abs/1712.07629)、[LightGlue](https://github.com/cvg/LightGlue)
- 其他資料集：[TUM VI](https://cvg.cit.tum.de/data/datasets/vi-dataset)、[KITTI Odometry](https://cvlibs.net/datasets/kitti/eval_odometry.php)
- 另一份學習路線可對照：[changh95/visual-slam-roadmap](https://github.com/changh95/visual-slam-roadmap)
