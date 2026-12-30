# CLAUDE.md — learn-slam 的單一入口

新的 session（人或 agent）先讀這份，再讀 `ROADMAP.md` 的「§5 工作流程規則」與目前要做的 step。
build、測試、PR 流程與 repo 慣例只寫在這裡，不要散到 PR 描述裡。

## 這個 repo 是什麼

一套 SLAM 學習路線：每個 step 是一個 PR，交付程式碼、驗收證據與一章教學頁。
最終鏈路是 Gazebo 雙目＋IMU → SLAM → PX4 v1.17.0 EKF2 外部視覺（見 `ROADMAP.md` §0）。
文件與教材用繁體中文；程式碼、指令、commit message 用英文。

## 環境

- 機器：基線目前記錄在雲端 Ubuntu 24.04 容器（沒有 GPU，poyi 2026-12-24 決定）；step-4 的 Gazebo 也在這台跑
  （軟體算圖，即時倍率約 0.45）。有 GPU 的工作站數字還沒量。實際硬體與工具鏈版本以 `docs/baseline.md`
  裡 `scripts/check_env.sh` 的輸出為準，不在這裡寫數字；換機器量的數字，基線段落要寫明是哪台。
- Python：系統的 `python3`（24.04 是 3.12；evo 需要 ≥ 3.11）。要用別的版本時設
  `LEARN_SLAM_PYTHON=python3.12`。**先看 `python3 -V`**：step-2、step-3 的雲端容器把 `python3` 指到 3.13
  （update-alternatives），`setup_third_party.sh` 預設就用 3.13 建 `.venv`（step-2 就是這樣跑的，evo 可以用）；
  但鎖定檔是在 3.12 上凍結的，ROS 2 Jazzy 也只支援 3.12。step-3 起建議 `LEARN_SLAM_PYTHON=python3.12 scripts/setup_third_party.sh`。
- ROS 2 Jazzy：`setup_third_party.sh` 的 `ros2` 元件（`kind=archive`）從 github.com/ros2/ros2 的官方發行包解到
  `third_party/opt/ros2/`（packages.ros.org 在雲端容器連不到）；它需要的 apt 套件列在 `scripts/ros2-jazzy.apt`。
  用的時候 `source scripts/ros2_env.sh`，不要直接 source `third_party/opt/ros2/setup.bash`：後者在 `set -u`
  下會停（`COLCON_TRACE: unbound variable`），而且 `python3` 不是 3.12 時 rclpy 載不起來；`ros2_env.sh` 兩個都處理，
  並把 discovery 限在本機（`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`）。
- **腳本在背景跑的時候不要改它**：bash 邊跑邊讀腳本檔，改了會讀到錯位的內容（step-2 的批次、step-3 的
  `setup_third_party.sh` 都踩過，後者印出 `ocal: command not found` 才停）。
- 第三方相依一律由腳本重建，不放進 repo：

```bash
scripts/check_env.sh                 # 盤點機器，輸出 Markdown（貼進 docs/baseline.md）
scripts/setup_third_party.sh         # 依 scripts/third_party.lock 建 evo（.venv）、Ceres、GTSAM、Sophus、Pangolin、ORB-SLAM3
scripts/fetch_euroc.sh               # 下載並檢查 MH_01_easy、V1_01_easy、V1_02_medium
scripts/run_orbslam3_euroc.sh        # ORB-SLAM3 四種模式 × EuRoC，每組跑 N 次並評估（step-2 基線，約 100 分鐘）
scripts/convert_euroc_bag.sh         # EuRoC 的 ROS 1 bag → ROS 2（MCAP），逐筆對照 ASL 資料（step-3，G4）
scripts/build_ros2_pkgs.sh           # 編 ros2/learn_slam_orbslam3（純 CMake，不用 colcon）
scripts/run_ros2_euroc.sh            # ros2 bag play → SLAM 節點 → 獨立 recorder，四種模式 × 2 序列 × 5 次（step-3 基線）
scripts/build_px4_sitl.sh --require-gz   # PX4 v1.17.0 SITL（make px4_sitl_default，用 px4py venv 的 Python）
scripts/build_px4_msgs.sh            # px4_msgs（純 CMake）
scripts/build_ros_gz.sh              # ros_gz_bridge 與它要的 8 個套件（純 CMake）
scripts/run_sitl_gps_square.sh       # Gazebo＋PX4＋agent＋bridge，自動飛 20 m 方形、錄 bag（step-4 基線；--sim sih 不用 Gazebo）
tools/sitl_gps_report.py <batch>     # GPS 誤差（PX4 的 ULog）、感測器頻率與時間戳（bag）
scripts/run_sitl_perfect_ev_hold.sh  # x500_vision 的 Gazebo 真值當外部視覺、關 GPS，Position 模式定點 60 秒（step-5；--gps flight-off、--ev-off-at S）
tools/sitl_ev_report.py <batch>      # 融合旗標、定點漂移、估計誤差、反例時間點（全部從 PX4 的 ULog）
tools/time_lag.py <run dir>          # 估計和真值的時間差（step-4 的 0.12 s 是 EKF2_GPS_DELAY 預設 110 ms）
scripts/build_lie.sh                 # step-6：lie/（SO(3)/SE(3) 手刻）建到 build/lie；build/lie/lie_tests（GoogleTest，對 Sophus）、lie_check（驗收數字 JSON）
scripts/build_optim.sh               # step-7：optim/（GN／LM 手刻、BAL）建到 build/optim；optim_tests（GoogleTest，對 Ceres）、curve_fit_run、bal_solve（JSON）
scripts/run_bal.sh [OUTDIR]          # step-7：先核對 scripts/bal.sha256，再用 Ceres 解 BAL，存 out/bal/<時間>/result.json
scripts/build_graph.sh               # step-8：graph/（GTSAM 位姿圖、Schur 補）建到 build/graph；graph_tests（GoogleTest，對 GTSAM）、pose_graph_run、schur_check（JSON）
scripts/fetch_euroc_calib.sh [cam_checkerboard|cam_april]   # step-9：EuRoC 標定序列（ETH Research Collection，對 scripts/euroc.sha256），解到 datasets/euroc/calibration/<seq>
scripts/build_imu.sh                 # step-10：imu/（IMU 純積分、預積分）建到 build/imu；imu_tests（GoogleTest，對 GTSAM）、imu_integrate_run、preint_run（JSON）
scripts/build_vo.sh                  # step-11：vo/（雙目 VO）建到 build/vo；vo_tests（GoogleTest，算圖做的合成場景）、vo_run（EuRoC 序列 → TUM 軌跡＋JSON）
scripts/run_vo_euroc.sh              # step-11/12：vo_run（orb、klt，SE(3)）或 mono_run（mono，Sim(3)）跑 N 次，對校正後 cam0 真值評估＋tools/scale_drift.py，tools/summarize_vo.py 彙整
scripts/build_loop.sh                # step-14：loop/（詞袋迴環、位姿圖、重定位）建到 build/loop；loop_tests（GoogleTest）、loop_run、reloc_run
scripts/run_loop_euroc.sh            # step-14：MH_01 loop_run（迴環前後軌跡）→ eval_traj、tools/loop_eval.py → MH_02 reloc_run → tools/reloc_eval.py，跑 N 次彙整
scripts/build_vio.sh                 # step-15：vio/（OpenVINS 的 EuRoC 讀檔程式）建到 build/vio；vio_tests（GoogleTest）、openvins_euroc（GPLv3，連 OpenVINS）
scripts/run_openvins_euroc.sh        # step-15：openvins_euroc 跑 N 次 → eval_traj（SE(3)，對 IMU 真值）→ tools/summarize_vio.py；--dt-s、--rot-deg、--online-calib off 先用 tools/perturb_openvins_config.py 寫設定副本
scripts/run_ros2_sim_replay.sh       # step-16：Gazebo bag（--world arena 錄的）→ ros2 bag play → ORB-SLAM3 節點 → recorder，N 次 × bag × 模式，tools/eval_sim_slam.py 對 tools/sim_truth.py 的真值（SE(3)），tools/summarize_sim_slam.py
scripts/run_sitl_gps_square.sh --world arena [--slam stereo|stereo_inertial]   # step-16：有紋理的世界；--slam 邊飛邊跑 ORB-SLAM3（節點、recorder 先起），結果在 run<i>/slam/
scripts/run_sitl_gps_square.sh --world arena --slam MODE --ev [--ev-ctrl N]   # step-17：即時 SLAM 經 tools/slam_to_px4.py 送進 EKF2（GPS 開著，px4_params_ev.sh --gps on --slam）；--ev-ctrl 0 是不融合的對照組
tools/sitl_slam_ev_report.py <batch> # step-17：cs_ev_pos、外部視覺 innovation、GPS／SLAM／EKF 對 base_link 真值、航向、重設前後（PX4 的 ULog）
scripts/run_sitl_slam_ev_hold.sh [--slam stereo|stereo_inertial]   # step-18：最終鏈路。run_sitl_gps_square.sh --world arena --slam MODE --ev --hold 90 --gps-off-at 30：GPS＋SLAM 起飛、定點 30 s 後 `param set EKF2_GPS_CTRL 0`、只靠 SLAM 再定點 60 s；--print-command 只印指令
tools/sitl_slam_hold_report.py <batch> # step-18：關 GPS 之後的水平漂移（base_link 真值）、EKF 估計的漂移（扣掉自己的重設）、旗標、有沒有離開 Position 模式；--threshold 0.5
SLAM_NODE=$PWD/build/ros2/learn_slam_orbslam3/openvins_node scripts/run_sitl_slam_ev_hold.sh --slam stereo_inertial   # step-20：同一條鏈路換成 OpenVINS（只收 stereo_inertial；設定 sim/openvins/x500_stereo/，節點參數 engine_config）
scripts/run_sitl_slam_ev_hold.sh --square AT:LEG:STICK   # step-21：定點中 AT s 起用搖桿飛小方形（tools/px4_hold_mission.py 的 square：前、右、後、左各 LEG s，中間停 2 s）；經 run_sitl_gps_square.sh --hold-square
scripts/run_sitl_gps_square.sh ... --ev --ev-heading-sync DEG   # step-21：轉換節點的航向重設（預設 2°，0 = 關，重現 step-17～20 的批次用 0）
scripts/run_sitl_slam_ev_hold.sh --fault dt=100|rot=2[:y]|drop=80:3   # step-19：tools/slam_to_px4.py 故意加的故障（--fault-dt-ms、--fault-rot-deg、--fault-drop），經 run_sitl_gps_square.sh --ev-fault；報告多了延遲、拒收、影像中斷前後的旗標與漂移
scripts/build_vision.sh              # step-9：vision/（相機模型、標定、兩視圖）建到 build/vision；vision_tests（GoogleTest，對 OpenCV）、calib_run、two_view_run、degeneracy_run（JSON）
```

- step-4 的 PX4 環境：`source scripts/px4_env.sh`（ros2_env.sh ＋ px4_msgs ＋ ros_gz，匯出 `PX4_BUILD`、`XRCE_AGENT`）。
  Gazebo Harmonic 用 apt 裝（`scripts/px4-gz.apt`，來源是 packages.osrfoundation.org，照 PX4 `ubuntu.sh`）；這台走 HTTPS 代理，apt 要
  `Acquire::https::packages.osrfoundation.org::Proxy`。PX4 的 Python 建置工具在自己的 venv（`third_party/opt/px4-venv`），不在 `.venv`。
  `kind=source` 的元件（PX4 含 39 個子模組、px4_msgs、ros_gz 等）只抓不建；PX4 的本地修改放 `patches/px4/`（目前 airframe 4090）。
  PX4 經 uXRCE-DDS 發出的時間戳是 agent 的牆鐘、會漂，要比 Gazebo 時間的東西用 PX4 的 ULog（`tools/sitl_gps_report.py` 就是這樣）。
- step-5：EKF2 參數放 `scripts/px4_ev.params`（一行一個、附原因），run 腳本以 `PX4_PARAM_*` 傳入後讀回確認；要重開才生效的讀回不對就算啟動失敗。
  SITL 的 GPS 與真值時間戳都是 PX4 收到的那一刻，延遲參數（`EKF2_GPS_DELAY`、`EKF2_EV_DELAY`）要設 0。
  `failure gps off` 在 Gazebo Harmonic 沒人處理；飛行中關 GPS 用 `param set EKF2_GPS_CTRL 0`。
  兩支 SITL run 腳本共用 `scripts/sitl_common.sh`（程序群組、Gazebo／PX4 啟動、殘留檢查）。批次跑著時別在別的指令裡寫到 `<out>/run<i>/` 的路徑：殘留檢查會把它當成殘留。
- step-6 的 `lie/` 是 C++17、只用 Eigen 當矩陣型別；不要加 `-ffast-math`（會破壞接近 0／π 的分支）。和 Sophus 比之外，SE(3) Exp 另用 long double 冪級數當參考：Sophus 1.24.6 在 θ ≈ 1e-8 時自己就差到 8e-8。
- step-7 的 `optim/` 拿 Ceres 當對方規格；BAL 檔用 Ceres 原始碼（`third_party/src/ceres/data/`）附的那份，因為 BAL 官網從雲端容器連不到。和 Ceres 比參數時容差不能比 √(eps) 量級（約 1e-8）更緊：最小值附近 cost 在 double 下是平的。量耗時時不要同時跑別的重工作。
- step-8 的 `graph/` 用 GTSAM 4.3（`third_party/install`）；gtsam 要用 `CMAKE_INSTALL_RPATH=$ORIGIN` 建，否則連結它的程式找不到 `libmetis-gtsam.so`。GTSAM 的協方差在估計值的切空間、右乘擾動，順序 (x, y, θ)。
- step-9 的 `vision/` 用 apt 的 OpenCV 4.6（ORB-SLAM3 本來就要）。相對位姿的慣例是 X2 = R·X1 + t、E = [t]×R；EuRoC 真值是 T_WB，相機要乘 `sensor.yaml` 的 T_BS。OpenCV 的像素中心在整數座標。標定序列自己的 `sensor.yaml` 沒有內參，要對照 EuRoC 內參就讀 MH_01 的。
- step-10 的 `imu/` 把 step-6 的 `lie/src/lie.cpp` 直接編進自己的函式庫（改 `lie/` 不用另外建）。這個 GTSAM 用 `GTSAM_TANGENT_PREINTEGRATION` 建：`PreintegratedImuMeasurements` 是 `TangentPreintegration`，狀態順序 (θ, p, v)；論文的 Manifold 寫法要對 `ManifoldPreintegration`。EuRoC 時間戳要用整數讀（double 只準到約 256 ns）。
- step-11 的 `vo/` 把 step-9 的 `vision/src/camera.cpp`、`euroc.cpp` 直接編進自己的函式庫。軌跡存的是校正後的左相機（`cv::stereoRectify` 的 R1，和 ORB-SLAM3 雙目同一個座標），要比 `tools/euroc_cam_gt.py --rectify-with cam1` 的真值。OpenCV 的 RANSAC 亂數在一個程序裡是固定的，種子只打亂 PnP 對應點順序；同一個種子重跑結果一樣。`#include <opencv2/core/eigen.hpp>` 之前要先 include Eigen。
- step-12 的單目 VO（`vo/src/mono.cpp`）尺度任意（第一批點的中位數深度 = 1），評估一定要 Sim(3)；丟失後重新初始化是新的一段，`mono_run` 只寫最長的一段。`mono_run` 的 JSON 沒有 `longest_lost_run`；改輸出欄位時，`tests/test_vo.py` 的假程式要跟著改，否則批次腳本的測試會綠、實跑卻漏欄位。
- step-13 的局部 BA（`vo/src/ba.cpp`）連結 `third_party/install` 的 Ceres 2.2（`build_vo.sh` 設 `CMAKE_PREFIX_PATH`）。`ba_window` 預設 0（BA 關；但 PnP 已經是 step-13 的，不等於 step-11）；視窗用「最後 W 個關鍵幀段裡的每一幀」，懸停時關鍵幀稀疏，一次 BA 可能吃進 500 多幀、跑 20 s，要有上限就用 `--ba-max-frames`。地標每開一個關鍵幀就整批換新，只放關鍵幀的 BA 幾乎沒有約束。step-13 起 PnP 也從等速預測跑一次 LM（平面上的另一個解），所以 step-11 的 MH_01 數字已經不是現在的程式；比 BA 要用 `tools/compare_vo.py` 對同一份程式、同種子、BA 關的那一批。
- step-14 的 `loop/` 把 ORB-SLAM3 附的 DBoW2（`third_party/src/orbslam3/Thirdparty/DBoW2`，BSD）編成靜態庫、用 SYSTEM include（它的標頭在 `-Werror` 下會報 overloaded-virtual），另外把 `vo/src/vo.cpp`、`ba.cpp`、`camera.cpp`、`euroc.cpp` 重編一份；`ORBvoc.txt` 執行時讀（約 4 s）。PnP 只用 8 m 內的點、還要雙向一致，少了任一個都會有 0.4～1.4 m 的錯迴環。MH 序列真值的姿態是估的，長時間的迴環和真值差約 4°、都在航向（ORB-SLAM3 也一樣），所以 `loop_eval.py` 位置、傾斜、航向分開判。MH_01 與 MH_02 的真值同一座標。
- step-15 的 OpenVINS 釘 master（v2.7 和 Ceres 2.2 不相容），不用 ROS 從 `ov_msckf/` 建（鎖定檔 `subdir=`），裝在 `third_party/opt/openvins`。`openvins_euroc` 的軌跡是 IMU 的位姿、OpenVINS 狀態的時間（IMU 時鐘），直接比 EuRoC 的 `state_groundtruth_estimate0`；時間戳要 `std::fixed`，否則 1.4e9 秒被捨到 10 秒。OpenVINS 在 stdout 印訊息，結果讀 `openvins.json`。依序餵、單執行緒訂閱時 5 次結果逐次相同。VINS-Fusion 由 poyi 決定跳過（上游只有 ROS 1）。批次在跑時不要改批次腳本：bash 邊跑邊讀腳本。
- step-16：PX4 的預設世界沒有紋理，SLAM 要用 `--world arena`（`sim/worlds/learn_slam_arena.sdf`；紋理由 `tools/make_arena_textures.py` 寫進 `sim/models/learn_slam_arena/materials/textures/`，git 忽略）。ORB-SLAM3 設定 `sim/orbslam3/x500_stereo.yaml` 用 `PinHole`＋兩台相機，不要改成 `Rectified`（v1.0 印設定時當掉）。Gazebo 的 `dynamic_bias_stddev` 是隨機漫步密度本身，不是穩態標準差（`tests/test_sim_models.py` 照公式檢查）。真值 `/model/x500_stereo_0/pose` 是模型座標（不是 base_link：PX4 的 `x500_base` 有 0.24 m 的 `<pose>`，經合併的 include 傳上來）、每 12 ms，比 SLAM 前用 `tools/sim_truth.py` 照模型檔換座標並內插到 4 ms 格點。這條航線最快 10 m/s，跳動門檻用 1.0 m（`eval_sim_slam.py`）。即時模式的延遲要看模擬時間（`latency_sim_ms`），即時倍率約 0.4。
- step-17：`tools/slam_to_px4.py` 送 `pose_frame` FRD（SLAM 世界沒有北）、`timestamp_sample`＝影像的 Gazebo 時間；所以 `UXRCE_DDS_SYNCT` 必須是 0（開著時 uXRCE-DDS 會減掉 agent 牆鐘的偏移，即時倍率不是 1 就錯）、`EKF2_EV_DELAY 0`。換世界靠 SLAM 節點的 `world_frame_epochs`（frame_id 尾巴 `/n`）→ `reset_counter`；沒有編號的 frame_id 轉換節點拒收。`velocity_frame` 必須是 EKF2 認得的值，否則整筆被丟掉（`ev_control.cpp`）。GPS 開著時 EKF2 的視覺變異數下限是 0.5 m，視覺只是相對量（偏差估計器）。視覺在 EKF 航向收斂前開始送，EKF2 的姿態誤差濾波器會記住那個航向誤差（雙目在地上就開始送：錯 4.7°，EKF 誤差 0.30 m）。ULog 的 `vehicle_local_position_groundtruth` 是模型座標，比 base_link 低 0.24 m（`sitl_slam_ev_report.py` 會換）。`vehicle_visual_odometry` 要 `SDLOG_PROFILE` 的 bit 1 或 7 才會記（posix rcS 預設 131 已含兩者；step-17 設 3，只留 bit 1）。
- step-18：飛行中關 GPS 時（GPS 開著融合視覺 → 關），EKF2 的視覺位置偏差估計器停掉，位置直接重設到視覺（`ev_pos_control.cpp`，指令後 0.02～0.23 s，雙目 1～5 cm）；之後的 `reset_counter` 也是直接重設位置，Position 模式的設定點跟著平移，機體不動。高度改用氣壓計、航向用磁力計。純懸停時 ORB-SLAM3 雙目＋IMU 的 IMU 初始化一直失敗（`Not enough motion for initializing`、`bad imu flag`），每幾秒重設地圖；所以 `run_sitl_slam_ev_hold.sh` 預設用雙目。
- step-20：`openvins_node` 是同一個 `node.cpp` 加 `src/openvins_engine.cpp`，話題名、frame_id（`orbslam3_world`）、子座標（`imu0`）都和 ORB-SLAM3 雙目＋IMU 一樣，`slam_to_px4.py` 用 `stereo_inertial` 的換法。建法照 step-15 的 `vio/`（`-O2`、`ROS_AVAILABLE=0`、連 Ceres 與 Boost）。OpenVINS 的靜態初始化等加速度計 1 s 的樣本標準差超過 `init_imu_thresh`：EuRoC 的 1.5 在 PX4 起飛時不會觸發（0.68～0.85），這台機體用 0.5。降落著地時 OpenVINS 的誤差會跳到 4～21 cm，有一次著地後發散到 2.4 m，看整趟的 ATE 時要記得。
- step-21：`--ev` 的批次預設開著航向重設（`run_sitl_gps_square.sh` 傳 `slam_to_px4.py --heading-sync-deg 2`；轉換節點自己的預設是 0，關）：EKF2 開始融合視覺時（`cs_ev_pos` 變真）記下 `q_ekf · q_ev⁻¹` 的航向，之後這個差移動超過 2°（`run_sitl_gps_square.sh` 的預設）且 2 s 內穩定（±1°）、離上次重設至少 3 s，就把 `reset_counter` 加 1，讓 EKF2 重新記住。EKF 的姿態要取送出的 `timestamp_sample` 那一刻的（沒有時間故障時就是影像那一刻）（`/fmu/out/vehicle_attitude` 的緩衝，30 ms 內最近的），拿最新的會晚約 90 ms，快速飛行時差值每 2 s 跳 2～8°。step-17～20 的數字是沒有它量的；重現時加 `--ev-heading-sync 0`。關 GPS 後每次重設都會把 EKF 位置重設到視覺。
- step-21：OpenVINS 節點在「追蹤特徵 < 12（10 時有一次著地後卡在 10～11 個沒擋到）、且 IMU 靜止（加速度計 1 s 的樣本標準差 < 0.3 m/s²，懸停也算），持續 1 s」時回 LOST、不送；恢復時那一幀換世界（`map_changed`）。判斷寫在 `include/learn_slam_orbslam3/feature_health.hpp`（只有標頭），`tests/test_feature_health.py` 直接用 c++ 編 `test/feature_health_test.cpp`，不需要 ROS。每幀的特徵數、位置標準差、速度、健康與否寫在 `out_dir/openvins_health.csv`。
- step-21：ORB-SLAM3 雙目＋IMU 在關 GPS 前先飛小方形（`--square 2:3:0.3`）就不會在懸停時一直換世界，但懸停約 50 s 後會開始漂（兩次 0.36 m、12 m，EKF 以為沒動）；`run_sitl_slam_ev_hold.sh` 預設仍是雙目，雙目＋IMU 的定點用 OpenVINS。
- 批次要在背景跑時，從工具的殼層直接 `cmd > log 2>&1 &`，不要包在 `( ... &)` 或子殼層的背景裡：沒有工作控制的背景程序會忽略 SIGINT，Python 寫的 `ros2 bag record` 收不到 SIGINT、被強制結束，bag 沒有 metadata.yaml，SLAM 的真值評估就失敗（step-21）。監看批次時下的指令裡也不要出現它的輸出目錄：批次結束時的殘留檢查會把那個指令當成留下的程序。
- 容器換主機（CPU 型號變了）之後 Gazebo 若 `Illegal instruction`：`~/.cache/mesa_shader_cache` 是舊 CPU 的 llvmpipe 機器碼，移開再跑（step-17）。
- `setup_third_party.sh` 缺系統套件時會停下並印出 `sudo apt-get install ...`，不會自己裝。
  目前需要：`python3-venv libeigen3-dev libgoogle-glog-dev libgflags-dev libsuitesparse-dev liblapack-dev libblas-dev`，
  OpenVINS（step-15）另外要 `libboost-filesystem-dev libboost-thread-dev`（後者帶進 system、date_time），
  Pangolin 與 ORB-SLAM3 另外要 `libgl1-mesa-dev libegl1-mesa-dev libwayland-dev libxkbcommon-dev wayland-protocols
  libepoxy-dev libglew-dev libopencv-dev libboost-serialization-dev libssl-dev`，另外 `git cmake build-essential curl unzip`。
- ORB-SLAM3 沒有安裝步驟：`kind=orbslam3` 照上游 build.sh 在 `third_party/src/orbslam3/` 裡建，成品（`lib/`、
  `Examples/*/*_euroc`、`Vocabulary/ORBvoc.txt`）留在原始碼目錄裡（上游的 .gitignore 忽略它們）。它依賴 Pangolin
  （鎖定檔 `deps=pangolin`）：Pangolin 重建，ORB-SLAM3 也會重建。
- ORB-SLAM3 的 EuRoC 範例看環境變數 `LEARN_SLAM_ORBSLAM3_VIEWER`（`0` 關、`1` 開、不設＝上游預設），
  `run_orbslam3_euroc.sh` 一律設 0（`patches/orbslam3/0003`）。
- 裝好之後：CMake 專案用 `-DCMAKE_PREFIX_PATH=$PWD/third_party/install`；Python 工具用 `.venv/bin/python`。
- `fetch_euroc.sh` 會下載整個房間的 zip（Machine Hall 12.7 GB、Vicon Room 1 6.0 GB），放在
  `datasets/euroc/_archives/`，可續傳；sha256 必須等於 `scripts/euroc.sha256`。新加別的房間（Vicon Room 2）時，
  第一次下載印出的 sha256 那行加進去，放在同一個 PR。

## 測試

```bash
.venv/bin/python -m pytest            # 在 repo 根目錄；全部離線可跑，不需要資料集
```

- `tests/test_run_ros2_euroc.py` 要 ROS 2（`setup_third_party.sh ros2`），沒裝時整個檔案 skip；它會自己用
  `build_ros2_pkgs.sh --fake-only` 編一份假引擎節點（`fake_slam_node`，不連 ORB-SLAM3），走完真的 bag 轉檔、
  `ros2 bag play`、節點、recorder 整條路，約 2 分鐘。

- `tests/` 是 pytest。腳本的測試用假的上游（`file://` 的 git repo、假的 EuRoC zip），不連網。
- 新功能先寫會紅的測試（ROADMAP 規則 3）。跨模組的測試從對方的規格或原始碼長。
- 評估工具的特性化：`scripts/baseline_eval_traj.sh [真值 data.csv]`，輸出貼進 `docs/baseline.md`。
- SLAM 基線：`scripts/run_orbslam3_euroc.sh [--runs N] [--seqs ...] [--modes ...]`，結果在
  `out/orbslam3_euroc/summary.md`（git 忽略 `out/`）。單目用 Sim(3)、其他 SE(3)；mono 比 cam0 真值、stereo 比校正後的 cam0 真值
  （`tools/euroc_cam_gt.py [--rectify-with cam1]`），慣性模式比 IMU 真值。同一個 `--out` 不能放第二批；評估改了用 `--eval-only` 重算。跑的時候不要同時做吃 CPU 的事：範例照影像時間戳即時播放、
  不丟影格，但追蹤和建圖、迴環執行緒搶 CPU 的比例會變，結果可能跟著變（推論，沒量過）。

## PR 流程

1. 一個 step = 一個 branch（`step-N`）= 一個 PR，標題 `step-N: <一句話目標>`。
2. 做法照 [step-execution](https://github.com/poyilee1030/mySkills/tree/main/step-execution)：
   讀基準 → 開分支 → 先寫測試 → 實作 → 對照基線驗證 → 文件同步 → 寫教學頁 → 開 PR → 自審。
3. Definition of Done：驗收證據貼 PR 描述；`docs/baseline.md` 最後追加本 step 一段；ROADMAP 該 step 打勾。
4. PR 開出後跑 `/code-review medium` 自審，findings 分流（當場修／不採納寫理由／排到後續 step），結果寫進 PR 描述「自審結果」。
5. **合併照 step-execution**（poyi 2026-12-24 決定）：驗收全過、自審 findings 都處理完，就用 merge commit 直接合併，
   不再問；合併後用一個只改 docs 的 commit 把教學章釘在合併 commit。驗收沒過、或修正要人在工作站／硬體旁重驗時，
   不合併，先問 poyi。

## repo 慣例

- **教學頁**：每個 step 一份 `docs/stepNN.html`（兩位數，`step01.html`），用
  [incremental-html-textbook](https://github.com/poyilee1030/mySkills/tree/main/incremental-html-textbook)
  的做法寫：單檔、暗色、1080px、不發佈到 claude.ai。`docs/index.html` 是目錄，新章要加卡片；
  寫完跑 `python3 scripts/check_book.py docs`。章停在它那個 step 合併時的樣子，之後不回頭改內容（只修連結）。
- **基線紀錄** `docs/baseline.md` 是 append-only：每個 step 在最後追加，不改舊數字；
  寫清楚量法、對照方法與容差；踩坑寫「原本以為」。
- **第三方**：釘在 `scripts/third_party.lock`（完整 40 字元 commit）。改某元件的 commit 或改已套用的 patch 後，
  `setup_third_party.sh` 會刻意停下：確認 `third_party/src/<name>` 沒有手改後刪掉它再跑。對第三方原始碼的任何修改放
  `patches/<name>/NNNN-why.patch`。ORB-SLAM3（GPLv3）的 patch 在檔頭標明適用 GPLv3。
- **腳本**：`set -euo pipefail`；「已完成」要用明確條件判斷才跳過；不寫 `A && B || echo 跳過`；
  背景程序要 timeout ＋ trap，訊號送 process group，退出前 `pgrep` 確認沒有殘留。
- **座標系與時間戳**：跨模組傳遞的位姿，註解寫清楚座標系、相對誰、什麼時刻（規則 11）。
  step-3 的 odometry 介面寫在 `ros2/learn_slam_orbslam3/src/node.cpp` 檔頭（topic、QoS、stamp、frame_id、child_frame_id）。
- **ROS 2 package**：放 `ros2/<package>/`，用 `scripts/build_ros2_pkgs.sh` 編到 `build/ros2/`；節點的測試用假引擎，
  真引擎的行為量在基線批次。例外：`tests/test_openvins_node.py` 用真的 OpenVINS 重播 step-16 的一個 bag（約 2 分鐘），
  因為它的初始化門檻只在真引擎上看得出來（step-20）；ATE 的門檻 0.3 m 是寬鬆的健全檢查，不是基線。
- **授權**：本 repo MIT（`LICENSE`）。不 vendor 第三方；連結 ORB-SLAM3 的成品若要發布，那部分遵守 GPLv3。
- 不要把工作站的私人資訊（主機名稱、帳號、內網位址）寫進 repo；`check_env.sh` 不輸出主機名稱。
