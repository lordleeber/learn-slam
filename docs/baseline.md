# learn-slam 基線紀錄

這份檔案是 **append-only**：每個 step 在最後面追加自己那一段，**不回頭改舊數字**。
舊數字是當時的事實；它跟後來不一樣，正是後來改了東西的證據。數字被推翻時，在新段落寫明
「哪一段的哪個數字不算數、為什麼」，不刪舊的。

每一段要有：量了什麼、怎麼量（指令、資料、對齊方式）；**對照方法與容差**；踩坑（寫「原本以為」）。

---

## step-1：環境、第三方重建、評估工具特性化（2026-12-24）

**機器**：雲端 Ubuntu 24.04 容器，4 個邏輯核心、15.7 GiB RAM、**沒有 GPU**。
poyi 2026-12-24 決定 step-1 的基線就記這台的實測數據；之後在工作站量的數字，段落要寫明是工作站。
本段數字都在這台、step-1 分支上量。

### 1. 環境（scripts/check_env.sh）

#### 環境盤點（scripts/check_env.sh，2026-12-24 10:28 UTC）

| 項目 | 查法 | 結果 |
|---|---|---|
| OS | /etc/os-release | Ubuntu 24.04.5 LTS |
| Kernel | uname -r | 6.18.44-fc-v5705 |
| CPU | lscpu, nproc | Intel(R) Xeon(R) Processor @ 2.10GHz（4 個邏輯核心） |
| RAM | /proc/meminfo MemTotal | 15.7 GiB |
| Disk（repo 所在分割區） | df -h | 58G 可用 / 252G |
| GPU | nvidia-smi --query-gpu=name | 未偵測到 |
| VRAM | nvidia-smi --query-gpu=memory.total | 未偵測到 |
| NVIDIA driver | nvidia-smi --query-gpu=driver_version | 未偵測到 |
| CUDA | nvcc --version；nvidia-smi 標頭 | 未偵測到 |
| ROS 2 | $ROS_DISTRO，ls /opt/ros | 未偵測到 |
| Gazebo | gz sim --version | 未偵測到 |
| gcc | gcc --version | gcc (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0 |
| g++ | g++ --version | g++ (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0 |
| CMake | cmake --version | cmake version 3.28.3 |
| Python | python3 --version | Python 3.13.18 |
| git | git --version | git version 2.43.0 |
| Eigen3（apt） | dpkg-query libeigen3-dev | 3.4.0-4build0.1 |
| OpenCV（apt） | dpkg-query libopencv-dev | 未偵測到 |

- GPU、VRAM、NVIDIA driver、CUDA：這台容器沒有 GPU，照實記為未偵測到。
- Python：容器的 `python3` 是 3.13；第三方重建用 `LEARN_SLAM_PYTHON=python3.12`，和 Ubuntu 24.04 的預設一致。

### 2. 第三方重建（scripts/setup_third_party.sh）

量法：`git clone -b step-1` 到空目錄，`LEARN_SLAM_PYTHON=python3.12 scripts/setup_third_party.sh` 跑兩次，
再放一個壞 patch 跑一次。apt 相依（`python3-venv libeigen3-dev libgoogle-glog-dev libgflags-dev libsuitesparse-dev liblapack-dev libblas-dev`）事先裝好。

| 元件 | 版本（scripts/third_party.lock） | 第一次 | 第二次 |
|---|---|---|---|
| evo | 1.38.3（PyPI；venv 內 29 個套件全部釘版） | build | skip：venv 與 requirements-lock.txt 相符 |
| Ceres | 2.2.0，`85331393dc0dff09f6fb9903ab0c4bfa3e134b01` | build | skip：stamp 相符、安裝完整 |
| GTSAM | 4.3.0，`71a25ca36c084cbad1f872e812d6d97fbadfdb05` | build | skip |
| Sophus | 1.24.6，`d0b7315a0d90fc6143defa54596a3a95d9fa10ec` | build | skip |
| 總時間 | | 670 s（4 核心） | < 1 s |

- 壞 patch（`patches/sophus/0001-broken.patch`，上下文不存在）：`ERROR: sophus: patch 0001-broken.patch neither applies nor is already applied`，exit 1，沒有重建、stamp 沒被改寫。
- 同一個 clone 裡 `.venv/bin/python -m pytest`：49 passed（含自審後補的 6 條）。

**對照方法與容差**：重建結果是決定性的（釘 commit、釘參數）；沒改任何輸入時必須全部 `[skip]`。
後續 step 改了某元件的 CMake 參數或新增 patch：下一次只有那個元件 `[build]`。改了某元件的 **commit**、
或改了**已套用**的 patch：腳本刻意停下（exit 1），要先刪掉 `third_party/src/<name>` 再跑，因為它不會
自動丟掉原始碼目錄裡可能存在的手改。建置時間只當參考，不當驗收。

### 3. 評估工具特性化（scripts/baseline_eval_traj.sh）

兩份真值，都是 EuRoC 的真實資料：

- **MH_01_easy**（ROADMAP 指定）：`scripts/fetch_euroc.sh` 下載解開的 `state_groundtruth_estimate0/data.csv`。
- **V1_02_medium**：先用 evo 原始碼附的 `test/data/V102_groundtruth.csv`（tag v1.38.3）量，當時還連不到 ETH；
  之後下載的 `V1_02_medium` 真值與它逐 byte 相同（sha256 都是 `fed415eee4431358…`）。

#### eval_traj.py 特性化（scripts/baseline_eval_traj.sh，2026-12-24 11:24 UTC）

- 真值：`datasets/euroc/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv`（sha256 `aae2d7c5684724c8…`，36382 筆）
- evo v1.38.3，tools 在 commit `c581d51`

| 情境 | 對齊 | ATE RMSE [m] | 備註 |
|---|---|---|---|
| A. 真值對自己 | se3 | 0.000000 | 期望 0 |
| B. σ=5 cm 每軸，seed 0 | se3 | 0.086613 | |
| B. σ=5 cm 每軸，seed 1 | se3 | 0.086463 | |
| B. σ=5 cm 每軸，seed 2 | se3 | 0.086531 | |
| B. σ=5 cm 每軸，seed 3 | se3 | 0.086434 | |
| B. σ=5 cm 每軸，seed 4 | se3 | 0.086536 | |
| B. σ=5 cm 每軸，seed 5 | se3 | 0.086539 | |
| B. σ=5 cm 每軸，seed 6 | se3 | 0.086505 | |
| B. σ=5 cm 每軸，seed 7 | se3 | 0.086437 | |
| B. σ=5 cm 每軸，seed 8 | se3 | 0.086646 | |
| B. σ=5 cm 每軸，seed 9 | se3 | 0.086880 | |
| B. seed 0 再跑一次 | se3 | 0.086613 | 檔案逐 byte 相同：yes |
| C. 旋轉 30°（z 軸）＋縮放 2 倍 | se3 | 4.307574 | 對齊比例 1.000000 |
| C. 旋轉 30°（z 軸）＋縮放 2 倍 | sim3 | 0.000000 | 對齊比例 0.500000（期望 0.5） |

B 的 10 個種子：中位數 0.086533 m，最小 0.086434 m，最大 0.086880 m；理論值 0.05·√3 = 0.086603 m。

- RPE（MH_01，σ=5 cm，seed 0–9，`--align se3`）：每個 seed 都是 80 段、每段 1 m；RMSE 介於 0.1149～0.1382 m，
  10 個 seed 合起來的 RMS 0.1249 m。理論值：每段兩端各一份獨立雜訊，√6·0.05 = 0.1225 m。單一 seed 只有 80 段，抽樣差可到 ±10%。

V1_02_medium：

#### eval_traj.py 特性化（scripts/baseline_eval_traj.sh，2026-12-24 10:42 UTC）

- 真值：`/tmp/evo-src/test/data/V102_groundtruth.csv`（sha256 `fed415eee4431358…`，16702 筆）
- evo v1.38.3，tools 在 commit `fd139e5`

| 情境 | 對齊 | ATE RMSE [m] | 備註 |
|---|---|---|---|
| A. 真值對自己 | se3 | 0.000000 | 期望 0 |
| B. σ=5 cm 每軸，seed 0 | se3 | 0.086735 | |
| B. σ=5 cm 每軸，seed 1 | se3 | 0.086218 | |
| B. σ=5 cm 每軸，seed 2 | se3 | 0.086424 | |
| B. σ=5 cm 每軸，seed 3 | se3 | 0.086273 | |
| B. σ=5 cm 每軸，seed 4 | se3 | 0.086537 | |
| B. σ=5 cm 每軸，seed 5 | se3 | 0.086455 | |
| B. σ=5 cm 每軸，seed 6 | se3 | 0.086797 | |
| B. σ=5 cm 每軸，seed 7 | se3 | 0.086312 | |
| B. σ=5 cm 每軸，seed 8 | se3 | 0.086294 | |
| B. σ=5 cm 每軸，seed 9 | se3 | 0.086789 | |
| B. seed 0 再跑一次 | se3 | 0.086735 | 檔案逐 byte 相同：yes |
| C. 旋轉 30°（z 軸）＋縮放 2 倍 | se3 | 1.777598 | 對齊比例 1.000000 |
| C. 旋轉 30°（z 軸）＋縮放 2 倍 | sim3 | 0.000000 | 對齊比例 0.500000（期望 0.5） |

B 的 10 個種子：中位數 0.086440 m，最小 0.086218 m，最大 0.086797 m；理論值 0.05·√3 = 0.086603 m。

- RPE（同一份 seed 0 雜訊軌跡，`tools/eval_traj.py --align se3`）：75 段、每段 1 m，RMSE 0.114 m；ATE RMSE 0.0867 m。

**對照方法與容差**：
- `eval_traj.py` 是決定性的：同輸入、同 seed，輸出逐位元相同（上表「再跑一次」）。所以之後 SLAM 結果的抖動都來自 SLAM 本身，不需要替評估工具留容差。
- σ=5 cm 每軸雜訊、這份真值：ATE 落在 0.08622～0.08680 m（10 個種子的最小～最大）。工具或 evo 升級後重跑，落在這個範圍外就要查。
- Sim(3) 對 30° 旋轉＋2 倍縮放：ATE < 1 mm、尺度 0.5（±1e-6）。

**對照方法與容差（補 MH_01）**：σ=5 cm、MH_01 真值：ATE 落在 0.086434～0.086880 m。抽樣理論：N 筆的 RMS，單一 seed 的相對標準差約 1/√(6N)，MH_01 約 0.2%、V1_02 約 0.3%；兩份的 10 個 seed 範圍都和這個相符。

### 4. 資料下載（scripts/fetch_euroc.sh）

2026-12-24 poyi 開放容器連 ETH Research Collection 之後，在 repo 根目錄跑 `scripts/fetch_euroc.sh`：

| 項目 | 結果 |
|---|---|
| machine_hall.zip | 12,683,729,426 bytes，約 10 分鐘；sha256 `5ed7d07903f8d19b6c8808e2ae8a0872b281f6e34ef5497023b8ac58c3de0f6f` |
| vicon_room1.zip | 6,042,263,426 bytes；sha256 `fe73c27be6dc8ac00493b78b750d36b144daf49eea7fdf3163e934527c1b5297` |
| 兩個 sha256 | 已寫進 `scripts/euroc.sha256`；之後的下載都比對這兩個值 |
| 壓縮檔內的放法 | `<room>/<SEQ>/<SEQ>.zip`（ASL）＋同目錄的 `<SEQ>.bag`（ROS 1），外加 macOS 的 `.DS_Store` |
| MH_01_easy | 3,682 組雙目影像、36,820 筆 IMU、36,382 筆真值；解開 2.6 GB |
| V1_01_easy | 2,912 組、29,120 筆 IMU、28,712 筆真值；解開 2.1 GB |
| V1_02_medium | 1,710 組、17,100 筆 IMU、16,702 筆真值；解開 1.3 GB |
| 第二次執行 | 三段都 `[skip]`（重新驗過目錄結構） |

- 下載 vicon_room1 的中途，伺服器回了幾次 HTTP 500；curl 的 `--retry` 續傳成功，之後 sha256 與 CRC 都通過。
- 第一次解 V1_01_easy 時腳本停下：內層 zip 裡有 `__MACOSX/mav0`，被當成第二個 mav0。修正後排除 `__MACOSX/`、`._*`、`.DS_Store`（測試先紅），重跑通過。

**對照方法與容差**：資料是固定的檔案，沒有容差：sha256 必須等於 `scripts/euroc.sha256`，三段的筆數必須等於上表。

### 踩坑（原本以為 → 實際）

- **原本以為** 在 `mapfile < <(apply_patches ...)` 裡 `die` 會停下整支腳本 → process substitution 是子 shell，`exit 1` 只結束子 shell；壞 patch 沒套上，主程式照樣編完、寫了 stamp、exit 0。會 die 的函式改在主 shell 呼叫，結果放全域變數。
- **原本以為** `while read` 會讀完 CMake 的 `install_manifest.txt` → 它最後一行沒有換行，`read` 讀不到；單一檔案的清單等於空的，「安裝完整」永遠成立，刪掉安裝也照樣 skip。改成 `while IFS= read -r f || [[ -n $f ]]`。
- **原本以為** `read -r f` 會保留 `git status --porcelain` 的 ` M path` → 開頭空白被吃掉，從第 4 個字元切就少一個字（`fakelib.h` 變 `akelib.h`），每個 patch 都被當成手改。改成 `IFS= read -r`。
- **原本以為** `cmake --install` 一定覆蓋 → 目的檔時間夠新就判定 Up-to-date 跳過；改了 patch、大小不變的檔可能留著舊版。重建前照上一次的 manifest 刪掉舊檔。
- **原本以為** pytest 只會找 `tests/` → 在 repo 根目錄跑會掃進 `third_party/`，GTSAM 自帶的測試造成 119 個 collection 錯誤。加 `pytest.ini`（`testpaths = tests`）。只有在新 clone 建好第三方之後才會出現。
- **原本以為** evo 的 RPE「每 1 m」量的是真實移動 → 預設在**估測**的路徑上切段；估測有 5 cm 雜訊時幾個影格就累積 1 m 的抖動，V1_02 被切成 1767 段（每段幾十毫秒）而不是 75 段。改 `pairs_from_reference=True`，輸出加 `n_pairs`。
- **原本以為** `while read -r name rest` 會讀到鎖定檔最後一行 → 和 install_manifest 同一個坑：檔案結尾沒有換行時最後一個元件被靜默略過（自審抓到，加 `|| [[ -n $name ]]`）。
- **原本以為** `nvidia-smi` 失敗時不會有輸出 → driver 沒載入時它把錯誤訊息印在 stdout、結束碼非 0，舊版把那句話當成 GPU 型號寫進表格（自審抓到）。
- **原本以為** 換了 `LEARN_SLAM_PYTHON` 會重建 venv → 舊版只在 `.venv` 不存在時才建，結果裝進舊直譯器的 venv、stamp 卻寫新版本（自審抓到；現在版本不符就重建）。
- **原本以為** EuRoC 房間壓縮檔裡只有資料 → 它是在 Mac 上壓的：每層都有 `.DS_Store`，V1_01_easy 的內層 zip 還有一整份 `__MACOSX/mav0/`（資源分支檔）。腳本的「只能有一個 mav0」檢查擋下了它；正解是解壓縮時排除這些檔。
- **原本以為** 終端機上出現 curl 的 `HTTP error. Will retry` 就是下載失敗 → 那只是 `--retry` 在重試，下一次就續傳成功了；這時另開一個下載同一個檔案，兩個 curl 會寫同一個 `.part`（我這次犯了，刪掉 `.part` 重抓）。等前一個程序真的結束再重跑。
- **原本以為** EuRoC 還在 `robotics.ethz.ch`、一段序列一個 zip → 已搬到 ETH Research Collection（DOI 10.3929/ethz-b-000690084），一個房間一個 zip（Machine Hall 約 12.1 GB），沒有公布 checksum。
- **原本以為** 截斷的 zip 測試就能守住 CRC 檢查 → 截斷的 zip 連目錄都讀不到，不跑 CRC 也會失敗；真正要 CRC 才抓得到的是「目錄完好、別段序列的位元組壞了」。測試改成那種情況。
- **原本以為** 在 bash 單引號裡的 Python 可以寫 `\"` → 單引號裡沒有跳脫，Python 收到反斜線而語法錯誤；而且錯誤藏在 `< <(...)` 裡，腳本沒有立刻停。改用 `$(...)` 接結果。

---

## step-2：ORB-SLAM3 重建與 EuRoC 離線基線（2026-12-24）

**機器**：和 step-1 同一種雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、**沒有 GPU**），但是另一個容器實例：
`python3` 是 3.13.18，這次的 `.venv` 用它建（step-1 用 `LEARN_SLAM_PYTHON=python3.12`）；evo 與其他套件版本照
`scripts/requirements-lock.txt`，全部 pytest 都過。本段數字都在這台、`step-2` 分支上量。

### 1. 建置（scripts/setup_third_party.sh pangolin orbslam3）

| 元件 | 版本（scripts/third_party.lock） | 本地修改 |
|---|---|---|
| Pangolin | 0.9.6，`3667bb76edcc3e4111d2bee7935ce204f04026d9` | 無；CMake 參數 `BUILD_TOOLS/EXAMPLES/TESTS/PANGOLIN_PYTHON=OFF`、`CMAKE_INSTALL_RPATH=$ORIGIN` |
| ORB-SLAM3 | v1.0，`master` 的 `4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4`（2022-02-10） | `patches/orbslam3/0001`（C++17）、`0002`（bool 的 `++` 改 `= true`）、`0003`（viewer 開關）；都是 GPLv3 |

- 新 clone（`git clone -b step-2` 到 `/tmp/fresh`）跑兩次：第一次 339 s 建好兩個（Pangolin、ORB-SLAM3 含 DBoW2、g2o、詞彙檔、四支 EuRoC 範例），
  第二次 1 s，兩個都 `[skip]`、三個 patch 都 `already applied`。apt 相依事先裝好（清單在 CLAUDE.md）。
  自審改了詞彙檔的解壓位置之後，在 commit `15bf907` 再做一次新 clone（`/tmp/fresh2`）：第一次 341 s、第二次 1 s 全 `[skip]`，
  `third_party/src/orbslam3` 裡除了三個 patch 改的檔案，沒有多出任何檔案。
- 依賴重建：Pangolin 加了 `CMAKE_INSTALL_RPATH=$ORIGIN` 之後再跑一次，Pangolin 與 ORB-SLAM3 都 `[build]`（ORB-SLAM3 的鎖定行沒改，是 `deps=pangolin` 讓它重建）。
- 拿掉 patch 時（在 `/tmp/fresh`，刪掉 `third_party/src/orbslam3` 再建）：沒有 0002 → `LoopClosing.cc:985/1236/1809: use of an operand of type 'bool' in 'operator++' is forbidden in C++17`；
  沒有 0001 → `third_party/install/include/sigslot/signal.hpp:109:79: 'decay_t' is not a member of 'std'`。
- 沒有螢幕又把 viewer 打開（`LEARN_SLAM_ORBSLAM3_VIEWER=1`，`env -u DISPLAY -u WAYLAND_DISPLAY`）：載入詞彙檔、建好第一張地圖之後
  `terminate ... Pangolin X11: Failed to open X display`，exit 134，沒有存軌跡（ROADMAP G3）。

**對照方法與容差**：建置是決定性的（釘 commit、釘參數、patch 檔雜湊進 stamp）；沒改任何輸入時兩個都必須 `[skip]`。

### 2. EuRoC 基線（scripts/run_orbslam3_euroc.sh）

量法：在 repo 根目錄 `scripts/run_orbslam3_euroc.sh --runs 5 --out out/orbslam3_euroc`（預設序列 `MH_01_easy V1_02_medium`、四種模式、
每次限時 900 s），2026-12-24 12:24–14:05 UTC，共 6038 s。腳本與工具在 commit `c1ab1e2`。批次期間這台機器沒有做其他吃 CPU 的事。

- 每次執行：`LEARN_SLAM_ORBSLAM3_VIEWER=0`，`setsid timeout -k 10 900` 執行 `Examples/<模式>/<範例>`，參數是詞彙檔、
  `Examples/<模式>/EuRoC.yaml`、序列目錄、`Examples/<模式>/EuRoC_TimeStamps/<MH01|V102>.txt`、`traj`；範例照時間戳即時播放。
- 評估：`tools/eval_traj.py --est f_traj.txt --est-format orbslam3`；mono 比 `tools/euroc_cam_gt.py` 產生的 cam0 真值，
  stereo 比校正後的 cam0 真值（`--rectify-with cam1`，見下面「自審」），慣性模式比 `state_groundtruth_estimate0/data.csv`；對齊 mono `sim3`，其他 `se3`（ORB-SLAM3 論文第 VII 節的做法）。RPE 每 1 m、切在真值路徑上（step-1）。
- 覆蓋率＝`f_traj.txt` 的位姿數 ÷ 時間戳檔的影格數（MH01 3682、V102 1710）。

| sequence | mode | align / ref | runs | failed | ATE median [m] | ATE min–max [m] | RPE 1 m median [m] | coverage median | maps median | statuses |
|---|---|---|---|---|---|---|---|---|---|---|
| MH_01_easy | mono | sim3 / cam0 | 5 | 0 | 0.0239 | 0.0163–0.0298 | 0.0212 | 0.999 | 1 | ok 5 |
| MH_01_easy | stereo | se3 / cam0_rect | 5 | 0 | 0.0299 | 0.0265–0.0440 | 0.0204 | 1.000 | 1 | ok 5 |
| MH_01_easy | mono_inertial | se3 / body | 5 | 0 | 0.0458 | 0.0272–0.0698 | 0.0267 | 0.967 | 1 | ok 5 |
| MH_01_easy | stereo_inertial | se3 / body | 5 | 0 | 0.0427 | 0.0368–0.0453 | 0.0207 | 0.999 | 1 | ok 5 |
| V1_02_medium | mono | sim3 / cam0 | 5 | 0 | 0.0263 | 0.0140–0.8409 | 0.0700 | 0.944 | 1 | ok 5 |
| V1_02_medium | stereo | se3 / cam0_rect | 5 | 0 | 0.0453 | 0.0378–0.0838 | 0.0541 | 1.000 | 1 | ok 5 |
| V1_02_medium | mono_inertial | se3 / body | 5 | 0 | 0.0267 | 0.0170–0.0452 | 0.0377 | 0.886 | 1 | ok 5 |
| V1_02_medium | stereo_inertial | se3 / body | 5 | 0 | 0.0173 | 0.0162–0.0186 | 0.0345 | 0.947 | 1 | ok 5 |

每次的 ATE RMSE [m]：

| 序列 | 模式 | run1 | run2 | run3 | run4 | run5 |
|---|---|---|---|---|---|---|
| MH_01_easy | mono | 0.0240 | 0.0239 | 0.0172 | 0.0298 | 0.0163 |
| MH_01_easy | stereo | 0.0431 | 0.0271 | 0.0265 | 0.0440 | 0.0299 |
| MH_01_easy | mono_inertial | 0.0692 | 0.0272 | 0.0698 | 0.0458 | 0.0323 |
| MH_01_easy | stereo_inertial | 0.0368 | 0.0433 | 0.0427 | 0.0453 | 0.0375 |
| V1_02_medium | mono | 0.0508 | 0.0140 | 0.8409 | 0.0263 | 0.0146 |
| V1_02_medium | stereo | 0.0635 | 0.0378 | 0.0453 | 0.0435 | 0.0838 |
| V1_02_medium | mono_inertial | 0.0267 | 0.0452 | 0.0295 | 0.0170 | 0.0220 |
| V1_02_medium | stereo_inertial | 0.0186 | 0.0168 | 0.0162 | 0.0186 | 0.0173 |

上表是自審修正後，用 `--eval-only` 對同一批 40 份軌跡重算的結果（工具在 commit `15bf907`）。和批次當時印出的表相比，**只有 stereo 的 RPE 變了**：
MH_01 0.0229 → 0.0204 m、V1_02 0.0586 → 0.0541 m；批次當時的 stereo RPE 不算數（真值用錯了座標軸，見下面「自審」）。其他所有數字逐位相同。

40 次全部 `ok`（結束碼 0、有軌跡、評估成功），沒有 timeout、crash；批次結束時 `pgrep` 確認每個程序群組都空了。
每次花的時間：MH_01 197–209 s（3682 張影像、20 Hz，約 184 s），V1_02 94–100 s（1710 張，約 86 s）；多出來的時間包括載入詞彙檔（145,250,924 bytes 的文字檔）與結束時存軌跡，沒有分開量。

**和論文對照**（[ORB-SLAM3 論文](https://arxiv.org/abs/2007.11898) v2 表二，ORB-SLAM3 那幾列；論文是 10 次的中位數、單目 Sim(3)、其他 SE(3)）：

| 序列 | 模式 | 對齊 / 真值 | 本機中位數 [m] | 論文表二 [m] | 比值 |
|---|---|---|---|---|---|
| MH_01_easy | mono | sim3 / cam0 | 0.0239 | 0.016 | 1.49 |
| MH_01_easy | stereo | se3 / cam0 | 0.0299 | 0.029 | 1.03 |
| MH_01_easy | mono_inertial | se3 / body | 0.0458 | 0.062 | 0.74 |
| MH_01_easy | stereo_inertial | se3 / body | 0.0427 | 0.036 | 1.19 |
| V1_02_medium | mono | sim3 / cam0 | 0.0263 | 0.015 | 1.75 |
| V1_02_medium | stereo | se3 / cam0 | 0.0453 | 0.025 | 1.81 |
| V1_02_medium | mono_inertial | se3 / body | 0.0267 | 0.015 | 1.78 |
| V1_02_medium | stereo_inertial | se3 / body | 0.0173 | 0.014 | 1.23 |

八組都和論文同一個數量級（比值 0.74～1.81），ROADMAP 的「差一個數量級以上要寫原因」沒有觸發。stereo_inertial（最終鏈路用的模式）
在 V1_02 是 1.73 cm 對 1.4 cm。本機普遍比論文差一些的原因**沒有查**：可能的方向有機器（4 核心雲端容器，執行緒之間搶 CPU）、
次數（5 次 vs 10 次）、Pangolin 與編譯器版本；這些都是推論。

觀察（讀 `orbslam3.log`）：

- MH_01 mono_inertial 的覆蓋率低（0.671～0.973）：開頭飛機停在地上，log 反覆出現 `Not enough motion for initializing. Reseting...`、
  `IMU is not or recently initialized. Reseting active map...`（run4 重設 25 次，覆蓋率 0.671）。地圖被重設時，前面的位姿不會存進軌跡。
- V1_02 mono run3 的 ATE 0.841 m（其餘四次 0.014～0.051 m）：這次 log 有 4 次 `*Loop detected`，其他四次各 1 次。
  `Fail to track local map!` 的次數分別是 run1 62、run2 0、run3 23、run4 21、run5 0，和 ATE 沒有單純的對應（run1 62 次，ATE 0.051 m）。
  多出來的三次迴環是不是錯的迴環，**沒有查**（要看迴環的關鍵影格對，留給 step-14）。覆蓋率 0.944 和其他次一樣，所以它不算失敗，
  是一次「有軌跡、但軌跡錯得很遠」的執行；中位數不受它影響，最大值被它撐大。
- 每次 log 的「There are N maps in the atlas」都是 1（存檔時只剩一張地圖）；地圖重設看覆蓋率，不看這個數字。

### 3. cam0 真值（tools/euroc_cam_gt.py）

- **自審（`/code-review medium`）發現**：ORB-SLAM3 的 stereo 模式存的不是 cam0，而是**校正後的左相機 r1**。EuRoC.yaml 是 PinHole 雙目，
  `Settings::precomputeRectificationMaps` 會呼叫 `cv::stereoRectify(..., CALIB_ZERO_DISPARITY)`，追蹤在校正後的影像上做；
  只有 IMU_STEREO 把 R_r1_u1 併進 Tbc，純 STEREO 存的 T_w_r1 中心和 cam0 相同、軸轉了 R_r1_u1。EuRoC 上這個旋轉是 **0.62°**。
  ATE 只看位置，不受影響；RPE 的平移是在每個位姿自己的座標軸裡算，1 m 一段會差到約 1 cm。
  `euroc_cam_gt.py --rectify-with cam1` 照 OpenCV 的 Bouguet 做法算 R_r1_u1：和 OpenCV 4.6 的 `cv::stereoRectify` 本身（照 ORB-SLAM3 的呼叫方式寫的
  12 行 C++）比，差 6e-15；由 EuRoC `sensor.yaml` 算或由 ORB-SLAM3 的 `Stereo.T_c1_c2` 算，結果差 6e-15。

- 對照 ORB-SLAM3 repo 附的 `evaluation/Ground_truth/EuRoC_left_cam/MH01_GT.txt`（論文作者處理過的左相機真值）：兩邊時間戳相同的
  2910 筆，位置差最大 0.001 µm（印出來的位數）。所以我們由 `sensor.yaml` 算的相機真值，位置和論文用的一致。
  （那份檔的四元數和我們的、也和 IMU 真值的都對不上，ATE 只用位置，不影響；沒有追。）比對程式不在 repo 裡，是一次性的查證。

**對照方法與容差**（這一段取代 ROADMAP 規則 6 的初始容差，2026-12-24 寫回 ROADMAP）：

- 之後的 step 拿同一組（序列、模式）比這份基線：跑 5 次，**ATE 中位數落在上表 5 次的最小～最大之間，或和這裡的中位數相差 ≤ 1 cm，算一致**。
- 失敗次數另外比：這裡 40 次 0 次失敗，新的有任何一次失敗都要查原因。
- 依據：5 次的範圍相對中位數，stereo_inertial 是 −14%～+8%（兩段序列），stereo −16%～+85%，mono 與 mono_inertial 到 −50%～+70%，
  V1_02 mono 另有一次 32 倍的離群值。原本的「±10% 或 ±1 cm 取大者」對 stereo_inertial 合用（1 cm 已經大於它的範圍），
  對其他三種模式比單純重跑的抖動還窄，會把沒改東西的重跑判成回歸。
- 5 次的範圍本身也是抽樣：這是第一組基線，之後的 step 若在同一台機器又跑了同一組，可以把次數加上去、重算範圍。

### 踩坑（原本以為 → 實際）

- **原本以為** ORB-SLAM3 的 `-std=c++11` 只要配舊一點的函式庫就能編 → 新版 Pangolin（0.9）的標頭用了 `std::decay_t` 等 C++14/17 的東西，
  第一個 include Pangolin 的檔就停。改 C++17（patch 0001），保留 `COMPILEDWITHC11`。
- **原本以為** 改成 C++17 就好了 → `LoopClosing` 對 `bool mnFullBAIdx` 做 `++`，C++17 起是錯誤。改成 `= true`（C++11 的 `++` 對 bool 就是設成 true），
  行為不變。**原意多半是 int 計數器**：全域 BA 結束時用 `idx != mnFullBAIdx` 判斷「跑的期間有沒有開了新的一輪」，bool 只有第一次有效（讀碼推論）。
  這是行為改變，不在這一步修，排到 ROADMAP step-14。
- **原本以為** 範例程式的 RUNPATH 會讓它找到所有 Pangolin 的函式庫 → RUNPATH 只管直接依賴；`libpango_display.so.0` 要找 `libpango_windowing.so.0`
  時用它自己的 RUNPATH，而 Pangolin 安裝時清空了。症狀是建置成功、執行時 `cannot open shared object file`。Pangolin 加
  `CMAKE_INSTALL_RPATH=$ORIGIN`；`run_orbslam3_euroc.sh` 開跑前用 `ldd` 檢查（先補測試）。
- **原本以為** ORB-SLAM3 的軌跡都可以直接比 EuRoC 的 `data.csv` → mono 存的是左相機 T_w_c0，慣性模式才是 IMU 的 T_w_b
  （`src/System.cc` 的 `SaveTrajectoryEuRoC`）。相機和 IMU 差約 7 cm、跟著機體轉，SE(3) 消不掉。相機模式改比相機真值。
- **原本以為** stereo 和 mono 存的是同一個相機座標 → stereo 存的是校正後的左相機（軸轉了 0.62°）。第一版把它當 cam0 比，ATE 沒差、
  RPE 多算了約 0.25～0.45 cm（中位數），自審抓到。修正後用保存的軌跡重算，不必重跑。
- **原本以為** 同一個 `--out` 再跑一批沒關係 → 只刪要重跑的那幾次，前一批其他的 `run<i>/` 留著，彙整表會混進去（自審抓到）。現在 `--out`
  已有一批就停下；評估改了用 `--eval-only` 重算。cam0 真值每批都重新產生、寫完才改名，不會沿用半寫的檔。
- **原本以為** 詞彙檔解壓到 `Vocabulary/ORBvoc.txt.partial` 再改名就安全 → 那個 `.partial` 有副檔名，上游 `.gitignore` 不忽略它；解壓被中斷時，
  下一次跑會被「手改檢查」擋下，而它建議的 `git checkout` 刪不掉沒追蹤的檔（自審抓到）。改成解到 `third_party/build/orbslam3/` 再搬進去。
- **原本以為** ORB-SLAM3 有 `make install` → 沒有；成品寫在原始碼目錄裡（被上游 `.gitignore` 忽略）。新增 `kind=orbslam3`，用成品清單判斷完成。
- **原本以為** `--out out/orbslam3_euroc` 這種相對路徑沒問題 → 每次執行要 `cd` 進自己的資料夾（範例把軌跡存在目前目錄），進去之後相對路徑就錯了，
  第一次執行就因為找不到 log 檔而停。腳本先換成絕對路徑（先補測試）。
- **原本以為** 下載一次就會完成 → Machine Hall 下載到約 12.0 GB 時 `curl: (56) Recv failure: Connection reset by peer`；重跑 `fetch_euroc.sh`
  續傳成功，sha256 與 `scripts/euroc.sha256` 相符。這次等前一個程序結束才重跑（step-1 的坑）。
- **原本以為** 上游在 2024-07 還有更新（ROADMAP 原本的寫法）→ `master` 最後一個 commit 是 2022-02-10；`c++14_comp` 分支 2022-09-27。


## step-3：EuRoC 進 ROS 2 Jazzy，在獨立訂閱端量（2026-12-25）

**機器**：和 step-1、step-2 同一種雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、**沒有 GPU**），又是另一個容器實例
（兩步之間重建過，資料與第三方都照 repo 重新抓、重新建）。`python3` 是 3.13.18；這次 `.venv` 用
`LEARN_SLAM_PYTHON=python3.12` 建（ROS 2 Jazzy 只支援 3.12）。本段數字都在這台、`step-3` 分支上量。

#### 環境盤點（scripts/check_env.sh，2026-12-25 18:10 UTC）

| 項目 | 查法 | 結果 |
|---|---|---|
| OS | /etc/os-release | Ubuntu 24.04.5 LTS |
| Kernel | uname -r | 6.18.44-fc-v5705 |
| CPU | lscpu, nproc | Intel(R) Xeon(R) Processor @ 2.10GHz（4 個邏輯核心） |
| RAM | /proc/meminfo MemTotal | 15.7 GiB |
| Disk（repo 所在分割區） | df -h | 14G 可用 / 252G |
| GPU | nvidia-smi --query-gpu=name | 未偵測到 |
| VRAM | nvidia-smi --query-gpu=memory.total | 未偵測到 |
| NVIDIA driver | nvidia-smi --query-gpu=driver_version | 未偵測到 |
| CUDA | nvcc --version；nvidia-smi 標頭 | 未偵測到 |
| ROS 2 | $ROS_DISTRO，ls /opt/ros，third_party/opt/ros2 | jazzy（二進位包，/root/work/learn-slam/third_party/opt/ros2） |
| Gazebo | gz sim --version | 未偵測到 |
| gcc | gcc --version | gcc (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0 |
| g++ | g++ --version | g++ (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0 |
| CMake | cmake --version | cmake version 3.28.3 |
| Python | python3 --version | Python 3.13.18 |
| git | git --version | git version 2.43.0 |
| Eigen3（apt） | dpkg-query libeigen3-dev | 3.4.0-4build0.1 |
| OpenCV（apt） | dpkg-query libopencv-dev | 4.6.0+dfsg-13.1ubuntu1 |

### 1. ROS 2 Jazzy（scripts/setup_third_party.sh ros2）

- 來源：github.com/ros2/ros2 的發行 `release-jazzy-20260618`（tag → `a38203a7da336eb123122bc241f53e78d2a0284f`，當時最新的 Jazzy），
  檔案 `ros2-jazzy-20260618-linux-noble-amd64.tar.bz2`（786,964,988 bytes，sha256 `1c0a5605c75dec05f6dba5806d8b9e121acd47df4e04b2ee3e765b81a12d429c`，
  第一次下載時算的；GitHub 沒有公布 checksum）。解到 `third_party/opt/ros2`（2.8 GB）。packages.ros.org 在這台連不到（403）。
- 系統相依：照 ROS 2 文件用 rosdep（PyPI 的 rosdep，`-s` 模擬）算出 66 個 apt 套件，4 個只在 packages.ros.org 上（拿掉，理由在
  `scripts/ros2-jazzy.apt` 檔頭），補上 Ubuntu 的 `python3-catkin-pkg`。
- 驗證：talker／listener 互通；rclpy 在 python3.12 下載得起來。
- 新 clone（`/tmp/fresh3`，`1273fa9`）上 `scripts/setup_third_party.sh ros2` 兩次：第一次下載、核對、解開 2 分 8 秒；第二次
  `[skip] ros2: unpacked from 1c0a5605c75d, stamp matches, setup.bash present`，0.7 秒。之後 `source scripts/ros2_env.sh` 下 `ros2 --help` 與
  `import rclpy` 都成功。下載檔留在 `third_party/downloads/`（751 MB）。

**對照方法與容差**：釘 URL＋sha256，決定性；sha256 不符就停（不重抓）。

### 2. EuRoC 的 ROS 2 bag（scripts/convert_euroc_bag.sh，G4）

量法：`scripts/convert_euroc_bag.sh MH_01_easy V1_02_medium`：房間 zip 的 sha256 要等於 `scripts/euroc.sha256`；
`rosbags-convert 0.11.11 --dst-storage mcap --dst-typestore ros2_jazzy`；`tools/inspect_euroc_bag.py` 逐筆對照 ASL。

| 序列 | topic | 型別 | 筆數 | ASL 列數 | header.stamp − ASL [ns] | 收到 − stamp [ms]（最小／中位數／最大） |
|---|---|---|---|---|---|---|
| MH_01_easy | /cam0/image_raw | sensor_msgs/msg/Image | 3682 | 3682 | −84～44 | 29.41 / 36.07 / 89.44 |
| MH_01_easy | /cam1/image_raw | sensor_msgs/msg/Image | 3682 | 3682 | −84～44 | 25.49 / 40.10 / 82.37 |
| MH_01_easy | /imu0 | sensor_msgs/msg/Imu | 36820 | 36820 | −84～108 | −1.91 / 25.23 / 102.00 |
| V1_02_medium | /cam0/image_raw | sensor_msgs/msg/Image | 1710 | 1710 | −104～24 | 16.75 / 33.10 / 69.25 |
| V1_02_medium | /cam1/image_raw | sensor_msgs/msg/Image | 1711 | 1711 | −104～24 | 12.03 / 18.94 / 57.00 |
| V1_02_medium | /imu0 | sensor_msgs/msg/Imu | 17100 | 17100 | −104～88 | −10.16 / 15.64 / 71.32 |

- 每段序列每台相機的第一、中間、最後一張影像，像素和 ASL 的 PNG 逐 byte 相同；`/imu0` 每一筆的 6 個值和 `imu0/data.csv` 相同（最大差 0）。
- frame_id：影像 `cam0`／`cam1`，IMU **`imu4`**（VI-Sensor 的編號，不是 ASL 資料夾名 imu0）。`offered_qos_profiles` 是空的。
- 其他 topic（不對照）：MH_01 `/leica/position`（3099 筆）；V1_02 `/vicon/firefly_sbx/firefly_sbx`（9418）、`/fcu/imu`（17103）、
  `/fcu/motor_speed`（17102，型別 `asctec_hl_comm/msg/MotorSpeed`，Jazzy 沒有，rosbags 從來源複製了定義）。
- MCAP 大小：MH_01 2.67 GB、V1_02 1.25 GB；轉一段約 6 s，大部分時間在算房間 zip 的 sha256。

**對照方法與容差**：筆數相等；header.stamp 與 ASL 相差 ≤ 128 ns（半個 float64 格距，見踩坑）；IMU 值相差 ≤ 1e-9；取樣像素逐 byte 相同。
任何一項不符，轉出的 bag 不留。

### 3. wrapper（ros2/learn_slam_orbslam3）與 odometry 的語意（G6）

| 項目 | 值 | 依據 |
|---|---|---|
| 進 | `/cam0/image_raw`、`/cam1/image_raw`（雙目）、`/imu0`（慣性）；RELIABLE、VOLATILE、KEEP_LAST 100／100／2000 | `node.cpp` |
| 出 | `/learn_slam/orbslam3/odom`，`nav_msgs/Odometry`，RELIABLE、VOLATILE、KEEP_LAST 100；只發追蹤狀態 OK（2）的幀 | `node.cpp` |
| header.stamp | 該幀 cam0 影像的 header.stamp（EuRoC：曝光中點、感測器時鐘），不是算完的時刻 | `node.cpp` |
| frame_id | `orbslam3_world`：ORB-SLAM3 的地圖座標（純視覺：第一個關鍵影格的相機；慣性：IMU 初始化時改成重力對齊） | ORB-SLAM3 v1.0 |
| child_frame_id、pose | mono `cam0`＝T_w_c0；stereo `cam0_rect`＝T_w_r1；慣性 `imu0`＝T_w_b | `Track*` 回傳 T_c_w（`mCurrentFrame.mTcw`），相機模式取反矩陣；慣性用 patch 0004 的 `GetCurrentFrameImuPose()`（`Frame::GetImuPose`，含 `Settings.cc` 對校正的 Tbc 修正） |
| twist、covariance | 全部 0＝沒有估計 | `node.cpp` |
| IMU 區間 | 照 `stereo_inertial_euroc.cc` 111–113、168–176 行：幀 0 不給、幀 1 從最後一筆 ≤ t0 到 t1、之後 (t(k−1), t(k)] | `imu_window.hpp`；實跑每幀 0、11、10、10…筆 |
| 雙目配對 | header.stamp 相等；配不到的丟掉並計數（V1_02 的 cam1 多 1 張 → `unpaired_dropped` 1） | `node.cpp` |
| 地圖變更 | 每幀讀地圖 id 與 `Map::GetMapChangeIndex()`（patch 0005），變了就記進 `node_stats.json` 的 `map_changes` | `orbslam3_engine.cpp` |

### 4. 40 次批次：bag play → 節點 → 獨立訂閱端（scripts/run_ros2_euroc.sh）

量法：`scripts/run_ros2_euroc.sh`（預設：MH_01_easy、V1_02_medium × 四種模式 × 5 次，`--timeout 900`，`--idle-exit 5`），
程式版本 `82b8250`（第四批），2026-12-26 05:39～07:23 UTC，跑的時候沒有做其他吃 CPU 的事。容器 CPU 是 Intel Xeon @ 2.30GHz
（第三批時是 @ 2.10GHz：容器在兩批之間被換過，見 §7）。每次執行三個程序各自 `setsid`、各自一個 `ROS_DOMAIN_ID`，
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`；`ros2 bag play --delay 3` 只放 `/cam0/image_raw`、`/cam1/image_raw`、`/imu0`。
評估的參考與對齊和 step-2 一樣（mono：cam0、Sim(3)；stereo：校正後 cam0、SE(3)；慣性：`data.csv` 的機體、SE(3)），三種軌跡：

- **online**：訂閱端收到的每一筆（下游實際拿到的，當下的估計）。
- **最後一段**：online 從最後一次座標系變動起的部分。變動＝節點的標記（patch 0005）或相鄰兩筆差 > 0.5 m；至少要 10 筆，太短就往前取一段（`skipped_tail`）。
- **final**：節點結束時 ORB-SLAM3 存的 `f_traj.txt`（迴環、BA 之後，step-2 量的就是這種）。

| 序列 | 模式 | 失敗 | step-2 ATE [m] | final ATE [m] | online ATE [m] | 最後一段 ATE 中位數 [m]（佔收到的幾成） | 規則 6：final／最後一段／online |
|---|---|---|---|---|---|---|---|
| MH_01_easy | mono | 0 | 0.0239 (0.0163–0.0298) | 0.0243 (0.0213–0.0281) | 0.0254 (0.0188–0.0278) | 0.0254 (1.00) | 一致／一致／一致 |
| MH_01_easy | stereo | 0 | 0.0299 (0.0265–0.0440) | 0.0404 (0.0315–0.0539) | 0.0434 (0.0334–0.0515) | 0.0434 (1.00) | 一致／一致／一致 |
| MH_01_easy | mono_inertial | 0 | 0.0458 (0.0272–0.0698) | 0.0499 (0.0363–0.0621) | 1.2577 (0.3284–10.6760) | 0.0525 (0.64) | 一致／一致／不一致 |
| MH_01_easy | stereo_inertial | 0 | 0.0427 (0.0368–0.0453) | 0.0368 (0.0341–0.0486) | 0.1705 (0.0781–0.9281) | 0.0394 (0.91) | 一致／一致／不一致 |
| V1_02_medium | mono | 0 | 0.0263 (0.0140–0.8409) | 0.0156 (0.0137–0.1182) | 0.0234 (0.0221–0.8394) | 0.0177 (0.50) | 一致／一致／一致 |
| V1_02_medium | stereo | 0 | 0.0453 (0.0378–0.0838) | 0.0376 (0.0337–0.0651) | 0.1464 (0.0796–0.1817) | 0.0188 (0.18) | 一致／不一致／不一致 |
| V1_02_medium | mono_inertial | 0 | 0.0267 (0.0170–0.0452) | 0.0209 (0.0179–0.0265) | 0.7397 (0.1901–0.9456) | 0.0215 (0.77) | 一致／一致／不一致 |
| V1_02_medium | stereo_inertial | 0 | 0.0173 (0.0162–0.0186) | 0.0175 (0.0164–0.0187) | 0.4296 (0.3483–0.5737) | 0.0203 (0.50) | 一致／一致／不一致 |

| 序列 | 模式 | 收到＝發出 | coverage 最小（step-2 存檔最小） | 頻率中位數 [Hz] | 延遲中位數 [ms]（5 次的中位數） | 延遲最大 [ms]（5 次最大） | 跳動 > 0.5 m（中位數／最多） | 沒標到的跳動（最多） | 標記（中位數） |
|---|---|---|---|---|---|---|---|---|---|
| MH_01_easy | mono | 5/5 | 0.994 (0.999) | 20.01 | 18.9 | 120.9 | 0／0 | 0 | 0 |
| MH_01_easy | stereo | 5/5 | 1.000 (1.000) | 20.00 | 29.9 | 81.4 | 0／0 | 0 | 0 |
| MH_01_easy | mono_inertial | 5/5 | 0.849 (0.671) | 19.92 | 22.7 | 91.2 | 5／12 | 1 | 13 |
| MH_01_easy | stereo_inertial | 5/5 | 0.999 (0.976) | 20.00 | 32.8 | 96.8 | 1／3 | 0 | 6 |
| V1_02_medium | mono | 5/5 | 0.902 (0.936) | 20.01 | 12.0 | 57.0 | 0／2 | 1 | 2 |
| V1_02_medium | stereo | 5/5 | 0.999 (1.000) | 20.01 | 21.4 | 46.2 | 0／0 | 0 | 4 |
| V1_02_medium | mono_inertial | 5/5 | 0.915 (0.870) | 19.80 | 18.8 | 82.7 | 2／3 | 0 | 10 |
| V1_02_medium | stereo_inertial | 5/5 | 0.947 (0.947) | 20.00 | 29.5 | 76.8 | 2／2 | 0 | 8 |

- 40 次 0 次失敗；每一次訂閱端收到的筆數都等於節點發出的筆數（`node_stats.json` 的 `odom_published`），header.stamp 嚴格遞增，頻率 19.80～20.01 Hz（每組 5 次的中位數）。
- 節點收到 bag 裡的每一張影像與每一筆 IMU（`rx_cam0`＝cam0 張數），每張都處理了；V1_02 的 cam1 多 1 張、配不到，丟掉（`unpaired_dropped` 1）。
  佇列最長 2 張。沒發位姿的幀＝追蹤狀態不是 OK（多半是 NOT_INITIALIZED），所以 coverage 和 step-2 存檔的覆蓋率是同一件事。
- 追蹤一幀的時間中位數：mono 15.4、stereo 22.1、mono_inertial 16.6、stereo_inertial 25.6 ms（`node_stats.json` 的 `track_ms`）；延遲＝同一個 stamp 的 odometry 到達時間減影像到達時間，兩個都是 recorder 自己的時鐘。
- 跳動與標記：59 次超過 0.5 m 的跳動裡，51 次和標記是同一幀（時間戳相同）；有公制尺度的模式（stereo 與慣性）2 m 以上的 9 次全部在標記的同一幀。標記之後 0.1 s 以上才跳的 8 次：
  單目＋IMU 與雙目＋IMU 6 次（0.52～1.55 m，其中 4 次前 2 秒內沒有標記）、V1_02 mono 2 次（0.50 與 7.30，前者前 2 秒內沒有標記）。
  單目的位置是 ORB-SLAM3 自己的單位，沒有公制尺度（V1_02 mono 第 5 次的 Sim(3) 尺度約 0.28，7.30 約是實際的 2 m），那一次是追蹤丟失、開了新地圖之後 0.55 s 才跳，0.5 m、2 m 的門檻對單目都沒有意義。
  第三批（patch 0005 還沒數全域慣性 BA 那一次）是 71 次裡 30 次晚、13 次前 2 秒沒有標記。
- MH_01 stereo：這一批 final 中位數 0.0404 m，落在 step-2 的範圍裡；第三批是 0.0486。同一組合在這台不經 ROS 跑 15 次的範圍是 0.0283～0.0587（§7），兩批都在裡面。

**對照方法與容差**：final 與最後一段的 ATE 中位數用規則 6 比 step-2 同組合（落在 step-2 的最小～最大之間，或和中位數差 ≤ 1 cm）。
傳輸：訂閱端收到＝節點發出；coverage 和 step-2 存檔的覆蓋率比（同一台機器上的 ORB-SLAM3，初始化花幾幀是它自己的事）。

### 5. QoS 不相容（G5）

量法：`scripts/run_ros2_euroc.sh --runs 1 --seqs V1_02_medium --modes stereo_inertial --qos-mismatch`（recorder 的 durability 改成 TRANSIENT_LOCAL，
節點發 VOLATILE）。

- 節點照常發了 1620 筆（`node_stats.json` 的 `odom_published`），訂閱端 **0 筆**，狀態記成 `no_odometry`；兩邊都沒有印錯誤。
- recorder 註冊的 incompatible QoS 事件記到 1 次，`RMW_QOS_POLICY_DURABILITY`；它看到發布者宣告 RELIABLE、VOLATILE。
- 節點存的軌跡照樣 ATE 0.0173 m：只看節點這一側會判成通過。

### 6. 前幾版座標系標記與批次（沒採用，留作紀錄）

| 批次 | 程式版本 | 標記用的值 | 結果 |
|---|---|---|---|
| 第一批（40 次） | `4a6bd08` | `System::MapChanged()` | MH_01 四種模式都是 0 次標記，慣性模式的 online ATE 卻最大 18.3 m；V1_02 只標到後段的迴環 |
| 第二批（停在第 15 次） | `1f3a8c0` | 地圖 id ＋ `Map::GetMapChangeIndex()` | MH_01 單目＋IMU 一次執行標了幾百次（每次 local BA 都加），最後一段只剩幾幀、評估不出來 |
| 試跑（4 次） | `1f3a8c0` 後的工作目錄 | 地圖 id ＋ 第一個關鍵影格 ＋ `mnBigChangeIdx` ＋ `ApplyScaledRotation` 次數 | 跳動全部有標記，但串流晚 0.05～0.7 s 才跳 |
| 第三批（40 次） | `1273fa9` | 同上 | 71 次跳動有 30 次比標記晚 0.1 s 以上、13 次前 2 秒沒有標記；final 7/8、最後一段 6/8 和 step-2 一致（MH_01 stereo final 0.0486 不一致）。表在下面 |

第一批、第三批的傳輸數字和第四批同一個量級（訂閱端收到＝節點發出 40/40）。

第三批（`1273fa9`，2026-12-25 16:17～18:01 UTC，容器 @ 2.10GHz）的兩張表，原樣保留：

| 序列 | 模式 | 失敗 | step-2 ATE [m] | final ATE [m] | online ATE [m] | 最後一段 ATE 中位數 [m]（佔收到的幾成） | 規則 6：final／最後一段／online |
|---|---|---|---|---|---|---|---|
| MH_01_easy | mono | 0 | 0.0239 (0.0163–0.0298) | 0.0202 (0.0182–0.0308) | 0.0252 (0.0238–0.0328) | 0.0252 (1.00) | 一致／一致／一致 |
| MH_01_easy | stereo | 0 | 0.0299 (0.0265–0.0440) | 0.0486 (0.0359–0.0955) | 0.0487 (0.0393–0.1023) | 0.0487 (1.00) | 不一致／不一致／不一致 |
| MH_01_easy | mono_inertial | 0 | 0.0458 (0.0272–0.0698) | 0.0689 (0.0358–0.0813) | 1.3766 (0.8430–7.3314) | 0.0636 (0.63) | 一致／一致／不一致 |
| MH_01_easy | stereo_inertial | 0 | 0.0427 (0.0368–0.0453) | 0.0408 (0.0363–0.0440) | 0.3330 (0.0978–0.6605) | 0.0437 (0.91) | 一致／一致／不一致 |
| V1_02_medium | mono | 0 | 0.0263 (0.0140–0.8409) | 0.0168 (0.0143–0.0649) | 0.0242 (0.0225–0.8489) | 0.0189 (0.37) | 一致／一致／一致 |
| V1_02_medium | stereo | 0 | 0.0453 (0.0378–0.0838) | 0.0365 (0.0318–0.0659) | 0.1405 (0.0586–0.1468) | 0.0157 (0.18) | 一致／不一致／不一致 |
| V1_02_medium | mono_inertial | 0 | 0.0267 (0.0170–0.0452) | 0.0211 (0.0158–0.0319) | 0.5691 (0.2670–3.2470) | 0.0203 (0.74) | 一致／一致／不一致 |
| V1_02_medium | stereo_inertial | 0 | 0.0173 (0.0162–0.0186) | 0.0187 (0.0149–0.0244) | 0.5900 (0.3222–3.9265) | 0.0207 (0.39) | 一致／一致／不一致 |

| 序列 | 模式 | 收到＝發出 | coverage 最小（step-2 存檔最小） | 頻率中位數 [Hz] | 延遲中位數 [ms]（5 次的中位數） | 延遲最大 [ms]（5 次最大） | 跳動 > 0.5 m（中位數／最多） | 沒標到的跳動（最多） | 標記（中位數） |
|---|---|---|---|---|---|---|---|---|---|
| MH_01_easy | mono | 5/5 | 0.994 (0.999) | 20.01 | 15.1 | 93.8 | 0／0 | 0 | 0 |
| MH_01_easy | stereo | 5/5 | 1.000 (1.000) | 20.00 | 28.9 | 79.8 | 0／0 | 0 | 0 |
| MH_01_easy | mono_inertial | 5/5 | 0.856 (0.671) | 19.90 | 21.8 | 112.4 | 5／5 | 1 | 12 |
| MH_01_easy | stereo_inertial | 5/5 | 0.999 (0.976) | 20.00 | 30.8 | 113.6 | 1／2 | 0 | 3 |
| V1_02_medium | mono | 5/5 | 0.899 (0.936) | 19.78 | 12.9 | 79.6 | 2／7 | 5 | 2 |
| V1_02_medium | stereo | 5/5 | 1.000 (1.000) | 20.01 | 20.0 | 56.1 | 0／1 | 1 | 4 |
| V1_02_medium | mono_inertial | 5/5 | 0.926 (0.870) | 19.87 | 16.9 | 90.5 | 4／6 | 0 | 7 |
| V1_02_medium | stereo_inertial | 5/5 | 0.947 (0.947) | 20.00 | 27.5 | 79.0 | 2／4 | 1 | 5 |

### 7. 調查（2026-12-26，poyi：「先查清楚再合併」）

第三批之後有兩件事沒有答案：MH_01 stereo 為什麼比 step-2 偏高，慣性模式為什麼有跳動沒標到。這一段的實驗都在 Intel Xeon @ 2.30GHz 的容器上做。
一份帶計時記錄的 ORB-SLAM3 副本與分析腳本放在專案資料夾的 `step3-evidence/investigation/`，**不進 repo**。

**MH_01 stereo 偏高：是 ORB-SLAM3 每次重跑的差異，不是 ROS 2**

| 實驗 | 次數 | ATE 中位數 [m]（最小～最大） |
|---|---|---|
| step-2（2026-12-24，CPU 型號沒記下來） | 5 | 0.0299（0.0265～0.0440） |
| 不經 ROS（`run_orbslam3_euroc.sh`），和下一列一輪一輪交錯跑 | 10 | 0.0404（0.0294～0.0578） |
| 經 ROS（`run_ros2_euroc.sh`，final），交錯跑 | 10 | 0.0444（0.0353～0.0518） |
| 經 ROS，`ros2 bag play --rate 0.5`（半速） | 5 | 0.0433（0.0349～0.0509） |
| 不經 ROS，連跑（`--runs 15`，`out/orbslam3_mh01_stereo15`） | 15 | 0.0415（0.0283～0.0587） |

- 交錯跑的兩組差別不顯著（Mann–Whitney U，p＝0.24）；step-2 的 5 次和這台不經 ROS 的 15 次也不顯著（p＝0.27）。
- 半速沒有變好：不是 CPU 來不及處理。
- step-3 量過的 65 次 MH_01 stereo（經與不經 ROS）都沒有迴環（log 沒有 `Loop detected`），ATE 全是累積的漂移，所以每次差很多；step-2 那 5 次剛好有 3 次在低的那一邊。
- 第三批時的容器（@ 2.10GHz）上，不經 ROS 5 次和經 ROS 10 次（不是交錯跑）的差別是 p＝0.028。這可能是那台機器或那段時間的差異，沒有再查。

**沒標到的跳動：IMU 初始化會搬兩次地圖，patch 0005 原本只數第一次**

- 方法：在 ORB-SLAM3 副本的 `LocalMapping::InitializeIMU`、`ScaleRefinement`、`LoopClosing::CorrectLoop`、全域 BA 結尾印出「追蹤執行緒當時處理到哪一幀」，
  跑 MH_01、V1_02 × mono_inertial、stereo_inertial 各 3 次與 V1_02 stereo 3 次，把每次跳動對上事件。
- 結果：IMU 初始化先 `ApplyScaledRotation`（有數），接著全域慣性 BA 算完、用結果換掉每個關鍵影格的位姿（沒數），兩者相隔 0.05～0.85 s。
  1.2～22 m 的大跳動都在第二次之後 1 幀。迴環修正與全域 BA 都在事件後 1 幀就標到，V1_02 stereo 的迴環沒有超過 0.5 m 的跳動。
- 另一種：IMU 初始化失敗（`Not enough motion for initializing. Reseting...`）時，地圖重設前 1 幀會先發出一筆錯的位姿（1.7 m），標記在重設之後。
- 在副本裡也數第二次，同樣 12 次慣性執行：45 次跳動有 38 次落在標記的同一幀，沒有前 2 秒標不到的（之前 28 次裡 17 次、2 次標不到）。
  剩下 7 次都是單目＋IMU、1.3 m 以內、晚 0.3～1.5 s，原因沒追。
- 修法放進 patch 0005（`82b8250`，先補測試），第四批（§4）就是用它跑的。

### 踩坑（原本以為 → 實際）

- **原本以為** 照 ROS 2 文件用 apt 從 packages.ros.org 裝 → 這台連不到（403）。改用 github.com/ros2/ros2 的官方二進位包（`kind=archive`，URL＋sha256 釘住），
  系統相依用 rosdep 算出、寫成 `scripts/ros2-jazzy.apt`。第一次下載在中途 `Connection reset by peer`，用 `curl -C -` 續傳。
- **原本以為** `python3` 就是 Ubuntu 24.04 的 3.12 → 這台的 `python3` 是 3.13（alternatives），rclpy 只有 3.12 的二進位：`No module named 'rclpy._rclpy_pybind11'`。
  `scripts/ros2_env.sh` 在 `python3` 不是 3.12 時放一個 python3.12 的連結在 PATH 前面；`.venv` 用 `LEARN_SLAM_PYTHON=python3.12` 重建。
  step-2 的數字是在 3.13 的 venv 量的（evo 與 numpy 都是純數值計算，推論不影響 ATE）。
- **原本以為** 可以在 `set -u` 的腳本裡直接 `source setup.bash` → `COLCON_TRACE: unbound variable`。`ros2_env.sh` 在 source 前後關、開 `-u`。
- **原本以為** ASL 的 `data.csv` 與 bag 的 header.stamp 逐 ns 相同 → 第一次真轉檔兩段序列全部判不符：ASL 的時間戳經過 float64，差最多 108 ns
  （1.4e18 ns 附近的 float64 格距是 256 ns）。容差定成 128 ns，先補測試。
- **原本以為** Mechazo11 的 `jazzy` 分支能直接用（決策 3 的首選）→ 讀碼（`0ab45b1`）：只有單目節點、`Tcw` 算完不發任何 topic、Python 端讀 PNG 檔再發、
  時間戳走另一個 topic、QoS depth 1、自帶改過的 ORB-SLAM3、強制開 Pangolin。改走決策 3 的第三選項：自寫薄 wrapper，連 step-2 那一份 ORB-SLAM3。
- **原本以為** 慣性模式的 IMU 位姿可以自己用設定檔的 `IMU.T_b_c1` 乘 → `Settings.cc` 在雙目＋IMU 且要校正時把 Tbc 換成 `Tbc * T_r1_u1⁻¹`（0.62°）。
  改用 ORB-SLAM3 自己的 `Frame::GetImuPose()`（patch 0004 的唯讀函式）。
- **原本以為** 節點閒置時先 `rclcpp::shutdown()` 再處理佇列沒關係 → worker 之後的 publish 丟例外。改成先標記串流結束、等 worker 處理完再 shutdown。
- **原本以為** `System::MapChanged()` 會告訴我座標系換了 → 它只讀 `mnBigChangeIdx`（迴環、全域 BA），IMU 初始化不改它；第一批 MH_01 慣性模式 online ATE 最大 18 m、標記 0 次。
- **原本以為** 改讀 `Map::GetMapChangeIndex()` 就涵蓋 IMU 初始化 → 它也涵蓋每一次 local BA（`Optimizer.cc`），一次執行標了幾百次。第二批停在第 15 次重來。
  patch 0005 改成數四個值：地圖 id、地圖的第一個關鍵影格（單目＋IMU 在初始化前會把地圖清掉重來，MH_01 一次試跑 6 次）、`mnBigChangeIdx`、
  新加在 `Map::ApplyScaledRotation` 的計數器。先補測試（`test_orbslam3_patch_0005_reports_world_frame_changes_not_every_local_ba`）。
- **原本以為** 標記的那一幀就是串流換座標系的那一幀 → 第三批 40 次裡，有標記的跳動最多晚 0.75 s（15 幀）。
  從標記切的最後一段混進舊座標的幾幀，MH_01 單目＋IMU 的 ATE 0.60 m（存檔 0.05 m）；改成標記與跳動都切（`--split-at-jumps`）。
  當時推論是「追蹤要重新對上地圖點才換過去」，**這個推論錯了**：調查（§7）量到 IMU 初始化會搬兩次地圖，第二次（全域慣性 BA 換掉關鍵影格位姿）沒數到。
- **原本以為** 殘留檢查用「命令列含輸出資料夾」就夠 → 我自己另一個在看 log 的 shell 也含那個路徑，乾淨的批次被判成有殘留。改成只認節點與 recorder（先補測試）。
- **原本以為** 這一步不會再踩「背景在跑時改腳本」→ 又踩了兩次：`setup_third_party.sh` 在背景重建時改它（`line 392: ocal: command not found`），
  試跑時改 `run_ros2_euroc.sh`（最後彙整那段 `syntax error`）。已寫進 CLAUDE.md。

### 驗收（ROADMAP step-3，2026-12-26 改寫後的標準；第四批的數字）

poyi 看過照字面的結果與調查後，同意把前兩條改成下面的寫法（改寫前的結果留在下一張表）。

| 標準 | 結果 |
|---|---|
| 傳輸：每次收到＝發出、stamp 嚴格遞增、頻率與延遲有統計；coverage ≥ step-2 存檔覆蓋率最小值 − 0.05 | 通過：40/40 收到＝發出；coverage 最小值 0.849～1.000，8 組都夠（最接近的 V1_02 mono 0.902 對 0.886） |
| 精度：存檔軌跡、佔 30% 以上的最後一段照規則 6 比 step-2（MH_01 stereo 用 15 次的 0.0283～0.0587 m）；雙目與慣性模式 2 m 以上的跳動落在標記那一幀 | 通過：存檔 8/8；最後一段 7/7（V1_02 stereo 只佔 18%，不比）；跳動 9/9 |
| 不相容 QoS 收到 0 筆並記成坑 | 通過（§5） |
| 決策 3 | 第三選項：自寫薄 wrapper |

### 驗收（照改寫前的字面；第四批的數字）

| 標準 | 結果 |
|---|---|
| 訂閱端收到的筆數 ≥ 影像幀數的 95%，頻率與時間戳單調性有統計 | **照字面沒過**：MH_01 mono_inertial（最小 0.849）、V1_02 mono（0.902）、mono_inertial（0.915）、stereo_inertial（0.947）低於 95%。傳輸本身 40/40 收到＝發出；少的是 ORB-SLAM3 追蹤還沒 OK 的幀，step-2 存檔的覆蓋率也一樣低（0.671、0.936、0.870、0.947）。頻率與單調性有統計，全部單調 |
| 訂閱端記錄的軌跡 ATE 與 step-2 同組合的中位數差異在規則 6 容差內 | **照字面沒過**：收到的全部（online）3/8 組一致（慣性模式在 IMU 初始化前後換座標系，G16）。存檔 8/8、最後一段 7/8 一致；V1_02 stereo 的最後一段只佔 18%，比存檔還準（0.0188 對 0.0376） |
| 刻意把 recorder 改成不相容 QoS，確認收到 0 筆，記成坑 | 通過（§5；教學頁 §7 與常見錯誤） |
| 觸發條件（決策 3）沒達成就照後備走，並在基線段落記錄 | 首選（Mechazo11）讀碼後不能用，後備（suchetanrs Docker、Humble）要 Docker 且 Humble 2027-05 EOL，走決策 3 的第三選項：自寫薄 wrapper（ROADMAP 決策 3 已記） |

### 沒驗到的

- **工作站上的數字**：全部在雲端容器量；Ubuntu 24.04 原生的 apt 版 ROS 2 也沒試（這台連不到 packages.ros.org）。
- **還沒標準的跳動**（第四批）：慣性模式 6 次 0.52～1.55 m 的跳動比標記晚 0.1 s 以上（4 次前 2 秒沒有標記）；IMU 初始化失敗時地圖重設前那一筆錯的位姿；
  V1_02 mono 的 2 次（其中 7.30 單位那次在追蹤丟失之後 0.55 s）。原因都沒追，排到 step-17。
- MH_01 stereo 經 ROS 是不是真的多一點：交錯 10＋10 次差別不顯著（p＝0.24），但在 @ 2.10GHz 那台、非交錯時是 p＝0.028，沒有再查。
- step-2 用的 CPU 型號沒記下來，step-3 中途容器也被換過一次（@ 2.10GHz → @ 2.30GHz）；兩台的數字沒有分開重量。
- 延遲在別的 RMW（例如 CycloneDDS）或跨機器時的表現沒量；這裡全部是 Jazzy 預設的 Fast DDS、同一台、`LOCALHOST` discovery。
- `docs/step03.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。
