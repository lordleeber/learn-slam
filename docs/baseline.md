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

## step-4：PX4 v1.17.0 SITL ＋ Gazebo Harmonic，自建雙目＋IMU 機體，GPS 飛行基線（2026-12-26）

**機器**：和 step-3 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、**沒有 GPU**，所有相機畫面都是 Mesa 的軟體算圖）。
poyi 2026-12-24 決定基線記錄在這台（「就紀錄你的環境的數據就可以了」）；ROADMAP 原本寫 step-4 起要在 GPU 工作站跑，這段數字不是工作站的。
本段數字都在這台、`step-4` 分支上量（批次版本 `789f3d9`）。

#### 環境盤點（scripts/check_env.sh，2026-12-26）

| 項目 | 查法 | 結果 |
|---|---|---|
| OS | /etc/os-release | Ubuntu 24.04.5 LTS |
| Kernel | uname -r | 6.18.44-fc-v5705 |
| CPU | lscpu, nproc | Intel(R) Xeon(R) Processor @ 2.10GHz（4 個邏輯核心） |
| RAM | /proc/meminfo MemTotal | 15.7 GiB |
| Disk（repo 所在分割區） | df -h | 19G 可用 / 252G |
| GPU | nvidia-smi --query-gpu=name | 未偵測到 |
| VRAM | nvidia-smi --query-gpu=memory.total | 未偵測到 |
| NVIDIA driver | nvidia-smi --query-gpu=driver_version | 未偵測到 |
| CUDA | nvcc --version；nvidia-smi 標頭 | 未偵測到 |
| ROS 2 | $ROS_DISTRO，ls /opt/ros，third_party/opt/ros2 | jazzy（二進位包，/root/work/learn-slam/third_party/opt/ros2） |
| Gazebo | gz sim --version | Gazebo Sim, version 8.16.0 |
| gcc | gcc --version | gcc (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0 |
| g++ | g++ --version | g++ (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0 |
| CMake | cmake --version | cmake version 3.28.3 |
| Python | python3 --version | Python 3.13.18 |
| git | git --version | git version 2.43.0 |
| Eigen3（apt） | dpkg-query libeigen3-dev | 3.4.0-4build0.1 |
| OpenCV（apt） | dpkg-query libopencv-dev | 4.6.0+dfsg-13.1ubuntu1 |

### 1. 第三方（scripts/setup_third_party.sh，新的 `kind=source`）

| 元件 | 版本（tag → commit） | 怎麼來、怎麼建 |
|---|---|---|
| PX4-Autopilot | v1.17.0 → `d6f12ad1`（`v1.17.0^{}`，ROADMAP 釘的那一個） | `kind=source submodules=recursive`：39 個子模組（含巢狀）都在它記錄的 commit，`--depth 1` 抓，第一次約 1 分鐘、1.8 GB；`scripts/build_px4_sitl.sh` 用 `make px4_sitl_default` 在它自己的樹裡編（這台 1 分 7 秒） |
| PX4 的 Python 建置工具 | PX4 `Tools/setup/requirements.txt` 原樣 → `scripts/requirements-px4-lock.txt`（51 個，python3.12 凍結） | `kind=pip venv=px4-venv`：自己一個 venv（`third_party/opt/px4-venv`），不放進 evo 的 `.venv`。**我裝之前沒先問 poyi**；poyi 2026-12-26 說留著 |
| Gazebo Harmonic | gz-harmonic 1.0.0-1~noble、gz-sim 8.16.0、gz-transport 13.7.1、gz-rendering 8.3.0、sdformat 14.9.0 | apt，照 PX4 `ubuntu.sh` 的模擬那段（`scripts/px4-gz.apt`）。packages.osrfoundation.org 原本被這台的網路擋，poyi 2026-12-26 加進白名單後裝（他選「照 PX4 安裝腳本裝」）。apt 走 HTTPS 代理要一行 `Acquire::https::packages.osrfoundation.org::Proxy` |
| px4_msgs | `release/1.17` 的頂端 → `86d8239e`（2026-12-26） | `scripts/build_px4_msgs.sh`，純 CMake（發行包沒有 colcon），約 4 分鐘 |
| Micro-XRCE-DDS-Agent | v2.4.3 → `73622810`（PX4 文件給 Jazzy 的版本；PX4 的 client 是 v2，不能配 Agent v3） | `kind=cmake prefix=xrce_agent`：superbuild 自己抓 Fast DDS 2.14.8，裝在 `third_party/opt/xrce_agent`，不放進 `third_party/install/`，免得蓋掉 ROS 2 的 Fast DDS |
| ros_gz | 1.0.25 → `b87d7523`，以及 gz_tools_vendor 0.0.8、gz_msgs_vendor 0.0.8、gz_transport_vendor 0.0.11、actuator_msgs 0.0.1、gps_umd 4.1.0、marine_msgs 2.1.0、vision_msgs 4.1.1（都是 ROS Jazzy `distribution.yaml` 的發行版本） | ROS 2 發行包裡沒有 ros_gz（只有 gz_cmake/math/utils 三個 vendor），`scripts/build_ros_gz.sh` 照順序用純 CMake 編 9 個套件；三個 gz vendor 找到系統的 Gazebo，不自己編（"Skipping vendor package build ... already satisfied"）。約 8 分鐘 |

**對照方法與容差**：釘 commit（或 URL＋sha256），決定性；第二次跑全部 `[skip]`。新 clone 從零重建的結果在 §6。

### 2. 機體與 airframe（sim/models/x500_stereo，patches/px4/0001，G10、G13、G14）

- 以 PX4 的 `x500` 為基底（`<include merge="true">`），加 `stereo_link`（base_link 前 0.12 m、上 0.242 m，PX4 `x500_mono_cam` 放相機的位置）。
- **雙目**：左右兩顆灰階（L8）640×480、20 Hz、水平視角 90°，基線 **0.12 m**（左 +y、右 −y），同一朝向；影像高斯雜訊 stddev 0.007。
  topic `/stereo/left|right/image_raw`、`camera_info`。
- **SLAM 用的 IMU**（`vio_imu`，200 Hz，在 stereo_link 上，G10）：雜訊取 EuRoC 的 ADIS16448 標定（Kalibr）：
  陀螺儀 1.6968e-4 rad/s/√Hz、隨機漫步 1.9393e-5 rad/s²/√Hz；加速度計 2.0e-3 m/s²/√Hz、3.0e-3 m/s³/√Hz。
  Gazebo 要的是每筆的 stddev（密度 × √頻率）與 Gauss-Markov 偏差（stddev、相關時間）：相關時間 1000 s，偏差 stddev ≈ σ_rw·√(τ/2)。
  陀螺儀 stddev 0.0024 rad/s、偏差 4.34e-4 rad/s；加速度計 0.0283 m/s²、0.0671 m/s²。
- PX4 自己仍用 x500_base 的 `imu_sensor`（250 Hz，IIM42653 的白雜訊，**沒有偏差**），所有 x500 機體都一樣。
- **沒有** OdometryPublisher（G13）；真值用 PosePublisher 發 `/model/x500_stereo_0/pose`（100 Hz）。
- airframe `4090_gz_x500_stereo`：設 `PX4_SIM_MODEL=x500_stereo` 再 source `4001_gz_x500`（照上游 `4002_gz_x500_depth` 的寫法），
  用 patch 加進 PX4（BSD-3，`patches/px4/0001`），不改 `third_party/src/px4`。

### 3. 流程（scripts/run_sitl_gps_square.sh、tools/px4_square_flight.py）

每次：MicroXRCEAgent（自己的 UDP port）→ `gz sim -s -r --headless-rendering`（腳本自己起，PX4 用 `PX4_GZ_STANDALONE=1`，因為沒有螢幕時相機要 EGL 的
`--headless-rendering`，PX4 的 `px4-rc.gzsim` 不會帶）→ PX4（airframe 4090、`ROS_DOMAIN_ID` 與 port 各自一份、工作目錄每次全新）→
`px4-param set NAV_DLL_ACT 0` → ros_gz bridge → `ros2 bag record`（MCAP）→ 飛行節點：offboard 起飛到 5 m、20 m 方形、`NAV_LAND`、
落地並解除武裝後結束 → 依序 SIGINT 錄影、PX4、agent，每個 process group 都要消失。`GZ_PARTITION`、`GZ_IP=127.0.0.1` 讓 Gazebo 的 topic 不出本機。
世界原點：`default.sdf` 的 spherical_coordinates（47.397971057728974, 8.546163739800146, 0），同樣交給 PX4（`PX4_HOME_*`）。

### 4. 驗收批次：Gazebo 連跑 3 次（`789f3d9`，2026-12-26 15:07～15:12 UTC）

全部自動完成並退出，`pgrep: no process left behind`。一次 bag 約 455 MB（35705 / 35322 / 35304 則訊息）。

**PX4 在 GPS 模式下對 Gazebo 真值的誤差**（`tools/sitl_gps_report.py`）。範圍從離地（切進 OFFBOARD 之後、真值高於起點 0.5 m）到切進 AUTO_LAND（開始降落），都從 vehicle_status 與真值判斷；
估計與真值都取自 PX4 自己的 ULog（`vehicle_local_position` 與 `vehicle_local_position_groundtruth`，後者是 GZBridge 轉來的 Gazebo 位姿），
同一個 PX4 時鐘（lockstep，等於 Gazebo 時間）；真值從世界原點搬到 EKF 原點（PX4 MapProjection）再比。最後一欄是另一個算法：bag 裡的
`/model/x500_stereo_0/pose` 與 bag 裡的 `vehicle_local_position`，用錄到的時間對齊。單位 m，即時倍率是 Gazebo 秒 ÷ 牆鐘秒。

| 次 | 狀態 | 牆鐘 [s] | 即時倍率 | 範圍 [Gazebo s] | 水平中位數 | 水平 p95 | 水平最大 | 垂直中位數 | 垂直最大 | bag 算法 水平中位數 / 最大 |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | ok | 93 | 0.48 | 17.2 | **0.63** | 1.27 | **1.34** | 0.09 | 0.28 | 0.62 / 1.38 |
| 2 | ok | 99 | 0.45 | 17.0 | **0.61** | 1.23 | **1.30** | 0.08 | 0.25 | 0.60 / 1.34 |
| 3 | ok | 105 | 0.41 | 16.9 | **0.65** | 1.30 | **1.36** | 0.06 | 0.25 | 0.63 / 1.38 |

- 誤差幾乎都是**時間差**：水平誤差和速度的相關係數 0.96，慢的時候（< 0.5 m/s）中位數只有 0.01～0.03 m，> 3 m/s 時約 1.0 m，最大值都在 10.4 m/s 那段（20 m 的邊，
  MPC 預設最大水平速度 12 m/s）。把估計的時間整體挪 0.112～0.120 s 再比，中位數降到 0.11～0.14 m、最大 0.43～0.47 m：估計比 ULog 的真值**早**約 0.12 s。
  兩種算法（ULog 同一時鐘、bag 用錄到的時間）都看得到，所以不是 bag 或 DDS 的時間戳造成的。原因沒查（可能是 GZBridge 給真值或感測器蓋時間戳的方式），排到 step-5
  （讀 `GZBridge.cpp` 時間戳那項，G8）。**基線照 ROADMAP 記的是沒挪時間的數字**。

**雙目與 IMU 的實際頻率和時間戳**（header.stamp，Gazebo 時間；三次分開列）。延遲＝錄到那一刻的 `/clock` − 訊息的 stamp，單位 ms（Gazebo 時間）。

| topic | 筆數 | 頻率 [Hz] | 中位數間隔 [s] | 最大間隔 [s] | 嚴格遞增 | 延遲中位數 | 延遲最大 |
|---|---|---|---|---|---|---|---|
| `/stereo/left/image_raw` | 771 / 760 / 760 | 20.000 / 19.999 / 20.001 | 0.050 / 0.052 / 0.048 | 0.052 / 0.052 / 0.052 | 全部 | 49.1 / 49.5 / 49.6 | 54.4 / 53.6 / 54.6 |
| `/stereo/right/image_raw` | 771 / 761 / 760 | 20.010 / 20.006 / 20.007 | 0.050 / 0.050 / 0.048 | 0.052 / 0.052 / 0.052 | 全部 | 52.0 / 52.0 / 52.0 | 56.0 / 56.0 / 56.0 |
| `/stereo/imu` | 7715 / 7617 / 7606 | 199.990 / 200.000 / 200.005 | 0.004 / 0.004 / 0.004 | 0.008 / 0.008 / 0.008 | 全部 | 0.8 / 0.9 / 1.0 | 4.0 / 4.0 / 4.0 |

- 以 Gazebo 時間算，相機正好 20 Hz、IMU 200 Hz，沒有掉格（最大間隔 0.052 s、0.008 s 是一個步長 0.004 s 的抖動）；軟體算圖拖慢的是牆鐘
  （即時倍率 0.42～0.48），不是 Gazebo 時間裡的頻率。
- 影像的 stamp 是拍攝時刻，錄到時 `/clock` 已經往前約一格（左 49 ms、右 52 ms）；IMU 只晚約 1 ms。
- **PX4 經 uXRCE-DDS 發出的時間戳不是 Gazebo 時間**：被換算成 agent 的時鐘（epoch），而且 Gazebo 比牆鐘慢時會漂。
  `vehicle_local_position.timestamp` − 錄到的牆鐘：+0.02 → -7.88 / -0.05 → -8.65 / -0.09 → -8.75 s（開始 → 結束）；每次有 1 / 0 / 1 筆一開始還沒換算（PX4 開機時間，約 24 s）。
  所以飛行節點用本機的單調時鐘，GPS 誤差用 ULog。

### 5. 先用 PX4 內建的 SIH 驗證流程（`--sim sih`，沒有 Gazebo）

Gazebo 還沒裝好時，同一支腳本用 PX4 內建的 SIH 四軸（airframe 10040）連跑 3 次都成功（49、56、55 s，`2aa64dd`）。SIH 沒有相機也沒有真值，只證明
起飛、方形、降落、收尾那條流程；測試 `tests/test_run_sitl_gps_square.py` 也用它（約 1 分鐘）。

### 6. 新 clone 從零重建（/tmp/fresh4，`789f3d9`，2026-12-26）

同一台機器（Gazebo 已用 apt 裝好），新 clone 上照 README 的順序從零重建，再跑一次 Gazebo 飛行：

| 步驟 | 時間 |
|---|---|
| `LEARN_SLAM_PYTHON=python3.12 scripts/setup_third_party.sh ros2 px4py px4 px4_msgs xrce_agent gz_tools_vendor … ros_gz`（下載 ROS 2 二進位包 751 MB、PX4 與 39 個子模組、編 XRCE agent 與它的 Fast DDS） | 660 s |
| `scripts/build_px4_sitl.sh --require-gz` | 197 s |
| `scripts/build_px4_msgs.sh` | 457 s |
| `scripts/build_ros_gz.sh` | 442 s |
| 第二次 `setup_third_party.sh`（同一組元件） | 6 個全部 `[skip]` |
| `scripts/run_sitl_gps_square.sh --sim gz --runs 1` | `status ok`（89 s），`pgrep: no process left behind` |

這次的 GPS 水平誤差（自審後的報告工具）：中位數 0.63 m、最大 1.38 m，和 §4 的三次一致。

- 自審（PR #4）之前的版本從切進 OFFBOARD 就開始算，包含解鎖與馬達起轉的約 3.8 s（誤差 2 cm 上下），中位數算成 0.45 m；改從離地算之後是上表。

### 踩坑（原本以為 → 實際）

- **原本以為** Gazebo 可以照 PX4 `ubuntu.sh` 直接裝 → packages.osrfoundation.org 被這台的網路設定擋（403），Ubuntu 官方套件也沒有 Gazebo。poyi 加了白名單；
  apt 的 http 來源不走代理（`Could not resolve`），改用 https 來源加一行 apt 的代理設定。
- **原本以為** ROADMAP 寫的 `/fmu/out/vehicle_local_position` 就是 topic 名 → PX4 v1.17 會在訊息版本 > 0 時加 `_v<N>`：實際是 `/fmu/out/vehicle_local_position_v1`、
  `/fmu/out/vehicle_status_v1`（`MESSAGE_VERSION`）。飛行節點照訊息的 `MESSAGE_VERSION` 組 topic 名（`px4_topic()`）。
- **原本以為** PX4 的寫入端 QoS 是 VOLATILE（step-3 的經驗）→ v1.17 的 `uxrce_dds_client/utilities.hpp`：寫入端 BEST_EFFORT＋TRANSIENT_LOCAL，讀取端 BEST_EFFORT＋VOLATILE。
  節點兩邊都用 BEST_EFFORT＋VOLATILE（和兩邊都相容）。
- **原本以為** `PX4_PARAM_NAV_DLL_ACT=0` 就能關掉「沒有地面站就不給解鎖」→ rcS 在 airframe 之前套用環境變數，而 0 正好是預設值；x500 的 airframe 接著
  `param set-default NAV_DLL_ACT 2`，結果還是 2（`Preflight Fail: No connection to the GCS`）。改成 PX4 起來後 `px4-param set NAV_DLL_ACT 0`。
- **原本以為** PX4 會自己起 Gazebo → 自己起的世界沒有 `--headless-rendering`，在沒有螢幕的機器上相機出不了圖；改成腳本起世界、PX4 `PX4_GZ_STANDALONE=1`。
  另外 `px4-rc.gzsim` 只在工作目錄或上一層找 `gz_env.sh`（找不到時世界路徑是 `/default.sdf`），腳本自己 source 它。
- **原本以為** PX4 經 DDS 發出的時間戳是 Gazebo 時間 → 是 agent 的牆鐘，還會漂（§4）。第一次 Gazebo 試飛時任務的計時用它，PX4 時間在 96 s 裡落後 10 s；改用本機單調時鐘。
- **原本以為** 自己寫的新測試不會碰到 repo 的 `.venv` → 一個測試的鎖定檔只有 pip 那一行、沒設 `LEARN_SLAM_VENV`，`setup_third_party.sh` 用 3.13 把 `.venv` 重建成空的。
  用 `LEARN_SLAM_PYTHON=python3.12 scripts/setup_third_party.sh evo` 補回；測試的 fixture 現在一律設 `LEARN_SLAM_VENV`。
- **原本以為** ros_gz 只要它自己 → `ros_gz_bridge` 還要 actuator_msgs、gps_msgs、marine_acoustic_msgs、vision_msgs 與 gz_tools_vendor，發行包都沒有。

### 驗收（ROADMAP step-4）

| 標準 | 結果 |
|---|---|
| 腳本連續跑 3 次都自動完成並退出，`pgrep` 無殘留 | 通過：3/3 `status ok`，`pgrep: no process left behind` |
| PX4 在 GPS 模式下 `vehicle_local_position` 對 Gazebo 真值的水平誤差統計（中位數、最大）記錄成基線 | 已記錄：中位數 0.63 / 0.61 / 0.65 m、最大 1.34 / 1.30 / 1.36 m（§4；誤差主要是約 0.12 s 的時間差，原因排 step-5） |
| 雙目影像、IMU 的實際頻率、時間戳與 Gazebo 模擬時間的關係記錄下來 | 已記錄：20.0 Hz、200.0 Hz（Gazebo 時間），嚴格遞增；影像 stamp 比錄到時的 `/clock` 晚約 50 ms、IMU 約 1 ms；PX4 經 DDS 的時間戳是 agent 牆鐘並會漂（§4） |

### 沒驗到的

- **工作站與 GPU**：全部在沒有 GPU 的雲端容器、軟體算圖下量；即時倍率只有 0.42～0.48。有 GPU 時的即時倍率、相機頻率是否還準，沒量。
- **約 0.12 s 的時間差從哪來**：沒查（§4），排 step-5。
- 只飛了 3 次、一種速度（PX4 預設，最高 10.5 m/s）、一個世界（`default.sdf`，沒有紋理，之後 SLAM 用的場景要另外做）。
- 雙目的內外參只寫在模型裡，沒有用標定工具驗；`camera_info` 有錄但沒檢查內容。
- bag 給 step-16 離線重播用，重播本身沒試。
- `docs/step04.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-5：完美視覺：Gazebo 真值走 EKF2 外部視覺，關 GPS 定點（2026-12-26）

**機器**：和 step-4 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）。這一步的機體 `x500_vision` 沒有相機，Gazebo 不用算圖、不帶 `--headless-rendering` 起，模擬大約跑在即時速度（一趟起飛＋定點 60 s＋降落約 95 s 牆鐘）。
本段數字都在 `step-5` 分支上量；驗收、反例、飛行中關 GPS 都是自審修正後的最終程式 `1f65e09`（2026-12-26 17:17～17:31 UTC）。

### 1. 讀碼（PX4 v1.17.0，G8、G13）

| 問題 | 原始碼 | 結論 |
|---|---|---|
| 真值訊息的座標系 | `simulation/gz_bridge/GZBridge.cpp` `odometryCallback` | `pose_frame` NED（Gazebo ENU 的 (y, x, −z)，原點是 Gazebo 世界原點）；`velocity_frame` BODY_FRD；變異數取 Gazebo 訊息的 covariance（OdometryPublisher 沒設雜訊時是 0） |
| 真值訊息的時間戳 | 同上 | `timestamp_sample = timestamp = hrt_absolute_time()`，GZBridge 收到的那一刻；lockstep SITL 裡就是那筆位姿的模擬時間 |
| EKF2 怎麼用這個時間戳 | `ekf2/EKF/estimator_interface.cpp` `setExtVisionData` | 放進緩衝區的時間 = `timestamp_sample − EKF2_EV_DELAY − EKF 週期的一半`；所以這裡 `EKF2_EV_DELAY` 要是 0（預設也是 0） |
| GZBridge 什麼時候訂真值 | `GZBridge.cpp`、`parameters.c` | `SIM_GZ_EN_ODOM` 預設 1：一定訂 `/model/<機體名>/odometry_with_covariance`。機體有 OdometryPublisher 就會發到 `vehicle_visual_odometry`（G13） |
| `failure gps off` 誰處理 | `systemcmds/failure/failure.cpp`、`simulation/simulator_mavlink`、`commander/failure_detector/FailureInjector.cpp` | 要 `SYS_FAILURE_EN 1` 才送；送出 `VEHICLE_CMD_INJECT_FAILURE` 後等 1 s 的回應。GPS 故障只有 `SimulatorMavlink`（Gazebo Classic）處理；GZBridge 不處理，FailureInjector 只管馬達 |

### 2. step-4 的 0.12 s：EKF2_GPS_DELAY（G8）

`setGpsData` 一樣把 GPS 的時間戳減掉 `EKF2_GPS_DELAY`，預設 **110 ms**（`params_gnss.yaml`）。GZBridge 給 `sensor_gps` 蓋的也是收到的那一刻，Gazebo 的 GPS 沒有延遲；Gazebo Harmonic 的 x500 系列 airframe 沒改這個參數（SIH 的 10040 設 0，Gazebo Classic 的 `px4-rc.mavlinksim` 設 10）。所以 EKF2 把每筆 GPS 當成 110 ms 前的位置，估計整體往前約 0.11 s。

驗證：step-4 的腳本、同樣的方形，只加 `PX4_PARAM_EKF2_GPS_DELAY=0` 飛 1 次（`out/step5_gps_delay0`），用 `tools/time_lag.py` 找估計要挪多少時間才和真值重疊：

| 飛行 | EKF2_GPS_DELAY | 時間差（估計領先為正） | 水平誤差 中位數 | 水平誤差 最大 |
|---|---|---|---|---|
| step-4 驗收第 1 / 2 / 3 次 | 110（預設） | +0.114 / +0.112 / +0.120 s | 0.63 / 0.61 / 0.65 m | 1.34 / 1.30 / 1.36 m |
| step-5 驗證 1 次 | 0 | −0.012 s | **0.117 m** | **0.211 m** |

step-4 的基線照原樣保留（那是 PX4 Gazebo 機體預設參數下的表現）；step-5 的參數檔把它設 0（下一節）。

### 3. 參數（scripts/px4_ev.params，G9）

一行一個、附原因；`scripts/px4_params_ev.sh --gps boot-off|on` 印出一種變化的值，run 腳本以 `PX4_PARAM_<名字>` 交給 PX4，起來後逐一 `param show` 讀回（每趟的 `px4_params.json`）。讀回不對：能即時生效的再設一次；要重開才生效的（`EKF2_HGT_REF`、`EKF2_EV_DELAY`、`EKF2_GPS_DELAY`）判啟動失敗。驗收批次每趟讀回都和檔案一致，沒有補設。

| 參數 | 值 | 原因（摘要） |
|---|---|---|
| `EKF2_EV_CTRL` | 15 | 水平位置、垂直位置、速度、yaw 都融合；預設 0 = 靜默不融合 |
| `EKF2_HGT_REF` | 3 | 外部視覺當高度參考；預設 1（GPS）在關 GPS 時不能用；要重開 |
| `EKF2_GPS_CTRL` | 0（`--gps on` 給 7） | 開機就不融合 GPS |
| `EKF2_EV_DELAY` | 0 | 時間戳已是位姿的時刻（§1） |
| `EKF2_GPS_DELAY` | 0 | Gazebo 的 GPS 沒有延遲（§2）；飛行中關 GPS 那種在關之前兩者並用 |
| `EKF2_EV_NOISE_MD` | 1 | 雜訊用下面三個參數；真值的 covariance 是 0，模式 0 的結果也一樣 |
| `EKF2_EVP_NOISE` / `EVV` / `EVA` | 0.1 m / 0.1 m/s / 0.05 rad | PX4 預設，寫出來是因為模式 1 直接用它們 |
| `SYS_FAILURE_EN` | 1 | 讓 `failure` 指令肯送（飛行中關 GPS 的那次嘗試） |

### 4. 流程（scripts/run_sitl_perfect_ev_hold.sh、tools/px4_hold_flight.py）

airframe `4005_gz_x500_vision`（PX4 自帶），offboard 起飛到 2.5 m、穩 2 s，切 Position 模式（`DO_SET_MODE` main mode 3），定點 `--hold` 模擬秒（節點 `use_sim_time`，跟 ros_gz bridge 的 `/clock`），`NAV_LAND`，落地解除武裝後結束。Position 模式要有手動控制來源：節點從頭到尾以 20 Hz 送置中的搖桿（`/fmu/in/manual_control_input`，`SOURCE_MAVLINK_0`）。定點中可照時間表執行 PX4 的 shell 指令（另一條執行緒，搖桿不停）。

### 5. 驗收批次：開機就關 GPS，定點 60 s，連續 5 次（`out/sitl_ev_hold`，`1f65e09`，2026-12-26 17:17～17:25 UTC）

全部從 PX4 的 ULog（`tools/sitl_ev_report.py`）：定點範圍是 offboard 起飛之後第一段 POSCTL；旗標是 `estimator_status_flags` 在定點範圍內為真的時間比例；機體漂移是真值（`vehicle_local_position_groundtruth`）離定點開始那一點的水平距離；估計誤差是 `vehicle_local_position` 對真值（沒有 GPS 原點，EKF2 的本地座標就是外部視覺的座標＝世界 NED，直接比）。

| 次 | 狀態 | 定點長度 | EV 4 旗標為真 | GPS 3 旗標為真 | 機體漂移 中位數 | 機體漂移 最大 | 估計誤差 中位數 | 估計誤差 最大 | 垂直估計誤差 最大 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | ok | 60.1 s | 100% | 0% | **2.0 mm** | **4.3 mm** | 0.2 mm | 0.7 mm | 2.4 mm |
| 2 | ok | 60.2 s | 100% | 0% | **1.9 mm** | **4.5 mm** | 0.2 mm | 0.8 mm | 2.3 mm |
| 3 | ok | 60.1 s | 100% | 0% | **2.0 mm** | **3.6 mm** | 0.3 mm | 0.7 mm | 2.1 mm |
| 4 | ok | 60.1 s | 100% | 0% | **1.9 mm** | **3.6 mm** | 0.3 mm | 0.6 mm | 2.0 mm |
| 5 | ok | 60.1 s | 100% | 0% | **1.8 mm** | **4.4 mm** | 0.3 mm | 0.7 mm | 2.1 mm |

`tools/sitl_ev_report.py` 的摘要行：

```
{"ok": 5, "of": 5, "hold_s": [60.1, 60.16, 60.1, 60.14, 60.14], "drift_truth_median_m": [0.002, 0.0019, 0.002, 0.0019, 0.0018], "drift_truth_max_m": [0.0043, 0.0045, 0.0036, 0.0036, 0.0044], "est_error_median_m": [0.0002, 0.0002, 0.0003, 0.0003, 0.0003], "est_error_max_m": [0.0007, 0.0008, 0.0007, 0.0006, 0.0007], "ev_flags_true_share_min": 1.0, "gps_flags_true_share_max": 0.0}
```

這是「外部視覺完美」時的上限：真值沒有雜訊、沒有延遲、不丟幀，機體 60 s 只漂 2～4 mm，EKF2 的估計離真值不到 1 mm。

自審修正之前，同樣的批次在 `d5ab2b6` 也跑過一次（`out/sitl_ev_hold_pre_review`）：5/5，漂移中位數 1.8～2.1 mm、最大 3.4～4.1 mm，和這一批一致。

**第一批（`out/sitl_ev_hold_batch1`，版本 `b3c6f3c`）只有 4/5**：第 4 次 `gz sim` 啟動不到 1 s 就在 gz-transport discovery 執行緒的 `getenv()` 段錯誤（PX4 還沒起），而且腳本卡在收尾：飛行節點剛用 `( exec setsid … ) &` 起，setsid 還沒執行、程序群組還不存在，`kill_group` 以為它已經結束，腳本一直 `wait` 它（手動送 SIGINT 給那個節點才繼續）。修法（`scripts/sitl_common.sh`，測試 `tests/test_sitl_common.py` 先紅後綠）：世界在時鐘 topic 出現之前死掉就重起，最多 3 次，次數寫進 `gz_start_attempts`（驗收批次 5 趟都是 1）；`kill_group` 先等群組出現，還不在就直接對程序送信號。其他 4 次的數字和驗收批次一致（漂移中位數 1.8～2.1 mm）。

### 6. 兩種關 GPS（G12，`--gps flight-off`，`out/sitl_ev_hold_flightoff`）

開機時融合 GPS（`EKF2_GPS_CTRL 7`）＋外部視覺，定點第 10 s `failure gps off`、第 25 s `param set EKF2_GPS_CTRL 0`，定點 60 s（`1f65e09`；時段從指令做完的時刻切，`failure` 等回應等了 1.0 s）：

| 定點中的時段 | EV 旗標為真 | `cs_gnss_pos` / `cs_gnss_vel` / `cs_gps_hgt` 為真 |
|---|---|---|
| 0～11.1 s（兩者並用） | 100% | 100% |
| 11.1～25.1 s（`failure gps off` 之後） | 100% | **100%**：`ERROR [failure] Timeout waiting for ack`，沒有人處理 |
| 25.1～60.1 s（`param set EKF2_GPS_CTRL 0` 之後） | 100% | 0.2%（0.1 s 內變假） |

| 關法 | 在 Gazebo Harmonic 下 | EKF2 的原點 |
|---|---|---|
| 開機就 `EKF2_GPS_CTRL 0` | 有效，從頭沒有 GPS | 沒有 GPS 原點，本地座標＝外部視覺座標＝世界 NED |
| 飛行中 `failure gps off` | **無效**（§1：只有 Gazebo Classic 的模擬器處理） | 不變 |
| 飛行中 `param set EKF2_GPS_CTRL 0` | 有效，不用重開；Position 模式照常 | 留著開機時 GPS 定的原點 |

這一趟機體漂移中位數 10.7 mm、最大 12.4 mm；估計誤差中位數 27.7 mm、最大 28.3 mm，幾乎是常數：報告把真值搬到 EKF 的 GPS 原點比，外部視覺的原點是世界原點，兩者差約 3 cm（自審前那一次是 32 mm）。這個差從哪來（可能是開機定原點那幾筆 GPS 的雜訊）沒查。

### 7. 反例：定點第 20 s `param set EKF2_EV_CTRL 0`（`out/sitl_ev_hold_neg`，`1f65e09`）

| 事件（從設 0 起算） | 時間 |
|---|---|
| `cs_ev_pos`、`cs_ev_vel`、`cs_ev_hgt`、`cs_ev_yaw` 變假 | 0.084 s |
| `vehicle_local_position.xy_valid` 變假 | 4.084 s |
| 離開 POSCTL（到 nav_state 1，Altitude 模式） | 4.100 s |

設 0 到位置變無效之間只有 IMU 推算：估計誤差 1 s 0.4 mm、2 s 1.5 mm、3 s 4.9 mm、4 s 11.9 mm（越來越快；自審前那一次 4 s 只長到約 2 mm），之後 EKF2 不再相信水平位置，commander 就不能維持 Position 模式。自審前那一次是 0.156 s、4.156 s、4.276 s。旗標、位置有效性、飛行模式三處都有反應：驗收確實量到下游。約 4 s 比 `EKF2_NOAID_TOUT` 的預設 5 s 短，確切是哪個條件判無效沒查。

### 踩坑（原本以為 → 實際）

- **`failure gps off` 能在 Gazebo 裡關 GPS** → v1.17.0 只有 Gazebo Classic 的 `SimulatorMavlink` 處理 GPS 故障注入；Harmonic 下指令逾時、GPS 照用。改用 `param set EKF2_GPS_CTRL 0`。
- **延遲參數照實機預設就好** → SITL 的 GPS 與真值都沒延遲、時間戳是收到的時刻；`EKF2_GPS_DELAY` 的 110 ms 讓 step-4 的估計領先 0.11～0.12 s。
- **節點同步呼叫 PX4 的 shell 指令沒關係** → `failure` 會等 1 s，搖桿跟著停，commander 0.5 s（`COM_RC_LOSS_T`）就判失去手動控制、保護降落。改成另一條執行緒。
- **第一段 POSCTL 就是定點** → 搖桿一開始送，commander 在地上就切到 POSCTL；第一版量到的是停在地上的 1 s。改成 offboard 起飛之後的第一段。
- **x500_vision 在 repo 的 sim/models 找得到** → `px4-rc.gzsim` 從 `$PX4_GZ_MODELS/<模型>/model.sdf` 生機體；step-4 的腳本把它指到 repo 的 sim/models，PX4 自帶的 x500_vision 就生不出來（只見 `Preflight Fail: ... missing`）。`gz_genv` 改成可以指定模型目錄。
- **飛行中關 GPS 時高度也要搬到 GPS 原點比** → `EKF2_HGT_REF 3` 時高度跟外部視覺（世界 NED），不跟 `ref_alt`；第一版搬了，垂直誤差變成 0.23 m。
- **kill 得掉剛起的程序** → `setsid` 執行前群組不存在（§5）。
- **殘留檢查只會抓到批次自己的程序** → 它找的是命令列裡有 `<out>/run<i>/` 的程序；批次跑著時我在另一個指令裡 `tail` 那個路徑下的 log，就被當成殘留（試飛那次）。批次跑著時不要在別的指令裡寫到 run 目錄的路徑。

### 驗收（ROADMAP step-5）

| 標準 | 結果 |
|---|---|
| 從 PX4 端讀出 `estimator_status_flags.cs_ev_pos`（與所設定的 `cs_ev_vel`／`cs_ev_hgt`／`cs_ev_yaw`）為真，GPS 融合旗標為假 | 通過：ULog 的 `estimator_status_flags`，5 次的定點範圍內四個 EV 旗標 100% 為真，`cs_gnss_pos`／`cs_gnss_vel`／`cs_gps_hgt` 100% 為假（§5） |
| 定點 60 秒、連續 5 次，水平漂移相對 Gazebo 真值的中位數與最大值記入基線 | 通過：5/5（驗收批次 `1f65e09`）；機體漂移中位數 1.8～2.0 mm、最大 3.6～4.5 mm；估計誤差中位數 0.2～0.3 mm、最大 0.6～0.8 mm（§5）。第一批 4/5，原因與修法見 §5 |
| 把 `EKF2_EV_CTRL` 設回 0，確認旗標變假、Position 模式無法維持，記成坑 | 通過：0.08 s 旗標變假、4.1 s 位置無效、4.1 s 降成 Altitude 模式（§7） |

### 沒驗到的

- **真值不是 SLAM**：沒有雜訊、延遲、丟幀、追蹤失敗；這裡的數字只是上限。
- **工作站與 GPU**：仍在沒有 GPU 的雲端容器；這一步沒有相機，所以算圖不影響。
- 定點只在原地、無風、2.5 m 高；沒有在移動中關 GPS，也沒有試 GPS 回來時的行為（G12 只做了「關」）。
- 飛行中關 GPS、反例在最終程式上各跑 1 次（自審前也各跑過 1 次，結果一致）。
- 飛行中關 GPS 那一趟約 3 cm 的原點差、反例裡約 4 s 的判定條件都沒查。
- `docs/step05.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-6：SO(3)/SE(3) 手刻與測試（2026-12-27）

**機器**：和 step-5 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；這一步只用 CPU、不需要模擬器。
本段數字都在 `step-6` 分支上量（自審修正後的 `0148543`；修正前的 `7adbb4f` 數字相同）。工具鏈：g++ 13.3.0、Eigen 3.4.0（apt）、GoogleTest 1.14.0（apt `libgtest-dev`，已在 `scripts/ros2-jazzy.apt`）、Sophus 1.24.6（`setup_third_party.sh sophus`，step-1 起就在）。這一步沒有裝新東西。

### 1. 做了什麼

`lie/`：`learn_slam::so3` 與 `learn_slam::se3` 的 `hat`、`vee`、`Exp`、`Log`、`Adj`、`Jr`、`Jl`、`JrInv`、`JlInv`（SE(3) 另有 `Inverse`）。Eigen 只當矩陣型別用（不用 AngleAxis、Quaternion、矩陣指數）。慣例照 Sophus：SE(3) 切空間是 `[ρ; φ]`（平移在前）；右 Jacobian 的定義是 `Exp(x + δ) ≈ Exp(x)·Exp(Jr(x)·δ)`。

數值上的兩個處理：
- **接近 0**：`sin θ/θ`、`(1 − cos θ)/θ²`、`(θ − sin θ)/θ³`、SE(3) Q 矩陣的兩個係數和反 Jacobian 的係數，在 θ < 0.25 時改用 Taylor 級數（加到下一項小於 1e-17 為止）。照公式直接算，`(1 − cos θ)/θ²` 在 θ = 1e-4 相對誤差 5.2e-9、1e-6 是 8.9e-5、1e-8 是 1（`lie_naive`）。
- **接近 π**：`Log` 的角度用 `atan2(|vee(R)|, (tr R − 1)/2)`，在 θ > π − 0.25 時軸改從對稱部分 `(R + Rᵀ)/2 − cos θ·I = (1 − cos θ)·a·aᵀ` 取（對角最大的那一欄），正負號跟 `vee(R)`。課本的 `θ = acos(…)`、`φ = θ/sin θ·vee(R)` 在 π − 1e-6 誤差 8.4e-4、π − 1e-8 誤差 2.6e8、π − 1e-10 起軸整個失掉（誤差約 π）（`lie_naive`）。

### 2. 測試集與檢查（`lie/tests/samples.hpp`，固定種子）

10,000 組旋轉向量：一般 7,000 組（方向均勻分布在球面上，|φ| 在 [0, π) 均勻）、接近 0 1,500 組（|φ| = 10^u，u 在 [−12, −2] 均勻）、接近 π 1,500 組（|φ| = π − 10^u，u 同上）；另加 0 與四個長度 π − 1e-12 的軸向量（+x、+y、+z、−x），Exp、Log 來回、對 Sophus 的 Log 與反 Jacobian 的測試都包含它們（`lie_check` 只統計那 10,000 組）。SE(3) 用同一組 φ，配 20 m 立方體裡均勻的平移。

數值微分：Jr 的第 i 欄 = `[Log(Exp(x)⁻¹·Exp(x + h·eᵢ)) − Log(Exp(x)⁻¹·Exp(x − h·eᵢ))] / 2h`，h = 1e-5（中心差分，截斷誤差約 h² ≈ 1e-10）；Jl 把乘的順序反過來。相對誤差 = ‖J − J_num‖_F / ‖J_num‖_F。

### 3. 結果（`build/lie/lie_check`，每格是該組的最大值）

| 項目 | 一般 | 接近 0 | 接近 π | 標準 |
|---|---|---|---|---|
| SO(3) ‖Log(Exp(φ)) − φ‖ | 1.5e-15 | 1.1e-19 | 1.0e-15 | < 1e-9 |
| SO(3) Exp 對 Sophus（‖·‖_F） | 1.5e-15 | 2.8e-18 | 1.4e-15 | — |
| SO(3) Log 對 Sophus | 2.2e-15 | 5.2e-16 | 1.9e-15 | 一致（測試用 < 1e-9） |
| SO(3) 右 Jacobian 對數值微分（相對） | 2.8e-11 | 8.9e-14 | 3.7e-11 | < 1e-6 |
| SO(3) 左 Jacobian 對數值微分（相對） | 2.8e-11 | 9.0e-14 | 3.5e-11 | — |
| SE(3) ‖Log(Exp(ξ)) − ξ‖ | 9.0e-15 | 3.7e-15 | 1.0e-14 | — |
| SE(3) Exp 對 long double 冪級數 | 5.4e-15 | 4.0e-15 | 5.4e-15 | — |
| SE(3) Exp 對 Sophus | 1.1e-12 | 8.1e-08 | 4.2e-15 | —（見 §4） |
| SE(3) Log 對 Sophus | 1.2e-14 | 5.6e-15 | 1.4e-14 | — |
| SE(3) 右 Jacobian 對數值微分（相對） | 6.9e-11 | 4.8e-11 | 7.4e-11 | — |
| SE(3) 左 Jacobian 對數值微分（相對） | 1.1e-10 | 5.0e-11 | 1.0e-10 | — |

`lie_check` 的輸出：

```
{
 "all": {"n": 10000, "nonfinite": 0, "log_exp": 1.460e-15, "exp_vs_sophus": 1.485e-15, "log_vs_sophus": 2.243e-15, "jr_rel": 3.699e-11, "jl_rel": 3.463e-11, "se3_log_exp": 1.024e-14, "se3_exp_vs_series": 5.444e-15, "se3_exp_vs_sophus": 8.064e-08, "se3_log_vs_sophus": 1.394e-14, "se3_jr_rel": 7.387e-11, "se3_jl_rel": 1.054e-10},
 "general": {"n": 7000, "nonfinite": 0, "log_exp": 1.460e-15, "exp_vs_sophus": 1.485e-15, "log_vs_sophus": 2.243e-15, "jr_rel": 2.825e-11, "jl_rel": 2.830e-11, "se3_log_exp": 9.001e-15, "se3_exp_vs_series": 5.444e-15, "se3_exp_vs_sophus": 1.052e-12, "se3_log_vs_sophus": 1.223e-14, "se3_jr_rel": 6.887e-11, "se3_jl_rel": 1.054e-10},
 "near_0": {"n": 1500, "nonfinite": 0, "log_exp": 1.084e-19, "exp_vs_sophus": 2.760e-18, "log_vs_sophus": 5.190e-16, "jr_rel": 8.859e-14, "jl_rel": 8.957e-14, "se3_log_exp": 3.662e-15, "se3_exp_vs_series": 3.972e-15, "se3_exp_vs_sophus": 8.064e-08, "se3_log_vs_sophus": 5.618e-15, "se3_jr_rel": 4.828e-11, "se3_jl_rel": 4.958e-11},
 "near_pi": {"n": 1500, "nonfinite": 0, "log_exp": 1.047e-15, "exp_vs_sophus": 1.444e-15, "log_vs_sophus": 1.948e-15, "jr_rel": 3.699e-11, "jl_rel": 3.463e-11, "se3_log_exp": 1.024e-14, "se3_exp_vs_series": 5.368e-15, "se3_exp_vs_sophus": 4.217e-15, "se3_log_vs_sophus": 1.394e-14, "se3_jr_rel": 7.387e-11, "se3_jl_rel": 1.012e-10}
}
```

GoogleTest（`build/lie/lie_tests`）：16 個測試全過（273 ms）。先紅：所有函式回傳 0 的 stub 時 12 個失敗（`step6-evidence/01`）。另外把實作各拿掉一個分支試過，測試都抓得到：拿掉接近 π 的分支，3 個 Log 相關的測試失敗；拿掉 Taylor 級數，6 個失敗（含 Exp、Jacobian、Log(I)）。

### 4. Sophus 的 SE(3) Exp 在接近 0 時不準

SE(3) Exp 和 Sophus 最大差 8.1e-8（接近 0 那組：|φ| = 9.9e-9、|t| = 16.4 m）。拿 `hat(ξ)` 的冪級數（long double、80 項）當第三方對照：這裡的實作差 1.5e-15，Sophus 差 8.1e-8。原因在 Sophus 1.24.6 的 `SO3::leftJacobian`：θ ≥ 1e-10 都照公式算 `(1 − cos θ)/θ²`，θ ≈ 1e-8 時 `cos θ` 捨入成剛好 1，係數變成 0（或約 1.1）而不是 0.5，平移就差了約 5e-9·|ρ|。所以 SE(3) Exp 對 Sophus 的測試容差放寬到 1e-8·(1 + |ρ|)，精確的檢查改用冪級數參考（1e-12·(1 + |ρ|)）。SO(3) 的 Exp／Log 不受影響（Sophus 走四元數）。

### 踩坑（原本以為 → 實際）

- **課本公式直接用就好** → 接近 0 有 0/0 的消去誤差、接近 π 的 `acos` 和 `θ/sin θ` 會把軸弄丟；兩個分支都要（§1、§3）。
- **Sophus 是正確答案** → 它在 SE(3) Exp 接近 0 時自己就差到 8e-8；「和 Sophus 一致」要加一個獨立的參考才知道誰錯（§4）。
- **在 θ = π 時 Log 有唯一答案** → φ 和 −φ 是同一個旋轉；剛好 π 的測試只檢查 |Log| = π 且 `Exp(Log(R)) = R`。

### 驗收（ROADMAP step-6）

| 標準 | 結果 |
|---|---|
| 10,000 組隨機旋轉向量（含接近 0 與接近 π）`log(exp(φ))` 誤差 < 1e-9，且與 Sophus 一致 | 通過：最大誤差 1.5e-15（一般）、1.1e-19（接近 0）、1.0e-15（接近 π）；對 Sophus 的 Log 最大差 2.2e-15，Exp 1.5e-15 |
| 右 Jacobian 對數值微分相對誤差 < 1e-6 | 通過：SO(3) 最大 3.7e-11；SE(3) 也做了，最大 7.4e-11 |

### 沒驗到的

- 只有 double；沒有寫 float 或自動微分（Ceres Jet）的版本。
- 數值微分本身有約 1e-10 的誤差，所以 Jacobian 只驗到這個量級，不是到機器精度。
- 沒有和 GTSAM 或 manif 對照；Sophus 以外只有冪級數這一個參考（而且只對 SE(3) Exp）。
- 效能沒量。
- `docs/step06.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-7：高斯牛頓／LM 手刻，Ceres 解 BAL（2026-12-27）

**機器**：和 step-6 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；只用 CPU。
本段數字都在 `step-7` 分支上量。工具鏈：g++ 13.3.0、Eigen 3.4.0（apt）、GoogleTest 1.14.0（apt）、Ceres 2.2.0（`setup_third_party.sh ceres`，step-1 起就在；SuiteSparse 7.6.1 與 Eigen sparse 都開著，CUDA 關）。這一步沒有裝新東西。

### 1. 做了什麼

`optim/`：
- `curve_fit`：手刻 Gauss-Newton 與 Levenberg-Marquardt，擬合 y = exp(ax² + bx + c)。殘差 r = (f − y)/σ、cost = ½Σr²，和 Ceres 同一套慣例，才能逐位比。GN 解 JᵀJ·Δp = −Jᵀr；LM 解 (JᵀJ + μI)·Δp = −Jᵀr，μ 的起點與更新照 Madsen、Nielsen、Tingleff（2004）演算法 3.16：μ₀ = 10⁻³·max diag(JᵀJ)；增益比 ρ > 0 才接受，接受後 μ 乘 max(1/3, 1 − (2ρ − 1)³)，拒絕則乘 ν、ν 加倍。Eigen 只用來解 3×3 的線性方程。資料用 `std::mt19937` 加自己寫的 Box-Muller（`std::normal_distribution` 在不同標準函式庫產生的數字不同）。
- `bal`：讀 BAL 檔（格式錯誤會報出檔名與哪一行）、Bundler 相機模型的投影（模板，給 Ceres 自動微分用）、平均重投影誤差，以及用 Ceres 解（`AutoDiffCostFunction`，沒有 robust loss，其餘用 Ceres 預設：LM 信賴域、最多 100 次）。
- 工具：`curve_fit_run`（GN、LM、Ceres 三個解、cost 曲線、雜訊造成的標準差、可選 Monte Carlo）、`bal_solve`（每個線性解法各跑 R 次，每次都從檔案重來），都印 JSON；`scripts/run_bal.sh` 先核對 SHA-256 再跑，結果存 `out/bal/<時間>/result.json`。

**BAL 資料**：BAL 官網（grail.cs.washington.edu）從這台機器連不到（代理回 403）。Ceres 原始碼的 `data/problem-16-22106-pre.txt` 就是 BAL 最小的 Dubrovnik 問題（16 台相機、22,106 點、83,718 個觀測），`third_party.lock` 釘的 Ceres commit 裡就有，所以直接用它，SHA-256 記在 `scripts/bal.sha256`。沒能和官網的原檔比對。

### 2. 曲線擬合（`curve_fit_run`，slambook 第 6 講的設定）

資料：x_i = i/100（i = 0…99）、真值 (a, b, c) = (1, 2, 1)、雜訊 σ = 1、種子 1；起點 (2, −1, 5)。

| | a | b | c | 迭代 | cost |
|---|---|---|---|---|---|
| 手刻 GN | 1.14449 | 1.80228 | 1.05938 | 11 | 60.2582266225 |
| 手刻 LM | 1.14449 | 1.80228 | 1.05938 | 16（其中 2 次拒絕） | 60.2582266225 |
| Ceres（DENSE_QR，容差 1e-16） | 1.14449 | 1.80228 | 1.05938 | 20 | 60.2582266225 |
| 對真值的差 | 0.144 | 0.198 | 0.059 | | |
| 雜訊造成的標準差 √diag((JᵀJ)⁻¹) | 0.127 | 0.180 | 0.063 | | |

GN 和 Ceres 的解最大差 2.6e-11。GN 的 cost 曲線：1.6e6 → 1.9e5 → 1.8e4 → 1.1e3 → 93.8 → 60.59 → 60.258 → …（11 次，每次都下降，最後幾次在捨入層級）。

**對真值的差是雜訊決定的，不是 GN**：同樣設定換 1,000 組種子，GN 全部收斂，三個參數同時在 0.05 內的只有 188 組；平均差 0.103、0.148、0.051，最大 0.41、0.59、0.20（`step7-evidence/03`）。σ 改成 0.1 時是 993/1000（最大 0.039、0.057、0.020），σ = 0.05 時 1000/1000（最大 0.020、0.028、0.010）。σ = 0（沒有雜訊）時 GN 9 次收斂到真值，差 < 1e-15。

**GN 和 LM 的差別**：從 (2, −1, 5) 兩個都收斂，GN 還比較快（11 次對 16 次）。從 (−5, 0, 0)，GN 的第一步就讓 exp() 溢位，停在起點（`nonfinite`）；LM 連續拒絕 5 步（一共拒絕 7 次），μ 從 0.03 加大到 935、試的步長從 252 縮到 0.23 才被接受，21 次收斂到同一個解（`step7-evidence/09`）。

### 3. BAL（`scripts/run_bal.sh`，problem-16-22106，每種解法 5 次）

最佳化前後（每種解法、每次都一樣）：

| | 平均 | 中位數 | RMS | 最大 | cost（½Σ‖r‖²） |
|---|---|---|---|---|---|
| 最佳化前（px） | 6.717 | 4.422 | 10.000 | 75.5 | 4.186e6 |
| 最佳化後（px） | 0.423 | 0.312 | 0.656 | 20.0 | 1.803e4 |

平均重投影誤差降為 1/15.9。cost 和 Ceres 文件裡這個檔案的範例輸出一致（4.18e6 → 1.80e4）。

耗時（Ceres 的 `total_time_in_seconds`，5 次的中位數；括號是其中線性解法的時間）：

| 線性解法 | 1 執行緒 | 4 執行緒 | 迭代 |
|---|---|---|---|
| DENSE_SCHUR | 0.883 s（0.190） | 0.569 s（0.270） | 7 |
| SPARSE_SCHUR | 0.948 s（0.238） | 0.603 s（0.291） | 7 |
| ITERATIVE_SCHUR | 1.228 s（0.426） | 0.559 s（0.241） | 8 |
| SPARSE_NORMAL_CHOLESKY（不做 Schur） | 1.525 s（0.904） | 1.105 s（0.864） | 7 |

只有 16 台相機，Schur 補之後的相機系統只有 144×144，稠密分解最快；稀疏版多了符號分析和排序的成本。不做 Schur、直接分解 66,462 個變數的正規方程（SPARSE_NORMAL_CHOLESKY），線性解法時間是 DENSE_SCHUR 的 4.8 倍。多數時間花在算殘差和 Jacobian，4 執行緒主要加快這部分；DENSE_SCHUR 的線性解法反而從 0.19 s 變 0.27 s（多執行緒的額外成本大於 144×144 的計算量）。

### 4. Ceres 的角軸旋轉在角度極小時導數不準

`bal` 的投影最初照 Ceres 的寫法：|w|² 小於機器 epsilon 時用一階近似 R ≈ I + hat(w)。測試拿 Ceres 自己附的 BAL 殘差（`examples/snavely_reprojection_error.h`）比自動微分的 Jacobian，|w| = 1e-10 時差了約 2e-9。再拿 step-6 的 `lie`（已對 Sophus 驗過）當第三方，用 d(R·X)/dw = −R·hat(X)·Jr(w) 比：
- 一階近似少了 O(|w|) 那一項：|w| = 1e-10 時導數差 1.5e-10·|X|。
- Ceres 2.2 的 `AngleAxisRotatePoint` 只要 θ ≠ 0 就用閉式公式、除以 θ：θ < 1.5e-8 時導數差約 1.2·θ·|X|，剛超過 1.5e-8 時約 3e-9·|X|。

所以 `bal::rotate` 改成和 step-6 一樣的作法：R·X = X + A·(w×X) + B·w×(w×X)，A = sin θ/θ、B = (1 − cos θ)/θ²，θ < 0.25 時兩個係數用 θ² 的 Taylor 級數（8 項），以上才用閉式。對 −R·hat(X)·Jr(w) 的差在 13 個角度（0 到 3）都 < 1e-13·(1 + |X|)。實際的 BAL 相機角度都不小，這個差別對 §3 的數字沒有影響；它影響的是相機剛好幾乎沒轉的情況。

### 5. 測試

GoogleTest（`build/optim/optim_tests`）：24 個測試全過（曲線擬合 14、BAL 10）。先紅：stub 時 19 個全部失敗（`step7-evidence/01`）；之後量到現象才加的 3 個、自審加的 2 個也都紅過（下面的變異；LM 歷史原本記的是更新後的 μ，`11`；自審 `12`、`13`）。變異：
- `rotate` 一律用閉式公式：4 個 BAL 測試失敗（`02`）。
- `run_bal.sh` 拿掉 SHA-256 比對：`test_run_bal_checks_the_sha256` 失敗（`04`）。
- Ceres 只跑 1 次迭代：BAL 驗收測試失敗（`05`）。
- LM 不拒絕任何一步：2 個 LM 測試失敗（`08`）。

pytest `tests/test_optim.py`：16 個全過。

### 踩坑（原本以為 → 實際）

- **和 Ceres 的解差 1e-8 以內才算一致** → 在最小值附近 cost 平到 double 分不出差別：Ceres 在 |Δcost|/cost = 0 時停下，梯度還有 1e-6，參數和我們差 2.9e-8（σ = 1、種子 3）。測試改比 1e-6，並另外檢查我們的 cost 不高於 Ceres。
- **GN 的 cost 每步都降** → 在這個問題上是，但最後幾步會在捨入層級上下跳（60.258226622476826 → …86）；測試留 1e-12 的相對容差。
- **一階的小角度近似夠用** → 值夠用，導數不夠；而 Ceres 自己的旋轉在這一段也不準（§4）。
- **驗收的 0.05 量的是 GN** → 對真值的差主要來自雜訊；slambook 的設定下標準差就有 0.13～0.18（§2）。條文改成對 Ceres 解比。
- **步長很小就是收斂了** → LM 連續被拒絕時 μ 會一直變大，步長 ≈ −g/μ 也會變小，梯度卻還很大（自審）。只有 μ 不大於 JᵀJ 的最大對角時，短步才算收斂，否則停在 `damping`。

### 自審（`/code-review medium`，7 條全修）

1. `Reprojection::max` 遇到 NaN 後會被後面有限的誤差蓋掉 → NaN 之後不再更新（測試先紅）。
2. LM 被阻尼撐小的步會回報 `converged` → 新的停止原因 `damping`（測試先紅）。
3. `bal::load` 照標頭的觀測數一次配置記憶體，壞檔可配到 48 GB → 邊讀邊加（測試在 `prlimit --as=4G` 下先紅）。
4. `run_bal.sh` 的摘要在最佳化後誤差剛好 0 時除以零 → 改印 `after = 0`（測試先紅）。
5. `json.hpp` 的註解說 NaN 寫成字串，實際是 Python 才讀得懂的裸字 → 註解改正。
6. `curve_fit_run` 沒檢查 Ceres 是否成功、在 GN 沒收斂的點也算標準差 → 輸出 `usable`、失敗時 exit 1；標準差只在 GN 收斂時算（測試先紅）。
7. BAL 測試的暫存檔名固定，兩個測試同時跑會互踩 → 檔名加 PID。

### 驗收（ROADMAP step-7）

| 標準 | 結果 |
|---|---|
| 手刻 GN 每個參數收斂誤差 < 1e-6（對 Ceres 最小平方解），並輸出 cost 曲線；對真值的差與標準差記入基線 | 通過：最大差 2.6e-11；cost 曲線 11 次；對真值 0.144、0.198、0.059，標準差 0.127、0.180、0.063（§2）。條文是 2026-12-27 poyi 選的（原本「< 0.05」照字面對真值比，量到的是雜訊） |
| BAL 最佳化後平均重投影誤差下降一個數量級以上；`DENSE_SCHUR` 與 `SPARSE_SCHUR` 耗時對照記入基線 | 通過：6.717 → 0.423 px（1/15.9）；耗時見 §3 |

### 沒驗到的

- BAL 官網的原檔：連不到，只用了 Ceres 原始碼附的那一份，沒能比對是否相同。
- 更大的 BAL 問題（相機多時 SPARSE_SCHUR 才會贏 DENSE_SCHUR）：同樣因為官網連不到。
- 耗時只在這台 4 核容器量過；沒有工作站的數字。
- LM 只寫了單位矩陣的阻尼（Nielsen）；沒有比 Marquardt 的對角縮放或 Ceres 的 dogleg。
- `docs/step07.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-8：GTSAM 位姿圖與邊緣化（2026-12-27）

**機器**：和 step-7 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；只用 CPU。
本段數字都在 `step-8` 分支上量。工具鏈：g++ 13.3.0、Eigen 3.4.0、GoogleTest 1.14.0、GTSAM 4.3.0（`setup_third_party.sh gtsam`，step-1 起就在）。沒有裝新東西；GTSAM 換了一個建置選項重建（下面「踩坑」第一條）。

### 1. 做了什麼

`graph/`：
- `pose_graph`：2D 位姿圖。真值是半徑 5 m 的圓上 37 個位姿 x_0…x_36（每步轉 10°，朝切線方向，x_36 回到 x_0）。里程計 z_k = (x_k⁻¹x_{k+1})·Exp(n_k)，n_k 在切空間 (x, y, θ) 取 σ = (0.05 m, 0.05 m, 0.5°)；迴環邊量 x_36⁻¹x_0，σ = (0.02 m, 0.02 m, 0.2°)；x_0 有很緊的先驗（1 mm、0.001°）。雜訊用 `std::mt19937` 加自己寫的 Box-Muller，種子 1。GTSAM 的 Levenberg-Marquardt 從推算航跡（dead reckoning）起算，`Marginals` 算終點與半圈處（x_18）的協方差；同一張圖也用 iSAM2 一次加一個位姿跑一遍對照。協方差是 GTSAM 的慣例：在估計值的切空間、右乘擾動 x = est·Exp(δ)，順序 (x, y, θ)。
- `schur`：用 Schur 補算邊緣資訊矩陣 Λ_kk − Λ_ke·Λ_ee⁻¹·Λ_ek（Cholesky 解，不取反矩陣）。
- 工具：`pose_graph_run`（兩種情況的終點誤差、協方差、軌跡，可選 Monte Carlo）、`schur_check`（手算的 3 變數問題對程式與 GTSAM），都印 JSON。

### 2. 位姿圖：加迴環前後（`pose_graph_run`，種子 1）

| | 終點位置誤差 | 終點航向誤差 | 終點 σ（x, y, θ） | 半圈處 x_18 的 σ | det(終點協方差) | NEES |
|---|---|---|---|---|---|---|
| 沒有迴環 | 0.558 m | 0.527° | 0.442 m、0.358 m、3.00° | 0.308 m、0.257 m、2.12° | 4.36e-5 | 2.14 |
| 加一條迴環邊 | 0.035 m | 0.175° | 0.020 m、0.020 m、0.199° | 0.212 m、0.156 m、1.32° | 1.93e-12 | 3.87 |

- 沒有迴環時圖是一條鏈（樹），每條邊都能完全滿足：最佳解就是推算航跡（LM 1 次迭代，誤差 1e-26）。終點 σ_θ = 0.5°·√36 = 3.0°，σ 隨步數的平方根長。
- 加迴環後 LM 4 次迭代，圖的誤差 448 → 1.17。終點被迴環邊綁在 x_0 上，所以它的 σ 幾乎就是迴環邊的 σ（0.02 m、0.2°）。最不確定的變成離迴環最遠的半圈處，σ 也從 0.31 m 降到 0.21 m：等於兩條各 18 步的鏈並聯。
- iSAM2 一次加一個位姿的結果和批次 LM 差 9.3e-15（沒迴環）、8.8e-8（有迴環）。

Monte Carlo（種子 1～500）：

| | 終點位置誤差平均 | 中位數 | NEES 平均（應為 3） |
|---|---|---|---|
| 沒有迴環 | 0.502 m | 0.482 m | 2.93 |
| 加一條迴環邊 | 0.025 m | 0.023 m | 2.94 |

NEES = δᵀΣ⁻¹δ（δ = Log(est⁻¹·truth)）在協方差正確時是自由度 3 的卡方分布，平均 3；500 次的平均標準差約 0.11，兩種情況都在 3 附近，所以 `Marginals` 給的協方差和實際誤差一致。

### 3. 手算 3 變數的 Schur 補（`schur_check`）

三個一維變數 x1、x2、x3：x1 的先驗 σ = 1；里程計 x1→x2、x2→x3 σ = 1；迴環 x1→x3 σ = 0.5。資訊矩陣是每個因子 JᵀJ/σ² 的和：

```
先驗 x1:        [1 0 0; 0 0 0; 0 0 0]
x1→x2 (σ = 1):  [1 -1 0; -1 1 0; 0 0 0]
x2→x3 (σ = 1):  [0 0 0; 0 1 -1; 0 -1 1]
x1→x3 (σ = 0.5): [4 0 -4; 0 0 0; -4 0 4]
Λ = [6 -1 -4; -1 2 -1; -4 -1 5]
```

保留 x3，先消去 x2（Λ_22 = 2）：

```
[6 -4; -4 5] − [-1; -1]·(1/2)·[-1 -1] = [5.5 -4.5; -4.5 4.5]   （x1, x3）
```

再消去 x1：4.5 − 4.5²/5.5 = 4.5 − 20.25/5.5 = 9/11 ≈ 0.818181…，所以 x3 的邊緣變異數是 11/9。同樣算法：x1 的邊緣資訊 1、x2 的 9/14；保留 (x1, x3) 時就是上面那個 2×2。驗算：Λ⁻¹ = (1/9)·[9 9 9; 9 14 10; 9 10 11]，對角正好是 1、14/9、11/9。

| 保留 | 手算 | `schur::marginal_information` | GTSAM `Marginals` |
|---|---|---|---|
| x1 | 1 | 0.99999999999999911 | 0.99999999999999822 |
| x2 | 9/14 = 0.642857142857142… | 0.64285714285714235 | 0.64285714285714224 |
| x3 | 9/11 = 0.818181818181818… | 0.81818181818181657 | 0.81818181818181657 |
| (x1, x3) | [5.5 −4.5; −4.5 4.5] | 一樣 | [5.4999999999999982 −4.5; −4.5 4.5] |

最大差：程式對手算 1.7e-15，程式對 GTSAM 1.8e-15。GTSAM 從這張圖建出來的資訊矩陣和手寫的一模一樣（測試逐位比）。

### 4. 測試

GoogleTest（`build/graph/graph_tests`）：15 個全過。先紅：stub 時 13 個裡 12 個失敗（`step8-evidence/01`；沒紅的那個檢查 GTSAM 建出的資訊矩陣等於手寫的，不經過我們的程式）。第 14 個（反 Hessian）是因為下面的變異沒被抓到才加的；第 15 個是自審加的（`08`，先紅）。`Marginals` 用三個獨立的方式對照：
- 沒有迴環時，沿著鏈做一階傳播 Σ_{k+1} = Ad(u⁻¹)·Σ_k·Ad(u⁻¹)ᵀ + Q（u = x_k⁻¹x_{k+1}），終點協方差一致到 1e-9。
- 有迴環時，在測試裡從量測重建同一張圖，在估計值處線性化、把 111×111 的 Hessian 直接求逆，終點與半圈處的區塊一致到 1e-9。
- 300 次 Monte Carlo 的 NEES 平均在 3 ± 0.5 內。
變異：Schur 補不減那一項 → 3 個 Schur 測試失敗（`03`）；`Marginals` 在推算航跡（而不是估計值）處線性化 → 反 Hessian 的測試失敗（`04`）。

pytest `tests/test_graph.py`：7 個全過（工具還是 stub 時 4 個失敗或出錯，`02`）。

### 自審（`/code-review medium`，6 條全修）

1. `Config` 的 σ 設 0 時，求解器偷偷換成另一個值（0.05 m 或 0.57°），量測卻真的沒加雜訊 → σ 一律要 > 0（否則丟例外），要完美量測改用 `noise_scale = 0`（測試先紅）。
2. 「半圈處」在奇數步時其實是 x_{floor(N/2)} → 註解寫清楚，JSON 多一個 `mid_index`。
3. 基線寫 14 個測試、紅的時候寫 13 個，而 pytest 只檢查 ≥ 13 → 寫清楚哪個是後加的，pytest 改成檢查剛好 15 個。
4. `graph/tools/json.hpp` 是 `optim/` 那份的複本，註解還寫 step-7 → 註解改正，說明兩個專案各自一份是為了各自能單獨建。
5. 標頭用到 `M_PI`、`std::sqrt` 等卻沒有自己 include → 加 `<cmath>`、`<algorithm>`。
6. `graph_tests` 若當掉沒寫出 XML，pytest 只報解析錯誤 → 先確認 XML 存在，否則印出程式輸出。`tests/test_lie.py`、`tests/test_optim.py` 也是同一個寫法，屬於前兩步的檔案，排到 step-9 一起改。

### 踩坑（原本以為 → 實際）

- **step-1 裝好的 GTSAM 直接能用** → `libgtsam.so` 沒有 RUNPATH，程式連結它之後執行就失敗：`libmetis-gtsam.so: cannot open shared object file`（執行檔的 RUNPATH 不會套到 libgtsam 自己的相依）。和 step-2 的 Pangolin 同一個修法：`scripts/third_party.lock` 的 gtsam 加 `-DCMAKE_INSTALL_RPATH=$ORIGIN`，`setup_third_party.sh gtsam` 依 stamp 重建。
- **加了迴環，終點就變成最準的地方** → 終點是被迴環邊綁住的，它的 σ 只是迴環邊的 σ；整張圖最不確定的是離迴環最遠的位姿（§2 的 x_18）。
- **協方差在哪裡算都一樣** → 位姿圖是非線性的，`Marginals` 要在最佳解處線性化；在推算航跡處算，有迴環時就不對了（§4 的變異）。
- **沒有迴環時 LM 會修正什麼** → 鏈狀的圖每條邊都能完全滿足，最佳解就是推算航跡，誤差是 0；迴環邊是唯一能讓誤差「被看見」的量測。

### 驗收（ROADMAP step-8）

| 標準 | 結果 |
|---|---|
| 加迴環前後終點誤差與 `Marginals` 協方差的變化記入基線 | 通過：終點誤差 0.558 → 0.035 m；終點 σ 0.442/0.358 m、3.00° → 0.020/0.020 m、0.199°，det 4.36e-5 → 1.93e-12（§2，另有半圈處與 500 次 Monte Carlo） |
| 手算一個 3 變數的 Schur 補，與程式結果一致到 1e-9 | 通過：x3 的邊緣資訊 9/11，程式差 1.7e-15、GTSAM 差 1.8e-15（§3） |

### 沒驗到的

- 只做了 2D、一條迴環邊、沒有錯誤的迴環（沒有 robust kernel、沒有 outlier）。
- iSAM2 只和批次比了結果，沒量時間，也沒看 Bayes tree 的結構。
- 沒有對照 g2o 或其他位姿圖資料集（Intel、M3500 等）。
- `docs/step08.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-9：相機模型、標定、兩視圖幾何（2026-12-27）

**機器**：和 step-8 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；只用 CPU。
本段數字都在 `step-9` 分支上量。工具鏈：g++ 13.3.0、Eigen 3.4.0、GoogleTest 1.14.0、OpenCV 4.6.0（apt 的 `libopencv-dev`，step-2 為 ORB-SLAM3 裝的，已在 `scripts/third_party.lock`）。沒有裝新東西。

**資料**：EuRoC 標定序列 `calibration_datasets.zip`（ETH Research Collection，和 step-1 的 MH_01 同一個站，4,416,030,888 bytes）。下載後的 MD5 `be0b53d38df53cfab699a795f31dbc7b` 和該站 DSpace API 公布的一致；SHA-256 `5bdd90f0…01a74c` 寫進 `scripts/euroc.sha256`。`scripts/fetch_euroc_calib.sh cam_checkerboard` 只解出棋盤格序列（cam0、cam1 各 2,376 張；下載加解壓 57 秒）到 `datasets/euroc/calibration/cam_checkerboard/`。兩影格用 step-1 的 `MH_01_easy`。

### 1. 做了什麼

`vision/`（C++17，一個函式庫加三個工具，都印 JSON）：
- `camera`：針孔＋徑向切向（radtan：k1、k2、p1、p2）畸變，自己寫投影與去畸變（去畸變用高斯牛頓、解析 Jacobian）。
- `euroc`：讀 `sensor.yaml`（內參、畸變、T_BS）、影像清單、真值（位置線性、姿態 slerp 內插到影像時間）。T_WC = T_WB·T_BS。
- `geometry`：DLT 三角化、Hartley 正規化 8 點法（強制秩 2）、Sampson 誤差、相對位姿精修（R 與 t/|t| 共 5 個自由度，Levenberg-Marquardt 最小化 Sampson 誤差平方和）。
- `calib`：棋盤格偵測（`findChessboardCorners`＋`cornerSubPix`）與標定（`calibrateCamera`，固定 k3，只估 k1、k2、p1、p2，和 EuRoC 的模型一樣）；重投影誤差用自己的 `project()` 算。
- `two_view`：ORB（2000 點）→ 比率 0.8＋雙向一致的匹配 → 用自己的去畸變轉正規化座標 → `findEssentialMat`（MAGSAC++，門檻 1 px）→ `recoverPose` → 在內點上精修 → DLT 三角化（和 `cv::triangulatePoints` 對照）→ 第三幀用第二幀的描述子找對應、`solvePnPRansac`（EPnP）。
- 合成退化場景：EuRoC cam0 內參、200 點、每軸 0.5 px 雜訊，一般（深 4～8 m 的盒子，平移 0.5 m、旋轉 10°）、純旋轉（t = 0）、共平面（z = 6 m）三種。每種比三個模型：5 點法（`findEssentialMat` RANSAC＋`recoverPose`）、自寫 8 點法（全部點＋`recoverPose`）、單應矩陣（`findHomography` 最小平方；純旋轉時 R 取 K⁻¹HK 最近的旋轉，其他場景用 `decomposeHomographyMat` 加可見性篩選）。

### 2. 標定（`calib_run`）

每 5 張找一次棋盤格（7×6 個內角點、0.06 m），476 張裡找到 347 張；在序列裡平均挑 60 張擬合，另外平均挑 60 張不參與擬合（留出）。耗時 17 秒。

| | fx | fy | cx | cy | k1 | k2 | p1 | p2 |
|---|---|---|---|---|---|---|---|---|
| 這次標定 | 464.90 | 463.92 | 367.45 | 245.82 | −0.2777 | 0.0686 | 8.5e-5 | −4.8e-4 |
| EuRoC `sensor.yaml` | 458.65 | 457.30 | 367.22 | 248.38 | −0.2834 | 0.0740 | 1.9e-4 | 1.8e-5 |

| 重投影誤差（px） | 平均 | 中位數 | RMS | 最大 |
|---|---|---|---|---|
| 擬合的 60 張（2,520 個角點） | 0.188 | 0.140 | 0.252 | 2.69 |
| 留出的 60 張 | 0.184 | 0.134 | 0.250 | 3.39 |
| 留出的 60 張，改用 EuRoC 的內參 | 0.196 | 0.133 | 0.311 | 3.35 |

- 自己的 `project()` 算出的 RMS 和 OpenCV 回傳的 RMS 一致（差 < 1e-6）。
- fx、fy 比 EuRoC 大約 1.4%，原因沒查（可能是 EuRoC 用 Kalibr 同時估雙目和 IMU，或用的是另一段標定資料）。兩組內參在留出的影像上誤差差不多。

### 3. 兩影格（`two_view_run`，MH_01 cam0）

規則在跑之前定好：從第 800 幀（約 40 秒，離開起飛前的靜止段）起每 100 幀取一組，第 i 幀配第 i+10 幀（0.5 秒），第 i+20 幀做 PnP，到結尾前 30 幀為止，共 29 組；真值基線 < 0.1 m 的 3 組（第 800、3400、3600 幀）另外列、不算進統計。算進的 26 組基線 0.10～0.40 m（中位數 0.28 m），匹配中位數 632、內點中位數 301（最少 63）。

| 方法（同一套規則、同 26 組） | R 誤差中位數／最大 | R < 1° | t 方向誤差中位數／最大 | t 方向 < 5° |
|---|---|---|---|---|
| RANSAC（第一次跑的版本） | 0.28° / 1.29° | 24/26 | 5.33° / 18.1° | 12/26 |
| LMEDS | 0.22° / 1.92° | 25/26 | 3.95° / 39.8° | 15/26 |
| USAC_ACCURATE | 0.22° / 0.73° | 26/26 | 2.94° / 9.57° | 16/26 |
| MAGSAC++ | 0.16° / 0.61° | 26/26 | 2.55° / 12.0° | 21/26 |
| **MAGSAC++＋Sampson 精修（採用）** | **0.13° / 0.51°** | **26/26** | **2.07° / 9.85°** | **24/26** |

- 第一次照規則用 RANSAC 跑，t 方向中位數 5.3°。後面四列是看到這個結果之後才試的；採用的版本是最後一列。這是看了結果才改方法，所以兩版都記在這裡（`step9-evidence/06`、`07`）。
- 沒過 5° 的兩組：第 1000 幀（9.85°，基線 0.29 m、內點 180）、第 1800 幀（6.39°，基線 0.34 m、內點 182）。原因見下面「兩組超過 5° 的原因」。
- PnP（第三幀，26 組都成功）：R 誤差中位數 0.22°、最大 0.93°；t 方向中位數 2.09°、最大 6.92°；|t13| 以 |t12| 為單位，和真值比例的比中位數 0.997（0.86～1.04），三角化的尺度有傳到第三幀。
- 自寫 DLT 對 `cv::triangulatePoints`：精確資料上一致（GoogleTest）；真實資料上每組最差那一點差深度的 0.4%～17%（中位數約 1.4%）。兩者差在我把每一列正規化、OpenCV 沒有，有雜訊時是兩個不同的最小平方問題，差最多的是遠、視差小的點。

#### 兩組超過 5° 的原因（poyi 選「先查」之後查的，`step9-evidence/14-investigation`）

結論：不是程式錯，也不是真值或時間同步的問題。這兩組是 MH_01 裡平移方向本來就很難定的那一類：0.5 秒內轉得多、場景遠、內點只蓋住部分影像。這類組的誤差對「剛好是哪兩幀」非常敏感，從同一段飛行裡挑哪兩幀，誤差可以差到 10 倍。

| 檢查 | 第 1000 幀 | 第 1800 幀 | 對照：第 1100 幀 | 對照：第 2500 幀 |
|---|---|---|---|---|
| t 方向誤差 | 9.85° | 6.39° | 1.08° | 1.33° |
| 只看像素雜訊預測的 σ（Sampson 殘差 × (JᵀJ)⁻¹） | 0.69° | 0.65° | 0.13° | 0.29° |
| 0.5 秒內的真值旋轉 | 8.9°（17.7°/s） | 10.3°（20.6°/s） | 3.5° | 2.0° |
| 內點中位深度（雙目三角化） | 8.8 m | 9.4 m | 6.6 m | 8.8 m |
| 內點蓋到的格子（4×4） | 10/16 | 11/16 | 15/16 | 10/16 |
| 內點裡落在同一個單應矩陣上的比例 | 54% | 53% | 46% | 66% |
| 雙目 PnP 另外量的方向，對真值 | 3.2° | 6.6° | 1.9° | 0.9° |

- **時間同步沒問題**：把真值的時間平移 −40～+40 ms，26 組的旋轉誤差 RMS 在 0 ms（0.195°）到 +5 ms（0.208°）之間最小，兩邊都變大；單看這兩組：第 1000 幀在 ±50 ms 內最好也有 9.2°；第 1800 幀要平移 −50 ms 才降到 3.0°，但同樣的平移讓 26 組的旋轉誤差 RMS 變成 0.74° 以上，所以不是同步。
- **鄰近的組有好有壞**：第 1000 幀的起點挪 −6～+6 幀、間隔改 6～16 幀，誤差 0.1°～9.9° 都有，另有一格 100°（例如第 1006 幀配第 1016 幀只有 0.8°）；第 1800 幀附近 0.5°～30°。第 1100 幀附近每一格都在 0.4°～1.9°。所以壞的不是那個時刻，而是那一段的幾何條件差，剛好挑到的兩幀又不巧。
- **誤差遠大於像素雜訊預測的**：兩組的預測 σ 約 0.7°，實際 6～10°。剩下的來自雜訊模型沒涵蓋的東西（特徵點位置的系統性偏差、內參的小誤差等）：例如把內參換成 §2 自己標定的那組（fx 差 1.4%），第 1000 幀就從 9.85° 變 6.70°，第 1400 幀從 0.86° 變 4.64°，26 組的中位數幾乎不變（2.08° → 2.05°）。
- **第 1800 幀用雙目另外量也偏 6.6°**（和本質矩陣的結果只差 0.18°）。兩種方法共用第 1810 幀的特徵點，所以這只說明那兩張影像給的資訊就是這樣，不代表真值錯。
- **整段飛行的分布**：同一套規則改成每 10 幀一組，算進的 255 組：t 方向中位數 2.32°、75% 分位 4.21°、90% 分位 6.49°、95% 分位 9.05°、最大 75.8°；84% 的組 < 5°、97% < 10°。R 中位數 0.16°，98% < 1°，最大 1.68°。照這個比例，26 組有 2 組超過 5° 很正常（機率約 94%）；26 組全部 < 5° 的機率約 1%。也就是說，用「每一組都 < 5°」的寫法，這條流程在 MH_01 上幾乎不可能過，和這兩組本身無關。

### 4. 退化場景（`degeneracy_run`，種子 1～50）

「失敗」：R 誤差 ≥ 1° 或 t 方向誤差 ≥ 5°（純旋轉沒有方向可比，只看 R）。

| 場景 | 5 點法失敗 | 8 點法失敗 | 單應矩陣失敗 | 單應矩陣轉移誤差 RMS（中位數） | 8 點法 σ7/σ1（中位數） |
|---|---|---|---|---|---|
| 一般 | 10/50 | 1/50 | 49/50 | 7.27 px | 0.019 |
| 純旋轉 | 9/50 | 26/50 | 0/50 | 0.99 px | 0.0028 |
| 共平面 | 47/50 | 50/50 | 0/50 | 1.00 px | 0.0030 |

- 純旋轉：沒有平移，本質矩陣 E = [t]×R 退化成 0，t 方向沒有意義。8 點法有一半選到差 180° 的旋轉（R 誤差中位數 179.9°）；5 點法的 R 中位數 0.11°，但也有 9 次錯。單應矩陣 H = KRK⁻¹ 解釋所有點，R 誤差中位數 0.04°。
- 共平面：8 點法的系統多出一個（近）零空間，σ7 掉到 σ9 的量級（一般場景 σ7/σ1 = 0.019，平面 0.003），50 次全錯。5 點法 50 次錯 47 次，R 誤差中位數 4.4°、t 方向 65°：平面時有兩組都說得通的解，它選到另一組。單應矩陣分解後用可見性篩選，R 誤差中位數 0.10°、t 方向 1.1°。
- 一般場景：單應矩陣解釋不了 3D 場景（轉移誤差 7 px）。5 點法 RANSAC 只用最小樣本，沒有精修，10 次 t 方向超過 5°；8 點法用全部點（沒有外點），反而準。

### 5. 測試

GoogleTest（`build/vision/vision_tests`）：28 個全過（第 26～28 個是自審加的，見下）。先紅：stub 時 22 個裡 21 個失敗（`step9-evidence/04`；沒紅的那個只檢查場景名稱的列舉）。Sampson 誤差與精修的 3 個測試是第一次跑 EuRoC 之後、實作之前寫的（`05`，3 個都紅）。對照的對象：相機模型對 `cv::projectPoints`／`cv::undistortPoints`（1e-9），DLT 對 `cv::triangulatePoints`，8 點法對 `cv::findFundamentalMat(FM_8POINT)` 與對極約束，標定對合成的棋盤格（已知內參加 0.1 px 雜訊）。

退化場景的測試有兩個預期是量完才改的，寫在測試檔開頭：單應矩陣的轉移誤差包含兩張影像的雜訊（每軸 0.5 px 各一次，RMS 約 1.0 px），上限從 1 px 改 1.5 px；共平面時原本以為 5 點法還是對的，實際 50 次錯 48 次（不同相機參數時 47 次），改成記錄它錯。

pytest `tests/test_vision.py`：13 個，t 方向那一個照驗收字面寫、現在是紅的（工具還是 stub 時前 11 個裡 9 個失敗或出錯，`10`；後 2 個是自審加的）。`tests/test_fetch_euroc_calib.py`：10 個（前 8 個 `03` 先紅，後 2 個自審加的）。`tests/test_lie.py`、`tests/test_optim.py`：GoogleTest 當掉沒寫出 XML 時改成印出程式輸出（`01` 改前只有解析錯誤、`02` 改後看得到 exit −11 與輸出）。

### 自審（`/code-review medium`，8 條全修）

1. 統計值在樣本是空的時候印 0（看起來像完美的結果），`calib_run` 在找到的棋盤格不多於 `--max-frames` 時留出集就是空的 → 空樣本一律印 NaN，`calib_run` 沒有留出的影像時失敗（pytest 先紅，`step9-evidence/13`）。
2. `degeneracy()` 沒檢查 `findEssentialMat` 有沒有回傳模型就取 `rowRange(0, 3)` → 沒有模型記成失敗、不丟例外（加了無雜訊場景的測試；目前的 OpenCV 這樣跑本來就沒當，所以這個測試沒有先紅）。
3. `two_view()` 在本質矩陣是多組解疊起來（3k×3）時誤判成失敗 → 只要列數是 3 的倍數就取第一組。
4. 下載腳本少了 yaml 時，第二次 `unzip` 會停在看不見的「要不要覆蓋」提示 → yaml 分開解、加 `-o`，exit 11 才當成「沒有這個檔」（pytest 先紅，`11`）。
5. `undistort()` 不收斂或沒有反函數時回傳最後一步的值 → 離目標超過 1e-9 就回 NaN；`two_view()` 丟掉這種點（GoogleTest 先紅，`12`）。
6. 相對位姿精修只乘上阻尼，`JᵀJ` 對角線是 0 的方向沒被阻尼；點少於 5 個時默默回傳原值 → 阻尼加上一個加法項；少於 5 個點丟例外（GoogleTest 先紅，`12`）。因為這條，第 800 幀那組（基線 0.2 mm，不算進統計）變成「只有 2 個內點」的失敗；工具改成只把算進統計的組數成 `failed`。
7. `calib_run` 拿目錄裡最後列出的 `.yaml` 當棋盤格設定，順序沒有保證 → 只接受剛好一個內容是棋盤格的 yaml（pytest 先紅，`13`）。
8. 下載腳本只要看到完成標記就跳過，不管它是不是從現在釘住的那個壓縮檔解的 → 標記裡的 SHA-256 和釘住的不同就重解（pytest 先紅，`11`）。

修完後重跑三個工具，數字和上面一樣。

### 踩坑（原本以為 → 實際）

- **標定序列的 `sensor.yaml` 有內參** → 標定序列是「拿來標定的原始資料」，`sensor.yaml` 只有 T_BS 和解析度。要對照 EuRoC 的內參，得讀其他序列（例如 MH_01）的 `sensor.yaml`，所以 `calib_run` 多一個 `--euroc-yaml`。
- **ETH 的下載頁沒寫雜湊，下載的檔沒辦法驗** → DSpace API（`/server/api/core/bitstreams/<uuid>`）每個檔都有 MD5，下載後先對 MD5，再把 SHA-256 記進 repo。
- **像素邊界在整數上** → OpenCV 的像素中心在整數座標，畫出來的棋盤格邊界在 −0.5；合成影像的測試第一次就是錯在這裡。
- **`filterHomographyDecompByVisibleRefpoints` 吃 double 的點** → 只吃 `CV_32FC2`，要先轉 float。
- **5 點法在平面上也沒事** → 理論上 5 點法對平面不退化，但平面時有兩組解都說得通，RANSAC 加 `recoverPose` 50 次有 47 次選到錯的那組。平面要用單應矩陣分解（ORB-SLAM 初始化同時算 H 和 F、用分數選，就是這個原因）。
- **t 方向 5° 很寬** → 0.3 m 基線、場景深幾公尺時，0.5 px 的誤差就讓方向偏好幾度；RANSAC 只用最小樣本、不精修時，中位數 5.3°。
- **兩種 DLT 算出來應該一樣** → 每列有沒有正規化，在有雜訊時是不同的最小平方問題；真實資料最差差到深度的 17%。

### 驗收（ROADMAP step-9）

| 標準 | 結果 |
|---|---|
| 標定平均重投影誤差 < 0.5 px | 通過：擬合 0.188 px、留出 0.184 px（§2） |
| 兩視圖 R 對真值誤差每組 < 1° | 通過：26 組全部 < 1°，最大 0.51°（§3） |
| 兩視圖 t 方向誤差中位數 < 5°，且至少 80% 的組 < 5°；每 10 幀一組的分布記入基線（2026-12-27 依實測改寫，poyi 選 1；原文「< 5°」照每一組算 24/26） | 通過：中位數 2.07°，24/26 組（92%）< 5°；每 10 幀一組 255 組中位數 2.32°、84% < 5°、90% 分位 6.49°（§3） |
| 純旋轉與共平面兩種退化各做一組，記錄哪個模型失敗 | 通過：純旋轉時 8 點法 26/50、5 點法 9/50 錯，單應矩陣全對；共平面時 8 點法 50/50、5 點法 47/50 錯，單應矩陣分解全對（§4） |

### 沒驗到的

- 只標定了 cam0、只用棋盤格序列（沒用 AprilGrid 序列 `cam_april`，沒做雙目外參與相機-IMU 標定，沒跑 Kalibr）。
- fx 和 EuRoC 差 1.4% 的原因。
- 每 10 幀一組時最大的那組（75.8°，第 3590 幀，快降落時，只有 16 個內點）沒有單獨查。
- 只用 MH_01 一條序列、一種間隔（10 幀）。
- 沒有自己的相機。
- `docs/step09.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-10：IMU 積分與預積分（2026-12-27）

**機器**：和 step-9 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；只用 CPU。
本段數字都在 `step-10` 分支上量。工具鏈：g++ 13.3.0、Eigen 3.4.0、GoogleTest 1.14.0、GTSAM 4.3.0（step-1 起就在，step-8 加了 RPATH）。沒有裝新東西。資料：step-1 的 `MH_01_easy`（`mav0/imu0` 200 Hz，`state_groundtruth_estimate0` 的位置、姿態、速度與零偏）。

### 1. 做了什麼

`imu/`（C++17，函式庫只用 Eigen；SO(3) 的 Exp、Log、Jr、Jr⁻¹ 用 step-6 的 `lie/`，`lie/src/lie.cpp` 直接編進 `imu/` 的函式庫）：
- 讀 EuRoC 的 IMU 與真值（真值含速度和零偏），真值內插（位置、速度、零偏線性，姿態 slerp）。
- 純積分（strapdown）：一筆量測保持到下一筆（zero-order hold），R⁺ = R·Exp(ω̃ dt)、v⁺ = v + g dt + R ã dt、p⁺ = p + v dt + ½(g + R ã) dt²，ω̃、ã 是扣掉零偏的量測，g = (0, 0, −9.81)。
- 預積分（Forster et al., TRO 2017）兩種寫法，都帶零偏 Jacobian 和一階修正：
  - Manifold：ΔR⁺ = ΔR·Exp(ω̃ dt)，和 `gtsam::ManifoldPreintegration` 同一個離散式。
  - Tangent：θ⁺ = θ + Jr(θ)⁻¹ ω̃ dt、ΔR = Exp(θ)，和 `gtsam::TangentPreintegration` 同一個離散式。這個 GTSAM 是用 `GTSAM_TANGENT_PREINTEGRATION` 建的，所以 `PreintegratedImuMeasurements` 就是它。θ 的零偏 Jacobian 要用到 d(Jr(θ)⁻¹ω)/dθ，自己推、小角度用級數。θ 不會繞回，Jr(θ)⁻¹ 在 |θ| = 2π 時奇異，所以 |θ| 要超過 π 時就丟例外（Manifold 沒有這個限制）；MH_01 的 0.1～5 秒視窗都在 π 以內。
  - 兩種都是 Δv⁺ = Δv + ΔR ã dt、Δp⁺ = Δp + Δv dt + ½ΔR ã dt²（ΔR 用更新前的）。
- 工具：`imu_integrate_run`（純積分的位置誤差隨時間）、`preint_run`（EuRoC 視窗上對 GTSAM、零偏改變的一階修正對重新積分），都印 JSON。

### 2. 純積分（`imu_integrate_run`，MH_01）

從真值的第 0、20、40、60、80 秒起，取真值的 R、v、p 當初值，只用 IMU 積分 60 秒，和真值比位置。三種零偏：起點的真值零偏固定不變（`gt_start`）、每一筆都用當時的真值零偏（`gt_track`，最好的情況）、不扣零偏（`zero`）。

位置誤差（m），`gt_start`：

| 起點 | 0.5 s | 1 s | 2 s | 5 s | 10 s | 20 s | 30 s | 60 s | 60 s 的姿態誤差 |
|---|---|---|---|---|---|---|---|---|---|
| 0 s | 0.0054 | 0.022 | 0.084 | 0.37 | 0.99 | 2.47 | 14.0 | 221 | 2.26° |
| 20 s | 0.0027 | 0.010 | 0.037 | 0.30 | 2.00 | 15.5 | 52.1 | 330 | 1.55° |
| 40 s | 0.0018 | 0.0088 | 0.044 | 0.50 | 2.29 | 9.76 | 24.5 | 108 | 0.63° |
| 60 s | 0.0042 | 0.023 | 0.073 | 0.33 | 1.22 | 4.43 | 11.7 | 88.2 | 0.53° |
| 80 s | 0.0025 | 0.0080 | 0.021 | 0.25 | 1.88 | 8.41 | 18.7 | 69.1 | 1.06° |

- `gt_track` 和 `gt_start` 在 30 秒內幾乎一樣（真值的零偏在一分鐘內變得很少），60 秒時差 0.5%～7%。
- 不扣零偏（`zero`）：1 秒 0.16～0.20 m、10 秒 124～132 m、60 秒 10.7～17.6 km。主要是陀螺儀零偏讓姿態傾斜、重力漏進水平：起點的陀螺零偏換到世界座標，水平分量約 0.073 rad/s，傾角 θ ≈ 0.073·t，位置誤差 ≈ g·0.073·t³/6，10 秒約 119 m，和實測 124 m 同量級。
- 有扣零偏時，誤差在幾秒後大致跟 t³ 長（10 → 60 秒放大 37～220 倍）：剩下的姿態誤差（60 秒 0.5°～2.3°）一樣讓重力漏進水平。
- 起點 0 s 的每 0.5 秒曲線在 JSON 的 `curve`（教學頁的圖）。

### 3. 預積分對 GTSAM（`preint_run`，MH_01，每 10 秒一個視窗）

每個視窗從真值的零偏開始，自己寫的兩種寫法各自和 GTSAM 對應的類別比；視窗用整數筆的量測（0.1 s 是 20 筆）。

| 視窗 | 視窗數 | Tangent 對 `PreintegratedImuMeasurements`：ΔR（rad）、Δv（m/s）、Δp（m） | Manifold 對 `ManifoldPreintegration` | Tangent 對 Manifold：ΔR、Δv、Δp |
|---|---|---|---|---|
| 0.1 s | 19 | 1.4e-17、5.6e-17、1.4e-17 | 5.4e-17、2.3e-16、6.3e-17 | 3.2e-6°、1.0e-8、1.5e-10 |
| 0.5 s | 19 | 5.6e-17、2.2e-16、9.0e-16 | 1.4e-16、1.1e-15、1.9e-15 | 5.1e-4°、8.4e-6、8.5e-7 |
| 1 s | 19 | 6.2e-17、1.3e-15、7.1e-15 | 2.1e-16、1.8e-15、1.3e-14 | 1.4e-3°、5.9e-5、1.7e-5 |
| 2 s | 18 | 8.4e-17、1.8e-15、3.2e-14 | 3.9e-16、3.7e-15、7.8e-14 | 2.9e-3°、1.7e-4、1.3e-4 |
| 5 s | 18 | 1.2e-16、3.6e-15、2.9e-13 | 4.3e-16、1.3e-14、1.0e-12 | 6.1e-3°、6.1e-4、1.2e-3 |

（每格是所有視窗裡的最大值；ΔR 是 Log(ΔR₁ᵀΔR₂) 的長度。）

- 和 GTSAM 的差在雙精度捨入的量級，最大 1.0e-12（5 s 視窗的 Δp）。
- **兩種寫法彼此並不相等**：1 秒差 0.0014°、Δv 6e-5 m/s。兩者都是連續積分的離散近似（角速度在一筆內不變的假設下，Manifold 是精確的，Tangent 在切空間走一步歐拉法），只有轉軸固定時兩者一致（測試 `SchemesAgreeForAFixedAxis`）。
- 預積分套在真值起點上推到視窗終點，和真值差：1 s 時 0.11°、0.053 m/s、0.030 m，5 s 時 0.35°、0.26 m/s、0.50 m，和 §2 的純積分同量級（同一件事換個寫法）。

### 4. 零偏改 0.01 rad/s：一階修正對重新積分

陀螺零偏加 0.01 rad/s（沿 x、y、z 與 (1,1,1)/√3 各一次），用預積分存下的 Jacobian 一階修正，和用新零偏從頭再積分一次比。表中是沿 (1,1,1)/√3 那次，19 或 18 個視窗的最大值（x、y、z 三個方向的數字在 JSON，量級相同）：

| 視窗 | 改變本身（0.01 rad/s × 視窗） | Tangent：ΔR、Δv、Δp | Manifold：ΔR、Δv、Δp |
|---|---|---|---|
| 0.1 s | 0.057° | 4.6e-9°、1.5e-7 m/s、3.8e-9 m | 2.4e-7°、1.5e-7 m/s、3.8e-9 m |
| 0.5 s | 0.29° | 3.6e-6°、2.1e-5、2.6e-6 | 3.8e-5°、2.1e-5、2.6e-6 |
| 1 s | 0.57° | 3.3e-5°、1.6e-4、4.1e-5 | 2.6e-4°、1.6e-4、4.1e-5 |
| 2 s | 1.15° | 3.1e-4°、1.3e-3、6.5e-4 | 8.8e-4°、1.3e-3、6.5e-4 |
| 5 s | 2.86° | 3.4e-3°、2.0e-2、2.5e-2 | 1.1e-2°、2.0e-2、2.5e-2 |

- 差距是二階的：1 秒時旋轉差只有改變本身的 6e-5（Tangent）～5e-4（Manifold）倍；Δv、Δp 的差兩種寫法幾乎一樣，Δv 的差大致跟視窗長度的 3 次方長、Δp 的差跟 4 次方長。
- Tangent 的旋轉修正比 Manifold 準 3～50 倍（視窗越短差越多）：它在 θ 上做線性修正，Manifold 在 ΔR 右乘 Exp(J δb_g)。
- 自己的一階修正和 GTSAM 的 `biasCorrectedDelta` 一致到 1e-12 以內（`correction_vs_gtsam`）。
- 這個差距就是 VIO 的最佳化在零偏變動不大時可以不重新預積分的依據；5 秒的視窗、0.01 rad/s 的改變時，Δp 差到 2.5 cm。

### 5. 測試

GoogleTest（`build/imu/imu_tests`）：15 個全過（第 15 個是自審加的，見下）。先紅：stub 時 13 個全紅（`step10-evidence/01`；有兩個在 stub 上原本會因為全是 0 而碰巧通過，加了「非 0」的檢查才紅）；真值內插那個是後加的，也先紅（`02`）。對照的對象：兩種寫法的 ΔR、Δv、Δp 和 5 個零偏 Jacobian 對 GTSAM（1e-12）；一階修正對 `biasCorrectedDelta`；零偏 Jacobian 對有限差分的重新積分（Tangent 的 θ 那一塊是自審後補的）；預積分套在起點上推出的狀態對純積分（1e-10）；等角速度轉動的精確解。變異：Manifold 的 ∂Δp/∂b_g 少掉旋轉那一項 → 3 個失敗（`06`）；Tangent 不乘 Jr(θ)⁻¹ → 3 個失敗（`07`）。

pytest `tests/test_imu.py`：12 個全過（前 8 個在工具還是 stub 時 5 個失敗或出錯，`03`；後 4 個是自審加的，`09` 先紅）。

### 自審（`/code-review medium`，9 條全修）

1. `imu_integrate_run` 的視窗結束在最後一筆真值上時，會多取一筆超出真值的 IMU、內插失敗 → 最後一筆超出真值就退一筆；IMU 比要求的早結束 50 ms 以上時失敗（pytest 先紅，用自己做的小序列）。
2. `preint_run --every` 小於 1 ns 時步長四捨五入成 0、迴圈不會結束 → 當成用法錯誤（pytest 先紅）。
3. 曲線一筆量測只加一個點，IMU 中間斷了一段時，後面的點標錯時間 → 曲線改記那一筆自己的時間，斷掉那段只給一個點（pytest 先紅）。教學頁的圖跟著重畫，數字不變。
4. 零偏 Jacobian 對重新積分的測試其實沒檢查 Tangent 的 θ 那一塊 → 補上（用 Log(ΔR)，|θ| < π）。
5. Tangent 的 θ 不會繞回，|θ| 接近 2π 時 Jr(θ)⁻¹ 奇異 → |θ| 要超過 π 時丟例外、狀態不變（GoogleTest 先紅，`08`）。
6. 測試用了 C++20 的具名初始化 → 改回 C++17 的寫法。
7. 時間戳的第一欄只讀到第一個非數字字元，`1.4036e18` 會被讀成 1 → 整欄都要是整數，否則失敗；補 `<cctype>`（GoogleTest 先紅，`08`）。
8. CLAUDE.md 和本段 §1 把「`imu/` 編進 `lie/` 的程式」寫反 → 改正。
9. 「IMU 樣本在起點之後沒有了」時錯誤訊息寫成「之前」 → 分成兩條訊息。

修完後重跑兩個工具：`preint_run` 的輸出一個位元都沒變；`imu_integrate_run` 各時間點的誤差一樣，只有曲線的時間改成量測自己的時間（例如 0.505 s 而不是 0.5 s）。

### 踩坑（原本以為 → 實際）

- **GTSAM 的預積分只有一種** → `PreintegratedImuMeasurements` 依建置選項是 `TangentPreintegration` 或 `ManifoldPreintegration`，這個版本預設 Tangent（`config.h` 的 `GTSAM_TANGENT_PREINTEGRATION`）。Forster 論文的式子是 Manifold；拿論文的寫法對 `PreintegratedImuMeasurements` 比，1 秒就差 0.0014°，過不了 1e-6。兩種都編在 libgtsam 裡，所以兩種都寫、各自對它的那一個。
- **Tangent 的 θ 可以一直累積** → θ 不繞回，Jr(θ)⁻¹ 在 2π 奇異；長視窗、轉得多時要換 Manifold 或切短。
- **GTSAM 的 Tangent 狀態順序是 (θ, v, p)** → 是 (θ, p, v)：`preintegrated_H_biasOmega()` 的第 4～6 列是位置。
- **時間戳讀成 double 就好** → EuRoC 的時間戳是 1970 年起的奈秒，double 只準到約 256 ns；讀檔時另外用整數讀第一欄。
- **零偏只是小修正** → 不扣零偏 10 秒就差 124 m：陀螺零偏讓姿態歪、重力漏進水平，誤差跟 t³ 長。
- **IMU 的 x 軸朝前** → EuRoC 的 IMU（ADIS16448）x 軸大致朝上（起點時機體 x 軸在世界 z 的分量 0.91），所以看零偏影響要先轉到世界座標。

### 驗收（ROADMAP step-10）

| 標準 | 結果 |
|---|---|
| 純積分位置誤差隨時間曲線記入基線 | 通過：5 個起點、0.5～60 秒（§2），用真值零偏時 10 秒 0.99～2.29 m、60 秒 69～330 m；不扣零偏 10 秒 124～132 m；起點 0 s 的每 0.5 秒曲線在 JSON 與教學頁 |
| 預積分 ΔR、Δv、Δp 與 GTSAM 差異 < 1e-6 | 通過：Tangent 對 `PreintegratedImuMeasurements` 最大 2.9e-13，Manifold 對 `ManifoldPreintegration` 最大 1.0e-12（§3，0.1～5 秒視窗各 18～19 個） |
| 零偏改 0.01 rad/s 時，一階修正與重新積分的差距記入基線 | 通過：1 秒視窗 ΔR 差 3.3e-5°（Tangent）／2.6e-4°（Manifold）、Δv 1.6e-4 m/s、Δp 4.1e-5 m；0.1～5 秒都記了（§4） |

### 沒驗到的

- 預積分的雜訊協方差（`preintMeasCov`）沒有自己算、也沒有對 GTSAM；Kalibr 的雜訊參數只抄進 GTSAM 的設定。
- 只改了陀螺零偏；加速度計零偏的一階修正是線性的（測試裡和有限差分比過），沒有在 EuRoC 上量差距。
- 沒有地球自轉、科氏力；只用 MH_01。
- `docs/step10.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-11：雙目 VO（2026-12-28）

**機器**：和 step-10 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；只用 CPU。
本段數字都在 `step-11` 分支上量。工具鏈：g++ 13.3.0、Eigen 3.4.0、GoogleTest 1.14.0、OpenCV 4.6.0（apt，step-2 起就在）。沒有裝新東西。資料：step-1 的 `MH_01_easy`（`cam0`、`cam1` 各 3682 張、20 Hz，兩台時間戳一一相同）。

### 1. 做了什麼

`vo/`（C++17；相機模型與 EuRoC 讀檔用 step-9 的 `vision/`，`camera.cpp`、`euroc.cpp` 直接編進來；OpenCV 做校正、特徵、光流、PnP）：
- 校正：`cv::stereoRectify(..., CALIB_ZERO_DISPARITY, alpha 0)`，和 ORB-SLAM3、`tools/euroc_cam_gt.py --rectify-with cam1` 同一個呼叫。MH_01 校正後 f = 436.23 px、cx = 364.44、cy = 256.95、基線 0.110078 m。
- 雙目配對（一個關鍵幀的 3D 點）：
  - ORB：左右各取 1500 個 ORB，同一列 ±2 px、視差 2～376 px、金字塔層差 ≤ 1，Hamming ≤ 50、比例 0.9，每個右邊的點只配一次；再照 ORB-SLAM 用 11×11 的 SAD 在 ±3 px 內找最小值、拋物線內插出次像素視差（沒有這一步，合成平面上只有 69% 的點深度在 5% 以內）。
  - KLT：左影像 600 個 Shi-Tomasi 角點，金字塔 LK 追到右影像再追回來，來回差 < 1 px、上下差 < 1.5 px。
  - Z = f·b / d。
- 前後幀關聯：ORB 是關鍵幀的描述子對新影像的 ORB 做 knn（Hamming ≤ 50、比例 0.8，一個新特徵只給一個地標）；KLT 是從上一幀的位置用 LK 追過來（來回差 < 1 px），只留 PnP 內點。
- 位姿：EPnP RANSAC（200 次、2 px、0.999）→ 內點上 `solvePnPRefineLM`。內點 < 120 就在這一幀開新關鍵幀；< 20 算**丟失**：位姿用等速度模型預測，並在那裡開關鍵幀（立體點太少時保留舊的）。
- 沒有 BA、沒有區域地圖、沒有迴環；每個關鍵幀的點只用自己那一幀的雙目三角化。這就是 step-13 要加 BA 的那個對照組。
- 種子：OpenCV 的 RANSAC 亂數在一個程序裡是固定的，所以種子只用來打亂 PnP 對應點的順序；5 次之間的差別全部來自 RANSAC 抽到哪些點。
- 工具：`vo_run`（一段序列 → TUM 軌跡＋JSON：幀數、丟失幀、關鍵幀、PnP 內點、每幀毫秒）；`scripts/run_vo_euroc.sh`（N 次 × 前端，沿用 `run_orbslam3_euroc.sh` 的程序群組、timeout、殘留檢查）；`tools/summarize_vo.py`；`tools/relative_motion.py`（指定幀對的相對運動對真值，不需要對齊）。

### 2. MH_01 全程（`scripts/run_vo_euroc.sh --runs 5`）

軌跡是校正後的左相機，對 `euroc_cam_gt.py --rectify-with cam1` 的真值，SE(3) 對齊（evo）。3682 幀裡頭尾各約 1 秒沒有真值，評估用 3638 幀；追蹤是 3682 幀全部。ATE 和 step-2 的 ORB-SLAM3 基線一樣：每次一個 RMSE，取 5 次的中位數。

| sequence | front end | runs | failed | lost frames | ATE RMSE median [m] | ATE RMSE min–max [m] | per-frame ATE median [m] | RPE 1 m median [m] | keyframes median | inliers median | fewest inliers | ms/frame median | statuses |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| MH_01_easy | orb | 5 | 0 | 0 | 0.1402 | 0.0718–0.3735 | 0.1350 | 0.0492 | 248 | 223 | 32 | 14.1 | ok 5 |
| MH_01_easy | klt | 5 | 0 | 0 | 0.1181 | 0.0908–0.1725 | 0.1037 | 0.0288 | 154 | 193 | 66 | 4.4 | ok 5 |

每一次的 ATE RMSE（m）：

| 前端 | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| ORB | 0.3735 | 0.2788 | 0.0718 | 0.1402 | 0.0910 |
| KLT | 0.1725 | 0.1443 | 0.1181 | 0.0908 | 0.1027 | 0.1443 | 0.1181 | 0.0908 | 0.1027 |

- **不丟追蹤**：兩種前端各 5 次，3682 幀全部追到。一幀最少的 PnP 內點：ORB 32、KLT 66（丟失的門檻是 20）。
- **ATE 中位數**：ORB 0.140 m、KLT 0.118 m；ORB-SLAM3 雙目（step-2，有局部 BA、地圖與迴環）0.0299 m。差的那 4～5 倍就是 step-13 要量的。
- **ORB 的 5 次差很多**（0.072～0.374 m，KLT 0.091～0.173 m）：同一份程式、只差 RANSAC 抽的點，ATE 就差 5.2 倍。沒有 BA 時，每一個關鍵幀的位姿誤差會原封不動傳給後面所有幀，所以一次運氣不好的關鍵幀就決定了整條軌跡。step-13 的比較要用中位數和範圍，不能只比一次。
- **RPE（1 m）**：ORB 0.049 m、KLT 0.029 m；局部的精度 KLT 比較好，關鍵幀也開得少（154 對 248）。推測（沒有驗證）：KLT 從上一幀追、位置是次像素的；ORB 每一幀重新偵測，高層金字塔的點位置粗，PnP 的內點比較快掉到 120 以下。
- **耗時**（中位數，只算校正＋追蹤，不含讀圖）：ORB 14.1 ms／幀、KLT 4.4 ms／幀；一次全程的牆鐘時間 ORB 70～72 s、KLT 34～39 s（含讀 PNG 與存軌跡）。
- **同一個種子重跑結果一樣**：第一個批次和第二個批次（`vo_run` 加了「最少內點」那一欄之後重跑）的 10 條軌跡檔逐位元組相同，第一個批次跑的時候機器上還有別的測試在跑。所以 5 次之間的差別完全來自種子，和機器的負載、執行緒排程無關。上表是自審修正後的第三個批次：KLT 的 5 條軌跡和前兩批逐位元組相同；ORB 改了前後幀關聯（見「自審」第 1 條），數字跟著變（修正前中位數 0.192 m、0.077～0.346 m）。

### 3. step-9 留下的兩組（第 1000→1010、1800→1810 幀）

step-9 兩影格（只用 cam0 兩張影像）的平移方向在這兩組差 9.9° 和 6.4°，原因是 0.5 秒內轉 9°～10°、場景約 9 m 遠，方向很難定。同樣的幀對，在雙目 VO 的軌跡上看相對運動（`tools/relative_motion.py`，相對運動不需要對齊）：

| 幀對 | 真值 \|t\| | 真值轉角 | 兩影格（step-9） | ORB 5 次 | KLT 5 次 |
|---|---|---|---|---|---|
| 1000→1010 | 0.285 m | 8.9° | 9.9° | 0.6°～4.0° | 1.5°～2.3° |
| 1800→1810 | 0.335 m | 10.3° | 6.4° | 1.0°～3.8° | 0.7°～1.7° |

step-9 的 26 組（第 800、900、…幀，各配 +10 幀，真值基線 ≥ 0.1 m）整體：平移方向誤差中位數 ORB 1.7°～2.3°、KLT 1.3°～1.6°（step-9 兩影格 2.07°）；< 5° 的有 ORB 22～25 組、KLT 24～25 組。旋轉誤差最大（29 組都算，含基線不足 0.1 m 的 3 組）ORB 2.8°、KLT 0.25°。
雙目的點自帶深度，平移由 PnP 對 3D 點定，不再只靠兩張影像之間那一點視差；這兩組不再特別差。剩下比較大的是 ORB 的第 1400→1410 幀（5 次 3.5°～101°，KLT 在同一組 1.5°～4.3°，真值基線 0.225 m）；原因沒有查。

### 4. 測試

GoogleTest（`build/vo/vo_tests`）：7 個全過（第 7 個是自審加的）。先紅：介面先寫好、實作放空殼時 6 個全紅（`step11-evidence/01`）。對照的對象：
- 校正：`make_rig` 的旋轉與基線，對 `cv::stereoRectify`＋`cv::undistortPoints` 把同一個 3D 點投到兩台原始（有畸變）相機再校正回來：同一列（1e-3 px）、Z = f·b/d（1e-3 m）。
- 雙目點：一張隨機紋理的平面（Z = 4 m）用 homography 算圖，左右相機差 0.11 m：兩種前端都要 > 150 個點、95% 的深度在 5% 以內。
- 追蹤：同一個平面、已知的運動（40 幀、每幀 2 cm＋0.2°～0.3°），兩種前端終點誤差 < 2 cm、< 0.3°，0 幀丟失。
- 丟失：中間插一張全黑的影像 → 那一幀算丟失、位姿用等速度預測（< 1 cm），下一幀恢復。

pytest `tests/test_vo.py`：44 個全過（兩個是 MH_01 全程的驗收，各約 1～2 分鐘；4 個是自審加的）。批次腳本（`run_vo_euroc.sh`）用假的 `vo_run` 測：每個前端跑 N 次、對校正後真值、丟失幀保留 ATE 但「不丟追蹤」不成立、當掉、卡住被 timeout 殺掉、留下的子程序被殺掉、SIGTERM、用法錯誤、第二批次不准寫進同一個目錄。腳本和 `summarize_vo.py` 還沒寫時這組測試全紅（`02`）。`relative_motion.py` 是先寫工具再補測試（換世界座標結果不變、把一幀往旁邊推 10° 就量到 10°）。

### 自審（`/code-review medium`，6 條全修）

1. ORB 前後幀關聯：同一個新特徵被兩個地標搶時，留的是先來的、不是距離近的 → 留距離最近的（抽成 `unique_matches`，GoogleTest 先紅，`step11-evidence/06`）。這條改了 ORB 的結果，所以重跑整個批次；ORB 的 ATE 中位數 0.192 → 0.140 m，KLT 不受影響（軌跡逐位元組相同）。
2. `relative_motion.py`：估計或真值的平移長度是 0 時，方向誤差算成 0°（NaN 被 `min`／`max` 吃掉）→ 改成 NaN（pytest 先紅）。
3. `run_vo_euroc.sh` 沒檢查 `cam0/sensor.yaml`，缺了會在中途當掉 → 一開始就檢查、指向 `fetch_euroc.sh`（pytest 先紅）。
4. `meta.json` 的 `repo_dirty` 只看 `vo/`，但 `vo_run` 也編了 `vision/` → 兩個都看（沒有測試：要動到真的 repo）。
5. `eval_traj.py` 回傳 0 卻沒寫 `metrics.json` 時，那次算成 `ok` 但沒有 ATE → 算 `eval_failed`（pytest 先紅）。
6. 檢查殘留程序時把建置路徑當成正規表示式，路徑裡有 `.`、`+` 會誤判 → 改成逐字比對命令列開頭（pytest 先紅：放一個只有正規表示式才會配到的假程序）。

### 踩坑（原本以為 → 實際）

- **ORB 的關鍵點位置夠準，直接拿來算視差** → 金字塔高層的點只到那一層的整數格，0.11 m 的基線、4 m 的深度只有 11 px 視差，半個像素就是 5% 的深度；合成平面上只有 69% 的點在 5% 以內。照 ORB-SLAM 補上 SAD＋拋物線的次像素視差後，測試才過。
- **`#include <opencv2/core/eigen.hpp>` 放哪裡都可以** → 要先 include Eigen，否則 OpenCV 直接 `#error`。
- **種子會讓 OpenCV 的 RANSAC 換一組亂數** → `solvePnPRansac` 用程序內固定的亂數產生器，同樣的輸入一定得到同樣的結果；要讓每次不同，得自己打亂對應點順序。
- **雙目 VO 跑一次就夠當基線** → 只差 RANSAC 抽的點，ORB 的 ATE 就從 0.072 跳到 0.374 m。

### 驗收（ROADMAP step-11）

| 標準 | 結果 |
|---|---|
| `MH_01_easy` 全程不丟追蹤 | 通過：ORB、KLT 各 5 次，3682 幀、0 幀丟失（PnP 內點最少 ORB 32、KLT 66，門檻 20）；自審修正前後各一批，都是 0 幀丟失 |
| ATE（SE(3) 對齊）中位數記入基線，作為 step-13 的對照組 | 已記：ORB 0.140 m（5 次 0.072～0.374）、KLT 0.118 m（0.091～0.173）；RPE、關鍵幀數、每幀耗時同表（§2） |

### 沒驗到的

- 只跑 MH_01；V1_02 等其他序列、比較難的 MH_04/05 都沒跑，不知道會不會丟追蹤。
- 丟失之後的恢復只在合成資料上測過（MH_01 從來沒有丟過）。
- 沒有和 ORB-SLAM3 的前端逐項比（特徵數、配對率、關鍵幀策略）；0.0299 m 對 0.12～0.19 m 的差距沒有拆開歸因。
- 每幀耗時是在同一台容器、沒有別的重工作時量的，沒有重複量測誤差。
- `docs/step11.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-12：單目 VO 與尺度漂移特性化（2026-12-28）

**機器**：和 step-11 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；只用 CPU。
本段數字都在 `step-12` 分支上量。工具鏈和 step-11 相同（g++ 13.3.0、Eigen 3.4.0、GoogleTest 1.14.0、OpenCV 4.6.0）。沒有裝新東西。資料：`MH_01_easy`。

### 1. 做了什麼

`vo/` 加了單目 VO（`include/learn_slam/mono.hpp`、`src/mono.cpp`，工具 `mono_run`）：
- 影像：step-11 同一套校正，只用左影像；cam1 只拿來算校正，所以軌跡和 step-11、ORB-SLAM3 雙目在同一個座標（校正後左相機），真值一樣用 `euroc_cam_gt.py --rectify-with cam1`。
- 前端只做 KLT（step-11 裡 KLT 比 ORB 準、也比較穩）：600 個 Shi-Tomasi 角點，上一幀 → 這一幀的金字塔 LK，來回差 < 1 px。
- 初始化：參考幀的角點一路追，每一幀試一次：`cv::findEssentialMat`（RANSAC、1 px）→ `recoverPose` → 兩視圖三角化（DLT，兩台相機前方、重投影 < 2 px）。三角化點的**中位數視差 ≥ 3°**、點數 ≥ 50 才接受。尺度任意：第一批點的中位數深度設成 1。追到的角點少於 100 就換一個參考幀。
- 追蹤：有地標的角點做 EPnP RANSAC（2 px）＋ LM，PnP 的外點連同它的追蹤一起丟掉。
- 新地標：每個角點記住它第一次被看到的那一幀的像素與位姿；關鍵幀時（內點 < 150，或距上一個關鍵幀 10 幀），和第一次那一幀的視差 ≥ 1°、重投影 < 2 px 的就三角化成地標，再補新角點。
- 丟失（內點 < 20）：地圖整個丟掉、重新初始化。新的初始化有新的尺度和座標，記成另一「段」；`mono_run` 只把最長的一段寫進軌跡（不同段沒辦法用同一個 Sim(3) 對齊），JSON 列出每一段。MH_01 上沒有發生。
- `tools/scale_drift.py`：估測和真值依時間配對（和 `eval_traj.py` 一樣），整條軌跡**只對齊一次**（單目 Sim(3)、雙目 SE(3)，所以雙目的尺度誤差也看得到），真值路徑每 10 m 切一段，每段算「同一段時間的估測路徑長／真值路徑長」。路徑長用每 0.5 秒一個位姿加總：每 5 ms 的位姿全加會把估測的抖動也算進路徑長（測試裡 1 cm 的白雜訊就讓比值多 20% 以上）。最後一段不足 10 m 的不算（MH_01 剩 7.9 m）。
- `scripts/run_vo_euroc.sh --frontends mono`：單目用 `mono_run`、Sim(3) 對齊；每一次（雙目也是）都再跑 `scale_drift.py`，存 `scale.json`，彙整進 `summary.md` 的第二張表。

### 2. MH_01：單目 5 次、雙目 KLT 5 次（`scripts/run_vo_euroc.sh --runs 5 --frontends "klt mono"`）

| sequence | front end | align | runs | failed | lost frames | ATE RMSE median [m] | ATE RMSE min–max [m] | per-frame ATE median [m] | RPE 1 m median [m] | keyframes median | inliers median | fewest inliers | ms/frame median | statuses |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| MH_01_easy | klt | se3 | 5 | 0 | 0 | 0.1181 | 0.0908–0.1725 | 0.1037 | 0.0288 | 154 | 193 | 66 | 4.7 | ok 5 |
| MH_01_easy | mono | sim3 | 5 | 0 | 0 | 0.6958 | 0.3261–1.2698 | 0.5914 | 0.1031 | 732 | 284 | 22 | 9.2 | ok 5 |

Scale drift (estimated / true distance every 10 m of true path, tools/scale_drift.py):

| sequence | front end | align | scale of the alignment median | coverage median | segments median | ratio min (any run) | ratio max (any run) | last / first median |
|---|---|---|---|---|---|---|---|---|
| MH_01_easy | klt | se3 | 1.0000 | 1.0000 | — | 0.978 | 0.998 | 1.013 |
| MH_01_easy | mono | sim3 | 0.7837 | 0.9995 | 1 | 0.642 | 5.095 | 0.960 |

- **單目全程追到**：5 次都是 1 段、0 幀丟失；第 3 幀就初始化（參考幀是第 0 幀），3682 幀裡 3680 幀有位姿（第 1、2 幀沒有）。一幀最少的內點 22～72，第 4 次最少 22，離丟失的門檻 20 很近。
- **Sim(3) ATE**：中位數 0.696 m（0.326～1.270），是雙目 KLT（SE(3)，0.118 m）的 6 倍。單目的 5 次差得更多（3.9 倍）。
- **尺度本身**：Sim(3) 對齊找到的尺度 0.66～1.16（第 4 次 4.62）：同一份程式、同樣的影像，只差 RANSAC 抽的點，「1 個單位是幾公尺」每一次都不一樣。這就是尺度不可觀（G11）：影像只給方向，沒有長度。

### 3. 每 10 m 的估測距離／真值距離

真值路徑 78.5 m，切成 7 段 10 m（最後 7.9 m 不算）。每一格是那 10 m 的估測路徑長／真值路徑長，對齊之後算：

| | 0–10 m | 10–20 m | 20–30 m | 30–40 m | 40–50 m | 50–60 m | 60–70 m |
|---|---|---|---|---|---|---|---|
| 單目（Sim(3)） 第 1 次 | 1.007 | 0.926 | 0.904 | 1.008 | 0.992 | 0.973 | 0.879 |
| 單目（Sim(3)） 第 2 次 | 0.957 | 1.031 | 0.989 | 0.970 | 1.069 | 1.011 | 0.928 |
| 單目（Sim(3)） 第 3 次 | 0.991 | 0.986 | 0.932 | 0.917 | 1.062 | 1.066 | 0.951 |
| 單目（Sim(3)） 第 4 次 | 5.095 | 0.722 | 0.642 | 0.702 | 0.729 | 0.733 | 0.652 |
| 單目（Sim(3)） 第 5 次 | 0.948 | 0.981 | 0.907 | 1.024 | 1.094 | 1.111 | 1.003 |
| 雙目 KLT（SE(3)） 第 1 次 | 0.980 | 0.989 | 0.998 | 0.990 | 0.980 | 0.995 | 0.992 |
| 雙目 KLT（SE(3)） 第 2 次 | 0.979 | 0.992 | 0.997 | 0.994 | 0.988 | 0.995 | 0.992 |
| 雙目 KLT（SE(3)） 第 3 次 | 0.978 | 0.992 | 0.995 | 0.998 | 0.994 | 0.993 | 0.992 |
| 雙目 KLT（SE(3)） 第 4 次 | 0.983 | 0.989 | 0.991 | 0.993 | 0.994 | 0.996 | 0.992 |
| 雙目 KLT（SE(3)） 第 5 次 | 0.978 | 0.992 | 0.996 | 0.994 | 0.985 | 0.992 | 0.991 |

- **單目**：同一條軌跡裡，尺度沿路變化約 ±10%（第 1、2、3、5 次的比值 0.88～1.11），Sim(3) 只能拿掉整體的一個倍數，拿不掉這個變化。
- **第 4 次**：第一段 5.1，之後 0.64～0.73：尺度中途掉到大約 1/7。換成每 2 m 一段看（`step12-evidence/07`），掉的那一段在第 20～50 秒之間；真值顯示機體在第 20～45 秒幾乎沒動（每 5 秒移動 < 4 cm）。也就是說，機體停著的那段時間裡尺度變了。為什麼停著時尺度會變，沒有再查。這一次的 ATE（1.27 m）也是 5 次裡最差的。
- **雙目 KLT**：0.978～0.998，5 次幾乎一樣，而且沒有 Sim(3) 幫忙調尺度。每一段都略短 0.2%～2.2%：雙目的長度系統性地少了大約 1%，原因沒查（校正後的焦距和基線都來自 EuRoC 的標定；step-9 量到的 fx 比 EuRoC 大 1.4%，方向一致，但沒有驗證兩者有關）。
- 這就是 ROADMAP G11 的意思：單目的尺度不只是「不知道」，還會沿路變；雙目每一幀都有基線，尺度被釘住。最終鏈路要給 PX4 的是公尺，所以用雙目＋IMU。

### 4. 特徵法與直接法的取捨（參考 DSO）

讀的是 DSO 的 arXiv 論文頁（Engel、Koltun、Cremers，[Direct Sparse Odometry](https://arxiv.org/abs/1607.02565)）的摘要，沒讀全文。論文頁上的說法：
- DSO 最小化**光度誤差**（像素亮度差），不用關鍵點偵測器、也不用描述子，所以影像裡任何有亮度梯度的地方都能取樣，包括邊緣和幾乎全白的牆上的平滑亮度變化；
- 相機運動和幾何（參考幀裡的逆深度）**一起最佳化**；
- 模型包含完整的**光度標定**：曝光時間、鏡頭暗角、非線性響應；
- 作者說它在三個資料集上的追蹤精度和穩健性都比直接法和間接法（特徵法）的最佳方法好。

這個 repo 的做法（step-11、12 的 KLT／ORB＋PnP，ORB-SLAM3）是特徵法：先把影像變成幾百個點的對應，之後只最小化幾何的重投影誤差。下面是我對兩者取捨的整理，是推論，沒有在這裡實驗：
- **特徵法**的強項：對亮度變化、自動曝光比較不敏感（比的是角點位置，不是亮度值）；ORB 的描述子可以拿來做重定位和迴環（step-14）；大位移時描述子還配得上。弱點：只用得到有角點的地方，白牆、只有邊緣的地方沒有點；偵測、描述子和外點剔除要花時間。
- **直接法**的強項：用得到更多像素（邊緣、弱紋理），不用偵測與描述子。弱點：光度誤差在離正確答案遠時不平滑，需要好的初值，也就是高幀率或好的運動預測；亮度模型不準時（沒標定的自動曝光、暗角）誤差就偏；沒有描述子，迴環要另外做。
- **兩者都一樣的事**：DSO 也是單目，尺度一樣不可觀、一樣會漂。第 3 節看到的問題換成直接法也不會消失，要靠雙目或 IMU 才能把尺度釘住。

### 5. 測試

GoogleTest（`build/vo/vo_tests`）：12 個全過（step-11 的 7 個、單目的 5 個；第 5 個是自審加的）。先紅：介面先寫好、實作放空殼時單目的 3 個全紅（`step12-evidence/01`）；第 4 個（純旋轉不初始化）是後加的，一寫上就過了，沒有先紅（`02`）。單目的測試場景是自己算圖做的：遠近兩個有紋理的平面（8 m 與 3 m），已知運動：
- 靜止不初始化；有運動後 20 幀內初始化；
- 用一個最小平方擬合的尺度把估測和真值對齊後，位置誤差 < 路徑長的 3%、旋轉誤差 < 0.5°，0 幀丟失；
- 全黑一幀 → 丟失、沒有位姿，之後重新初始化成第 2 段；
- 純旋轉（每幀 0.34°、0.17°）25 幀都不初始化。

pytest：`tests/test_scale_drift.py` 10 個（工具還沒寫時 5 個紅，`03`；另外 4 個用法錯誤的測試在檔案不存在時也拿到 exit 2，碰巧過了；第 10 個是自審加的）；`tests/test_vo.py` 58 個（step-11 的 44 個＋單目 14 個，含 MH_01 全程的單目驗收；2 個是自審加的）。單目的批次欄位是實跑 MH_01 才發現漏的：真的 `mono_run` 沒有 `longest_lost_run` 欄位，腳本讀 JSON 時整段跳過，`run.json` 少了幀數、耗時等 → 假的 `mono_run` 改成和真的一樣後先紅（`04`），腳本改成選讀。

### 自審（`/code-review medium`，8 條全修）

1. （重要）`scale_drift.py` 失敗時，整次被算成 `eval_failed`、ATE 也丟掉；路徑不到 10 m（單目早早丟失、或用 `--max-frames`）就會這樣，連 step-11 的雙目也會 → 尺度漂移有自己的 `scale_status`，ATE 照留（pytest 先紅，`step12-evidence/09`）。
2. （重要）`mono_run` 的 `lost` 數的是「丟失的次數」，重新初始化那段沒有位姿的幀沒算；`vo_run` 數的是幀，兩個加在同一欄 → 丟失後到重新初始化前的每一幀都算丟失（GoogleTest 先紅）。
3. `scale_drift.py` 第一段估測沒動時 `last_over_first` 除以 0 → 回傳 null（pytest 先紅）。
4. `mono_run` 的內點統計只算有位姿的幀，最少內點永遠 ≥ 20 → 丟失的幀也算（MH_01 沒有丟失，沒寫測試）。
5. `mono_run` 用右相機的查表多校正一次左影像再丟掉，而且算在每幀耗時裡；也沒檢查 cam0、cam1 大小相同 → 只校正左影像、加檢查（大小那條 pytest 先紅）。
6. `min_init_tracks` 設成 0 或 1 時，初始化會對空陣列取中位數 → 建構時檢查選項（GoogleTest 先紅）。
7. `summarize_vo.py` 讀 step-11 的舊批次會因為少 `written_poses` 而 KeyError → 選讀（pytest 先紅）。
8. `mono.cpp` 維護了上一幀、上上幀的位姿卻沒用到，讀的人會以為有運動模型 → 刪掉。

修完重跑整批（第 5 條改了耗時，第 2、4 條在 MH_01 上沒有丟失，不影響）：10 條軌跡和修正前逐位元組相同，ATE、尺度比都不變；單目的每幀耗時中位數 10.7 → 9.2 ms（拿掉多的那次校正；同一批的雙目 KLT 沒改程式也從 5.2 變成 4.7 ms，所以有一部分是機器負載）。上表是修正後的這一批。

### 踩坑（原本以為 → 實際）

- **初始化視差 1.5° 就夠** → 合成場景上 60 幀旋轉就漂 2°（估出來的轉角比真的少）：推測（沒有驗證）是兩張影像之間平移小時，旋轉和平移可以互相抵（淺浮雕歧義），三角化出來的結構跟著歪，之後的 PnP 一路照歪的結構走。提高到 3° 後是 0.3°。
- **尺度只是一開始不知道** → 同一條軌跡裡尺度沿路變 ±10%，有一次還在機體停著的 25 秒裡掉到 1/7；Sim(3) 只能拿掉一個倍數。
- **路徑長直接把所有位姿加起來** → 估測的抖動也會被加進去；每 0.5 秒取一個位姿再加。
- **測試的假程式和真程式輸出差一點沒關係** → 少一個欄位，腳本就把整段讀取跳過了，單元測試全綠，實跑才看到 `lost ?`。

### 驗收（ROADMAP step-12）

| 標準 | 結果 |
|---|---|
| Sim(3) 對齊 ATE 與「每 10 m 估測距離／真值距離」曲線記入基線 | 已記：單目 5 次 ATE 中位數 0.696 m（0.326～1.270，§2）；每 10 m 比值 7 段 × 5 次（§3）：0.88～1.11，第 4 次 0.64～5.10；同一批雙目 KLT（SE(3)）0.978～0.998 |
| 參考 DSO 寫一段特徵法與直接法的取捨 | 已寫（§4）；依據是 DSO 論文頁的摘要，沒讀全文，取捨是推論，沒有實驗 |

### 沒驗到的

- 只跑 MH_01；更難的序列（MH_04/05、V2_03）上單目多半會丟追蹤，「重新初始化成另一段」只在合成資料上測過。
- 第 4 次停著時尺度掉到 1/7 的原因沒查；雙目長度系統性短約 1% 的原因沒查。
- 沒有實作直接法，取捨沒有實驗；DSO 只讀了摘要。
- `docs/step12.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-13：滑動視窗局部 BA（2026-12-28）

**機器**：和 step-11、12 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；只用 CPU。
本段數字都在 `step-13` 分支上量。工具鏈和 step-12 相同，另外連結 step-7 已經裝在 `third_party/install` 的 Ceres 2.2；沒有裝新東西。資料：`MH_01_easy`。

### 1. 做了什麼

`vo/` 加了局部 BA（`include/learn_slam/ba.hpp`、`src/ba.cpp`），接進 step-11 的雙目追蹤器：
- **問題**：位姿是 T_c_w（Eigen 四元數流形＋平移），地標是世界座標的 3D 點。地標在建立它的關鍵幀有雙目觀測（左影像 u、v 加右影像 u，3 維殘差），之後每一幀的 PnP 內點是單目觀測（2 維殘差）。Huber 2.4477 px（2 自由度 χ² 95%），Ceres Levenberg-Marquardt、DENSE_SCHUR、最多 10 次迭代、單執行緒。
- **視窗**：追蹤器要開新關鍵幀時跑一次。視窗是最後 `ba_window` 個關鍵幀段裡的每一幀，加上當下這一幀；最舊的那個關鍵幀固定，當作規範自由度。視窗外的關鍵幀建立的地標一起移出。
- **因果**：只輸出當下這一幀精修後的位姿，已經輸出的位姿不回頭改；精修後的位姿是新關鍵幀的起點，精修後的地標位置也給還在追的地標用。
- **開關**：`vo::Options::ba_window`（預設 0）、`vo_run --ba-window W`；0 時不跑 BA、也不記視窗（GoogleTest 對同一段影像逐位姿比預設與 0）；但 PnP 是 §2 修正後的版本，所以 BA 關不等於 step-11 的程式。`--ba-max-frames N` 限制一次 BA 的位姿數：關鍵幀和當下這一幀一定放，剩下的名額平均分給中間的幀（`vo::ba_frame_subset`）；`--ba-log FILE.csv` 每次 BA 記一列（視窗幀數、地標數、迭代、耗時、精修前後 RMS、位姿移動）。
- **批次與比較**：`scripts/run_vo_euroc.sh --ba-window W [--ba-max-frames N]`，`meta.json`、`run.json` 記下這兩個值、BA 次數與每幀平均耗時。`tools/compare_vo.py --base A --test B` 依（序列、前端、種子）一對一配對，算 ATE 比值（B／A）、丟失、關鍵幀、每幀耗時中位數與平均，並列出兩批 `meta.json` 裡 BA 以外還有哪些設定不同（`settings_differ`）。

### 2. 順便修的：PnP 在平面上落到另一個解（改了 step-11 的行為）

寫 BA 的合成測試時發現：相機對著幾乎是一個平面的場景走 60 幀，step-11 的追蹤器（沒有 BA）最後偏 1.37 m（ORB）、1.50 m（KLT）（`step13-evidence/02`）。原因是平面的 PnP 有兩個相近的解，EPnP 的初值落在另一個，LM 就收斂到那邊。修法：RANSAC＋LM 之後，再從等速預測的位姿跑一次 LM，取重投影誤差平方和小的那個。修完合成場景上最差 < 5 cm。

這改到了 step-11 的數字。MH_01 同種子 1～5、BA 關，修正前（step-11 的那一批 `out/vo_euroc_step11_v3`）→ 修正後：

| 前端 | ATE 中位數 [m] | 範圍 [m] | 變好的種子 | 比值中位數（範圍） | 每幀耗時中位數 [ms] |
|---|---|---|---|---|---|
| ORB | 0.140 → 0.108 | 0.072～0.374 → 0.072～0.392 | 2 / 5 | 1.01（0.75～1.41） | 14.1 → 15.4 |
| KLT | 0.118 → 0.108 | 0.091～0.173 → 0.068～0.142 | 4 / 5 | 0.75（0.52～1.39） | 4.4 → 5.3 |

ORB 的中位數變好，但一對一看只有 2 個種子變好，比值中位數 1.01：在 MH_01 上這個修正對 ORB 沒有明確的好壞，對 KLT 偏好。每幀多跑一次 LM，耗時多一點（也有機器負載）。所以下面 BA 的對照組是**修正後**的追蹤器、BA 關（`out/vo_step13_off`），不是 step-11 的那一批。

### 3. MH_01：BA 關與開，同前端、同種子（`scripts/run_vo_euroc.sh --runs 5 --frontends "orb klt" [--ba-window 3]`）

`compare_vo.py` 檢查兩批的設定只差 BA（`settings_differ` 是空的）。每一對用同一個種子，所以 RANSAC 抽的點在兩條軌跡分開之前是一樣的。下表是自審修正（見「自審」）之後重跑的四批：`out/vo_step13_off`、`vo_step13_ba3`、`vo_step13_ba3_cap30`、`vo_step13_ba3_cap4`。修正前的第一輪放在 `out/step13_round1/`，BA 關的 10 次和修正後逐次相同。

| 前端 | ATE 中位數 [m]（關 → 開） | 範圍 [m]（關 → 開） | 變小的對數 | 比值中位數（範圍） | RPE 1 m 中位數 [m] | 丟失幀 | 關鍵幀中位數 | 每幀耗時中位數 [ms] | 每幀耗時平均 [ms] |
|---|---|---|---|---|---|---|---|---|---|
| ORB | 0.108 → 0.083 | 0.072～0.392 → 0.062～0.229 | 5 / 5 | 0.65（0.23～1.00） | 0.045 → 0.033 | 0 → 0 | 248 → 248 | 15.4 → 14.0 | 16.5 → 40.3 |
| KLT | 0.108 → 0.067 | 0.068～0.142 → 0.038～0.087 | 4 / 5 | 0.64（0.32～1.15） | 0.030 → 0.026 | 0 → 0 | 155 → 154 | 5.3 → 4.8 | 6.3 → 26.1 |

每個種子的 ATE [m]（關 → 開）：

| 種子 | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| ORB | 0.357 → 0.083 | 0.392 → 0.229 | 0.072 → 0.062 | 0.106 → 0.069 | 0.108 → 0.107 |
| KLT | 0.117 → 0.038 | 0.075 → 0.087 | 0.108 → 0.069 | 0.068 → 0.059 | 0.142 → 0.067 |

- **ATE 改善可歸因到 BA**：同序列、同前端參數、同種子，只差 BA 開關。ORB 5 對都變小（種子 5 只小 0.5%，等於沒變），KLT 5 對裡 4 對變小；中位數、範圍的上限都下降。ORB 5 次之間差 3.7 倍（BA 關是 5.4 倍），所以單看中位數不夠，要看一對一的比值。KLT 種子 2 變大 15%，原因沒查。
- **BA 做了什麼**：每次 BA 的重投影 RMS 中位數 ORB 0.44 → 0.39 px、KLT 0.29 → 0.21 px；當下這一幀的位姿被移動的中位數 2.4 mm（ORB）、3.0 mm（KLT）。每次只動幾毫米，但每個關鍵幀都修一次，就不會一路累積。
- **離 ORB-SLAM3 還很遠**：ORB-SLAM3 雙目在 MH_01 是 0.030 m（step-11 段）；它有局部地圖（地標跨很多關鍵幀重複使用）、迴環與全域 BA，這裡都沒有（見 §4 與 §沒驗到的）。

### 4. 追蹤率與每幀耗時

- **追蹤率不變**：20 次都是 0 幀丟失，關鍵幀數幾乎一樣（ORB 248、KLT 155 → 154）。BA 不改開關鍵幀的判斷（還是看 PnP 內點數），BA 修的位姿也只是把新關鍵幀的起點放得更準，所以內點數幾乎不變。
- **每幀耗時中位數不變，平均變很多**：BA 只在開關鍵幀的那一幀跑（ORB 每 15 幀、KLT 每 24 幀一次），中位數的那一幀沒有 BA（中位數還略降，是機器負載）。平均 ORB 16.5 → 40.3 ms、KLT 6.3 → 26.1 ms，一次跑完的時間 ORB 約 80 → 170 s、KLT 約 40 → 112 s。
- **平均被少數幾次拉高**：`--ba-log` 記下種子 1 的每一次 BA（`step13-evidence/10`）。中位數的視窗 ORB 22 幀、KLT 45 幀，一次 BA 約 37 ms（ORB）、106 ms（KLT）；但第 906～924 幀的幾次，視窗有 518～530 幀，一次 BA ORB 18～21 s、KLT 7～9 s。ORB 那 3 次就佔了全部 BA 時間（97 s）的 58 s。原因：視窗是「最後 3 個關鍵幀段裡的每一幀」，而第 20～45 秒機體幾乎沒動（step-12 段 §3 用真值查過），PnP 內點一直夠，很久才開一個關鍵幀，那一段的幾百幀全進了視窗。序列快結束時（第 3000～3250 幀）又有一段 210～290 幀的視窗。
- **限制位姿數**（同一批前端、同種子，`--ba-max-frames`）：

| 設定 | ORB ATE 中位數 [m] | ORB 變小 | ORB 比值中位數 | KLT ATE 中位數 [m] | KLT 變小 | KLT 比值中位數 | 一次 BA 最長 ORB / KLT [ms] | 每幀耗時平均 ORB / KLT [ms] |
|---|---|---|---|---|---|---|---|---|
| BA 關 | 0.108 | — | — | 0.108 | — | — | — | 16.5 / 6.3 |
| 視窗每一幀（預設） | 0.083 | 5 / 5 | 0.65 | 0.067 | 4 / 5 | 0.64 | 19 086 / 9 257 | 40.3 / 26.1 |
| 最多 30 個位姿 | 0.129 | 4 / 5 | 0.74 | 0.072 | 3 / 5 | 0.55 | 171 / 121 | 18.0 / 7.8 |
| 只放關鍵幀（4 個） | 0.167 | 2 / 5 | 1.52 | 0.082 | 2 / 5 | 1.09 | 53 / 34 | 15.3 / 7.3 |

  上限 30 時，最長一次 BA 從 19 s 降到 0.17 s，改善少一些但還在（ORB 的 ATE 中位數反而比 BA 關高，因為 5 次的組合不同；一對一看是 4 對變小）。只放關鍵幀時改善幾乎沒了：這個追蹤器每開一個關鍵幀就**整批換新地標**（`make_keyframe` 清空地標），一個地標只被建立它的關鍵幀和那一段裡的幀看到；只放關鍵幀的話，每個地標只剩兩個觀測（自己的關鍵幀、下一個關鍵幀），視窗裡的關鍵幀之間幾乎沒有共同的約束。BA 的效果主要來自「同一段裡的許多幀看到同一批地標」。
- **選哪個當預設**：驗收用的是先設計好、先跑的「視窗每一幀」，`--ba-max-frames` 預設 0（不限制），讓驗收的數字和預設一致。要即時（EuRoC 20 Hz、每幀 50 ms）就不能讓一次 BA 跑 20 s，這時用 `--ba-max-frames 30`。

### 5. 合成場景上 BA 沒有好處

GoogleTest 的合成場景（算圖、已知運動、沒有雜訊）上，step-11 的追蹤器本來就只差 1～2 cm；把每一幀都設成關鍵幀、每一幀都跑 BA 時，ORB 反而漂到約 16 cm、2.25°：第 1 幀 PnP 的誤差 6.1 mm，BA 後 10 mm。量過雙目視差沒有偏差（ORB 平均誤差 0.0004 px、RMS 0.009；KLT 0.0044、0.036）。原因沒查清楚：我猜是 ORB 角點位置的量化（整數金字塔層的位置）或 KLT 追蹤的系統性偏差，這種誤差不是白雜訊，BA 的最小平方假設不成立。測試因此只要求 BA 跑了、RMS 沒有變大、不丟追蹤、誤差 < 3 cm / 0.5°；BA 有沒有用，看真實影像（§3）。

### 6. 測試

GoogleTest（`build/vo/vo_tests`）：26 個全過（step-12 的 12 個＋BA 6 個＋追蹤器 5 個＋`ba_frame_subset` 3 個；其中 3 個是自審加的）。先紅：
- `Ba.*` 5 個：介面先寫好、`bundle_adjust` 放空殼時全紅（`step13-evidence/01`）；擾動還原、固定幀不動（對 BA 前的位姿比）、有雜訊時的位姿精度、Huber 擋住外點、壞輸入丟例外。
- `Tracker.SixtyFramesOnAPlaneStayOnTheRightPose`：修正前 ORB 1.37 m、KLT 1.50 m（`02`）。
- `Tracker.LocalBaRunsAtKeyframesAndKeepsTheTrackAccurate`、`Tracker.BaIsOffByDefault`：寫的時候實作已經有了，沒有先紅。
- `BaFrameSubset.*` 3 個：空殼時全紅（`04`）。

pytest：`tests/test_compare_vo.py` 7 個（工具還沒寫時 4 個紅，`03`；用法錯誤那個在檔案不存在時也拿到 exit 2，碰巧過了；2 個是自審加的）；`tests/test_vo.py` 加了 BA 的批次腳本、`vo_run` 用法錯誤、MH_01 前 300 幀 BA 開關的測試。

### 自審（`/code-review medium`，8 條全修）

1. （重要）BA 之後，下一幀的等速預測把 BA 的修正也當成運動：當下這一幀用修過的位姿、上一幀用沒修的 → 上一幀跟著同一個修正移動，預測只帶 PnP 量到的運動（GoogleTest 先紅：預測的那一步和 PnP 的那一步差 3.7 mm，正好是 BA 移動的量，`step13-evidence/08`）。
2. （重要）視窗裡有「丟失時開的關鍵幀」時，它沒有看到更舊的地標，從它開始的那一段沒有固定的位姿，規範自由度沒釘住 → 視窗裡沒有任何觀測的幀也固定。MH_01 上沒有丟失，不影響數字；合成場景做不出「丟失但有雙目點」的一幀，沒寫測試。
3. （重要）BA 先跑、再開關鍵幀，但雙目點太少時關鍵幀會放棄，BA 卻已經跑了，下一幀還會再跑 → 先算雙目點，確定會開關鍵幀才跑 BA（GoogleTest 先紅：右影像全黑時沒開關鍵幀卻跑了 BA，`07`）。
4. （重要）`compare_vo.py` 把只差 `--ba-max-frames` 的兩批算成設定不同；step-13 以前的批次沒有 BA 欄位也算不同 → BA 欄位都不比，缺的當 0（pytest 先紅，`09`）。
5. 批次腳本的 `--ba-window 08` 會被 bash 當八進位、寫進 `meta.json` 變成不合法的 JSON；超過 `vo_run` 上限的值整批跑完才失敗 → 不准前導 0、範圍和 `vo_run` 一樣（pytest 先紅）。
6. 好幾處寫「BA 關＝step-11 的程式」，但 PnP 修正不管 BA 開關都在 → 改寫，測試改名 `Tracker.BaIsOffByDefault`。
7. `compare_vo.py` 遇到 BA 關的 ATE 是 0 會除以 0 → 那一對沒有比值（pytest 先紅）。
8. 雙目觀測有 3 個殘差，卻用 2 自由度的 Huber 門檻 → 雙目觀測用 √7.815 ≈ 2.80 px（GoogleTest 先紅，`07`）。

第 1、3、8 條會改 BA 開的數字，所以四批全部重跑（上面 §3、§4 的表）。BA 關的 10 次和修正前逐次相同。BA 開的變化：ORB ATE 中位數 0.091 → 0.083 m（變小的對數 4 → 5）、KLT 0.064 → 0.067 m（4 → 4；種子 1～4 和修正前相同，種子 5 0.064 → 0.067）；上限 30、只放關鍵幀的結論不變。

### 踩坑（原本以為 → 實際）

- **BA 一定讓軌跡更準** → 合成場景（沒有雜訊）上每幀都 BA 反而變差；真實影像上 KLT 也有一對變差。
- **BA 只動當下這一幀，其他不用管** → 等速預測用的是「上一幀到這一幀」，只動這一幀，預測就多帶了 BA 的修正（自審第 1 條）。
- **只在關鍵幀跑，耗時就小** → 視窗用「幀」數不用「關鍵幀」數算，機體停著時關鍵幀稀疏，一次 BA 吃進 500 多幀、跑 20 s。
- **局部 BA 只要放關鍵幀** → 那是有局部地圖（地標跨關鍵幀重複用）的系統；這裡地標只活一段，只放關鍵幀就幾乎沒有約束。
- **step-11 的追蹤器是對照組，不用動** → 寫 BA 的測試時找到它在平面上的另一個解，修了，對照組也跟著換成修正後的那一批。

### 驗收（ROADMAP step-13）

| 標準 | 結果 |
|---|---|
| ATE 改善量可歸因到 BA（同序列、同前端參數） | MH_01、同一批修正後的前端、同種子，只差 BA：ORB 0.108 → 0.083 m（5/5 對變小，比值中位數 0.65）、KLT 0.108 → 0.067 m（4/5，0.64）（§3） |
| 其餘指標（追蹤率、每幀耗時）的變化記錄並解釋 | 追蹤率不變（0 幀丟失、關鍵幀數幾乎相同）；每幀耗時中位數不變、平均 ORB 16.5 → 40.3 ms、KLT 6.3 → 26.1 ms，原因是懸停時視窗累積到 500 多幀；限制位姿數的取捨也量了（§4） |

### 沒驗到的

- 只跑 MH_01；其他序列上 BA 的效果、會不會因為 BA 讓追蹤更穩或更容易丟，沒驗。
- KLT 種子 2 變大、ORB 種子 5 沒變、合成場景上 BA 變差的原因沒查。
- 自審第 2 條（丟失關鍵幀時固定它）沒有測試，MH_01 上也沒有發生。
- 和 ORB-SLAM3（0.030 m）差距的歸因：局部地圖、地標重複使用、迴環都還沒做（step-14 起）。
- 每幀耗時是在雲端容器、單執行緒、同時沒有跑別的批次時量的；沒有在機上電腦量，也沒試多執行緒的 Ceres。
- `docs/step13.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-14：詞袋迴環與重定位（2026-12-28）

**機器**：和 step-11～13 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；只用 CPU。
本段數字都在 `step-14` 分支上量。工具鏈和 step-13 相同，另外用到 step-2 已經下載的 ORB-SLAM3 原始碼裡的 DBoW2（BSD，編進 `loop/`）與 `ORBvoc.txt`、step-8 的 GTSAM 4.3；沒有裝新東西，沒有改網路白名單。資料：`MH_01_easy`（建圖）、`MH_02_easy`（重定位；從 step-1 已下載的機房壓縮檔解出，校驗相符）。證據在 `/mnt/project-files/learn-slam/step14-evidence/`（不進 repo）。

### 1. 做了什麼

新模組 `loop/`（`include/learn_slam/loop.hpp`、`src/loop.cpp`、工具 `loop_run`、`reloc_run`，建置 `scripts/build_loop.sh`）：
- **前端**：step-13 的雙目追蹤器，局部 BA 視窗 3、最多 30 個位姿（`--ba-max-frames 30`，step-13 §4 的即時設定；不設上限時懸停段一次 BA 要 20 秒）。追蹤器每開一個關鍵幀，迴環模組另外算一份 ORB 雙目點（1500 個特徵）和詞袋向量。
- **候選**：和 20 秒以前的每個關鍵幀比詞袋分數（線性掃描；MH_01 只有 150～250 個關鍵幀），分數要 ≥ 0.3 ×（這個關鍵幀和前一個關鍵幀的分數），取前 3 名。
- **驗證**：描述子 Hamming ≤ 64、比值 0.8、一對一 → PnP RANSAC（EPnP、2 px、300 次、固定亂數種子）＋ LM → 內點 ≥ 50。只用候選上 8 m 以內的點：10 m 外，0.5 px 的視差誤差就是約 1 m 的深度，第一版沒限制時有 0.5～1.4 m 的錯迴環。→ **雙向**：把配對反過來（查詢的點、候選的像素）再解一次，兩個位姿差 < 0.10 m、< 1°。沒有雙向時剩下的錯迴環差 0.39～0.44 m（ORB 種子 1 的第 206、207 個關鍵幀），雙向後消失。→ **連續**：前一個關鍵幀也要驗證到 5 個 id 以內的候選，才收下這個迴環。
- **修正**：序列跑完，把關鍵幀之間的 VO 相對運動（σ 0.01 rad、0.02 m）和迴環（σ 0.02 rad、0.05 m、Huber 1.345）放進 GTSAM 的 Pose3 位姿圖，第一個關鍵幀加先驗固定，LM 最多 100 次。每一幀 T_new = K_new · K_old⁻¹ · T（K 是它所屬的關鍵幀）。迴環是邊走邊找，修正只在最後做一次（不是 ORB-SLAM 那種找到就修、修完繼續追）。
- **地圖與重定位**：`loop_run` 把修正後的關鍵幀（位姿、像素、相機座標的點、描述子）存成 `map.bin`；`reloc_run` 讀地圖和詞袋，對另一個序列每 N 幀找前 3 名候選，用候選的世界座標點做 PnP，直接得到地圖座標裡的位姿。
- **評估**：`tools/loop_eval.py`、`tools/reloc_eval.py`、`scripts/run_loop_euroc.sh`（每次：`loop_run` → `eval_traj`（VO、修正後）→ `loop_eval` → `reloc_run` → `reloc_eval`）。

### 2. 迴環對不對、找到幾成（`loop_eval.py`）

- **一個迴環對不對**：用兩個關鍵幀時間的真值算相對位姿，和迴環量到的比。位置差 < 0.2 m、傾斜差 < 1°、航向（繞世界鉛直軸）差 < 5° 才算對。兩個時間有一個沒有真值（MH_01 的影像比真值早 1.1 秒開始，第一個關鍵幀沒有真值）的迴環不能檢查，另外計數。precision = 對的 / 能檢查的。
- **機會**：一個查詢關鍵幀，若 20 秒以前有關鍵幀在真值上距離 < 1 m、角度 < 30°，算一次機會。recall = 抓到對的迴環的機會 / 機會。
- **為什麼航向另外判**：第一版的條件是位置 < 0.2 m、整個旋轉 < 3°。隔兩分鐘以上的迴環都過不了：位置差只有 1～4 cm、傾斜差 ≤ 0.62°，但航向一致差 3.4～4.1°，旋轉軸都是鉛直（`step14-evidence/06`，例如 ORB 種子 1 第 232～242 個關鍵幀 3.4～4.0°、軸 [0, 0, −1]）。拿 step-11 的 ORB-SLAM3 雙目 15 次（各自有迴環與全域 BA）在同樣的時間對上算相對旋轉：ORB-SLAM3 和真值也差 3.6～3.9°，和我們的迴環只差 0.05～0.36°（`08`）。兩個獨立的視覺系統一致、和真值不一致，而機房真值的位置來自雷射追蹤儀（bag 裡只有 `/leica/position`），姿態是估出來的，所以推論是**真值的航向在漂**。反證也記下：用真值給的陀螺偏差積分陀螺，和真值只差 1.6～2.4°、和迴環差 3.8～4.6°（`07`）；但真值的姿態本來就是用這顆 IMU 估的，這個比較不獨立。兩個視覺系統共用同一份相機標定，標定誤差讓兩者一起偏 4° 的可能沒有排除。
- **條件是看過結果才改的**，所以兩種都列：

| 前端 | 迴環（5 次合計） | 不能檢查 | 對（位置、傾斜、航向分開） | 對（位置 < 0.2 m、整個旋轉 < 3°，第一版） | 位置差最大 / 中位數 [m] | 傾斜差最大 | 航向差最大 | 隔多久（秒） |
|---|---|---|---|---|---|---|---|---|
| ORB | 57 | 8 | 49 / 49 | 19 / 49 | 0.107 / 0.018 | 0.62° | 4.04° | 33～183 |
| KLT | 27 | 2 | 25 / 25 | 10 / 25 | 0.098 / 0.012 | 0.56° | 4.06° | 26～163 |

- **recall**（分開判）：ORB 0.32（0.31～0.36）、KLT 0.26（0.25～0.29）。沒抓到的大多是：詞袋前 3 名沒有對的那個、或內點不到 50、或只有一個關鍵幀驗證到（連續條件擋掉；ORB 每次約 11～13 個驗證過的配對被這樣丟掉，KLT 7～10 個）。KLT 的關鍵幀少（155 對 248），機會也少。
- 每個關鍵幀的迴環處理（雙目點、詞袋、候選、驗證）中位數 20～28 ms；位姿圖 5～16 ms（3～4 次迭代）；`loop_run` 讀詞袋約 3.8 s。

### 3. 迴環修正前後的 ATE（`scripts/run_loop_euroc.sh --runs 5 --frontends "orb klt"`，自審修正後重跑的 `out/loop_step14_r2`）

同一次執行裡，修正前（`traj_vo.tum`）和修正後（`traj_loop.tum`）用同一套 `eval_traj`（SE(3) 對齊）：

| 前端 | ATE 修正前 中位數（範圍）[m] | 修正後 中位數（範圍）[m] | 變小 | 比值中位數 | RPE 1 m 中位數 [m] | 丟失 | 關鍵幀 | 迴環中位數 | 每次總時間 |
|---|---|---|---|---|---|---|---|---|---|
| ORB | 0.129（0.054～0.384） | 0.046（0.043～0.091） | 5 / 5 | 0.55 | 0.032 → 0.032 | 0 | 247～253 | 11 | 約 95 s |
| KLT | 0.072（0.053～0.093） | 0.046（0.042～0.046） | 5 / 5 | 0.64 | 0.028 → 0.028 | 0 | 152～155 | 6 | 約 60 s |

每個種子的 ATE [m]（修正前 → 修正後）：

| 種子 | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| ORB | 0.129 → 0.071 | 0.384 → 0.091 | 0.054 → 0.043 | 0.131 → 0.046 | 0.067 → 0.045 |
| KLT | 0.065 → 0.046 | 0.079 → 0.046 | 0.053 → 0.042 | 0.093 → 0.045 | 0.072 → 0.046 |

- 修正前的數字和 step-13 §4「最多 30 個位姿」那一批相同（ORB 0.129、KLT 0.072），是同一個追蹤器、同樣的設定。
- 修正後 5 次之間差距縮到 ORB 2.1 倍、KLT 1.1 倍（修正前 7.2、1.8 倍）：迴環把漂移拉回來，剩下的是局部誤差。RPE（1 m）不變，因為修正只動長距離的累積。
- 還是比 ORB-SLAM3 雙目（0.030 m，step-11 段）差：它有局部地圖（地標跨關鍵幀重複用）與全域 BA，這裡的位姿圖只修位姿、不修地標。

### 4. MH_01 的地圖在 MH_02 重定位（`reloc_run --every 10`）

10 張地圖（ORB、KLT 各 5 次）各在 MH_02 的 3040 幀裡每 10 幀試一次（304 次）。MH_01 的軌跡先對 MH_01 的真值求一個 SE(3)（對齊誤差 RMS 4～9 cm），把重定位的位姿搬到真值座標，和 MH_02 的真值比（兩個序列的真值是同一個雷射追蹤儀座標）。下表是自審第 1 條（重定位也要雙向）修正後的 `out/loop_step14_r2`；迴環、ATE 和修正前逐次相同，只有重定位變了。

| 前端 | 找得到位置 | 位置差 < 0.3 m | 錯（≥ 0.3 m） | 位置差中位數 [m] | 最大 [m] | 一次查詢 [ms] | 啟動到第一次成功 [s] |
|---|---|---|---|---|---|---|---|
| ORB | 196～208 / 304 | 192～203 | 0～7（合計 9） | 0.038～0.066 | 0.18～0.66 | 36～42 | 4.1～5.0 |
| KLT | 188～199 / 304 | 183～195 | 0～1（合計 2） | 0.038～0.047 | 0.15～0.48 | 33～36 | 4.1～4.2 |

- **10 張地圖都在 MH_02 的第 0 幀就重定位**；那時 MH_02 的真值還沒開始（真值晚 0.9 秒），第一個能對真值檢查的是第 1.0 s 那一幀，10 張都 < 0.3 m。
- **時間**：從啟動 `reloc_run` 到第一次成功 4.1～5.0 s，其中讀詞袋 3.6～4.3 s、讀地圖 0.3～0.7 s；一次查詢（詞袋、最多 3 個候選、每個兩次 PnP）約 33～42 ms。
- **錯的重定位**：10 張地圖合計 11 次（最大 0.66 m）：9 張地圖 0～2 次，ORB 種子 2 有 7 次。修正前（單向 PnP，`out/loop_step14`）合計 51 次、每張 2～10 次、最大 0.96 m，誤差 < 0.3 m 的多約 6%（196～216）。每一幀還是單獨判，沒有連續條件。
- 旋轉差每張地圖的中位數 0.7～2.2°（同樣是航向居多，原因同 §2）。

### 5. ORB-SLAM3 的 `mnFullBAIdx`（step-2 轉來）與 V1_02 單目 0.84 m

**讀原始碼**（`third_party/src/orbslam3/src/LoopClosing.cc`，v1.0）：`CorrectLoop` 遇到全域 BA 還在跑時設 `mbStopGBA = true`、`mnFullBAIdx++`，把舊執行緒 detach，等迴環修完再開新的一輪，開之前把 `mbStopGBA` 設回 false。`RunGlobalBundleAdjustment` 裡 `int idx = mnFullBAIdx;` 是在 BA **跑完之後**才讀，所以後面 `if(idx!=mnFullBAIdx) return;` 永遠相等，這個判斷從來擋不到東西（step-2 時的推論「只有第一次有效」不對）。真正擋住舊結果的是 BA 跑完後看 `mbStopGBA`；但如果舊執行緒還在一次迭代裡、新的一輪已經開跑，`mbStopGBA` 已經被設回 false，舊的結果就會被套用。

**實驗**：在 ORB-SLAM3 副本（`/root/work/orb3_gba`，不進 repo）加印訊息、兩個環境變數（diff：`step14-evidence/04`，紀錄：`09`）。`LEARN_SLAM_GBA_DELAY_S` 讓每輪全域 BA 多等幾秒；`LEARN_SLAM_GBA_DELAY_HARD=1` 讓這段等待不看停止旗標（像一次很長的迭代）；`LEARN_SLAM_GBA_FIX=1` 在開跑時記下這是第幾輪，套用前和最新一輪比，不是最新的就丟掉。都用 `scripts/run_orbslam3_euroc.sh`：

| 設定 | 次數 | 全域 BA 輪數 | 中止 | 舊的一輪在新一輪開跑後仍被套用 | ATE [m] |
|---|---|---|---|---|---|
| V1_02 單目，沒有延遲 | 10 | 每次 1 | 0 | 0 | 0.014～0.148（中位數 0.038） |
| V1_02 雙目，延遲 20 s、會看停止旗標 | 1 | 3 | 2 | 0（兩次都在 BA 結束時看到旗標、跳過） | 0.057 |
| V1_02 雙目，延遲 5 s、不看旗標 | 3 | 每次 3 | 3 | **5**（被中止的 3 回；另 2 回見下） | 0.049～0.054 |
| 同上，加修正 | 3 | 2、3、2 | 1 | 0（丟掉 1 回） | 0.036～0.038 |

沒中止、也還是最新的那一輪被套用是正常的（表裡不算）。

- **連鎖**：舊結果被套用時，函式最後照樣把 `mbRunningGBA` 設成 false，但最新的那一輪其實還在跑；下一個迴環來時 `isRunningGBA()` 是 false，不會中止它，直接再開一輪，兩輪同時跑、兩個都套用。「延遲 5 s、不看旗標」的第 2、3 次就是這樣：第 1 輪被中止後套用，第 2 輪沒有被中止、和第 3 輪重疊，也被套用（`09` 裡 `APPLY launch 2 (latest launch 3)` 前面沒有 `abort requested`）。

- **推論確認**：被中止的舊一輪，在新一輪開跑後被套用，可以穩定重現（不看旗標的延遲下 3 次都有）；修正後被丟掉，也就不會把 `mbRunningGBA` 清掉、不會有兩輪同時跑。另外 repo 的 patch 0002 把原本對 bool 的 `mnFullBAIdx++`（C++17 不合法）改成 `= true`，效果一樣：第一次中止後它就是 1，之後不再變；就算改成整數，跑完才讀也擋不到。
- **對精度的影響沒有證明**：未修 0.049～0.054 m、修後 0.036～0.038 m，但只有 3 對、修後有 2 次只觸發 2 輪全域 BA（迴環時間不同），step-2 的雙目 5 次本來就在 0.038～0.084 m。
- **V1_02 單目 0.84 m**：step-2 那 5 次裡，只有 0.84 m 的那次（run3）記錄了 4 次「Loop detected」和一次「Stoping Global Bundle Adjustment」，其他 4 次各 1 次迴環。這次沒有延遲重跑 10 次，每次都只有 1 次迴環、1 輪全域 BA、沒有中止，最大 0.148 m，**沒有重現**。step-2 那次沒有加印訊息，無法知道當時舊結果有沒有被套用；所以 0.84 m 的原因還是未知，只知道它是唯一一次有中止的。
- **要不要修**（例如 `third_party/patches/0006`）會改變 ORB-SLAM3 的行為、要對照 step-2 基線；poyi 2026-12-28 決定這一步不加 patch。

### 6. 和 ORB-SLAM2／3 的做法比

讀了 ORB-SLAM2 論文（arXiv 1610.06475）的摘要頁，和 ORB-SLAM3 的 `LoopClosing.cc`、`KeyFrameDatabase.cc`（ORB-SLAM2 的迴環程式演變來的）：

| | 這裡 | ORB-SLAM3 |
|---|---|---|
| 候選 | 線性掃描、20 秒前、分數 ≥ 0.3 × 前一關鍵幀分數、前 3 名 | 反向索引；共視圖累積分數（≥ 0.75 × 最佳）；前 3 名 |
| 幾何驗證 | ORB 配對 → PnP RANSAC（SE(3)，雙目給尺度）→ 內點 ≥ 50 → 雙向 | 詞袋配對 → Sim3 RANSAC（≥ 20 個內點）→ 投影找更多配對（≥ 50）→ 最佳化後 ≥ 80 |
| 接受 | 連續 2 個關鍵幀 | 3 次巧合（共視的關鍵幀也要驗證） |
| 修正 | 跑完一次位姿圖，只修位姿 | 找到就修：本質圖（Sim3），再開全域 BA（位姿＋地標），融合重複的地標 |
| 重定位 | 每幀獨立查詢 | 追蹤丟失時查詢，再用投影配對和局部地圖確認 |

結構很像（詞袋找候選、幾何驗證、要求連續、位姿圖修正）。差在 ORB-SLAM3 有共視圖和局部地圖：候選看一群關鍵幀，驗證後用投影找回更多配對，修正後連地標一起修。

### 7. 測試

GoogleTest（`build/loop/loop_tests`）：12 個全過（2 個是自審加的，見「自審」）。先紅：
- 介面先寫好、實作放空殼時 9 個全紅（`step14-evidence/01`）。
- `Verify.BothWaysMustAgree`（候選的點放大 1.15 倍：單向 PnP 會過，雙向要擋掉）：加雙向檢查前紅（`05`）。
- `LoopDetector.FindsNoLoopOnAPathThatNeverComesBack`、`LoopDetector.NeedsConsecutiveAgreement` 第一版的路徑每步 0.25 m，8 秒內就和自己重疊（測試設計錯，不是實作錯），改成每步 1 m、走 14 m。

pytest：`tests/test_loop_eval.py` 6 個（工具還沒寫時紅，`02`）、`tests/test_reloc_eval.py` 4 個（`03`）、`tests/test_loop.py`（GoogleTest 個數、`loop_run`／`reloc_run` 用法錯誤與缺檔、MH_01 前 600 幀建圖＋MH_02 重定位、批次腳本用假的工具測結果彙整、當掉、舊批次、缺工具）。批次腳本的測試是腳本寫完才寫的，沒有先紅。

### 自審（`/code-review medium`，7 條全修）

1. （重要）重定位只做單向 PnP，沒有迴環用的雙向檢查 → 共用 `verify()`，再從候選相機搬到地圖座標（GoogleTest 先紅：候選的點放大 1.15 倍時單向給出差 > 0.1 m 的位姿、雙向要擋，`step14-evidence/10`）。錯的重定位 51 → 11 次（§4）。
2. 第一個關鍵幀用 σ 1e-9 的先驗固定，和里程計邊差 18 個數量級，條件數很差，又被事後覆寫蓋住 → 改成 GTSAM 的硬約束（`Constrained::All(6)`），拿掉覆寫。沒有寫出會紅的測試；MH_01 上 10 次的 ATE 和修正前逐次相同。
3. 每次驗證都 `cv::setRNGSeed(0)`，把執行緒的 `cv::theRNG()` 重設 → 拿掉（OpenCV 的 PnP RANSAC 本來就用自己固定種子的亂數；GoogleTest 先紅，`10`）。
4. 精修後重算內點時，相機後方的點也算 → 只算深度為正的點。沒有寫出會紅的測試。
5. `loop_run` 的用法字串漏了 `--max-depth-m` → 補上，並註明 `--min-gap-s`、`--max-depth-m` 是整數（pytest 先紅，`11`）。
6. `loop_eval.py` 的 query、match、inliers 不在壞列檢查裡，壞值會直接丟 traceback → 移進去（pytest 先紅，`11`）。
7. ROADMAP 把「precision 100%」打了勾，但條件是看過結果才改的、還沒決定 → 先改成未打勾；poyi 2026-12-28 選用分開判後才打勾。

第 1、2、4 條會動到程式的數字，所以整批重跑（`out/loop_step14_r2`）：迴環、ATE、precision、recall 逐次相同，只有重定位變了（§4）。

### 踩坑（原本以為 → 實際）

- **PnP 內點夠多就是對的迴環** → 遠處的點深度不準，內點很多但位置差 0.5～1.4 m；限 8 m 後還有 0.4 m 的錯，要雙向檢查才擋掉。
- **真值的旋轉可以當標準答案** → MH 的真值位置是量的、姿態是估的；長時間的迴環差 4° 都在航向，兩個視覺系統一致、和真值不一致。
- **`idx != mnFullBAIdx` 只有第一次有效** → 它從來無效（跑完才讀）；真正的漏洞是新一輪把停止旗標清掉。
- **測試路徑不回頭就不會有迴環** → 每步 0.25 m 時 8 秒內就繞回相近的地方。

### 驗收（ROADMAP step-14）

| 標準 | 結果 |
|---|---|
| 迴環 precision 100%，recall 記入基線 | 位置、傾斜、航向分開判：ORB 49/49、KLT 25/25；recall 中位數 ORB 0.32、KLT 0.26（§2）。**第一版的條件（整個旋轉 < 3°）下 ORB 19/49、KLT 10/25**；改條件是看過結果才做的，理由與反證見 §2；poyi 2026-12-28 選用分開判，過 |
| 迴環修正前後 ATE 對照 | ORB 0.129 → 0.046 m、KLT 0.072 → 0.046 m，10 次都變小（§3） |
| MH_01 的地圖在 MH_02 重定位成功，時間記入基線 | 10 張地圖都在第 0 幀成功；啟動到第一次成功 4.1～5.0 s（其中讀詞袋 3.6～4.3 s）、一次查詢 33～42 ms；約 63% 的嘗試誤差 < 0.3 m，10 張合計 11 次錯 0.3 m 以上、最大 0.66 m（§4） |

### 沒驗到的

- 只用 MH_01 建圖、MH_02 重定位；其他序列（V1、V2、MH_03～05）、單目、跨不同場景沒驗。
- MH 真值航向漂移的推論：沒有排除相機標定讓兩個視覺系統一起偏的可能；沒有用別的序列或別的資料集檢查。
- 迴環只在最後修一次；邊走邊修（修完後繼續用修正過的位姿追蹤）沒做，即時性沒驗。
- 重定位有雙向檢查、沒有連續條件，還有 11 次 0.3～0.66 m 的錯；追蹤丟失時用重定位接回去沒做。
- ORB-SLAM3 舊全域 BA 被套用對精度的影響、step-2 V1_02 單目 0.84 m 的原因。
- ORB-SLAM2 只讀了論文摘要頁，沒有讀 ORB-SLAM2 的原始碼（對照用的是 ORB-SLAM3 的）。
- `docs/step14.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-15：VIO 對照基線：OpenVINS（2026-12-29）

**機器**：和 step-11～14 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）；只用 CPU。g++ 13.3.0、Eigen 3.4.0、OpenCV 4.6.0（apt）、Boost 1.83（apt），Ceres 2.2（step-7 的 `third_party/install`）。本段數字都在 `step-15` 分支上量。證據在 `/mnt/project-files/learn-slam/step15-evidence/`（不進 repo）。

**範圍**：ROADMAP 原本是 OpenVINS 與 VINS-Fusion。VINS-Fusion 上游只支援 ROS 1（Ubuntu 24.04 沒有），還用了 Ceres 2.2 拿掉的 `LocalParameterization`（6 個檔）與 OpenCV 4 不認得的舊常數（9 處）；poyi 2026-12-29 決定只跑 OpenVINS，VINS-Fusion 跳過。

**新裝的系統套件**（poyi 同意）：`libboost-filesystem-dev`、`libboost-program-options-dev`（後者原本給 VINS-Fusion，OpenVINS 用不到，沒有列進鎖定檔）。資料：`V1_01_easy` 從 step-1 已下載的 Vicon Room 1 壓縮檔解出；`V2_03_difficult` 從 ETH Research Collection 下載 Vicon Room 2 壓縮檔（5.7 GB，白名單內；中途斷一次，續傳完成），sha256 `6daf2cbc…977cfc`（新釘進 `scripts/euroc.sha256`），MD5 和 ETH 的 DSpace API 列的 `c6347f4e…3c49c5` 相符。為了騰出磁碟空間，刪掉了 step-9 用過的 `calibration_datasets.zip`（已解出，可重下）。

### 1. 怎麼建、怎麼跑

- **OpenVINS 的版本**：釘在 master `69488123`（2025-11-30），不是最新的 tag v2.7（`93adc241`，2023-06）。v2.7 先試過：`ov_init/src/ceres/State_JPLQuatLocal.h` 繼承 `ceres::LocalParameterization`，Ceres 2.2 沒有這個類別，編不過；上游 `676042f`（2025-08）改成 `ceres::Manifold`。
- **不用 ROS 建**：`-DENABLE_ROS=OFF`、`-DENABLE_ARUCO_TAGS=OFF`，從 `ov_msckf/` 設定（它會把 `../ov_core`、`../ov_init` 的原始碼一起編進 `libov_msckf_lib.so`），裝到 `third_party/opt/openvins`。`setup_third_party.sh` 的 kind=cmake 為此多了 `subdir=`（相對路徑、不准 `..`；改 subdir 會重建）。建一次約 2.5 分鐘。
- **讀檔程式** `vio/tools/openvins_euroc`：照 OpenVINS 自己的 `ros1_serial_msckf` 的順序：IMU 依時間一筆一筆餵；一幀雙目等到有一筆比它晚的 IMU（`t_cam < t_imu − dt`，dt 是當下線上估的時間偏移）才餵。cam0、cam1 時間戳相同才算一對（這兩個序列全部成對）。訂閱、發布都不用多執行緒。輸出 IMU 在世界中的位姿，時間是 OpenVINS 狀態自己的時間（IMU 時鐘），直接對 EuRoC 的 `state_groundtruth_estimate0/data.csv`（也是 IMU 的位姿）比，不用換相機座標。設定是 OpenVINS 附的 `config/euroc_mav`（雙目、線上標定外參、內參、時間偏移都開著，靜止初始化）。
- **每幀耗時**：一次 `feed_measurement_camera`（追蹤＋更新）的時間，不含讀 PNG。表裡算全部幀；只算初始化之後的幀（自審補的）：V1_01 中位數 10.0～10.6 ms、平均 11.2～12.1 ms，V2_03 中位數 8.1～8.4 ms、平均 8.7～9.0 ms（5 次的範圍，從同一批 `openvins.json` 讀），比全部幀多不到 0.3 ms。
- **對齊**：ATE 一律用 SE(3)（`tools/eval_traj.py --align se3`），沒有做 4-DoF（evo 沒有，這裡也沒有自己寫）。

### 2. 照原標定，各 5 次（`scripts/run_openvins_euroc.sh`，`out/ov_step15`）

| 序列 | 成功 | ATE SE(3) [m] | 最大誤差 [m] | RPE 1 m [m] | 每幀中位數 / 平均 / 最長 [ms] | 第一個位姿在第一幀後 [s] | 一次跑完 [s] |
|---|---|---|---|---|---|---|---|
| V1_01_easy（2912 幀，145 s） | 5/5 | 0.0650 | 0.123 | 0.085 | 10.1 / 11.1 / 45 | 5.6 | 41～44 |
| V2_03_difficult（1921 幀，117 s） | 5/5 | 0.1169 | 0.227 | 0.050 | 8.1 / 8.5 / 25 | 5.7 | 21～23 |

- **5 次逐次相同**（到 1e-4 m 都一樣）：資料依序餵、單執行緒訂閱，OpenVINS 沒有亂數。step-11～14 的 5 次是不同種子，這裡沒有種子可換，5 次只證明它是確定的；要看變異得換資料或設定。
- **比即時快**：V1_01 3.4 倍、V2_03 5.2 倍（單一程序；OpenCV 4 執行緒）。
- **初始化**：靜止初始化要看到加速度的「跳動」才開始，兩個序列都在第一幀後約 5.6 s 才有第一個位姿；之前的 112、115 幀沒有輸出。
- 對照：ORB-SLAM3 雙目＋IMU 在 V1_02 是 1.73 cm（step-2），序列不同，不能直接比。

### 3. 時間偏移 +20 ms、外參旋轉 +2°

`tools/perturb_openvins_config.py` 寫一份設定副本：`timeshift_cam_imu: 0.02` 寫進兩台相機；旋轉是整組雙目繞 cam0 中心、繞 IMU 的 x 軸轉 2°（cam0 位置不變，兩台相機的相對位姿不變）。誤差是「給 OpenVINS 的標定」錯了，資料不動。「結束時」的標定誤差是對 OpenVINS 設定裡原本的 Kalibr 值算（那不是真值：不擾動時它也會移動 0.2～0.5°）。

| 設定 | 線上標定 | V1_01 ATE [m] | V2_03 ATE [m] | 結束時時間偏移誤差 [ms] | 結束時旋轉誤差 [°] |
|---|---|---|---|---|---|
| 照原標定 | 開（預設） | 0.0650 | 0.1169 | 0.08 / 0.12 | 0.23 / 0.48 |
| +20 ms | 開 | 0.0621 | 0.1124 | 0.05 / 0.14 | 0.26 / 0.44 |
| +2° | 開 | 0.0704 | 0.1049 | 0.11 / 0.15 | 0.18 / 0.52 |
| 照原標定 | 關 | 0.0522 | 0.1202 | 0 | 0 |
| +20 ms | 關 | 0.1772 | **5.4847**（最大 12.3 m） | 20 | 0 |
| +2° | 關 | 0.0681 | 0.1700 | 0 | 2.00 |

（每格 5 次，5 次都相同；「/」前後是 V1_01、V2_03。`out/ov_step15_dt20`、`_rot2`、`_nocalib_nom`、`_nocalib_dt20`、`_nocalib_rot2`。）

- **線上標定開著時兩種都撐住**：ATE 和照原標定差不到 10%（有的還略好），時間偏移在序列結束時估回到 0.15 ms 以內，旋轉回到和不擾動時同樣的 0.2～0.5°。
- **撐住靠的是線上標定**：關掉之後，+20 ms 讓 V1_01 變成 2.7 倍、V2_03 發散（5.5 m）；V2_03 動得快（「difficult」），20 ms 的時間差就是好幾公分、好幾度的位姿差。+2° 在 V1_01 幾乎沒差、在 V2_03 變成 1.4 倍。
- **關掉線上標定、照原標定時 V1_01 反而更好**（0.052 對 0.065 m）：Kalibr 的標定本來就準，線上估計會讓外參移動 0.1～0.2°、位置 2～3 cm，在 V1_01 上是多出來的誤差。只有兩個序列、每個設定 5 次相同的結果，不能推廣。
- 「+2°」是繞 IMU x 軸；別的軸沒試。

### 4. 和 MSCKF、VINS-Mono 的關係

讀了 MSCKF（Mourikis & Roumeliotis, ICRA 2007）的摘要與方法，以及 VINS-Mono（arXiv 1708.03852）的摘要：
- **MSCKF**：EKF，狀態裡只放最近幾個相機位姿（「clones」），特徵點不進狀態；一個特徵被多個位姿看到時，先用最小平方三角化，再把殘差投影到特徵位置 Jacobian 的左零空間，消掉特徵、只留下位姿之間的約束去更新。計算量隨特徵數線性成長。OpenVINS 的 `UpdaterMSCKF` 就是這個（設定裡 `max_clones: 11`、`max_msckf_in_update: 40`），另外有一部分特徵當 SLAM 特徵留在狀態裡（`max_slam: 50`）。
- **VINS-Mono**：最佳化式（非線性最小平方）的緊耦合 VIO，用預積分的 IMU（step-10）和視覺特徵，有初始化與失敗恢復、詞袋迴環與 4-DoF 位姿圖。VINS-Fusion 是它的雙目／多感測器版本，這一步沒有跑。

### 5. 測試

GoogleTest（`build/vio/vio_tests`）：4 個全過。先紅（`step15-evidence/02`，空殼時 3 個紅）：
- `ReadEuroc.PairsStereoByTimestampAndReadsImu`、`FrameReady.*`、`ImuInWorld.IsTheTransposeOfOpenVinsRotation`（對 OpenVINS 自己的 `quat_2_Rot` 比，100 組隨機四元數到 1e-12）。
- `ReadEuroc.RefusesMissingFilesAndBadRows` 空殼也過（空殼一律丟例外），沒有先紅。

pytest：`tests/test_setup_third_party.py` 加了 subdir 的 8 個與鎖定檔 1 個（先紅，`01`）；`tests/test_vio.py` 原本 29 個：設定擾動（旋轉角、軸、cam0 不動、雙目相對位姿不變、時間偏移、關線上標定）、批次腳本（假的讀檔程式：SE(3) 評估、擾動批次、當掉與沒初始化、拒絕舊批次與缺輸入、用法錯誤）都先寫、先紅（`03`、`04`）；用法錯誤的 4 個在工具還不存在時碰巧拿到 exit 2。讀檔程式的用法、缺輸入與 V1_01 前 25 秒的實跑測試是讀檔程式寫好之後才寫的。

自審（`/code-review medium`）8 條全修，每條先寫會失敗的測試（`05` 紅、`06` 綠），`tests/test_vio.py` 變 34 個：① 擾動工具不管有沒有要求時間偏移都刪掉原有的 `timeshift_cam_imu`，批次又一律傳 `--dt-s 0`，所以只轉外參或只關線上標定時，原本有時間偏移的設定會被改成 0；`--dt-s` 也是取代而不是加上去。改成只在要求時才動，而且是加在原值上。OpenVINS 的 `euroc_mav` 沒有這一行，本步的數字不受影響。② 被 SIGKILL（137）的一律算逾時，改成跑滿逾時才算，其他算當掉。③ 第一個位姿的時間扣的是結束時的時間偏移，改扣當時的（+20 ms 那組差約 20 ms，表內四捨五入後不變）。④ `meta.json` 用 echo 寫、路徑有引號就壞，改用 Python `json.dumps`。⑤ `--true-config` 跑完才讀，壞了就白跑整段，改成開始就讀。⑥ 每幀耗時另外給只算初始化之後的（見上）。⑦ 鎖定檔 apt 清單拿掉帶 1.83 版號的兩個套件（只有 24.04 有），CLAUDE.md 系統套件清單補上 Boost。⑧ 讀檔程式補 `<sstream>`、`<cmath>`。

### 踩坑（原本以為 → 實際）

- **最新的 tag 就能用** → v2.7 和 Ceres 2.2 不相容，修正只在 master 上。
- **ofstream 設 precision(9) 就是 9 位小數** → 沒設 `std::fixed` 時是 9 位有效數字，1.4e9 秒的時間戳被捨到 10 秒一格，ATE 變成 0.66 m（V1_01 前 30 秒；修正後 3.4 cm）。手動對真值時發現；之後 pytest 檢查每個位姿的時間都對得上一幀。
- **OpenVINS 的輸出可以從 stdout 拿 JSON** → 它自己的訊息也印在 stdout；讀檔程式的結果改寫成 `openvins.json`。
- **批次在跑時可以改批次腳本** → bash 是邊跑邊讀腳本，改了之後正在跑的 +2° 那批在最後幾行語法錯誤；那時 10 次都跑完了，彙整用 `tools/summarize_vio.py` 重做（`out/ov_step15_rot2/NOTE.txt`）。
- **外參旋轉 +2° 只要轉旋轉部分** → 兩台相機各自只轉旋轉、位置不動的話，雙目之間的相對位姿也跟著變了；改成整組繞 cam0 轉。

### 驗收（ROADMAP step-15，範圍由 poyi 改成只跑 OpenVINS）

| 標準 | 結果 |
|---|---|
| ATE（寫明 4-DoF 或 SE(3) 對齊）與每幀耗時表格入基線 | SE(3)：V1_01 0.065 m、V2_03 0.117 m，各 5 次逐次相同；每幀中位數 10.1、8.1 ms（§2） |
| 時間偏移 +20 ms、外參旋轉 +2° 各一組，記錄撐不撐得住 | 線上標定開著時兩種都撐住（ATE 0.062～0.112 m，標定估回來）；關掉時 +20 ms 讓 V2_03 發散到 5.5 m（§3） |

### 沒驗到的

- VINS-Fusion（poyi 決定跳過）。
- 只有 V1_01、V2_03；4-DoF 對齊；別的軸的外參旋轉、別的大小的時間偏移。
- 5 次逐次相同，沒有量到變異；換多執行緒訂閱或真的即時播放時結果會不會變，沒試。
- 每幀耗時是單一程序在雲端容器上量的；沒有在機上電腦（Jetson）上量。
- OpenVINS 的 ROS 2 版本（step-20 可能用）沒有建。
- `docs/step15.html` 的渲染沒有人眼看過（只過了 `scripts/check_book.py`）。

## step-16：Gazebo 影像餵 ORB-SLAM3（2026-12-29）

**機器**：和 step-4、step-15 同一個雲端 Ubuntu 24.04 容器（4 個邏輯核心、15.7 GiB RAM、沒有 GPU）。Gazebo Harmonic 用軟體算圖（`--headless-rendering`），錄 bag 時即時倍率 0.46、邊飛邊跑 SLAM 時 0.40～0.43。PX4 v1.17.0、ROS 2 Jazzy、ORB-SLAM3 v1.0（step-2 的建置與 patch）、step-3 的 ROS 2 節點。本段數字都在 `step-16` 分支上量。證據在 `/mnt/project-files/learn-slam/step16-evidence/`（不進 repo）。沒有裝新的套件、沒有改白名單。為了騰出磁碟空間，刪掉了 step-15 下載的 `vicon_room2.zip`（V2_03 已解出；sha256 釘在 `scripts/euroc.sha256`，可重下）。

### 1. step-4 的 bag 沒東西可追

step-4 的世界是 PX4 的 `default.sdf`：灰色平面、灰色天空。從 bag 抽影像看，整張只有一條地平線。`scripts/run_ros2_sim_replay.sh --bags out/sitl_gps_square/run1/bag --runs 1`（`out/s16_replay_step4bag`）：雙目、雙目＋IMU 都是「Map 0 has 0 KFs」，一個位姿都沒有；ORB-SLAM3 在存空軌跡時當掉（exit 139）。所以這一步的離線資料是在有紋理的世界重新錄的（§2），不是 step-4 的 bag。ROADMAP 決策 2 的後備條件是「追蹤反覆失敗且原因不在場景紋理」，這裡原因就是紋理，所以不換 OpenVINS。

### 2. 有紋理的世界

- `sim/worlds/learn_slam_arena.sdf`：PX4 的 `default.sdf`，物理（4 ms 一步）、太陽、經緯度原點都一樣，只把灰色地面換成 `model://learn_slam_arena`。
- `sim/models/learn_slam_arena`：56 m × 56 m 的紋理地面（每個紋素約 1.4 cm）、外面一圈 10 m 高的牆（離方形 18 m）、方形東邊 4～11 m 的 8 根 2 m × 2 m 柱子（3～8 m 高）、方形裡 3 個 1.5 m 方塊。方形航線在 ENU 的 x 0～20 m、y 0～20 m、高 5 m；PX4 保持起飛航向，前視雙目整趟朝東。
- 紋理：`tools/make_arena_textures.py`，地面和四面牆各一張，8 根柱子和 3 個方塊共用 3 張、方塊每一面都一樣（地面 4096²、牆 4096×1024、柱子 1024²），隨機灰階矩形、斜四邊形、圓，尺寸對數均勻，背景是緩慢變化的灰。固定種子、PNG 逐位元組可重現、sha256 列在 `textures.json`，不進 git。`run_sitl_gps_square.sh --world arena` 會先檢查、缺了或不同就重寫。
- 跑起來的畫面：真值位姿把柱子的角點投影回左相機影像，落在柱子的角上（內參、外參、真值座標一起驗）。

### 3. ORB-SLAM3 設定檔（`sim/orbslam3/x500_stereo.yaml`）

| 項目 | 值 | 從哪裡來 |
|---|---|---|
| 內參 | fx = fy = 320、cx = 320、cy = 240，無畸變 | 640×480、水平 FOV 90°（模型檔）；Gazebo 發的 `camera_info` K 一樣 |
| 雙目 | `Stereo.T_c1_c2` 平移 (0.12, 0, 0)、`Stereo.ThDepth` 60（7.2 m） | 左相機在 +0.06 m、右相機在 −0.06 m（模型檔） |
| `IMU.T_b_c1` | R = [[0,0,1],[−1,0,0],[0,−1,0]]、t = (0, 0.06, 0) | IMU 在 `stereo_link` 上；Gazebo 相機看 link 的 +x，ORB-SLAM3 用光學座標 |
| IMU 雜訊 | 1.6968e-4、2.0e-3、1.9393e-5、3.0e-3，200 Hz | 模型的雜訊就是 EuRoC 的 ADIS16448（Kalibr 的連續時間值） |

`Camera.type` 用 `"PinHole"` 加兩台相機，不用 `"Rectified"`：ORB-SLAM3 v1.0 的 `Settings` 印設定時會去讀第二台相機，`Rectified` 不建它，節點一啟動就 segmentation fault。這組相機已經是理想雙目，ORB-SLAM3 自己算的校正是恆等（印出「Camera 1 parameters after rectification: [320 320 320 240]」）。

### 4. 模型的 IMU 偏差參數錯了（step-4 的 G10）

第一個試飛的 bag：雙目 ATE 0.119 m、雙目＋IMU 0.293 m（這兩個和本段的 0.082、0.143 m 都是修 §5 真值座標之前的值），加了 IMU 反而變差。拿真值對 IMU：陀螺和真值在時間差 0 時相關 0.9999，時間沒問題；加速度計每秒平均和真值差到 0.3～0.5 m/s²，地面上起飛前 (0.03, 0.01, 9.94)、降落後 (−0.35, −0.46, 10.11)，偏差 30 秒漂了約 0.5 m/s²。

原因在 gz-sensors 8 的 `GaussianNoiseModel.cc`：偏差每步更新 b ← e^{−dt/τ}·b + N(0, σ_b_d)，σ_b_d² = σ_b²·τ/2·(1 − e^{−2dt/τ}) ≈ σ_b²·dt。所以 `dynamic_bias_stddev`（σ_b）就是隨機漫步的密度，穩態標準差是 σ_b·√(τ/2)。step-4 把它當成穩態標準差，填了 √(τ/2)·σ_rw（τ = 1000 s，乘 22.4）：加速度計 0.067、陀螺 4.3e-4。改成 3.0e-3、1.9393e-5（`tests/test_sim_models.py` 照 Gazebo 的公式檢查，先紅 `01`、後綠 `02`）。重飛之後地面靜止時加速度計和真值差 0.01 m/s² 以內；同一種試跑雙目 0.082 m、雙目＋IMU 0.143 m。

step-4 的 GPS 基線不受影響：PX4 飛的是 x500 自己的 IMU（`imu_sensor`），`vio_imu` 只進 bag。step-4 的 bag 裡的 `vio_imu` 是錯的參數。

### 5. 怎麼量

- 錄 bag：`scripts/run_sitl_gps_square.sh --world arena --runs 3 --out out/s16_bags`（3/3 成功，每次約 94 s 牆鐘、38 s 模擬時間，每個 bag 約 455 MB、760～765 幀）。
- 離線：`scripts/run_ros2_sim_replay.sh --bags "out/s16_bags/run1/bag out/s16_bags/run2/bag out/s16_bags/run3/bag" --runs 5 --out out/s16_replay`：`ros2 bag play` 三個感測器 topic → 節點 → 獨立 recorder，每個 bag × 每種模式 5 次（30 次）。
- 即時：`scripts/run_sitl_gps_square.sh --world arena --slam stereo_inertial --runs 5 --out out/s16_live_si`，`--slam stereo` 再 5 次（`out/s16_live_st`）。節點與 recorder 在模擬器之前起好；bag 不錄影像。
- 真值：`tools/sim_truth.py` 把 `/model/x500_stereo_0/pose`（ENU、每 12 ms）換到雙目的左相機光學座標或雙目＋IMU 的 IMU 座標，內插到 4 ms 格點；評估配對窗 1 ms。這個 topic 是**模型座標**，不是 base_link：`x500_stereo` 合併引入 `x500`、`x500` 再合併引入 `x500_base`，後者自己的 `<pose>` 是 0 0 0.24，所以 base_link 在模型座標上方 0.24 m。第一版把模型座標當 base_link，相機真值低了 0.24 m；這是機體座標裡的槓桿臂，飛機一傾斜就變成位置誤差，SE(3) 對齊消不掉。自審抓到後改成照合併的 include 從模型檔讀（先紅 `11`、後綠 `12`），全部 40 次用新真值重新評估（不重跑 SLAM）：ATE 中位數離線雙目 0.109 → 0.068 m、雙目＋IMU 0.139 → 0.103 m，即時 0.105 → 0.067、0.136 → 0.096 m。本段的數字都是修正後的。
- 影像時間戳和真值：把估計平移 −12～+12 ms（每 4 ms），run1 的 3 次雙目都在 −4 ms 最小、0 ms 次之，差 1～5%（例：0.0553、0.0558 m；+4 ms 0.0591、−8 ms 0.0577）。也就是影像可能比它的時間戳晚 0～4 ms（一個物理步）拍到；修真值之前是 0 ms 最小。評估照原定用 0 ms，沒有看結果再改。
- 評估：`tools/eval_sim_slam.py`，SE(3) 對齊，三種看法：`final`＝ORB-SLAM3 結束時存的 `f_traj.txt`；`online`＝recorder 收到的全部位姿一起對齊；`online_last`＝最後一次換座標系之後的那段（節點標記的 map change，加上相鄰兩筆差 > 1.0 m）。跳動門檻原本沿用 step-3 的 0.5 m，但這條航線最快 10 m/s、相鄰兩幀差到 0.53 m，雙目每次有 3～12 個「跳動」，最後一段只剩降落；改成 1.0 m（先紅 `07`、後綠 `08`），全部 40 次重新評估（`--update-run-json`，不重跑 SLAM）。即時的幀數用節點與 recorder 看到的較多者（bag 錄製在模擬器之後才開始，少前幾幀；`09`、`10`）。

### 6. 離線重播：3 個 bag × 每種模式 5 次（`out/s16_replay`）

ATE 是 SE(3)、5 次的中位數（最小～最大），單位 m。

| 模式 | bag | 成功 | final ATE | online ATE | online 最後一段 | 收到的位姿 / 影像幀 | 延遲中位數 / p95（牆鐘 ms） |
|---|---|---|---|---|---|---|---|
| 雙目 | run1 | 5/5 | 0.060（0.050～0.259） | 0.080（0.070～0.347） | 同 online | 1.000 | 74 / 96 |
| 雙目 | run2 | 5/5 | 0.070（0.054～0.233） | 0.088（0.066～0.260） | 同 online | 0.999 | 76 / 101 |
| 雙目 | run3 | 5/5 | 0.067（0.053～0.085） | 0.086（0.071～0.101） | 同 online | 0.999 | 76 / 101 |
| 雙目 | 全部 15 次 | 15/15 | **0.068（0.050～0.259）** | 0.086（0.066～0.347） | 0.086 | 0.999 | 76 / 101 |
| 雙目＋IMU | run1 | 5/5 | 0.103（0.101～0.110） | 9.8（3.6～18.0） | 0.086 | 0.771 | 82 / 104 |
| 雙目＋IMU | run2 | 5/5 | 0.086（0.080～0.090） | 3.0（2.0～8.2） | 0.057 | 0.776 | 81 / 103 |
| 雙目＋IMU | run3 | 5/5 | 0.107（0.098～0.114） | 5.9（1.6～12.5） | 0.121 | 0.775 | 82 / 107 |
| 雙目＋IMU | 全部 15 次 | 15/15 | **0.103（0.080～0.114）** | 5.9（1.6～18.0） | 0.086（0.054～0.130） | 0.775 | 81 / 104 |

- **30 次全部追到底**：雙目每一幀都 OK；雙目＋IMU 前約 170 幀（起飛前、在地上）是「沒初始化」：ORB-SLAM3 的雙目＋IMU 要看到足夠的加速度才開始（log 一直印「not enough acceleration」），所以收到的位姿只有 77%。
- **雙目比雙目＋IMU 準**：0.068 對 0.103 m。最大誤差中位數雙目 0.23 m、雙目＋IMU 0.16 m，都在方形的轉角（最快 10 m/s、急停急轉）。雙目＋IMU 降落觸地之後高度會漂：run1 的兩次降落後的誤差 0.15～0.16 m（降落前 0.09 m），高度低了 0.13～0.14 m；run2 的兩次降落後 0.11 m，高度沒漂。雙目降落前後都在 0.05～0.06 m。推論：觸地的衝擊和停在地上的零速，IMU 初始化只看了 30 秒左右的飛行，偏差還沒收斂；沒有另外驗證。
- **雙目有兩次特別差**：run1 第 3 次 0.259 m、run2 第 1 次 0.233 m（最大誤差到 1.2 m）。同一個 bag 的其他 4 次都在 0.050～0.086 m，所以是 ORB-SLAM3 多執行緒的非決定性（G2），不是資料。40 次的 log 都沒有迴環或地圖合併。
- **雙目＋IMU 的即時位姿會跳**：IMU 初始化（和兩次細化）時重新定義世界座標，節點照 ORB-SLAM3 給的發，訂閱端收到的全部一起對齊時 ATE 1.6～18 m；最後一段（換完座標系之後）0.054～0.130 m。和 step-3 在 EuRoC 看到的一樣（G16，step-17 處理）。雙目沒有這個問題。
- 每幀追蹤時間中位數雙目 28 ms、雙目＋IMU 30 ms（節點量的）。

### 7. 即時：每種模式 5 次（`out/s16_live_si`、`out/s16_live_st`）

| 模式 | 成功 | final ATE | online ATE | online 最後一段 | 位姿 收到 / 發出 | 影像 節點收到 / 有發 | 延遲中位數 / p95 / 最大（牆鐘 ms） | 延遲中位數 / p95（模擬時間 ms） |
|---|---|---|---|---|---|---|---|---|
| 雙目＋IMU | 5/5 | **0.096（0.088～0.162）** | 3.8（2.1～5.8） | 0.057（0.053～0.163） | 5 次都 100% | 0.974～1.000 | 100 / 134 / 233 | 96 / 100 |
| 雙目 | 5/5 | **0.067（0.058～0.100）** | 0.082（0.079～0.116） | 同 online | 5 次都 100% | 0.999～1.000 | 92 / 124 / 173 | 90 / 100 |

- **收到率**：節點發的每一筆位姿，獨立 recorder 都收到了（10 次都是 100%，step-3 的「收到＝發出」）。節點收到的影像：雙目＋IMU 第 5 次少了 21 幀（97.4%），雙目第 5 次少 1 幀；少的都在第一個位姿之前（起飛前在地上）。推論：模擬器剛起、bridge 剛發布時，節點和 bridge 的 DDS 還沒配對好；recorder（best effort）同時收到了全部。沒有驗證。
- **延遲**：位姿到 recorder 的時間減掉同一幀影像到 recorder 的時間（同一個程序、同一個時鐘）。換成模擬時間（recorder 收到位姿時看到的 `/clock` 減掉影像時間戳）是 90～96 ms，p95 和最大都是 100 ms（兩幀）。其中約 49 ms 在影像進 ROS 之前：step-4 量到影像錄到時 `/clock` 已經比它的時間戳前進一格（step-4 段）。PX4 在 lockstep 下用的是模擬時間，所以 step-17 外部視覺的延遲要用模擬時間的這個數字。牆鐘的延遲比離線（76、81 ms）長，追蹤時間中位數也從 28～30 ms 變成 39～41 ms：同一台 4 核機器上還跑著 Gazebo 算圖、PX4 和 bridge。
- **和離線一樣準**：雙目 0.067 對 0.068 m、雙目＋IMU 0.096 對 0.103 m。即時倍率降到 0.40～0.43 也沒有丟幀（節點不丟幀，慢了就排隊；最大佇列 1）。
- **QoS（G5）**：`ros2 topic info -v --no-daemon`（每次存在 `run<i>/slam/qos.txt`）：bridge 的影像與 IMU 是 RELIABLE／VOLATILE，節點與 bag 錄製都訂 RELIABLE；節點的位姿 RELIABLE／VOLATILE、recorder 訂一樣的，`incompatible_qos_events` 0。試跑時一次用 daemon 的 `ros2 topic info` 在飛完後把影像的訂閱數印成 0（節點其實一直在收），之後改用 `--no-daemon`；原因沒查。

### 8. 測試

先紅後綠（`01`～`10`）：`tests/test_sim_models.py` 的 IMU 雜訊照 Gazebo 公式（`01`、`02`）；`tests/test_odom_stats.py` 的模擬時間延遲（`03`、`04`）；`tests/test_sim_slam_eval.py` 的評估與彙整（`05`、`06`）、跳動門檻與 `--update-run-json`（`07`、`08`）、`--frames auto` 與收發比（`09`、`10`）；自審之後：真值的 base_link 照合併的 include 讀（`11`、`12`），`--frames auto` 不算被截斷的最後一列（`13`、`14`）。這些是寫好工具之後才寫的：`tests/test_sim_arena.py`（世界、紋理、`sim_truth.py`；紋理工具與 `sim_truth.py` 在試跑時先寫了）、`tests/test_run_ros2_sim_replay.py`（假引擎＋自己寫的 Gazebo 形狀的 bag，雙目 ATE ≈ 0 才算對）、`tests/test_run_sitl_gps_square.py` 的 `--world`、`--slam` 用法錯誤。

### 踩坑（原本以為 → 實際）

- **step-4 的 bag 可以直接拿來跑 SLAM** → PX4 預設世界沒有任何紋理，ORB-SLAM3 一個關鍵幀都沒有。
- **`dynamic_bias_stddev` 是穩態標準差** → Gazebo 把它當隨機漫步密度用；照 τ 換算反而讓偏差漂快 22 倍。看 VIO 比純視覺差的時候，先拿真值對 IMU。
- **影像已經是校正過的，`Camera.type: "Rectified"` 最簡單** → ORB-SLAM3 v1.0 在印設定時讀第二台相機，`Rectified` 沒建，啟動就當掉。
- **step-3 的跳動門檻 0.5 m 到處適用** → 是照 EuRoC 的速度定的；這條航線每幀最多 0.53 m。
- **節點啟動後才起模擬器也沒差** → 詞彙表要載 7 秒，bridge 先發的 31 幀節點收不到；改成先起節點。
- **`/model/<名字>/pose` 是 base_link** → 是模型座標；PX4 的 `x500_base` 自己有 0.24 m 的 `<pose>`，經過兩層合併的 include 才到 base_link。座標差一個常數槓桿臂，SE(3) 對齊也救不回來（ATE 大了 50%）。
- **ORB-SLAM3 存空軌跡沒事** → 0 個關鍵幀時存檔會當掉（exit 139）。

### 驗收（ROADMAP step-16）

| 標準 | 結果 |
|---|---|
| 方形航線 ATE 對 Gazebo 真值，5 次中位數記入基線，作為 §0 門檻的依據 | SE(3)、`f_traj.txt`：離線雙目 0.068 m、雙目＋IMU 0.103 m（各 15 次）；即時雙目 0.067 m、雙目＋IMU 0.096 m（各 5 次）（§6、§7） |
| 即時模式下訂閱端收到率與延遲分布記入基線 | 位姿收到／發出 10 次都 100%；影像節點收到 97.4～100%；延遲中位數牆鐘 92～100 ms、模擬時間 90～96 ms，p95 100 ms（§7） |

§0 的 0.5 m 門檻是 EKF2 定點的水平漂移，不是 SLAM 的 ATE；這裡的 0.07～0.10 m 是 SLAM 在急速方形上的整趟誤差，定點時的表現要到 step-18 才量得到。

### 沒驗到的

- 沒有 GPU、軟體算圖；即時倍率 0.40～0.46。真的即時（1.0）下的延遲與丟幀沒量。
- 影像太理想（G10）：沒有動態模糊、滾動快門、曝光變化、鏡頭畸變；紋理是人造的。
- 只有一條航線（step-4 的方形，PX4 預設速度、最快 10 m/s）與一個世界；懸停、慢飛沒有量。
- 雙目＋IMU 降落後高度漂移的原因（推論是 IMU 初始化時間太短），沒有驗證；影像可能比時間戳晚 0～4 ms，沒有再查。
- 柱子和方塊共用 3 張紋理（每個面都一樣），重複紋理對 ORB-SLAM3 的影響沒有單獨量（40 次都沒有迴環或地圖合併）。
- 節點少收的 21 幀的原因（推論是剛起時的 DDS 配對），沒有驗證；daemon 版 `ros2 topic info` 把訂閱數印成 0 的原因沒查。
- ORB-SLAM3 存空軌跡時當掉沒有修（只在沒有任何關鍵幀時發生）。
- 工作站上的數字還沒量；`docs/step16.html` 的渲染沒有人眼看過。

## step-17：SLAM 位姿送進 EKF2，GPS 與外部視覺並存（2026-12-30）

**機器**：雲端 Ubuntu 24.04 容器，4 個邏輯核心、沒有 GPU。**這一段的容器換過主機**：CPU 從 step-16 的 Intel Xeon @ 2.10GHz 換成 @ 2.60GHz（有 AVX-512）。換了之後第一次跑 Gazebo 就 `Illegal instruction`（算圖執行緒）：`~/.cache/mesa_shader_cache` 是舊主機的 llvmpipe 編出來的機器碼。把它移開（`/tmp/mesa_shader_cache.old-host`）後正常。PX4 v1.17.0、ROS 2 Jazzy、ORB-SLAM3 v1.0、step-16 的世界與設定檔。本段數字都在 `step-17` 分支上量。證據在 `/mnt/project-files/learn-slam/step17-evidence/`（不進 repo）。沒有裝新的套件、沒有改白名單。

### 1. 讀 PX4 v1.17.0 之後的決定

| 問題 | 讀到的 | 決定 |
|---|---|---|
| `pose_frame`（G15） | FRD 的定義是「和真北差一個固定、任意的航向，z 朝下」；FRD 時 `ev_pos_control.cpp` 用姿態誤差濾波器（`ev_control.cpp`：`q_ekf · q_ev⁻¹`，`AlphaFilter`，時間常數 10 s）把位置轉進 EKF 的座標，NED 時直接用 | FRD：SLAM 的世界沒有北 |
| 時間戳（G8） | PX4 SITL 的時鐘被 `GZBridge::clockCallback` 設成 Gazebo 的模擬時間；uXRCE-DDS 收進來的 `timestamp_sample` 會減掉 agent 牆鐘的偏移、再和現在取小（`Tools/msg/templates/ucdr/msg.h.em`），0 則填現在；EKF2 用 `timestamp_sample − EKF2_EV_DELAY − dt/2`（`estimator_interface.cpp`），延遲視窗 `EKF2_DELAY_MAX` 預設 200 ms | `timestamp_sample`＝影像時間戳（Gazebo 時間），`UXRCE_DDS_SYNCT 0`（即時倍率 0.4 時牆鐘偏移一直在變），`EKF2_EV_DELAY 0`，`timestamp` 填 0 |
| 換世界的跳動（G16） | `reset_counter` 變了就是 `ev_reset`：GPS 融合時重設視覺位置偏差（`_ev_pos_b_est.setBias`），沒有 GPS 時把 EKF 位置重設到視覺；姿態誤差濾波器也重設 | 節點加 `world_frame_epochs`（frame_id 尾巴 `/n`，每次 patch 0005 的計數變就加 1），轉換節點跟著把 `reset_counter` 加 1；不丟掉 IMU 初始化前的位姿 |
| 要融合什麼 | GPS 融合時，`ev_yaw_control.cpp` 不接受非 NED 的 yaw；`velocity_frame` 不是 NED／FRD／BODY_FRD 時整筆丟掉（`ev_control.cpp` 的 `default: return`）；GPS 融合時視覺位置的變異數下限是 `EKF2_GPS_P_NOISE²`（0.5 m） | `EKF2_EV_CTRL 3`（水平＋垂直位置）；速度 NaN、`velocity_frame` UNKNOWN（EKF2 用預設 BODY_FRD，速度 NaN 不用）；變異數 NaN（`EKF2_EV_NOISE_MD 1` 用參數） |
| 其他參數 | `EKF2_HGT_REF` step-5 是 3（視覺），GPS 開著時用 PX4 預設 1（GNSS）；`vehicle_visual_odometry` 只在 SDLOG_PROFILE 的 estimator replay（bit 1，全速）或視覺（bit 7，30 ms）裡（`logged_topics.cpp`）；posix rcS 用 set-default 設 131（bit 0、1、7） | `scripts/px4_ev_slam.params`：`EKF2_EV_CTRL 3`、`EKF2_HGT_REF 1`、`UXRCE_DDS_SYNCT 0`、`SDLOG_PROFILE 3`（拿掉 bit 7，同一個 topic 只記一次全速的，讀回保證 bit 1 在）；其餘照 step-5 的 `px4_ev.params`（`--gps on`：`EKF2_GPS_CTRL 7`） |

換算（`tools/slam_to_px4.py`）：`T_E_F = T_W_E⁻¹ · T_W_S · T_B_S⁻¹ · T_B_F`，S 是 SLAM 回報的感測器（雙目＝左相機光學座標、雙目＋IMU＝`stereo_link` 上的 IMU），T_B_S 從模型檔讀（`tools/sim_truth.py`，和 step-16 的真值同一份），F 是 base_link 的 FRD。雙目的 E＝第一幀時的機體 FRD（ORB-SLAM3 雙目的世界是第一台相機）；雙目＋IMU 的 E＝ORB-SLAM3 的世界 y、z 反向（IMU 初始化後重力對齊、z 朝上）。測試的期望值從 GZBridge 的 `odometryCallback`／`rotateQuaternion` 抄（`tests/test_slam_to_px4.py`）：隨機 30 個傾斜到 30° 的位姿，轉換後和 GZBridge 的 NED 只差一個固定的純航向旋轉，誤差 < 1e-4。

### 2. 怎麼量

- `scripts/run_sitl_gps_square.sh --world arena --slam MODE --ev --runs 5`：step-16 的即時 SLAM，加上 `tools/slam_to_px4.py`（節點之後、模擬器之前起好），PX4 帶 `px4_params_ev.sh --gps on --slam` 的參數開機、每個值讀回。三批：雙目＋IMU（`out/s17_ev_si`）、雙目（`out/s17_ev_st`）、雙目＋IMU 但 `--ev-ctrl 0`（不融合，其餘全同，`out/s17_ctrl`），每批 5 次，15/15 成功、沒有殘留程序。
- `tools/sitl_slam_ev_report.py <batch>`：全部從 PX4 的 ULog（PX4 時鐘＝Gazebo 時鐘），視窗是離地到開始降落（約 15 s）。真值：`vehicle_local_position_groundtruth` 是模型座標，用 `vehicle_attitude_groundtruth` 加模型檔的 0.24 m 移到 base_link（EKF、GPS 天線、轉換節點都是 base_link）。這和 step-4、step-5 的真值不同，所以 EKF 誤差要和同一批條件的對照組比，不要和 step-4、5 的數字比。

### 3. 融合有沒有發生（驗收 1）

| | 雙目＋IMU 融合 | 雙目融合 | 不融合（對照） |
|---|---|---|---|
| `cs_ev_pos` 為真的時間比例（視窗內） | 5 次都 1.000 | 5 次都 1.000 | 5 次都 0 |
| `cs_gnss_pos` | 1.000 | 1.000 | 1.000 |
| 視覺位置 innovation 中位數 | 0.037 m（0.027～0.072） | 0.278 m（0.222～0.289） | — |
| innovation p95 | 0.110 m（0.086～0.126） | 0.460 m（0.380～0.499） | — |
| innovation 最大 | 5.3 m（0.98～26.0） | 0.55 m（0.43～1.10） | — |
| 拿掉 `reset_counter` 變的那幾筆後最大 | 0.148 m（0.129～0.167） | 同上 | — |
| test ratio 最大（拿掉重設筆） | 0.003 | 0.044 | — |
| fused／rejected | 98.4%／0.3%（被拒的都是重設筆） | 100%／0% | — |
| 視覺高度 innovation 中位數 | 0.022 m | 0.012 m | — |

括號是 5 次各自的值的最小～最大，前面是 5 次的中位數。`estimator_aid_src_ev_pos` 在 SDLOG_PROFILE 3 下是全速記錄（每次約 300 筆在視窗內）。

- 雙目＋IMU 的大 innovation（0.5 m 以上的 11 筆）全部落在 `reset_counter` 變的那一筆（相差 4 ms，EKF2 把樣本時間往前挪 dt/2）：那一筆的 innovation 是重設偏差之前算的，接著就走重設的路，沒有當成移動融合。重設前後 0.5 s，EKF 水平誤差的變化最大 0.043 m（0.021～0.081）；不融合的對照組同一個量是 0.038 m（0.030～0.067），也就是看不出跳動。
- test ratio 很小，是因為 GPS 融合時視覺的變異數被墊到 0.5 m²（§1）。

### 4. 視覺輸入在 PX4 那一端

| | 雙目＋IMU | 雙目 | 對照 |
|---|---|---|---|
| 延遲中位數／p95（`timestamp − timestamp_sample`，PX4 時鐘） | 100／108 ms | 96／104 ms | 100／108 ms |
| 換世界（`reset_counter` 變） | 5～6 次 | 0 次 | 5～6 次 |
| 轉換節點收到＝送出 | 15 次都相等，refused 0 | | |
| ULog 涵蓋的期間內 PX4 沒收到的 | 0 | 4 次 0、1 次 2 筆（共 670） | 0 |

- 延遲和 step-16 的即時模式（模擬時間 90～96 ms）一致，在 EKF2 的 200 ms 視窗內：時間戳這條路是通的（G8）。另一個檢查：在最長的世界段上把視覺位置平移 −100～+100 ms（每 4 ms）對真值，最好的位移 0～+4 ms（中位數 +4 ms 雙目＋IMU、0 ms 雙目），和 step-16 看到的「影像可能比時間戳晚 0～4 ms」一樣。
- ULog 的頭尾少幾十筆：logger 在第一批視覺樣本之後才開始、在上鎖時停；這不是傳輸掉的。

### 5. GPS、SLAM、真值三方對照（驗收 2）

水平誤差，對 base_link 真值，視窗內。每格是 5 次各自中位數的中位數（最小～最大）。

| | 雙目＋IMU 融合 | 雙目融合 | 不融合（對照） |
|---|---|---|---|
| GPS 定位（`vehicle_gps_position`） | 0.034 m（0.025～0.037） | 0.033 m（0.032～0.035） | 0.030 m（0.026～0.035） |
| SLAM（每個世界段各自 SE(3) 對齊） | 0.077 m（0.063～0.101） | 0.089 m（0.031～0.234） | 0.075 m（0.063～0.106） |
| EKF 估計（`vehicle_local_position`） | **0.055 m**（0.034～0.085） | **0.302 m**（0.250～0.311） | **0.042 m**（0.026～0.049） |
| EKF p95 | 0.109 m | 0.432 m | 0.079 m |
| EKF 最大 | 0.122 m | 0.447 m | 0.101 m |

- Gazebo 的 GPS 幾乎沒有雜訊（0.03 m），比 SLAM 還準。所以在模擬裡，GPS 開著時融合 SLAM 不會讓 EKF 變好：雙目＋IMU 稍微變差（0.042 → 0.055 m），雙目變差很多（→ 0.302 m）。真實的 GPS 誤差是公尺級，這個比較只說明融合的機制，不說明真機上的好壞。
- 雙目第 5 次的 SLAM 是 0.234 m（ORB-SLAM3 存檔的軌跡 0.785 m，含降落），沒有換世界、每一幀都 OK：和 step-16 的兩次 0.23～0.26 m 一樣是 ORB-SLAM3 多執行緒的變異（G2）。EKF 那一次 0.290 m，和其他 4 次差不多：雙目的 EKF 誤差不是 SLAM 造成的，見 §6。
- EKF 的垂直誤差三組都約 0.2 m（對照 0.217 m），而 GPS 高度和模型座標的真值差 0.017 m。真值的 `ref_alt`（0.226 m）和 EKF 的原點差這麼多，垂直參考沒有釐清，所以垂直的數字不拿來比較。

### 6. 雙目融合為什麼讓 EKF 變差：EKF2 記住了起飛前的航向誤差

| | 雙目＋IMU 融合 | 雙目融合 | 不融合 |
|---|---|---|---|
| EKF 航向誤差：離地時 | 6.06°（5.96～6.18） | 6.08°（6.01～6.24） | 5.92°（5.85～5.98） |
| EKF 航向誤差：視窗結束時 | −0.03° | 0.78° | −0.03° |
| 第一筆視覺比離地早 | 0.2～0.4 s | 4.5～5.1 s | （不融合） |
| EKF2 轉視覺位置用的航向，對真的差（最長世界段） | 0.19°（0.00～1.12） | **4.67°**（3.63～4.74） | — |

- 三組在地上時 EKF 的航向都錯約 6°（磁力計對準；原因沒查），飛起來後靠 GPS 修正，視窗結束時都在 1° 內。
- EKF2 轉 FRD 視覺位置用的旋轉，是 `q_ekf · q_ev⁻¹` 經過低通濾波，濾波器在視覺開始或 `reset_counter` 變時重設成當下的值。工具從 `estimator_aid_src_ev_pos` 的 observation 加上 `estimator_ev_pos_bias` 還原 EKF2 實際用的航向，和視覺位置對真值 SE(3) 對齊的航向比。
  - 雙目：視覺在地上就開始送，濾波器重設時記下了 EKF 錯 6° 的航向；之後一直沒有重設，濾波器跟得很慢，飛完還錯 3.6～4.7°。在 20 m 的方形上，4.7° 就是 1 m 以上的位置不一致，偏差估計器和 GPS 拉扯，EKF 誤差 0.30 m，EKF 自己的航向也被拉偏到 0.8°。
  - 雙目＋IMU：離地時才開始追蹤，飛行中又換 5～6 次世界，每次都重設濾波器；最後一次重設時 EKF 的航向已經修好，所以只錯 0.19°。
- 推論（沒有另外驗證）：濾波器的係數用 EKF 的週期（10 ms）算，但只在每筆視覺（50 ms）更新一次，實際時間常數約 50 s，不是 10 s；觀察到的修正速度（18 s 只修 1°）和這個一致。
- 給 step-18 的意思：關掉 GPS 之後，EKF 的航向只剩視覺，起飛前的航向誤差會跟著留下來。可以考慮的做法：EKF 航向收斂之後才開始送（或送一次 `reset_counter`）、用雙目＋IMU、或改成 NED（自己對準北）。還沒有試。

### 7. 測試

先紅後綠（證據 `01`～`14`）：`tests/test_slam_to_px4.py` 的換算（對 GZBridge）、欄位、`reset_counter`（`01`、`03`）與節點＋轉換節點的整條 ROS 2 鏈（假引擎，`02`、`03`）；`tests/test_px4_params_ev.py` 的 `--slam`（`04`、`05`）；`tests/test_sitl_slam_ev_report.py`（`07`、`08`；航向 `09`、`10`；拿掉重設筆 `11`、`12`；傳輸 `13`、`14`）。`tests/test_run_sitl_gps_square.py` 加了 `--ev`、`--ev-ctrl` 的用法錯誤（這幾條在加選項前也會因為「不認得的參數」而過，不算紅過）。自審之後（`15`、`16`）：轉換節點遇到壞訊息（例如四元數全 0）計數、繼續送，不再讓整個節點停掉；報告工具一次執行有怪的 ULog 時記下錯誤、其他次照算；另外確認模型的兩台相機平行、只差 y 方向 0.12 m，所以 ORB-SLAM3 校正後的左相機就是模型的左相機。腳本的修正（模擬器沒起來才用 10 s 的捷徑、飛行中轉換節點死掉記成 `ev_failed`、`--ev-ctrl 03` 正規化）用 1 次實飛確認。自審另一條建議（雙目＋IMU 丟掉 IMU 初始化前那段）沒有改：會改變送進 EKF2 的資料、15 次要重飛，而這一段已經記在「沒驗到的」。

### 踩坑（原本以為 → 實際）

- **`velocity_frame` 填 UNKNOWN 沒差** → 速度沒給時 EKF2 確實略過速度，但 `vel_frame` 如果是 EKF2 不認得的值，`controlExternalVisionFusion` 整筆 return，位置也不融合。uORB 轉進來的 UNKNOWN 會留在預設的 BODY_FRD，所以這裡沒事；自己組 `extVisionSample` 的人要注意。
- **uXRCE-DDS 的時間同步一定要開** → 模擬時間比牆鐘慢時，同步反而把模擬時間的時間戳換錯；lockstep SITL 送 Gazebo 時間要關掉。
- **`frame_id` 不變就沒有換世界** → ORB-SLAM3 換世界時 frame_id 一直是 `orbslam3_world`，轉換節點分不出來；所以節點把世界編號寫進去，沒有編號的轉換節點直接拒收。
- **ULog 的真值就是 base_link** → 是模型座標（step-16 的 0.24 m）；GPS 天線在 base_link 上。
- **融合視覺一定讓 EKF 變好** → GPS 很準時不會，而且視覺在 EKF 航向還沒收斂前開始送，航向誤差會被記住（§6）。
- **容器換主機不影響** → 舊主機的 Mesa 著色器快取讓 Gazebo `Illegal instruction`。
- **模擬器起不來時節點會自己結束** → 節點從沒收到東西，沒有「最後一筆」可以算閒置；腳本等完整個 `--timeout`。改成起不來時 10 s 就停。

### 驗收（ROADMAP step-17）

| 標準 | 結果 |
|---|---|
| `estimator_status_flags.cs_ev_pos` 為真，ulog 的外部視覺 innovation 統計記入基線 | 融合的 10 次在離地到開始降落之間 `cs_ev_pos` 都 100% 為真；innovation 統計 §3 |
| GPS 與外部視覺並存時，GPS、SLAM、Gazebo 真值三方對照記入基線（G12） | §5、§6：GPS 0.03 m、SLAM 0.08～0.09 m、EKF 不融合 0.042 m、融合雙目＋IMU 0.055 m、融合雙目 0.302 m |

### 沒驗到的

- 只有 Gazebo 的 GPS（幾乎沒有雜訊）；真實 GPS 的誤差下，融合 SLAM 的好處沒有量。
- EKF 起飛前 6° 航向誤差的原因（磁力計、磁偏角模型）沒查；§6 的「實際時間常數約 50 s」是讀碼推論。
- 雙目＋IMU 在 IMU 初始化前約 2 s 的那段，E 不是 z 朝下（違反 FRD 的定義），EKF2 靠完整的姿態誤差照樣轉對；沒有試丟掉這段的差別。
- EKF 垂直誤差約 0.2 m 的來源（真值與 EKF 的高度原點）沒釐清。
- 沒有 GPU，即時倍率約 0.4；真的即時下的延遲沒量。只有一條航線、一個世界。
- 工作站上的數字還沒量；`docs/step17.html` 的渲染沒有人眼看過。

## step-18：關 GPS，只靠 SLAM 定點 60 秒（最終鏈路，2026-12-30）

**機器**：和 step-17 同一台雲端 Ubuntu 24.04 容器（4 個邏輯核心、沒有 GPU，CPU Xeon @ 2.60GHz）。PX4 v1.17.0、ROS 2 Jazzy、ORB-SLAM3 v1.0、step-16 的有紋理世界、step-17 的轉換節點與參數。本段數字都在 `step-18` 分支上量。證據在 `/mnt/project-files/learn-slam/step18-evidence/`（不進 repo）。沒有裝新的套件、沒有改白名單。

### 1. 關 GPS 的那一刻，EKF2 做什麼（讀 v1.17.0 `ev_pos_control.cpp`）

- GPS 開著時，FRD 的視覺位置先用姿態誤差濾波器轉進 EKF 的座標，再走偏差估計器（`_ev_pos_b_est`，step-17）：融合的是「視覺減偏差」，變異數至少 0.5 m。
- `param set EKF2_GPS_CTRL 0` 之後 `cs_gnss_pos` 變假，偏差估計器跟著停（`setFusionInactive`）。這個變化算成一次重設（`bias_estimator_change`），沒有 GPS 時重設就是 `resetHorizontalPositionTo(視覺)`：EKF 的水平位置直接跳到視覺的位置，之後視覺就是唯一的水平參考。
- 之後 `reset_counter` 每變一次，也是直接重設位置（不再只是重設偏差）。Position 模式的設定點跟著 EKF 的位置重設平移（`delta_xy`），所以機體不會被拉去新的位置。
- 高度參考：`EKF2_HGT_REF 1`（GPS）不能用了，EKF2 改用氣壓計（`cs_baro_hgt`）；航向一直是磁力計（`cs_mag_3d`）。10 次都是 100%。

### 2. 怎麼量

- `scripts/run_sitl_slam_ev_hold.sh`：`run_sitl_gps_square.sh --world arena --slam MODE --ev --hold 90 --gps-off-at 30` 的包裝。`--hold` 是這一步加的：飛行節點換成 step-5 的 `tools/px4_hold_flight.py`（offboard 起飛到 5 m、Position 模式、搖桿置中），`--gps-off-at 30` 在定點第 30 s 下 `param set EKF2_GPS_CTRL 0`（step-5 驗證過的飛行中關法；`failure gps off` 在 Gazebo Harmonic 沒有作用）。前 30 s 讓 SLAM 和 GPS 一起融合，量的是關 GPS 之後的 60 s。
- `tools/sitl_slam_hold_report.py <batch>`：全部從 PX4 的 ULog。關 GPS 的時刻＝飛行節點記下的指令完成時刻，換到 PX4 的時間。漂移＝base_link 真值（step-17 的換法）離關 GPS 那一點的水平距離。EKF 的估計：`vehicle_local_position` 扣掉自己的重設（每次 `xy_reset_counter` 變的 `delta_xy`），比較「EKF 以為移了多少」和「真的移了多少」。
- 兩批各 5 次：雙目（`out/s18_st`）、雙目＋IMU（`out/s18_si`）。10/10 成功，每次牆鐘 261～305 s，結束時沒有殘留程序。

### 3. 試飛：雙目＋IMU 在懸停時一直初始化不了

第一次試飛用雙目＋IMU（`out/s18_try1`）：定點成功，關 GPS 後 60 s 最大漂移 0.12 m；但 SLAM 在 60 s 內換了 20 次世界。節點的 log 每隔幾秒就是 `Not enough motion for initializing. Reseting...`、`TRACK: Reset map because local mapper set the bad imu flag`（`out/s18_si` 第 1 次的 log 裡這兩種訊息有 69 行）：ORB-SLAM3 的 IMU 初始化需要加速度的變化，起飛後直接懸停給不了，初始化一失敗就把整張地圖重設。換世界的間隔大多是 2.7 s，加上 0.1 s 內連兩次的重設。step-16、17 的方形航線有足夠的運動，所以沒有這個問題。

因此腳本預設改用雙目（改預設前先改測試、先紅）；決策 2 的「整合用雙目＋IMU」沒有改，兩種模式都各跑 5 次。

### 4. 結果（驗收）

關 GPS 之後 60 s（每批 5 次的中位數，括號是 5 次的範圍）：

| | 雙目 | 雙目＋IMU |
|---|---|---|
| 成功 | 5/5 | 5/5 |
| 機體水平漂移 中位數 | **1.1 cm**（0.8～3.2） | **4.8 cm**（2.6～8.2） |
| 機體水平漂移 最大 | **3.4 cm**（1.9～5.3） | **11.7 cm**（10.3～13.5） |
| 結束時的漂移 | 1.1 cm（0.6～2.8） | 6.9 cm（1.6～12.3） |
| EKF 以為的移動與真的移動之差 最大 | 1.4 cm（1.2～2.6） | 8.9 cm（8.3～10.8） |
| `cs_ev_pos` 為真 | 100% | 100% |
| GPS 旗標變假（指令後） | 0.03 s（0.02～0.13） | 0.03 s（0.02～0.23） |
| 關 GPS 時 EKF 位置重設 | 1.3～5.3 cm | 0.11～2.3 m |
| 窗內 SLAM 換世界 | 0 次 | 20 次（19～25） |
| 外部視覺 innovation 中位數 | 3.2 mm | 5.1 mm |
| 離開 Position 模式 | 0 次 | 0 次 |

並列的上限與參考（都是最大漂移）：

| | 最大水平漂移 | 量的範圍 |
|---|---|---|
| step-5 完美視覺，開機就關 GPS | 3.6～4.5 mm | 定點的 60 s（模型座標真值） |
| step-5 完美視覺，飛行中關 GPS | 12.4 mm（1 次） | 定點的 60 s |
| 這一步，關 GPS 之前（GPS＋SLAM 一起） | 雙目 5.7～8.7 cm、雙目＋IMU 5.5～9.7 cm | 定點開始到關 GPS 的 30 s |
| 這一步，關 GPS 之後 | 雙目 1.9～5.3 cm、雙目＋IMU 10.3～13.5 cm | 60 s |
| §0 暫定門檻 | 0.5 m | |

- 雙目定點比「GPS＋SLAM」還穩：GPS 開著時視覺的變異數下限是 0.5 m，EKF 主要跟著 GPS（Gazebo 的 GPS 也有小雜訊）；關了之後 SLAM 的 3 mm 級 innovation 直接拿來定位。關 GPS 前的 30 s 從剛進 Position 模式算，可能也包含起飛的餘震（沒有分開量）。
- 雙目＋IMU 每 2.7 s 左右換一次世界，EKF 的位置每次直接重設到新世界（最大一次跳 6.2 m），設定點跟著平移，機體幾乎不動，但每次都帶一點誤差進來（「EKF 以為的移動」差到 9 cm）。
- 和 step-5 不完全同一把尺：step-5 的真值是模型座標、範圍從定點開始算；這裡是 base_link、從關 GPS 算。量級的差（mm 對 cm）不受影響。

### 5. 門檻

全部 10 次都在 0.5 m 以下，最大 0.135 m。基線沒有顯示 0.5 m 不合理，所以維持（ROADMAP §4 決策 6）：這裡的數字來自幾乎沒有雜訊的模擬（G10）、一個有紋理的世界、一個定點位置，用它收緊 §0 等於把模擬的理想寫進專案目標。要一條模擬回歸用的門檻可以另訂（例如雙目 0.1 m），還沒訂。

### 6. 測試

先紅後綠：`tests/test_run_sitl_slam_ev_hold.py`（用法錯誤、`--print-command` 的參數轉換、預設值）、`tests/test_run_sitl_gps_square.py` 的 `--hold`、`--gps-off-at` 用法錯誤、`tests/test_sitl_slam_hold_report.py`（關 GPS 時刻、扣掉 EKF 自己的重設含 8 位元繞回、從關 GPS 算的漂移、估計漂移誤差、門檻判定、一次壞的不拖累整批）。在 main 上跑這幾個新測試：14 failed、12 errors（證據 `01`；用法錯誤有幾條在 main 上也會因為「不認得的參數」回 2 而過，不算紅過）；分支上 56 passed（`02`）。預設改成雙目時先改測試，1 failed 再改腳本。自審 6 條全部修了（先紅：4 failed，證據 `06`；綠 `07`）：報告的整批判定改成「每次都有報告、沒有離開 Position 模式、每次的窗都夠長、最大漂移在門檻以下」才算過，不再只看有報告的那幾次；`--settle 0` 時沒有「關 GPS 前」那段就記成空，不讓整次報告失敗；EKF 的重設計數一次跳超過 1（兩次重設落在兩筆記錄之間，`delta_xy` 只剩最後一次）會計數並警告。查過這兩批的 ULog：`vehicle_local_position` 每 8 ms 記一筆（`SDLOG_PROFILE` 的 bit 1），10 次都沒有一次跳超過 1，數字不變。包裝腳本加總定點時間改成定點小數（`%g` 會變成 `1.00005e+06`）；兩條用法檢查改成專案慣例的寫法；「0.1 s 內」改成實測的 0.02～0.23 s。修完之後雙目再飛 1 次（`out/s18_check`）：成功，最大漂移 3.3 cm。

### 踩坑（原本以為 → 實際）

- **雙目＋IMU 在哪都比較好** → 懸停給不了 IMU 初始化需要的運動，ORB-SLAM3 每幾秒重設地圖；step-17 的方形航線沒有這個問題。
- **關 GPS 時 EKF 會慢慢轉到視覺** → 是一次直接重設（偏差估計器停掉算成重設），指令後 0.02～0.23 s 內完成。
- **位置重設會把機體拉過去** → Position 模式的設定點跟著 `delta_xy` 平移；雙目＋IMU 一次跳 6 m 也沒動。
- **關 GPS 之後高度沒有參考** → EKF2 自己改用氣壓計（`EKF2_HGT_REF` 不用改）。

### 驗收（ROADMAP step-18）

| 標準 | 結果 |
|---|---|
| `scripts/run_sitl_slam_ev_hold.sh` 自動完成起飛、關 GPS（step-5 的方式）、Position 模式定點 60 秒、降落，連續 5 次 | 雙目 5/5、雙目＋IMU 5/5；沒有離開 Position 模式，GPS 旗標 0.02～0.23 s 內變假（§4） |
| 水平漂移相對 Gazebo 真值的中位數與最大值記入基線，與 step-5 的完美視覺上限並列，和 0.5 m 比較 | §4、§5：雙目中位數 0.8～3.2 cm、最大 1.9～5.3 cm；雙目＋IMU 2.6～8.2 cm、10.3～13.5 cm；step-5 3.6～12.4 mm；全部 < 0.5 m，門檻維持 |

### 沒驗到的

- 只有一個定點位置、一個世界、一個高度（5 m），60 s；更長的定點、紋理少的地方、風都沒試。
- 雙目＋IMU 在懸停前先做一段運動（讓 IMU 初始化成功）再關 GPS，沒有試。
- step-17 的 6° 航向誤差在這裡沒有影響（定點不移動），但關 GPS 之後要移動時會有；沒有量。
- Gazebo 的 GPS、磁力計、氣壓計都很乾淨；真實感測器下的數字沒有。
- 沒有 GPU，即時倍率約 0.4；工作站上的數字還沒量；`docs/step18.html` 沒有人用瀏覽器看過。

## step-19：故障注入特性化（時間戳 +100 ms、外參 +2°、影像中斷 3 秒，2026-12-30）

**機器**：和 step-18 同一台雲端 Ubuntu 24.04 容器（4 個邏輯核心、沒有 GPU，Xeon @ 2.60GHz）。本段數字都在 `step-19` 分支上量。證據在 `/mnt/project-files/learn-slam/step19-evidence/`（不進 repo）。沒有裝新的套件、沒有改白名單。這是基線 PR：只量，不修；要修的排進 ROADMAP step-21。

### 1. 讀 v1.17.0：EKF2 會怎麼看這三種故障

- **時間戳**：EKF2 不拒收「未來」的視覺（`EstimatorInterface::setExtVisionData` 只減掉 `EKF2_EV_DELAY` 和半個週期，按時間排進緩衝）。但 uXRCE-DDS 在反序列化時就把 `timestamp_sample` 截成不晚於收到的時刻（`Tools/msg/templates/ucdr/msg.h.em`：`math::min(ts - time_offset, hrt_absolute_time())`）。所以比延遲大的正偏移，到 EKF2 時只剩「延遲歸零」。
- **外參**：FRD 時 EKF2 用姿態誤差濾波器（`q_ekf · q_ev⁻¹`，完整的旋轉，含傾斜）把視覺轉進自己的座標（step-17）。固定的外參旋轉讓視覺的姿態和世界都偏一個固定角度；懸停時這個角度不變，會被濾波器當成世界的差吸收。
- **中斷**：最後一筆視覺之後 2 × `EV_MAX_INTERVAL`（0.4 s），`ev_control.cpp` 停掉所有視覺融合（`vision data stopped`）；純慣性推算超過 `EKF2_NOAID_TOUT`（預設 5 s）才判水平位置無效（`ekf_helper.cpp`）。恢復時沒有 GPS，`startEvPosFusion` 把位置重設到視覺。

### 2. 怎麼注入、怎麼量

- 故障加在 `tools/slam_to_px4.py`（`Fault` 類別）：`--fault-dt-ms 100`（`timestamp_sample` 加 100 ms）、`--fault-rot-deg 2`（轉換節點以為相機繞機體 y 軸多轉了 2°，相機中心不動，和 step-15 的 `perturb_openvins_config.py` 同一種定義）、`--fault-drop 80:3`（影像時間 80～83 s 之間的位姿都不送；世界編號照樣追，恢復時不會漏掉換世界）。`run_sitl_gps_square.sh --ev-fault`、`run_sitl_slam_ev_hold.sh --fault` 傳下去，`meta.json` 和轉換節點的統計檔都記下來。
- 飛的是 step-18 的最終鏈路：雙目、GPS＋SLAM 起飛、定點 30 s 後關 GPS、再定點 60 s。時間戳和外參從開機就錯（設定錯誤的樣子）；中斷在關 GPS 後約 30 s。每種 3 次（`out/s19_dt100`、`s19_rot2`、`s19_drop3`），9/9 成功，每次牆鐘 249～273 s；無故障對照是 step-18 的 5 次（`out/s18_st`）。
- `tools/sitl_slam_hold_report.py` 多算：PX4 端延遲（`timestamp - timestamp_sample`）、innovation 被拒收的比例與最大 test ratio、純慣性推算（`cs_inertial_dead_reckoning`）的時間，以及每段 0.5 s 以上的視覺中斷：`cs_ev_pos` 幾秒後變假、恢復後幾秒回來、中斷中與之後 5 s 機體漂了多少、`xy_valid` 的最小值、恢復後的重設。

### 3. 結果（關 GPS 後 60 s；中位數，括號是各次的範圍）

| | 無故障（step-18，5 次） | 時間戳 +100 ms | 外參 +2° | 影像中斷 3 s |
|---|---|---|---|---|
| 成功 | 5/5 | 3/3 | 3/3 | 3/3 |
| 機體漂移 中位數 | 1.1 cm（0.8～3.2） | 2.1 cm（2.0～2.6） | 0.8 cm（0.7～2.1） | 3.6 cm（1.9～3.6） |
| 機體漂移 最大 | 3.4 cm（1.9～5.3） | 3.6 cm（3.5～5.2） | 2.4 cm（1.7～3.2） | 6.2 cm（3.3～6.3） |
| EKF 以為的移動之差 最大 | 1.4 cm（1.2～2.6） | 2.2 cm（1.5～2.3） | 1.5 cm（1.3～2.2） | 3.4 cm（1.4～4.0） |
| PX4 端延遲 中位數 | 96 ms（92～100） | **0 ms**（0～0） | 88 ms（88～92） | 92 ms（88～92） |
| innovation 中位數 | 3.2 mm | 3.4 mm | 3.4 mm | 3.3 mm |
| 拒收 | 0% | 0% | 0% | 0% |
| `cs_ev_pos` 為真 | 100% | 100% | 100% | 95.5% |
| 純慣性推算 | 0 s | 0 s | 0 s | 2.7 s |
| 離開 Position 模式 | 0 | 0 | 0 | 0 |

- **時間戳 +100 ms**：PX4 端延遲變成 0 ms（最大 8～12 ms），也就是被截掉了：實際的影像比收到時早 96 ms，加 100 ms 變成「未來」4 ms，PX4 再把它截成收到的那一刻。所以 EKF2 收到的偏移是 96 ms，不是 100 ms。懸停時位置幾乎不變，晚 0.1 s 融合沒有差別：innovation、拒收、旗標都和無故障一樣，漂移差在各次的範圍內。
- **外參 +2°**：一樣看不出來。innovation 沒有變大、沒有拒收、沒有重設；懸停時固定的角度被 EKF2 的姿態誤差濾波器吸收（§1）。
- **影像中斷 3 s**：最後一筆之後 0.55 s（0.55～0.56）`cs_ev_pos` 變假（0.4 s 的門檻＋EKF2 的延遲視窗），純慣性推算約 2.7 s；`xy_valid` 一直為真（離 5 s 還遠），沒有離開 Position 模式。恢復後 0.20～0.21 s `cs_ev_pos` 回來，同時把位置重設到視覺，跳 0.4～2.6 cm。中斷中機體漂 0.8～2.0 cm，之後 5 s 內最多 0.8～3.6 cm；整段 60 s 的最大漂移比無故障大一些，仍在 0.5 m 的十分之一左右。
- innovation 的 test ratio 一直在 0.001 以下：`EKF2_EVP_NOISE` 0.1 m 比 mm 級的 innovation 大很多，所以幾公分的錯 EKF2 的門檻看不出來，也不會拒收。

### 4. 要修的（排成 ROADMAP step-21）

1. 時間戳偏移的防呆：比延遲大的正偏移在 PX4 端只會看到「延遲 0」，沒有任何警告。
2. 影像中斷的極限：3 s 撐得住；`EKF2_NOAID_TOUT` 5 s（step-5 的反例約 4 s）之後位置無效、會離開 Position 模式。要量出極限並決定保護動作。
3. 懸停時看不出時間戳和外參的影響，要在關 GPS 後的移動中重量。
4. step-17 的航向誤差（視覺在 EKF 航向收斂前就送）、step-18 的雙目＋IMU 懸停初始化，一起排進去。

### 5. 測試

先紅後綠：`tests/test_slam_to_px4.py` 的三種故障（`timestamp_sample` 只動這一欄、外參旋轉等於用那個錯的外參建轉換節點、中斷窗內不送但世界編號照追、統計檔計數）；`tests/test_sitl_slam_hold_report.py` 的中斷偵測、`cs_ev_pos` 變假與回來的時刻、中斷中與之後的漂移；`tests/test_run_sitl_slam_ev_hold.py` 的 `--fault` 傳遞。在加功能前跑：轉換節點 4 failed（證據 `01`）、報告 3 failed（`02`）、`--fault` 1 failed。用法錯誤的幾條（`--fault-*`、`--ev-fault` 的錯誤值）在加功能前也會因為「不認得的參數」回 2 而過，不算紅過。自審 7 條全部修了（先紅：7 failed，證據 `04`；綠 `05`）：負的時間偏移讓 `timestamp_sample` 變成負數時，轉換節點記成拒收、繼續送（原本會在發布時出錯、整個停掉）；中斷的統計改成：旗標在中斷中沒變假（或中斷後才變假）就不算「回來的時間」、窗裡沒有樣本時記空、跨過關 GPS 時刻的中斷也找得到、整批摘要的每一項都取同一段（最長的）中斷；`tools/sitl_slam_ev_report.py` 在有時間偏移時不比對傳輸（送出的時間戳含偏移、PX4 又截掉，對不上）；`run_sitl_gps_square.sh` 不再把下一個選項當成值。四批重算，數字不變。修完之後影像中斷再飛 1 次（`out/s19_check`）：成功，0.56 s 停融合、恢復後 0.20 s 回來、中斷中漂 1.9 cm、最大漂移 4.9 cm。

### 踩坑（原本以為 → 實際）

- **時間戳加 100 ms，EKF2 就晚 100 ms** → PX4 收訊息時把未來的時間戳截掉，實際只偏到延遲那麼多（96 ms），而且看不到任何警告。
- **外參錯 2° 一定看得出來** → 懸停時被姿態誤差濾波器吸收；要移動才會顯出來（沒量）。
- **影像一斷 EKF 就失去位置** → 0.4 s 停融合，但純慣性推算 5 s 內位置仍算有效；3 s 只漂 1～2 cm。
- **innovation 會告訴你出錯了** → 噪聲參數 0.1 m 比 mm 級的 innovation 大很多，test ratio 一直 < 0.001。

### 驗收（ROADMAP step-19）

| 標準 | 結果 |
|---|---|
| 每種故障下 EKF2 的反應（innovation、拒收、旗標變化、重設）與真值漂移記入基線 | §3：三種各 3/3，表裡每一列 |
| 發現要修的項目排成後續 step（行為 PR） | §4 → ROADMAP step-21（5 項） |

### 沒驗到的

- 每種故障只有一個大小（+100 ms、+2° 繞 y、3 s）、一個時間點，各 3 次；負的時間偏移、其他軸、更長的中斷沒試。
- 全部在懸停時量；移動中的影響沒有量（排進 step-21）。
- 外參錯誤只讓轉換節點以為錯，SLAM 自己的雙目標定沒有動（ORB-SLAM3 看到的影像是對的）。
- 沒有 GPU，即時倍率約 0.4；工作站上的數字還沒量；`docs/step19.html` 沒有人用瀏覽器看過。

## step-20：換引擎接進同一鏈路（OpenVINS，2026-12-30）

**機器**：和 step-17～19 同一台雲端 Ubuntu 24.04 容器（4 個邏輯核心、沒有 GPU，Xeon @ 2.60GHz）。本段數字都在 `step-20` 分支上量。證據在 `/mnt/project-files/learn-slam/step20-evidence/`（不進 repo）。沒有裝新的套件、沒有改白名單：OpenVINS 是 step-15 建好的 `third_party/opt/openvins`（上游 master 6948812，不用 ROS）。

### 1. 只換節點

- 線 A 的 VO（step-11～14）沒有 IMU、也沒有即時節點；step-15 的 OpenVINS 是雙目＋IMU 的濾波器，和最終鏈路用的感測器一樣，所以選它。
- SLAM 節點（`ros2/learn_slam_orbslam3`）本來就把引擎藏在 `Engine` 介面後面（step-16 的 `fake_slam_node` 就是這樣做的）。加 `src/openvins_engine.cpp`，建成第三個執行檔 `openvins_node`：同一個 `node.cpp`、同樣的訂閱、同樣的 `/learn_slam/orbslam3/odom`（frame_id `orbslam3_world`，子座標 `imu0`）、同樣的 `node_stats.json`、`f_traj.txt`。新參數 `engine_config`（預設 `sim/openvins/x500_stereo/estimator_config.yaml`）；ORB-SLAM3 的詞彙檔與設定檔它不讀。只收 `stereo_inertial`，其他模式啟動就拒絕。
- 每一幀照 step-15 的 `openvins_euroc`：先餵這一幀的 IMU 視窗（上一幀之後、到這一幀為止），再餵雙目；單執行緒訂閱。位姿是 IMU 在 OpenVINS 世界（重力對齊、z 朝上）的 `T_w_b`，和 ORB-SLAM3 雙目＋IMU 的慣例一樣，所以 `tools/slam_to_px4.py` 用它 `stereo_inertial` 的換法，不用改。OpenVINS 沒有迴環、不換世界，`map_changed` 一直是假。
- `scripts/run_sitl_slam_ev_hold.sh`、`run_sitl_gps_square.sh`、轉換節點、PX4 參數都沒動；只用腳本本來就有的 `SLAM_NODE` 換節點：

```
SLAM_NODE=$PWD/build/ros2/learn_slam_orbslam3/openvins_node \
  scripts/run_sitl_slam_ev_hold.sh --slam stereo_inertial --out out/s20_ov
```

### 2. 模擬機體的 OpenVINS 設定（`sim/openvins/x500_stereo/`）

- 內參（針孔 fx = fy = 320、cx 320、cy 240、無畸變）、相機對 IMU 的外參（基線 0.12 m）、IMU 雜訊（陀螺 1.6968e-4、加速度計 2.0e-3、隨機漫步 1.9393e-5、3.0e-3，200 Hz）都和 step-16 的 ORB-SLAM3 設定與模型檔一樣（`tests/test_openvins_sim_config.py` 對 `tools/sim_truth.py` 的模型座標檢查）。
- 和 EuRoC 設定的差別：關掉線上標定（模擬的內外參是準的）、`track_frequency` 21（相機 20 Hz）、OpenCV 2 個執行緒、`verbosity WARNING`，以及初始化門檻。
- **初始化門檻**：OpenVINS 的靜態初始化等「晃一下」，1 s 內加速度計的樣本標準差超過 `init_imu_thresh`。step-16 的 bag 裡：站著 0.046～0.051 m/s²、PX4 起飛 0.68～0.85、方形航線的轉角 2.4～2.8。EuRoC 的 1.5 是手持的值，在這台機體上要等到第一個轉角（離地後 5.0 s）才初始化，純懸停永遠不會。改成 0.5：離地（真值高 0.1 m）後 0.3～0.4 s 就初始化。

### 3. 離線：step-16 的方形航線 bag

`scripts/run_ros2_sim_replay.sh --bags out/s16_bags/run1/bag --modes stereo_inertial --node .../openvins_node`（763 幀，約 1 分 50 秒）：

| | ATE（SE(3)） | 最大 | RPE | 有位姿的幀 |
|---|---|---|---|---|
| OpenVINS，門檻 0.5 | 0.139 m | 0.252 m | 0.040 m | 575/763 |
| OpenVINS，EuRoC 的 1.5 | 0.152 m | 0.547 m | 0.064 m | 482/763 |
| ORB-SLAM3 雙目＋IMU（step-16，5 次中位數） | 0.103 m | | | |
| ORB-SLAM3 雙目（step-16） | 0.068 m | | | |

只跑一個 bag、一次（依序餵、單執行緒時 OpenVINS 每次結果相同，step-15）。方形航線上 OpenVINS 比 ORB-SLAM3 差；原因沒查（關了線上標定，雜訊參數也沒有調）。

### 4. 即時：step-18 腳本原樣 5 次（關 GPS 後 60 s；中位數，括號是各次的範圍）

先試飛 1 次（`out/s20_try1`）：成功，最大漂移 3.8 cm。再 5 次（`out/s20_ov`），5/5 成功，每次牆鐘 223～240 s，結束時沒有殘留程序。對照是 step-18 的兩批（同一個腳本、同一個世界、同一個轉換節點與參數）：

| | ORB-SLAM3 雙目（`s18_st`） | ORB-SLAM3 雙目＋IMU（`s18_si`） | OpenVINS（`s20_ov`） |
|---|---|---|---|
| 成功 | 5/5 | 5/5 | 5/5 |
| 機體漂移 中位數 | 1.1 cm（0.8～3.2） | 4.8 cm（2.6～8.2） | 1.1 cm（1.0～2.1） |
| 機體漂移 最大 | 3.4 cm（1.9～5.3） | 11.7 cm（10.3～13.5） | 3.2 cm（2.0～4.4） |
| 關 GPS 前（GPS＋SLAM）最大 | 7.5 cm（5.7～8.7） | 8.7 cm（5.5～9.7） | 6.3 cm（5.0～9.2） |
| EKF 以為的移動之差 最大 | 1.4 cm（1.2～2.6） | 8.9 cm（8.3～10.8） | 1.5 cm（1.2～2.1） |
| 關 GPS 後換世界 | 0 | 20（19～25） | 0 |
| 整趟換世界 | 0 | 36～43 | 0 |
| PX4 端延遲 中位數 | 96 ms（92～100） | 100 ms（92～100） | 72 ms（68～72） |
| 每幀處理 中位數 | 34～41 ms | 35～45 ms | 12～14 ms |
| 第一筆位姿（對離地 0.1 m 的時刻） | 4.4～6.0 s 前 | 0.3 s 前 | 0.31～0.36 s 後 |
| innovation 中位數 | 3.2 mm | 5.1 mm | 1.5 mm |
| 離開 Position 模式 | 0 | 0 | 0 |

### 5. 差異歸因到引擎

腳本、轉換節點、PX4 參數、世界、航線都相同，差的只有節點裡的引擎：

- **漂移**：OpenVINS 和 ORB-SLAM3 雙目同一個量級（最大 2.0～4.4 cm 對 1.9～5.3 cm），比 ORB-SLAM3 雙目＋IMU 小三倍。ORB-SLAM3 雙目＋IMU 大，是因為懸停時它的 IMU 初始化一直失敗、每幾秒重設地圖（step-18），每次重設 EKF2 都跳一次位置；OpenVINS 的濾波器只在起飛時初始化一次，之後不換世界，所以同樣是雙目＋IMU，沒有這個問題。
- **延遲**：PX4 端少 24 ms（72 對 96 ms）。每幀處理少 22～27 ms（濾波器每幀只更新一次，ORB-SLAM3 每幀要追蹤局部地圖，另有局部建圖執行緒），延遲差和處理時間差一致。
- **起飛前沒有位姿**：OpenVINS 等起飛的加速度才初始化（§2），所以視覺在離地後 0.3～0.4 s 才開始送；ORB-SLAM3 雙目在地上就送（離地前 4.4～6.0 s）。這對 step-17 的航向誤差有沒有影響沒量。
- **降落與著地**：下降時 OpenVINS 的位置誤差長到 2.5～6.3 cm（ORB-SLAM3 雙目 1.1～3.4 cm），著地那一刻再跳一次，到 4～21 cm 後停住（ORB-SLAM3 雙目著地後 0.3～4.0 cm）；試飛那一次著地時 26 cm、之後 4 s 內往下發散到 2.4 m（誤差是整趟對真值、只用下降前的位姿做一次 SE(3) 對齊；著地＝真值高度到最後高度的 5 cm 內）。定點段不受影響。原因沒查（推測和著地的衝擊、相機離地太近有關）。

### 6. 測試

- `tests/test_openvins_sim_config.py`（4 條）：內參與 ORB-SLAM3 設定一樣、外參對模型座標、IMU 雜訊、估計器設定（含初始化門檻的範圍）。在 main 上跑：4 failed（設定檔不在，證據 `01`）。初始化門檻那條是看了離線結果才加的：用 EuRoC 的 1.5 時 1 failed，改成 0.5 後綠。
- `tests/test_openvins_node.py`（5 條）：只收 `stereo_inertial`（三種模式各一條）、設定檔不在就拒絕、step-16 bag 的重播（狀態、不換世界、子座標 `imu0`、離地後 2 s 內初始化（實際 0.36 s）、之後每幀都有位姿、ATE < 0.3 m）。在 main 上 skipped（沒有 `openvins_node`，證據 `01`）。第一版的重播條件「有位姿的幀 > 80%」用 EuRoC 的門檻時 482/763 沒過，這是看出初始化門檻問題的地方；改成「離地後 2 s 內初始化、之後每幀都有」。
- 自審 9 條都修了。先紅的 2 條（證據 `03`，綠 `04`）：引擎在工作執行緒丟例外時，節點原本直接 `std::terminate`（沒有統計檔、沒有軌跡），改成記下 `engine_error`、寫完統計、以 1 結束（假引擎加 `LEARN_SLAM_FAKE_THROW`）；沒有 OpenVINS 時建置會刪掉舊的 `openvins_node`（和 `orbslam3_node`），不留連到已經不在的函式庫的執行檔。其餘沒有先紅：OpenVINS 的狀態時間不是這一幀時（亂序、IMU 不夠）回 `RECENTLY_LOST`、不送舊狀態（bag 裡沒發生，重播結果不變：575 幀、ATE 0.139 m）；預設設定檔不在時改找執行檔所在 repo 的同一個檔；寫不了 `f_traj.txt` 時印錯誤；CMake 找不到 OpenVINS 函式庫時停下（`find_library` 的 `REQUIRED` 要 3.18）；模式測試改成比對 `got <模式>`；CLAUDE.md 記下這個測試用真引擎的例外。OpenVINS 沒有「跟丟」的狀態、發散也照送，排進 ROADMAP step-21。
- 修完之後全套測試 675 passed（證據 `05`），再飛 1 次（`out/s20_check`）：成功，最大漂移 2.2 cm、換世界 0 次、延遲 68 ms、`RECENTLY_LOST` 0 幀。

## step-21：修整合行為（step-17～20 的發現，2026-12-30）

**機器**：和 step-17～20 同一台雲端 Ubuntu 24.04 容器（4 個邏輯核心、沒有 GPU）。本段數字都在 `step-21` 分支上量。證據在 `/mnt/project-files/learn-slam/step21-evidence/`（不進 repo）：每項修正先紅後綠的測試輸出（01～11）、OpenVINS 著地的特徵數（12）。沒有裝新的套件、沒有改白名單。

**預設值改了一個**：`run_sitl_gps_square.sh --ev` 現在預設送航向同步（`--ev-heading-sync 2`，見第 4 節）。step-17～20 的數字是在沒有同步時量的；要重現，加 `--ev-heading-sync 0`（`run_sitl_slam_ev_hold.sh` 也接受，原樣往下傳）。其他預設都沒動。

### 1. 時間戳偏移的防呆

PX4 把晚於收到時刻的 `timestamp_sample` 截成收到時刻（uXRCE-DDS），所以偏移比真正的延遲大時，ULog 裡的延遲是 0，沒有任何警告（step-19）。轉換節點看不到 PX4 收到的時刻，所以檢查放在報告：`tools/sitl_slam_hold_report.py` 算每一次「PX4 端延遲 ≤ 0」的比例，超過 10% 就印 WARNING。已經飛過的批次重算：

| 批次 | 延遲 ≤ 0 的比例（各次） | 警告 |
|---|---|---|
| step-19 時間戳 +100 ms（`s19_dt100`） | 0.943、0.848、0.966 | 3/3 |
| step-18 雙目（`s18_st`）、step-19 外參 +2°（`s19_rot2`）、中斷 3 s（`s19_drop3`）、step-20 OpenVINS（`s20_ov`） | 0 | 0 |
| 本步移動中的 +100 ms（`s21_mv_dt100`） | 延遲中位數 0 ms | 3/3 |

### 2. 影像中斷的極限

step-18 的腳本、雙目，在第 80 s（關 GPS 後 50 s）中斷影像，各 1 次（`--fault drop=80:N`，`out/s21_drop4`～`s21_drop8`），時間從中斷開始算：

| 中斷 | 結果 |
|---|---|
| 4 s | 撐住：0.556 s 停融合，視覺回來後 0.204 s 恢復；中斷期間漂 2.4 cm，整段最大 3.7 cm |
| 5、6、8 s | 最後一筆視覺之後 4.56 s 水平位置無效，4.57～4.62 s PX4 從 Position 退到 Altitude（`nav_state` 1）；定點任務看到離開 Position 就送 NAV_LAND，0.04 s 後進 DESCEND；視覺回來 0.7 s 後水平位置有效，轉 AUTO_LAND，落地 |

極限在 4～4.6 s 之間（`EKF2_NOAID_TOUT` 5 s，減掉停融合前的約 0.5 s）。保護動作不加新的：PX4 的退回寫死在 `failsafe.cpp` 的 `checkModeFallback`（沒有參數），任務接著落地，視覺回來時已經在降落。

### 3. 移動中的故障

定點任務加了推桿動作（`tools/px4_hold_mission.py` 的 moves，`--square AT:LEG:STICK` 是前、右、後、左各 LEG 秒、中間停 2 s）。step-18 的腳本加 `--square 40:3:0.3`：關 GPS 10 s 後在 Position 模式飛約 1.4 m 的小方形，離起點最遠約 1.9 m，回到原點再懸停。各 3 次（中位數，括號是範圍）：

**第一輪**（航向同步門檻 1°、間隔 10 s 的中間版本，`out/s21_mv_*`）：

| | 回原點的差（真值） | EKF 以為的移動之差 中位數 | 同上 最大 | test ratio 最大 | PX4 端延遲 |
|---|---|---|---|---|---|
| 沒有故障 | 5.4 cm（2.2～7.2） | 1.5 cm（0.4～4.3） | 16.9 cm（16.6～17.0） | 0.0014（0.0014～0.0042） | 84 ms |
| 時間戳 +100 ms | 10.5 cm（7.9～18.6） | 6.0 cm（5.3～8.4） | 18.8 cm（16.4～21.4） | 0.050（0.024～0.084） | 0 ms（警告） |
| 外參 +2°（y 軸） | 6.6 cm（2.5～7.3） | 1.5 cm（0.8～3.9） | 16.5 cm（13.4～18.6） | 0.0023（0.0009～0.0036） | 88 ms |

**最後的程式**（航向同步 2°、間隔 3 s，`out/s21_mv2_*`）：

| | 回原點的差（真值） | EKF 以為的移動之差 中位數 | 同上 最大 | test ratio 最大 | PX4 端延遲 |
|---|---|---|---|---|---|
| 沒有故障 | 3.3 cm（1.5～7.3） | 1.9 cm（1.4～1.9） | 17.0 cm（15.4～18.9） | 0.0010（0.0008～0.0014） | 88 ms |
| 時間戳 +100 ms | 9.3 cm（6.8～15.2） | 1.7 cm（1.4～8.5） | 16.9 cm（14.1～21.6） | 0.0060（0.0050～0.0323） | 0 ms（警告 3/3） |
| 外參 +2°（y 軸） | 6.1 cm（2.1～6.2） | 1.3 cm（0.9～2.1） | 16.0 cm（15.5～16.1） | 0.0012（0.0007～0.0014） | 88 ms |

- 「EKF 以為的移動之差」是 EKF 的位移減真值的位移（從關 GPS 那一刻算）。沒有故障時最大也有 17 cm，約是位移的 9%：懸停時 EKF 的航向錯約 5°（第 4 節，懸停不會讓 EKF 航向收斂），移動時這個錯就變成位置差。
- 時間戳 +100 ms 在移動時看得出來：兩輪的回原點差都是沒有故障的 2～3 倍（中位數 9.3 對 3.3 cm、10.5 對 5.4 cm），test ratio 大 6～35 倍（還是遠低於 1，EKF2 不會拒收）。第一輪「移動之差」的中位數也大（6.0 對 1.5 cm），那一輪的同步門檻 1°，故障讓同步在方形上發生；門檻 2° 的這一輪在方形上只同步過 1 次，移動之差回到沒有故障的範圍。警告兩輪都是 3/3。
- 外參 +2° 在 1.4 m 的方形上仍然看不出來（和沒有故障同一個範圍）。
- 報告的判定是給定點用的：關 GPS 後有推桿動作的批次，判定寫「moved after the GPS cut (--square): not a hold」（第二次自審後加的），移動的批次看回原點的差和移動之差。
- 時間戳 +100 ms 的兩輪都是在「航向同步改用送出的時間戳」（第二次自審）之前飛的：那之前同步比的是影像時刻的 EKF 姿態，而 EKF2 用的是平移 100 ms 後的時刻；沒有故障時兩者相同，其他批次不受影響。

### 4. 航向：EKF2 記住起飛前的航向誤差

step-17 的現象：SITL 的 EKF 在地上的航向錯約 6°（磁力計對準），EKF2 在開始融合 EV、或 `reset_counter` 變的時候記住「EKF 姿態 × 視覺姿態⁻¹」的航向差，之後只慢慢跟；雙目在地上就送，所以記住的是錯的。GPS 方形航線開始加速後（約 18.5 s）EKF 航向收斂到約 0，但 EV 的航向差還是錯的，EKF 誤差 0.30 m。懸停（step-18）EKF 航向不會收斂，一直錯 5.5～6°。

做法（`tools/slam_to_px4.py`）：訂閱 `/fmu/out/vehicle_attitude`（取影像時刻 30 ms 內最近的一筆）與 `/fmu/out/estimator_status_flags`（`cs_ev_pos` 由假變真時取基準，和 EKF2 同時）。每一幀算 EKF 與視覺的航向差；這個差在 2 s 內變化 ≤ 1°（穩定）、而且和記住的差超過門檻，就送一次 `reset_counter`，EKF2 重新記住；兩次之間至少 3 s。換世界時重新取基準。`ev_stats.json` 的 `heading_syncs` 記每一次。

step-17 的雙目融合批次（GPS 開著的方形航線，5 次；`ev_heading` 是 EKF 與視覺航向差對真值的誤差，看最長的一段與最後一段）：

| | 門檻 | EKF 水平誤差 中位數 | 視覺航向誤差（最長一段） | 最後一段 |
|---|---|---|---|---|
| step-17（`s17_ev_st`，沒有同步） | — | 0.302 m（0.250～0.311） | 4.67° | — |
| 第一版：最新的 EKF 姿態、穩定 0.3°（`s21_ev_st`） | 1° | 0.298 m（0.274～0.326） | 4.39° | — |
| 穩定 1°（`s21_ev_st2`） | 1° | 0.190 m（0.095～0.313） | 4.18° | 1.40° |
| 影像時刻的姿態、整個旋轉（`s21_ev_st3`） | 1°，間隔 10 s | 0.114 m（0.059～0.268） | 1.43° | 0.31° |
| 最後的程式（`s21_ev_st4`） | 2°，間隔 3 s，融合開始取基準 | **0.044 m（0.032～0.073）** | 0.51° | 0.37°（−0.08～0.51） |
| 對照：step-17 不融合（`s17_ctrl`） | | 0.042 m | | |
| 對照：step-17 融合雙目＋IMU（`s17_ev_si`） | | 0.055 m | | |

- `s21_ev_st3` 差的兩次：一次在收斂前送了一次 −1° 的同步、之後 10 s 內不能再送；所以門檻改 2°、間隔改 3 s。
- `s21_ev_st4` 5 次各同步 1～2 次：−5.4°～−5.8° 在 20.2～21.6 s（方形航線加速、EKF 航向收斂後 2 s）。一次在 10.1 s 同步 +96°：那次 EKF 在 8.1 s 才對準磁北（航向從 0 跳到 96°），基準是對準前取的。
- 起飛時 EKF 的航向還是錯 6.0°（`ekf_yaw_error_at_liftoff`），這一項沒動；同步讓 EV 跟著 EKF 的航向走。
- 懸停沒有加速，EKF 航向不會收斂，同步也不會發生（第 7 節的 step-18 批次）。

### 5. 雙目＋IMU：關 GPS 前先飛一段

step-18 的雙目＋IMU 懸停時 ORB-SLAM3 的 IMU 初始化一直失敗、每幾秒重設地圖（關 GPS 後 60 s 內 19～25 次）。試 `--slam stereo_inertial --square 2:3:0.3`（開始定點 2 s 就飛小方形，關 GPS 前做完），2 次（`out/s21_si_warm_try`）：

- 小方形期間換世界 10～15 次，關 GPS 後 60 s 內 0 次：IMU 初始化在動的時候完成了。
- 但懸停約 50 s 後 ORB-SLAM3 開始漂，EKF 以為沒動：最大漂移 0.36 m 與 12.0 m（第二次飛走）。

有寫明理由的新數字：暖機選項（`--square`）保留，腳本預設維持雙目；懸停要用雙目＋IMU 就換 OpenVINS（step-20）。ORB-SLAM3 初始化後懸停漂的原因沒查。

### 6. OpenVINS 健康檢查

step-20 加的 OpenVINS 沒有跟丟的狀態。先加量測（`openvins_health.csv`：每幀 MSCKF 特徵、SLAM 特徵、位置標準差、速度）飛 2 次（`out/s21_ovhealth`）：

- 一次著地時 0.7 s 內特徵 36 → 6，OpenVINS 的速度停在 0.7 m/s（真值已經停了），誤差長到 2.7 m；另一次 45 個特徵，沒事。
- 起飛初始化後在空中最少 27 個；起飛那一刻掉到 5～11 個、0.65 s。位置標準差在發散時幾乎不變（0.088 → 0.12 m），不能拿來判斷。
- step-16 的方形航線 bag：10 m/s 的轉角 3～8 個特徵 1.2 s，誤差只有 8～15 cm。只看特徵數的第一版在這裡擋掉 24 幀；所以加「IMU 靜止」條件（1 s 內加速度計樣本標準差 < 0.3 m/s²；站著 0.05、起飛 0.68～0.85、轉角 2.4～2.8，step-20），懸停也算靜止。

規則（`feature_health.hpp`）：特徵少於門檻而且靜止持續 1 s → LOST、不送；特徵夠了持續 1 s → 恢復，第一幀標 `map_changed`（轉換節點加 `reset_counter`）。

| | 門檻 10（`out/s21_ov`，5 次） | 門檻 12（`out/s21_ov2`，5 次） |
|---|---|---|
| 成功、離開 Position | 5/5、0 | 5/5、0 |
| 關 GPS 後漂移 中位數／最大 | 2.3 cm（2.2～3.5）／4.7 cm（3.5～7.2） | 1.8 cm（1.0～2.5）／3.4 cm（2.7～4.2） |
| 著地前的位置誤差 最大 | 9～19 cm | 6～11 cm |
| 著地後擋下（LOST 的幀） | 2 次（73、33 幀） | 1 次（85 幀，到錄影結束） |
| 著地後的位置誤差 最大 | 0.13、0.25、0.51、1.57、3.54 m | 0.03、0.07、0.13、0.26、0.95 m |

- 門檻 10 時沒擋到的那次：著地後特徵卡在剛好 10～11 個，速度停在 0.93 m/s，誤差 3.5 m（證據 12）。擋到的兩次是著地 1.7、2.1 s 後才擋（「靜止」要等著地的衝擊離開 1 s 的視窗，再持續 1 s），擋之前已經漂了 1.2、0.5 m；恢復後再送的位姿還帶著這個差（換世界，EKF2 重新記住）。
- 門檻 12 的那一次發散：著地後 0.6 s 特徵 24 → 9 → 6，速度停在 0.7 m/s；著地 1.41 s 後擋下，之前送出的位姿已經差 0.95 m，之後到錄影結束都沒有再送。其他 4 次著地後特徵 20 個以上，誤差 3～26 cm，沒有擋。
- 改 12：step-16 bag 下降時最少 11～15 個，低於 12 的時間都不到 1 s，沒有擋；著地後 1.7 s 擋下，重播 ATE 0.139 m 不變（和 step-20 相同）。等速下降也算靜止，所以下降時特徵持續少於 12 個就會在空中停送；這個邊界沒有飛到過。
- 擋的是著地後；定點與降落中沒有觸發過。降落時誤差長到 9～19 cm 沒有修；著地後到擋下之間的 1～2 s 也照送（要更早擋，得在著地的那一刻看出 OpenVINS 的速度不對，等速下降時同一條規則會誤判，沒做）。

### 7. step-18 的批次重跑 5 次（驗收）

`scripts/run_sitl_slam_ev_hold.sh --out out/s21_final_st`（雙目、全部預設，包含航向同步 2°）。第一批（`out/s21_final_st`）3 次成功、2 次起飛前就失敗：我在那兩次的時間同時跑了含真飛行的測試，PX4 的 instance 0 被佔走（`px4.log`：PX4 server already running for instance 0），和程式無關；整批在 `out/s21_final_st2` 重飛 5 次，沒有同時跑別的：

| | step-18（`s18_st`） | step-21（`s21_final_st2`） |
|---|---|---|
| 成功、離開 Position | 5/5、0 | 5/5、0 |
| 漂移 中位數 | 1.1 cm（0.8～3.2） | 2.3 cm（1.5～3.2） |
| 漂移 最大 | 3.4 cm（1.9～5.3） | 3.8 cm（2.7～4.3） |
| EKF 以為的移動之差 最大 | 1.4 cm（1.2～2.6） | 1.9 cm（1.7～2.1） |
| 關 GPS 後換世界 | 0 | 0 |
| PX4 端延遲 中位數 | 96 ms | 88 ms（84～92） |
| innovation 中位數 | 3.2 mm | 3.3 mm |

- 全部在 0.5 m 以下（最大 4.3 cm），和 step-18 同一個範圍。
- 航向同步在 5 次中 2 次各送 1 次，都在約 10 s、起飛前 EKF 對準磁北的時候（+96°，第 4 節）；懸停中沒有同步。第一批成功的 3 次裡有 1 次在關 GPS 後 2 s 同步 −2.0°，EKF2 跳 6.5 mm。
- 第二次自審修完後（靜止視窗、送出時間戳的航向、移動不算定點）再飛 1 次檢查（`out/s21_check`）：成功，關 GPS 後最大漂移 2.4 cm，沒有離開 Position 模式；全套測試 722 條全過。

### 沒有驗證

- 真實感測器、GPU、其他世界與航線；每種中斷長度只飛 1 次；移動只有一種 1.4 m 的方形、一種故障大小。
- 懸停時 EKF 航向約 5～6° 的錯沒有修（要有加速才收斂）；移動時它變成約 9% 的位置差。
- ORB-SLAM3 雙目＋IMU 初始化後懸停漂的原因；OpenVINS 降落中的發散與著地衝擊的原因。
