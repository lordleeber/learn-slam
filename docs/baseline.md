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
