# learn-slam

從剛體轉換、最佳化、相機與 IMU 模型一路做到「SLAM 位姿進 PX4 飛控、關掉 GPS 也能定點」的學習路線。
每個 step 是一個 PR，交付程式碼、驗收證據與一章教學頁。完整規劃見 [`ROADMAP.md`](ROADMAP.md)。

**預設讀者**：會 C++、Python、Linux 與 ROS 2，但沒有系統學過 SLAM 的工程師。

## 進度（照實寫）

| Step | 內容 | 狀態 |
|---|---|---|
| 1 | repo 骨架、環境盤點、評估工具基線 | 完成。基線記錄在雲端容器（Ubuntu 24.04、4 核、15.7 GiB RAM、**無 GPU**）實測的數據 |
| 2–20 | 見 ROADMAP §6 | 未開始 |

step-1 已驗證與未驗證的部分：

| 項目 | 狀態 |
|---|---|
| `tests/`（pytest，離線） | 雲端容器全過 |
| `scripts/setup_third_party.sh` 在新 clone 跑兩次、第二次全部跳過、弄壞 patch 時非零退出 | 雲端容器驗過 |
| `scripts/check_env.sh` | 雲端容器跑過，輸出在 `docs/baseline.md`（GPU／CUDA／driver 記為未偵測到） |
| `tools/eval_traj.py` 特性化 | 雲端容器在 EuRoC MH_01_easy 與 V1_02_medium 真值上驗過 |
| `scripts/fetch_euroc.sh` | 雲端容器實際下載 MH_01_easy、V1_01_easy、V1_02_medium 並驗過；兩個房間壓縮檔的 sha256 已釘在 `scripts/euroc.sha256` |

## 快速開始

在 repo 根目錄：

```bash
scripts/check_env.sh                      # 盤點這台機器
scripts/setup_third_party.sh              # 建 evo、Ceres、GTSAM、Sophus（缺 apt 套件會告訴你要裝什麼）
.venv/bin/python -m pytest                # 測試
scripts/fetch_euroc.sh                    # 下載 EuRoC（約 19 GB 壓縮檔，解開約 6 GB）
scripts/baseline_eval_traj.sh             # 評估工具特性化，預設用 MH_01_easy 真值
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
| `scripts/` | 環境盤點、第三方重建、資料下載、基線編排 |
| `tools/` | `eval_traj.py`（evo 包裝）、`perturb_traj.py` |
| `tests/` | pytest |
| `patches/` | 對第三方原始碼的本地修改（目前沒有） |
| `docs/` | `baseline.md`（append-only 基線紀錄）、教學頁 `index.html`、`stepNN.html` |

## 已知坑

見 `docs/baseline.md` 各 step 的「踩坑」段。step-1 最重要的一條：EuRoC 已搬到 ETH Research Collection，
一個房間一個大 zip、沒有官方 checksum（我們第一次下載的值釘在 `scripts/euroc.sha256`），舊的 `robotics.ethz.ch`
逐序列下載網址不能用了；壓縮檔是在 Mac 上做的，裡面的 `__MACOSX/` 與 `.DS_Store` 要排除。

## 授權

本 repo 的程式碼與教學頁採 [MIT](LICENSE)。

[ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) 是 GPLv3。本 repo 只用 `scripts/setup_third_party.sh`
把它抓進 `third_party/`（已列入 `.gitignore`），不放進 repo，所以 repo 內自己寫的程式碼可以用 MIT。
之後若**發布**連結了 ORB-SLAM3 的二進位（例如 ROS 2 wrapper 的編譯成品或容器映像），那部分要遵守 GPLv3；
`patches/` 裡對 ORB-SLAM3 的修改屬於對 GPLv3 程式碼的修改，patch 檔頭會標明適用 GPLv3。
其他第三方（evo GPLv3、Ceres BSD、GTSAM BSD、Sophus MIT）同樣不進 repo，各自依其授權。
