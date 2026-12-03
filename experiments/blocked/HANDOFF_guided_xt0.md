# 給 Alec：xt0 guidance 的閉環測試（2026-12-02）

Ken 這邊準備，請 Alec 在 Apple GPU 上跑。凍結（11-29）之後才補的實驗，沒有事先登記，報告要寫成探索性結果。

**12/03 更新**：組員開會後實驗訂版，這是最後一個實驗，跑完不再延伸新的測試。主要比較只跑第 5 節的 (1)、(2)；(3) 預算外有空再跑。

## 1. 為什麼要跑

- 你的事先登記 C 節（`PREREGISTRATION_ext.md`）是離線測試：在 24 個球靜止的預算內情境上，xt0、前 64 步、gain 30，可用計畫從 365 增加到 480/1536（p = 7.6e-5）。
- 閉環沒有測過，報告目前只能寫「閉環沒測」。
- 你的確認實驗情境上已經有 B2、B2-ER、B2-stitch，都在同一台 Apple GPU 上。guidance 也在同一台跑，就能逐 seed 配對。guidance 強度設 0 時，抽出來的計畫和 B2 完全一樣，所以兩邊唯一的差別就是有沒有 guidance。
- 在 Ken 的 VM（CPU）上跑，大約慢 5 倍，也只能逐情境配對。
- **在報告裡怎麼用**：報告的故事是「Diffuser 不用地圖能處理一部分繞路，但有限制；把路線交給 A*（ours）效果更好」。xt0 是「不用地圖、在動作規劃層修路線問題」的最後一個候選，閉環結果決定報告怎麼寫：
  - 和 B2-ER 差不多（離線時兩者相當，這是預期）：不用地圖的修法都到同一個天花板，故事不變，限制裡「閉環沒測」可以拿掉。
  - 明顯比 B2-ER 好：故事改成「不用地圖也有一條路，但 A* 更穩」，要和 ours 的數字並排寫。

## 2. 先寫好的比較（跑之前寫的）

- **情境**：預算內、要繞路的 123 個。剩下的路 ≤ 15 格，而且堵住後的最短路比原本長。分組方式和你 `analyze_ext.py stitch` 的一樣。
- **主要比較**：`b2_guided_xt0` 對 `B2`，逐 seed 配對，雙尾 exact McNemar。預測：guidance 成功較多。
- **次要比較**（描述用）：
  - `b2_guided_xt0` 對 `b2_er`。預測：沒有明顯差別。你的離線總表裡，抽 16 條至少一條可用的機率，guidance 是 0.81 和 0.74，早期拒絕是 0.80 和 0.78。
  - 撞障礙物次數、失敗原因、每個 episode 的 NFE 和規劃時間。
- **可選**：預算外 41 個。預測：和 B2 一樣幾乎救不回來，因為離線時預算外 ≤ 1%。

## 3. 程式改了什麼（branch `ken/confirm-astar`）

`run_blocked.py` 的 `b2_guided` 改了兩處，不設定時行為和原本一樣：

- 把 `guide.xt_gain` 傳給 `guidance.guided_sample`（原本沒傳，固定是 1）。
- `guidance.Cost` 建在模型所在的裝置上（原本固定在 CPU，在 mps 上會出現裝置不一致的錯誤）。

在 Ken 的 VM（CPU）上跑過 1 個情境，程式能跑完。**mps 上沒有測過**，所以請先做第 4 節的檢查。

## 4. 設定

`configs/confirm_guided_xt0.json`、`configs/confirm2_guided_xt0.json`。

- 內容和 `confirm.json`、`confirm2.json` 一樣，只多了下面的 `guide`、`run_suffix`，以及名稱和說明。
- 裝置是 mps。
- 結果寫到 `results/confirm{,2}/b2_guided_xt0/`。

```json
"guide": {"scale": 3.0, "margin": 0.15, "variant": "xt0", "window": "first:64", "xt_gain": 30.0}
```

這組參數就是 C 節的主要設定 `xt0_first64_g30`：

- 只算障礙物成本，不讀牆，所以這個方法仍然不用地圖。
- 其他 guidance 參數用 `guided_sample` 的預設值，和 `diag/speciation_guidance.py` 一樣。

## 5. 步驟

在 `Diffuser-Project/` 底下：

```bash
git fetch origin && git switch -c alec/guided-xt0 origin/ken/confirm-astar   # 自己的分支，不動 Ken 的
R="python -m experiments.common.mj3.run experiments/blocked/run_blocked.py"   # 照你平常在 Mac 上跑 run_blocked.py 的方式
```

**(1) 檢查：強度 0 要和存好的 B2 一樣**（約 1–2 分鐘）

```bash
python3 - <<'EOF'
import json
c = json.load(open('experiments/blocked/configs/confirm_guided_xt0.json'))
c['guide']['scale'] = 0.0; c['run_suffix'] = '_scale0check'
json.dump(c, open('/tmp/scale0check.json', 'w'), indent=2)
EOF
$R --config /tmp/scale0check.json --method b2_guided --seeds 6002 6005 --no_png
python3 - <<'EOF'
import json, numpy as np
for s in (6002, 6005):
    a = json.load(open(f'experiments/blocked/results/confirm/b2_guided_scale0check/episodes/seed{s}.json'))
    b = json.load(open(f'experiments/blocked/results/confirm/B2/episodes/seed{s}.json'))
    xa = np.load(f'experiments/blocked/results/confirm/b2_guided_scale0check/episodes/seed{s}.npz')['rollout_xy']
    xb = np.load(f'experiments/blocked/results/confirm/B2/episodes/seed{s}.npz')['rollout_xy']
    n = min(len(xa), len(xb))
    print(s, 'success', a['success'], b['success'], 'steps', a['steps'], b['steps'], 'max diff', float(np.abs(xa[:n] - xb[:n]).max()))
EOF
rm -rf experiments/blocked/results/confirm/b2_guided_scale0check
```

- **一樣**：成功與否和步數相同，max diff 約為 0。往下跑。
- **不一樣**：可能是 mps 每次跑的結果不完全相同。照樣往下跑，但請告訴 Ken。那樣的話只能逐情境配對，不是逐 seed。

**(2) 主要：預算內、要繞路 123 個**

```bash
$R --config experiments/blocked/configs/confirm_guided_xt0.json --method b2_guided --seeds \
  6002 6005 6006 6007 6009 6010 6012 6014 6016 6017 6026 6027 6029 6031 6034 6035 6036 6037 6038 6039 6046 6048 \
  6049 6050 6052 6053 6054 6055 6058 6059 6061 6065 6066 6068 6071 6073 6074 6075 6077 6078 6079 6080 6081 6084 \
  6086 6087 6090 6091 6094 6105 6109 6110 6112 6113 6116 6117 6120 6126 6127 6128 6130
$R --config experiments/blocked/configs/confirm2_guided_xt0.json --method b2_guided --seeds \
  7001 7004 7008 7010 7012 7015 7017 7022 7024 7026 7029 7030 7031 7032 7034 7037 7039 7042 7044 7046 7047 7048 \
  7051 7052 7053 7055 7056 7058 7061 7062 7065 7066 7068 7071 7072 7075 7076 7078 7079 7082 7085 7086 7087 7088 \
  7090 7092 7093 7094 7095 7096 7097 7098 7101 7102 7103 7107 7108 7110 7112 7115 7116 7127
```

**(3) 可選：預算外 41 個**

```bash
$R --config experiments/blocked/configs/confirm_guided_xt0.json --method b2_guided --seeds \
  6011 6018 6021 6022 6023 6030 6041 6043 6044 6056 6062 6063 6069 6070 6076 6085 6088 6102 6114 6118 6119 6122 6123 6124 6125
$R --config experiments/blocked/configs/confirm2_guided_xt0.json --method b2_guided --seeds \
  7000 7011 7018 7035 7038 7057 7067 7073 7081 7089 7091 7099 7104 7106 7109 7113
```

注意：同一個資料夾跑兩次時，`run_meta.json` 只會留最後一次的紀錄。

## 6. 時間估計（推估，沒在 mps 上量過）

- 你存的 B2 在預算內、要繞路時，每個 episode 平均規劃 34 秒。C 節量到 guidance 每次抽樣約慢 1.7 倍，所以約 1 分鐘。加上模擬和其他開銷約 30 秒，每個 episode 約 1.5 分鐘。
- **123 個：一個進程約 3 小時。**
- 預算外 41 個：每個約 2–2.5 分鐘，再加約 1.5 小時。
- 失敗的 episode 會重抽到上限（10 次），所以有些會特別久。

## 7. 跑完之後

1. Commit `results/confirm/b2_guided_xt0/` 和 `results/confirm2/b2_guided_xt0/`，push 到 `alec/guided-xt0`。每個情境的 png 可以不放，跑的時候加 `--no_png`。
2. 分析用 `experiments/blocked/analyze_confirm_astar.py`，已經加好 `b2_guided_xt0` 和三組比較：對 B2、對 B2-ER、ours 對它。它用 d4rl 的迷宮，如果你的環境沒有 d4rl，Ken 這邊可以在 VM 上跑。
3. 結果請在報告標成「凍結後補的探索性結果」。

有問題找 Ken。
