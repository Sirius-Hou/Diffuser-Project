# Final Submission Update Check

**Base version（上一版）：** `alec/paper-polish` @ `fec282b`, `report/final/en/main.tex`
**This version（这一版）：** `paper_editor_pass/main.tex` / `main.pdf`

## 概要 (Summary)

这一版只根据专业编辑（professional editor）的 diagnostic feedback 做了 targeted edits。

- **结构不变：** 论文结构（outline）、段落顺序、核心观点（core ideas）、实验数字和图表都没有动。
- **改动范围：** 一共 14 处（#1–#14），31 行新增、29 行删除；另外按作业要求补上了组员的 full name 和 student ID（#15）。
- **编译：** 编译后仍为 6 页，没有报错。
- **新数字：** 所有新出现的数字都来自论文已有的内容（Table I、Sec. IV-D、rerun 段落），或由已有参数直接算出，没有引入新的实验数据。

编辑意见归纳为以下几类问题：

| 类别 | 问题 | 对应修改 |
|---|---|---|
| Vague wording | 形容词含糊，没有给出具体量 | #2, #8, #11, #12, #13 |
| Repetitive framing | 摘要、引言、结论用同一套 "never saw / how far" 句式 | #3, #14 |
| Repetitive sentence structure | 图注和正文把触发条件说了两遍，句式几乎相同 | #6, #7 |
| Repeated catchphrase | "none picks / chooses the corridor" 反复出现 | #1, #4, #10, #14 |
| Generic paragraph opening | "reads as a ladder" 是空泛的开头，而且有误导 | #9 |
| Meta-language / overstatement | "We ask" 和 "Our objectives" 重复；"each tested" 和 "general lesson" 说过头 | #3, #4, #5 |
| Recap-heavy ending | 结论复述摘要，却漏掉了最影响结论解读的 junction / corner 差异 | #14 |

---

## 逐条修改 (Change-by-change)

### #1 Abstract（摘要，原第 46 行）

- **Before:** They help, but none of them picks the corridor.
- **After:** They help, but a valid detour still appears only when a sample happens to draw it.
- **Why（原因）：** "none picks the corridor" 在摘要、Contributions、小节标题和结论里出现了四次，成了口号（catchphrase）。编辑指出，这个口号模糊了结果里的一个重要区别：map-free 方法**有时确实能找到** valid detour，只是**不会主动选择** corridor。新句子把这个区别说清楚了：能找到，但靠的是运气。

### #2 Introduction 第一段（原第 54–55 行）

- **Before:** Following the old plan blindly crashes. A planner should detect the change and replan, without retraining, reliably and at low extra compute.
- **After:** Following the old plan blindly ends in a collision for the car and in a failed grasp for the arm. A planner should detect the change and replan without retraining, with a higher success rate and less planning time than replanning on a fixed schedule.
- **Why：**
  - "crashes" 给两个例子套了同一个戏剧化的后果。但物体滑落的后果是抓取失败（failed grasp），不是撞车，所以分开写。
  - "reliably and at low extra compute" 没有说明和谁比。改成和 fixed-schedule replanning（即 B1）比较，对应论文后面实际测量的 success rate 和 planning time（Table I）。

### #3 Introduction 第二段结尾（原第 62–65 行）

- **Before:** We ask: *when something a pretrained Diffuser never saw appears after training, how far can we get by changing only how we use the frozen model?* Our objectives are to find the limits of a frozen planner, to detect a broken plan earlier, and to reach a higher success rate at lower compute, changing only planning and sampling, never the model.
- **After:** We therefore change only planning and sampling, never the model, to find the limits of a frozen planner, to detect a broken plan earlier, and to reach a higher success rate with less planning time.
- **Why：**
  - 原文先用 "We ask" 提问题，紧接着用 "Our objectives are to" 再宣布一遍几乎一样的目标，后面还有 "Contributions"，三次 meta-language 拖慢了从 blocked-corridor 例子过渡到实验的节奏。
  - "never saw … how far" 这套句式在摘要和结论里也都有（repetitive framing）。研究问题保留在摘要里，引言只留一句目标。

### #4 Contributions (3)（原第 75 行）

- **Before:** …early push), each tested; they raise success but none chooses the corridor (Sec. IV-C).
- **After:** …early push); each raises success or the share of valid plans, but a valid detour still depends on a chance draw (Sec. IV-C).
- **Why：**
  - "each tested" 没有报告任何测试或结果，只是空话，所以删掉。
  - "none chooses the corridor" 是同一个口号（见 #1）。
  - "success or the share of valid plans" 更准确：Fix 3（early push）只做了 offline 测试，提升的是 valid plans 的比例，没有闭环成功率。

### #5 Contributions (4)（原第 77–78 行）

- **Before:** …raising longer-detour success to 79–86% (Sec. IV-D); we argue this split is the general lesson when the world changes after training.
- **After:** …raising longer-detour success to 79–86% in one maze with one model (Sec. IV-D).
- **Why：** "we argue … the general lesson" 一边宣布自己的结论很重要，一边把结论推广到了实验范围之外。我们只测了一个迷宫和一个模型（Limitations 里也这样写），所以改为明确写出适用范围，避免 overstatement。

### #6 Fig. 2 图注（原第 200–202 行）

- **Before:** Our planning loop: event-triggered receding-horizon control with the frozen Diffuser as the planner. It equals B2 until all 16 samples hit the obstacle; then A* picks the route and the Diffuser draws it leg by leg. Green: …
- **After:** Our planning loop: event-triggered receding-horizon control with the frozen Diffuser as the planner and A* as the route fallback. Green: …
- **Why：** 图注里的 "equals B2 until all 16 samples hit the obstacle; then …" 和图后正文第一句（见 #7）几乎一字不差，同一个触发条件解释了两次。触发条件留在正文里写清楚，图注只说明图里有什么。

### #7 Ours 小节第一句（原第 205 行）

- **Before:** Our method (Fig. 2) equals B2 until all 16 plans collide; then A* runs on the maze graph without *o*…
- **After:** Our method (Fig. 2) replans like B2. If all 16 plans collide, A* runs on the maze graph without *o*…
- **Why：** 同 #6。拆成两句，并换掉 "equals … until …; then" 的句式，不再和图注重复。

### #8 Ours 小节（原第 211–212 行）

- **Before:** Each leg fits easily in one plan, so both limits are avoided.
- **After:** A corner-version leg spans at most 4 cells with a horizon of at most 128 steps, against the 14-cell, 384-step budget of a full plan, so the length limit does not bind and the leg leaves the model little room to pick another corridor.
- **Why：**
  - "easily" 没有说余量有多大。改用具体数字：corner 版本每段最多 4 格，horizon 为 32 steps/cell × 4 = 128 步；完整计划的预算是约 14 格、384 步。
  - 同时把适用范围限定在 corner version。论文 Sec. IV-D 写明 junction 版本的 leg 仍然会受 wrong-corridor limit 影响，所以原文 "both limits are avoided" 对 junction 版本并不成立。

### #9 Results IV-A 段首（原第 282 行）

- **Before:** Table I reads as a ladder. Replanning is necessary: B0…
- **After:** In Table I, replanning is necessary: B0…
- **Why：** "reads as a ladder" 只是告诉读者该怎么看这张表，没有说哪一项在提升。这个比喻还有误导性：B1 完成 14/29，B2 只有 10/29，并不是逐级上升。删掉后直接进入结论。

### #10 小节标题 IV-C（原第 331 行）

- **Before:** Three map-free fixes help, but none picks the corridor
- **After:** Three map-free fixes raise success but still rely on chance
- **Why：** 同 #1，去掉重复的口号，并强调 map-free fixes 依赖随机采样。小节的 label（`sec:fixres`）没有变，所有交叉引用不受影响。

### #11 Fix 2 小标题（原第 374 行）

- **Before:** Fix 2: discarding at step 32 spends compute on the right samples.
- **After:** Fix 2: discarding at step 32 stops samples whose corridor already hits the obstacle.
- **Why：** "the right samples" 里的 "right" 没有定义。改为直接写出被丢弃的是哪些样本：在 step 32 时 corridor 已经穿过障碍物的那些。

### #12 Fix 2 段中（原第 379 行）

- **Before:** ρ > c (Prop. 1) holds with room: at step 32, …
- **After:** ρ > c (Prop. 1) holds: at step 32, …
- **Why：** "with room" 是一个定性判断，而后面紧接着就给出了具体的 ρ、c 和倍数，后者信息量更大。删掉多余的形容。

### #13 Fix 2 段末（原第 381–382 行）

- **Before:** Beyond the budget it cannot help (3/41) but stops X–Y% of the samples at 13–18% of the cost, detecting the missing detour cheaply.
- **After:** Beyond the budget it cannot help (3/41); it stops X–Y% of the samples at 13–18% of the cost of a full sample (33 of 256 steps), so the missing detour shows up after step 32.
- **Why：** "cheaply" 和 #12 的 "with room" 一样，是放在具体比例旁边的定性形容。改为写明成本基准（"of a full sample"）和具体步数。33 来自 j_c + 1 = 33 次网络调用（NFE）。

### #14 Conclusion（原第 435–440 行，"Future work" 之前全部重写）

**Before:**

> When something a pretrained Diffuser never saw appears after training, changing only how the frozen model is used gets far, but not all the way by the model alone. A predicted-collision trigger replans before contact, without a network call. Inside the model, one plan covers about 14 cells and the corridor is decided early in denoising; stitching, early rejection and an early push follow from these limits and raise success, but none picks the corridor; both limits can be measured before deployment. Letting A* pick the corridor while the frozen Diffuser draws the legs raises longer-detour success from 34% to 79–86% with less planning time.

**After:**

> Replanning on a predicted collision completes 10 of 29 longer detours. Letting A* pick the corridor while the frozen Diffuser draws the legs raises this to 23 of 29 (junction version) and 25 of 29 (corner version), and the corner version needs 37% less planning time than B2 (75 vs. 119 s). The junction version's gain shrank under new sampling noise and missed its pre-registered criterion (p=0.065 in both reruns); the corner version stayed significant in all three runs. Where the corridor must change within the budget, ours also beat the map-free fixes (113 vs. 95 of 123; exploratory). The two limits behind the fixes, about 14 cells per plan and a corridor fixed by reverse step 32, can be measured before deployment.

"Future work: …" 部分原样保留。

**Why：**

1. **Repetitive framing：** 开头 "never saw … changing only how … is used" 是摘要和引言里同一套框架的第三次出现。"gets far, but not all the way" 又是对一个结果部分早已量化的观点最模糊的表述，所以删掉，改为直接给出数字。
2. **Recap-heavy ending：** 原结论按摘要的顺序把 trigger、14 格预算、早期 corridor 选择、三个 fixes 和 34% → 79–86% 又说了一遍。
3. **漏掉了最关键的解读差异：** junction 版本在新采样噪声下**没有达到** pre-registered criterion（p=0.065），而 corner 版本三次都显著（Sec. IV-D 的 rerun 段落）。这是读者判断结论可靠性最需要的信息，现在写进了结论。
4. **数字来源：** 10/29、23/29、25/29、75 vs. 119 s 来自 Table I；p=0.065 来自 rerun 段落；113 vs. 95 来自 Table III 和 Sec. IV-D，并标注为 exploratory，和正文保持一致。

### #15 Author block（作者信息，原第 31–32 行）

这一条不属于编辑意见，是作业的格式要求：论文必须列出每位组员的 full name 和 student ID。

- **Before:**
  ```latex
  \author{\IEEEauthorblockN{Ke-Ting Wu, Xin-Yi Lin, Ken Chiang, Sirius Hou}
  \IEEEauthorblockA{ECE 780 Robot Learning, University of Waterloo}}
  ```
- **After:**
  ```latex
  \author{\IEEEauthorblockN{Ke-Ting Wu (ID: k284wu), Xin-Yi Lin (ID: x64lin), Ken Chiang (ID: k5chiang),
  Sirius Hou (ID: y45hou)}
  \IEEEauthorblockA{ECE 780 Robot Learning, University of Waterloo\\
  \{k284wu, x64lin, k5chiang, y45hou\}@uwaterloo.ca}}
  ```
- **Why：**
  - 作业明确要求在论文上写出所有组员的 full names 和 student IDs。
  - 我先试了 IEEE 常见的每人一栏（四个 author block，各三行）。那样标题区会多出约 9 行，论文被挤到 7 页，超出 6 页的限制。
  - 现在的版本把姓名和 ID 写在同一行，邮箱合并成一行，只比原来多一行，论文仍是 6 页。

---

## 未修改但值得留意 (Not changed, worth noting)

- **Contributions (1) 里的 "a ladder of training-free planning loops"：** 编辑只点名了 Results 第 282 行的 "ladder"，所以这里按 "targeted fixes only" 的原则没有改。但编辑认为 ladder 这个比喻有误导性（B1 优于 B2），团队可以考虑一并改成 "a series of" 或 "a set of"。
- **需要人工核对的推断措辞：**
  - #2 的 "failed grasp for the arm"；
  - #8 的 "little room to pick another corridor"。

## 验证 (Verification)

- 用 Tectonic（XeTeX）编译成功，共 6 页，没有错误，只有原本就有的 underfull box 警告。
- 在 PDF 文本中逐条搜索了上述修改后的句子，全部能找到。参考文献完整（[1]–[20]）。
