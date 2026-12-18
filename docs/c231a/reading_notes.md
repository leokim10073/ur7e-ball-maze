# C231A MPC design study 閱讀筆記

涵蓋範圍:exp1 到 exp3(含補做的 exp8)。之後的實驗看完再往下加。

格式:每個實驗先是完整的解析,中間穿插「我問的問題」的格子,格子下面是說明。

數字來源:`docs/c231a/results/` 裡的 CSV 和 `README.md`。

---

## 0. 共同的基礎

### 0.1 這個分支做了什麼

106 的系統(PID、LQR、MPC、perception、planning)完全沒動。這個分支在旁邊加了一個離線的 MPC 實驗室:`src/maze_control/maze_control/study/`,以及 `scripts/study/exp1` 到 `exp8`。全部是離線 Python 模擬,沒有接回 ROS、MuJoCo 或實機。

### 0.2 模型:三重積分器

每一個軸(x、y 各一份)的狀態是位置、速度、板子傾角,輸入是傾角速率:

$$
x = \begin{bmatrix} p \\ v \\ \theta \end{bmatrix}, \qquad u = \omega
$$

連續時間的物理只有三條式子:

$$
\dot{p} = v, \qquad \dot{v} = k \theta, \qquad \dot{\theta} = u, \qquad k = \frac{5}{7} g
$$

離散化之後:

$$
x_{k+1} = A x_k + B u_k
$$

$$
A = \begin{bmatrix} 1 & \Delta t & \frac{1}{2} k \Delta t^2 \\ 0 & 1 & k \Delta t \\ 0 & 0 & 1 \end{bmatrix}, \qquad
B = \begin{bmatrix} \frac{1}{6} k \Delta t^3 \\ \frac{1}{2} k \Delta t^2 \\ \Delta t \end{bmatrix}
$$

> **我問的問題**:所以 $x_{k+1}$ 有把 $x_1, x_2, \dots$ 放進去,只是一個簡寫嗎?

**說明**:是簡寫,但要注意下標有兩種意思。

- 以前常見的寫法:下標是「第幾個狀態變數」,例如 $x_1 = p$、$x_2 = v$、$x_3 = \theta$。
- 這裡的寫法:下標是「第幾個時間步」。$x_k$ 是時刻 $k$ 的整個向量,$x_{k+1}$ 是下一個時刻的整個狀態。

把 $x_{k+1} = A x_k + B u_k$ 完全展開就是三條純量式子:

$$
\begin{aligned}
p_{k+1} &= p_k + \Delta t \cdot v_k + \tfrac{1}{2} k \Delta t^2 \cdot \theta_k + \tfrac{1}{6} k \Delta t^3 \cdot u_k \\
v_{k+1} &= v_k + k \Delta t \cdot \theta_k + \tfrac{1}{2} k \Delta t^2 \cdot u_k \\
\theta_{k+1} &= \theta_k + \Delta t \cdot u_k
\end{aligned}
$$

> **我問的問題**:這是 discrete time 的對吧,$\Delta t$ 是怎麼來的?

**說明**:$\Delta t$ 是控制器的取樣週期(0.02 秒,50 Hz)。電腦每隔 $\Delta t$ 才送一次指令,兩次之間指令固定(zero-order hold)。把連續方程式積分一個週期:

$$
\theta(t) = \theta_k + u_k t
$$

$$
v(t) = v_k + \int_0^t k \left( \theta_k + u_k \tau \right) d\tau = v_k + k \theta_k t + \tfrac{1}{2} k u_k t^2
$$

$$
p(t) = p_k + \int_0^t v(\tau) d\tau = p_k + v_k t + \tfrac{1}{2} k \theta_k t^2 + \tfrac{1}{6} k u_k t^3
$$

代入 $t = \Delta t$ 就得到 $A$ 和 $B$。這其實就是等加速度公式 $s = s_0 + v_0 t + \frac{1}{2} a t^2$ 多積一次。每多積分一次,$\Delta t$ 的次方加一,係數依序是 $1$、$\frac{1}{2}$、$\frac{1}{6}$,這就是「三重積分器」的由來。因為系統是純積分器,這個離散化是精確的。

### 0.3 Cost function

追蹤誤差:

$$
e_k = x_k - x_k^{\text{ref}} = \begin{bmatrix} p_k - p_k^{\text{ref}} \\ v_k - v_k^{\text{ref}} \\ \theta_k \end{bmatrix}
$$

權重:

$$
Q = \begin{bmatrix} 2500 & 0 & 0 \\ 0 & 100 & 0 \\ 0 & 0 & 0 \end{bmatrix}, \qquad R = 10, \qquad N = 20, \qquad \Delta t = 0.02 \text{ s}
$$

完整的 cost(最後一項只有開 terminal cost 時才有,這時它取代第 $N$ 步的 stage cost):

$$
J = \sum_{k=1}^{N} e_k^\top Q e_k + \sum_{k=0}^{N-1} u_k^\top R u_k \quad \left( + e_N^\top P_\infty e_N \right)
$$

所有版本都有的硬體限制:

$$
|\theta_k| \le \theta_{\max} = 0.08 \text{ rad}, \qquad |u_k| \le \omega_{\max} = 0.3 \text{ rad/s}
$$

> **我問的問題**:純量寫法怎麼跟 $x^\top P x + \sum (x^\top Q x + u^\top R u)$ 不一樣?

**說明**:是同一個式子,只是把矩陣乘開了。差別有三個,都只是寫法。

1. $Q$ 是對角矩陣,乘開就是各項平方和。傾角的權重是零,所以第三項消失:

$$
e_k^\top Q e_k = q_p \left( p_k - p_k^{\text{ref}} \right)^2 + q_v \left( v_k - v_k^{\text{ref}} \right)^2
$$

2. 課本是把狀態拉回原點(regulation),寫 $x^\top Q x$。走迷宮是追一條會動的路線(tracking),所以把 $x$ 換成誤差 $e$。
3. 狀態的求和從 $k = 1$ 開始,因為 $x_0$ 是已經量到的狀態,MPC 改變不了它。

### 0.4 各實驗怎麼開關

每個實驗各自獨立開關一個設計選項,不是一層一層疊上去。

| 實驗 | Terminal | Corridor | 其他 |
|---|---|---|---|
| exp1 | none / cost / set 三種都比 | hard | 拉回原點,不是迷宮 |
| exp2 | none | hard / soft 兩種都比 | 無 |
| exp3 | none | soft | 加 disturbance observer |
| exp8 | none 和 cost 都比 | hard / soft 都比 | 補 exp2 的缺口 |

---

## 1. exp1:Terminal ingredients

圖:[exp1_terminal.png](results/exp1_terminal.png)

### 1.1 問題

MPC 的 horizon 尾端要不要加 terminal cost 或 terminal set?加了之後,球會不會走到一半突然無解(失去 recursive feasibility)?

### 1.2 三種設計

$$
J = \sum_{k=0}^{N-1} \left( x_k^\top Q x_k + u_k^\top R u_k \right) + x_N^\top P_\infty x_N
$$

| 設計 | Terminal cost $V_f(x_N)$ | Terminal constraint |
|---|---|---|
| `none` | $0$ | 沒有 |
| `cost` | $x_N^\top P_\infty x_N$ | 沒有 |
| `set` | $x_N^\top P_\infty x_N$ | $x_N \in \mathcal{X}_f$ |

> **我問的問題**:terminal gradient 是什麼?現在有 terminal cost、set。

**說明**:是 terminal **ingredients**(材料),不是 gradient。它不是第三種東西,而是 terminal cost 和 terminal set 的合稱。

| | 放在哪裡 | 作用 |
|---|---|---|
| Terminal cost | cost function 多一項 | 效能:補上 horizon 之後看不到的代價,MPC 不會短視 |
| Terminal set | 多一條 constraint | 保證:recursive feasibility 和穩定性的證明靠它 |

### 1.3 $P_\infty$、$F_\infty$ 和 cost-to-go

> **我問的問題**:這是改在 cost function 加上 $x^\top P x$ 那個嗎?

**說明**:對。$P_\infty$ 是用同一組 $Q$、$R$ 解 DARE 得到的:

$$
P_\infty = A^\top P_\infty A - A^\top P_\infty B \left( R + B^\top P_\infty B \right)^{-1} B^\top P_\infty A + Q
$$

> **我問的問題**:$K$ 是 MPC 才有的東西嗎?不是 $F$ 嗎?

**說明**:它是 LQR 的 feedback gain,不是 MPC 的。課本(Borrelli)寫成 $F$,負號包在裡面;MATLAB 和 106 的程式寫成 $K$,負號放外面。兩者是同一個東西。

$$
u = F_\infty x, \qquad F_\infty = -\left( R + B^\top P_\infty B \right)^{-1} B^\top P_\infty A, \qquad F_\infty = -K
$$

連續時間的版本長得比較簡單,所以容易沒印象:

$$
K_{\text{continuous}} = R^{-1} B^\top P
$$

> **我問的問題**:「horizon 結束之後,假設改用 LQR 接手,剩下還要付多少 cost」是 MPC 的概念嗎?

**說明**:cost-to-go 是 dynamic programming 的概念,LQR 和 MPC 共用。LQR 最小化的是無限長的 cost,而且有 closed form:

$$
J_\infty^\star(x) = \sum_{k=0}^{\infty} \left( x_k^\top Q x_k + u_k^\top R u_k \right) = x^\top P_\infty x
$$

MPC 只能往前看 $N$ 步,所以把無限和切成兩段:前 $N$ 步自己最佳化,第 $N$ 步之後用 LQR 的答案 $x_N^\top P_\infty x_N$ 補上。

> **我問的問題**:所以沒有 constraint 就是 LQR,加上限制就是 MPC?

**說明**:基本上對。補兩個細節。

- 沒有 constraint 時,帶 terminal cost $P_\infty$ 的有限 horizon 問題,第一步的最佳解剛好就是 $u_0 = F_\infty x_0$,而且和 $N$ 無關,所以和 LQR 完全等價。
- MPC 的定義除了 constraint,還包含 receding horizon(每一步重新解,只執行第一個輸入)。constraint 沒被碰到時,MPC 的輸出仍然等於 LQR。

$$
\text{MPC} = \text{LQR} + \text{constraints} + \text{每一步重新解}
$$

> **我問的問題**:所以 horizon 訂前面 30 步,第 31 步就用 LQR?

**說明**:只發生在預測裡,實際上從來不會發生。每一個時刻解完只送出 $u_0$,其餘丟掉,下一刻重新解,horizon 整個往後移一步。所以「LQR 接手」的時刻永遠在 $N$ 步之後,永遠追不到。LQR 只是用來估價:告訴 MPC「你把球留在 $x_N$,後面的代價大概是多少」。

| 設計 | MPC 對「第 $N$ 步之後」的看法 |
|---|---|
| `none` | 之後不用錢,$x_N$ 停在哪都無所謂 |
| `cost` | 之後按 LQR 計價,但沒檢查 LQR 在那裡會不會違反限制 |
| `set` | 之後按 LQR 計價,而且 $x_N \in \mathcal{X}_f$ 保證 LQR 在那裡不會違反限制 |

> **我問的問題**:我們的 LQR 是用 DP 還是 batch approach?

**說明**:是 DP。Study 的 `lqr_gain` 呼叫 106 原本的 `dlqr`(`maze_control/lqr/lqr_law.py`),它從 $P = Q$ 開始重複下面兩行,直到 $P$ 不再變(變化量小於 $10^{-12}$):

$$
K = (R + B^\top P B)^{-1} B^\top P A
$$

$$
P \leftarrow Q + A^\top P A - A^\top P B K
$$

這就是課本 DP 解法的 Riccati recursion,從終點往回算。每迭代一次等於 horizon 多一步;迭代到不變,就是 horizon 無限長的解 $P_\infty$,對應的增益是 $F_\infty = -K$。

| | DP(Riccati recursion) | Batch approach |
|---|---|---|
| 做法 | 從最後一步往回,一步一步算 $P_k$ | 把 $N$ 步的狀態全部用 $x_0$ 和 $U = [u_0, \dots, u_{N-1}]$ 表示,一次解一個大的最小平方問題 |
| 得到什麼 | 每一步的回授增益 $F_k$,$u_k = F_k x_k$ | 整串輸入 $U^\star$,是 $x_0$ 的函數 |
| 能不能做無限 horizon | 可以,迭代到收斂 | 不行,$N$ 必須有限 |
| 能不能加限制式 | 不行 | 可以,加了就變成 QP |

兩種方法在這個專案裡各有位置。LQR 的部分用 DP:`lqr` baseline 的增益、terminal cost 的 $P_\infty$、tube MPC 的 $F_\infty$ 都來自上面的迭代。MPC 的部分是 batch 的想法:把整個 horizon 的輸入當成一個向量一次解出來,因為有限制式沒有閉式解,所以交給 QP solver。

### 1.4 Terminal set 和它的保證

$\mathcal{X}_f$ 是 LQR 閉迴路 $A + BF_\infty$ 之下的 maximal positively invariant set,同時滿足

$$
|p| \le 10 \text{ mm}, \qquad |v| \le 0.5 \text{ m/s}, \qquad |\theta| \le \theta_{\max}, \qquad |F_\infty x| \le \omega_{\max}
$$

性質是進去之後用 LQR 就永遠待在裡面:

$$
x \in \mathcal{X}_f \Longrightarrow (A + BF_\infty) x \in \mathcal{X}_f
$$

> **我問的問題**:「保證靠 terminal set」這件事,從前面的討論我沒看出來。

**說明**:理由是一個「往前移一步」的論證。假設時刻 $t$ 有一組可行解:

$$
u_0^\star, u_1^\star, \dots, u_{N-1}^\star \quad \Longrightarrow \quad x_N^\star \in \mathcal{X}_f
$$

送出 $u_0^\star$ 之後,在時刻 $t+1$ 可以直接造出一組可行解:舊計畫剩下的部分,尾端補一步 LQR。

$$
u_1^\star, u_2^\star, \dots, u_{N-1}^\star, F_\infty x_N^\star
$$

最後一步之所以可行,靠的就是 $\mathcal{X}_f$ 的性質。所以「這一步有解,下一步一定有解」,這就是 recursive feasibility。沒有 terminal set 時,$x_N^\star$ 可能是「貼著牆、速度還朝外」的狀態,論證在最後一步斷掉。

穩定性用同一組造出來的解證明最佳 cost 每一步都下降(這一步需要 terminal cost 是 $P_\infty$):

$$
J^\star(x_{t+1}) \le J^\star(x_t) - x_t^\top Q x_t
$$

### 1.5 實驗設定

- 把球拉回原點,全程不能離開 $\pm 10$ mm 的硬邊界。單軸、沒有擾動。
- 441 個起始狀態(位置 $\pm 10$ mm、速度 $\pm 150$ mm/s 的 $21 \times 21$ 格點),每個跑 20 秒。
- $N$ 取 3、5、10、20。

圖的讀法:每個小圖是一個 $N$,橫軸是起始位置,縱軸是起始速度。灰色叉是一開始就無解;灰色大方塊、藍色方塊、綠色小方塊分別是 `none`、`cost`、`set` 有收斂;黑圈是 `none` 全程有解但 20 秒內沒收斂。

> **我問的問題**:收斂是什麼意思?找不找得到解?

**說明**:「收斂」和「有沒有解」是兩件事。

| 名詞 | 意思 | CSV 欄位 |
|---|---|---|
| Feasible | 這一個時刻的 QP 解得出來 | `feasible0`(第 0 步) |
| Recursively feasible | 從頭到尾每一步都有解 | `stays_feasible` |
| Converged | 球真的到了原點並且停住 | `converged` |

收斂的判定是最後一秒內全程滿足:

$$
|p| < 1 \text{ mm}, \qquad |v| < 5 \text{ mm/s}, \qquad |\theta| < 2 \times 10^{-3} \text{ rad}
$$

### 1.6 結果

| $N$ | 設計 | 一開始有解 | 20 秒內收斂 | 全程有解 | 中途變無解 | 有解但慢 |
|---|---|---|---|---|---|---|
| 3 | none | 75.5 % | 0.2 % | 0.2 % | 332 | 0 |
| 3 | cost | 75.5 % | 33.3 % | 33.3 % | 186 | 0 |
| 3 | set | 33.3 % | 33.3 % | 33.3 % | 0 | 0 |
| 5 | none | 61.5 % | 0.2 % | 0.2 % | 270 | 0 |
| 5 | cost | 61.5 % | 35.6 % | 35.6 % | 114 | 0 |
| 5 | set | 34.2 % | 34.2 % | 34.2 % | 0 | 0 |
| 10 | none | 39.2 % | 2.5 % | 19.3 % | 88 | 74 |
| 10 | cost | 39.2 % | 37.0 % | 37.0 % | 10 | 0 |
| 10 | set | 36.5 % | 36.5 % | 36.5 % | 0 | 0 |
| 20 | 三種相同 | 37.0 % | 37.0 % | 37.0 % | 0 | 0 |

### 1.7 結論

- `set` 有保證:只要一開始有解,就全程有解而且收斂,每個 $N$ 都是 0 個中途失敗。
- `cost` 收斂的起點數和 `set` 差不多,但沒有保證($N = 3$ 有 186 個起點中途變無解)。
- `none` 在短 horizon 幾乎全滅。
- $N = 20$ 時三種完全一樣。

$$
\text{短 horizon:} \quad \texttt{none} \ll \texttt{cost} \approx \texttt{set}
\qquad \qquad
\text{長 horizon:} \quad \texttt{none} = \texttt{cost} = \texttt{set}
$$

> **我問的問題**:為什麼要分三種?`none` 不就是原本 106 的?`set` 不是一定比 `cost` 好?`none` 提供什麼價值?

**說明**:

- `none` 不是 106 原本的。106 原版是 `terminal_cost: lqr`,屬於 `cost` 這一種。`none` 是對照組,沒有人實際這樣用;它的價值是當基準線,才說得出「terminal ingredients 幫了多少」。
- `none` 讓我們看到:(a) 短 horizon 不加會出事;(b) 光是加 terminal cost 就把大部分救回來(0.2 % 到 33.3 %),效能上的好處幾乎都來自 $P_\infty$;(c) horizon 夠長時連什麼都不加也一樣好。
- `set` 不是一定比 `cost` 好。它用「縮小可解範圍」(33.3 % 對 75.5 %)換「保證」,實際收斂的起點數沒有比較多。另外 $\mathcal{X}_f$ 要離線算、只針對固定目標、模型有誤差時保證就不成立。

> **我問的問題**:我把 horizon 調高就都一樣了,那還需要 terminal ingredients 嗎?

**說明**:實務上的答案是 terminal cost 留著,terminal set 通常可以不用(106 原版就是這樣)。但把 horizon 調高不是免費的:

- 計算時間隨 $N$ 增加。控制器 60 Hz,每一步只有約 12 ms 的預算。Terminal cost 讓比較短的 $N$ 也有長 horizon 的效果,而且幾乎不花計算量。
- 「多長才夠」事先不知道。$N = 20$ 夠用是跑完才知道的;terminal set 的保證則對任何 $N$ 都成立。

> **我問的問題**:在迷宮裡 terminal ingredients 代表什麼?是加了到達終點的條件還是限制?

**說明**:"terminal" 指的是預測 horizon 的尾端,不是迷宮的終點。$x_N$ 是「預測裡 0.4 秒之後球在哪裡」,它的目標是 reference 路線上 0.4 秒之後的那個點,而且每一步都跟著往前移。

| | 在迷宮裡的意義 | 有沒有用在迷宮實驗 |
|---|---|---|
| Terminal cost | horizon 尾端要貼近 reference(軟性) | 有 |
| Terminal set | horizon 尾端必須在「LQR 可安全接手」的區域(硬性) | 沒有,只在 exp1 |
| 到達迷宮終點 | 由 reference 路線決定,和 terminal ingredients 無關 | 不適用 |

迷宮上不用 terminal set,是因為 $\mathcal{X}_f$ 是針對固定目標、固定邊界算的,而迷宮的目標和 corridor 一直在變。

### 1.8 限制

- 單軸、沒有擾動、沒有牆的理想情況。
- 「20 秒內收斂」不等於 region of attraction。
- 關於 terminal set 的結論沒有在迷宮路線上驗證。
- 對實際系統的含意:106 原版 horizon 0.5 秒、study 版 0.4 秒,都落在「terminal ingredients 不影響結果」的範圍,所以現有設計(只有 cost)是合理的。

---

## 2. exp2:Soft vs. hard corridor

圖:[exp2_soft_hard.png](results/exp2_soft_hard.png)

### 2.1 問題

迷宮的 corridor 要寫成 hard constraint 還是 soft constraint?如果用 soft,penalty $\rho$ 要多大才會跟 hard 一樣嚴格?

> **我問的問題**:exp2 是在原本的基礎上加上去的嗎?是從有 terminal cost 的基礎上加的?

**說明**:不是。exp2 的 MPC 是 `terminal='none'`,terminal cost 和 terminal set 都沒有。「terminal cost 加 hard / soft」這個組合後來另外補做了,見 2.8(exp8)。

### 2.2 Hard 版本

$$
\begin{aligned}
\min_{u_0, \dots, u_{N-1}} \quad & \sum_{k=1}^{N} e_k^\top Q e_k + \sum_{k=0}^{N-1} u_k^\top R u_k \\
\text{s.t.} \quad & x_{k+1} = A x_k + B u_k \\
& |\theta_k| \le \theta_{\max}, \quad |u_k| \le \omega_{\max} \\
& \underline{p}_k \le p_k \le \overline{p}_k
\end{aligned}
$$

最後一行是 corridor:$\underline{p}_k$ 和 $\overline{p}_k$ 是第 $k$ 步時通道的兩側邊界。

### 2.3 Soft 版本

只改兩個地方(紅色):corridor 多了 slack $\epsilon_k$,cost 多了一項罰金。傾角和傾角速率是硬體極限,維持 hard。

$$
\begin{aligned}
\min_{u, \epsilon} \quad & \sum_{k=1}^{N} e_k^\top Q e_k + \sum_{k=0}^{N-1} u_k^\top R u_k + {\color{red} \rho \sum_{k=1}^{N} \epsilon_k} \\
\text{s.t.} \quad & x_{k+1} = A x_k + B u_k \\
& |\theta_k| \le \theta_{\max}, \quad |u_k| \le \omega_{\max} \\
& \underline{p}_k - {\color{red} \epsilon_k} \le p_k \le \overline{p}_k + {\color{red} \epsilon_k}, \qquad {\color{red} \epsilon_k \ge 0}
\end{aligned}
$$

### 2.4 $\lambda$、$\rho$ 和 exact penalty

> **我問的問題**:上面加了一個 cost 我理解,怎麼沒頭沒尾多了 $\lambda$?所以 cost 是我們自己設計,$\lambda$ 是算出來的?

**說明**:對。$\lambda$ 不是加進問題裡的東西,hard 問題本身沒有改變。它是解那個問題時自然出現的副產品(Lagrange multiplier),QP solver 解完會連同 $u^\star$ 一起回傳。

| | 誰決定的 | 出現在哪裡 |
|---|---|---|
| $Q$、$R$、$N$、$\rho$、限制範圍 | 我們設計(問題的輸入) | 問題裡 |
| $u^\star$、$x^\star$、$\epsilon^\star$、$\lambda^\star$ | solver 算出來(問題的輸出) | 解答裡 |

$\lambda$ 取決於設計和當下的狀態,所以改了 $Q$、$R$、$N$ 或 terminal cost,門檻就要重新量:

$$
\lambda^\star = \lambda^\star(Q, R, N, \text{限制}, x_0)
$$

> **我問的問題**:$\lambda_{\max}$ 那個值可以幹嘛?怎麼算出來的?$\rho / \lambda_{\max}$ 又是什麼?

**說明**:

- $\lambda$ 是一條 constraint 的「價值」:把這條限制放寬一點點,最佳 cost 可以降低多少。也就是違反它的**好處**。
- $\rho$ 是違反 constraint 的**罰金**。
- $\rho / \lambda_{\max}$ 就是「罰金是好處的幾倍」,用它當橫軸,門檻一定落在 1。

| 情況 | 意思 | MPC 的決定 |
|---|---|---|
| $\rho < \lambda$ | 罰金比好處便宜 | 會故意超出一點,$\epsilon > 0$ |
| $\rho > \lambda$ | 罰金比好處貴 | 完全不超出,$\epsilon = 0$ |

Exact penalty 定理(penalty 用一次方):

$$
\rho > \lambda_{\max} = \max_k \lambda_k \quad \Longrightarrow \quad \epsilon_k^\star = 0, \quad \text{soft 的解} = \text{hard 的解}
$$

它回答的是 tuning 問題「$\rho$ 要設多大」:太小則 soft constraint 形同虛設;超過門檻就夠了,再大沒有好處,反而讓 QP 數值條件變差。

### 2.5 可以手算的例子

想去 $x = 2$,但有一道牆在 $x \le 1$:

$$
\min_x (x - 2)^2 \quad \text{s.t.} \quad x \le 1
$$

Lagrangian 是把限制搬進目標函數,乘上未知的價格 $\lambda$:

$$
\mathcal{L}(x, \lambda) = (x - 2)^2 + \lambda (x - 1)
$$

> **我問的問題**:$x$ 為什麼等於 1?

**說明**:$x = 1$ 不是微分算出來的,是從「限制有沒有擋到我」判斷出來的。不管限制時最佳解在 $x = 2$,但被牆擋住;在允許的範圍裡越靠近 2 越好,所以貼在牆上。正式寫法是 KKT 條件的 complementary slackness:

$$
\lambda (x - 1) = 0, \qquad \lambda \ge 0
$$

| 情況 | 條件 | 檢查 |
|---|---|---|
| 限制沒作用 | $\lambda = 0$ | $2(x-2) = 0$ 得 $x = 2$,違反 $x \le 1$,不成立 |
| 限制有作用 | $x = 1$ | $2(1-2) + \lambda = 0$ 得 $\lambda = 2 \ge 0$,成立 |

所以

$$
x^\star = 1, \qquad \lambda^\star = 2
$$

$\lambda^\star = 2$ 可以想成牆擋住我的力道:cost 在 $x = 1$ 的斜率是 $-2$。

Soft 版本:

$$
\min_{x, \epsilon \ge 0} (x - 2)^2 + \rho \epsilon \quad \text{s.t.} \quad x \le 1 + \epsilon
$$

| $\rho$ | $\rho / \lambda$ | 解 $x^\star$ | 超出量 $\epsilon$ |
|---|---|---|---|
| 0.2 | 0.1 | 1.9 | 0.9 |
| 1 | 0.5 | 1.5 | 0.5 |
| 1.8 | 0.9 | 1.1 | 0.1 |
| 2.2 | 1.1 | 1 | 0 |
| 20 | 10 | 1 | 0 |

(超出時的解是 $x^\star = 2 - \rho / 2$。)

Lagrangian 和 soft 的 cost 長得幾乎一樣,都是「原本的 cost 加上價格乘以超出量」。差別只在價格是誰定的:$\lambda^\star$ 是剛好能讓解停在牆上的正確價格,$\rho$ 是我隨手定的價格。

對應到 MPC:球離邊界很遠的時刻 $\lambda_k = 0$,貼著邊界的時刻 $\lambda_k > 0$。所以要挑 corridor constraint 正在作用的狀態來量。

### 2.6 Part A:門檻在哪裡(左圖)

從 hard MPC 走 M3 的閉迴路挑出 13 個 corridor 正在作用的狀態,量到

$$
\lambda_{\max} = 1844
$$

| $\rho / \lambda_{\max}$ | 0.1 | 0.3 | 0.6 | 0.9 | 1.1 | 2.0 | 10 |
|---|---|---|---|---|---|---|---|
| 最大 slack [mm] | 0.27 | 0.11 | 0.026 | 0.003 | $3 \times 10^{-14}$ | $3 \times 10^{-14}$ | 約 0 |

一過 1 倍,slack 從 3 微米直接掉到機器精度的零,和定理一致。

### 2.7 Part B:實際走迷宮(右圖)

擾動是 gain 誤差 $\pm 10$ % 加量測雜訊,每種 10 次取平均。所有 run 都有到終點。`soft_2` 是 $\rho = 2 \lambda_{\max}$,`soft_0.1` 是 $\rho = 0.1 \lambda_{\max}$。

| 迷宮 | 設定 | 碰牆次數 | 最大超出 [mm] | 無解步數 |
|---|---|---|---|---|
| M1 | 三種都一樣 | 0 | 0 | 0 |
| M2 | hard | 0.1 | 0.015 | 2.4 |
| M2 | soft_2 | 0 | 0.008 | 0 |
| M2 | soft_0.1 | 0.4 | 0.051 | 0 |
| M3 | hard | 1.5 | 0.28 | 37.7 |
| M3 | soft_2 | 0.8 | 0.10 | 0 |
| M3 | soft_0.1 | 2.7 | 0.30 | 0 |

結論:

- Exact penalty 成立。
- Hard 沒有比較安全:M3 上無解 37.7 步,碰牆(1.5)反而比 `soft_2`(0.8)多。
- $\rho$ 太小會變鬆:`soft_0.1` 碰牆最多。
- Soft 加上夠大的 $\rho$ 是最好的選擇,這也是 106 原版的做法。

> **我問的問題**:這樣有什麼好處?跟 exp1、跟沒加的時候比。

**說明**:exp1 和 exp2 處理的是同一個麻煩(QP 無解),但辦法不同。

| | exp1:加 terminal set | exp2:把 corridor 改成 soft |
|---|---|---|
| 做法 | 多一條限制,規定 horizon 尾端在安全區域 | 允許超出通道,但要付罰金 |
| 思路 | 預防:不讓球進入會無解的狀態 | 容錯:進入了也照樣算得出來 |
| 對 MPC 自己短視 | 可以,有數學保證 | 不會無解,但不保證不越線 |
| 對擾動 | 不行,保證只在模型正確時成立 | 可以,任何狀態都有解 |
| 代價 | 可解範圍變小;迷宮上難套用 | 球有可能真的越線 |

$\rho > \lambda_{\max}$ 保證 soft 是只有好處的替換:hard 有解時兩者相同;hard 無解時 soft 仍有解並盡量少越線。兩個實驗合起來(terminal cost 加 soft corridor)剛好就是 106 原版的設計。

### 2.8 補做的 exp8:加上 terminal cost 再比一次

圖:[exp8_corridor_terminal.png](results/exp8_corridor_terminal.png)

exp2 沒有開 terminal cost,所以另外補了這個組合。M3 的結果:

| 設定 | Terminal | 無解步數(無擾動) | 無解步數(有擾動) | 碰牆(有擾動) | 到終點時間(無擾動)[s] |
|---|---|---|---|---|---|
| hard | none | 22 | 37.7 | 1.5 | 16.24 |
| hard | cost | 54 | 36.0 | 0.1 | 16.52 |
| soft_2 | none | 0 | 0 | 0.8 | 16.26 |
| soft_2 | cost | 0 | 0 | 0 | 17.64 |
| soft_0.1 | none | 0 | 0 | 2.7 | 16.14 |
| soft_0.1 | cost | 0 | 0 | 0.2 | 16.44 |

- Hard 加了 terminal cost 還是會無解,無擾動時反而更多(54 對 22)。exp2 的結論不受影響。
- Terminal cost 讓碰牆變少,代價是變慢(M3 上慢 0.28 到 1.38 秒)。
- $\lambda_{\max}$ 隨 cost 改變:沒有 terminal cost 是 1844,有的時候是 15711(8.5 倍)。

三個迷宮完整的表、和 exp6 看似相反的那一點,都在第 8 節。

### 2.9 限制

- 1844 只是那 13 個狀態的門檻(全部來自 M3),不是通用值。
- Hard 為什麼無解沒有分離出來:terminal set 沒在迷宮上跑過,時間索引的 corridor 方框和 0.4 秒的 horizon 也沒有單獨測。
- exp3 到 exp6 的 soft MPC 用 $\rho = 1000$,大約 $0.54 \lambda_{\max}$,沒有達到 exact penalty 的門檻。
- M1 三種完全一樣,L1 路線太簡單分不出差別。
- exp8 沒有經過獨立 review。

---

## 3. exp3:Offset-free MPC

圖:[exp3_offset_free.png](results/exp3_offset_free.png)

### 3.1 問題

板子如果沒有校正到完全水平(有固定的 bias),球會不會停在偏離目標的地方?Offset-free MPC 能不能把這個誤差消掉?

### 3.2 問題出在哪

MPC 的模型以為加速度是 $k\theta$,但板子多歪了一個角度 $b$:

$$
\ddot{p} = k \sin(\theta + b) \approx k \theta + \underbrace{k b}_{d}
$$

多出來的 $d$ 是一個固定的加速度。普通的 MPC 不知道它存在,球最後停在追蹤誤差的拉力和 $d$ 的推力平衡的位置,留下固定的誤差(steady-state error)。

### 3.3 做法

**第一步:把 $d$ 當成未知的狀態,用 observer 估出來。**

原本的模型裡沒有 $d$,所以先擴充模型。$d$ 對球的影響(固定加速度作用一個時間步)是

$$
B_d = \begin{bmatrix} \frac{1}{2} \Delta t^2 \\ \Delta t \\ 0 \end{bmatrix}, \qquad x_{k+1} = A x_k + B u_k + B_d d_k
$$

並假設 $d$ 不變:

$$
d_{k+1} = d_k
$$

四條純量式子(紅色是新增的):

$$
\begin{aligned}
p_{k+1} &= p_k + \Delta t \cdot v_k + \tfrac{1}{2} k \Delta t^2 \cdot \theta_k + \tfrac{1}{6} k \Delta t^3 \cdot u_k + {\color{red} \tfrac{1}{2} \Delta t^2 \cdot d_k} \\
v_{k+1} &= v_k + k \Delta t \cdot \theta_k + \tfrac{1}{2} k \Delta t^2 \cdot u_k + {\color{red} \Delta t \cdot d_k} \\
\theta_{k+1} &= \theta_k + \Delta t \cdot u_k \\
{\color{red} d_{k+1}} &= {\color{red} d_k}
\end{aligned}
$$

收成區塊矩陣:

$$
\begin{bmatrix} x_{k+1} \\ d_{k+1} \end{bmatrix} = \begin{bmatrix} A & B_d \\ 0 & 1 \end{bmatrix} \begin{bmatrix} x_k \\ d_k \end{bmatrix} + \begin{bmatrix} B \\ 0 \end{bmatrix} u_k
$$

同一件事有三種寫法:四條純量方程式、一個 $4 \times 4$ 的矩陣式、區塊矩陣。

量測只看得到前三個:

$$
y_k = C x^{a}_k, \qquad C = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0 \end{bmatrix}
$$

> **我問的問題**:這是一個 observer,跟我們的 model 無關?為什麼跟 Kalman filter 有關?

**說明**:observer 跟 model 關係很大,它的內部就是一份 model 的複本。做法是「拿模型去預測,再跟實際比」:如果球每次都比預測的多往右滑一點,就表示有一個沒算到的向右推力,$\hat{d}$ 要往上調。

預測:

$$
\hat{x}^{a}_{k|k-1} = A_a \hat{x}^{a}_{k-1} + B_a u_{k-1}
$$

修正:

$$
\hat{x}^{a}_{k} = \hat{x}^{a}_{k|k-1} + L \left( y_k - C \hat{x}^{a}_{k|k-1} \right)
$$

Kalman filter 只回答一個問題:$L$ 要設多大。$L$ 太大會跟著量測雜訊亂跳,太小則收斂很慢;Kalman filter 在「模型有多不準」和「量測有多吵」之間算出最佳的 $L$,方法是解 Riccati equation。它和 LQR 是成對的:

| | 要算的 gain | 解的方程式 | 權重 |
|---|---|---|---|
| LQR | $F_\infty$(控制 gain) | Riccati | $Q$、$R$ |
| Kalman filter | $L$(估計 gain) | Riccati(對偶形式) | process / measurement noise 的大小 |

程式裡直接拿算 LQR 的函式 `dlqr`,把矩陣轉置後丟進去得到 $L$,離線算一次就固定(steady-state 版本)。

$$
\text{observer} = \text{結構(預測 + 修正)}, \qquad \text{Kalman filter} = \text{選 } L \text{ 的方法}
$$

**第二步:把 $\hat{d}$ 放進 MPC 的預測模型。**

$$
x_{k+1} = A x_k + B u_k + B_d \hat{d}
$$

MPC 知道有一個固定的推力,就會讓板子反向多傾一點去抵銷。穩態傾角是

$$
\theta_{ss} = -\frac{\hat{d}}{k}
$$

每一個時間步的流程:量測,observer 更新得到 $\hat{d}$,MPC 用含 $\hat{d}$ 的模型解 QP,送出第一個輸入。

### 3.4 實驗設定

把球從 $-30$ mm 拉到原點並停住 8 秒。`nominal` 是 exp2 的 soft MPC(不知道有 bias),`offset_free` 是同一個 MPC 加上 observer。Bias 取 0、0.005、0.01、0.02 rad,另一組再加滾動摩擦。

圖的讀法:五個小圖是五種 bias,橫軸時間,縱軸球的位置,虛線是目標。橘線 `nominal`,藍線 `offset_free`。

### 3.5 結果

| Bias $b$ [rad] | `nominal` 穩態誤差 [mm] | `offset_free` 穩態誤差 [mm] | 估到的 $\hat{d}$ [m/s²] | 真實的 $d$ [m/s²] |
|---|---|---|---|---|
| 0 | 0 | 0 | 0 | 0 |
| 0.005 | 3.84 | $10^{-6}$ | 0.03504 | 0.03504 |
| 0.01 | 7.67 | $10^{-6}$ | 0.07007 | 0.07007 |
| 0.02 | 15.35 | $10^{-6}$ | 0.14014 | 0.14013 |
| 0.01 加摩擦 | 7.67 | $10^{-7}$ | 0.07007 | 0.07007 |

迷宮 M2 加 $b = 0.01$ rad 跑一次:

| | 到終點時間 [s] | 碰牆次數 | 最大超出 [mm] |
|---|---|---|---|
| `nominal` | 11.00 | 6 | 1.26 |
| `offset_free` | 10.64 | 0 | 0 |

### 3.6 結論

- 普通 MPC 有固定誤差,而且和 bias 成正比(每 0.005 rad 偏 3.84 mm)。
- Offset-free MPC 把誤差消到數值上的零,$\hat{d}$ 和真實值有四位有效數字相同。
- 在迷宮上也有效:碰牆從 6 次降到 0 次。

### 3.7 限制

- 沒有量測雜訊,observer 的參數沒有針對雜訊調過。實機上相機有雜訊,效果不會這麼漂亮。
- Bias 是固定常數,剛好符合 observer 的假設;會變的擾動沒有測過。
- MPC 沒有開 terminal cost。
- 迷宮只跑了一次,不是多個 seed 的平均。
- 106 原版用積分項(`k_int`)處理同一個問題;exp3 沒有直接比 observer 和積分哪個好。

---

## 4. exp4:Tube MPC

圖:[exp4_tube.png](results/exp4_tube.png)

### 4.1 問題

MPC 用的模型係數是 $k = \frac{5}{7} g$。如果實際的球是 $k' = (1 + \delta) k$,預測就會有誤差。問題是:在 $\delta$ 有上限 $\delta_{\max}$ 的前提下,能不能**保證**球不碰牆,以及這個保證要付出多少代價。

### 4.2 把模型誤差寫成擾動

實際的系統用的是 $A'$、$B'$(把 $k$ 換成 $k'$):

$$
x_{k+1} = A' x_k + B' u_k
$$

改寫成「MPC 的模型,加上一個誤差項」:

$$
x_{k+1} = A x_k + B u_k + w_k, \qquad w_k = (A' - A) x_k + (B' - B) u_k
$$

$A$ 和 $B$ 裡只有含 $k$ 的元素會變,所以

$$
w_k = \delta k \left( \theta_k \begin{bmatrix} \frac{1}{2} \Delta t^2 \\ \Delta t \\ 0 \end{bmatrix} + u_k \begin{bmatrix} \frac{1}{6} \Delta t^3 \\ \frac{1}{2} \Delta t^2 \\ 0 \end{bmatrix} \right)
$$

傾角和輸入都有上限,所以 $w_k$ 的每個分量也有上限 $\bar{w}$:

$$
\bar{w} = \delta_{\max} k \left( \theta_{\max} \begin{bmatrix} \frac{1}{2} \Delta t^2 \\ \Delta t \\ 0 \end{bmatrix} + \omega_{\max} \begin{bmatrix} \frac{1}{6} \Delta t^3 \\ \frac{1}{2} \Delta t^2 \\ 0 \end{bmatrix} \right)
$$

### 4.3 理想的球(nominal system)

控制器內部另外維護一顆「理想的球」$z$。它完全照模型走,沒有誤差項。$v_k$ 是 MPC 替它規劃的輸入:

$$
z_{k+1} = A z_k + B v_k
$$

### 4.4 控制律:MPC 的輸入加上 LQR 修正

實際送給板子的輸入是

$$
u_k = v_k + F_\infty (x_k - z_k)
$$

第一項是 MPC 的計畫,第二項是 LQR 把實際的球拉向理想的球。$F_\infty$ 就是 1.3 節的 LQR 增益。

### 4.5 誤差的方程式(完整推導)

定義誤差:

$$
e_k = x_k - z_k
$$

把 4.2 和 4.3 的兩條式子相減:

$$
e_{k+1} = x_{k+1} - z_{k+1} = \left( A x_k + B u_k + w_k \right) - \left( A z_k + B v_k \right)
$$

把 4.4 的控制律代入 $u_k$:

$$
e_{k+1} = A x_k + B v_k + B F_\infty (x_k - z_k) + w_k - A z_k - B v_k
$$

$B v_k$ 消掉,剩下的整理成 $e_k$:

$$
e_{k+1} = A (x_k - z_k) + B F_\infty (x_k - z_k) + w_k = (A + B F_\infty) e_k + w_k
$$

重點:**誤差的動態和 MPC 的計畫 $v_k$ 無關**,只和 LQR 閉迴路矩陣 $A + BF_\infty$ 及擾動 $w_k$ 有關。

### 4.6 誤差的上限(tube 的大小)

從 $e_0 = 0$ 開始把上式一路展開:

$$
e_k = \sum_{j=0}^{k-1} (A + B F_\infty)^j w_{k-1-j}
$$

每個 $w$ 都不超過 $\bar{w}$,所以誤差的每個分量不超過

$$
m = \begin{bmatrix} m_p \\ m_v \\ m_\theta \end{bmatrix} = \sum_{j=0}^{\infty} \left| (A + B F_\infty)^j \right| \bar{w}
$$

(絕對值是對矩陣的每個元素取。)因為 $A + BF_\infty$ 是穩定的,它的次方越來越小,這個無窮和會收斂成有限的值。LQR 修正量本身也有上限:

$$
m_\omega = \sum_{j=0}^{\infty} \left| F_\infty (A + B F_\infty)^j \right| \bar{w}
$$

$m_p$ 就是 tube 在位置方向的半徑:實際的球永遠在理想的球周圍 $m_p$ 之內。

### 4.7 縮窄限制後的 MPC

MPC 只替理想的球規劃,而且所有限制都縮掉對應的 margin:

$$
\begin{aligned}
\min_{v_0, \dots, v_{N-1}} \quad & \sum_{k=1}^{N} (z_k - x_k^{\text{ref}})^\top Q (z_k - x_k^{\text{ref}}) + \sum_{k=0}^{N-1} v_k^\top R v_k \\
\text{s.t.} \quad & z_{k+1} = A z_k + B v_k \\
& \underline{p}_k + m_p \le z_k^{p} \le \overline{p}_k - m_p \\
& |z_k^{\theta}| \le \theta_{\max} - m_\theta \\
& |v_k| \le \omega_{\max} - m_\omega
\end{aligned}
$$

### 4.8 為什麼這樣就有保證

實際的球是 $x_k = z_k + e_k$。位置方向:

$$
z_k^{p} \le \overline{p}_k - m_p \quad \text{且} \quad e_k^{p} \le m_p \quad \Longrightarrow \quad p_k = z_k^{p} + e_k^{p} \le \overline{p}_k
$$

下界、傾角、輸入同理。所以只要縮窄後的 QP 每一步都有解,實際的球就不會超出原本的限制。**這個保證有一個前提:縮窄後的 QP 必須一直有解。** 後面的結果就卡在這個前提上。

### 4.9 代價:margin 有多大

用 4.6 的公式算出來的 $m_p$,以及通道半寬扣掉之後剩多少:

| $\delta_{\max}$ | $m_p$ [mm] | M1(半寬 10 mm) | M2(半寬 6 mm) | M3(半寬 4 mm) |
|---|---|---|---|---|
| 0.05 | 2.99 | 剩 7.01 | 剩 3.01 | 剩 1.01 |
| 0.10 | 5.98 | 剩 4.02 | 剩 0.02 | 放不下 |
| 0.20 | 11.96 | 放不下 | 放不下 | 放不下 |

$m_p$ 和 $\delta_{\max}$ 成正比:每 5 % 的模型誤差吃掉 3 mm。「放不下」表示 margin 大於半寬,這個設計直接拒絕,不跑。

### 4.10 實驗設計

四個控制器是兩個開關的組合:

| | Corridor 是 hard | Corridor 是 soft |
|---|---|---|
| 沒有縮窄(普通 MPC) | `hard` | `soft` |
| 有縮窄,加 LQR 修正(tube) | `tube` | `tube_soft` |

只有 `tube`(hard 加縮窄)符合 4.8 的理論保證。`tube_soft` 允許理想的球越過縮窄後的邊界,所以沒有保證,加進來是為了看它實務上的表現。

測試條件:

- 迷宮:M1、M2、M3。
- $\delta_{\max}$:0.05、0.10、0.20。
- 每個組合在三個 plant 上跑:$k$ 乘上 $1 - \delta_{\max}$、$1$、$1 + \delta_{\max}$。沒有雜訊,沒有 bias。
- 下面的表都取三個 plant 中**最差**的值。

表裡的兩個特殊標記:

- **拒絕**:margin 放不下,沒有跑。
- **失敗**:有跑,但球沒到終點或離開了路線。

### 4.11 結果

三張表的版面相同:每一列是一個(迷宮、$\delta_{\max}$),每一欄是一個控制器。

碰牆次數:

| 迷宮 | $\delta_{\max}$ | `hard` | `soft` | `tube` | `tube_soft` |
|---|---|---|---|---|---|
| M1 | 0.05 | 0 | 0 | 0 | 0 |
| M1 | 0.10 | 0 | 0 | 失敗 | 0 |
| M1 | 0.20 | 0 | 0 | 拒絕 | 拒絕 |
| M2 | 0.05 | 0 | 0 | 0 | 0 |
| M2 | 0.10 | 0 | 3 | 失敗 | 0 |
| M2 | 0.20 | 7 | 7 | 拒絕 | 拒絕 |
| M3 | 0.05 | 0 | 0 | 失敗 | 0 |
| M3 | 0.10 | 2 | 6 | 拒絕 | 拒絕 |
| M3 | 0.20 | 12 | 12 | 拒絕 | 拒絕 |

QP 無解的步數:

| 迷宮 | $\delta_{\max}$ | `hard` | `soft` | `tube` | `tube_soft` |
|---|---|---|---|---|---|
| M1 | 0.05 | 0 | 0 | 0 | 0 |
| M1 | 0.10 | 0 | 0 | 失敗(1209) | 0 |
| M1 | 0.20 | 0 | 0 | 拒絕 | 拒絕 |
| M2 | 0.05 | 0 | 0 | 24 | 0 |
| M2 | 0.10 | 4 | 0 | 失敗(1922) | 0 |
| M2 | 0.20 | 65 | 0 | 拒絕 | 拒絕 |
| M3 | 0.05 | 27 | 0 | 失敗(2413) | 0 |
| M3 | 0.10 | 36 | 0 | 拒絕 | 拒絕 |
| M3 | 0.20 | 144 | 0 | 拒絕 | 拒絕 |

到終點時間 [s]:

| 迷宮 | $\delta_{\max}$ | `hard` | `soft` | `tube` | `tube_soft` |
|---|---|---|---|---|---|
| M1 | 0.05 | 7.50 | 7.50 | 7.50 | 7.50 |
| M1 | 0.10 | 7.60 | 7.60 | 失敗 | 7.62 |
| M1 | 0.20 | 7.80 | 7.80 | 拒絕 | 拒絕 |
| M2 | 0.05 | 10.78 | 10.78 | 10.86 | 10.84 |
| M2 | 0.10 | 10.90 | 10.88 | 失敗 | 11.40 |
| M2 | 0.20 | 11.26 | 11.22 | 拒絕 | 拒絕 |
| M3 | 0.05 | 16.40 | 16.26 | 失敗 | 17.10 |
| M3 | 0.10 | 17.08 | 16.50 | 拒絕 | 拒絕 |
| M3 | 0.20 | 17.30 | 16.96 | 拒絕 | 拒絕 |

### 4.12 結論

每一條都對應到上面的表。

1. **`tube` 欄:帶保證的版本只在一格是乾淨的成功**(M1、0.05)。M2、0.05 有到終點且 0 碰牆,但有 24 步無解,保證在那些步不成立。其餘三格失敗,四格被拒絕。
2. **原因在「QP 無解的步數」那張表:hard corridor 本來就會無解。** `hard` 欄在 M3 上連 5 % 都有 27 步無解。4.8 的保證預設 QP 一直有解,縮窄通道只會讓這個前提更難滿足。這和 exp2、exp8 看到的是同一個現象。
3. **`tube_soft` 欄:能跑的五格全部 0 碰牆、0 無解**,代價是慢 0 到 0.84 秒。但它沒有理論保證。
4. **`tube_soft` 實際比 `soft` 好的只有一格**(M2、0.10:碰牆 3 對 0)。其餘能跑的四格,`soft` 本來就是 0 碰牆。
5. **最需要 tube 的地方它進不去。** `soft` 碰牆最多的是 $\delta_{\max} = 0.20$ 的三列(最多 12 次),而那三列 tube 全部被拒絕。

一句話:tube MPC 的保證是用通道寬度換來的(每 5 % 誤差 3 mm),而這些迷宮的通道不夠寬,付不起這個代價。

### 4.13 限制

- Margin 用最壞情況算(傾角和速率同時在極限),偏保守。用更貼近實際的誤差上限會小一些,這沒有測。
- 「失敗是 hard corridor 造成的,不是 tube 機制造成的」這個判斷來自 review 時的檢查(同樣縮窄的普通 hard MPC 在相同的步數失敗),沒有記錄在 CSV 裡。
- 只測了係數 $k$ 的誤差,沒有雜訊或 bias。
- MPC 沒有 terminal cost 也沒有 terminal set。

---

## 5. exp5:Tuning

圖:[exp5_tuning.png](results/exp5_tuning.png)

### 5.1 問題

前面的實驗都用同一組預設值:$N = 20$、$\Delta t = 0.02$ s、$q_{pos} = 2500$、$r = 10$。exp5 問的是:這三個旋鈕各自動一下,成功率、到終點時間、QP 求解時間會怎麼變。求解時間必須小於 $\Delta t$,否則控制器來不及在下一個 sample 前算完。

### 5.2 三個旋鈕各自在 QP 的哪裡

這次的 MPC 是 soft corridor 加 terminal cost:

$$
\begin{aligned}
\min \quad & \sum_{k=1}^{N-1} \left[ q_{pos} (p_k - p_k^{\text{ref}})^2 + q_{vel} (v_k - v_k^{\text{ref}})^2 \right] + e_N^\top P_\infty e_N + \sum_{k=0}^{N-1} r u_k^2 + \rho \sum_{k=1}^{N} S_k \\
\text{s.t.} \quad & x_{k+1} = A x_k + B u_k \\
& \underline{p}_k - S_k \le p_k \le \overline{p}_k + S_k, \qquad S_k \ge 0 \\
& |\theta_k| \le \theta_{\max}, \qquad |u_k| \le \omega_{\max}
\end{aligned}
$$

其中 $e_N = x_N - x_N^{\text{ref}}$。三個旋鈕:

**(a) Horizon $N$。** MPC 往前看的時間長度是

$$
T = N \Delta t
$$

預設是 $20 \times 0.02 = 0.4$ s。$N$ 越大看得越遠,但 QP 的變數和限制式數量都和 $N$ 成正比,所以解得越慢。

**(b) Sample time $\Delta t$。** 它同時改兩件事:$A$、$B$ 裡的 $\Delta t$(模型的離散化),以及控制器多久更新一次。為了只看「更新頻率」的影響,這組實驗固定 $T = 0.4$ s,所以 $N$ 跟著變:

$$
N = \frac{0.4}{\Delta t}
$$

**(c) 權重 $q_{pos}$。** 固定 $r = 10$、$q_{vel} = 100$,只改 $q_{pos}$。它決定「位置誤差」相對於「輸入大小」有多貴。$q_{pos}$ 大,控制器願意用大的輸入去追參考軌跡;$q_{pos}$ 小,控制器比較省輸入,位置跟得比較鬆。$P_\infty$ 是從 $Q$、$R$ 算出來的,所以 $q_{pos}$ 一改,terminal cost 也跟著變。

### 5.3 實驗設計

一次只動一個旋鈕,其他維持預設。

| 組別 | 動的旋鈕 | 取值 | Terminal |
|---|---|---|---|
| A | $N$ | 5、10、20、30、40 | `cost` 和 `none` 各跑一次 |
| B | $\Delta t$ | 1/30、1/50、1/60 s | `cost` |
| C | $q_{pos}$ | 250、2500、25000 | `cost` |

共同條件:

- 迷宮:M2(半寬 6 mm)。
- Plant:和 exp2 的 Part B(2.7 節)相同。$k$ 乘上 0.9 到 1.1 之間的隨機倍率,位置雜訊 0.3 mm,速度雜訊 3 mm/s。
- 每個設定跑 5 個 seed,表裡是 5 次的平均。
- Corridor 是 soft。QP 沒解出來時不重試,直接用備用輸入。

表的欄位(三張表相同):

- **成功率**:到終點而且沒有離開路線的比例。
- **到達率**:到終點的比例,不管有沒有離開過路線。
- **時間**:成功的那幾次的平均到終點時間。
- **碰牆**:每次平均碰牆次數。
- **Solver 失敗**:每次平均有幾步 QP 沒解出來。
- **求解 median、p99**:單次 QP 求解時間的中位數和第 99 百分位。

圖的讀法:三個小圖對應 A、B、C。長條是成功率(藍色 `cost`,灰色 `none`),長條上的字是到終點時間,橘色虛線是求解 p99(右軸,對數刻度),黑色實線是 $\Delta t$,也就是時間預算。

### 5.4 結果

組別 A:Horizon $N$($\Delta t = 20$ ms)

| $N$ | Terminal | 成功率 | 到達率 | 時間 [s] | 碰牆 | Solver 失敗 | 求解 median [ms] | 求解 p99 [ms] |
|---|---|---|---|---|---|---|---|---|
| 5 | `cost` | 0.6 | 1.0 | 12.52 | 7.0 | 0.2 | 0.26 | 0.38 |
| 5 | `none` | 0.0 | 0.0 | 無 | 6.8 | 0.2 | 1.22 | 1.59 |
| 10 | `cost` | 1.0 | 1.0 | 11.08 | 2.2 | 0.6 | 0.40 | 1.94 |
| 10 | `none` | 0.0 | 0.4 | 無 | 25.0 | 2.0 | 0.73 | 2.20 |
| 20 | `cost` | 1.0 | 1.0 | 10.81 | 0.0 | 0.0 | 0.82 | 1.14 |
| 20 | `none` | 1.0 | 1.0 | 10.74 | 0.2 | 0.0 | 0.78 | 1.81 |
| 30 | `cost` | 1.0 | 1.0 | 10.83 | 0.0 | 0.2 | 1.49 | 4.40 |
| 30 | `none` | 1.0 | 1.0 | 10.86 | 0.0 | 0.0 | 1.44 | 2.16 |
| 40 | `cost` | 1.0 | 1.0 | 10.78 | 0.0 | 0.4 | 2.35 | 3.69 |
| 40 | `none` | 1.0 | 1.0 | 10.79 | 0.0 | 0.0 | 2.28 | 2.95 |

組別 B:Sample time $\Delta t$($T = 0.4$ s)

| $\Delta t$ [ms] | $N$ | Terminal | 成功率 | 到達率 | 時間 [s] | 碰牆 | Solver 失敗 | 求解 median [ms] | 求解 p99 [ms] |
|---|---|---|---|---|---|---|---|---|---|
| 33.3 | 12 | `cost` | 1.0 | 1.0 | 10.79 | 0.0 | 0.0 | 0.47 | 0.66 |
| 20.0 | 20 | `cost` | 1.0 | 1.0 | 10.81 | 0.0 | 0.0 | 0.84 | 1.19 |
| 16.7 | 24 | `cost` | 1.0 | 1.0 | 10.85 | 0.0 | 0.0 | 1.06 | 1.58 |

組別 C:權重 $q_{pos}$($N = 20$、$\Delta t = 20$ ms)

| $q_{pos}$ | Terminal | 成功率 | 到達率 | 時間 [s] | 碰牆 | Solver 失敗 | 求解 median [ms] | 求解 p99 [ms] |
|---|---|---|---|---|---|---|---|---|
| 250 | `cost` | 1.0 | 1.0 | 10.93 | 0.6 | 5.8 | 0.91 | 11.23 |
| 2500 | `cost` | 1.0 | 1.0 | 10.81 | 0.0 | 0.0 | 0.82 | 1.14 |
| 25000 | `cost` | 1.0 | 1.0 | 10.80 | 0.0 | 0.0 | 0.97 | 1.22 |

### 5.5 結論

1. **沒有 terminal cost 時,$N = 20$ 是能成功的最短 horizon**(組別 A 的 `none` 列)。$N = 5$ 完全到不了;$N = 10$ 有 2/5 到終點,但都離開過路線,每次碰牆 25 次。
2. **Terminal cost 讓 $N = 10$ 也能成功**,代價是每次碰牆 2.2 次、慢 0.3 秒(11.08 對 10.81)。$N = 5$ 加 terminal cost 全部到得了終點,但 5 次裡有 2 次離開路線。這和 exp1 的結論一致:terminal cost 補的是「horizon 外面看不到的部分」,horizon 越短它越有用,$N \ge 20$ 之後兩者沒有差別。
3. **$N \ge 20$ 之後,到終點時間不受三個旋鈕影響**(所有成功的設定都在 10.74 到 10.93 秒)。速度是參考軌跡決定的,不是 MPC 的參數決定的。
4. **$\Delta t$ 在 16.7 到 33.3 ms 之間沒有差別**(組別 B 三列的成功率、碰牆、時間都相同)。
5. **$q_{pos}$ 太小會出問題**(組別 C 第一列):$q_{pos} = 250$ 時每次有 5.8 步 OSQP 沒有收斂,碰牆 0.6 次。調大 10 倍到 25000 則沒有任何影響。
6. **求解時間不是瓶頸。** $N \ge 20$ 之後 median 隨 $N$ 增加(0.82、1.49、2.35 ms),但都遠小於 20 ms 的預算。所有設定裡最大的 p99 是 11.23 ms($q_{pos} = 250$),超過 $\Delta t$ 的求解最多佔 0.11 %。

一句話:預設值 $N = 20$ 落在「再短就要靠 terminal cost 撐、再長只是多花計算」的位置,其餘兩個旋鈕在測試範圍內不敏感。

### 5.6 限制

- 只在 M2 上測,5 個 seed。一次只動一個旋鈕,沒有測旋鈕之間的交互作用。
- 求解時間是這台電腦上 Python 的量測,不是實機電腦上的 C++ 節點,絕對數字不能直接搬過去。
- 短 horizon 的碰牆次數包含了 QP 沒解出來時用備用輸入的那幾步,不全是控制器本身的行為。
- $q_{pos} = 250$ 的 solver 失敗是 OSQP 沒收斂(不是被判定為無解),原因沒有進一步查。QP 內部的 scaling 常數是在預設值下調的,這可能有關,但沒有驗證。
- 組別 A 裡有兩個沒解釋的數字:$N = 5$ `none` 的 median(1.22 ms)比 `cost`(0.26 ms)高很多;$N = 30$ `cost` 的 p99(4.40 ms)比 $N = 40$(3.69 ms)還高。後者可能只是計時的雜訊,兩者都沒有查。

---

## 6. exp6:PD、LQR 和四種 MPC 在三個迷宮上的比較

圖:[exp6_mazes.png](results/exp6_mazes.png)(統計)、[exp6_trajectories.png](results/exp6_trajectories.png)(軌跡,畫在迷宮地圖上)

### 6.1 問題

exp1 到 exp5 各自只看一個設計選擇。exp6 把前面做出來的 MPC 放在一起,和兩個不用 MPC 的 baseline 比:在同樣的迷宮、同樣的擾動下,誰能走完、碰幾次牆、花多久。

### 6.2 六個控制器

每一軸分開控制,狀態是 $x = [p, v, \theta]^\top$,輸入是 $u = \omega$。參考軌跡在第 $k$ 步給出 $p_k^{\text{ref}}$ 和 $v_k^{\text{ref}}$。

**`pd`**:先用 PD 算出想要的傾角,限制在 $\pm\theta_{\max}$ 之內,再用一步的時間把傾角轉過去。增益固定 $k_p = 2$、$k_d = 0.8$,沒有針對迷宮調過。

$$
\theta^{\text{des}} = \text{clip}\left( k_p (p_1^{\text{ref}} - p) + k_d (v_1^{\text{ref}} - v), -\theta_{\max}, \theta_{\max} \right)
$$

$$
u = \frac{\theta^{\text{des}} - \theta}{\Delta t}
$$

**`lqr`**:用 1.3 節的 $F_\infty$(和 MPC 同一組 $Q$、$R$)。

$$
u = F_\infty \left( x - \begin{bmatrix} p_1^{\text{ref}} \\ v_1^{\text{ref}} \\ 0 \end{bmatrix} \right)
$$

Baseline 和 MPC 的差別:

| | `pd`、`lqr` | MPC |
|---|---|---|
| 看參考軌跡的幾個點 | 只看第 1 個點 | 看 $N = 20$ 個點(0.4 s) |
| 知不知道 corridor | 不知道 | 知道,寫在限制式裡 |
| 每一步要不要解 QP | 不用 | 要 |

四個 MPC 全部是 soft corridor,$N = 20$:

| 名稱 | 內容 | 出處 |
|---|---|---|
| `mpc_soft` | Soft corridor,沒有 terminal cost | exp2 |
| `mpc_cost` | `mpc_soft` 加 terminal cost $e_N^\top P_\infty e_N$ | exp1、exp8 |
| `offset_free` | `mpc_soft` 加擾動 observer | exp3 |
| `tube_soft` | 縮窄的 soft corridor 加 LQR 修正,$\delta_{\max} = 0.10$ | exp4 |

> **我問的問題**:M1 nominal 的 16.3 / 16.2 mm,和我們做 231 之前的測試一樣嗎?

**說明**:不一樣,不能對照。exp6 的 `pd`、`lqr` 是這次 study 另外寫的簡化版 baseline,不是 106 在機器人上跑的 PID 和 LQR。

| | 106 的測試(stage 5) | exp6 的 baseline |
|---|---|---|
| 在哪裡跑 | 實體機器人,有真的牆 | Study 的模擬,沒有牆 |
| PID | 106 的 PID 節點($k_p = 1.4$,加 stall integrator) | 新寫的 `PdLaw`,$k_p = 2$、$k_d = 0.8$,沒有積分,沒調過 |
| LQR | 106 的 LQR 節點,模型含阻力和馬達延遲 | 三重積分器模型,用 MPC 的 $Q$、$R$ 算增益 |
| 參考軌跡 | 106 自己的 path follower | 只看 study 參考軌跡的下一個點 |
| 迷宮 | L1、L2 實體 | M1 用 L1 的路線,但 corridor 是 study 自己切的方塊 |

唯一共用的是 `dlqr` 函式。所以 exp6 只能說「這兩個簡化的 baseline 守不住 corridor」,不能說「106 的 PID/LQR 比 MPC 差」。和 106 原版直接比的只有 exp7,而且比的是 106 的 MPC。

### 6.3 實驗設計

- 迷宮:M1(半寬 10 mm)、M2(6 mm)、M3(4 mm)。
- **Nominal** plant:和模型完全相同,跑 1 次。
- **Disturbed** plant:20 個 seed 取平均。每個 seed 抽一組:$k$ 的倍率在 0.9 到 1.1,板子的 bias 每軸在 $\pm 0.005$ rad,滾動阻力係數在 0 到 0.8 s⁻¹,再加位置雜訊 0.3 mm、速度雜訊 3 mm/s。這是擾動最完整的一組。
- MPC 的 QP 用 OSQP 沒收斂時,改用 qpOASES 重解一次。

三個名詞:

- **到達**:球到了終點。
- **成功**:到了終點,而且途中離開 corridor 的最大距離不超過半寬。
- **碰牆**:球越過 corridor 邊界的次數。這個模擬裡沒有實體的牆,球越界後可以繼續走。

`tube_soft` 在 M3 上被拒絕(margin 5.98 mm 大於半寬 4 mm),表裡寫「拒絕」。

> **我問的問題**:軌跡圖沒有地圖完全看不懂,以後這種圖全部都要有地圖。M3 的 CAD 畫不出來嗎?

**說明**:軌跡圖已重畫:每一列一個迷宮,左邊 baseline、右邊 MPC,M1、M2 畫在 L1、L2 的 CAD 牆上。M3 是 study 自己編的蛇形路線,不是 `maze_CAD` 的關卡,所以它的牆是用 M3 自己的尺寸、以 CAD 的樣式(矩形直牆)畫的:通道寬 $2 \times (4 + 12.5) = 33$ mm,排與排之間的隔牆 7 mm,外框 6 mm。沒有把它加進 `levels.py` 當正式的 L3,因為 CAD 的格子套不上 M3 的尺寸(格距 41.14 對 40 mm,半寬 5.07 對 4 mm),而且那個檔是 perception、`cad_map`、列印和模擬匯出共用的。圖上的線是球心,25 mm 的球本身沒有畫;M1 的 baseline 會穿過牆,因為模擬沒有牆。

### 6.4 結果

四張表的版面相同:每一列是一個(迷宮、plant),每一欄是一個控制器。

成功率(baseline 的到達率都是 1.0,只是離開路線太遠不算成功):

| 迷宮 | Plant | `pd` | `lqr` | `mpc_soft` | `mpc_cost` | `offset_free` | `tube_soft` |
|---|---|---|---|---|---|---|---|
| M1 | nominal | 0 | 0 | 1.0 | 1.0 | 1.0 | 1.0 |
| M1 | disturbed | 0 | 0 | 1.0 | 1.0 | 1.0 | 1.0 |
| M2 | nominal | 0 | 0 | 1.0 | 1.0 | 1.0 | 1.0 |
| M2 | disturbed | 0 | 0 | 1.0 | 1.0 | 1.0 | 1.0 |
| M3 | nominal | 0 | 0 | 1.0 | 1.0 | 1.0 | 拒絕 |
| M3 | disturbed | 0 | 0 | 1.0 | 1.0 | 1.0 | 拒絕 |

碰牆次數(每次平均):

| 迷宮 | Plant | `pd` | `lqr` | `mpc_soft` | `mpc_cost` | `offset_free` | `tube_soft` |
|---|---|---|---|---|---|---|---|
| M1 | nominal | 5 | 6 | 0 | 0 | 0 | 0 |
| M1 | disturbed | 4.95 | 5.8 | 0 | 0 | 0 | 0 |
| M2 | nominal | 7 | 7 | 0 | 0 | 0 | 0 |
| M2 | disturbed | 7.0 | 7.0 | 0.2 | 0.8 | 1.5 | 0 |
| M3 | nominal | 12 | 12 | 0 | 0 | 0 | 拒絕 |
| M3 | disturbed | 10.45 | 11.25 | 4.6 | 5.7 | 2.85 | 拒絕 |

離開 corridor 的最大距離 [mm](每次平均):

| 迷宮 | Plant | `pd` | `lqr` | `mpc_soft` | `mpc_cost` | `offset_free` | `tube_soft` |
|---|---|---|---|---|---|---|---|
| M1 | nominal | 16.3 | 16.2 | 0 | 0 | 0 | 0 |
| M1 | disturbed | 13.8 | 14.6 | 0 | 0 | 0 | 0 |
| M2 | nominal | 11.0 | 13.2 | 0 | 0 | 0 | 0 |
| M2 | disturbed | 10.8 | 11.4 | 0.07 | 0.28 | 0.23 | 0 |
| M3 | nominal | 13.9 | 14.9 | 0 | 0.001 | 0 | 拒絕 |
| M3 | disturbed | 12.6 | 13.0 | 0.53 | 0.73 | 0.37 | 拒絕 |

到終點時間 [s](`pd`、`lqr` 是到達時間):

| 迷宮 | Plant | `pd` | `lqr` | `mpc_soft` | `mpc_cost` | `offset_free` | `tube_soft` |
|---|---|---|---|---|---|---|---|
| M1 | nominal | 8.02 | 8.16 | 7.44 | 7.50 | 7.44 | 7.46 |
| M1 | disturbed | 8.49 | 8.58 | 8.17 | 8.26 | 7.61 | 8.25 |
| M2 | nominal | 11.30 | 11.02 | 10.70 | 10.78 | 10.70 | 11.28 |
| M2 | disturbed | 12.05 | 11.84 | 11.85 | 12.01 | 10.89 | 13.22 |
| M3 | nominal | 17.64 | 17.14 | 16.24 | 16.40 | 16.24 | 拒絕 |
| M3 | disturbed | 18.70 | 18.41 | 18.07 | 18.18 | 16.53 | 拒絕 |

QP 求解時間(只有 MPC,nominal 那一次;版面不同,因為 baseline 不解 QP):

| 迷宮 | 控制器 | Median [ms] | p99 [ms] | 最大 [ms] | 超過 $\Delta t$ 的比例 | 重試的步數(nominal / disturbed) |
|---|---|---|---|---|---|---|
| M1 | `mpc_soft` | 0.78 | 0.92 | 1.29 | 0 | 0 / 0 |
| M1 | `mpc_cost` | 0.79 | 0.97 | 1.40 | 0 | 0 / 0.1 |
| M1 | `offset_free` | 0.78 | 0.96 | 1.81 | 0 | 0 / 0 |
| M1 | `tube_soft` | 0.83 | 12.17 | 35.92 | 0.25 % | 7 / 4.9 |
| M2 | `mpc_soft` | 0.79 | 1.16 | 1.30 | 0 | 0 / 0.05 |
| M2 | `mpc_cost` | 0.80 | 1.10 | 1.43 | 0 | 0 / 0.05 |
| M2 | `offset_free` | 0.78 | 1.11 | 1.28 | 0 | 0 / 1.85 |
| M2 | `tube_soft` | 9.86 | 15.14 | 35.74 | 0.17 % | 248 / 283.95 |
| M3 | `mpc_soft` | 0.79 | 4.39 | 6.03 | 0 | 0 / 1.6 |
| M3 | `mpc_cost` | 0.81 | 4.19 | 8.67 | 0 | 0 / 1.6 |
| M3 | `offset_free` | 0.80 | 3.31 | 4.47 | 0 | 0 / 3.35 |

### 6.5 結論

1. **兩個 baseline 每次都到得了終點,但沒有一次成功。** 它們離開 corridor 10.8 到 16.3 mm,比任何一個迷宮的半寬都大。問題都出在轉角:只看參考軌跡的下一個點,來不及減速。
2. **四個 MPC 在所有迷宮和 plant 上都成功。** 但 disturbed 時還是會碰牆:M2 最多 1.5 次,M3 是 2.85 到 5.7 次,越界平均不到 1 mm。這個 study **沒有**證明 MPC 在 M3 加擾動時能完全不碰牆。
3. **`offset_free` 在擾動下掉的時間最少。** Disturbed 比 nominal 只慢 0.17 / 0.19 / 0.29 s(M1 / M2 / M3);`mpc_soft` 慢 0.73 / 1.15 / 1.83 s。這次的擾動含 bias 和阻力,正是 observer 會估的東西。碰牆在 M3 最少(2.85 對 4.6),但在 M2 比 `mpc_soft` 多(1.5 對 0.2)。
4. **Terminal cost 在迷宮上沒有幫助。** `mpc_cost` 每一列都比 `mpc_soft` 慢 0.06 到 0.16 s,disturbed 的 M2、M3 碰牆也比較多。這和 exp1、exp5 不矛盾:$N = 20$ 時有沒有 terminal cost 沒有差別。
5. **`tube_soft` 用時間換到 0 碰牆**(disturbed M2:13.22 s 對 11.85 s),M3 不能用。它也是唯一求解時間有問題的:M2 上 median 9.86 ms,最大 35.74 ms,超過 20 ms 的預算。主因是大量重試(M2 的 590 步裡有 248 步)。
6. **其他三個 MPC 的求解時間都遠低於預算**:median 約 0.8 ms,最大 8.67 ms。

一句話:在這組條件下,要守住 corridor 需要 MPC 的預覽和限制式;四個 MPC 之間,`offset_free` 最快,`tube_soft` 最乾淨但最慢且不能用在窄迷宮,terminal cost 沒有貢獻。

### 6.6 限制

- **Baseline 的比較不公平,結論不能推廣。** PD 的增益沒有為迷宮調過;兩個 baseline 拿到的參考軌跡沒有 MPC 用的加速度 ramp,目標點最多只在球前面 4 mm。調過增益或放慢速度的 baseline 沒有測。
- M1 的數字偏樂觀:它的六段斜線用的是 68 × 68 mm 的 corridor 方塊,比實際 20 mm 的通道寬很多。
- 模擬裡沒有牆,越界後球繼續走。真的有牆時碰撞後的行為沒有模擬。
- Nominal 只跑 1 次;求解時間只取自那一次,是這台電腦上 Python 的量測。
- `tube_soft` 為什麼需要這麼多重試沒有完全查清楚。它沒重試的步在 M2 上也偏慢(median 4.79 ms),所以重試只解釋了一部分。
- `offset_free` 在 M2 上碰牆比 `mpc_soft` 多的原因沒有查。

---

## 7. exp7:106 原版的 MPC 對 study 的 MPC

圖:[exp7_maps.png](results/exp7_maps.png)(地圖上的所有 run)、[exp7_speed.png](results/exp7_speed.png)(沿路線的速度)、[exp7_trajectories.png](results/exp7_trajectories.png)(nominal 軌跡)

### 7.1 問題

exp1 到 exp6 比的都是 study 自己寫的 MPC。exp7 問的是:106 原本就有的那個 MPC,放進同一個模擬、同一組 corridor,和 study 的版本比起來如何。這是 proposal 的六個問題之外另外加的。

### 7.2 兩種 MPC 差在哪裡

106 原版的設定來自 `config/mpc.yaml`:

| 項目 | 106 原版(`original`) | Study(`mpc_soft`) |
|---|---|---|
| 模型 | 含滾動阻力 $c$ 和手臂傾斜延遲 $\tau$ | 三重積分器,沒有阻力和延遲 |
| 輸入 | 傾角命令 | 傾角速率 $\omega$ |
| Horizon | 0.5 s | 0.4 s |
| 位置、速度權重 | $q_{pos} = 2500$、$q_{vel} = 100$ | 相同 |
| 輸入變化量的權重 | 有($r_{du} = 20000$) | 沒有 |
| Terminal cost | 有(LQR 的 $P_\infty$) | 沒有 |
| Slack 的懲罰 | 線性 1000 加二次 10000 | 只有線性 1000 |
| 處理固定偏差 | 積分項($k_{int} = 2$) | 沒有(`offset_free` 用 observer) |
| 參考軌跡的起步 | 第一步就用路線的設定速度 | 從球目前的速度加速上去 |

兩邊的輸入不同(傾角對傾角速率),所以 $r$ 的數值不能直接比。

為了在 study 的模擬裡跑,原版改了五個地方(在外面包一層,原版的程式碼沒動):

1. 控制頻率 60 Hz 改成 50 Hz,horizon 維持 0.5 s(30 步變 25 步)。
2. 模型裡的 dead time 設成 0,因為 study 的模擬沒有延遲。
3. 關掉求解時間的上限(超時不算失敗,改成記錄時間)。
4. 傾角用量到的值,不用它自己的 observer。
5. 它輸出的傾角命令 $u$ 換算成模擬要的速率:

$$
\omega = \frac{u - \theta}{\Delta t}
$$

### 7.3 實驗設計

- 四個控制器:`original`、`mpc_soft`、`mpc_cost`、`offset_free`。
- 兩個迷宮:L1(就是 M1)和 L2(就是 M2)。M3 沒有跑。
- Plant 和 seed 與 exp6 完全相同:nominal 跑 1 次,disturbed 跑 20 個 seed。三個 study 控制器的數字和 exp6 是同一批。
- 四個控制器拿到同一組 corridor。

兩種不同的「碰牆」計數,不要混在一起:

- **Corridor 越界**:球心越過 corridor 邊界的次數。和 exp6 同一個定義。
- **碰到真的牆**:把 25 mm 的球放到 CAD 的牆上檢查,球面離牆不到 0.5 mm 就算一次。只有 exp7 有,是從圖上數的,不在 CSV 裡。

圖的讀法:

- `exp7_maps.png`:上排 L1、下排 L2,每一欄一個控制器。彩色細線是 20 次 disturbed run,黑線是 nominal,`x` 是球會碰到真牆的位置。
- `exp7_speed.png`:橫軸是沿路線走了多遠,縱軸是速度。粗虛線是參考軌跡的設定速度,灰色帶是轉彎。

### 7.4 結果

每張表的版面相同:每一列是一個(迷宮、plant),每一欄是一個控制器。所有控制器在所有 run 都成功,沒有無解或失敗的 QP。

到終點時間 [s]:

| 迷宮 | Plant | `original` | `mpc_soft` | `mpc_cost` | `offset_free` |
|---|---|---|---|---|---|
| L1 | nominal | 7.04 | 7.44 | 7.50 | 7.44 |
| L1 | disturbed | 7.66 | 8.17 | 8.26 | 7.61 |
| L2 | nominal | 10.08 | 10.70 | 10.78 | 10.70 |
| L2 | disturbed | 11.11 | 11.85 | 12.01 | 10.89 |

Corridor 越界次數(每次平均):

| 迷宮 | Plant | `original` | `mpc_soft` | `mpc_cost` | `offset_free` |
|---|---|---|---|---|---|
| L1 | nominal | 0 | 0 | 0 | 0 |
| L1 | disturbed | 0.25 | 0 | 0 | 0 |
| L2 | nominal | 0 | 0 | 0 | 0 |
| L2 | disturbed | 0.55 | 0.2 | 0.8 | 1.5 |

越界的最大距離 [mm](每次平均):

| 迷宮 | Plant | `original` | `mpc_soft` | `mpc_cost` | `offset_free` |
|---|---|---|---|---|---|
| L1 | nominal | 0 | 0 | 0 | 0 |
| L1 | disturbed | 0.11 | 0 | 0 | 0 |
| L2 | nominal | 0 | 0 | 0 | 0 |
| L2 | disturbed | 0.20 | 0.07 | 0.28 | 0.23 |

碰到真的牆的次數(20 次 disturbed run 的總和,不是平均):

| 迷宮 | Plant | `original` | `mpc_soft` | `mpc_cost` | `offset_free` |
|---|---|---|---|---|---|
| L1 | disturbed | 0 | 0 | 0 | 0 |
| L2 | disturbed | 22 | 13 | 1 | 96 |

QP 求解時間 [ms](nominal 那一次):

| 迷宮 | 統計量 | `original` | `mpc_soft` | `mpc_cost` | `offset_free` |
|---|---|---|---|---|---|
| L1 | median | 0.77 | 0.78 | 0.78 | 0.78 |
| L1 | 最大 | 3.37 | 1.17 | 1.30 | 1.73 |
| L2 | median | 0.92 | 0.78 | 0.80 | 0.81 |
| L2 | 最大 | 1.83 | 1.32 | 1.24 | 1.35 |

### 7.5 結論

1. **原版比 study 的 soft MPC 快**:nominal 快 0.4 s(L1)和 0.6 s(L2),disturbed 快 0.5 到 0.7 s。
2. **快在哪裡,從速度圖看是起步。** 原版的參考軌跡一開始就是全速,study 的是從靜止加速。原版在 L2 第一段直線還超速(約 220 對設定的 200 mm/s)。第一個轉彎之後四個控制器的速度幾乎一樣。
3. **這不是公平的一對一比較。** 7.2 的表有多項不同,是哪一項造成時間差沒有拆開來測。
4. **原版在 L1 加擾動時會越界**(0.25 次),三個 study 的控制器都是 0。L2 上它是 0.55 次,介於 `mpc_soft`(0.2)和 `offset_free`(1.5)之間。越界平均不到 0.3 mm。
5. **處理擾動:observer 比積分項掉得少。** 原版(積分項)因為擾動慢了 0.6 s(L1)和 1.0 s(L2);`offset_free`(observer)各只慢 0.2 s,在 disturbed 的兩列都是最快的。這回答了 exp3 留下的「沒有和 106 的積分項比」,但只在這個模擬、這組擾動下成立。
6. **`offset_free` 最快,但在 L2 最常碰到真的牆**(96 次,原版 22 次,`mpc_cost` 只有 1 次)。`x` 都集中在轉角的出口。
7. **求解時間同一個量級**:median 都在 0.8 到 0.9 ms。

一句話:106 原版在這個模擬裡比 study 的版本快,主要來自起步;study 的 `offset_free` 在有擾動時更快,代價是在 L2 更常擦到牆。

### 7.6 限制

- 這些數字不能和原版在機器人上或 MuJoCo 裡的成績比。原版是為有延遲、有阻力的系統調的,這裡把延遲拿掉、換了頻率。
- 反過來也一樣:這不代表 study 的 MPC 上機器人會有這個表現,study 的模型沒有延遲。
- 時間差的來源沒有拆開。
- 「碰到真的牆」是從圖上數的;模擬裡沒有牆,球碰到後不會被擋住或反彈。
- 只有 L1 和 L2;nominal 只跑 1 次。
- 越界次數和碰牆次數的排名不一致(`mpc_cost` 越界 0.8 次卻只碰牆 1 次,`offset_free` 越界 1.5 次卻碰牆 96 次),原因沒有查。兩者的計數方式也不同:一個是每次平均的進出次數,一個是 20 次總和的取樣點數。

---

## 8. exp8:Hard 對 soft corridor,有和沒有 terminal cost

圖:[exp8_corridor_terminal.png](results/exp8_corridor_terminal.png)

> **我問的問題**:exp8 是什麼?

**說明**:是看 exp2 時另外開 session 補做的實驗(摘要在 2.8 節)。exp2 比 hard 和 soft 時沒有開 terminal cost,exp8 把這個組合補上。

### 8.1 問題

- exp2 的結論(hard 會無解、soft 不會)在有 terminal cost 時還成立嗎?
- 當時的猜測「hard corridor 在 M3 上會無解,部分原因是少了 terminal cost」對不對?

### 8.2 數學

沒有新的公式,是 exp1 和 exp2 的兩個開關交叉。Cost 的最後一項有兩種:

$$
\text{none:} \quad q_{pos} (p_N - p_N^{\text{ref}})^2 + q_{vel} (v_N - v_N^{\text{ref}})^2 \qquad\qquad \text{cost:} \quad e_N^\top P_\infty e_N
$$

Corridor 有兩種寫法:

$$
\text{hard:} \quad \underline{p}_k \le p_k \le \overline{p}_k \qquad\qquad \text{soft:} \quad \underline{p}_k - S_k \le p_k \le \overline{p}_k + S_k, \quad \text{cost 加上 } \rho \sum_k S_k
$$

2.4 節講過 exact penalty:$\rho > \lambda_{\max}$ 時 soft 的解和 hard 相同。$\lambda_{\max}$ 取決於 cost,所以換了 terminal cost 之後要重算。

### 8.3 實驗設計

| | `hard` | `soft_2`($\rho = 2 \lambda_{\max}$) | `soft_0.1`($\rho = 0.1 \lambda_{\max}$) |
|---|---|---|---|
| Terminal `none` | exp2 做過 | exp2 做過 | exp2 做過 |
| Terminal `cost` | 新 | 新 | 新 |

- 迷宮:M1、M2、M3。
- Plant 和 exp2 的 Part B 相同:nominal 跑 1 次;disturbed 是 $k$ 的倍率 0.9 到 1.1 加量測雜訊,多個 seed 取平均。沒有 bias 和阻力。
- `none` 那一列是重跑 exp2,數字和 exp2 的 CSV 完全相同。

### 8.4 結果

$\lambda_{\max}$(在 M3 上量):

| Terminal | $\lambda_{\max}$ | 碰到 corridor 邊界的狀態數 |
|---|---|---|
| `none` | 1844 | 13 |
| `cost` | 15711 | 22 |

下面三張表的版面相同:每一列是一個(迷宮、terminal、plant),每一欄是一種 corridor。M1 全部是 0 無解、0 碰牆,所以只列 M2 和 M3。所有 run 都成功到終點。

QP 無解的步數(每次平均):

| 迷宮 | Terminal | Plant | `hard` | `soft_2` | `soft_0.1` |
|---|---|---|---|---|---|
| M2 | `none` | nominal | 0 | 0 | 0 |
| M2 | `none` | disturbed | 2.4 | 0 | 0 |
| M2 | `cost` | nominal | 5 | 0 | 0 |
| M2 | `cost` | disturbed | 2.1 | 0 | 0 |
| M3 | `none` | nominal | 22 | 0 | 0 |
| M3 | `none` | disturbed | 37.7 | 0 | 0 |
| M3 | `cost` | nominal | 54 | 0 | 0 |
| M3 | `cost` | disturbed | 36.0 | 0 | 0 |

碰牆次數(每次平均):

| 迷宮 | Terminal | Plant | `hard` | `soft_2` | `soft_0.1` |
|---|---|---|---|---|---|
| M2 | `none` | nominal | 0 | 0 | 0 |
| M2 | `none` | disturbed | 0.1 | 0 | 0.4 |
| M2 | `cost` | nominal | 0 | 0 | 0 |
| M2 | `cost` | disturbed | 0 | 0 | 0 |
| M3 | `none` | nominal | 0 | 0 | 0 |
| M3 | `none` | disturbed | 1.5 | 0.8 | 2.7 |
| M3 | `cost` | nominal | 0 | 0 | 0 |
| M3 | `cost` | disturbed | 0.1 | 0 | 0.2 |

到終點時間 [s]:

| 迷宮 | Terminal | Plant | `hard` | `soft_2` | `soft_0.1` |
|---|---|---|---|---|---|
| M2 | `none` | nominal | 10.70 | 10.70 | 10.70 |
| M2 | `none` | disturbed | 10.78 | 10.78 | 10.78 |
| M2 | `cost` | nominal | 10.78 | 10.82 | 10.78 |
| M2 | `cost` | disturbed | 10.84 | 10.86 | 10.84 |
| M3 | `none` | nominal | 16.24 | 16.26 | 16.14 |
| M3 | `none` | disturbed | 16.47 | 16.50 | 16.25 |
| M3 | `cost` | nominal | 16.52 | 17.64 | 16.44 |
| M3 | `cost` | disturbed | 16.60 | 17.15 | 16.53 |

### 8.5 結論

1. **exp2 的結論在有 terminal cost 時仍然成立**:`hard` 只要迷宮夠窄就有無解的步,兩個 soft 全部是 0。
2. **當時的猜測錯了。** Terminal cost 沒有讓 hard corridor 比較不會無解,nominal 反而更多:M3 從 22 步變 54 步,M2 從 0 步變 5 步。
3. **Terminal cost 讓 $\lambda_{\max}$ 變成 8.5 倍**(1844 變 15711)。exp3 到 exp6 用的 $\rho = 1000$,對 `none` 是 $0.54 \lambda_{\max}$,對 `cost` 只有約 $0.06 \lambda_{\max}$,離 exact penalty 更遠。
4. **加擾動時,terminal cost 讓碰牆變少**(M3 disturbed:`hard` 1.5 變 0.1,`soft_2` 0.8 變 0,`soft_0.1` 2.7 變 0.2)。
5. **代價是時間**:`soft_2` 加 terminal cost 在 M3 上慢了約 1.4 秒(16.26 變 17.64),因為 $\rho$ 跟著 $\lambda_{\max}$ 變得很大,控制器走得更保守。

第 4 點和 exp6 看起來相反(exp6 的 `mpc_cost` 碰牆比 `mpc_soft` 多)。兩邊條件不同:exp6 的 $\rho$ 固定在 1000,擾動還多了 bias 和阻力;exp8 的 $\rho$ 是跟著 $\lambda_{\max}$ 調的。比較可能的解讀是「碰牆變少是因為 $\rho$ 變大,不是 terminal cost 本身」,但這個沒有單獨測過。

### 8.6 限制

- 這個實驗是另一個 session 做的,只核對過數字和 CSV 一致、`none` 那幾列和 exp2 相同,沒有做獨立的 review。
- 三件事沒有查出原因:hard corridor 為什麼會無解(terminal set 在迷宮上沒跑過);為什麼加了 terminal cost 之後 nominal 的無解步數更多;碰牆為什麼變少。
- 沒有 bias 和阻力;nominal 只跑 1 次。
