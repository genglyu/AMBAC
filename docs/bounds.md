> **历史资料 · 2026-12-30 及以前**　[本页当时的版本](https://github.com/genglyu/AMBAC/blob/552e694d10b977f52e02cb07b27caf9c7e28af7a/docs/bounds.md)使用旧研究记录。下文的结果、路径和复现命令仅适用于当时的构型。当前研究限于[试飞场五机](installation.md)，参阅[试飞说明](orbit.md)和[织翎接入](weftlark.md)。

# 只换动作时钟能省下多少时间

[原来的五机试验](coverage.md)验证了 130 条末形自由的纯肢体路径，其中 22 条超过 18 秒。当关节来不及移动时，有三种层次不同的提问。以下计算从已登记的路径、控制点、关节速度和力矩上限出发。每一层都明确保留了什么条件。

## 保留相位曲线族与约束采样点

对一条确定的路径 $q(s)$，令 $x(s)=\dot s^2=B(s)z$。$B$ 是三次 B 样条行向量，$z>0$ 为系数，存盘时乘了 $35^2$。关节速度与力矩在 $30\dim(z)+1$ 个相位点给出线性不等式 $Cz\le1$，使用与原搜索一致的裕度。最短时间问题的目标为 $\int_0^1 x^{-1/2}\,ds$。

[时钟下界](../scripts/conference/clock_bound.py)把每一结点跨分成 32 段。区间 $[a,b]$ 长度为 $h$，三次曲线在该段的 Bernstein 控制值依次为 $x(a)$、$x(a)+hx'(a)/3$、$x(b)-hx'(b)/3$ 和 $x(b)$。记 $f(x)=1/\sqrt x$，$p_{jk}$ 为第 $j$ 段第 $k$ 个控制值。凸性给出

$$L(z)=\operatorname{mean}_j f(\operatorname{mean}_k p_{jk}) \le T(z) \le \operatorname{mean}_{j,k} f(p_{jk})=U(z).$$

取候选 $z_0$ 及 $g=\nabla L(z_0)$。只要 $\lambda\ge0$ 且 $C^\top\lambda+g\ge0$，由凸函数的切平面可得 $T^*\ge L(z_0)-g^\top z_0-\mathbf1^\top\lambda$。复核时直接读[稀疏乘子](../results/conference/data/clock_bound.json)检查可行性，另附五条复位路径，不计入 130 条的分母。浮点计算加了数值余量。上界对应采样约束下的积分，实际能否执行仍需双步长前向检验。

末形自由组的相对间距 $U/T_{下界}-1$ 中位数为 0.239%，最大 1.057% 以内。75/130 条连完整的一拍 40 ms 都无法省下。22 个晚到任务中最小下界为 21.6797 秒。这只限制当前曲线族和采样约束，不能推及换形状后的最短时间。

## 保留几何路径，允许任意单调时钟

用额定值归一化，记关节的速度系数为 $v_i$，单位相位速率时的力矩为 $a_i$，相位加速度的力矩系数为 $l_i$。从 $|a_i x + l_i\ddot s|\le 1$ 消去相位加速度可得

$$dt/ds\ge \max\left(\max_i|v_i|,\max_{i<j}\sqrt{\frac{|a_i l_j-a_j l_i|}{|l_i|+|l_j|}},\max_{l_i=0}\sqrt{|a_i|}\right).$$

分母为零的配对跳过。此式没有要求各点选出的加速度连续。[程序](../scripts/conference/path_bound.py)沿路径用每个结点跨 80 和 160 个小段分别作 Simpson 积分。[数据](../results/conference/data/path_bound.json)中 22 条晚到路径的细网格估计均超过 18.90 秒，两次积分最大差小于 0.1 毫秒。连续积分式给出下界，数值求积差并非严格误差界。

## 仅保留有限个有序途经姿势

使用[有理数 de Boor 递推](../scripts/conference/waypoints.py)计算存盘控制点所定义的五次样条。每跨取 8 段。允许途经任意关节角有 $\delta$ 的偏差，可以绕行、折返，也可在途经点之间改变形状。关节角取整到微度，单点另留 1 微度余量。速率向上取整到微度每秒。角度用连续的关节坐标，不允许更换旋转分支。

两次访问之间，取各关节必需位移 $\max(0,|\Delta q_i|-2(\delta+1\,\mu{}^\circ))$ 除以其速率上限，再取最大值。每段向下取整到纳秒，沿有序样点构成的有向无环图求最长路径。[证据](../results/conference/data/waypoints.json)只保存足以证明该结论的点序列。复算对这些片段做整数求和，无需再次运行动态规划。

| 每轴允许偏差 | 0° | 0.5° | 1° | 2° | 5° |
| --- | ---: | ---: | ---: | ---: | ---: |
| 仍可排除 18 秒的条数 | 22/22 | 22/22 | 22/22 | 21/22 | 16/22 |
| 最小下界，向下保留 3 位小数 / s | 18.894 | 18.614 | 18.385 | 17.986 | 16.606 |

不能排除按时也不能证明按时。这个试验说明需要改变哪些原路径，不能据此排除达到同一目标的其他办法。[执行器对照](coupled.md)还给出与关节路径无关、适用于锁形喷口方案的另一种下界。

## 复核

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv/bin/python -m scripts.conference.clock_bound --verify
.venv/bin/python -m scripts.conference.waypoints --verify
.venv/bin/python -m pytest -q tests/test_conference_bounds.py
folder=$(mktemp -d)
cp results/conference/data/shapes.json results/conference/data/closed.json "$folder"
.venv/bin/python -m scripts.conference.path_bound --data "$folder"
cmp "$folder/path_bound.json" results/conference/data/path_bound.json
```

## 改走另一条路

[双臂重新规划](../ambac/twin/control/repath.py)改用每个相位上最接近速度上限的关节来引导搜索。设 $v_i=q'_i/\dot q_{i,\max}$，在相位样点上最小化 $(10^{-3}+\sum_i v_i^p)^{2/p}$ 并加速度变化惩罚。这里优化的是与时长相关的平滑代价，最终时长由独立的时钟优化和前向验收决定。先在原控制点数下用 $p=8$，再最小二乘拟合至 84 个偏移量，改用 $p=20$。这是两台双臂机的事后改进试验，接收原来超时的全部 22 项。

在质心坐标上逐连杆合成 $I,K$，对 $-I^{-1}K q'$ 自动微分。端姿导数用每个增量之后的旋转积沿链反传。L-BFGS-B 更新形状，增广拉格朗日项控制终姿偏差。候选由原生机械连接再积分、修正终点，126 个相位系数重定时，随后以两个步长在 MuJoCo 重放，验收条件同原纯肢体样条。

[22 项原始及新解](../results/conference/data/repath.json)均通过，动作时间中位数从 26.40 秒降至 21.90 秒，逐项相对降幅的中位数为 24.63%。08 轴没有参加这次追加试验。8 条新按时解全部来自食人魔机动舱，原来的 108/130 因而增至 116/130。吉翁号 10 号方向用时从 47.96 秒减到 38.92 秒，仍然迟到。不能把未达到时限当成机体的物理极限，也不能把对晚到组反复调参的结果当成独立留出评估。

```sh
folder=$(mktemp -d)
.venv/bin/python -m scripts.conference.repath "$folder"
.venv/bin/python -m scripts.conference.repath "$folder" --verify
.venv/bin/python -m pytest -q tests/test_repath.py
```

`--verify` 核对入库的控制参数与结果。新运行的每个文件都带输入摘要和原动作拍数。默认使用本机 C 编译器在独立临时目录中编译 CasADi 生成的表达式，可指定 `--interpreted` 直接求值。不同 CPU 或优化器的局部路线可能不同。

## 每个关节都少走一点就会更快吗

对同一批 22 项，把每轴角位移除以对应的速度上限。令 $D=\operatorname{diag}(\dot q_{i,\max})$，$y=D^{-1}q$。$\int\|y'\|_1\,ds$ 加总所有轴在各自以最高速率移动时所需的时间。若多轴可同时运动，真正约束时钟的是每段要求时间最多的轴，故 $\int\|y'\|_\infty\,ds$ 才是只考虑速度上限时的路径时间下界。前者包含可以重叠的部分，不能用来直接限制实际用时。

[复算程序](../scripts/conference/coordination.py)对新旧两条五次样条逐跨细分。在一小段上将曲线写成六个 Bézier 点 $p_0,\ldots,p_5$，端点位置、速度和加速度唯一决定这些点。对任一范数有

$$\|p_5-p_0\|\le\int\|y'(s)\|\,ds\le\sum_{j=0}^4\|p_{j+1}-p_j\|.$$

下界来自弦长。上界来自对导数的 Bernstein 展开逐项应用三角不等式。两侧逐段求和，每跨先分 64 段再分 256 段。细分后的上下界间距均小于 0.06 ms。该间距描述两种路径长度的数值计算，不是动力学计时误差或浮点误差的严格认证。

[逐路径数据](../results/conference/data/coordination.json)中有 22/22 条在改道后各轴归一化总行程更大，但速度下界更低。按每项相对变化取中位数，前者增加 9.49%，后者下降 23.13%。食人魔第 11 轴的总和从 40.16 s 增至 47.03 s，而沿途取最大值的积分从 18.90 s 降至 14.23 s，实际关断从 21.92 s 提前到 15.40 s。改变关节间的配合能使更多行程重叠。力矩、净空和停稳条件仍须另查。

```sh
.venv/bin/python -m scripts.conference.coordination --verify
.venv/bin/python -m pytest -q tests/test_conference_coordination.py
```
