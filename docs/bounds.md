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
