# KineTape · 在行动中认识自己的身体

[English](README.md) · [63 项交互实验](https://artificialzeng.github.io/KineTape/?lang=zh) · [最新研究数据](https://github.com/ArtificialZeng/KineTape/releases/tag/tempo-1) · [安装与仿真引擎](#engine)

这里按对陌生身体首次行动的科学贡献、可检验的理论结论、对照实验和证据适用范围综合排序。排名反映项目内部判断，任务难度与传感器条件不同，成功率不能直接横比。除标出真机记录的离线分析外，证据来自仿真或数学推导。

<details>
<summary>展开完整排名与研究目录</summary>

| 排名 | 项目 | 核心贡献 |
|---:|---|---|
| 01 | [Tempo](#r01) | 只剩一台电机，借被动轮完成三维转向并让全部飞轮归位 |
| 02 | [Blink](#r02) | 电机途中断电，机器人如何判断已经知道得够多 |
| 03 | [Chorus](#r03) | 一段动作兼容多种故障，并给出理想飞轮的误差上界 |
| 04 | [Drift](#r04) | 用任务动作识别未告知的故障，更新陌生身体的模型并继续转向 |
| 05 | [Chord](#r05) | 用正常运动建立身体仿真器，预演电机断电后的首次动作 |
| 06 | [Orbital](#r06) | 用机体反冲重建隐藏的三维载荷轨迹，选择有助定位的动作 |
| 07 | [Skate](#r07) | 自主选择单向支撑，在搬运时重建隐藏的载荷变化 |
| 08 | [Pivot](#r08) | 证明自由漂浮时的辨识极限，用一个支点恢复关节轴线 |
| 09 | [Weave](#r09) | 从联动推断身体，选择让载荷可辨识的抓点 |
| 10 | [Recoil](#r10) | 从三维反冲推断关节树，察觉货物滑移 |
| 11 | [Regrasp](#r11) | 用一次换手辨识身体，预测未用过的承重位置 |
| 12 | [Preload](#r12) | 提前装载一次，辨识身体并搬运货物 |
| 13 | [Ballast](#r13) | 借承重变化消除尺度歧义，两台机器共用指令 |
| 14 | [Overlap](#r14) | 从双载交接恢复身体尺度，识别隐藏减重 |
| 15 | [Prism](#r15) | 由任务精度决定身体还需要测多少 |
| 16 | [Wake](#r16) | 接货后凭机械反应判断该用哪种传感器 |
| 17 | [Beam](#r17) | 让搬运动作决定机内开关何时触发 |
| 18 | [Keystone](#r18) | 停用测量开关后，靠转向动作继续辨识和纠偏 |
| 19 | [Sounding](#r19) | 第一次接货时，自己决定要不要测、怎么测 |
| 20 | [Cove](#r20) | 边搬运边辨识身体，算出一次测距的精度极限 |
| 21 | [Moor](#r21) | 分不清质量时，哪些任务仍然能做？ |
| 22 | [Catfall](#r22) | 靠位置辨识身体，用空载支路转向 |
| 23 | [Spindle](#r23) | 从一条基座力矩曲线恢复整棵滑轨树 |
| 24 | [Echo](#r24) | 用空载与承重运动相减辨识身体 |
| 25 | [Crossdrive](#r25) | 所有承重轴同时运动时校准末轴 |
| 26 | [Odometer](#r26) | 边搬运边校准非线性传动 |
| 27 | [Screw](#r27) | 从负载反应恢复空间关节 |
| 28 | [Warrant](#r28) | 任务决定还需要多少信息 |
| 29 | [Tare](#r29) | 用电机读数区分接货与拉力 |
| 30 | [Unfold](#r30) | 在运动方向缺失时恢复身体模型 |
| 31 | [Turn](#r31) | 在惯量尚未辨明时完成任意转向 |
| 32 | [Prefix](#r32) | 真机搬运记录中的早期质量估计 |
| 33 | [Transfer](#r33) | 借正常交接辨识支撑结构 |
| 34 | [Horizon](#r34) | 局部预测相同，整体风险不同 |
| 35 | [KineTape](#r35) | 多机器人反事实仿真与精确调度 |
| 36 | [Budget](#r36) | 在行程约束下证明补测必要性 |
| 37 | [Plumb](#r37) | 从电机惯性恢复三维运动 |
| 38 | [Relay](#r38) | 弹簧网格的稳定辨识与损伤定位 |
| 39 | [Ripple](#r39) | 用力矩驱动发现可并行工作的关节 |
| 40 | [Glide](#r40) | 运动中锁定后续开环指令 |
| 41 | [Ask](#r41) | 主动选择下一次测量 |
| 42 | [Tray](#r42) | 视觉不可用时追踪滑移 |
| 43 | [Order](#r43) | 辨认承重路径的关节顺序 |
| 44 | [Carried](#r44) | 持续承重时测量支撑刚度 |
| 45 | [Transport](#r45) | 为不同载荷规划共同轨迹 |
| 46 | [Keel](#r46) | 用一次转动估计传动比 |
| 47 | [Bitlab](#r47) | 抗错误的二元决策 |
| 48 | [Orbit](#r48) | 同一身体不同目标的停止时机 |
| 49 | [Lift](#r49) | 从点云到陌生机械臂首次搬运 |
| 50 | [Stranger](#r50) | 乱序标记下的关节树恢复 |
| 51 | [Nameless](#r51) | 用三帧不完整观测重建身体 |
| 52 | [Bough](#r52) | 由分支位置安排多任务动作 |
| 53 | [Fulcrum](#r53) | 选择能区分传动的倾斜方向 |
| 54 | [Compass](#r54) | 负载滑移后的改道时机 |
| 55 | [Swivel](#r55) | 接货后识别隐藏传动关系 |
| 56 | [Wrist](#r56) | 推断手腕转轴的先后顺序 |
| 57 | [Choice](#r57) | 交接后重选承重点 |
| 58 | [Moment](#r58) | 重力改变后的保持力预测 |
| 59 | [Probe](#r59) | 聚合观测下的车队限速定位 |
| 60 | [Snapshot](#r60) | 单次测距的分布式制动决策 |
| 61 | [Arbor](#r61) | 从记录中识别同轴结构 |
| 62 | [Fingertip](#r62) | 单点运动恢复关节顺序 |
| 63 | [Reach](#r63) | 缩短首次辨识的运动路程 |

</details>

<a id="r01"></a>

## 01 · Tempo · 只剩一台电机，还能三维转向吗？

**48 台陌生仿真机器全部完成三维转向，六个飞轮都回到了原角度。** 机器人只读了 6 至 11 次姿态。双轮实验中，同样转 90°，轴线夹角为 45° 时用时 95 秒，89° 时用时 1,562 秒，垂直时无法完成。

[交互回放](https://artificialzeng.github.io/KineTape/results/tempo.html?lang=zh) · [研究说明](docs/tempo.zh-CN.md) · [推导与边界](tempo/THEORY.md) · [控制器](tempo/solo.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/tempo-1) · [English](tempo/README.md)

[![只剩一台电机，借被动轮完成三维转向并让全部飞轮归位](docs/tempo.png)](https://artificialzeng.github.io/KineTape/results/tempo.html?lang=zh)

<a id="r02"></a>

## 02 · Blink · 还不知道谁坏了，能继续行动吗？

**48 台陌生仿真机器中，47 台在两种断电测试中都完成了转向。** 同样允许最多五次额外观测，反复纠偏的对照为 1 台。60 次成功发生在仍有多种故障解释时。关键在于找到所有解释都认可的一对可用电机。

[交互回放](https://artificialzeng.github.io/KineTape/results/blink.html?lang=zh) · [研究说明](docs/blink.zh-CN.md) · [推导与边界](blink/THEORY.md) · [控制器](blink/select.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/blink-1) · [English](blink/README.md)

[![电机途中断电，机器人如何判断已经知道得够多](docs/blink.png)](https://artificialzeng.github.io/KineTape/results/blink.html?lang=zh)

<a id="r03"></a>

## 03 · Chorus · 一段指令，57 种电机组合

六个电机中只要有两个或更多工作，同一段指令就能让理想飞轮系统转向 37° 并复位飞轮。**每个工作电机的恒定增益允许偏差 ±1%，最终误差上界为 0.130°。** 在独立的陌生身体仿真中，76/96 台用各自的一套指令通过全部七种状态。

[交互回放](https://artificialzeng.github.io/KineTape/results/chorus.html?lang=zh) · [研究说明](docs/chorus.zh-CN.md) · [推导与边界](chorus/THEORY.md) · [控制器](chorus/words.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/chorus-1) · [English](chorus/README.md)

[![一段动作兼容多种故障，并给出理想飞轮的误差上界](docs/chorus.png)](https://artificialzeng.github.io/KineTape/results/chorus.html?lang=zh)

<a id="r04"></a>

## 04 · Drift · 向目标走一步，找出失灵的电机

**96 台陌生仿真机器人中，87 台在七种状态下全部完成四个目标。** 自由漂浮，无支点和故障通知。等待后规划、用三个路点兼顾七种状态、测完仍按正常身体规划，三种对照各有 0 台全部通过。始终主动测量同样通过 87 台。

[交互回放](https://artificialzeng.github.io/KineTape/results/drift.html?lang=zh) · [研究说明](docs/drift.zh-CN.md) · [推导与边界](drift/THEORY.md) · [控制器](drift/control.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/drift-1) · [English](drift/README.md)

[![用任务动作识别未告知的故障，更新陌生身体的模型并继续转向](docs/drift.png)](https://artificialzeng.github.io/KineTape/results/drift.html?lang=zh)

<a id="r05"></a>

## 05 · Chord · 一台电机即将断电，机器人只试一次

**144 台陌生仿真机器人中，126 台在单台电机断电后完成转向。** 提前告知断电端口，执行中没有反馈。按电机仍通电规划时通过 45 台。另测带载搬运，提前推演通过 109/128，随机策略通过 90/128。

[交互回放](https://artificialzeng.github.io/KineTape/results/chord.html?lang=zh) · [研究说明](docs/chord.zh-CN.md) · [推导与边界](chord/THEORY.md) · [控制器](chord/outage.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/chord-1) · [English](chord/README.md)

[![用正常运动建立身体仿真器，预演电机断电后的首次动作](docs/chord.png)](https://artificialzeng.github.io/KineTape/results/chord.html?lang=zh)

<a id="r06"></a>

## 06 · Orbital · 看不见货物，往哪儿动才能知道它在哪？

**96 台新仿真机器人中，91 台横向运动时定位更准。** 两组指令等幅，径向误差中位数从 4.434 降到 0.695 毫米。另测串联身体的交付，按模型选向通过 89/128，随机方向通过 102/128。

[交互回放](https://artificialzeng.github.io/KineTape/results/orbital.html?lang=zh) · [研究说明](docs/orbital.zh-CN.md) · [推导与边界](orbital/THEORY.md) · [控制器](orbital/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/orbital-1) · [English](orbital/README.md)

[![用机体反冲重建隐藏的三维载荷轨迹，选择有助定位的动作](docs/orbital.png)](https://artificialzeng.github.io/KineTape/results/orbital.html?lang=zh)

<a id="r07"></a>

## 07 · Skate · 货物悄悄滑动，机器人能自己纠正吗？

**六倍加速度噪声，两次隐蔽变化。** 96 台陌生串联仿真机器人中，89 台送准并保持在 1 毫米内。上一版 Pivot 为 25 台。另测渐变载荷，多尺度方法通过 42/64，仍有 13 台误报完成。

[交互回放](https://artificialzeng.github.io/KineTape/results/skate.html?lang=zh) · [研究说明](docs/skate.zh-CN.md) · [推导与边界](skate/THEORY.md) · [控制器](skate/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/skate-1) · [English](skate/README.md)

[![自主选择单向支撑，在搬运时重建隐藏的载荷变化](docs/skate.png)](https://artificialzeng.github.io/KineTape/results/skate.html?lang=zh)

<a id="r08"></a>

## 08 · Pivot · 身体读数相同，货物为什么到了不同位置？

**两台仿真机器可以有完全相同的机身和关节读数，货物位移却不同。** 给机身一个允许自由转动的支点，无需测量支撑力。64 对机器有 59 对同时辨识正确。另有 96 台在末端接货，94 台送准至 1 毫米。六倍噪声下仅 14/32。

[交互回放](https://artificialzeng.github.io/KineTape/results/pivot.html?lang=zh) · [研究说明](docs/pivot.zh-CN.md) · [推导与边界](pivot/THEORY.md) · [控制器](pivot/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/pivot-1) · [English](pivot/README.md)

[![证明自由漂浮时的辨识极限，用一个支点恢复关节轴线](docs/pivot.png)](https://artificialzeng.github.io/KineTape/results/pivot.html?lang=zh)

<a id="r09"></a>

## 09 · Weave · 换个抓点，能测出载荷占比吗？

**64 台串联仿真机器人，前 0.91 秒使用相同的电机指令。** 抓在末端时，0 台通过载荷辨识。向内移一节后有 23 台通过，靠近基座时有 53 台通过，43 台最终送准。另有 200 台测试单次接货与隐藏滑移。

[交互回放](https://artificialzeng.github.io/KineTape/results/weave.html?lang=zh) · [研究说明](docs/weave.zh-CN.md) · [推导与边界](weave/THEORY.md) · [控制器](weave/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/weave-1) · [English](weave/README.md)

[![从联动推断身体，选择让载荷可辨识的抓点](docs/weave.png)](https://artificialzeng.github.io/KineTape/results/weave.html?lang=zh)

<a id="r10"></a>

## 10 · Recoil · 看不见货物，能察觉它滑动吗？

**96 台仿真机器人全部认对关节树和承重路径**。货物滑动 9 毫米后，56 台凭反冲把货物送到 1 毫米内并正确报完成，刚性估计组为 0 台。新一批 80 台中，原位校正将首次定位误差中位数从 0.539 降到 0.139 毫米。

[交互回放](https://artificialzeng.github.io/KineTape/results/recoil.html?lang=zh) · [研究说明](docs/recoil.zh-CN.md) · [推导与边界](recoil/THEORY.md) · [控制器](recoil/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/recoil-1) · [English](recoil/README.md)

[![从三维反冲推断关节树，察觉货物滑移](docs/recoil.png)](https://artificialzeng.github.io/KineTape/results/recoil.html?lang=zh)

<a id="r11"></a>

## 11 · Regrasp · 只换一次手，能认出自己的身体吗？

只用一件货物，最多换手一次。常规组 **39/40 组链式机构**全部完成首次搬运、转向和每个新支点的无反馈测试。另行导出的模型在改变载荷后的随机指令预测中通过 198/200。限平面仿真。

[交互回放](https://artificialzeng.github.io/KineTape/results/regrasp.html?lang=zh) · [研究说明](docs/regrasp.zh-CN.md) · [推导与边界](regrasp/THEORY.md) · [控制器](regrasp/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/regrasp-1) · [English](regrasp/README.md)

[![用一次换手辨识身体，预测未用过的承重位置](docs/regrasp.png)](https://artificialzeng.github.io/KineTape/results/regrasp.html?lang=zh)

<a id="r12"></a>

## 12 · Preload · 提前装一次配重，能省多少次装卸？

原先最费装卸的仿真接收端从 49 轮降到 1 轮，48 台机器的中位数从 2 轮降到 1 轮。**新样本中，32 组有 29 组的五台机器全部通过**。提前装载提供了新的测量机会，需要外部装载站。

[交互回放](https://artificialzeng.github.io/KineTape/results/preload.html?lang=zh) · [研究说明](docs/preload.zh-CN.md) · [推导与边界](preload/THEORY.md) · [控制器](preload/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/preload-1) · [English](preload/README.md)

[![提前装载一次，辨识身体并搬运货物](docs/preload.png)](https://artificialzeng.github.io/KineTape/results/preload.html?lang=zh)

<a id="r13"></a>

## 13 · Ballast · 同一串指令，两台机器都能送准吗？

配重引起的相对承重变化匹配时，**48 台只接收指令的仿真机器有 46 台完成全程**。换成与反馈端相同的配重公斤数，照搬指令为 0/48。允许接收端本机重规划并增加装卸预算后恢复至 46/48。

[交互回放](https://artificialzeng.github.io/KineTape/results/ballast.html?lang=zh) · [研究说明](docs/ballast.zh-CN.md) · [推导与边界](ballast/THEORY.md) · [控制器](ballast/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/ballast-1) · [English](ballast/README.md)

[![借承重变化消除尺度歧义，两台机器共用指令](docs/ballast.png)](https://artificialzeng.github.io/KineTape/results/ballast.html?lang=zh)

<a id="r14"></a>

## 14 · Overlap · 交出一件货物，能看出另一件变轻了吗？

接货之前关掉加速度计。用两件货物同时承载时的重心位置，估计一件货物离开时另一件少了多少质量。常规隐藏减重组 **94/96 台完成全程**。两个安装点重合时 32 台全部拒绝辨识。

[交互回放](https://artificialzeng.github.io/KineTape/results/overlap.html?lang=zh) · [研究说明](docs/overlap.zh-CN.md) · [推导与边界](overlap/THEORY.md) · [控制器](overlap/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/ballast-1) · [English](overlap/README.md)

[![从双载交接恢复身体尺度，识别隐藏减重](docs/overlap.png)](https://artificialzeng.github.io/KineTape/results/overlap.html?lang=zh)

<a id="r15"></a>

## 15 · Prism · 搬得近一点，还需要测量吗？

常规噪声下，64 台同端接货的仿真机器搬运 20 毫米时都请求 3 比特的辅助读数，搬运 2 毫米时都跳过补测。**64 台两项任务全部完成。** 对端机器的回传量从 5 比特降到 2 比特。每次补测需另一节连杆上的加速度计采集 2,798 帧，位数只计算回传码。

[切换目标距离](https://artificialzeng.github.io/KineTape/results/prism.html?lang=zh) · [研究说明](docs/prism.zh-CN.md) · [推导与边界](prism/THEORY.md) · [控制器](prism/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/prism-1) · [English](prism/README.md)

[![由任务精度决定身体还需要测多少](docs/prism.png)](https://artificialzeng.github.io/KineTape/results/prism.html?lang=zh)

<a id="r16"></a>

## 16 · Wake · 四台机器，空载时的读数完全相同

同一组四台仿真机器在空载时无法区分。接货后只允许补开一种传感器，提前固定通道就必有一台无法达到 1 毫米精度。**Wake 先看机械反应再选通道，常规噪声下 31/32 组四台全部完成，强噪声下 12/20 组全部完成。** 这里的提前选择上限来自限定机构的数学推导。

[切换传感器与回放](https://artificialzeng.github.io/KineTape/results/wake.html?lang=zh) · [研究说明](docs/wake.zh-CN.md) · [推导与边界](wake/THEORY.md) · [控制器](wake/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/wake-1) · [English](wake/README.md)

[![接货后凭机械反应判断该用哪种传感器](docs/wake.png)](https://artificialzeng.github.io/KineTape/results/wake.html?lang=zh)

<a id="r17"></a>

## 17 · Beam · 如何让开关在到达目标时触发？

两台内部读数几乎相同的机器共用一条动作轨迹。机器人把可能的质量比依次映射到货物送达的时刻。**常规噪声下，对端组 64 台仿真机器在开关触发时都距目标不到 1 毫米，30/32 对完成全程。** 相比每 10 毫秒读取，开关读取次数中位数从 187.5 次降至 25.5 次。强噪声组完成 11/20 对。

[轨迹与读取时刻](https://artificialzeng.github.io/KineTape/results/beam.html?lang=zh) · [研究说明](docs/beam.zh-CN.md) · [推导与边界](beam/THEORY.md) · [控制器](beam/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/beam-1) · [English](beam/README.md)

[![让搬运动作决定机内开关何时触发](docs/beam.png)](https://artificialzeng.github.io/KineTape/results/beam.html?lang=zh)

<a id="r18"></a>

## 18 · Keystone · 最后 0.90 秒，动一下还是等一等？

加速度计和机内开关停用后，机器人只用朝向和滑轨读数更新身体估计。**强噪声下，完整任务从 Beam 的 36/60 组提高到 45/60 组。**在 75 台进入执行的机器上，转向循环从 237 次降至 171 次。只修位置的版本通过 46 组，用了 234 次循环。常规噪声下五种方法均通过 92/96 组。

[轨迹对照](https://artificialzeng.github.io/KineTape/results/keystone.html?lang=zh) · [研究说明](docs/keystone.zh-CN.md) · [推导与边界](keystone/THEORY.md) · [控制器](keystone/policy.py) · [原始数据](https://github.com/ArtificialZeng/KineTape/releases/tag/keystone-1) · [English](keystone/README.md)

[![停用测量开关后，靠转向动作继续辨识和纠偏](docs/keystone.png)](https://artificialzeng.github.io/KineTape/results/keystone.html?lang=zh)

<a id="r19"></a>

## 19 · Sounding · 只准测一次，机器人该怎样摆动身体？

同一只加速度计装在不同连杆上，决定了机器能否从内部运动恢复真实尺度。它第一次接货时辨识机械树、传感器位置和质量关系，再决定是否需要一次测距。**64 对自由漂浮的仿真机器中，主动选姿态完成 61 对，随机姿态完成 44 对。** 换到其他连杆后，全部跳过测距，完成 63 对。

[交互实验](https://artificialzeng.github.io/KineTape/results/sounding.html?lang=zh) · [研究说明](docs/sounding.zh-CN.md) · [推导与反例](sounding/THEORY.md) · [控制器](sounding/policy.py) · [原始数据](https://github.com/ArtificialZeng/KineTape/releases/tag/sounding-1) · [English](sounding/README.md)

[![第一次接货时，自己决定要不要测、怎么测](docs/sounding.png)](https://artificialzeng.github.io/KineTape/results/sounding.html?lang=zh)

<a id="r20"></a>

## 20 · Cove · 接货第一帧起，货物能一直留在通道里吗？

从接货瞬间开始，货物到指定路线的距离不得超过 20 毫米。机器人在搬运中辨识身体，按需测距一次。**常规噪声下，对端传感器组完成 18/32 对，旧选姿态规则为 0/32 对。** 直接沿中心线选点同样完成 18 对。强噪声下主方法只完成 5/20 对。

[轨迹对照](https://artificialzeng.github.io/KineTape/results/cove.html?lang=zh) · [研究说明](docs/cove.zh-CN.md) · [推导与边界](cove/THEORY.md) · [控制器](cove/policy.py) · [原始数据](https://github.com/ArtificialZeng/KineTape/releases/tag/cove-1) · [English](cove/README.md)

[![边搬运边辨识身体，算出一次测距的精度极限](docs/cove.png)](https://artificialzeng.github.io/KineTape/results/cove.html?lang=zh)

<a id="r21"></a>

## 21 · Moor · 机身转动，货物留在原地

给两台质量、行程不同的机器发同样的指令，连主动试探都可能分不出它们。它们却能从接货前后的运动，学到同一个货物位移规律。**常规组 96 个任务中，逐时补偿完成 90 个，平滑插值完成 2 个，实时反馈完成 89 个。** 任务要求机身自由转向时，货物在世界坐标中的偏移不超过接货半径的 1%。十倍噪声下完成 27/64。

[交互实验](https://artificialzeng.github.io/KineTape/results/moor.html?lang=zh) · [研究说明](docs/moor.zh-CN.md) · [推导与反例](moor/THEORY.md) · [控制器](moor/policy.py) · [原始数据](https://github.com/ArtificialZeng/KineTape/releases/tag/moor-1) · [English](moor/README.md)

[![分不清质量时，哪些任务仍然能做？](docs/moor.png)](https://artificialzeng.github.io/KineTape/results/moor.html?lang=zh)

<a id="r22"></a>

## 22 · Catfall · 没有转向电机，怎样带着货物转身？

底座没有电机。机器人在运动中接货，只读位置，找出哪些滑轨在承重，再用其他支路转向。**常规组 128 台仿真机器全部认对接货时刻、端口和结构，126 台完成转向并把货物偏移控制在 5 毫米内**。允许承重电机相互抵消的对照组有 104 台通过。十倍噪声下，新方法完成 33/64。

[交互实验](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=zh) · [研究说明](docs/catfall.zh-CN.md) · [推导与反例](catfall/THEORY.md) · [控制器](catfall/policy.py) · [原始数据](https://github.com/ArtificialZeng/KineTape/releases/tag/catfall-1) · [English](catfall/README.md) · [自由漂移附录](docs/afloat.zh-CN.md)

[![靠位置辨识身体，用空载支路转向](docs/catfall.png)](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=zh)

<a id="r23"></a>

## 23 · Spindle · 转身接货时，认出自己的身体

只测一个转轴的力矩，利用接货前后的变化，恢复分支结构、滑轨方向、行程和相对质量。**低噪声下，256 台新仿真机器全部认对结构并送达**。认清结构就动手会有 21 台超差。噪声提高 40 倍后，原判据全部暂缓，采用局部误差估计的新方法在另 128 台中完成 121 台。适用于有公共滑轨、精确跟踪指令的平面机构。

[交互实验](https://artificialzeng.github.io/KineTape/results/spindle.html?lang=zh) · [研究说明](docs/spindle.zh-CN.md) · [推导与反例](spindle/THEORY.md) · [控制器](spindle/policy.py) · [原始数据](https://github.com/ArtificialZeng/KineTape/releases/tag/spindle-1) · [English](spindle/README.md)

[![从一条基座力矩曲线恢复整棵滑轨树](docs/spindle.png)](https://artificialzeng.github.io/KineTape/results/spindle.html?lang=zh)

<a id="r24"></a>

## 24 · Echo · 让空载与承重的运动重合

在相同测量时长内，机器人主动重现接货前的运动，减小未知干扰对身体辨识的影响。**多轴耦合干扰下，32 台新仿真机器送达 30 台**。重放指令和八阶加性多项式均为 0 台。无额外干扰时，主动与重放均为 15/16。80 台新机器中有 2 次执行超差，4 次未执行。

[交互实验](https://artificialzeng.github.io/KineTape/results/echo.html?lang=zh) · [研究说明](docs/echo.zh-CN.md) · [数学推导](echo/THEORY.md) · [控制器](echo/policy.py) · [原始数据](https://github.com/ArtificialZeng/KineTape/releases/tag/echo-1) · [English](echo/README.md)

[![用空载与承重运动相减辨识身体](docs/echo.png)](https://artificialzeng.github.io/KineTape/results/echo.html?lang=zh)

<a id="r25"></a>

## 25 · Crossdrive · 最后一根轴，靠谁来校准？

每根承重轴都有未知的非线性传动。机器人用轴间耦合同时推断传动比，沿途改写动作。**三转轴组 22/36 对、混合组 20/24 对双机达标**，上一版逐轴法分别为 0 对和 3 对。第一组 35 对可排除共用末轴终点。两组合计 8 次执行超差。

[交互实验](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=zh) · [研究说明](docs/crossdrive.zh-CN.md) · [推导与反例](crossdrive/THEORY.md) · [控制器](crossdrive/policy.py) · [原始数据](https://github.com/ArtificialZeng/KineTape/releases/tag/crossdrive-1) · [English](crossdrive/README.md)

[![所有承重轴同时运动时校准末轴](docs/crossdrive.png)](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=zh)

<a id="r26"></a>

## 26 · Odometer · 初始读数完全一样，为什么必须走不同的距离？

两台仿真机器接货时的读数和目标完全一样。48 对三转轴机器中，每一对都能排除所有共用电机终点。**沿途估计传动比并修正动作，41/48 对双机达标**。走同样的路却保留原终点，0/48 对达标。换用 6 至 8 根承重轴和另一类传动曲线，22/24 对达标。共用终点下界仅适用于第一组。

[拖动共用终点](https://artificialzeng.github.io/KineTape/results/odometer.html?lang=zh) · [研究说明](docs/odometer.zh-CN.md) · [数学推导](odometer/THEORY.md) · [代码](odometer/policy.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/odometer-1) · [English](odometer/README.md)

[![同一目标需要不同的电机终点](docs/odometer.png)](https://artificialzeng.github.io/KineTape/results/odometer.html?lang=zh)

<a id="r27"></a>

## 27 · Screw · 第一次搬运，识别自己的关节

两台机器零位读数相同，目标相同，正确指令却互不相容。向目标迈出同一步，它们各自认出了关节顺序。另在 120 台陌生仿真身体上，系统认对 662 个滑动、转动和螺旋关节，送达 120 台。穷举目标直接执行的方案送达 108 台。页面也收录了高噪声失败与两轮改进。

[交换指令，查看 372 次仿真](https://artificialzeng.github.io/KineTape/results/screw.html?lang=zh) · [研究说明](docs/screw.zh-CN.md) · [数学证明](screw/THEORY.md) · [测量记录](https://github.com/ArtificialZeng/KineTape/releases/tag/screw-1) · [English](screw/README.md)

[![零位观测相同，第一次承重运动揭示不同的关节顺序](docs/screw.png)](https://artificialzeng.github.io/KineTape/results/screw.html?lang=zh)

<a id="r28"></a>

## 28 · Warrant · 换一个目标，还需要多学一步吗？

同一台陌生机器人，同样的起始读数。主测 72 台中有 71 台在近目标下保留多种关节顺序直接完成任务，在远目标下多做一次承重测量。查看 132 台身体的成对实验、过度保守的失败案例，以及何时必须获取新信息的数学证明。

[拖动容差检查指令](https://artificialzeng.github.io/KineTape/results/warrant.html?lang=zh) · [研究说明](docs/warrant.zh-CN.md) · [推导](warrant/THEORY.md) · [测量与复核](https://github.com/ArtificialZeng/KineTape/releases/tag/warrant-1) · [English](warrant/README.md)

[![同一台机器人，近目标保留 120 种顺序，远目标只保留一种](docs/warrant.png)](https://artificialzeng.github.io/KineTape/results/warrant.html?lang=zh)

<a id="r29"></a>

## 29 · Tare · 一样沉，机器人怎么知道自己接到了货？

接上重物和受到等重拉力，静止时的受力完全一样。运动能揭示惯性差异。隐藏电机增益、只给自身指令和位置速度读数后，60 台仿真机器中，48 台把物体送到 1 毫米、0.5° 以内，3 台执行超差，9 台放弃。60 次只有拉力的对照都没有误报。

[逐对回放 160 对实验](https://artificialzeng.github.io/KineTape/results/tare.html?lang=zh) · [研究说明](docs/tare.zh-CN.md) · [推导](tare/THEORY.md) · [原始测量](https://github.com/ArtificialZeng/KineTape/releases/tag/tare-1) · [English](tare/README.md)

[![对比有货和只有拉力时的运动记录，回放交付动作](docs/tare.png)](https://artificialzeng.github.io/KineTape/results/tare.html?lang=zh)

<a id="r30"></a>

## 30 · Unfold · 机器人何时能相信自己的身体模型？

第一次接货，机器人自己推断承重关节和物理参数，生成动作。**奇异组 33/36、普通组 34/36** 在 1 毫米和 0.5° 内完成仿真交付。逐台查看 9 次补测和 1 次误判。事后只调整决策阈值，也能复现全部接受和拒绝决定。

[逐台回放](https://artificialzeng.github.io/KineTape/results/unfold.html?lang=zh) · [研究说明](docs/unfold.zh-CN.md) · [控制器](unfold/contest.py) · [公式推导](unfold/THEORY.md) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/unfold-1) · [English](unfold/README.md)

[![机器人在一次搬运中决定补测还是执行](docs/unfold.png)](https://artificialzeng.github.io/KineTape/results/unfold.html?lang=zh)

<a id="r31"></a>

## 31 · Turn · 少知道一个惯量参数，仍能转向任意方向

在六维驱动的自由刚体仿真里，静止承重后再测两次起步响应，就能为读数相同的物体规划共同轨迹。36 组转向任务中，最短转向在两件物体上同时通过 2 组，分段转向通过 36 组。代价是转动路程更长。

[切换物体和视角](https://artificialzeng.github.io/KineTape/results/turn.html?lang=zh) · [中文说明](docs/turn.zh-CN.md) · [数学推导](turn/THEORY.md) · [14 页研究稿](turn/action-and-prediction.pdf) · [复现](turn/README.md)

[![少知道一个惯量参数，仍能转向任意方向](docs/turn.png)](https://artificialzeng.github.io/KineTape/results/turn.html?lang=zh)

<a id="r32"></a>

## 32 · Prefix · 拿起物体的途中，何时知道它有多重？

使用两条标定记录，在 32 条去重的 Franka 真机记录中，进度 55% 时质量平均绝对误差为 26.25 克。查看一次错误的提前判断，以及它后来怎样答对了另一个问题。离线回放，未下发控制指令。

[回放真机记录](https://artificialzeng.github.io/KineTape/results/prefix.html?lang=zh) · [研究说明](docs/prefix.zh-CN.md) · [推导](prefix/METHOD.md) · [数据审计](prefix/sensitivity.json)

[![300 克抓举中的提前误判](docs/prefix.png)](https://artificialzeng.github.io/KineTape/results/prefix.html?lang=zh)

<a id="r33"></a>

## 33 · Transfer · 只完成一次正常交接，机器能从中学到什么？

同样三种运动曲线、同样的指令行程，不额外停下来标定。相邻同步、随机分配、相邻错开三组都完成了第一次交接，但随后四个支点抬升刚板，全程达标数依次为 **0/48、28/48、48/48**。另一批 48 台模拟平台只保证下一步所需的信息，仍全部达标，较完整辨识少做 2.81% 的总正机械功。

[双画面互动实验](https://artificialzeng.github.io/KineTape/results/transfer.html?lang=zh) · [中文解读](docs/transfer.zh-CN.md) · [六页英文稿](transfer/one-transfer.pdf) · [数学证明](transfer/STUDY.md) · [实验源码和数据](transfer/README.md)

[![相同行程下的两种交接](docs/transfer.png)](https://artificialzeng.github.io/KineTape/results/transfer.html?lang=zh)

<a id="r34"></a>

## 34 · Horizon · 局部预测完全相同，整队接触风险可以相差多少？

64 辆车在一条车道上行驶。两个世界中，每个连续八车窗口的联合制动延迟分布都相同。整队发生首次接触的概率却分别为 **1/9 与 9/9**。研究给出达到上限的构造、两次最大流求风险区间的方法，以及干预名额受限时的最坏决策损失。

[互动实验](results/local-risk.html) · [中文解读](docs/local-risk.zh-CN.md) · [英文研究稿 PDF](horizon/local-risk.pdf) · [十路分工与源码](horizon/README.md)

[![两个局部预测一致的世界](docs/local-risk.png)](results/local-risk.html)

<a id="r35"></a>

## 35 · KineTape · 多机器人反事实仿真与精确调度

局部轨迹可以由多种不同指令组合复用。在一个固定的 64 车场景中，4,016 字节的结果表支持重新派单。动力学、初始状态、动作菜单和时限需要保持不变。

[重新派单](https://artificialzeng.github.io/KineTape/results/dispatch.html) · [Rust 与 WebAssembly](https://artificialzeng.github.io/KineTape/results/lab.html) · [MuJoCo 回放](https://artificialzeng.github.io/KineTape/results/replay.html) · [计算约定](docs/contract.md) · [安装与证据](#engine)

[![修改车队目标](docs/dispatch.png)](results/dispatch.html)

<a id="r36"></a>

## 36 · Budget · 同一个目标，什么时候必须再测一次

静止承重后测过两个独立方向，目标恰好是绕未知轴转 30°。若要求所有相容物体共用一条精确轨迹，连续自由旋转的最短累计转角约为 143.875°。允许转 150° 就可以出发，限制为 90° 则必须补测。

[改变行程上限](https://artificialzeng.github.io/KineTape/results/budget.html?lang=zh) · [中文说明](docs/budget.zh-CN.md) · [推导](budget/THEORY.md) · [19 页研究稿](budget/knowledge-and-motion.pdf) · [复现](budget/README.md)

[![同一个目标，什么时候必须再测一次](docs/budget.png)](https://artificialzeng.github.io/KineTape/results/budget.html?lang=zh)

<a id="r37"></a>

## 37 · Plumb · 只读电机，能推断自己的身体吗？

一台仿真机器接上未知重物，靠电机读数推断关节和三维运动规律。常规组 100 台中，82 台决定执行并举升达标，72 台能预测对全部 12 个未见姿态。加噪组仅 6/40 台执行达标。查看六轴精确实例和增加慢动作的配对实验。

[拖动电机查看预测](https://artificialzeng.github.io/KineTape/results/plumb.html?lang=zh) · [研究说明](docs/plumb.zh-CN.md) · [推导](plumb/THEORY.md) · [原始测量](https://github.com/ArtificialZeng/KineTape/releases/tag/plumb-1) · [English](plumb/README.md)

[![调节辨识出的运动模型并对比隐藏的真值](docs/plumb.png)](https://artificialzeng.github.io/KineTape/results/plumb.html?lang=zh)

<a id="r38"></a>

## 38 · Relay · 四次探测学会托举，两次探测找回平衡

在二维近邻弹簧网格上，三次整面探测足以无噪声识别，四次才能让最坏误差放大倍数不随尺寸增长。另有 24 台仿真平台发生接地漂移和连接松动。在松动连接互不共用端点的条件下，两次空载探测找到了全部 544 条松动连接。三次交接的综合达标数从 0/24 提高到 24/24。

[离线互动回放](https://artificialzeng.github.io/KineTape/results/relay.html) · [中文解读](docs/relay.zh-CN.md) · [英文研究稿 PDF](relay/relay.pdf) · [数学证明](relay/PROOF.md) · [实验源码与数据](relay/README.md)

[![受损后重新标定](docs/relay.png)](https://artificialzeng.github.io/KineTape/results/relay.html)

<a id="r39"></a>

## 39 · Ripple · 第一次伸手，能认出自己的身体吗？

从第一步开始只用力矩驱动。机器人跟踪托盘上的一个点，结合电机读数判断哪些关节能同时工作。35 具仿真身体中有 31 具完成双任务，按耦合强弱分工完成 21 具，随机分工完成 9 具。回放里有一例认错了树却成功，另一例认对了树却拒绝执行。

[交互回放](https://artificialzeng.github.io/KineTape/results/ripple.html?lang=zh) · [研究说明](docs/ripple.zh-CN.md) · [判断信息是否足够](ripple/THEORY.md) · [测量包](https://github.com/ArtificialZeng/KineTape/releases/tag/ripple-1) · [English](ripple/README.md)

[![力矩驱动与并行任务](docs/ripple.png)](https://artificialzeng.github.io/KineTape/results/ripple.html?lang=zh)

<a id="r40"></a>

## 40 · Glide · 还在运动，就断开反馈

机器人第一次接触陌生身体，运动中一次锁定最后 950 毫秒的全部指令。主组仿真 48 次通过，速度扰动组 6 次通过、10 次拒绝。另给出所述理想模型下确定完整逆动力学的十次测量上界与下界。

[查看轨迹](https://artificialzeng.github.io/KineTape/results/glide.html?lang=zh) · [研究说明](docs/glide.zh-CN.md) · [数学证明](glide/THEORY.md) · [代码与数据](glide/README.md)

[撤掉速度传感器](docs/sweep.zh-CN.md) · [同轨迹三种预测对照](https://artificialzeng.github.io/KineTape/results/sweep.html?lang=zh) · 主组 32 次里 31 次通过，压力组有一次力误差合格但末端偏了 11.7 毫米。

[![还在运动，就断开反馈](docs/glide.png)](https://artificialzeng.github.io/KineTape/results/glide.html?lang=zh)

<a id="r41"></a>

## 41 · Ask · 测完第一根弹簧，下一根测哪里？

在一类有八个位置的承重平台上，机器根据读数改变下一步运动，最坏测 **2** 项就能选好支点，任何固定顺序最坏都要测 **9** 项。撤掉标定过的备用方案，有时选好了还要测第 **3** 项才能算出前馈力。另在 48 个随机网格仿真中，主动改序比同样允许早停的固定顺序少测 13.50%，两组都完成全部抬升。

[互动实验](https://artificialzeng.github.io/KineTape/results/ask.html?lang=zh) · [哪一次测量省不掉](https://artificialzeng.github.io/KineTape/results/ask.html?lang=zh#third) · [中文研究说明](docs/ask.zh-CN.md) · [推导](ask/THEORY.md) · [源码与数据](ask/README.md)

[![读取公共支点，动态选择下一根弹簧](docs/ask.png)](https://artificialzeng.github.io/KineTape/results/ask.html?lang=zh)

<a id="r42"></a>

## 42 · Tray · 看不见的滑移

陌生机械臂用带噪关节读数搬运托盘上的自由箱体。21 个场景各测三种受扰情况。持续检查通过 62/63，追加的最后时刻补偿通过 63/63。可以逐帧查看物体实际轨迹和唯一一次漏判。

[回放 63 条记录](https://artificialzeng.github.io/KineTape/results/tray.html?lang=zh) · [中文说明](docs/tray.zh-CN.md) · [三页研究稿](tray/blind-transport.pdf) · [数学推导](tray/METHOD.md) · [完整对照](tray/watch_data/with_last.json)

[![看不见的滑移](docs/tray.png)](https://artificialzeng.github.io/KineTape/results/tray.html?lang=zh)

<a id="r43"></a>

## 43 · Order · 关节顺序还没弄清，货能送到吗？

30 台陌生仿真机器都找对了承重顺序，**27 台在 1 毫米、0.5° 内完成交付**。旧方法完成 16 台，只提高连边阈值就能完成 26 台。另测 36 台更难的机器，省去 13 次补测，保住了原有的 18 次成功交付。逐台查看机器人如何应对几种都说得通的身体结构。

[逐台回放](https://artificialzeng.github.io/KineTape/results/order.html?lang=zh) · [研究说明](docs/order.zh-CN.md) · [控制器](order/agent.py) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/order-1) · [English](order/README.md)

[![同一次接货中的多种顺序和替代动作](docs/order.png)](https://artificialzeng.github.io/KineTape/results/order.html?lang=zh)

<a id="r44"></a>

## 44 · Carried · 托着刚板，能否同时辨认自己的身体？

让每个支点轮流承重，丢弃承重时的力读数。理想静态模型中，四次整面测量、三个高度即可稳定恢复整个近邻弹簧网格。带载仿真采用带正负位移的版本，48 台渐变平台全部达标。瞬间突变暴露了短暂失托，促成了两批新的停驻姿态实验。

[中英文互动实验](https://artificialzeng.github.io/KineTape/results/carried.html?lang=zh) · [中文解读](docs/carried.zh-CN.md) · [英文论文 PDF](carried/loaded.pdf) · [数学证明](carried/THEORY.md) · [源码与原始数据](carried/README.md)

[![带载辨识与突变实验](docs/carried.png)](https://artificialzeng.github.io/KineTape/results/carried.html?lang=zh)

<a id="r45"></a>

## 45 · Transport · 同样的读数，两件不同的载荷

一条陌生机械臂，先认识自己的身体，再搬起未知物体。静止承重和起步读数相同的两件物体，能否用同一组指令搬稳？只限制终点姿态与约束全路径都搬好了最初的 28 对物体。全路径方案的事前放行数由 21 提高到 28，两个难例还能构造出让旧指令超差的物体。

[切换动作](https://artificialzeng.github.io/KineTape/results/transport.html?lang=zh) · [中文说明](docs/transport.zh-CN.md) · [数学推导](transport/THEORY.md) · [11 页研究稿](transport/unknown-loads.pdf) · [复现](transport/README.md)

[![同样的读数，两件不同的载荷](docs/transport.png)](https://artificialzeng.github.io/KineTape/results/transport.html?lang=zh)

<a id="r46"></a>

## 46 · Keel · 转到哪里，就知道够了？

陌生机器自行选一个承重电机，在一次向前转动中推断每走一个单位会转多少度。规定运动、读数误差有界时，匀速组 93/100、变速组 37/40 在 0.5° 内完成。另一个只读编码器的三维搬运实验通过 9/20 对。逐次查看停止判断、放弃记录和补测后变差的动作。

[拖动读数回放](https://artificialzeng.github.io/KineTape/results/keel.html?lang=zh) · [研究说明](docs/keel.zh-CN.md) · [角度推导](keel/ANGLE.md) · [原始记录](https://github.com/ArtificialZeng/KineTape/releases/tag/keel-1) · [English](keel/README.md)

[![角度读数与可行电机增益范围](docs/keel.png)](https://artificialzeng.github.io/KineTape/results/keel.html?lang=zh)

<a id="r47"></a>

## 47 · Bitlab · 16 个是非问题，能否做对一次制动干预？

64 台车中至多一台被持续限速。只允许调度器给一台后车增加跟车距离。限定在预先给定的二元测量族和仿真条件内，即使任意三个回答传错，自适应提问最坏恰好需要 **16 次**。固定提问用完 24 个时段仍不够。

**允许每台后车自行判断时，只需一次测距。** 后车用自己刚收到的快慢指令选择阈值。在 27 组仿真参数里，这一个已知指令位使最优抗测距误差半径提高到原来的 5.11 倍。两种方法使用不同传感器，通信量不能直接换算。

[多车急停](results/one-snapshot.html) · [中央调度](results/one-bit.html) · [结论与边界](docs/one-bit.zh-CN.md) · [英文证明](bitlab/README.md) · [十路对照](studies/README.md)

![二元提问与制动干预](docs/one-bit.png)

<a id="r48"></a>

## 48 · Orbit · 同一具陌生身体，三个不同的出手时间

给机器人同一段探测记录，只改变要移动的点。16 具固定基座仿真身体全部给出了相同的结果，三个独立支路分别在第 5、8、10 次高层观测后出手。可以逐次查看它还缺什么信息，为什么选择等待。

[切换目标](https://artificialzeng.github.io/KineTape/results/orbit.html?lang=zh) · [研究说明](docs/orbit.zh-CN.md) · [次数证明](orbit/COUNT.md) · [八页研究稿](orbit/first-contact.pdf) · [代码与数据](orbit/README.md)

[![同一具陌生身体，三个不同的出手时间](docs/orbit.png)](https://artificialzeng.github.io/KineTape/results/orbit.html?lang=zh)

[五页研究稿](handoff/ten-measurements.pdf) · [怎样判断已经了解自己的身体？](docs/handoff.zh-CN.md) · 48 次配对仿真中，加入任务敏感度让执行后失败从 2 降到 0。完整通过仍为 27 次，拒绝从 19 增至 21 次。

<a id="r49"></a>

## 49 · Lift · 陌生机械臂的第一次搬运

从三组打乱的点云辨认身体，去接载，再决定是否需要多测一次。七种改造机械臂在最新 28 组仿真中，全部把两件不同的载荷送到指定位姿。关闭新增位姿检查也通过 28 组。前两批有四次超差和三次拒绝。

[切换 28 组任务](https://artificialzeng.github.io/KineTape/results/lift.html?lang=zh) · [中文说明](docs/lift.zh-CN.md) · [16 页研究稿](lift/first-lift.pdf) · [实验方案](lift/protocol.md) · [全部数据](lift/data)

[![陌生机械臂的第一次搬运](docs/lift.png)](https://artificialzeng.github.io/KineTape/results/lift.html?lang=zh)

<a id="r50"></a>

## 50 · Stranger · 第一次使用这副身体

给出目标坐标，打乱端口和标记编号。36 个模拟身体都在运动中两次取样后辨认出关节树和电机映射，只有 12 个已经能确定保持力。其余机器继续测量，最终全部通过关掉位置反馈后的 0.4 秒保持测试。另在位姿噪声放大十倍的停稳实验中，12 台里有 8 台拒绝执行。当前模型依赖精确编码器与质心位姿跟踪。

[三维回放](https://artificialzeng.github.io/KineTape/results/stranger.html?lang=zh) · [中文研究说明](docs/stranger.zh-CN.md) · [推导与反例](stranger/THEORY.md) · [源码和数据](stranger/README.md)

[![从十个乱序电机端口推断身体结构](docs/stranger.png)](https://artificialzeng.github.io/KineTape/results/stranger.html?lang=zh)

<a id="r51"></a>

## 51 · Nameless · 三帧都看不全，机器人怎样找出自己的身体？

每段连杆在任意两帧间只有两个共同点，三帧合起来就有全部 15 条点间距离。8 种改造的 MuJoCo Menagerie 机构共 32 个场景，精确读数下全部通过。加噪后 17 次完整通过，12 次拒绝，3 次受力误差超标。评分器静态放置后测试开环保持。

[交互回放](https://artificialzeng.github.io/KineTape/results/nameless.html?lang=zh) · [中文实验说明](docs/nameless.zh-CN.md) · [几何推导](nameless/THEORY.md) · [复现](nameless/README.md)

[![三帧点云恢复连杆](docs/nameless.png)](https://artificialzeng.github.io/KineTape/results/nameless.html?lang=zh)

<a id="r52"></a>

## 52 · Bough · 搬箱子时，哪些关节还能做别的事？

一个托盘点和电机读数让机器人识别了 35/35 条任务路径和 34/35 棵完整连接树。根据分支接入位置安排同步运动，双任务成功 32 次，按耦合强弱安排成功 20 次，随机安排成功 12 次。初始辨识采用理想位置驱动，均为仿真。

[交互回放](https://artificialzeng.github.io/KineTape/results/bough.html?lang=zh) · [中文说明](docs/bough.zh-CN.md) · [数学推导](bough/THEORY.md) · [观测包](https://github.com/ArtificialZeng/KineTape/releases/tag/bough-1)

[![隐藏分支与动作分配](docs/bough.png)](https://artificialzeng.github.io/KineTape/results/bough.html?lang=zh)

<a id="r53"></a>

## 53 · Fulcrum · 转动之前，先让重力找出传动轴

机器人把手中的箱子稍稍倾斜，同时辨认多根轴的作用。35 具仿真身体中，按载荷选方向通过 34 例，包含全部 15 例多轴传动。方向固定通过 29 例。选好方向后首次就执行，35 次搬运全部达标，其中一次认错关节顺序。

[改变任务转角](https://artificialzeng.github.io/KineTape/results/fulcrum.html?lang=zh) · [研究说明](docs/fulcrum.zh-CN.md) · [数学推导](fulcrum/THEORY.md) · [测量包](https://github.com/ArtificialZeng/KineTape/releases/tag/fulcrum-1) · [English](fulcrum/README.md)

[![用重力同时识别五根传动轴](docs/fulcrum.png)](https://artificialzeng.github.io/KineTape/results/fulcrum.html?lang=zh)

<a id="r54"></a>

## 54 · Compass · 看不见箱子，什么时候能改道？

关掉视觉后，机器人根据第一次伸手时学到的关节响应，判断箱子可能滑到了哪里。侧推与电机偏差同时出现时，自选时机完成 35/42，固定时刻剔除一路完成 34/42，上一轮方法完成 13/42。另附独立的五方向测量下界。

[交互回放](https://artificialzeng.github.io/KineTape/results/compass.html?lang=zh) · [中文说明](docs/compass.zh-CN.md) · [数学推导](compass/THEORY.md) · [观测包](https://github.com/ArtificialZeng/KineTape/releases/tag/compass-1)

[![根据负重读数判断改道时机](docs/compass.png)](https://artificialzeng.github.io/KineTape/results/compass.html?lang=zh)

<a id="r55"></a>

## 55 · Swivel · 接到箱子后，才知道哪根轴在工作

六个仿真世界空载时的 9,482 步读数完全相同。接货后，机器人借手中的箱子认出六种不同的传动关系。另测 35 具身体，三种方法各完成 30 次。切换策略比较动作量与测量次数。

[切换世界](https://artificialzeng.github.io/KineTape/results/swivel.html?lang=zh) · [研究说明](docs/swivel.zh-CN.md) · [数学推导](swivel/THEORY.md) · [测量包](https://github.com/ArtificialZeng/KineTape/releases/tag/swivel-1) · [English](swivel/README.md)

[![载荷转角和各根候选轴的预测区间](docs/swivel.png)](https://artificialzeng.github.io/KineTape/results/swivel.html?lang=zh)

<a id="r56"></a>

## 56 · Wrist · 同一组转轴，先后顺序有多重要？

从伸手和接货时的电机反应推断手腕的空间转轴顺序，边搬边控制箱子的三维姿态。28 具空间手腕中，按推断顺序控制通过 24 例，按惯性强弱排序通过 22 例。另测 35 具仿真身体，借手腕反应校准机械臂，严格通过数从 27 提高到 31。

[对比 70 次首次接触](https://artificialzeng.github.io/KineTape/results/wrist.html?lang=zh) · [研究说明](docs/wrist.zh-CN.md) · [数学推导](wrist/THEORY.md) · [测量包](https://github.com/ArtificialZeng/KineTape/releases/tag/wrist-1) · [English](wrist/README.md)

[![同一目标下，轴序判断如何改变箱子的三维姿态](docs/wrist.png)](https://artificialzeng.github.io/KineTape/results/wrist.html?lang=zh)

<a id="r57"></a>

## 57 · Choice · 交接后才公布可用位置，机器能自己选支点吗？

32 对模拟平台中，31 对根据不同刚度变化选了不同的三角形。每个支点只读两个短窗口，在 64 次抬升里 63 次选到筛选范围内的静态最优方案，旧模型选中 2 次。相同闭环控制下两组全部完成抬升。保持期平均最大推力下降 14.70%，交接后整个动作的峰值均值下降 0.66%。

[中英文互动对照](https://artificialzeng.github.io/KineTape/results/choice.html?lang=zh) · [三批实验与局限](docs/choice.zh-CN.md) · [理论和反例](choice/THEORY.md) · [实验源码与数据](choice/README.md)

[![对比同一组平台的选点差异](docs/choice.png)](https://artificialzeng.github.io/KineTape/results/choice.html?lang=zh)

<a id="r58"></a>

## 58 · Moment · 换个重力方向，还能托住吗？

把传感标记移离质心，先让机器提交保持力公式，再切换到使标称力误差最大的重力方向。24 台模拟装置全都能完成竖直任务。只在竖直方向测量时，4 台能证明自己适应所有方向。允许仿真切换测量方向时，固定轮换和自主选择都用 77 次测量完成了全部任务。

[互动改变重力](https://artificialzeng.github.io/KineTape/results/gravity.html?lang=zh) · [中文研究说明](docs/gravity.zh-CN.md) · [三姿态推导与反例](moment/THEORY.md) · [源码和数据](moment/README.md)

[![重力切换后的预测力与真值](docs/gravity.png)](https://artificialzeng.github.io/KineTape/results/gravity.html?lang=zh)

<a id="r59"></a>

## 59 · Probe · 研究预览 · 64 台车，谁被限速了？

![单车限速诊断实验](docs/probe-zh.png)

每 8 台车收到完全相同的快慢指令。关掉跟车反馈，64 种单车限速只产生 8 种计数序列。按相邻关系排好车队再打开跟车，只看 24 次全队计数就能区分 64 种情况。在固定仿真条件下，任意改错 3 次仍可定位。报告给出采样最优性证明，也记录了改变车距后必须拒答的案例。

[下载后打开离线实验](results/probe.html) · [研究报告](docs/probes.zh-CN.md) · [核验程序](benchmarks/check_probes.py) · [Blender 复现](visuals/README.md)

<a id="r60"></a>

## 60 · Snapshot · 后车测一次距离，能找出哪几辆车要留距吗？

[![多车急停实验](docs/one-snapshot.png)](results/one-snapshot.html)

预热后第 1.28 秒，后车读取一次车距，结合自己的快慢指令，独立决定是否额外留距。保留连续跟车反馈，无需训练。在标称参数下，共求解 2,048 种车道输入，规则恰好选中每组限速车后第一台正常车。车道互相独立时，组合覆盖 2⁶⁴ 种限速排列。另测 2,340 个新单车限速或正常场景，选车全对，仍有一次后方接触。

<a id="r61"></a>

## 61 · Arbor · 知道哪些轴带动箱子，还能排出先后吗？

用伸手时的惯性反应加上接货后的承重力矩，回看已有记录。15 条多轴传动路径顺序全部匹配。35 例中有 14 例能唯一确定整个同轴传动结构。切换候选结构，查看两具空载时无法区分的身体。

[切换候选结构](https://artificialzeng.github.io/KineTape/results/arbor.html?lang=zh) · [研究说明](docs/arbor.zh-CN.md) · [数学证明](arbor/THEORY.md) · [English](arbor/README.md)

[![空载和接货后，传动轴的候选结构如何改变](docs/arbor.png)](https://artificialzeng.github.io/KineTape/results/arbor.html?lang=zh)

<a id="r62"></a>

## 62 · Fingertip · 只看一个点，能认出自己的手臂吗？

一个托盘中心点加关节读数，21 次仿真初次接触都排对了电机顺序。主动策略放行 17 次，全部完成，拒答 4 次。等时对照成功 19 次。另给出单点辨识的四阶边界和反例。

[旋转视角回放](https://artificialzeng.github.io/KineTape/results/fingertip.html?lang=zh) · [中文说明](docs/fingertip.zh-CN.md) · [理论与反例](fingertip/THEORY.md) · [数据包](https://github.com/ArtificialZeng/KineTape/releases/tag/fingertip-1)

[![一个点和推断的机械臂](docs/fingertip.png)](https://artificialzeng.github.io/KineTape/results/fingertip.html?lang=zh)

<a id="r63"></a>

## 63 · Reach · 一边伸手，一边认识自己的身体

去掉预先指定的 2.2 秒探索动作。新控制器在全部 28 个仿真场景恢复了电机顺序，辨识阶段托盘中心路程中位数从 4.22 米降至 0.83 米。新策略完成 20 次，固定探索完成 24 次。查看拒答、误判和横向移动的几何下界。

[回放与路径计算器](https://artificialzeng.github.io/KineTape/results/reach.html?lang=zh) · [中文说明](docs/reach.zh-CN.md) · [数学推导](reach/THEORY.md) · [观测包](https://github.com/ArtificialZeng/KineTape/releases/tag/reach-1)

[![一边伸手，一边认识自己的身体](docs/reach.png)](https://artificialzeng.github.io/KineTape/results/reach.html?lang=zh)

<a id="engine"></a>

## 仿真引擎与复现

[在线体验](https://artificialzeng.github.io/KineTape/) · [下载 v0.1.0](https://github.com/ArtificialZeng/KineTape/releases/tag/v0.1.0)

[测试范围与记录](docs/validation.md) · [标准库离线核验器](benchmarks/check_release.py)

解压后在项目根目录运行 `python -m benchmarks.check_release`，只用 Python 标准库即可从车尾反向求解，复算 101 份派单。

**如果 64 台移动机器人各有两个动作，能否找出全队最优方案，又不逐个跑完 2⁶⁴ 种组合？**

KineTape 把指定的动作选择编译成一组带条件的局部轨迹。某辆车的下一步只受几台邻车影响时，很多全局方案会共用同一行数据。程序根据每一步所有可能的位置重新找邻居。哪怕两台车分别改道都没有影响，只有同时改道才会相遇，这次相遇也会进入计算。

![会车实验界面](docs/lab.png)

## 把固定车队的调度结果表装进 4,016 字节

双击 [dispatch.html](results/dispatch.html)，选一辆车，拖动目标距离，观察哪几辆车需要一起减速。你可以重排 101 份示例派单、修改任意车辆的目标，并导出自己的速度方案。

![离线车队调度](docs/dispatch.png)

在这一条固定车队上，每台车的结果最多取决于自己和前两台车的选择。领车 2 种、第二台车 4 种、其余 62 台车各 8 种，共 502 项。每项两个 32 位整数，分别记录最终位移和间距代价。更换目标后，动态规划只需重新读取和组合这些数据。

[结果表](edge/platoon.bin)占 **4,016 字节**。[C 求解器](edge/dispatch.h)编译为 WebAssembly 后另占 **657 字节**。网页还包含界面和示例派单。原生 C、Cortex-M4 与 RV32IM 指令模拟器在 100 份派单上输出完全相同的 64 位方案和整数损失。[跨架构记录](results/edge.json)覆盖指令模拟，尚无实体开发板验证。表内不含完整轨迹和物理引擎，换场景、初始状态、车辆模型或动作窗口需要重新计算。

## 一分钟体验

下载后双击 [lab.html](results/lab.html)，断网也能操作。先保留 32 辆车和 55.5 cm 间隔，点「各自决策」，再点「联合最优」。两种策略都允许每辆车选择左右两条路线。红色标出相距不足 40 cm 的采样车对。点一台车的编号，可以看单独改动造成的损失。把车数改成 64，会在本机重新编译和求解。

这个页面内置 Rust 编译成的 WebAssembly。它使用平面运动学和局部感知控制。第二个页面 [replay.html](results/replay.html) 使用提前记录的 MuJoCo 物理轨迹，展示换道和刹车如何影响后车。三个页面各自独立，无需安装工具。

## 真正节省了什么

| 实验 | 实测结果 | 解释 |
|---|---|---|
| [64 辆车，100 份派单](docs/dispatch.md) | 相对各车独立选择，平均降损 **20.59%**。相对三个起点的单车翻转搜索，平均降损 **3.49%**，98 胜 2 平 | 固定一个 MuJoCo 物理场景，只换交付目标。派单损失由到位误差和跟车距离不足组成 |
| [64 个同时生效的路线选择](results/audit_crossing.json) | 25,386 次局部转移编译完成。独立编写的 Python 动力学核验 149,112 次局部转移，另复跑 412 条完整轨迹 | 审核找到七项真正的六车联合效应。全局组合数表示覆盖范围，未逐一运行约 1.84 × 10¹⁹ 条轨迹 |
| [16 辆车会车](results/native.json) | 本机编译加规划中位数 **11.00 ms**，同一 Rust 动力学的专用穷举 **2,608.94 ms** | 同一台 M3 Max，单线程，各七轮。4 辆车时穷举更快。这里只对比求最优方案的方法 |
| [24 辆车，一次刹车](results/mujoco.json) | 有了基准轨迹后重算 471 个车步。完整重跑需 2,640，已知受影响车道的手工方案需 540 | 逐字节对齐连续仿真。车步数与耗时分别统计 |
| [50 个会车变体](results/route_sweep.json) | 简单的左右分流规则 **50 次全部追平最优** | 规则是在看到初步结果后加入的。此任务有几何捷径，穷举耗时不能代表专用方法耗时 |
| [换道](results/merge.json) | 第 69 帧出现基准轨迹中不存在的跨车道感知关系，邻道三车末端少走约 19、13、7 cm | 基准轨迹上的固定邻接图会遗漏这条关系 |

![MuJoCo 回放](docs/replay.png)

**边界很重要。** MuJoCo 模型为每台车独立计算车轮、底盘和地面接触，车与车通过传感器和速度控制相互作用。没有做统一的车间刚体接触求解或实体机器人实验。64 车派单只有 0.48 秒决策窗口。目标、动力学、时间步和可用动作都固定时，最优性才具有这里的含义。

## 两台车就能推翻一种直觉

起点在 −2 m 和 +2 m。两车各有一次向内移动 1.5 m 的机会。移动各得 1 分，每感知到一辆邻车扣 3 分，半径为 1 m。四个方案的总分依次为 0、1、1、−4。分别评估会让两辆车都移动，联合规划只选一辆。运行 [最小实例](examples/meeting.py) 可以复核。

## 本地安装

在已装 Rust、Python 3.12 和 uv 的系统上，从项目根目录执行以下命令。首次构建需要下载依赖。

~~~sh
uv venv --python 3.12
source .venv/bin/activate
uv pip install -r requirements-tested.txt
maturin develop --release --locked
python -m examples.meeting
python -m pytest -q
cargo test --locked --release
~~~

~~~sh
python -m examples.mujoco_fleet --merge
python -m examples.mujoco_family
python -m examples.mujoco_64
python -m examples.dispatch_sweep
cargo run --release --locked --bin measure
cargo build --release --locked --bin crossing
python -m benchmarks.audit_crossing
~~~

[接口与正确性证明](docs/contract.md) · [完整测量方法](docs/measurements.md) · [原始结果](results) · [前人工作](docs/prior-art.md)

## 哪些情况要放弃压缩

每个局部模型必须确定、同步、完整暴露状态，只看自己的动作和指定范围内的邻居。奖励能分解成每一步各车的整数分数。全局共享状态、不断前进的隐式随机数源、不可见的远距离通信都会破坏保证。开关写入不能冲突。

在 [反例](results/dense_limit.json) 中，每台车都能读到所有开关，而且输出能区分所有组合。8 个开关就要 256 行。设上限为 256 行时，10 个开关会触发错误。另一个瓶颈是联合求解时同时耦合的开关数。两者最坏情况都呈指数增长。

## 研究位置

[World Labs 的机器人仿真工作](https://worldlabs.ai/blog/real-to-sim-to-real)关注把现实交互转为可评估策略的仿真。[V-JEPA 2](https://ai.meta.com/research/vjepa)研究由动作驱动的预测和规划。KineTape 处理其中一个具体的计算问题，即当一个局部转移模型可用时，如何在多台机器人之间共享不同动作方案的计算、优化全队目标并验证结果。这里没有训练视觉基础模型。

差分仿真、条件执行、变量消元与 Shapley 分解均有先例。本项目独立实现了根据多种可达位置动态构造相遇条件、保留邻居缺席分支、按位合并相同输出，并交给另一套程序逐格核验的完整流程。尚无全球首创、第三方认证或行业影响力结论。
