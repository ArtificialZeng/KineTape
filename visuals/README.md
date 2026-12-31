# KineTape · Blender studio

[English](#render-the-fleet) · [中文](#渲染车队)

## Render the fleet

The [MuJoCo export](../results/probe_scene.json) fixes the position and yaw of all 64 carts at control tick 98 (3.92 s). The orange lights and rings identify the two simulated speed caps on carts **19** and **36**. They show the ground truth for readers. The diagnostic algorithm sees aggregate counts only.

The [Blender script](fleet_studio.py) builds the vehicles, materials, markings, lab and lighting from geometry and procedural shaders. It uses Blender’s bundled typeface. The chassis footprint is 300 × 164 mm. Each drive wheel has a 65 mm radius, with its centre 106 mm from the chassis centreline. The fairing, optics and test floor are illustrations. The simulator represents the body and contacts with simple primitives.

Run from the repository root with Blender 4.5 LTS. The render uses Cycles with Metal where available. Add `--cpu` for CPU rendering. A quick preview uses `--size 1280 --samples 8`.

```sh
blender -b -t 6 --factory-startup --python-exit-code 1 \
  -P visuals/fleet_studio.py -- --out ../KineTape-Visuals \
  --size 3840 --samples 16 --save --names Hero Fleet Portrait
```

| Camera | Output | Composition |
| --- | --- | --- |
| Hero | 3840 × 2160 | Low angle on cart 19, space for a heading at lower left |
| Fleet | 3840 × 2160 | All 64 carts and their speed trails |
| Portrait | 2160 × 3840 | Vertical view of both marked carts |

The editable `KineTape-Studio.blend` opens on Hero and embeds the source frame as JSON. To recreate Fleet in the editor, activate its camera and enable collection 07 in both viewport and render. The twin trails approximate travel over the previous 0.8 s. They integrate 20 intervals of 40 ms each using the trapezoidal rule and stop short of the next cart. They are visual aids and never enter inference.

## 渲染车队

[MuJoCo 导出数据](../results/probe_scene.json)记录了第 98 个控制时刻（3.92 秒）全部 64 台车的位置与朝向。橙色车灯与光圈标出仿真中预设限速的 **19 号和 36 号车**，仅供读者辨认。诊断算法只读取全队汇总计数。

[Blender 脚本](fleet_studio.py)用原生几何、程序化材质和内置字体搭建整座试验场。每台车的底盘平面尺寸为 300 × 164 毫米，两个驱动轮半径 65 毫米，轮心分别距纵向中线 106 毫米。外壳、光学器件与场地属于宣传设计。仿真器采用简化几何计算车体运动与接触。

在仓库根目录执行上面的命令。脚本适配 Blender 4.5 LTS，使用 Cycles 渲染，有 Metal 时自动启用，也可添加 `--cpu`。预览时可将尺寸和采样改为 `--size 1280 --samples 8`。

- **Hero** 横版低机位，左下留出标题位置。
- **Fleet** 横版全景，完整展示 64 台车与速度拖影。
- **Portrait** 竖版 9∶16，前后两台限速车同时入镜。

可编辑的 `KineTape-Studio.blend` 已内嵌这一帧的 JSON 数据，默认打开 Hero 视角。若要在编辑器里重现全景，请切换到 Fleet 相机，同时打开集合 07 的视口与渲染开关。地面双线用梯形法对最近 20 个 40 毫秒区间的纵向速度积分，近似显示过去 0.8 秒的行程，在接近后车时截短。拖影仅供示意。

## Shared commands · 同指令单车限速实验

The single-cap study has its own [pose export](../results/shared_scene.json) and [command schedule](../results/shared_book.json). Each of eight command sequences goes to eight carts. Carts **07, 13, 19, 25, 32, 42, 52 and 62** have identical requests. Orange marks the simulated cap on 19. Seven cyan rings pick out the others in that group. The 56 remaining carts have muted rings.

Read each ring clockwise from the direction of travel. Its 24 segments encode the complete preassigned schedule. Brighter segments mean a high speed request. The pose at 3.92 s shows the end of slot 22. The last two slots are still ahead. These rings depict planned commands, while measured speeds can differ across carts.

```sh
blender -b -t 6 --factory-startup --python-exit-code 1 \
  -P visuals/shared_studio.py -- --out ../KineTape-Visuals \
  --size 3840 --samples 16 --save
```

The [script](shared_studio.py) creates `KineTape-Shared.png`, `KineTape-SharedPortrait.png` and `KineTape-Shared.blend`. Switch between the **Shared** and **SharedPortrait** scenes in Blender to change camera, resolution and compositing together. The landscape image leaves space on the left. The portrait image leaves space at the bottom.

单车限速实验使用独立的[仿真位姿](../results/shared_scene.json)与[指令表](../results/shared_book.json)。全队共有八种指令序列，每种分给八台车。**07、13、19、25、32、42、52、62 号车**接收相同指令。橙圈标示预设限速的 19 号，青圈标示同组其余七台车，另外 56 台车使用低亮度灰环。

从车头方向顺时针读，每台车周围的 24 段环形刻度对应完整的预定指令，亮段代表高速请求。画面定格在 3.92 秒，第 22 段刚结束，最后两段尚未执行。各车的实际速度可能不同。

在仓库根目录运行上方命令即可生成两张 4K 图片和独立的 Blender 文件。切换 **Shared**、**SharedPortrait** 场景可同时切换相机、分辨率和渐暗方向，横图左侧与竖图下方可供排版。

## Typeset the bilingual posters · 中英文海报

With the shared renders in place, use Python Playwright and a local Chrome installation. The HTML layout reads the 24 counts for the simulated speed cap at cart 19. Each bar extends downward as the count falls below 32. The orange bars mark the minimum count, 29.

在生成单车横竖两张场景图后，用装有 Playwright 和 Chrome 的环境执行下列命令。海报的 24 根柱子取自 19 号限速时的计数，数值低于 32 越多，向下延伸越长。橙色表示最低值 29。

~~~sh
python visuals/posters.py ../KineTape-Visuals --out ../KineTape-Visuals
~~~
