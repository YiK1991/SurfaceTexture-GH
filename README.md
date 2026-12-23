# SurfaceTexture-GH

> **Surface Texture for Rhino 8 / Grasshopper**

**给 3D 模型压出真实三维实体纹理——只需 2 个节点，直接输出可 `Bake`、可 3D 打印的封闭网格。**

![Surface Texture 工作流总览](docs/assets/01-hero-workflow.png)

---

## 为什么做这个插件？

在 Rhino / Grasshopper 里给产品表面做真实凹凸纹理，过去常踩四个坑：

- **渲染贴图打不出来**：材质凹凸只是视觉假象，拿去 3D 打印或开模全是光面；
- **一加密就卡死，一减面就糊掉**：全局均匀细分在平坦处堆满几十万废面，电脑卡死；降面后棱线与滚花又糊成锯齿；
- **一到盒体折角、圆柱、球体就破面**：折边裂开漏水、圆柱首尾接缝错位、球体两极拧成麻花，还得手动修网补洞；
- **电池连成蜘蛛网，发文件还丢图**：调一次周期改一堆节点，把 `.gh` 发给同事贴图路径全红。

**Surface Texture 把这四件事一次解决：**

- **只需 2 个节点**：`Texture Picker` 选图 + `Surface Texture` 出网。仅 **Geometry（模型）** 和 **Texture（纹理）** 必填，其余 12 个端口全有开箱即用的默认值。
- **该细才细，平处省面**：默认 `Auto` 模式按纹理起伏自适应细分——棱线和花纹自动加密，平坦区域自动省面；也可随时连入 `Target Edge` 切换 `Manual` 手动边长。
- **复杂形态直接封闭**：支持平面、多面盒体（折边斜接封闭）、闭合圆柱（周向无缝 + 端盖闭口）、闭合球体（六面均匀包裹无极点拉扯）、自由 NURBS 与网格，输出即当前唯一 `Result Mesh`，预览与 `Bake` 所见即所得。
- **自带 12 款原创图库，发文件不丢图**：开箱即带 **12 款**无缝工业/建筑高度纹理（棱条、菱形滚花、碳纤维、荔枝皮纹、波浪、木纹、蜂窝六边形、圆点、等角网格、砌砖、泰森细胞纹、华夫方格），点 `图库` 即可随时切换、拖拽排序或 `+` 导入任意 PNG；选中的贴图自动打包写入 `.gh` 文件，换电脑打开直接能算。
- **调参防卡死**：改多组高频参数前把 `Run` 切为 `False` 零开销暂停，改完切回 `True` 一次出图；内置 400 万面与 `>= 4 GiB` 空闲内存保护，绝不默默崩掉 Rhino。

![多形态封闭与自适应细分效果](docs/assets/02-geometry-and-adaptive.png)

---

## 3 步安装，1 分钟跑通

### 环境要求
- **系统**：Windows 10 / 11 (x64)
- **软件**：Rhino 8 / Grasshopper 1（实机验收基线：`8.30.26103.11001`）

### 安装步骤
1. 前往本仓库 **Releases** 下载最新压缩包 `SurfaceTexture-v1.0.0-Rhino8-win.zip` 并解压。
2. 将压缩包内的 **以下 3 个文件（缺一不可）** 一同复制到 Grasshopper 插件目录新建的子文件夹中，例如：
   `%APPDATA%\Grasshopper\Libraries\SurfaceTexture\`
   - `SurfaceTexture.Grasshopper.gha`
   - `SurfaceTexture.Core.dll`
   - `Hjg.Pngcs.dll`
3. 若 Windows 提示来自外部下载，请对这 3 个文件分别 **右键 → 属性 → 勾选「解除锁定 (Unblock)」**，然后重启 Rhino 8。
4. 打开示例文件 [examples/Whole_Box_100mm/Whole_Box_100mm.gh](examples/Whole_Box_100mm/Whole_Box_100mm.gh)，即可在 100mm 盒体上直接体验真实立体纹理，右键最右侧 `Result Mesh` 选择 `Bake` 即可导出到 Rhino。

> **注意**：请勿只复制 `.gha` 单个文件，也不要与旧版本混放在同一目录。

---

## 核心参数一眼懂

![核心参数对照](docs/assets/03-parameters-guide.png)

只有 **`Geometry`** 和 **`Texture`** 必须连线，其余参数均按 Rhino 文档物理单位（如 `mm` / `°`）生效且有默认值：

| 分组 | 端口 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| **必填输入** | `Geometry`（模型） | 无 | 输入单个 Mesh、Brep 或 Surface（如原生 `GH_Box`） |
| | `Texture`（纹理） | 无 | 连接 `Texture Picker` 输出的灰阶高度图 |
| **尺寸与定位** | `Size U` / `Size V` | 模型最大跨度 `L / 10` | 单个纹理周期的物理尺寸（`mm`），越小花纹越密 |
| | `Rotation`（角度） | `0°` | 纹理平面旋转角度（默认角度制） |
| | `Offset U` / `Offset V` | `0` | 沿 U/V 方向的相位偏移（`1.0` = 移动一个完整周期） |
| | `Placement Plane` | `World XY` | 纹理空间投影的基准平面与原点 |
| **高度与质量** | `Height`（高度） | `L / 500` | 位移高度（`mm`），正值外凸、负值内凹、`0` 不位移 |
| | `Invert` / `Neutral` | `False` / `Black (0)` | 反转凹凸方向；`0` 以纯黑为基准面，`1` 以 50% 灰为双向基准面 |
| | `Smoothing`（平滑） | `0` | 高度场平滑比例（`>= 0`） |
| | `Target Edge`（边长） | **不连线 = `Auto`** | 不连线走自适应细分；连入正数（`mm`）切换为 `Manual` 手动目标边长 |
| | `Run`（生成） | `True` | `False` 零开销暂停并清空输出，适合批量改参防卡顿 |
| **输出** | `Result`（结果） | 唯一当前 `Mesh` | 视口预览、下游运算与右键 `Bake` 共用同一封闭网格 |

更完整的 14 端口示例说明请见 [examples/Whole_Box_100mm/README.md](examples/Whole_Box_100mm/README.md)。

---

## `Texture Picker` 图库交互

![Texture Picker 交互拆解](docs/assets/04-texture-picker-ui.png)

- 插件开箱内置 **12 款** 100% 原创数学无缝高度图（`Ribs`、`Diamond Knurl`、`Carbon Weave`、`Leather Grain`、`Wave Ripple`、`Bark Wood`、`Hexagon`、`Dimples`、`Isogrid`、`Brick`、`Voronoi`、`Cross Grid`），点击右上角 `图库` 展开即可一键切换，也可点 `+` 导入自定义 PNG 灰阶高度图。
- 导入的贴图会保存在本机图库供复用；**当前选中的贴图字节会自动随 `.gh` 文档打包保存**，发给同事无需附带原图文件夹。

---

## 常见问题（FAQ）

- **组件右上角出现黄色提示气泡（`NON_BLOCKING warning`）是报错吗？**
  不是报错。当前封闭网格已合法生成、可直接 `Bake`；黄色提示用于如实披露当前模型的采样精度边界与硬棱斜接处的残差范围，避免用“全绿”掩盖细节误差。
- **导入高频复杂纹理前怕等待太久怎么办？**
  先将 `Run` 设为 `False`，把 `Size U` / `Size V` 调大确认纹理方向和比例，再逐步调密并切回 `True`。
- **支持只给模型局部区域加纹理吗？**
  当前 `v1.0.0` 专注整件（Whole）稳定封闭输出；局部区域（Region/Local）能力规划在后续版本。

---

<details>
<summary>从源码编译（开发者）</summary>

环境要求：Windows + `.NET SDK 8.0.x` + 已安装 Rhino 8。

```powershell
dotnet build src/SurfaceTexture.Grasshopper/SurfaceTexture.Grasshopper.csproj -c Release
```

构建产物位于 `src/SurfaceTexture.Grasshopper/bin/Release/net7.0-windows/`，安装时需同时复制 `SurfaceTexture.Grasshopper.gha`、`SurfaceTexture.Core.dll`、`Hjg.Pngcs.dll` 三件套。

</details>

---

## 许可协议（License）

本项目采用 **[Reciprocal + No Claude License (RNC-1.0)](LICENSE)**（`SPDX: LicenseRef-Reciprocal-No-Claude-1.0`）：

- **个人、设计师与企业正常使用免费**：可自由下载、安装、用于商业设计项目与 3D 打印 / CNC 制造；使用本插件生成的 3D 模型和网格完全归你所有，不受任何限制。
- **二次开发再分发须同等开源（Copyleft）**：禁止将本项目源码改壳或集成进闭源商业插件对外分发（如需闭源商业授权请联系作者）。
- **排他声明（No Claude Exclusion）**：本协议明确排除 `Anthropic, PBC` 及其关联方、爬虫与训练/评测系统（详见 [LICENSE](LICENSE) Section 3）。

第三方依赖声明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
