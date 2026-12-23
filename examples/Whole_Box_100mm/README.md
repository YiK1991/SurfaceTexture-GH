# 整件纹理示例：100mm 盒体（Whole_Box_100mm.gh）

打开 `Whole_Box_100mm.gh`，即可在一件 `100×100×100 mm` 原生 `GH_Box` 上直接体验真实三维表面纹理位移。
`.gha` 是 Grasshopper 插件本体，`.gh` 是可直接打开、调参与 `Bake` 的原生 14 端口接线示例。

本示例使用唯一公开的 14 端口主组件 **Surface Texture / 表面纹理** 与 **Texture Picker**：
- **默认质量为 `Auto`（自适应细分）**：端口 `0..12` 已连接原生控件，端口 `13`（`Target Edge / 边长`）默认**不连线**，打开即按纹理起伏自动加密特征并简化平坦区。
- **一线切换 `Manual`（手动边长）**：画布第 2 列保留预设为 `2.00 mm` 的未连线 `Target Edge` 滑块；拖入端口 `13` 即可切换为手动目标边长，断开即恢复 `Auto`。
- **内置 12 款原创无缝高度图**：默认选中 `Ribs`；点击 `Texture Picker` 右上角 `图库` 展开抽屉，可直接切换 12 款内置纹理，或点击 `+` 导入任意 PNG 灰阶高度图。

## 打开前准备

1. 确保已按根目录 [README.md](../../README.md) 将三件套（`SurfaceTexture.Grasshopper.gha`、`SurfaceTexture.Core.dll`、`Hjg.Pngcs.dll`）放入 Grasshopper `Libraries` 目录并解除锁定（Unblock）。
2. 在 Rhino 8（推荐使用毫米 `mm` 文档）中启动 Grasshopper，直接打开 `Whole_Box_100mm.gh`。

## 14 端口默认接线一览

| 端口索引 | 输入 / 输出 | 示例画布控件与默认值 | 作用与单位 |
|---:|---|---|---|
| `0` | `Geometry`（模型） | 原生 `Param_Geometry`（内置 `100×100×100 mm` `GH_Box`） | 待处理实体几何，无需手工转 `Brep` 或 `Mesh` |
| `1` | `Texture`（纹理） | `Texture Picker`（默认 `Ribs`，内置 12 款 + `+` 导入） | 灰阶高度图输入 |
| `2` | `Size U`（周期 U） | `Number Slider = 10.00` | U 向单个纹理周期物理宽度（`mm`，越小越密；未接线默认 `L/10`） |
| `3` | `Size V`（周期 V） | `Number Slider = 10.00` | V 向单个纹理周期物理高度（`mm`，越小越密；未接线默认 `L/10`） |
| `4` | `Rotation`（角度） | `Number Slider = 0.0` | 纹理平面旋转角（`°`，角度制） |
| `5` | `Offset U`（偏移 U） | `Number Slider = 0.00` | U 向周期相位偏移（`1.0` = 移动一个完整周期） |
| `6` | `Offset V`（偏移 V） | `Number Slider = 0.00` | V 向周期相位偏移（`1.0` = 移动一个完整周期） |
| `7` | `Height`（高度） | `Number Slider = 0.20` | 位移高度（`mm`，正值外凸、负值内凹、`0` 不位移；未接线默认 `L/500`） |
| `8` | `Run`（生成） | `Boolean Toggle = True` | `True` 正常求解输出；`False` 零开销暂停并清空输出 |
| `9` | `Placement Plane` | 原生 `Param_Plane`（`WorldXY`） | 空间投影基准平面与原点 |
| `10` | `Invert`（反转） | `Boolean Toggle = False` | 反转高度图明暗凹凸方向 |
| `11` | `Neutral`（基准面） | `Value List = 0`（`Black 0%` / `50% Gray`） | `0` 以纯黑为基准面，`1` 以 50% 灰为双向凹凸基准面 |
| `12` | `Smoothing`（平滑） | `Number Slider = 0` | 高度场平滑比例（`>= 0`） |
| `13` | `Target Edge`（边长） | **默认不连线（`Auto`）**；旁置 `2.00 mm` 滑块 | 不连线走 `Auto` 自适应细分；连入正数切换 `Manual` |
| 输出 `0` | `Result`（结果） | 最右侧 `Result Mesh`（`Param_Mesh`） | 唯一当前封闭 `Mesh`；预览、下游与右键 `Bake` 共用同一对象 |

## 常用操作

1. **查看与调参**：打开文件后 Rhino 视口即显示六面封闭 `Mesh`；拖动 `Size U / Size V / Rotation / Offset / Height` 或切换 `Invert / Neutral`，当前 `Result` 实时更新。
2. **切换 `Auto` / `Manual`**：把旁置的 `Target Edge = 2.00` 滑块连入端口 `13` 即可对比手动均匀加密效果；断开即回到 `Auto`。
3. **批量改参防卡顿**：修改多组高频参数前先将 `Run` 设为 `False`，改完再切回 `True` 一次出网。
4. **导出实体**：右键最右侧 `Result Mesh` 选择 `Bake`，即可将封闭网格写入 Rhino 文档用于 3D 打印或导出 STL。
5. **自定义导入与跨机分享**：同目录附带一张原创 `256×256` 无缝 `Isogrid` 8-bit 灰阶高度图 `texture.png` 供测试 `+` 自定义导入功能。选中的自定义贴图字节会自动随 `.gh` 文档打包保存，发给他人打开无需额外附带原图。

## 关于组件黄色提示气泡

打开示例后，主组件右上角出现黄色提示气泡（`NON_BLOCKING warning`）不是报错：
- 当前封闭 `Mesh` 已合法生成，可正常预览、传递下游和 `Bake`。
- 黄色提示用于如实披露当前盒体硬棱折边斜接处（Miter）的采样残差边界以及预算上限状态（内置整件 `4,000,000` 三角面硬预算与 `>= 4 GiB` 空闲内存保护），避免用全绿状态掩盖局部近似误差。

实机验证基准：Windows x64 / Rhino 8 (`8.30.26103.11001`) / Grasshopper 1。
