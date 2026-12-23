using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Operator-facing cause/action message formatting for <see cref="DisplaceFeedback"/> (zero Grasshopper imports).</summary>
internal static class DisplaceFeedbackMessages
{
    /// <summary>
    /// Maps the current failure code to the fixing Owner and one actionable message (Owner §12.13). Component,
    /// compute and publication refusals all use this map; it owns no second feedback channel.
    /// </summary>
    internal static DisplaceFeedback Describe(
        GeometryPreparationFailure failure,
        DisplaceScopeIntent scope,
        LocalBoundaryMode? mode,
        GeometryBase? issueGeometry = null,
        string? detail = null,
        DisplaceRefinementFailure? refinementFailure = null)
    {
        switch (failure)
        {
            case GeometryPreparationFailure.MissingOwningDocument:
                return DisplaceFeedback.Error(
                    "GeometrySourcePreparer.Prepare 阶段：所属 Grasshopper 文档不可用。重新打开拥有此组件的 GH 文档后再计算。",
                    DisplaceOwningArea.Document, issueGeometry);
            case GeometryPreparationFailure.MissingRhinoDocument:
                return DisplaceFeedback.Error(
                    "GeometrySourcePreparer.Prepare 阶段：所属 Rhino document 不可用。恢复 Rhino 文档上下文后再计算（Restore the Rhino document context before recomputing）。",
                    DisplaceOwningArea.Document, issueGeometry);
            case GeometryPreparationFailure.InvalidDocumentSettings:
                return DisplaceFeedback.Error(
                    "GeometrySourcePreparer.Prepare 阶段：Rhino 文档容差或单位设置无效。修复文档设置中的有限正容差后再计算。",
                    DisplaceOwningArea.Document, issueGeometry);
            case GeometryPreparationFailure.UnresolvedReference:
                return DisplaceFeedback.Error(
                    "GeometrySourcePreparer.Prepare 阶段：无法在当前 Rhino 文档中载入引用 Geometry。重新载入该对象，或改接一个当前 Mesh、Brep 或 Surface。",
                    DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.UnsupportedSource:
                return DisplaceFeedback.Error(
                    "GeometrySourcePreparer.Prepare 阶段：当前 Geometry 类型不是 Mesh、Brep 或 Surface。改接一个受支持的完整几何对象。",
                    DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.InvalidSource:
                return DisplaceFeedback.Error(
                    "GeometrySourcePreparer.Prepare 阶段：当前源 Geometry 无效。修复或替换该几何对象后再计算。",
                    DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.EmptySource:
                return DisplaceFeedback.Error(
                    "GeometrySourcePreparer.Prepare 阶段：当前源 Geometry 为空。改接一个非空 Mesh、Brep 或 Surface。",
                    DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.MeshingFailed:
                return DisplaceFeedback.Error(
                    "GeometrySourcePreparer.Prepare 阶段：无法为当前 Brep 或 Surface 生成网格。修复源几何或改接有效 Mesh；没有切换到其他网格路线。",
                    DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.InvalidWorkingMesh:
                return DisplaceFeedback.Error(
                    "GeometrySourcePreparer.ValidateWorkingMesh 阶段：当前工作 Mesh 未通过有效性检查。修复目标几何或文档尺度/容差问题后再计算。",
                    DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.SourceEvaluationFailed:
                return DisplaceFeedback.Error(
                    "MappingPreparation 阶段：无法在此 Geometry 上计算当前 Mapping。改接受支持的 Mapping 来源或修复源几何；没有使用备用映射。",
                    DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.DisplacementFailed:
                return DisplaceFeedback.Error(
                    "MeshDisplacement 阶段：当前 Geometry 与已采样 Texture 场未通过位移处理。检查 Texture 数据、有限 Height 和目标几何；未发布部分 Mesh。",
                    DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.InvalidDisplacementInput:
                return DisplaceFeedback.Error(
                    scope == DisplaceScopeIntent.Local
                        ? "DisplaceLocalCompute 输入校验阶段：仅收到未分类的 InvalidDisplacementInput，无法确定具体拒绝项。检查 Region、Boundary Mode、Width、Mapping、Texture、Height、Smoothing、Neutral 和 Target Edge；若这些输入有效，请报告此代码。"
                        : "DisplaceWholeCompute 输入校验阶段：仅收到未分类的 InvalidDisplacementInput，无法确定具体拒绝项。检查 Texture、Mapping、Height、Smoothing、Neutral 和 Target Edge；若这些输入有效，请报告此代码。",
                    scope == DisplaceScopeIntent.Local ? DisplaceOwningArea.Region : DisplaceOwningArea.Displacement,
                    issueGeometry);
            case GeometryPreparationFailure.InputRunUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Run 已连接但没有当前 Boolean 值。提供一个 Boolean，或断开 Run 以使用默认 True。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.InputGeometryMissing:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：缺少 Geometry。接入一个当前 Mesh、Brep 或 Surface。", DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.InputGeometryUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Geometry 已连接，但没有可读取的当前几何对象。接入一个有效 Mesh、Brep 或 Surface，并重新载入失效的 Rhino 引用。", DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.InputTextureMissing:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：缺少 Texture。接入 Texture Picker 当前输出的一个 Texture。", DisplaceOwningArea.Texture, issueGeometry);
            case GeometryPreparationFailure.ComputeTextureMissing:
                return DisplaceFeedback.Error(scope == DisplaceScopeIntent.Local
                    ? "DisplaceLocalCompute 输入校验阶段：Texture 未提供，因此无法解码或计算。连接 Texture Picker 当前输出的 Texture 后重新计算。"
                    : "DisplaceWholeCompute 输入校验阶段：Texture 未提供，因此无法解码或计算。连接 Texture Picker 当前输出的 Texture 后重新计算。",
                    DisplaceOwningArea.Texture, issueGeometry);
            case GeometryPreparationFailure.InputTextureUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Texture 已连接，但没有当前 TextureSource 值。接入一个有效的 Texture Picker 输出。", DisplaceOwningArea.Texture, issueGeometry);
            case GeometryPreparationFailure.InputSizeUUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Size U 已连接但没有当前数值。提供一个正有限的文档长度，或断开它以使用模型推导的默认值。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.InputSizeVUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Size V 已连接但没有当前数值。提供一个正有限的文档长度，或断开它以使用模型推导的默认值。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.InputSizeUInvalid:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Size U 必须是正有限的文档长度。提供大于零的数值，或断开它以使用模型推导的默认值。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.InputSizeVInvalid:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Size V 必须是正有限的文档长度。提供大于零的数值，或断开它以使用模型推导的默认值。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.InputHeightUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Height 已连接但没有当前数值。提供一个有限带符号的文档长度（零和负值有效），或断开它以根据当前 Geometry 推导默认值。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.ComputeHeightUnavailable:
                return DisplaceFeedback.Error(scope == DisplaceScopeIntent.Local
                    ? "DisplaceLocalCompute 输入校验阶段：HeightPresent 为 false，因此拒绝计算。提供一个有限带符号文档长度；零和负值有效。"
                    : "DisplaceWholeCompute 输入校验阶段：HeightPresent 为 false，因此拒绝计算。提供一个有限带符号文档长度；零和负值有效。",
                    DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.InputHeightInvalid:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Height 不是有限带符号的文档长度。提供有限数值；零和负值有效。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.DisplaceHeightInvalid:
                return DisplaceFeedback.Error(scope == DisplaceScopeIntent.Local
                    ? "DisplaceLocalCompute 输入校验阶段：Height 不是有限带符号的文档长度。提供有限数值；零和负值有效。"
                    : "DisplaceWholeCompute 输入校验阶段：Height 不是有限带符号的文档长度。提供有限数值；零和负值有效。",
                    DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.InputRotationUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Rotation 已连接但没有当前数值。提供一个有限角度（默认使用度），或断开它以使用 0°。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.InputRotationInvalid:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Rotation 不是有限角度。提供一个有限角度；度/弧度由 GH 角度标记决定。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.InputInvertUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Invert 已连接但没有当前 Boolean。提供一个 Boolean，或断开 Invert 以使用 False。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.InputNeutralInvalid:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Neutral 当前值缺失或不受支持；只接受 Black (0) 或 50% Gray (1)。选择其中一个值。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.DisplaceNeutralInvalid:
                return DisplaceFeedback.Error(scope == DisplaceScopeIntent.Local
                    ? "DisplaceLocalCompute 输入校验阶段：Neutral 不受支持；只接受 Black (0) 或 50% Gray (1)。选择其中一个值。"
                    : "DisplaceWholeCompute 输入校验阶段：Neutral 不受支持；只接受 Black (0) 或 50% Gray (1)。选择其中一个值。",
                    DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.InputSmoothingUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Smoothing 已连接但没有当前数值。提供一个有限非负值，或断开 Smoothing 以使用 0。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.InputSmoothingInvalid:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Smoothing 必须是有限非负值。提供大于或等于零的数值。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.DisplaceSmoothingInvalid:
                return DisplaceFeedback.Error(scope == DisplaceScopeIntent.Local
                    ? "DisplaceLocalCompute 输入校验阶段：Smoothing 必须是有限非负值。提供大于或等于零的数值。"
                    : "DisplaceWholeCompute 输入校验阶段：Smoothing 必须是有限非负值。提供大于或等于零的数值。",
                    DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.InputBoundaryModeInvalid:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入校验：Boundary Mode 不是 Cut (0) 或 Smooth (1)。选择列表中的值；Local/Region 仍为 NOT_QUALIFIED。", DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.InputCardinalityInvalid:
                return DisplaceFeedback.Error("SurfaceTextureComponent 输入项数校验失败：" + (detail ?? "某个输入包含多个数据项、分支或无效残留数据。") + " 请在指出的输入上保留一个当前项；断开未使用的可选输入。", DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.GeometryBoundsUnavailable:
                return DisplaceFeedback.Error("SurfaceTextureComponent 默认尺寸阶段：无法读取有效 Geometry 包围盒。重新载入或替换 Geometry，或显式提供 Size U、Size V 和 Height。", DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.GeometryBoundsDegenerate:
                return DisplaceFeedback.Error("SurfaceTextureComponent 默认尺寸阶段：Geometry 包围盒没有正有限跨度。改用非退化目标，或显式提供正 Size U/Size V 和有限 Height。", DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.SourceResourceLimitExceeded:
                return DisplaceFeedback.Error(
                    "DisplaceQuality.EvaluateGuard 阶段：source Mesh is not compatible with the current resource budget（来源 Mesh 超出当前资源限制）。降低来源 Mesh 面数或细节后重新计算（Reduce source Mesh detail and recompute）。",
                    DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.AutoSpatialMappingInvalid:
                return DisplaceFeedback.Error(WithDetail("SurfaceTextureComponent Auto Spatial 布置阶段：Size U/Size V/Rotation 组合无法构成有限映射。检查这些数值，并提供正有限周期和有限角度。", detail), DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.ExplicitMappingNotQualified:
                return DisplaceFeedback.Error("SurfaceTextureComponent Mapping 就绪阶段：当前显式 Planar Mapping 路线为 NOT_QUALIFIED，已拒绝该输入。断开 Mapping，改用 Size U、Size V 和 Rotation。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.ReadinessMappingUnavailable:
                return DisplaceFeedback.Error("DisplaceReadiness 阶段：已连接 Mapping 没有唯一受支持的当前定义。Mapping（包括显式 Planar Mapping）为 NOT_QUALIFIED；断开它并使用 Size U/Size V/Rotation。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.ReadinessTargetEdgeInvalid:
                return DisplaceFeedback.Error("DisplaceReadiness 阶段：接入的 Target Edge 必须是正的有限文档长度。请提供正值，或断开该输入。", DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.DisplaceTargetEdgeInvalid:
                return DisplaceFeedback.Error(scope == DisplaceScopeIntent.Local
                    ? "DisplaceLocalCompute 输入校验阶段：接入的 Target Edge 必须是正的有限文档长度。请提供正值，或断开该输入。"
                    : "DisplaceWholeCompute 输入校验阶段：接入的 Target Edge 必须是正的有限文档长度。请提供正值，或断开该输入。",
                    DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.ReadinessTargetEdgeWaiting:
                return DisplaceFeedback.Error("DisplaceReadiness 阶段：接入的 Target Edge 没有当前数值。请连接一个正的有限文档长度，或断开该输入。", DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.ReadinessHeightUnavailable:
                return DisplaceFeedback.Error("DisplaceReadiness 阶段：Height 不可用，已阻止计算。提供一个有限带符号的文档长度，或断开 Height 以从当前 Geometry 推导默认值。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.ReadinessMappingTopologyUnproven:
                return DisplaceFeedback.Error("DisplaceReadiness 阶段：Mapping 无法在细化后的 Mesh 上重新计算，因此拒绝了拓扑细化。断开不受支持的 Mapping，或改用已资格化的源几何。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.ReadinessStateInconsistent:
                return DisplaceFeedback.Error("DisplaceReadiness 阶段：ComputeReady 为 false，但没有识别到阻止原因。重新计算一次；若仍发生，请报告此就绪诊断和当前输入名称。", DisplaceOwningArea.Result, issueGeometry);
            case GeometryPreparationFailure.DisplaceMappingConflict:
                return DisplaceFeedback.Error("DisplaceWholeCompute 输入校验阶段：Planar 与 Auto Spatial Mapping 定义不能同时提供。只提供一条 Mapping 路线；当前公共组件要求使用 Auto Spatial 布置。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.TextureDecodeFailed:
                return DisplaceFeedback.Error(WithDetail("PngTextureDecoder.Decode 阶段：无法读取所选 Texture 图像字节。在 Texture Picker 中重新选择或导入有效图像后再计算。", detail), DisplaceOwningArea.Texture, issueGeometry);
            case GeometryPreparationFailure.LegacyMappingRouteNotQualified:
                return DisplaceFeedback.Error("DisplaceWholeCompute 阶段：旧的 direct/baked-UV 路线不是当前已资格化的公共路线，因此已拒绝。断开 Mapping，并使用组件的 Auto Spatial 布置。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.SpatialFieldConstructionFailed:
                return DisplaceFeedback.Error(WithDetail(scope == DisplaceScopeIntent.Local
                    ? "DisplaceLocalCompute 空间场构造阶段：已解码 Texture 与 Smoothing/Invert 输入无法构造有效空间场。检查 Texture 图像，并提供有限非负 Smoothing 和有效 Invert 值。"
                    : "DisplaceWholeCompute 空间场构造阶段：已解码 Texture 与 Smoothing/Invert 输入无法构造有效空间场。检查 Texture 图像，并提供有限非负 Smoothing 和有效 Invert 值。",
                    detail), DisplaceOwningArea.Texture, issueGeometry);
            case GeometryPreparationFailure.QualityNumericalMarginUnqualified:
                return DisplaceFeedback.Error("DisplaceQuality.TryComputeSpatialNumericalMargin 阶段：无法为当前 Geometry/Texture/Height 组合资格化有限数值余量。检查模型尺度、Texture 频率和 Height。", DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.QualityRefinementRejected:
                return DescribeRefinement(scope, refinementFailure, issueGeometry, detail);
            case GeometryPreparationFailure.QualityCandidateUnavailable:
                return DisplaceFeedback.Error("DisplaceQuality.Refine 阶段：质量细化既没有返回候选 Mesh，也没有返回类型化拒绝原因。检查当前 Geometry/Texture 组合；若重现，请报告此阶段诊断。", DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.QualitySourceBirthUnavailable:
                return DisplaceFeedback.Error("DisplaceLocalCompute 质量/来源交接阶段：细化后缺少 W5 source-face/UV birth map。改用细化后仍保留来源对应关系的 Geometry，或断开 Region 使用 Whole 范围。", DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.QualityFinalCoverageUnqualified:
                return DisplaceFeedback.Error("DisplaceWholeCompute 最终覆盖校验阶段：细化后的 Mesh 未通过验证，因为当前覆盖绑定或面覆盖不匹配。重新选择已资格化的 Geometry/Texture 组合。", DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.GeometryPreparationStateInconsistent:
                return DisplaceFeedback.Error("准备/交接阶段：内部状态不一致，本次调用既没有返回 Prepared Geometry 也没有给出失败代码，因此拒绝继续计算。检查当前 Geometry 和 Rhino 文档；若可复现，请报告此状态。", DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.QualityGuardEdgeUnmeasurable:
                return DisplaceFeedback.Error("质量门控阶段：来源 Mesh 没有可用的拓扑边长（没有面、拓扑顶点无法解析、顶点坐标非有限，或驻留内存测量不可用），因此无法确定当前最大边。检查来源 Geometry 是否有效；提供 Size 或 Height 不能替代一个可测量的 Mesh。", DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.QualityGuardContractViolation:
                return DisplaceFeedback.Error("质量门控阶段：内部契约不一致（传入的预算下限不是有限非负值），因此拒绝继续计算。这不是你的 Geometry 或纹理的问题；若可复现，请报告此状态。", DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.LocalRegionMissing:
                return DisplaceFeedback.Error("DisplaceLocalCompute 输入校验阶段：Region 未提供。连接一个绑定到当前 Geometry 的有效 Region，或断开 Region 使用 Whole 范围。", DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalBoundaryModeInvalid:
                return DisplaceFeedback.Error("DisplaceLocalCompute 输入校验阶段：Boundary Mode 不是 Cut (0) 或 Smooth (1)。选择列表中的有效值；当前 Local 路线仍只接受 Smooth。", DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalRegionPayloadInvalid:
                return DisplaceFeedback.Error("DisplaceLocalCompute 输入校验阶段：Region 已连接但数据不完整，因此拒绝了当前输入。针对此 Geometry 重新构建并连接一个 Region，或断开 Region 使用 Whole 范围。", DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalModeUnsupported:
                return DisplaceFeedback.Error("DisplaceLocalCompute 输入校验阶段：Boundary Mode 为 Cut，但当前 Region/Local 路线只接受 Smooth；Local 与 Boundary Mode 仍为 NOT_QUALIFIED。断开 Region 使用受支持的 Whole 路线。", DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalWidthInvalid:
                return DisplaceFeedback.Error("DisplaceLocalCompute 输入校验阶段：Smooth 的 Transition Width 必须是正有限文档长度。提供有效 Width，或断开 Region 使用 Whole 范围。", DisplaceOwningArea.Width, issueGeometry);
            case GeometryPreparationFailure.LocalMappingUnavailable:
                return DisplaceFeedback.Error("DisplaceLocalCompute Mapping 准入阶段：缺少当前 Auto Spatial Mapping 定义，因此拒绝 Local 计算。重新连接受支持的 Mapping 来源，或断开 Region 返回 Whole 范围。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.LocalInitialRegionResolveFailed:
                return DisplaceFeedback.Error("RegionResolver 初始解析阶段：当前工作 Geometry 无法解析已提交的 Region。针对当前目标重新构建 Region，或断开 Region 使用 Whole 范围。", DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalGrowthAdmissionRefused:
                return DisplaceFeedback.Error("DisplaceLocalCompute 待处理增长准入阶段：Region 所需的细化/贴合工作超过当前质量保护，因此被拒绝。将 Region 重新锁定到当前 Geometry，或断开 Region。", DisplaceOwningArea.Quality, issueGeometry);
            case GeometryPreparationFailure.LocalBoundarySegmentPreparationFailed:
                return DisplaceFeedback.Error(WithDetail("LocalBoundaryConform.TryPrepareCertifiedSegments 阶段：无法认证当前 Region 边界线段。修复 Region 边界，或将 Region 重新锁定到当前 Geometry。", detail), DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalBoundaryConformFailed:
                return DisplaceFeedback.Error("DisplaceLocalCompute C2 边界贴合阶段：无法保留已认证的来源到 Mesh 对应关系，因此拒绝当前 Region 边界。重新锁定 Region，或使用 Whole 范围。", DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalFreshRegionResolveFailed:
                return DisplaceFeedback.Error("RegionResolver 重新解析阶段：边界贴合改变工作拓扑后，无法重新解析当前 Region。针对当前 Geometry 重建 Region，或断开 Region。", DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalRegionInterfaceUnavailable:
                return DisplaceFeedback.Error(WithDetail("LocalRegionInterface.TryExtract 阶段：无法根据当前 Region 面成员关系形成有效界面。将 Region 重新锁定到此 Geometry，或断开 Region。", detail), DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalCutRimPreparationFailed:
                return DisplaceFeedback.Error(WithDetail("LocalCutRim.TryPrepare 阶段：当前边界无法安全补全，因此拒绝所选 Region 的边缘。修复 Region 边界，或断开 Region。", detail), DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalCutTopologyHandoffFailed:
                return DisplaceFeedback.Error(WithDetail("LocalTopologyHandoffFactory.TryBuildCut 阶段：准备好的边缘与 Region 界面未通过准入检查，因此拒绝 Cut 拓扑。修复 Region 边界，或断开 Region。", detail), DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalSmoothTopologyHandoffFailed:
                return DisplaceFeedback.Error(WithDetail("LocalTopologyHandoffFactory.TryBuildSmooth 阶段：当前细化 Mesh/Region 界面未通过拓扑交接准入。将 Region 重新锁定到当前 Geometry，或断开 Region。", detail), DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalSmoothHandoffInvalid:
                return DisplaceFeedback.Error("DisplaceLocalCompute Smooth 权重前置阶段：最终拓扑交接不是 Smooth 模式，或缺少 Region 界面提取结果，因此不能计算权重。重新锁定有效 Region，或断开 Region 使用 Whole 范围。", DisplaceOwningArea.Region, issueGeometry);
            case GeometryPreparationFailure.LocalSmoothWeightsUnavailable:
                return DisplaceFeedback.Error(WithDetail("LocalSmooth.TryBuildWeights 阶段：无法为当前 Region 和 Transition Width 构建有限权重。提供正有限 Width，或断开 Region。", detail), DisplaceOwningArea.Width, issueGeometry);
            case GeometryPreparationFailure.LocalDisplacementFailed:
                return DisplaceFeedback.Error("DisplaceLocalCompute 空间位移阶段：当前 Region 加权 Geometry/Texture 场未通过位移处理。检查图像、Height、Width 和目标 Mesh；未发布部分 Mesh。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.LocalStructureValidationFailed:
                return DisplaceFeedback.Error(WithDetail("LocalStructuralValidation 阶段：位移后的 Mesh 未保留当前 Geometry 所需结构，因此校验拒绝了结果。修复目标几何，或使用 Whole 范围。", detail), DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.WholeMappingUnavailable:
                return DisplaceFeedback.Error(WithDetail("WholeDisplacement Mapping 阶段：当前没有可用的 MappingPreparation Mesh/Coordinates。重新连接受支持的 Mapping 来源，并确认它指向同一 Geometry。", detail), DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.WholeSpatialMappingUnavailable:
                return DisplaceFeedback.Error("WholeDisplacement 空间 Mapping 准入阶段：缺少当前 AutoSpatialMappingDefinition。重新连接受支持的 Auto Spatial 来源，或断开 Region 使用组件的 Whole 路线。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.WholeIdentityMismatch:
                return DisplaceFeedback.Error("WholeDisplacement Mapping 准入阶段：Mapping 结果属于另一个 Geometry 项或工作 Mesh。使用匹配的 Geometry 和 Mapping 组合重新计算。", DisplaceOwningArea.Mapping, issueGeometry);
            case GeometryPreparationFailure.WholeFieldUnavailable:
                return DisplaceFeedback.Error("WholeDisplacement 场准入阶段：当前没有已处理的 Texture 场。请在 Picker 中重新选择可读图像后求解。", DisplaceOwningArea.Texture, issueGeometry);
            case GeometryPreparationFailure.WholeHeightInvalid:
                return DisplaceFeedback.Error("WholeDisplacement 输入校验阶段：Height 不是有限带符号的文档长度。提供有限数值；零和负值有效。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.WholeNeutralInvalid:
                return DisplaceFeedback.Error("WholeDisplacement 输入校验阶段：Neutral 不受支持；只接受 Black (0) 或 50% Gray (1)。选择其中一个值。", DisplaceOwningArea.Displacement, issueGeometry);
            case GeometryPreparationFailure.WholeStructureValidationFailed:
                return DisplaceFeedback.Error("WholeDisplacement.ValidateAndTransfer 最终校验阶段：候选 Mesh 的封闭/开放结构状态或朝向与来源 Geometry 不符，因此被拒绝。修复来源几何，或降低 Height/质量要求。", DisplaceOwningArea.Geometry, issueGeometry);
            case GeometryPreparationFailure.ComputeResultUnavailable:
                return DisplaceFeedback.Error(scope == DisplaceScopeIntent.Local
                        ? "DisplaceLocalCompute 返回阶段：当前 Geometry 输入没有对应的 GeometryItemResult。连接一个有效的当前 Geometry 和 Region，或断开 Region 使用 Whole 范围。"
                        : "DisplaceWholeCompute 返回阶段：当前 Geometry 输入没有对应的 GeometryItemResult。连接一个有效的 Mesh、Brep 或 Surface 后重新求解。",
                    DisplaceOwningArea.Result, issueGeometry);
            case GeometryPreparationFailure.ResultFailureCodeUnavailable:
                return DisplaceFeedback.Error("DisplaceResultPublisher.PublishOutcome 阶段：应用结果标记为 Failure，但没有携带失败代码，因此无法发布 Result。报告缺失的 GeometryItemResult.Failure 并检查上游失败构造。", DisplaceOwningArea.Result, issueGeometry);
            case GeometryPreparationFailure.ResultPublicationUnavailable:
                return DisplaceFeedback.Error(WithDetail("DisplaceResultPublisher 发布准入阶段：当前成功候选缺失、已使用一次性发布资格，或没有 Mesh，因此无法开始发布。重新计算；若重现，请报告 Result 发布诊断。", detail), DisplaceOwningArea.Result, issueGeometry);
            case GeometryPreparationFailure.ResultPublicationRejected:
                return DisplaceFeedback.Error("DisplaceResultPublisher 发布阶段：Grasshopper 未将当前 Mesh 交给 Result 输出，未确认输出所有权，因此没有提交成功结果。" +
                             (string.IsNullOrWhiteSpace(detail)
                                 ? "重新计算并检查 Result 输出；若重现，请报告发布诊断。"
                                 : $"观测值：{detail}。检查 Result 输出和求解状态；没有提交成功结果。"),
                    DisplaceOwningArea.Result, issueGeometry);
            default:
                return DisplaceFeedback.Error(
                    $"DisplaceFeedback.Describe 阶段：failure code {failure} 没有映射到已知原因，因此未生成 Result。请报告此代码并补全对应失败映射。",
                    DisplaceOwningArea.Result, issueGeometry);
        }
    }

    /// <summary>
    /// W8/W13 rejected-publication feedback: the current computed Mesh could not be handed to the host Result
    /// output. It owns no candidate and never reports a ghost success.
    /// </summary>
    internal static DisplaceFeedback PublicationRejected(
        string? detail = null,
        GeometryBase? issueGeometry = null) =>
        Describe(GeometryPreparationFailure.ResultPublicationRejected,
            DisplaceScopeIntent.Whole, null, issueGeometry, detail);

    private static DisplaceFeedback DescribeRefinement(
        DisplaceScopeIntent scope,
        DisplaceRefinementFailure? failure,
        GeometryBase? issueGeometry,
        string? detail)
    {
        var refusal = failure switch
        {
            DisplaceRefinementFailure.InvalidInput => "质量输入或当前来源 Mesh 无效",
            DisplaceRefinementFailure.CoverageInputsNotQualified => "当前 Geometry/Texture 场的覆盖输入未通过资格校验",
            DisplaceRefinementFailure.CoverageUnknown => "当前 Texture 覆盖界限未知",
            DisplaceRefinementFailure.CoverageNotQualified => "当前 Texture 覆盖未通过资格校验",
            DisplaceRefinementFailure.PlanningNotQualified => "无法安全规划下一轮细化",
            DisplaceRefinementFailure.ResourceNotAdmitted => "下一轮细化超出当前资源准入",
            DisplaceRefinementFailure.StaleCandidate => "候选 Mesh 与当前 Geometry/Texture 输入不匹配",
            DisplaceRefinementFailure.FinalCoverageNotQualified => "最终 Mesh 未通过保留的覆盖检查",
            DisplaceRefinementFailure.NativeBuildNotQualified => "原生细化 Mesh 未通过构建或来源链验证",
            DisplaceRefinementFailure.StoragePrecisionNotQualified => "文档坐标存储精度无法在资格范围内表示候选 Mesh",
            DisplaceRefinementFailure.SourceBirthNotQualified => "细化 Mesh 丢失所需的来源面/UV birth correspondence",
            DisplaceRefinementFailure.SourceSeamNotQualified => "细化 Mesh 的来源 seam 对应关系无法通过资格校验",
            DisplaceRefinementFailure.UnsafeAdjacency => "当前面邻接关系不适用于细化",
            _ => "细化拒绝缺少类型化原因"
        };
        var action = scope == DisplaceScopeIntent.Whole
            ? failure == DisplaceRefinementFailure.CoverageNotQualified
                ? "Whole 分区规划不受 Target Edge 输入影响；请查看附带的分区详细信息。若问题持续，请报告当前 Geometry/Texture 组合（这是内部 partition qualification 失败）；修复或重新连接当前 Geometry/Texture。"
                : failure == DisplaceRefinementFailure.ResourceNotAdmitted
                    ? "Whole 分区规划不受 Target Edge 输入影响；请减少不必要的来源 Mesh 细节。若问题持续，请报告当前 Geometry/Texture 组合和诊断；修复或重新连接当前 Geometry/Texture。"
                    : "Whole 分区规划不受 Target Edge 输入影响；请查看附带的诊断。若问题持续，请报告当前 Geometry/Texture 组合；修复或重新连接当前 Geometry/Texture。"
            : failure == DisplaceRefinementFailure.ResourceNotAdmitted
                ? "减少不必要的来源 Mesh 细节。"
                : "若仍被拒绝，修复或重新连接当前 Geometry/Texture。";
        return DisplaceFeedback.Error(WithDetail(
                $"DisplaceQuality.Refine 阶段：拒绝当前 {scope} Mesh，原因是{refusal}。{action}", detail),
            DisplaceOwningArea.Quality, issueGeometry);
    }

    private static string WithDetail(string message, string? detail) =>
        string.IsNullOrWhiteSpace(detail) ? message : $"{message} 补充原因：{detail}。";
}
