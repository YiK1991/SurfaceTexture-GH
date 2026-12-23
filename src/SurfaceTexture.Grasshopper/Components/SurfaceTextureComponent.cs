using System;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Parameters;

using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Application;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Components;

/// <summary>
/// The one native "Surface Texture" displacement operation. It derives one physical mapping from its native
/// period, rotation, phase-offset, and placement-plane inputs, then publishes one current Result.
/// </summary>
public sealed class SurfaceTextureComponent : GH_Component
{
    private static readonly Guid StableGuid = new("3cb58eb3-413e-46c6-98a1-9a927ecb5c83");

    internal const int GeometryIndex = 0;
    internal const int TextureIndex = 1;
    internal const int SizeUIndex = 2;
    internal const int SizeVIndex = 3;
    internal const int RotationIndex = 4;
    internal const int OffsetUIndex = 5;
    internal const int OffsetVIndex = 6;
    internal const int HeightIndex = 7;
    internal const int RunIndex = 8;
    internal const int PlacementPlaneIndex = 9;
    internal const int InvertIndex = 10;
    internal const int NeutralIndex = 11;
    internal const int SmoothingIndex = 12;
    internal const int TargetEdgeIndex = 13;
    internal const int ResultIndex = 0;

    internal const double DefaultSizeFraction = 10.0;
    private const double DefaultHeightFraction = 500.0;

    private readonly DisplaceLifecycle _lifecycle = new();
    private bool _useDegrees = true;
    private DisplaceReadinessState? _readiness;
    private AutoSpatialMappingDefinition? _spatial;
    private (TextureSource Source, TextureField Field)? _solvePrevalidatedTexture;

    /// <summary>Initializes the one Surface Texture displacement card.</summary>
    public SurfaceTextureComponent()
        : base(
            "Surface Texture",
            "表面纹理",
            "唯一的 Surface Texture 位移组件。必需 Geometry 与 Texture；使用 Size U/V、Rotation、Offset U/V、Placement Plane、Height 与 Run 构建唯一物理映射。未连接 Placement Plane 时使用 World XY。物理 image-to-Mesh fidelity 为 NOT_QUALIFIED。",
            "Surface Texture",
            "Texture")
    {
    }

    /// <summary>The stable identity of the one current displacement card.</summary>
    public override Guid ComponentGuid => StableGuid;

    /// <inheritdoc />
    protected override System.Drawing.Bitmap Icon => new(typeof(SurfaceTextureComponent), "Icons.TextureDisplace.png");

    /// <summary>The one IP-08 current Result / automatic-solve policy, for the exact-host fixture.</summary>
    internal DisplaceLifecycle Lifecycle => _lifecycle;

    /// <summary>Current solve-local readiness, for the exact-host fixture. Derived only, never persisted.</summary>
    internal DisplaceReadinessState? CurrentReadiness => _readiness;

    /// <summary>The physical mapping built for this solve.</summary>
    internal AutoSpatialMappingDefinition? CurrentSpatialDefinition => _spatial;

    /// <summary>The physical Size U used this solve.</summary>
    internal double? CurrentSizeU { get; private set; }

    /// <summary>The physical Size V used this solve.</summary>
    internal double? CurrentSizeV { get; private set; }

    /// <summary>The physical Rotation in radians.</summary>
    internal double? CurrentRotationRadians { get; private set; }

    /// <summary>The resolved signed Height actually used this solve (explicit or L/500), for the exact-host fixture.</summary>
    internal double? CurrentHeight { get; private set; }

    /// <summary>The resolved Run value for this solve, for the exact-host fixture.</summary>
    internal bool CurrentRun { get; private set; } = true;

    /// <summary>How many times the one public expensive displacement entry was reached in this solve.</summary>
    internal int ComputeEntryCount { get; private set; }

    /// <summary>The current solve-local input rejection message, or null when this solve got past input validation.</summary>
    internal string? LastInputRejection { get; private set; }

    /// <inheritdoc />
    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddGeometryParameter(
            "Geometry",
            "模型",
            "意义：必需输入，当前完整目标模型。类型：一个 Mesh、Brep 或 Surface（例如原生 GH Box）。单位：Rhino 文档模型单位。默认：无，G 不接线时 GH 会原生提示缺项。修复：接入一个完整对象；提示引用失效时重新拾取来源。",
            GH_ParamAccess.item);
        pManager.AddGenericParameter(
            "Texture",
            "纹理",
            "意义：必需输入，当前高度纹理。类型：Texture Picker 输出的一个 Texture。单位：无（像素高度）。默认：无。例子：内置 Ribs 纹理。修复：接入 Picker 的 Texture 输出；纹理为空或不可用时 Result 为空。",
            GH_ParamAccess.item);
        pManager.AddNumberParameter(
            "Size U",
            "周期U",
            "意义：图案沿 U 方向一个完整周期的物理长度。类型：一个正的有限 Number。单位：Rhino 文档模型单位（例如 mm）。默认：仅接入 Size V 时按图像宽高比推导；两者都未接入时取当前模型包围盒最大跨度 L 的 1/10。",
            GH_ParamAccess.item);
        pManager.AddNumberParameter(
            "Size V",
            "周期V",
            "意义：图案沿 V 方向一个完整周期的物理长度。类型：一个正的有限 Number。单位：Rhino 文档模型单位（例如 mm）。默认：仅接入 Size U 时按选定图像的宽高比推导（512×256 图像的 Size U=20 得到 Size V=10）；两者都未接入时也保留该比例。",
            GH_ParamAccess.item);
        pManager.AddNumberParameter(
            "Rotation",
            "角度",
            "意义：图案在平面内的旋转角度。类型：一个有限 Number，参数带角度标记。单位：默认按度显示（例如 90）。默认：未接线时为 0°。例子：90° 与 GH 原生 π/2 等价，只换算一次。修复：接入角度 Slider，或断开恢复 0°。",
            GH_ParamAccess.item,
            0.0);
        pManager.AddNumberParameter(
            "Offset U",
            "Offset U",
            "意义：沿纹理 U 方向的相位偏移。类型：有限 Number。单位：纹理周期；1.0 表示移动一个完整周期。默认：0。",
            GH_ParamAccess.item,
            0.0);
        pManager.AddNumberParameter(
            "Offset V",
            "Offset V",
            "意义：沿纹理 V 方向的相位偏移。类型：有限 Number。单位：纹理周期；1.0 表示移动一个完整周期。默认：0。",
            GH_ParamAccess.item,
            0.0);
        pManager.AddNumberParameter(
            "Height",
            "高度",
            "意义：带符号的凹凸高度。类型：一个有限 Number。单位：Rhino 文档模型单位（例如 mm）。默认：未接线且没有显式持久值时取 L 的 1/500，100mm 盒得到 +0.2mm。例子：0.3 外凸 0.3mm、-0.3 内凹、显式 0 不位移。修复：接入高度 Slider，或断开恢复自动默认。",
            GH_ParamAccess.item);
        pManager.AddBooleanParameter(
            "Run",
            "生成",
            "意义：当前 GH 解算是否生成结果。类型：一个 Boolean。默认：未接线且没有显式持久值时 True，每个解算自动生成当前 Mesh。例子：接一个 Boolean Toggle；显式 False 暂停且 Result 为空。修复：接入 Toggle，或断开恢复 True；已接线但没有 Boolean 时不会回退为 True。",
            GH_ParamAccess.item,
            true);
        pManager.AddPlaneParameter(
            "Placement Plane",
            "Placement Plane",
            "意义：纹理映射的三维原点和方向。类型：有效 Rhino Plane。默认：World XY。",
            GH_ParamAccess.item);
        pManager.AddBooleanParameter(
            "Invert",
            "反转",
            "含义：反转高度黑白方向。类型：Boolean。默认：False，保持黑低白高。修复：接入 Boolean Toggle，或断开以恢复 False。",
            GH_ParamAccess.item,
            false);
        pManager.AddIntegerParameter(
            "Neutral",
            "零位",
            "含义：位移高度零位。类型：整数，仅 Black (0) 或 50% Gray (1)。默认：Black。修复：从下拉列表选择合法值，或断开以恢复 Black。",
            GH_ParamAccess.item,
            0);
        pManager.AddNumberParameter(
            "Smoothing",
            "平滑",
            "含义：纹理平滑比例。类型：有限非负数；单位为贴图比例。默认：0，关闭平滑。修复：接入不小于 0 的数值，或断开以恢复 0。",
            GH_ParamAccess.item,
            0.0);
        pManager.AddNumberParameter(
            "Target Edge",
            "边长",
            "含义：目标网格边长。类型：正的有限数值；单位为 Rhino 文档长度。默认：未接线时 Auto quality。修复：接入正数或断开以恢复 Auto。",
            GH_ParamAccess.item);

        pManager[SizeUIndex].Optional = true;
        pManager[SizeVIndex].Optional = true;
        pManager[RotationIndex].Optional = true;
        pManager[OffsetUIndex].Optional = true;
        pManager[OffsetVIndex].Optional = true;
        pManager[HeightIndex].Optional = true;
        pManager[RunIndex].Optional = true;
        pManager[PlacementPlaneIndex].Optional = true;
        pManager[InvertIndex].Optional = true;
        pManager[NeutralIndex].Optional = true;
        pManager[SmoothingIndex].Optional = true;
        pManager[TargetEdgeIndex].Optional = true;

        var rotation = (Param_Number)pManager[RotationIndex];
        rotation.AngleParameter = true;
        rotation.UseDegrees = true;

        var neutral = (Param_Integer)pManager[NeutralIndex];
        neutral.AddNamedValue("Black", 0);
        neutral.AddNamedValue("50% Gray", 1);
    }

    /// <inheritdoc />
    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        pManager.AddMeshParameter(
            "Result",
            "结果",
            "意义：当前 Whole 位移 Mesh。类型：一个 Mesh。单位：Rhino 文档模型单位。默认：Run=False 或当前输入失败时为空。修复：按状态或运行时提示修正对应输入后会自动重算。",
            GH_ParamAccess.item);
    }

    /// <inheritdoc />
    protected override void BeforeSolveInstance()
    {
        // The GH Angle tag is contextual: the parameter stores the user's chosen unit, so cache the tag
        // state once before solve and convert degrees to radians exactly once in SolveInstance.
        _useDegrees = Params.Input[RotationIndex] is Param_Number angle && angle.UseDegrees;
        base.BeforeSolveInstance();
    }
    /// <summary>
    /// Native per-solution cleanup seam: an ordinary solve immediately drops the prior Result, feedback and
    /// pending state so a failure or Run=False can never replay an old Mesh downstream (Owner §12.12.1).
    /// </summary>
    public override void ClearData()
    {
        base.ClearData();
        _lifecycle.Expire(); _solvePrevalidatedTexture = null;
    }

    /// <inheritdoc />
    protected override void SolveInstance(IGH_DataAccess DA)
    {
        ArgumentNullException.ThrowIfNull(DA);
        BeginObservationSolve();

        _readiness = null;
        _spatial = null; _solvePrevalidatedTexture = null;
        LastInputRejection = null;
        CurrentSizeU = null;
        CurrentSizeV = null;
        CurrentRotationRadians = null;
        CurrentHeight = null;
        CurrentRun = false;

        var geometry = ReadGeometry(DA);
        var texture = ReadTexture(DA);
        var sizeURead = ReadNumber(DA, SizeUIndex);
        var sizeVRead = ReadNumber(DA, SizeVIndex);
        var rotationRead = ReadNumber(DA, RotationIndex);
        var offsetURead = ReadNumber(DA, OffsetUIndex);
        var offsetVRead = ReadNumber(DA, OffsetVIndex);
        var heightRead = ReadNumber(DA, HeightIndex);
        var runRead = ReadBoolean(DA, RunIndex);
        var placementPlaneRead = ReadPlane(DA, PlacementPlaneIndex);

        // A connected-but-empty Run must never fall back to the implicit True default.
        if (runRead.Rejected)
        {
            Reject(DA, GeometryPreparationFailure.InputRunUnavailable, geometry: geometry);
            return;
        }

        var run = runRead.Present ? runRead.Value : true;
        CurrentRun = run;
        if (!run)
        {
            // Run=False is a normal pause, not a failure (R101-A): no Error/Warning, no Result,
            // no compute. Expire() guarantees a prior Result cannot survive the pause even when the
            // host did not clear it. The Remark feedback states the paused state AND keeps the
            // publisher from synthesizing its ResultPublicationUnavailable Error, because the
            // publisher only reports that failure when no feedback was already given.
            _lifecycle.Expire();
            _lifecycle.PublishFeedback(DisplaceFeedback.Remark(
                "Run=False：已暂停。当前没有 Result，也没有启动计算；将 Run 设为 True 后重新求解。",
                DisplaceOwningArea.Displacement));
            PublishCurrent(DA);
            Message = "已暂停（Run=False）";
            Observation.ObserveCurrentSolve = false;
            return;
        }

        if (sizeURead.Rejected)
        {
            Reject(DA, GeometryPreparationFailure.InputSizeUUnavailable, geometry: geometry);
            return;
        }

        if (sizeVRead.Rejected)
        {
            Reject(DA, GeometryPreparationFailure.InputSizeVUnavailable, geometry: geometry);
            return;
        }

        if (rotationRead.Rejected)
        {
            Reject(DA, GeometryPreparationFailure.InputRotationUnavailable, geometry: geometry);
            return;
        }

        if (heightRead.Rejected)
        {
            Reject(DA, GeometryPreparationFailure.InputHeightUnavailable, geometry: geometry);
            return;
        }

        if (offsetURead.Rejected || offsetVRead.Rejected || placementPlaneRead.Rejected)
        {
            string detail = offsetURead.Rejected
                ? "Offset U is connected but has no current Number."
                : offsetVRead.Rejected
                    ? "Offset V is connected but has no current Number."
                    : "Placement Plane is connected but has no current Plane.";
            Reject(DA, GeometryPreparationFailure.AutoSpatialMappingInvalid,
                geometry: geometry, detail: detail);
            return;
        }

        if (geometry is null)
        {
            Reject(DA,
                Params.Input[GeometryIndex].SourceCount == 0
                    ? GeometryPreparationFailure.InputGeometryMissing
                    : GeometryPreparationFailure.InputGeometryUnavailable);
            return;
        }

        if (texture is null)
        {
            Reject(DA,
                Params.Input[TextureIndex].SourceCount == 0
                    ? GeometryPreparationFailure.InputTextureMissing
                    : GeometryPreparationFailure.InputTextureUnavailable,
                geometry: geometry);
            return;
        }

        if (sizeURead.Present && !IsPositiveFinite(sizeURead.Value))
        {
            Reject(DA, GeometryPreparationFailure.InputSizeUInvalid, geometry: geometry);
            return;
        }

        if (sizeVRead.Present && !IsPositiveFinite(sizeVRead.Value))
        {
            Reject(DA, GeometryPreparationFailure.InputSizeVInvalid, geometry: geometry);
            return;
        }

        TextureField? prevalidatedField = null;
        int imageWidth = 0, imageHeight = 0;
        if ((!sizeURead.Present || !sizeVRead.Present) &&
            !TryResolveTextureDimensions(texture, out imageWidth, out imageHeight, out var dimensionFailure, field => prevalidatedField = field))
        {
            Reject(DA, GeometryPreparationFailure.TextureDecodeFailed, geometry: geometry, detail: dimensionFailure);
            return;
        }

        // Geometry bounds supply the base period and missing Height; any missing period uses validated image aspect.
        var length = 0.0;
        if ((!sizeURead.Present && !sizeVRead.Present || !heightRead.Present) &&
            !TryDeriveLength(geometry, out length, out var lengthFailure))
        {
            Reject(DA, lengthFailure, geometry: geometry);
            return;
        }

        var sizeU = sizeURead.Present ? sizeURead.Value : length / DefaultSizeFraction;
        var sizeV = sizeVRead.Value;
        (sizeU, sizeV) = ResolvePeriods(sizeURead.Present, sizeU, sizeVRead.Present, sizeV, imageWidth, imageHeight, length);
        var height = heightRead.Present ? heightRead.Value : length / DefaultHeightFraction;
        var rotationInput = rotationRead.Present ? rotationRead.Value : 0.0;
        var offsetU = offsetURead.Present ? offsetURead.Value : 0.0;
        var offsetV = offsetVRead.Present ? offsetVRead.Value : 0.0;
        var placementPlane = placementPlaneRead.Present ? placementPlaneRead.Value : Plane.WorldXY;

        if (!IsPositiveFinite(sizeU))
        {
            Reject(DA, GeometryPreparationFailure.InputSizeUInvalid, geometry: geometry);
            return;
        }

        if (!IsPositiveFinite(sizeV))
        {
            Reject(DA, GeometryPreparationFailure.InputSizeVInvalid, geometry: geometry);
            return;
        }

        if (!double.IsFinite(height))
        {
            Reject(DA, GeometryPreparationFailure.InputHeightInvalid, geometry: geometry);
            return;
        }

        if (!double.IsFinite(rotationInput))
        {
            Reject(DA, GeometryPreparationFailure.InputRotationInvalid, geometry: geometry);
            return;
        }

        if (!double.IsFinite(offsetU) || !double.IsFinite(offsetV))
        {
            Reject(DA, GeometryPreparationFailure.AutoSpatialMappingInvalid, geometry: geometry,
                detail: "Offset U and Offset V must be finite texture-period values.");
            return;
        }

        if (!placementPlane.IsValid)
        {
            Reject(DA, GeometryPreparationFailure.AutoSpatialMappingInvalid, geometry: geometry,
                detail: "Placement Plane must be a valid Rhino Plane.");
            return;
        }

        // Convert the GH angle tag to radians once; the mapping owner applies that angle in physical space.
        var rotationRadians = _useDegrees ? rotationInput * (Math.PI / 180.0) : rotationInput;
        AutoSpatialMappingDefinition spatial;
        try
        {
            spatial = new AutoSpatialMappingDefinition(sizeU, sizeV, rotationRadians, offsetU, offsetV,
                placementPlane);
        }
        catch (ArgumentException exception)
        {
            Reject(DA, GeometryPreparationFailure.AutoSpatialMappingInvalid,
                geometry: geometry, detail: exception.Message);
            return;
        }

        _spatial = spatial;
        CurrentSizeU = sizeU;
        CurrentSizeV = sizeV;
        CurrentRotationRadians = rotationRadians;
        CurrentHeight = height;

        var invert = false;
        var invertRead = DA.GetData(InvertIndex, ref invert);
        var invertInvalid = !invertRead && Params.Input[InvertIndex].SourceCount > 0;

        var neutralValue = 0;
        var neutralRead = DA.GetData(NeutralIndex, ref neutralValue);
        var neutralInvalid = (!neutralRead && Params.Input[NeutralIndex].SourceCount > 0) ||
                             (neutralValue != 0 && neutralValue != 1);
        var neutral = (TextureNeutral)neutralValue;

        var smoothing = 0.0;
        var smoothingRead = DA.GetData(SmoothingIndex, ref smoothing);
        var smoothingInvalid = !smoothingRead && Params.Input[SmoothingIndex].SourceCount > 0;

        var targetEdgeValue = 0.0;
        var targetEdgePresent = DA.GetData(TargetEdgeIndex, ref targetEdgeValue);

        var readinessInputs = new DisplaceReadinessInputs
        {
            Geometry = geometry,
            TextureConnection = DisplaceInputConnection.FromSourceCount(Params.Input[TextureIndex].SourceCount),
            Texture = texture,
            SpatialMappingDefinition = spatial,
            TargetEdgeConnection = DisplaceInputConnection.FromSourceCount(Params.Input[TargetEdgeIndex].SourceCount),
            TargetEdge = targetEdgePresent ? targetEdgeValue : null,
            HeightPresent = true,
        };
        var readiness = DisplaceReadiness.Evaluate(readinessInputs);
        _readiness = readiness;

        if (invertInvalid)
        {
            Reject(DA, GeometryPreparationFailure.InputInvertUnavailable, geometry: geometry);
            return;
        }

        if (neutralInvalid)
        {
            Reject(DA, GeometryPreparationFailure.InputNeutralInvalid, geometry: geometry);
            return;
        }

        if (smoothingInvalid)
        {
            Reject(DA, GeometryPreparationFailure.InputSmoothingUnavailable, geometry: geometry);
            return;
        }

        if (!readiness.ComputeReady)
        {
            Reject(DA, FailureForBlock(readiness.Block), geometry: geometry);
            return;
        }

        // Cardinality is cheap; it stays before the one expensive entry but after the per-input value
        // validation, so an invalid explicit value reports its own input instead of a generic tuple message.
        var tupleFailure = DescribeCurrentTupleFailure();
        if (tupleFailure is not null)
        {
            Reject(DA, GeometryPreparationFailure.InputCardinalityInvalid,
                geometry: geometry, detail: tupleFailure);
            return;
        }

        _solvePrevalidatedTexture = prevalidatedField is not null ? (texture, prevalidatedField) : null;
        RunCompute(readiness, geometry, texture, spatial, height, invert, neutral,
            smoothing, targetEdgePresent ? targetEdgeValue : null);
        PublishCurrent(DA); AssociatePublishedObservation();
        Message = DisplaceStatusMessage.Compose(readiness, _lifecycle);
    }

    private void RunCompute(
        DisplaceReadinessState readiness,
        GeometryItemInput? geometry,
        TextureSource? texture,
        AutoSpatialMappingDefinition spatial,
        double height,
        bool invert,
        TextureNeutral neutral,
        double smoothing,
        double? targetEdge)
    {
        ComputeEntryCount++; var prevalidated = _solvePrevalidatedTexture; _solvePrevalidatedTexture = null;
        var whole = new DisplaceWholeComputeInputs
        {
            Geometry = geometry,
            Texture = texture,
            SpatialMappingDefinition = spatial,
            AutoTargetEdge = readiness.Quality == DisplaceQualityIntent.Auto,
            RequestedEdge = targetEdge,
            Height = height,
            HeightPresent = true,
            Smoothing = smoothing,
            Invert = invert,
            Neutral = neutral,
            ObservationObserver = CurrentSolveObservationObserver,
            PrevalidatedTexture = prevalidated is { } p && ReferenceEquals(p.Source, texture) ? p : null,
        };
        GeometryItemResult? result;
        try { result = DisplaceWholeCompute.Execute(whole); }
        finally { Observation.ObserveCurrentSolve = false; }
        DisplaceResultPublisher.PublishOutcome(_lifecycle, result, readiness.Scope, null, null);
    }

    private void Reject(IGH_DataAccess DA, GeometryPreparationFailure failure, GeometryItemInput? geometry = null, string? detail = null)
    {
        Observation.ClearCurrentObservation();
        Observation.ObserveCurrentSolve = false;
        Observation.ObservationRequestedForNextSolve = false;
        var feedback = DisplaceFeedback.Describe(failure, _readiness?.Scope ?? DisplaceScopeIntent.Whole, null, null, detail);
        LastInputRejection = feedback.Message;
        _lifecycle.PublishFeedback(feedback);
        PublishCurrent(DA);
        Message = feedback.Message;
    }

    private void PublishCurrent(IGH_DataAccess DA)
    {
        DisplaceHostAdapter.Publish(DA, Params.Output[ResultIndex], ResultIndex, issueIndex: null, _lifecycle, string.Empty, null);
        if (_lifecycle.CurrentFeedback is { } feedback) { AddRuntimeMessage(DisplaceHostAdapter.ToRuntimeMessageLevel(feedback.Severity), feedback.Message); return; }
        if (_lifecycle.CurrentResult is not { } currentResult) return;
        if (currentResult.FinalMeshErrorReport is { } errorReport)
        {
            if (errorReport.AutoTargetEdgeDecision is { } decision) AddRuntimeMessage(GH_RuntimeMessageLevel.Remark, decision);
            AddRuntimeMessage(errorReport.RequiresWarning ? GH_RuntimeMessageLevel.Warning : GH_RuntimeMessageLevel.Remark, errorReport.ToNativeMessage());
            return;
        }
        AddRuntimeMessage(GH_RuntimeMessageLevel.Warning,
            "NON_BLOCKING warning: CURRENT_REFINED_SOURCE_PROXY_SAMPLED is published, but its sampled-error report is missing. " +
            "The Result, Preview, downstream output and Bake are unchanged; recompute with a current Geometry and Texture to attach the measurement.");
    }

    private SurfaceTextureObservationBridge? _observation;
    private SurfaceTextureObservationBridge Observation => _observation ??= new SurfaceTextureObservationBridge(this, ResultIndex);
    private GeometryItemInput? ReadGeometry(IGH_DataAccess DA) => SurfaceTextureInputReader.ReadGeometry(this, DA, GeometryIndex);
    private static TextureSource? ReadTexture(IGH_DataAccess DA) => SurfaceTextureInputReader.ReadTexture(DA, TextureIndex);
    private PlaneRead ReadPlane(IGH_DataAccess DA, int index) => SurfaceTextureInputReader.ReadPlane(this, DA, index);
    private NumberRead ReadNumber(IGH_DataAccess DA, int index) => SurfaceTextureInputReader.ReadNumber(this, DA, index);
    private BooleanRead ReadBoolean(IGH_DataAccess DA, int index) => SurfaceTextureInputReader.ReadBoolean(this, DA, index);
    private string? DescribeCurrentTupleFailure() => SurfaceTextureInputReader.DescribeCurrentTupleFailure(this);
    private static bool TryDeriveLength(GeometryItemInput geometry, out double length, out GeometryPreparationFailure failure) => SurfaceTextureInputReader.TryDeriveLength(geometry, out length, out failure);
    private static bool IsPositiveFinite(double value) => SurfaceTextureInputReader.IsPositiveFinite(value);
    private static GeometryPreparationFailure FailureForBlock(DisplaceComputeBlock? block) => SurfaceTextureInputReader.FailureForBlock(block);
    internal static bool TryResolveTextureDimensions(TextureSource texture, out int width, out int height, out string? failureDetail, Action<TextureField>? onDecoded = null) => SurfaceTextureInputReader.TryResolveTextureDimensions(texture, out width, out height, out failureDetail, onDecoded);
    internal static (double SizeU, double SizeV) ResolvePeriods(bool sizeUPresent, double sizeU, bool sizeVPresent, double sizeV, int imageWidth, int imageHeight, double derivedLength) => SurfaceTextureInputReader.ResolvePeriods(sizeUPresent, sizeU, sizeVPresent, sizeV, imageWidth, imageHeight, derivedLength);
    internal WholeComputeObservation? CurrentObservation => Observation.CurrentObservation;
    internal int ObservationSnapshotCopyCount => Observation.ObservationSnapshotCopyCount;
    internal int ObservationGeometryCopyCount => Observation.ObservationGeometryCopyCount;
    internal void RequestObservationForNextSolve() => Observation.RequestObservationForNextSolve();
    internal bool BeginObservationSolve() => Observation.BeginObservationSolve();
    internal Action<WholeComputeObservation>? CurrentSolveObservationObserver => Observation.CurrentSolveObservationObserver;
    internal void CaptureCurrentObservation(WholeComputeObservation observation) => Observation.CaptureCurrentObservation(observation);
    internal static bool PublishedMeshMatches(Mesh computed, Mesh published, out string mismatch) => SurfaceTextureObservationBridge.PublishedMeshMatches(computed, published, out mismatch);
    private void AssociatePublishedObservation() => Observation.AssociatePublishedObservation(_lifecycle);
    private void ClearCurrentObservation() => Observation.ClearCurrentObservation();
}
