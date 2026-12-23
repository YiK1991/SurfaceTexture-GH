using System;
using GH_IO.Serialization;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Application;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Components;

/// <summary>
/// The Grasshopper host boundary for the pure Displace lifecycle: native display refresh, owner
/// locking/document guards, transient request expiration, Show Layout persistence, runtime message
/// mapping and one-shot Result publication. The Application lifecycle owns no host types.
/// </summary>
internal static class DisplaceHostAdapter
{
    private enum ResultOutputOwnership
    {
        None,
        Alias,
        Copy,
    }

    internal static GH_RuntimeMessageLevel ToRuntimeMessageLevel(DisplaceFeedbackSeverity severity) =>
        severity switch
        {
            DisplaceFeedbackSeverity.Error => GH_RuntimeMessageLevel.Error,
            DisplaceFeedbackSeverity.Warning => GH_RuntimeMessageLevel.Warning,
            _ => GH_RuntimeMessageLevel.Remark
        };

    internal static void RefreshDisplay(IGH_DocumentObject owner)
    {
        ArgumentNullException.ThrowIfNull(owner);
        owner.ExpirePreview(true);
        owner.OnDisplayExpired(true);
    }

    internal static bool TryArm(DisplaceLifecycle lifecycle, IGH_DocumentObject owner)
    {
        ArgumentNullException.ThrowIfNull(lifecycle);
        ArgumentNullException.ThrowIfNull(owner);

        bool isLocked = owner is IGH_ActiveObject active && active.Locked;
        bool documentEnabled = owner.OnPingDocument()?.Enabled != false;
        return lifecycle.TryArm(isLocked, documentEnabled);
    }

    internal static void RequestOwnersSolution(DisplaceLifecycle lifecycle, IGH_DocumentObject owner)
    {
        ArgumentNullException.ThrowIfNull(lifecycle);
        ArgumentNullException.ThrowIfNull(owner);
        lifecycle.RequestOwnersSolution(() => owner.ExpireSolution(true));
    }

    internal static void ToggleShowLayout(DisplaceLifecycle lifecycle, IGH_DocumentObject owner)
    {
        ArgumentNullException.ThrowIfNull(lifecycle);
        ArgumentNullException.ThrowIfNull(owner);
        lifecycle.ToggleShowLayout(() => RefreshDisplay(owner));
    }

    internal static void Write(DisplaceLifecycle lifecycle, GH_IWriter writer)
    {
        ArgumentNullException.ThrowIfNull(lifecycle);
        ArgumentNullException.ThrowIfNull(writer);
        writer.SetBoolean(DisplaceLifecycle.ShowLayoutKey, lifecycle.ShowLayout);
    }

    internal static void Read(DisplaceLifecycle lifecycle, GH_IReader reader)
    {
        ArgumentNullException.ThrowIfNull(lifecycle);
        ArgumentNullException.ThrowIfNull(reader);
        if (reader.ItemExists(DisplaceLifecycle.ShowLayoutKey))
        {
            lifecycle.ShowLayout = reader.GetBoolean(DisplaceLifecycle.ShowLayoutKey);
        }
    }

    internal static (
        bool Attempted,
        string SetDataOutcome,
        string Ownership,
        bool HostNotQualified,
        bool DisposedUntransferred) Publish(
        IGH_DataAccess dataAccess,
        IGH_Param resultOutput,
        int resultIndex,
        int? issueIndex,
        DisplaceLifecycle lifecycle,
        string fault,
        GeometryBase? issueGeometry = null)
    {
        ArgumentNullException.ThrowIfNull(dataAccess);
        ArgumentNullException.ThrowIfNull(resultOutput);
        ArgumentNullException.ThrowIfNull(lifecycle);

        var current = lifecycle.CurrentResult;
        if (current is null)
        {
            if (lifecycle.CurrentFeedback is null)
            {
                lifecycle.PublishFeedback(DisplaceFeedback.Describe(
                    GeometryPreparationFailure.ResultPublicationUnavailable,
                    DisplaceScopeIntent.Whole,
                    null,
                    issueGeometry,
                    "Publish 调用时既没有当前成功候选，也没有先前拒绝反馈"));
            }

            resultOutput.ClearData();
            return (false, "not-called", "not-called", false, false);
        }

        if (!lifecycle.TryBeginPublish())
        {
            lifecycle.PublishFeedback(DisplaceFeedback.Describe(
                GeometryPreparationFailure.ResultPublicationUnavailable,
                DisplaceScopeIntent.Whole,
                null,
                issueGeometry,
                "TryBeginPublish=false；一次性发布门闩已消耗或关闭"));
            return (false, "not-called", "not-called", false, false);
        }

        if (current.Mesh is not { } mesh)
        {
            lifecycle.PublishFeedback(DisplaceFeedback.Describe(
                GeometryPreparationFailure.ResultPublicationUnavailable,
                DisplaceScopeIntent.Whole,
                null,
                issueGeometry,
                "当前成功候选没有 Mesh"));
            return (false, "not-called", "not-called", false, false);
        }

        bool setDataResult;
        string setDataOutcome;
        string? setDataExceptionDetail = null;
        try
        {
            if (fault == "exception")
            {
                throw new InvalidOperationException("Exact-host publication exception injection.");
            }

            setDataResult = dataAccess.SetData(resultIndex, new GH_Mesh(mesh));
            setDataOutcome = setDataResult ? "true" : "false";
        }
        catch (Exception exception)
        {
            setDataResult = false;
            setDataOutcome = "exception";
            setDataExceptionDetail = exception.GetType().Name + ": " + exception.Message;
        }

        // Inspect the actual GH volatile/output references before any dispose decides ownership.
        var ownership = InspectResultOutput(resultOutput, mesh);
        if (setDataResult && ownership != ResultOutputOwnership.None)
        {
            lifecycle.CommitPublish();
            return (true, setDataOutcome, ownership.ToString(), false, false);
        }

        var publicationDetail = setDataOutcome switch
        {
            "false" => $"IGH_DataAccess.SetData=false；Result 输出所有权={ownership}",
            "exception" => $"IGH_DataAccess.SetData 抛出异常；Result 输出所有权={ownership}",
            _ => $"SetData=true 但 Result 未确认当前 Mesh 所有权；输出所有权={ownership}"
        };
        if (setDataExceptionDetail is not null)
        {
            publicationDetail += "；异常=" + setDataExceptionDetail;
        }
        if (ownership == ResultOutputOwnership.Alias)
        {
            publicationDetail += "；宿主输出仍引用候选 Mesh，因此为保护被引用几何而保留它";
        }

        lifecycle.PublishFeedback(DisplaceFeedback.PublicationRejected(publicationDetail, issueGeometry));
        if (ownership == ResultOutputOwnership.Alias)
        {
            // The output still aliases the candidate Mesh. Never dispose referenced geometry and never report
            // GREEN; the exact-host fixture stops at HOST_NOT_QUALIFIED for this unsupported rollback.
            return (true, setDataOutcome, ownership.ToString(), true, false);
        }

        resultOutput.ClearData();
        mesh.Dispose();
        return (true, setDataOutcome, ownership.ToString(), false, true);
    }

    private static ResultOutputOwnership InspectResultOutput(IGH_Param resultOutput, Mesh mesh)
    {
        foreach (var item in resultOutput.VolatileData.AllData(true))
        {
            if (item is GH_Mesh goo && goo.Value is not null)
            {
                return ReferenceEquals(goo.Value, mesh) ? ResultOutputOwnership.Alias : ResultOutputOwnership.Copy;
            }
        }

        return ResultOutputOwnership.None;
    }
}
