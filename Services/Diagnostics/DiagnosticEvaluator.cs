using WCtrlDcsBiosBridge.Aircrafts;

namespace WCtrlDcsBiosBridge.Services.Diagnostics;

internal enum DiagnosticStatus
{
    Pass,
    Warning,
    Fail,

    /// <summary>Could not be judged, because something it depends on is not there yet.</summary>
    NotChecked
}

/// <summary>
/// One line of the diagnostic. Carries a resource key and raw arguments rather than text, so
/// the panel can show it in the user's language and the report can be written in English.
/// </summary>
internal sealed record DiagnosticCheck(
    string TitleKey, DiagnosticStatus Status, string MessageKey, params object[] Args);

/// <summary>Turns observed facts into the lines the user reads. No I/O, so it is testable.</summary>
internal static class DiagnosticEvaluator
{
    /// <summary>The DCS-BIOS version the README asks for.</summary>
    public static readonly Version MinimumDcsBiosVersion = new(0, 11, 9);

    /// <summary>In the order data travels, so the first failure is the one to fix first.</summary>
    public static IReadOnlyList<DiagnosticCheck> Evaluate(DiagnosticFacts facts) =>
    [
        CheckJson(facts),
        CheckExportScript(facts),
        CheckDcs(facts),
        CheckPort(facts),
        CheckTraffic(facts),
        CheckVersion(facts),
        CheckAircraft(facts),
        CheckDevices(facts)
    ];

    /// <summary>
    /// The line to act on first: the first failure, else the first warning, else the first
    /// thing that could not be checked. Null when everything passed.
    /// </summary>
    public static DiagnosticCheck? FindVerdict(IReadOnlyList<DiagnosticCheck> checks) =>
        checks.FirstOrDefault(c => c.Status == DiagnosticStatus.Fail)
        ?? checks.FirstOrDefault(c => c.Status == DiagnosticStatus.Warning)
        ?? checks.FirstOrDefault(c => c.Status == DiagnosticStatus.NotChecked);

    private static bool HasTraffic(DiagnosticFacts facts) => facts.Traffic.Packets > 0;

    private static DiagnosticCheck CheckJson(DiagnosticFacts facts)
    {
        const string title = "Diag_Json";
        var path = facts.Bridge.Config.DcsBiosJsonLocation;

        if (string.IsNullOrWhiteSpace(path))
            return new(title, DiagnosticStatus.Fail, "Diag_Json_NotSet");
        if (!facts.JsonFolderExists)
            return new(title, DiagnosticStatus.Fail, "Diag_Json_NotFound", path);
        if (!facts.MetadataJsonPresent)
            return new(title, DiagnosticStatus.Fail, "Diag_Json_NoMetadata", path);
        if (facts.MissingJsonFiles.Count > 0)
            return new(title, DiagnosticStatus.Warning, "Diag_Json_Missing", string.Join(", ", facts.MissingJsonFiles));

        return new(title, DiagnosticStatus.Pass, "Diag_Json_Ok", path);
    }

    private static DiagnosticCheck CheckExportScript(DiagnosticFacts facts)
    {
        const string title = "Diag_Export";
        var scripts = facts.ExportScripts;

        if (scripts.Count == 0)
        {
            return new(title, HasTraffic(facts) ? DiagnosticStatus.NotChecked : DiagnosticStatus.Warning,
                       "Diag_Export_NoFolder");
        }

        // The folder the app is configured for is the one the user most likely flies. Without
        // one, a single correct folder is enough to stop suspecting the script.
        var configured = scripts.FirstOrDefault(s =>
            string.Equals(s.DcsFolder, facts.ConfiguredDcsFolder, StringComparison.OrdinalIgnoreCase));
        var main = configured
                   ?? scripts.FirstOrDefault(s => s.State == ExportScriptState.Ok)
                   ?? scripts[0];

        // The script may well load it in its own way: only the lack of data makes that suspect.
        if (main.State == ExportScriptState.Unclear)
        {
            return HasTraffic(facts)
                ? new(title, DiagnosticStatus.Pass, "Diag_Export_Ok", main.DcsFolder)
                : new(title, DiagnosticStatus.Warning, MessageFor(main.State), main.DcsFolder);
        }

        if (main.State != ExportScriptState.Ok)
        {
            // Data coming in proves DCS loads DCS-BIOS from somewhere, whatever this file says.
            var status = HasTraffic(facts) ? DiagnosticStatus.Warning : DiagnosticStatus.Fail;
            return new(title, status, MessageFor(main.State), main.DcsFolder);
        }

        // A second DCS folder without DCS-BIOS is usually a leftover, but it is the answer
        // when DCS is running and nothing arrives.
        var other = scripts.FirstOrDefault(s => s.State is not (ExportScriptState.Ok or ExportScriptState.Unclear));
        if (other != null && facts.DcsRunning && !HasTraffic(facts))
            return new(title, DiagnosticStatus.Warning, "Diag_Export_OtherFolder", main.DcsFolder, other.DcsFolder);

        return new(title, DiagnosticStatus.Pass, "Diag_Export_Ok", main.DcsFolder);
    }

    private static string MessageFor(ExportScriptState state) => state switch
    {
        ExportScriptState.BiosLuaMissing => "Diag_Export_NoBiosLua",
        ExportScriptState.ExportLuaMissing => "Diag_Export_NoFile",
        ExportScriptState.LineMissing => "Diag_Export_NoLine",
        ExportScriptState.LineCommentedOut => "Diag_Export_Commented",
        ExportScriptState.Unclear => "Diag_Export_Unclear",
        ExportScriptState.Unreadable => "Diag_Export_Unreadable",
        _ => "Diag_Export_Ok"
    };

    private static DiagnosticCheck CheckDcs(DiagnosticFacts facts)
    {
        const string title = "Diag_Dcs";

        if (facts.DcsRunning) return new(title, DiagnosticStatus.Pass, "Diag_Dcs_Ok");

        return HasTraffic(facts)
            ? new(title, DiagnosticStatus.Pass, "Diag_Dcs_Remote")
            : new(title, DiagnosticStatus.Warning, "Diag_Dcs_NotRunning");
    }

    private static DiagnosticCheck CheckPort(DiagnosticFacts facts)
    {
        const string title = "Diag_Port";
        var config = facts.Bridge.Config;

        return facts.Traffic.Error is { } error
            ? new(title, DiagnosticStatus.Fail, "Diag_Port_Failed", config.ReceivePortUdp, error)
            : new(title, DiagnosticStatus.Pass, "Diag_Port_Ok", config.ReceiveFromIpUdp, config.ReceivePortUdp);
    }

    private static DiagnosticCheck CheckTraffic(DiagnosticFacts facts)
    {
        const string title = "Diag_Traffic";

        if (HasTraffic(facts))
            return new(title, DiagnosticStatus.Pass, "Diag_Traffic_Ok", facts.Traffic.Packets);
        if (facts.Traffic.Error != null)
            return new(title, DiagnosticStatus.NotChecked, "Diag_Traffic_NoPort");

        return facts.DcsRunning
            ? new(title, DiagnosticStatus.Fail, "Diag_Traffic_None")
            : new(title, DiagnosticStatus.NotChecked, "Diag_Traffic_NoDcs");
    }

    private static DiagnosticCheck CheckVersion(DiagnosticFacts facts)
    {
        const string title = "Diag_Version";
        var version = facts.Bridge.DcsBiosVersion;

        if (WaitingOnBridge(facts, title) is { } waiting) return waiting;
        if (string.IsNullOrEmpty(version))
            return new(title, DiagnosticStatus.NotChecked, "Diag_Version_Unknown");

        return IsOlderThanMinimum(version)
            ? new(title, DiagnosticStatus.Warning, "Diag_Version_Old", version, MinimumDcsBiosVersion)
            : new(title, DiagnosticStatus.Pass, "Diag_Version_Ok", version);
    }

    /// <summary>False for a version that cannot be read: a nightly build is no reason to tell
    /// someone to downgrade.</summary>
    private static bool IsOlderThanMinimum(string version)
    {
        var number = version.Trim().TrimStart('v', 'V').Split('-', '+', ' ')[0];
        return Version.TryParse(number, out var parsed) && parsed < MinimumDcsBiosVersion;
    }

    private static DiagnosticCheck CheckAircraft(DiagnosticFacts facts)
    {
        const string title = "Diag_Aircraft";
        var name = facts.Bridge.AircraftName;

        if (WaitingOnBridge(facts, title) is { } waiting) return waiting;
        if (string.IsNullOrEmpty(name))
            return new(title, DiagnosticStatus.Warning, "Diag_Aircraft_None");

        return AircraftRegistry.FindByDcsBiosName(name) is { } descriptor
            ? new(title, DiagnosticStatus.Pass, "Diag_Aircraft_Ok", descriptor.DisplayName, name)
            : new(title, DiagnosticStatus.Warning, "Diag_Aircraft_Unsupported", name);
    }

    /// <summary>The version and the aircraft are read by the bridge, from live data.</summary>
    private static DiagnosticCheck? WaitingOnBridge(DiagnosticFacts facts, string title)
    {
        if (!facts.Bridge.BridgeRunning)
            return new(title, DiagnosticStatus.NotChecked, "Diag_NeedsBridge");

        return HasTraffic(facts) ? null : new(title, DiagnosticStatus.NotChecked, "Diag_NeedsTraffic");
    }

    private static DiagnosticCheck CheckDevices(DiagnosticFacts facts)
    {
        const string title = "Diag_Devices";
        var names = facts.Bridge.DeviceNames;

        return names.Count == 0
            ? new(title, DiagnosticStatus.Fail, "Diag_Devices_None")
            : new(title, DiagnosticStatus.Pass, "Diag_Devices_Ok", string.Join(", ", names));
    }
}
