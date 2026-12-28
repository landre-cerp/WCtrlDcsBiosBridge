using System.Diagnostics;
using WCtrlDcsBiosBridge.Config;

namespace WCtrlDcsBiosBridge.Services.Diagnostics;

/// <summary>What only the main window knows, captured when the diagnostic starts and again when it ends.</summary>
internal sealed record BridgeSnapshot(
    DcsBiosConfig Config,
    bool BridgeRunning,
    string? DcsBiosVersion,
    string? AircraftName,
    IReadOnlyList<string> DeviceNames,
    IReadOnlyList<DeviceTestResult> DeviceTests);

/// <summary>Everything the diagnostic observed, before any judgement about it.</summary>
internal sealed record DiagnosticFacts(
    BridgeSnapshot Bridge,
    bool JsonFolderExists,
    bool MetadataJsonPresent,
    IReadOnlyList<string> MissingJsonFiles,
    string? ConfiguredDcsFolder,
    IReadOnlyList<ExportScriptFact> ExportScripts,
    bool DcsRunning,
    TrafficFact Traffic);

internal static class DiagnosticFactsExtensions
{
    /// <summary>
    /// Takes in what the bridge learned while the diagnostic was listening. The configuration
    /// stays the one that was tested.
    /// </summary>
    public static DiagnosticFacts WithCurrentBridge(this DiagnosticFacts facts, BridgeSnapshot current) =>
        facts with { Bridge = current with { Config = facts.Bridge.Config } };
}

internal static class DiagnosticCollector
{
    private const string MetadataJson = "MetadataStart.json";

    private static readonly string[] DcsProcessNames = ["DCS", "DCS_server"];

    public static async Task<DiagnosticFacts> CollectAsync(BridgeSnapshot bridge, TimeSpan? listenFor = null)
    {
        var config = bridge.Config;
        var traffic = DcsBiosTrafficProbe.ListenAsync(
            config.ReceiveFromIpUdp, config.ReceivePortUdp, listenFor ?? DcsBiosTrafficProbe.DefaultDuration);

        // Off the UI thread: Saved Games can sit on a slow or sleeping disk.
        return await Task.Run(async () =>
        {
            var json = config.DcsBiosJsonLocation;
            var jsonExists = Directory.Exists(json);
            var configuredFolder = ExportScriptInspector.DcsFolderFromJsonLocation(json);

            return new DiagnosticFacts(
                bridge,
                jsonExists,
                jsonExists && File.Exists(Path.Combine(json, MetadataJson)),
                ConfigManager.GetMissingExpectedJsonFiles(json),
                configuredFolder,
                InspectDcsFolders(configuredFolder),
                IsDcsRunning(),
                await traffic.ConfigureAwait(false));
        });
    }

    private static List<ExportScriptFact> InspectDcsFolders(string? configuredFolder)
    {
        var folders = DcsBiosJsonLocationDetector.GetDcsFolders().ToList();
        if (configuredFolder != null) folders.Insert(0, configuredFolder);

        return folders
            .Distinct(StringComparer.OrdinalIgnoreCase)
            .Select(ExportScriptInspector.Inspect)
            .ToList();
    }

    private static bool IsDcsRunning()
    {
        foreach (var name in DcsProcessNames)
        {
            var processes = Process.GetProcessesByName(name);
            foreach (var process in processes) process.Dispose();
            if (processes.Length > 0) return true;
        }

        return false;
    }
}
