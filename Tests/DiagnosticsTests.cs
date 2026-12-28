using System.Net;
using System.Net.Sockets;
using System.Text.RegularExpressions;
using System.Xml.Linq;
using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Services.Diagnostics;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class DiagnosticsTests
{
    private const string Folder = @"C:\Users\Jane Doe\Saved Games\DCS";
    private const string OtherFolder = @"C:\Users\Jane Doe\Saved Games\DCS.openbeta";
    private const string ReadmeLine = @"dofile(lfs.writedir() .. [[Scripts\DCS-BIOS\BIOS.lua]])";

    /// <summary>A setup where everything works; each test breaks one thing.</summary>
    private static DiagnosticFacts Healthy() => new(
        new BridgeSnapshot(
            new DcsBiosConfig { DcsBiosJsonLocation = Folder + @"\Scripts\DCS-BIOS\doc\json" },
            BridgeRunning: true, DcsBiosVersion: "0.11.9", AircraftName: "A-10C_2", DeviceNames: ["MCDU"], DeviceTests: []),
        JsonFolderExists: true,
        MetadataJsonPresent: true,
        MissingJsonFiles: [],
        ConfiguredDcsFolder: Folder,
        ExportScripts: [new(Folder, ExportScriptState.Ok)],
        DcsRunning: true,
        Traffic: new TrafficFact(null, 90));

    private static DiagnosticCheck? Verdict(DiagnosticFacts facts) =>
        DiagnosticEvaluator.FindVerdict(DiagnosticEvaluator.Evaluate(facts));

    private static DiagnosticFacts Silent(DiagnosticFacts facts) =>
        facts with { Traffic = new TrafficFact(null, 0) };

    // --- Export.lua ---

    [Theory]
    [InlineData(ReadmeLine, "Ok")]
    [InlineData("dofile(lfs.writedir()..'Scripts/DCS-BIOS/BIOS.lua') -- cockpit", "Ok")]
    [InlineData(@"pcall(dofile, lfs.writedir() .. ""Scripts\\dcs-bios\\BIOS.lua"")", "Ok")]
    [InlineData("-- " + ReadmeLine, "LineCommentedOut")]
    [InlineData("--[[\n" + "dofile('Scripts/DCS-BIOS/BIOS.lua')" + "\n]]", "LineCommentedOut")]
    [InlineData("--[==[\n" + ReadmeLine + "\n]==]", "LineCommentedOut")]
    [InlineData("--[[ SRS ]]\n" + ReadmeLine, "Ok")]
    [InlineData("local bios = [[Scripts\\DCS-BIOS\\BIOS.lua]]\ndofile(lfs.writedir() .. bios)", "Ok")]
    [InlineData("local bios = [[Scripts\\DCS-BIOS\\BIOS.lua]]\n-- dofile(bios)", "LineCommentedOut")]
    [InlineData("local bios = [[Scripts\\DCS-BIOS\\BIOS.lua]]\ndofile(tacview)", "Unclear")]
    [InlineData("dofile(\n  lfs.writedir() .. [[Scripts\\DCS-BIOS\\BIOS.lua]])", "Ok")]
    [InlineData("local Tacviewlfs=require('lfs')", "LineMissing")]
    [InlineData("", "LineMissing")]
    public void ExportLua_IsClassified(string content, string expected) =>
        Assert.Equal(expected, ExportScriptInspector.Classify(content).ToString());

    [Fact]
    public void ExportScript_IsInspectedOnDisk()
    {
        var root = Directory.CreateTempSubdirectory("diag").FullName;
        try
        {
            Assert.Equal(ExportScriptState.BiosLuaMissing, ExportScriptInspector.Inspect(root).State);

            Directory.CreateDirectory(Path.Combine(root, "Scripts", "DCS-BIOS"));
            File.WriteAllText(Path.Combine(root, "Scripts", "DCS-BIOS", "BIOS.lua"), "");
            Assert.Equal(ExportScriptState.ExportLuaMissing, ExportScriptInspector.Inspect(root).State);

            File.WriteAllText(Path.Combine(root, "Scripts", "Export.lua"), ReadmeLine);
            Assert.Equal(ExportScriptState.Ok, ExportScriptInspector.Inspect(root).State);
        }
        finally
        {
            Directory.Delete(root, recursive: true);
        }
    }

    [Theory]
    [InlineData(Folder + @"\Scripts\DCS-BIOS\doc\json", Folder)]
    [InlineData(Folder + @"\Scripts\DCS-BIOS\doc\json\", Folder)]
    [InlineData(@"D:\copies\json", null)]
    [InlineData("", null)]
    public void DcsFolder_IsDerivedFromJsonLocation(string json, string? expected) =>
        Assert.Equal(expected, ExportScriptInspector.DcsFolderFromJsonLocation(json));

    // --- Verdict ---

    [Fact]
    public void HealthySetup_HasNoVerdict() => Assert.Null(Verdict(Healthy()));

    [Fact]
    public void MissingLine_IsBlamedBeforeTheSilenceItCauses()
    {
        var facts = Silent(Healthy()) with { ExportScripts = [new(Folder, ExportScriptState.LineMissing)] };

        Assert.Equal("Diag_Export_NoLine", Verdict(facts)?.MessageKey);
        Assert.Equal(DiagnosticStatus.Fail, Verdict(facts)?.Status);
    }

    [Fact]
    public void MissingLine_IsOnlyAWarningWhenDataArrives()
    {
        var facts = Healthy() with { ExportScripts = [new(Folder, ExportScriptState.LineMissing)] };

        Assert.Equal(DiagnosticStatus.Warning, Verdict(facts)?.Status);
    }

    [Fact]
    public void UnclearScript_IsSuspectOnlyWithoutData()
    {
        var facts = Healthy() with { ExportScripts = [new(Folder, ExportScriptState.Unclear)] };

        Assert.Null(Verdict(facts));
        Assert.Contains(DiagnosticEvaluator.Evaluate(Silent(facts)),
            c => c.MessageKey == "Diag_Export_Unclear" && c.Status == DiagnosticStatus.Warning);
    }

    [Fact]
    public void WhatTheBridgeLearnsDuringTheRun_IsUsed()
    {
        var end = Healthy().Bridge with { Config = new DcsBiosConfig() };
        var start = Healthy();
        start = start with { Bridge = start.Bridge with { AircraftName = null, DcsBiosVersion = null } };

        var facts = start.WithCurrentBridge(end);

        Assert.Null(Verdict(facts));
        Assert.Same(start.Bridge.Config, facts.Bridge.Config);
    }

    [Fact]
    public void CorrectSetupButNoData_FailsOnTraffic() =>
        Assert.Equal("Diag_Traffic_None", Verdict(Silent(Healthy()))?.MessageKey);

    [Fact]
    public void NoDataWithDcsClosed_AsksToStartDcs() =>
        Assert.Equal("Diag_Dcs_NotRunning", Verdict(Silent(Healthy()) with { DcsRunning = false })?.MessageKey);

    [Fact]
    public void DataFromAnotherComputer_IsFine() =>
        Assert.Null(Verdict(Healthy() with { DcsRunning = false }));

    [Fact]
    public void SecondDcsFolder_MattersOnlyWithoutData()
    {
        var facts = Healthy() with
        {
            ExportScripts = [new(Folder, ExportScriptState.Ok), new(OtherFolder, ExportScriptState.ExportLuaMissing)]
        };

        Assert.Null(Verdict(facts));
        Assert.Contains(DiagnosticEvaluator.Evaluate(Silent(facts)), c => c.MessageKey == "Diag_Export_OtherFolder");
        Assert.Equal("Diag_Dcs_NotRunning", Verdict(Silent(facts) with { DcsRunning = false })?.MessageKey);
    }

    [Fact]
    public void PortFailure_IsReportedOnce()
    {
        var checks = DiagnosticEvaluator.Evaluate(Healthy() with { Traffic = new TrafficFact("in use", 0) });

        Assert.Equal("Diag_Port_Failed", Assert.Single(checks, c => c.Status == DiagnosticStatus.Fail).MessageKey);
    }

    [Theory]
    [InlineData("0.11.4", "Diag_Version_Old")]
    [InlineData("v0.11.4-beta", "Diag_Version_Old")]
    [InlineData("0.11.9", null)]
    [InlineData("0.12.0", null)]
    [InlineData("nightly", null)]
    [InlineData(null, "Diag_Version_Unknown")]
    public void Version_IsComparedToTheMinimum(string? version, string? expected)
    {
        var facts = Healthy();
        facts = facts with { Bridge = facts.Bridge with { DcsBiosVersion = version } };

        Assert.Equal(expected, Verdict(facts)?.MessageKey);
    }

    [Theory]
    [InlineData(null, "Diag_Aircraft_None")]
    [InlineData("Su-25T", "Diag_Aircraft_Unsupported")]
    public void Aircraft_ProblemIsReported(string? name, string expected)
    {
        var facts = Healthy();
        facts = facts with { Bridge = facts.Bridge with { AircraftName = name } };

        Assert.Equal(expected, Verdict(facts)?.MessageKey);
    }

    [Fact]
    public void StoppedBridge_IsNotAFailure()
    {
        var facts = Healthy();
        facts = facts with { Bridge = facts.Bridge with { BridgeRunning = false } };

        Assert.Equal(DiagnosticStatus.NotChecked, Verdict(facts)?.Status);
        Assert.Equal("Diag_NeedsBridge", Verdict(facts)?.MessageKey);
    }

    // --- Report ---

    [Fact]
    public void Report_HidesTheUserName()
    {
        var report = DiagnosticReport.Build("1.0", "Windows", DateTime.UnixEpoch,
            DiagnosticEvaluator.Evaluate(Healthy()),
            (key, args) => key + " " + string.Join(" ", args),
            [new DeviceTestResult("MCDU", null, "LineSelectLeft1"), new DeviceTestResult("PAP-3", "gone", null)],
            "2026-01-01 00:00:00.0|ERROR|x at c:/users/Jane Doe/app/log.txt");

        Assert.DoesNotContain("Jane", report);
        Assert.Contains("MCDU: lights sent, last input: LineSelectLeft1", report);
        Assert.Contains("PAP-3: lights failed (gone), last input: none", report);
        Assert.Contains(@"C:\Users\<user>\Saved Games\DCS", report);
        Assert.Contains("c:/users/<user>/app/log.txt", report);
    }

    [Fact]
    public void Report_HidesAUserNameWithAnApostrophe() =>
        Assert.Equal(@"C:\Users\<user>\Saved Games",
            DiagnosticReport.MaskUserName(@"C:\Users\Jane O'Connor\Saved Games"));

    [Fact]
    public void Report_KeepsTheMessageOfALongError()
    {
        static string Error(string message, int frames) => string.Join("\n",
            Enumerable.Range(1, frames).Select(i => $"   at Frame{i}()").Prepend($"2026-01-01 00:00:00.0|ERROR|{message}"));

        var report = DiagnosticReport.Build("1.0", "Windows", DateTime.UnixEpoch, [], (key, _) => key, [],
            Error("first", 60) + "\n" + Error("second", 60));

        Assert.Contains("|ERROR|first", report);
        Assert.Contains("|ERROR|second", report);
        Assert.Contains("Frame6()", report);
        Assert.DoesNotContain("Frame7()", report);
        Assert.Contains("(54 more lines)", report);
    }

    // --- Probe ---

    [Fact]
    public async Task Probe_CountsPacketsNextToAnotherListener()
    {
        const string group = "239.255.50.11";   // not DCS-BIOS's own, in case DCS is running
        using var other = new UdpClient();
        other.Client.SetSocketOption(SocketOptionLevel.Socket, SocketOptionName.ReuseAddress, true);
        other.Client.Bind(new IPEndPoint(IPAddress.Any, 0));
        var port = ((IPEndPoint)other.Client.LocalEndPoint!).Port;

        var probe = DcsBiosTrafficProbe.ListenAsync(group, port, TimeSpan.FromSeconds(1));
        using var sender = new UdpClient();
        for (var i = 0; i < 5; i++)
        {
            await sender.SendAsync(new byte[] { 0x55 }, 1, group, port);
            await Task.Delay(50);
        }

        var result = await probe;
        Assert.Null(result.Error);
        Assert.True(result.Packets > 0);
    }

    [Fact]
    public async Task Probe_ReportsAPortItCannotOpen()
    {
        using var owner = new UdpClient { ExclusiveAddressUse = true };
        owner.Client.Bind(new IPEndPoint(IPAddress.Any, 0));
        var port = ((IPEndPoint)owner.Client.LocalEndPoint!).Port;

        var result = await DcsBiosTrafficProbe.ListenAsync("239.255.50.11", port, TimeSpan.FromMilliseconds(100));

        Assert.NotNull(result.Error);
    }

    // --- Strings ---

    /// <summary>A key missing from one language throws only when that line is shown, in that
    /// language, to someone whose setup is already broken.</summary>
    [Fact]
    public void EveryDiagnosticString_ExistsInEveryLanguageWithTheSamePlaceholders()
    {
        var root = new DirectoryInfo(AppContext.BaseDirectory);
        while (root != null && !File.Exists(Path.Combine(root.FullName, "WCtrlDcsBiosBridge.slnx"))) root = root.Parent;
        Assert.NotNull(root);

        Dictionary<string, string> Load(string language) =>
            XDocument.Load(Path.Combine(root.FullName, "Strings", language, "Resources.resw"))
                .Descendants("data")
                .Where(d => d.Attribute("name")!.Value.StartsWith("Diag") || d.Attribute("name")!.Value.StartsWith("DeviceTest_"))
                .ToDictionary(d => d.Attribute("name")!.Value,
                              d => string.Join(",", Regex.Matches(d.Element("value")!.Value, @"\{\d\}")
                                  .Select(m => m.Value).Distinct().Order()));

        var source = string.Concat(
            File.ReadAllText(Path.Combine(root.FullName, "Services", "Diagnostics", "DiagnosticEvaluator.cs")),
            File.ReadAllText(Path.Combine(root.FullName, "UI", "DiagnosticsPanel.xaml.cs")),
            File.ReadAllText(Path.Combine(root.FullName, "UI", "DeviceTestPanel.xaml.cs")),
            File.ReadAllText(Path.Combine(root.FullName, "MainWindow.xaml.cs")));
        var used = Regex.Matches(source, @"""((?:Diag(?:nostics)?|DeviceTest)_\w+)""").Select(m => m.Groups[1].Value).ToHashSet();

        var english = Load("en-us");
        Assert.Equal(used.Order(), english.Keys.Order());
        foreach (var language in new[] { "fr-fr", "de-de", "es-es" })
            Assert.Equal(english.OrderBy(p => p.Key), Load(language).OrderBy(p => p.Key));
    }
}
