using System.Text;
using System.Text.RegularExpressions;

namespace WCtrlDcsBiosBridge.Services.Diagnostics;

/// <summary>
/// The plain-text version of a diagnostic, made to be pasted into a forum post or an issue.
/// </summary>
internal static class DiagnosticReport
{
    private const int MaxErrorLines = 40;

    private static readonly Regex UserFolder = new(
        @"([A-Z]:[\\/]+Users[\\/]+)[^\\/\r\n""']+",
        RegexOptions.IgnoreCase | RegexOptions.Compiled);

    /// <param name="format">Resolves a resource key and its arguments to text.</param>
    /// <param name="deviceTests">What the last device test found, empty when none was run.</param>
    /// <param name="logErrors">ERROR and FATAL log entries, or empty.</param>
    public static string Build(
        string appVersion,
        string osVersion,
        DateTime time,
        IReadOnlyList<DiagnosticCheck> checks,
        Func<string, object[], string> format,
        IReadOnlyList<DeviceTestResult> deviceTests,
        string logErrors)
    {
        var report = new StringBuilder();
        report.AppendLine($"WCtrlDcsBiosBridge diagnostic - {time:yyyy-MM-dd HH:mm}");
        report.AppendLine($"App {appVersion} | {osVersion}");
        report.AppendLine();

        foreach (var check in checks)
        {
            report.AppendLine(
                $"[{Label(check.Status)}] {format(check.TitleKey, [])}: {format(check.MessageKey, check.Args)}");
        }

        report.AppendLine();
        report.AppendLine(deviceTests.Count == 0 ? "Device test: not run." : "Device test:");
        foreach (var test in deviceTests)
        {
            var sent = test.Error is { } error ? $"failed ({error})" : "sent";
            var input = test.LastInput ?? "none";
            var seen = test.SeenLit switch { true => "yes", false => "NO", _ => "not answered" };
            report.AppendLine($"  {test.DeviceName}: lights {sent}, seen lit: {seen}, last input: {input}");
        }

        report.AppendLine();
        if (logErrors.Length == 0)
        {
            report.AppendLine("No recent errors in the log.");
        }
        else
        {
            report.AppendLine("Last errors in the log:");
            report.AppendLine(LogFileAccess.TailLines(new StringReader(logErrors), MaxErrorLines));
        }

        return MaskUserName(report.ToString());
    }

    /// <summary>
    /// Hides the Windows account name in every path: it is often a real name, and this text is
    /// meant for public places.
    /// </summary>
    public static string MaskUserName(string text) => UserFolder.Replace(text, "$1<user>");

    private static string Label(DiagnosticStatus status) => status switch
    {
        DiagnosticStatus.Pass => " OK ",
        DiagnosticStatus.Warning => "WARN",
        DiagnosticStatus.Fail => "FAIL",
        _ => " -- "
    };
}
