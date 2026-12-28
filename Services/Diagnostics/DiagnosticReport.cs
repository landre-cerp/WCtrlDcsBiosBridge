using System.Text;
using System.Text.RegularExpressions;

namespace WCtrlDcsBiosBridge.Services.Diagnostics;

/// <summary>
/// The plain-text version of a diagnostic, made to be pasted into a forum post or an issue.
/// </summary>
internal static class DiagnosticReport
{
    private const int MaxErrorLines = 40;
    private const int MaxLinesPerError = 8;

    // An apostrophe is legal in a folder name (O'Connor), so it does not end the match: hiding
    // a few words too many after a quoted path beats leaving half of a name.
    private static readonly Regex UserFolder = new(
        @"([A-Z]:[\\/]+Users[\\/]+)[^\\/\r\n""]+",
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
            report.AppendLine($"  {test.DeviceName}: lights {sent}, last input: {input}");
        }

        report.AppendLine();
        if (logErrors.Length == 0)
        {
            report.AppendLine("No recent errors in the log.");
        }
        else
        {
            report.AppendLine("Last errors in the log:");
            report.AppendLine(LastErrors(logErrors));
        }

        return MaskUserName(report.ToString());
    }

    /// <summary>
    /// The most recent errors that fit, whole entries only. Long stack traces are cut from the
    /// bottom: the first lines say what failed.
    /// </summary>
    private static string LastErrors(string logErrors)
    {
        var entries = new List<List<string>>();
        foreach (var line in logErrors.Split('\n').Select(l => l.TrimEnd('\r')))
        {
            if (entries.Count == 0 || LogFileAccess.IsEntryHeader(line)) entries.Add([]);
            entries[^1].Add(line);
        }

        var kept = new List<string>();
        foreach (var entry in Enumerable.Reverse(entries))
        {
            if (entry.Count > MaxLinesPerError)
            {
                var cut = entry.Count - (MaxLinesPerError - 1);
                entry.RemoveRange(MaxLinesPerError - 1, cut);
                entry.Add($"   ... ({cut} more lines)");
            }

            if (kept.Count + entry.Count > MaxErrorLines) break;
            kept.InsertRange(0, entry);
        }

        return string.Join(Environment.NewLine, kept);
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
