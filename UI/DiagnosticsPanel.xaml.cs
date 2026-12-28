using Microsoft.UI.Xaml;
using Microsoft.UI.Xaml.Controls;
using Microsoft.UI.Xaml.Media;
using NLog;
using WCtrlDcsBiosBridge.Common;
using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Services;
using WCtrlDcsBiosBridge.Services.Diagnostics;
using Windows.ApplicationModel.DataTransfer;

namespace WCtrlDcsBiosBridge.UI;

/// <summary>
/// In-window overlay that follows the data from DCS to the devices and says where it stops.
/// See ConfigPanel.xaml.cs for why this is not a window of its own.
/// </summary>
public sealed partial class DiagnosticsPanel : UserControl
{
    private static readonly Logger Logger = LogManager.GetCurrentClassLogger();

    private Func<BridgeSnapshot>? _snapshot;
    private IReadOnlyList<DiagnosticCheck> _checks = [];
    private IReadOnlyList<DeviceTestResult> _deviceTests = [];
    private TaskCompletionSource? _tcs;
    private bool _running;

    public DiagnosticsPanel()
    {
        InitializeComponent();
        Retranslate();
    }

    public void Retranslate()
    {
        DiagnosticsHeader.Text = Strings.Get("Diagnostics_Header");
        RunAgainButton.Content = Strings.Get("Diagnostics_RunAgain");
        CopyButton.Content = Strings.Get("Diagnostics_Copy");
        CloseButton.Content = Strings.Get("LogViewerCloseButtonControl");
    }

    /// <summary>
    /// Runs the diagnostic and returns a task that completes when the user closes the panel.
    /// </summary>
    /// <param name="snapshot">Called on the UI thread, at the start and end of every run.</param>
    internal Task ShowAsync(Func<BridgeSnapshot> snapshot)
    {
        _snapshot = snapshot;
        _tcs = new TaskCompletionSource();
        var closed = _tcs.Task;

        _ = RunAsync();
        return closed;
    }

    private async Task RunAsync()
    {
        // Closing and reopening while one is still listening lets that one finish and fill
        // the panel; a second would only race it.
        if (_running || _snapshot == null) return;

        SetRunning(true);
        try
        {
            var facts = await DiagnosticCollector.CollectAsync(_snapshot());
            facts = facts.WithCurrentBridge(_snapshot());
            _checks = DiagnosticEvaluator.Evaluate(facts);
            _deviceTests = facts.Bridge.DeviceTests;
            ShowChecks();
        }
        catch (Exception ex)
        {
            Logger.Error(ex, "Diagnostic failed");
            VerdictText.Text = Strings.Format("Diagnostics_FailedFormat", ex.Message);
        }
        finally
        {
            SetRunning(false);
        }
    }

    private void SetRunning(bool running)
    {
        _running = running;
        RunAgainButton.IsEnabled = !running;
        Progress.Visibility = running ? Visibility.Visible : Visibility.Collapsed;

        if (running)
        {
            _checks = [];
            ChecksPanel.Children.Clear();
            StatusText.Visibility = Visibility.Collapsed;
            VerdictText.Text = Strings.Get("Diagnostics_Running");
        }

        CopyButton.IsEnabled = _checks.Count > 0;
    }

    private void ShowChecks()
    {
        VerdictText.Text = DiagnosticEvaluator.FindVerdict(_checks) is { } verdict
            ? Strings.Format(verdict.MessageKey, verdict.Args)
            : Strings.Get("Diagnostics_AllGood");

        ChecksPanel.Children.Clear();
        foreach (var check in _checks) ChecksPanel.Children.Add(BuildRow(check));
    }

    private static Grid BuildRow(DiagnosticCheck check)
    {
        var (glyph, color) = check.Status switch
        {
            DiagnosticStatus.Pass => ("✔\uFE0E", Windows.UI.Color.FromArgb(0xFF, 0x43, 0xA0, 0x47)),
            DiagnosticStatus.Warning => ("⚠\uFE0E", Windows.UI.Color.FromArgb(0xFF, 0xD0, 0x8A, 0x10)),
            DiagnosticStatus.Fail => ("✖\uFE0E", Windows.UI.Color.FromArgb(0xFF, 0xE0, 0x4A, 0x4A)),
            _ => ("–", Windows.UI.Color.FromArgb(0xFF, 0x88, 0x88, 0x88))
        };

        var row = new Grid { Margin = new Thickness(0, 5, 0, 5) };
        row.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(26) });
        row.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(1, GridUnitType.Star) });

        row.Children.Add(new TextBlock
        {
            Text = glyph,
            FontSize = 14,
            // The default font falls back to colour emoji for these, which ignore Foreground.
            FontFamily = new FontFamily("Segoe UI Symbol"),
            Foreground = new SolidColorBrush(color)
        });

        var text = new StackPanel();
        text.Children.Add(new TextBlock
        {
            Text = Strings.Get(check.TitleKey),
            FontSize = 12,
            FontWeight = Microsoft.UI.Text.FontWeights.SemiBold
        });
        text.Children.Add(new TextBlock
        {
            Text = Strings.Format(check.MessageKey, check.Args),
            FontSize = 12,
            TextWrapping = TextWrapping.Wrap,
            IsTextSelectionEnabled = true,
            Foreground = (Brush)Application.Current.Resources["HelpTextForeground"]
        });
        Grid.SetColumn(text, 1);
        row.Children.Add(text);

        return row;
    }

    private async void CopyButton_Click(object sender, RoutedEventArgs e)
    {
        var checks = _checks;
        var deviceTests = _deviceTests;
        if (checks.Count == 0) return;

        CopyButton.IsEnabled = false;
        try
        {
            // Off the UI thread: the log is never trimmed, and all of it is read to find its end.
            var logErrors = await Task.Run(ReadLogErrors);

            var package = new DataPackage();
            package.SetText(DiagnosticReport.Build(
                AppVersionProvider.GetAppVersion(),
                Environment.OSVersion.VersionString,
                DateTime.Now,
                checks,
                // Always English: whoever helps on the forum has to be able to read it.
                (key, args) => Strings.FormatIn(LanguagePreference.English, key, args),
                deviceTests,
                logErrors));
            Clipboard.SetContent(package);

            StatusText.Text = Strings.Get("Diagnostics_Copied");
        }
        catch (Exception ex)
        {
            Logger.Warn(ex, "Failed to copy the diagnostic report");
            StatusText.Text = Strings.Format("Diagnostics_FailedFormat", ex.Message);
        }

        // A run started meanwhile owns the panel now.
        if (_running) return;

        StatusText.Visibility = Visibility.Visible;
        CopyButton.IsEnabled = _checks.Count > 0;
    }

    /// <summary>An unreadable log must not cost the user the rest of the report.</summary>
    private static string ReadLogErrors()
    {
        try
        {
            var path = LogFileAccess.ResolvePath();
            return path != null && File.Exists(path)
                ? LogFileAccess.FilterErrors(LogFileAccess.ReadTail(path))
                : string.Empty;
        }
        catch (Exception ex)
        {
            Logger.Warn(ex, "Failed to read the log for the diagnostic report");
            return $"(log could not be read: {ex.Message})";
        }
    }

    private async void RunAgainButton_Click(object sender, RoutedEventArgs e) => await RunAsync();

    private void CloseButton_Click(object sender, RoutedEventArgs e)
    {
        _tcs?.TrySetResult();
        _tcs = null;
    }
}
