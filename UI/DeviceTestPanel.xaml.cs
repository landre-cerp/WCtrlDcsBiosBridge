using Microsoft.UI.Xaml;
using Microsoft.UI.Xaml.Controls;
using Microsoft.UI.Xaml.Media;
using NLog;
using WCtrlDcsBiosBridge.Common;
using WCtrlDcsBiosBridge.Devices;
using WCtrlDcsBiosBridge.Services.Diagnostics;

namespace WCtrlDcsBiosBridge.UI;

/// <summary>
/// In-window overlay that lights everything on every connected device and shows the controls
/// used on them, so a USB problem can be told from a DCS one. The bridge must not be running:
/// both would write to the devices.
/// </summary>
public sealed partial class DeviceTestPanel : UserControl
{
    private static readonly Logger Logger = LogManager.GetCurrentClassLogger();
    private static readonly TimeSpan LitFor = TimeSpan.FromSeconds(60);

    private readonly DispatcherTimer _turnOffTimer = new() { Interval = LitFor };
    private readonly List<Row> _rows = [];
    private TaskCompletionSource? _tcs;

    public DeviceTestPanel()
    {
        InitializeComponent();
        _turnOffTimer.Tick += TurnOffTimer_Tick;
        Retranslate();
    }

    public void Retranslate()
    {
        DeviceTestHeader.Text = Strings.Get("DeviceTest_Header");
        LightAgainButton.Content = Strings.Get("DeviceTest_LightAgain");
        CloseDeviceTestButton.Content = Strings.Get("LogViewerCloseButtonControl");
    }

    /// <summary>
    /// Runs the test until the user closes the panel. When this returns, the devices are dark
    /// and nothing here writes to them any more.
    /// </summary>
    internal async Task<IReadOnlyList<DeviceTestResult>> ShowAsync(IReadOnlyList<DeviceInfo> devices)
    {
        foreach (var device in devices)
        {
            var row = new Row(DeviceTester.For(device), DispatcherQueue);
            _rows.Add(row);
            DevicesPanel.Children.Add(row.Element);
        }

        LightAgainButton.IsEnabled = _rows.Count > 0;
        CloseDeviceTestButton.IsEnabled = true;
        _tcs = new TaskCompletionSource();
        var closed = _tcs.Task;

        LightAll();
        await closed;

        _turnOffTimer.Stop();
        CloseDeviceTestButton.IsEnabled = false;
        LightAgainButton.IsEnabled = false;

        var results = _rows.Select(r => r.Result).ToList();
        await Task.WhenAll(_rows.Select(r => r.FinishAsync()));

        _rows.Clear();
        DevicesPanel.Children.Clear();
        return results;
    }

    private void LightAll()
    {
        if (_rows.Count == 0)
        {
            InstructionText.Text = Strings.Get("Diag_Devices_None");
            return;
        }

        InstructionText.Text = Strings.Get("DeviceTest_Instruction");
        foreach (var row in _rows) row.LightAll();

        _turnOffTimer.Stop();
        _turnOffTimer.Start();
    }

    private void TurnOffTimer_Tick(object? sender, object e)
    {
        _turnOffTimer.Stop();
        InstructionText.Text = Strings.Get("DeviceTest_TimedOut");
        foreach (var row in _rows) row.TurnOff();
    }

    private void LightAgainButton_Click(object sender, RoutedEventArgs e) => LightAll();

    private void CloseButton_Click(object sender, RoutedEventArgs e)
    {
        _tcs?.TrySetResult();
        _tcs = null;
    }

    /// <summary>One device: its tester and the controls that show how it is doing.</summary>
    private sealed class Row
    {
        private readonly DeviceTester _tester;
        private readonly Microsoft.UI.Dispatching.DispatcherQueue _dispatcher;
        private readonly TextBlock _sent = Detail();
        private readonly TextBlock _input = Detail();

        private string? _error;
        private string? _lastInput;
        private bool? _seenLit;
        private bool _unplugged;

        public Row(DeviceTester tester, Microsoft.UI.Dispatching.DispatcherQueue dispatcher)
        {
            _tester = tester;
            _dispatcher = dispatcher;
            Element = Build();

            _sent.Text = Strings.Get("DeviceTest_Sending");
            _input.Text = Strings.Get("DeviceTest_NoInput");

            _tester.ControlUsed += control => _dispatcher.TryEnqueue(() =>
            {
                _lastInput = control;
                _input.Text = Strings.Format("DeviceTest_InputFormat", control);
                _input.Foreground = (Brush)Application.Current.Resources["CardConnectedDotBrush"];
            });
            _tester.Disconnected += () => _dispatcher.TryEnqueue(() =>
            {
                _unplugged = true;
                ShowError(Strings.Get("DeviceTest_Unplugged"), "unplugged during the test");
            });
        }

        public FrameworkElement Element { get; }

        public DeviceTestResult Result => new(_tester.DeviceName, _error, _lastInput, _seenLit);

        public void LightAll() => _ = SendAsync(_tester.LightAll);

        public void TurnOff() => _ = SendAsync(_tester.TurnOff);

        public async Task FinishAsync()
        {
            await SendAsync(_tester.Finish);
            _tester.Dispose();
        }

        private async Task SendAsync(Action send)
        {
            try
            {
                await Task.Run(send);
                if (_unplugged) return;

                _error = null;
                _sent.Text = Strings.Get("DeviceTest_Sent");
                _sent.Foreground = (Brush)Application.Current.Resources["HelpTextForeground"];
            }
            catch (Exception ex)
            {
                Logger.Warn(ex, $"Device test failed on {_tester.DeviceName}");
                if (!_unplugged) ShowError(Strings.Format("DeviceTest_SendFailedFormat", ex.Message), ex.Message);
            }
        }

        private void ShowError(string shown, string reported)
        {
            _error = reported;
            _sent.Text = shown;
            _sent.Foreground = new SolidColorBrush(Windows.UI.Color.FromArgb(0xFF, 0xE0, 0x4A, 0x4A));
        }

        private Border Build()
        {
            var identify = new Button { Content = Strings.Get("DeviceTest_Identify"), FontSize = 12 };
            identify.Click += async (_, _) =>
            {
                identify.IsEnabled = false;
                await SendAsync(_tester.Identify);
                identify.IsEnabled = true;
            };

            var name = new TextBlock
            {
                Text = _tester.DeviceName,
                FontSize = 13,
                FontWeight = Microsoft.UI.Text.FontWeights.SemiBold,
                TextWrapping = TextWrapping.Wrap,
                VerticalAlignment = VerticalAlignment.Center
            };

            var header = new Grid();
            header.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(1, GridUnitType.Star) });
            header.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
            Grid.SetColumn(identify, 1);
            header.Children.Add(name);
            header.Children.Add(identify);

            var question = Detail();
            question.Text = Strings.Get("DeviceTest_Question");
            question.VerticalAlignment = VerticalAlignment.Center;
            question.Margin = new Thickness(0, 0, 12, 0);

            var answers = new StackPanel { Orientation = Orientation.Horizontal };
            answers.Children.Add(question);
            answers.Children.Add(Answer("DeviceTest_Yes", true));
            answers.Children.Add(Answer("DeviceTest_No", false));

            var content = new StackPanel();
            content.Children.Add(header);
            content.Children.Add(_sent);
            content.Children.Add(_input);
            content.Children.Add(answers);

            return new Border
            {
                BorderBrush = (Brush)Application.Current.Resources["CardBorderBrush"],
                BorderThickness = new Thickness(1),
                CornerRadius = new CornerRadius(6),
                Padding = new Thickness(10, 6, 10, 4),
                Margin = new Thickness(0, 0, 0, 8),
                Child = content
            };
        }

        private RadioButton Answer(string key, bool lit)
        {
            // Grouped by their parent panel, so each device has its own pair.
            var button = new RadioButton { Content = Strings.Get(key), FontSize = 12, MinWidth = 64 };
            button.Checked += (_, _) => _seenLit = lit;
            return button;
        }

        private static TextBlock Detail() => new()
        {
            FontSize = 12,
            TextWrapping = TextWrapping.Wrap,
            Foreground = (Brush)Application.Current.Resources["HelpTextForeground"]
        };
    }
}
