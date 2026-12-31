using System.ComponentModel;
using System.Diagnostics;
using System.Runtime.CompilerServices;
using Microsoft.UI;
using Microsoft.UI.Windowing;
using Microsoft.UI.Xaml;
using Microsoft.UI.Xaml.Controls;
using Microsoft.UI.Xaml.Media;
using Microsoft.UI.Xaml.Shapes;
using NLog;
using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Common;
using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Devices;
using WCtrlDcsBiosBridge.Services;
using WCtrlDcsBiosBridge.Services.Diagnostics;
using Windows.UI.ViewManagement;
using WinRT.Interop;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge;

public partial class MainWindow : Window, IDisposable, INotifyPropertyChanged
{
    private static readonly Logger Logger = LogManager.GetCurrentClassLogger();

    private DcsBiosConfig config = new();
    private UserOptions userOptions = new();
    private readonly List<DeviceSession> devices = new();

    private DeviceWatcher? _deviceWatcher;
    private readonly Dictionary<DeviceIdentifier, Border> _deviceCards = new();

    private bool NeedsConfigEdit => !IsConfigValid();

    private bool _disposed = false;
    private BridgeManager? bridgeManager;
    private CancellationTokenSource? _detectCts;
    private readonly CancellationTokenSource _shutdownCts = new();
    private ThemePreference _currentTheme = ThemePreference.System;
    private LanguagePreference _currentLanguage = LanguagePreference.System;

    private const string GitHubOwner = "landre-cerp";
    private const string GitHubRepo = "WCtrlDcsBiosBridge";

    private string? _updateMessage;
    private string? _updateUrl;
    private bool _isUpdateVisible;

    private readonly GitHubUpdateService _updateService = new(GitHubOwner, GitHubRepo);

    private readonly AppWindow _appWindow;
    private readonly UISettings _uiSettings = new();

    public string? UpdateMessage { get => _updateMessage; private set { _updateMessage = value; OnPropertyChanged(); } }
    public string? UpdateUrl { get => _updateUrl; private set { _updateUrl = value; OnPropertyChanged(); } }
    public bool IsUpdateVisible { get => _isUpdateVisible; private set { _isUpdateVisible = value; OnPropertyChanged(); } }

    public bool IsBridgeRunning => bridgeManager?.IsStarted == true;

    public bool IsBridgeLoopActive => bridgeManager?.IsLoopActive == true;

    public bool CanEdit => !IsBridgeLoopActive;

    private AircraftDescriptor? _detectedAircraft;

    public string? DetectedAircraftName => _detectedAircraft?.DisplayName;
    public bool IsLightingManaged => !userOptions.DisableLightingManagement;

    public string AppVersion { get; }

    /// <summary>While true the devices belong to the test, and the bridge must not start.</summary>
    private bool _deviceTestOpen;

    /// <summary>Auto-start came due during a device test, and is owed once it closes.</summary>
    private bool _autoStartHeld;
    private IReadOnlyList<DeviceTestResult> _deviceTests = [];

    private string? _dcsBiosVersion;
    private string? _lastDcsBiosName;
    private string? _latestReleaseTag;

    public event PropertyChangedEventHandler? PropertyChanged;
    private void OnPropertyChanged([CallerMemberName] string? name = null) => PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(name));

    public MainWindow()
    {
        SetupLogging();
        InitializeComponent();
        RootGrid.DataContext = this;

        var hwnd = WindowNative.GetWindowHandle(this);
        var windowId = Win32Interop.GetWindowIdFromWindow(hwnd);
        _appWindow = AppWindow.GetFromWindowId(windowId);
        ConfigureWindow();
        ConfigPanelControl.OwnerHwnd = hwnd;

        AppVersion = AppVersionProvider.GetAppVersion();
        UpdateTitle();

        OptionsPanel.SettingsChanged += (sender, args) =>
        {
            SaveUserSettings();
            OnPropertyChanged(nameof(IsLightingManaged));
            OptionsPanel.SetLightingManaged(IsLightingManaged);
        };

        LedMappingPanel.MappingChanged += (sender, args) => SaveLedMappings();

        LoadConfig();
        LoadUserSettings();
        LedMappingStore.Reload();
        LedMappingPanel.Reload();
        LedMappingPanel.JsonDirectory = config.DcsBiosJsonLocation;
        _currentTheme = userOptions.Theme;
        WindowRoot.RequestedTheme = ThemeManager.CurrentElementTheme;
        UpdateThemeToggleIcon();
        _currentLanguage = userOptions.Language;
        UpdateLanguageToggleIcon();
        Retranslate();
        RetranslateBridgeStatus();
        OptionsPanel.Retranslate();
        StatusControl.Retranslate();
        ConfigPanelControl.Retranslate();
        LogViewerPanelControl.Retranslate();
        DiagnosticsPanelControl.Retranslate();
        DeviceTestPanelControl.Retranslate();
        LedMappingPanel.Retranslate();
        OptionsPanel.SetLightingManaged(IsLightingManaged);

        _uiSettings.ColorValuesChanged += OnSystemPreferenceChanged;

        _ = DetectDevicesAsync();
        UpdateState();
        RootGrid.Loaded += MainWindow_Loaded;
        Closed += MainWindow_Closed;
    }

    private void ConfigureWindow()
    {
        var hwnd = WindowNative.GetWindowHandle(this);
        WindowSizing.Resize(_appWindow, hwnd, 700, 680);
        if (_appWindow.Presenter is OverlappedPresenter presenter)
        {
            presenter.IsResizable = true;
        }

        _appWindow.SetIcon(System.IO.Path.Combine(AppContext.BaseDirectory, "Resources", "Icon", "AppIcon.ico"));

        WindowSizing.CenterOnDisplay(_appWindow);
    }

    private bool IsConfigValid() => !string.IsNullOrWhiteSpace(config.DcsBiosJsonLocation);

    private async Task DetectDevicesAsync()
    {
        _detectCts?.Cancel();
        _detectCts?.Dispose();
        _detectCts = new CancellationTokenSource();

        // Release the USB handles before re-detecting; reconnecting would otherwise fail.
        DeviceManager.DisposeDevices(devices,
            userOptions.DisableLightingManagement ? null : CloseResetOptions.From(userOptions));
        devices.Clear();

        ShowStatus(Strings.Get("Status_DetectingDevices"), false);

        try
        {
            var progress = new Progress<DeviceManager.DeviceDetectionProgress>(p =>
            {
                ShowStatus(p.Message, false);
            });
            var detected = await DeviceManager.DetectAndConnectDevicesAsync(progress, _detectCts.Token,
                resetDevices: !userOptions.DisableLightingManagement);
            devices.AddRange(detected);
            BuildDeviceUI();
            UpdateStartButtonState();

            StartDeviceWatcher();

            if (ShouldAutoStart())
            {
                Logger.Info("Auto-starting bridge...");
                await StartBridge();
            }
        }
        catch (OperationCanceledException)
        {
            ShowStatus(Strings.Get("Status_DetectionCancelled"), true);
        }
        catch (Exception ex)
        {
            Logger.Error(ex, "Async device detection failed");
            ShowStatus(Strings.Format("Status_DetectionFailedFormat", ex.Message), true);
        }
    }

    private bool CanStartBridge()
    {
        return IsConfigValid() && devices.Count > 0 && !IsBridgeLoopActive;
    }

    private bool ShouldAutoStart()
    {
        if (!userOptions.AutoStart || !CanStartBridge()) return false;
        if (!_deviceTestOpen) return true;

        _autoStartHeld = true;
        return false;
    }

    private void StartDeviceWatcher()
    {
        if (_deviceWatcher != null) return;

        _deviceWatcher = new DeviceWatcher();
        _deviceWatcher.DeviceArrived += id => DispatcherQueue.TryEnqueue(() => _ = OnDeviceArrivedAsync(id));
        _deviceWatcher.DeviceRemoved += id => DispatcherQueue.TryEnqueue(() => _ = OnDeviceRemovedAsync(id));
        _deviceWatcher.Start();
    }

    private async Task OnDeviceArrivedAsync(DeviceIdentifier deviceId)
    {
        if (devices.Any(d => d.DeviceId.Equals(deviceId)))
            return;

        ShowStatus(Strings.Format("Status_ConnectingFormat", DeviceManager.GetDeviceName(deviceId)), false);
        try
        {
            var info = await DeviceManager.ConnectDeviceAsync(deviceId,
                resetDevices: !userOptions.DisableLightingManagement);
            if (info == null)
            {
                ShowStatus(Strings.Format("Status_FailedToConnectFormat", deviceId.Description), true);
                return;
            }

            devices.Add(info);
            AddDeviceCard(info);

            if (bridgeManager?.IsLoopActive == true)
                bridgeManager.AddDevice(info);

            UpdateStartButtonState();
            ShowStatus(Strings.Format("Status_ConnectedFormat", info.DisplayName), false);

            if (ShouldAutoStart())
            {
                Logger.Info("Auto-starting bridge after device arrival...");
                await StartBridge();
            }
        }
        catch (Exception ex)
        {
            Logger.Error(ex, $"Failed to hot-connect device {deviceId.Description}");
            ShowStatus(Strings.Format("Status_FailedToConnectWithErrorFormat", deviceId.Description, ex.Message), true);
        }
    }

    /// <summary>
    /// How long a removal waits for the bridge to let go of the device before disposing of it
    /// anyway. The bridge applies it on its next loop turn, which is normally immediate.
    /// </summary>
    private static readonly TimeSpan BridgeReleaseTimeout = TimeSpan.FromSeconds(3);

    private async Task OnDeviceRemovedAsync(DeviceIdentifier deviceId)
    {
        var info = devices.FirstOrDefault(d => d.DeviceId.Equals(deviceId));
        if (info == null) return;

        // Out of the list first, so a replug arriving while we wait below is taken as new.
        devices.Remove(info);
        RemoveDeviceCard(deviceId);
        UpdateStartButtonState();
        ShowStatus(Strings.Format("Status_DisconnectedFormat", info.DisplayName), false);

        // The bridge's listeners and frontpanel hub keep writing to the device until the
        // removal is applied on the bridge loop. Disposing of it before that closes the USB
        // stream under a render tick still using it.
        if (bridgeManager?.IsLoopActive == true)
        {
            var released = bridgeManager.RemoveDevice(deviceId);
            if (await Task.WhenAny(released, Task.Delay(BridgeReleaseTimeout)) != released)
                Logger.Warn($"Bridge did not release {info.DisplayName} in time; disposing of it anyway");
        }

        try { info.Dispose(); }
        catch (Exception ex) { Logger.Warn(ex, "Error disposing removed device"); }
    }

    private void BuildDeviceUI()
    {
        try
        {
            DeviceListPanel.Children.Clear();
            _deviceCards.Clear();

            if (devices.Count == 0)
            {
                ShowStatus(Strings.Get("Status_NoDevicesDetected"), true);
                return;
            }

            foreach (var deviceInfo in devices)
                AddDeviceCard(deviceInfo);
        }
        catch (Exception ex)
        {
            Logger.Error(ex, "Failed to build device UI");
            ShowStatus(Strings.Format("Status_FailedToBuildDeviceUiFormat", ex.Message), true);
        }
    }

    private void AddDeviceCard(DeviceSession deviceInfo)
    {
        var card = CreateDeviceCard(deviceInfo);
        DeviceListPanel.Children.Add(card);
        _deviceCards[deviceInfo.DeviceId] = card;
    }

    private void RemoveDeviceCard(DeviceIdentifier deviceId)
    {
        if (_deviceCards.TryGetValue(deviceId, out var card))
        {
            DeviceListPanel.Children.Remove(card);
            _deviceCards.Remove(deviceId);
        }
    }

    private static readonly SolidColorBrush CardDisconnectedBg = new(Windows.UI.Color.FromArgb(0x18, 0xC6, 0x28, 0x28));
    private static readonly SolidColorBrush CardDisconnectedDot = new(Windows.UI.Color.FromArgb(0xFF, 0xE5, 0x39, 0x35));
    private static readonly SolidColorBrush CardDisconnectedBorder = new(Windows.UI.Color.FromArgb(0xFF, 0xB7, 0x1C, 0x1C));

    private Border CreateDeviceCard(DeviceSession deviceInfo)
    {
        var dot = new Ellipse
        {
            Width = 7,
            Height = 7,
            VerticalAlignment = VerticalAlignment.Center,
            Margin = new Thickness(0, 0, 7, 0),
            Fill = (Brush)Application.Current.Resources["CardConnectedDotBrush"]
        };

        var label = new TextBlock
        {
            Text = deviceInfo.DisplayName,
            FontSize = 12,
            VerticalAlignment = VerticalAlignment.Center
        };

        var inner = new StackPanel { Orientation = Orientation.Horizontal };
        inner.Children.Add(dot);
        inner.Children.Add(label);

        var card = new Border
        {
            CornerRadius = new CornerRadius(6),
            BorderThickness = new Thickness(1),
            Padding = new Thickness(10, 5, 10, 5),
            Margin = new Thickness(0, 0, 8, 6),
            Child = inner,
            BorderBrush = (Brush)Application.Current.Resources["CardConnectedBorderBrush"],
            Background = (Brush)Application.Current.Resources["CardConnectedBgBrush"]
        };

        void OnDisconnected(object? s, EventArgs e) =>
            DispatcherQueue.TryEnqueue(() =>
            {
                dot.Fill = CardDisconnectedDot;
                card.Background = CardDisconnectedBg;
                card.BorderBrush = CardDisconnectedBorder;
            });

        if (deviceInfo.Cdu != null)
            deviceInfo.Cdu.Disconnected += OnDisconnected;
        else if (deviceInfo.Frontpanel != null)
            deviceInfo.Frontpanel.Disconnected += OnDisconnected;

        return card;
    }

    private void UpdateState()
    {
        UpdateStartButtonState();
    }

    private async void MainWindow_Loaded(object? sender, RoutedEventArgs e)
    {
        if (NeedsConfigEdit)
        {
            await OpenConfigEditor();
        }

        OptionsPanel.DataContext = userOptions;

        try
        {
            await CheckForUpdatesAndNotifyAsync();
        }
        catch (Exception ex)
        {
            Logger.Debug(ex, "Failed to check GitHub for latest release");
        }
    }

    private void SetupLogging() => LogManager.ThrowConfigExceptions = true;

    private void LoadConfig()
    {
        var result = ConfigManager.TryLoad();
        result.Match(
            onSuccess: cfg =>
            {
                config = cfg;
                Logger.Info("Configuration loaded successfully.");
                return 0;
            },
            onFailure: error =>
            {
                ShowStatus(error, true);
                Logger.Warn($"Configuration load failed: {error}");
                return 0;
            }
        );
    }

    private async void ConfigButton_Click(object sender, RoutedEventArgs e)
    {
        if (IsBridgeRunning)
        {
            ShowStatus(Strings.Get("Status_CannotEditWhileRunning"), true);
            return;
        }
        await OpenConfigEditor();
    }

    private async Task OpenConfigEditor()
    {
        try
        {
            ConfigOverlay.Visibility = Visibility.Visible;
            var result = await ConfigPanelControl.EditAsync(config);
            ConfigOverlay.Visibility = Visibility.Collapsed;

            if (result == true)
            {
                config = ConfigPanelControl.Config;
                LedMappingPanel.JsonDirectory = config.DcsBiosJsonLocation;
                UpdateState();

                if (IsConfigValid())
                {
                    var missing = ConfigManager.GetMissingExpectedJsonFiles(config.DcsBiosJsonLocation);
                    if (missing.Count > 0)
                    {
                        ShowStatus(Strings.Format("Status_MissingJsonFilesFormat", string.Join(", ", missing)), true);
                    }
                    else
                    {
                        ShowStatus(Strings.Get("Status_ConfigLoadedReady"), false);
                    }
                }
                else
                {
                    ShowStatus(Strings.Get("Status_PleaseEditConfig"), true);
                }

                if (IsBridgeRunning)
                {
                    ShowStatus(Strings.Get("Status_ConfigUpdatedRestart"), false);
                }
            }
        }
        catch (Exception ex)
        {
            Logger.Error(ex, "Failed to open configuration editor");
            ShowStatus(Strings.Format("Status_FailedToOpenConfigEditorFormat", ex.Message), true);
        }
    }

    private async void StartButton_Click(object sender, RoutedEventArgs e)
    {
        await StartBridge();
    }

    private async Task StartBridge()
    {
        if (IsBridgeLoopActive || _deviceTestOpen) return;

        if (!IsConfigValid())
        {
            ShowStatus(Strings.Get("Status_ConfigNotLoaded"), true);
            return;
        }

        if (devices.Count == 0)
        {
            ShowStatus(Strings.Get("Status_NoDevicesFoundRefresh"), true);
            await DetectDevicesAsync();
            UpdateState();
            if (devices.Count == 0) return;
        }

        SaveUserSettings();

        ShowStatus(Strings.Get("Status_StartingBridge"), false);

        StartButton.IsEnabled = false;
        StartButton.Content = Strings.Get("StartButton_Starting");

        try
        {
            bridgeManager = new BridgeManager();
            bridgeManager.DetectedAircraftChanged += OnDetectedAircraftChanged;
            bridgeManager.DcsBiosVersionChanged += OnDcsBiosVersionChanged;
            OnPropertyChanged(nameof(IsBridgeRunning));
            OnPropertyChanged(nameof(IsBridgeLoopActive));
            OnPropertyChanged(nameof(CanEdit));

            await bridgeManager.StartAsync(devices, userOptions, config, _shutdownCts.Token);
        }
        catch (OperationCanceledException)
        {
            Logger.Info("Bridge cancelled by application shutdown");
        }
        catch (Exception ex)
        {
            Logger.Error(ex, "Failed to start bridge");
            ShowStatus(Strings.Format("Status_FailedToStartBridgeFormat", ex.Message), true);
            DisposeBridgeManager();
            ResetStartButton();
        }
    }

    /// <summary>
    /// Detaches both event handlers from the current bridge manager, disposes it and clears
    /// the field. Safe to call when none is present.
    /// </summary>
    private void DisposeBridgeManager()
    {
        if (bridgeManager == null) return;

        bridgeManager.DetectedAircraftChanged -= OnDetectedAircraftChanged;
        bridgeManager.DcsBiosVersionChanged -= OnDcsBiosVersionChanged;

        try { bridgeManager.Dispose(); }
        catch (Exception ex) { Logger.Error(ex, "Error disposing bridge manager"); }

        bridgeManager = null;
    }

    private void OnDetectedAircraftChanged(string? dcsBiosName)
    {
        _lastDcsBiosName = dcsBiosName;
        DispatcherQueue.TryEnqueue(() =>
        {
            ApplyDetectedAircraftState(dcsBiosName);

            if (_detectedAircraft != null && userOptions.MinimizeOnStart && _appWindow.Presenter is OverlappedPresenter p)
            {
                p.Minimize();
            }
        });
    }

    /// <summary>Applies the dashboard status/button text for a given DCS-BIOS aircraft name.
    /// Shared by the live event handler and RetranslateBridgeStatus (language toggle while
    /// the bridge is already running) so both stay in sync.</summary>
    private void ApplyDetectedAircraftState(string? dcsBiosName)
    {
        if (dcsBiosName == null)
        {
            SetDetectedAircraft(null);
            ShowStatus(Strings.Get("Status_WaitingForAircraft"), false);
            StartButton.Content = Strings.Get("StartButton_Detecting");
            UpdateBridgeStatusCard(Strings.Get("Status_WaitingForAircraft"), Strings.Get("Status_LoadSupportedModule"));
        }
        else if (AircraftRegistry.FindByDcsBiosName(dcsBiosName) is not { } descriptor)
        {
            SetDetectedAircraft(null);
            ShowStatus(Strings.Format("Status_UnsupportedAircraftFormat", dcsBiosName), false);
            StartButton.Content = Strings.Get("StartButton_Detecting");
            UpdateBridgeStatusCard(Strings.Format("Status_UnsupportedAircraftSubFormat", dcsBiosName), Strings.Get("Status_WaitingForSupportedModule"));
        }
        else
        {
            SetDetectedAircraft(descriptor);
            ShowStatus(Strings.Format("Status_DetectedFormat", descriptor.DisplayName), false);
            StartButton.Content = Strings.Get("StartButton_Running");
            StartButton.IsEnabled = false;
            OnPropertyChanged(nameof(IsBridgeRunning));
            OnPropertyChanged(nameof(IsBridgeLoopActive));
            OnPropertyChanged(nameof(CanEdit));
            UpdateBridgeStatusCard(Strings.Format("Status_BridgeRunningFormat", descriptor.DisplayName), Strings.Format("Status_ListeningOnFormat", config.ReceiveFromIpUdp, config.ReceivePortUdp));
        }
    }

    /// <summary>Re-applies the dashboard status card + Start button text in the current
    /// language, replaying whatever state (stopped / waiting / running) is actually active.</summary>
    private void RetranslateBridgeStatus()
    {
        if (IsBridgeLoopActive)
        {
            ApplyDetectedAircraftState(_lastDcsBiosName);
        }
        else
        {
            UpdateBridgeStatusCard(Strings.Get("Status_BridgeStopped"), Strings.Get("Status_AircraftAutoDetected"));
            StartButton.Content = Strings.Get("StartButton_Start");
        }

        if (IsUpdateVisible && _latestReleaseTag != null)
        {
            UpdateMessage = Strings.Format("Status_NewVersionAvailableFormat", _latestReleaseTag);
        }
    }

    private void UpdateBridgeStatusCard(string label, string sub)
    {
        BridgeStatusDot.Fill = IsBridgeRunning
            ? new SolidColorBrush(Colors.Green)
            : new SolidColorBrush(Windows.UI.Color.FromArgb(0xFF, 0x88, 0x88, 0x88));
        BridgeStatusLabel.Text = label;
        BridgeStatusSub.Text = sub;
    }

    private void SetDetectedAircraft(AircraftDescriptor? descriptor)
    {
        _detectedAircraft = descriptor;
        OnPropertyChanged(nameof(DetectedAircraftName));
        OptionsPanel.SetDetectedAircraft(DetectedAircraftName);
        LedMappingPanel.SetDetectedAircraft(DetectedAircraftName);
    }

    private void ResetStartButton()
    {
        SetDetectedAircraft(null);
        StartButton.IsEnabled = !IsBridgeLoopActive && devices.Count > 0 && IsConfigValid();
        StartButton.Content = Strings.Get("StartButton_Start");
        _dcsBiosVersion = null;
        UpdateTitle();
        OnPropertyChanged(nameof(IsBridgeRunning));
        OnPropertyChanged(nameof(IsBridgeLoopActive));
        OnPropertyChanged(nameof(CanEdit));
        UpdateBridgeStatusCard(Strings.Get("Status_BridgeStopped"), Strings.Get("Status_AircraftAutoDetected"));
    }

    private void OnDcsBiosVersionChanged(string? dcsBiosVersion)
    {
        DispatcherQueue.TryEnqueue(() =>
        {
            _dcsBiosVersion = dcsBiosVersion;
            UpdateTitle();
        });
    }

    private void UpdateTitle()
    {
        var dcsBios = string.IsNullOrEmpty(_dcsBiosVersion) ? "--.--" : _dcsBiosVersion;
        Title = $"WctrlDcsBiosBridge v{AppVersion} | DCS-BIOS {dcsBios}";
    }

    private void OnSystemPreferenceChanged(UISettings sender, object args)
    {
        DispatcherQueue.TryEnqueue(() =>
        {
            ThemeManager.Apply(_currentTheme);
            WindowRoot.RequestedTheme = ThemeManager.CurrentElementTheme;
        });
    }

    private void LoadUserSettings()
    {
        var result = UserOptionsStorage.TryLoad();
        if (result.IsSuccess)
        {
            userOptions = result.Value!;
        }
        else
        {
            Logger.Warn($"Failed to load user options: {result.Error}");
            userOptions = UserOptionsStorage.GetDefaultOptions();
        }
    }
    private void SaveUserSettings() => UserOptionsStorage.Save(userOptions);

    private void SaveLedMappings()
    {
        var result = LedMappingStore.Save(LedMappingPanel.BuildMapping());
        if (!result.IsSuccess)
        {
            Logger.Warn($"Failed to save LED mappings: {result.Error}");
            ShowStatus(Strings.Get("LedMappingSaveFailed"), isError: true);
        }
    }

    private void ShowStatus(string message, bool isError)
    {
        StatusControl.ShowStatus(message, isError);
    }

    private void UpdateStartButtonState()
    {
        StartButton.IsEnabled = !IsBridgeLoopActive && IsConfigValid() && devices.Count > 0;
        if (!IsBridgeLoopActive && !(StartButton.Content is string s && s.Length > 0))
        {
            StartButton.Content = Strings.Get("StartButton_Start");
        }
    }

    private void ThemeToggle_Click(object sender, RoutedEventArgs e)
    {
        _currentTheme = _currentTheme switch
        {
            ThemePreference.System => ThemePreference.Light,
            ThemePreference.Light => ThemePreference.Dark,
            _ => ThemePreference.System
        };
        ThemeManager.Apply(_currentTheme);
        WindowRoot.RequestedTheme = ThemeManager.CurrentElementTheme;
        userOptions.Theme = _currentTheme;
        SaveUserSettings();
        UpdateThemeToggleIcon();
    }

    private void UpdateThemeToggleIcon()
    {
        ThemeIcon.Text = _currentTheme switch
        {
            ThemePreference.Light => "☀",
            ThemePreference.Dark or ThemePreference.DCS => "☾",
            _ => "◑"
        };
        ToolTipService.SetToolTip(ThemeToggleButton, _currentTheme switch
        {
            ThemePreference.Light => Strings.Get("ThemeTooltip_Light"),
            ThemePreference.Dark or ThemePreference.DCS => Strings.Get("ThemeTooltip_Dark"),
            _ => Strings.Get("ThemeTooltip_System")
        });
    }

    private void LanguageToggle_Click(object sender, RoutedEventArgs e)
    {
        var detected = LanguageDetector.DetectPreferredLanguage();
        var cycle = new List<LanguagePreference> { LanguagePreference.System, detected };
        cycle.AddRange(LanguageDetector.SupportedLanguages.Where(l => l != detected));

        var currentIndex = cycle.IndexOf(_currentLanguage);
        _currentLanguage = cycle[(currentIndex + 1) % cycle.Count];

        userOptions.Language = _currentLanguage;
        SaveUserSettings();
        Strings.CurrentLanguage = _currentLanguage;

        UpdateLanguageToggleIcon();
        Retranslate();
        RetranslateBridgeStatus();
        OptionsPanel.Retranslate();
        StatusControl.Retranslate();
        ConfigPanelControl.Retranslate();
        LogViewerPanelControl.Retranslate();
        DiagnosticsPanelControl.Retranslate();
        DeviceTestPanelControl.Retranslate();
        LedMappingPanel.Retranslate();
    }

    private void UpdateLanguageToggleIcon()
    {
        LanguageIcon.Text = _currentLanguage switch
        {
            LanguagePreference.French => "FR",
            LanguagePreference.English => "EN",
            LanguagePreference.German => "DE",
            LanguagePreference.Spanish => "ES",
            _ => "🌐"
        };
        ToolTipService.SetToolTip(LanguageToggleButton, _currentLanguage switch
        {
            LanguagePreference.French => Strings.Get("LanguageTooltip_French"),
            LanguagePreference.English => Strings.Get("LanguageTooltip_English"),
            LanguagePreference.German => Strings.Get("LanguageTooltip_German"),
            LanguagePreference.Spanish => Strings.Get("LanguageTooltip_Spanish"),
            _ => Strings.Get("LanguageTooltip_System")
        });
    }

    /// <summary>
    /// Re-applies every static string from Strings\&lt;lang&gt;\Resources.resw. Deliberately
    /// excludes BridgeStatusLabel/Sub and StartButton.Content — those carry live bridge/device
    /// state, not a fixed default, and get corrected by the next status-changing event instead.
    /// </summary>
    private void Retranslate()
    {
        DashboardPivotItem.Header = Strings.Get("DashboardPivotItem");
        ConfigurationPivotItem.Header = Strings.Get("ConfigurationPivotItem");
        LedMappingPivotItem.Header = Strings.Get("LedMappingPivotItem");
        HelpPivotItem.Header = Strings.Get("HelpPivotItem");

        DashboardDescriptionText.Text = Strings.Get("DashboardDescriptionText");
        ConnectedDevicesHeader.Text = Strings.Get("ConnectedDevicesHeader");
        OpenReleaseButtonControl.Content = Strings.Get("OpenReleaseButtonControl");
        DismissButtonControl.Content = Strings.Get("DismissButtonControl");
        ConfigButton.Content = Strings.Get("ConfigButtonControl");

        QuickStartHeader.Text = Strings.Get("QuickStartHeader");
        HelpStep1Text.Text = Strings.Get("HelpStep1Text");
        HelpStep2Text.Text = Strings.Get("HelpStep2Text");
        HelpStep3Text.Text = Strings.Get("HelpStep3Text");
        HelpStep4Text.Text = Strings.Get("HelpStep4Text");
        SupportedAircraftLink.Text = Strings.Get("SupportedAircraftLink");
        TroubleshootingHeader.Text = Strings.Get("TroubleshootingHeader");
        ViewLogLink.Text = Strings.Get("ViewLogLink");
        RunDiagnosticsButton.Content = Strings.Get("Diagnostics_Run");
        TestDevicesButton.Content = Strings.Get("DeviceTest_Run");
        TestDevicesHint.Text = Strings.Format("DeviceTest_BridgeRunningFormat", Strings.Get("AutoStartOption"));

        Trouble1Strong.Text = Strings.Get("Trouble1Strong");
        Trouble1Rest.Text = Strings.Get("Trouble1Rest");
        Trouble2Strong.Text = Strings.Get("Trouble2Strong");
        Trouble2Rest.Text = Strings.Get("Trouble2Rest");
        Trouble3Strong.Text = Strings.Get("Trouble3Strong");
        Trouble3Rest.Text = Strings.Get("Trouble3Rest");
        Trouble4Strong.Text = Strings.Get("Trouble4Strong");
        Trouble4Mid.Text = Strings.Get("Trouble4Mid");
        Trouble4Italic.Text = Strings.Get("Trouble4Italic");
        Trouble4End.Text = Strings.Get("Trouble4End");
    }

    private void MainWindow_Closed(object sender, WindowEventArgs e)
    {
        _shutdownCts.Cancel();

        try { _deviceWatcher?.Dispose(); _deviceWatcher = null; }
        catch (Exception ex) { Logger.Warn(ex, "Error disposing device watcher during close"); }

        // Before the devices are disposed of, and whether or not the app manages lighting: the
        // test lit them, so nobody else will turn them off.
        if (_deviceTestOpen) DeviceTestPanelControl.Abort();

        if (bridgeManager != null)
        {
            try
            {
                if (bridgeManager.IsLoopActive) bridgeManager.Stop();
            }
            catch (Exception ex)
            {
                Logger.Error(ex, "Error stopping bridge during close");
            }

            DisposeBridgeManager();
        }

        if (!_disposed)
        {
            Dispose();
        }
    }

    public void Dispose()
    {
        Dispose(true);
        GC.SuppressFinalize(this);
    }

    protected virtual void Dispose(bool disposing)
    {
        if (_disposed)
            return;

        if (disposing)
        {
            _uiSettings.ColorValuesChanged -= OnSystemPreferenceChanged;
            _shutdownCts.Cancel();
            _detectCts?.Cancel();
            _detectCts?.Dispose();
            _detectCts = null;
            _deviceWatcher?.Dispose();
            _deviceWatcher = null;
            bridgeManager?.Dispose();
            DeviceManager.DisposeDevices(devices,
                userOptions.DisableLightingManagement ? null : CloseResetOptions.From(userOptions));
            SaveUserSettings();
        }

        _disposed = true;
    }

    private async Task CheckForUpdatesAndNotifyAsync()
    {
        try
        {
            var channel = AppVersionProvider.IsPreRelease(AppVersion) ? UpdateChannel.Prerelease : UpdateChannel.Stable;
            var result = await _updateService.CheckForUpdatesAsync(AppVersion, channel);
            if (result is { HasUpdate: true })
            {
                _latestReleaseTag = result.LatestTag;
                SetUpdateNotification(Strings.Format("Status_NewVersionAvailableFormat", result.LatestTag), result.HtmlUrl);
                Logger.Info($"New release available: {result.LatestTag} - {result.HtmlUrl}");
            }
        }
        catch (Exception ex)
        {
            Logger.Debug(ex, "Failed to check GitHub for latest release");
        }
    }

    private void SetUpdateNotification(string message, string? url)
    {
        UpdateMessage = message;
        UpdateUrl = url;
        IsUpdateVisible = true;
    }

    private void DismissUpdate_Click(object sender, RoutedEventArgs e)
    {
        IsUpdateVisible = false;
    }

    private void OpenUpdateLink_Click(object sender, RoutedEventArgs e)
    {
        if (string.IsNullOrWhiteSpace(UpdateUrl)) return;
        try
        {
            Process.Start(new ProcessStartInfo(UpdateUrl) { UseShellExecute = true });
        }
        catch (Exception ex)
        {
            Logger.Warn(ex, "Failed to open update URL");
        }
    }

    private void DocsLink_Click(Microsoft.UI.Xaml.Documents.Hyperlink sender, Microsoft.UI.Xaml.Documents.HyperlinkClickEventArgs args)
    {
        const string url = "https://github.com/landre-cerp/WCtrlDcsBiosBridge/tree/main/docs";
        try
        {
            Process.Start(new ProcessStartInfo(url) { UseShellExecute = true });
        }
        catch (Exception ex)
        {
            Logger.Warn(ex, "Failed to open docs URL");
        }
    }

    /// <summary>
    /// Shows the log in an overlay rather than shell-executing log.txt: it keeps the app to a
    /// single window (see ConfigPanel.xaml.cs), it works with no handler registered for .txt,
    /// and it lets the user select the exception text and paste it straight into a report.
    /// </summary>
    private async void ViewLogLink_Click(Microsoft.UI.Xaml.Documents.Hyperlink sender, Microsoft.UI.Xaml.Documents.HyperlinkClickEventArgs args)
    {
        LogOverlay.Visibility = Visibility.Visible;
        await LogViewerPanelControl.ShowAsync();
        LogOverlay.Visibility = Visibility.Collapsed;
    }

    private async void RunDiagnosticsButton_Click(object sender, RoutedEventArgs e)
    {
        DiagnosticsOverlay.Visibility = Visibility.Visible;
        await DiagnosticsPanelControl.ShowAsync(CaptureBridgeSnapshot);
        DiagnosticsOverlay.Visibility = Visibility.Collapsed;
    }

    private BridgeSnapshot CaptureBridgeSnapshot() => new(
        config,
        IsBridgeLoopActive,
        _dcsBiosVersion,
        _lastDcsBiosName,
        devices.Select(d => d.DisplayName).ToList(),
        _deviceTests);

    private async void TestDevicesButton_Click(object sender, RoutedEventArgs e)
    {
        // The manager exists from the moment the bridge starts, before its loop is active.
        var bridgeHasDevices = bridgeManager != null;
        TestDevicesHint.Visibility = bridgeHasDevices ? Visibility.Visible : Visibility.Collapsed;
        if (bridgeHasDevices || _deviceTestOpen) return;

        _deviceTestOpen = true;
        DeviceTestOverlay.Visibility = Visibility.Visible;
        try
        {
            _deviceTests = await DeviceTestPanelControl.ShowAsync(devices.ToList());
        }
        catch (Exception ex)
        {
            Logger.Error(ex, "Device test failed");
            ShowStatus(ex.Message, true);
        }
        finally
        {
            DeviceTestOverlay.Visibility = Visibility.Collapsed;
            _deviceTestOpen = false;
        }

        if (_autoStartHeld)
        {
            _autoStartHeld = false;
            if (ShouldAutoStart()) await StartBridge();
        }
    }
}
