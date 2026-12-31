using HidSharp;
using NLog;
using Timer = System.Timers.Timer;

namespace WCtrlDcsBiosBridge.Services;

/// <summary>
/// Tells when something was plugged in or out of the USB HID bus. HidSharp raises
/// <see cref="DeviceList.Changed"/> several times per physical plug, so the burst is collapsed
/// into one <see cref="Changed"/>, raised on a background thread.
/// </summary>
internal sealed class DeviceWatcher : IDisposable
{
    private static readonly Logger Logger = LogManager.GetCurrentClassLogger();

    private const double DebounceMs = 300;

    private readonly object _lock = new();
    private readonly Timer _debounce;
    private bool _started;
    private bool _disposed;

    public event Action? Changed;

    public DeviceWatcher()
    {
        _debounce = new Timer(DebounceMs) { AutoReset = false };
        _debounce.Elapsed += (_, _) =>
        {
            Logger.Debug("USB devices changed");
            Changed?.Invoke();
        };
    }

    public void Start()
    {
        lock (_lock)
        {
            if (_started || _disposed) return;
            _started = true;
        }

        DeviceList.Local.Changed += OnHidDeviceListChanged;
    }

    private void OnHidDeviceListChanged(object? sender, DeviceListChangedEventArgs e)
    {
        lock (_lock)
        {
            if (_disposed) return;
            _debounce.Stop();
            _debounce.Start();
        }
    }

    public void Dispose()
    {
        lock (_lock)
        {
            if (_disposed) return;
            _disposed = true;
        }

        if (_started)
            DeviceList.Local.Changed -= OnHidDeviceListChanged;

        _debounce.Stop();
        _debounce.Dispose();
    }
}
