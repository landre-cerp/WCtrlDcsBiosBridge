using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;
using Timer = System.Timers.Timer;

namespace WCtrlDcsBiosBridge.Devices.Frontpanels;

/// <summary>
/// Hosts one renderer per connected frontpanel family and periodically renders
/// the attached <see cref="FlightDeckState"/> to all of them. Aircraft listeners
/// only write semantic values into the model; they never see device types.
/// </summary>
public class FrontpanelHub : IDisposable
{
    // LEDs are rendered at 30 Hz and displays every third tick (~10 Hz). DCS-BIOS exports on
    // every rendered frame, so the render tick is the only thing quantizing a lamp: at 10 Hz a
    // flashing caution comes out as a slower, uneven blink that does not match the cockpit.
    // Displays gain nothing from the extra rate and cost four HID writes a frame, so they keep
    // the old cadence; LED frames are only sent when they change, which usually means never.
    private const double LedIntervalMs = 33;
    private const int DisplayEveryNthTick = 3;

    private readonly List<IFrontpanelAdapter> _adapters;
    private readonly List<FrontpanelRenderer> _renderers = new();
    private readonly Timer _renderTimer;
    private readonly object _renderLock = new();

    private FlightDeckState? _model;
    private long _tick;
    private readonly bool _manageLighting;
    private bool _disposed;

    /// <summary>
    /// Gets a value indicating whether any frontpanels are connected.
    /// </summary>
    public bool HasFrontpanels => _adapters.Count > 0;

    /// <summary>
    /// Gets the number of connected frontpanels.
    /// </summary>
    public int Count => _adapters.Count;

    public FrontpanelHub(IEnumerable<IFrontpanelAdapter> adapters, bool manageLighting)
        : this(adapters, Array.Empty<FrontpanelRenderer>(), manageLighting)
    {
        CreateRenderer<FcuEfisAdapter>(a => new FcuEfisRenderer(a, manageLighting));
        CreateRenderer<Pap3Adapter>(a => new Pap3Renderer(a, manageLighting));
        CreateRenderer<Agp32Adapter>(a => new Agp32Renderer(a, manageLighting));
        CreateRenderer<Pdc3Adapter>(a => new Pdc3Renderer(a, manageLighting));
        CreateRenderer<Rmp32Adapter>(a => new Rmp32Renderer(a, manageLighting));
        CreateRenderer<IcpAdapter>(a => new IcpRenderer(a, manageLighting));
        CreateRenderer<Ufc2Adapter>(a => new Ufc2Renderer(a, manageLighting));

        var unhandled = _adapters.Where(a => a is not (FcuEfisAdapter or Pap3Adapter or Agp32Adapter or Pdc3Adapter or Rmp32Adapter or IcpAdapter or Ufc2Adapter)).ToList();
        foreach (var adapter in unhandled)
        {
            App.Logger.Warn($"No renderer for frontpanel adapter type: {adapter.GetType().Name} ({adapter.DisplayName})");
        }
    }

    /// <summary>Hosts the given renderers rather than one per family, for tests.</summary>
    internal FrontpanelHub(IEnumerable<IFrontpanelAdapter> adapters, IEnumerable<FrontpanelRenderer> renderers, bool manageLighting)
    {
        _adapters = new List<IFrontpanelAdapter>(adapters ?? throw new ArgumentNullException(nameof(adapters)));
        _renderers.AddRange(renderers);
        _manageLighting = manageLighting;

        _renderTimer = new Timer(LedIntervalMs);
        _renderTimer.Elapsed += (_, _) => RenderTick();
    }

    private void CreateRenderer<TAdapter>(Func<IReadOnlyList<IFrontpanelAdapter>, FrontpanelRenderer> create)
        where TAdapter : IFrontpanelAdapter
    {
        var familyAdapters = _adapters.Where(a => a is TAdapter).ToList();
        if (familyAdapters.Count == 0) return;

        _renderers.Add(create(familyAdapters));
        App.Logger.Info($"Frontpanel renderer created: {typeof(TAdapter).Name} x{familyAdapters.Count}");
    }

    /// <summary>
    /// Stops the render loop and detaches the model so a new one can be
    /// attached later (e.g. after an aircraft module change).
    /// </summary>
    internal void Detach()
    {
        _renderTimer.Stop();

        // Blank the panels so they don't keep showing the previous aircraft's
        // frame (AGP32 clock digits, gear LEDs, etc.) after a module exit or
        // switch. Same mechanism as ApplyCloseReset — adapter.Reset() per device,
        // under the render lock, only when we manage lighting — minus the
        // configured close brightness (the next aircraft re-initializes it).
        lock (_renderLock)
        {
            if (_manageLighting)
            {
                foreach (var adapter in _adapters)
                {
                    try
                    {
                        adapter.Reset();
                    }
                    catch (Exception ex)
                    {
                        App.Logger.Warn(ex, $"Failed to reset frontpanel {adapter.DisplayName} on detach");
                    }
                }
            }

            _model = null;
            foreach (var renderer in _renderers) renderer.OnDetach();
        }
    }

    /// <summary>
    /// Attaches the semantic model to render and starts the render loop.
    /// </summary>
    internal void Attach(FlightDeckState model)
    {
        ArgumentNullException.ThrowIfNull(model);

        // The render loop is already running when a CDU plugged in or out changes the source. A
        // tick between the invalidation and the reset would cache a frame the reset then blanks.
        lock (_renderLock)
        {
            _model = model;
            foreach (var renderer in _renderers)
            {
                renderer.OnDetach();
                renderer.OnAttach(model);
            }

            if (_renderers.Count > 0) InitializeDevices();
        }

        if (_renderers.Count > 0) _renderTimer.Start();
    }

    // Runs under the render lock.
    private void InitializeDevices()
    {
        // The renderers only send what changed, so anything that blanks the devices behind
        // their back has to tell them, or the panels stay dark until a value happens to move.
        foreach (var renderer in _renderers) renderer.Invalidate();

        if (!_manageLighting) return;
        foreach (var adapter in _adapters)
        {
            try
            {
                adapter.Reset();
                adapter.SetBrightness(127, 255, 255); // panel 50%, LCD 100%, LEDs 100%
            }
            catch (Exception ex)
            {
                App.Logger.Warn(ex, $"Failed to initialize frontpanel {adapter.DisplayName}");
            }
        }
    }

    internal void RenderTick()
    {
        // Skip the tick instead of queueing behind a stalled USB write.
        if (!Monitor.TryEnter(_renderLock)) return;
        try
        {
            var model = _model;
            if (model == null) return;

            // A skipped tick must not cost the display its turn, so count the ticks that ran.
            _tick++;
            var withDisplay = _tick % DisplayEveryNthTick == 0;

            foreach (var renderer in _renderers)
            {
                try
                {
                    renderer.RenderLeds(model);
                    if (withDisplay) renderer.RenderDisplay(model);
                }
                catch (Exception ex)
                {
                    App.Logger.Error(ex, $"Frontpanel renderer {renderer.GetType().Name} failed");
                }
            }
        }
        finally
        {
            Monitor.Exit(_renderLock);
        }
    }

    /// <summary>
    /// Stops the render loop and resets all connected frontpanel devices according
    /// to <paramref name="opts"/>. Call this before <see cref="Dispose"/> when a
    /// deliberate on-close reset is required.
    /// </summary>
    internal void ApplyCloseReset(CloseResetOptions opts)
    {
        _renderTimer.Stop();

        // Acquire the render lock so we don't race with an in-flight tick.
        lock (_renderLock)
        {
            foreach (var adapter in _adapters)
            {
                try
                {
                    // Reset() blanks the display and turns all LEDs off for every
                    // device family (AGP32, FCU/EFIS, PAP3, CDU); it also restores
                    // full brightness, which the SetBrightness below overrides with
                    // the user's configured close-reset value.
                    adapter.Reset();

                    var b = opts.BrightnessByte;
                    adapter.SetBrightness(b, b, b);
                }
                catch (Exception ex)
                {
                    App.Logger.Warn(ex, $"Failed to reset frontpanel {adapter.DisplayName} on close");
                }
            }
        }
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;

        _renderTimer.Stop();

        // A stopped timer can still have a tick running. Wait it out, and leave no model for a
        // late one to render: once Dispose returns, this hub no longer writes to the panels, so
        // a removed one can be disposed of safely.
        lock (_renderLock)
        {
            _model = null;

            // The panels outlive this hub (a rebuild hands them to the next one), so their key
            // events must be let go of or each key would be handled once per hub ever built.
            foreach (var renderer in _renderers) renderer.OnDetach();
        }

        _renderTimer.Dispose();
        GC.SuppressFinalize(this);
    }
}
