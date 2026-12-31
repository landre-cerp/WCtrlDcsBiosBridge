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
/// Hosts one renderer per connected frontpanel and periodically renders
/// the attached <see cref="FlightDeckState"/> to all of them. Aircraft listeners
/// only write semantic values into the model; they never see device types.
/// Each panel has its own renderer, which remembers what that panel shows, so panels
/// come and go without the others being touched.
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

    /// <param name="Renderer">Null for a panel no renderer handles: it is only reset.</param>
    private sealed record Panel(IFrontpanelAdapter Adapter, FrontpanelRenderer? Renderer);

    // Changed only under the render lock.
    private readonly List<Panel> _panels = new();
    private readonly Func<IFrontpanelAdapter, FrontpanelRenderer?> _createRenderer;
    private readonly Timer _renderTimer;
    private readonly object _renderLock = new();

    private FlightDeckState? _model;
    private long _tick;
    private readonly bool _manageLighting;
    private bool _disposed;

    /// <summary>
    /// Gets a value indicating whether any frontpanels are connected.
    /// </summary>
    public bool HasFrontpanels => _panels.Count > 0;

    /// <summary>
    /// Gets the number of connected frontpanels.
    /// </summary>
    public int Count => _panels.Count;

    public FrontpanelHub(IEnumerable<IFrontpanelAdapter> adapters, bool manageLighting)
        : this(adapters, adapter => CreateRenderer(adapter, manageLighting), manageLighting)
    {
    }

    /// <summary>Creates the renderers with the given function, for tests.</summary>
    internal FrontpanelHub(IEnumerable<IFrontpanelAdapter> adapters, Func<IFrontpanelAdapter, FrontpanelRenderer?> createRenderer, bool manageLighting)
    {
        ArgumentNullException.ThrowIfNull(adapters);

        _createRenderer = createRenderer;
        _manageLighting = manageLighting;

        _renderTimer = new Timer(LedIntervalMs);
        _renderTimer.Elapsed += (_, _) => RenderTick();

        foreach (var adapter in adapters) Add(adapter);
    }

    private static FrontpanelRenderer? CreateRenderer(IFrontpanelAdapter adapter, bool manageLighting)
    {
        FrontpanelRenderer? renderer = adapter switch
        {
            FcuEfisAdapter => new FcuEfisRenderer(adapter, manageLighting),
            Pap3Adapter => new Pap3Renderer(adapter, manageLighting),
            Agp32Adapter => new Agp32Renderer(adapter, manageLighting),
            Pdc3Adapter => new Pdc3Renderer(adapter, manageLighting),
            Rmp32Adapter => new Rmp32Renderer(adapter, manageLighting),
            IcpAdapter => new IcpRenderer(adapter, manageLighting),
            Ufc2Adapter => new Ufc2Renderer(adapter, manageLighting),
            _ => null
        };

        if (renderer == null)
            App.Logger.Warn($"No renderer for frontpanel adapter type: {adapter.GetType().Name} ({adapter.DisplayName})");
        else
            App.Logger.Info($"Frontpanel renderer created: {adapter.GetType().Name} ({adapter.DisplayName})");

        return renderer;
    }

    /// <summary>
    /// Adds a panel. While a model is attached the panel joins the render loop at once, and
    /// only that panel is initialized.
    /// </summary>
    internal void Add(IFrontpanelAdapter adapter)
    {
        ArgumentNullException.ThrowIfNull(adapter);
        var panel = new Panel(adapter, _createRenderer(adapter));

        lock (_renderLock)
        {
            if (_disposed) return;

            _panels.Add(panel);
            if (_model != null) AttachPanel(panel, _model);
        }
    }

    /// <summary>
    /// Removes a panel. Once this returns the hub no longer writes to it, so its device can be
    /// disposed of. Without any panel left the hub also lets go of the model.
    /// </summary>
    internal void Remove(IFrontpanelAdapter adapter)
    {
        lock (_renderLock)
        {
            var panel = _panels.FirstOrDefault(p => ReferenceEquals(p.Adapter, adapter));
            if (panel == null) return;

            _panels.Remove(panel);
            panel.Renderer?.OnDetach();

            if (_panels.Count > 0) return;
            _renderTimer.Stop();
            _model = null;
        }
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
                foreach (var (adapter, _) in _panels)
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
            foreach (var panel in _panels) panel.Renderer?.OnDetach();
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
            foreach (var panel in _panels) AttachPanel(panel, model);

            if (_panels.Count > 0) _renderTimer.Start();
        }
    }

    // Runs under the render lock.
    private void AttachPanel(Panel panel, FlightDeckState model)
    {
        var (adapter, renderer) = panel;

        renderer?.OnDetach();
        renderer?.OnAttach(model);

        // The renderers only send what changed, so anything that blanks the devices behind
        // their back has to tell them, or the panels stay dark until a value happens to move.
        renderer?.Invalidate();

        if (!_manageLighting) return;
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

            foreach (var (_, renderer) in _panels)
            {
                if (renderer == null) continue;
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
            foreach (var (adapter, _) in _panels)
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

        _renderTimer.Stop();

        // A stopped timer can still have a tick running. Wait it out, and leave no model for a
        // late one to render: once Dispose returns, this hub no longer writes to the panels, so
        // a removed one can be disposed of safely.
        lock (_renderLock)
        {
            _disposed = true;
            _model = null;

            // The panels outlive this hub (the next bridge start hands them to a new one), so
            // their key events must be let go of or each key would be handled once per hub.
            foreach (var panel in _panels) panel.Renderer?.OnDetach();
        }

        _renderTimer.Dispose();
        GC.SuppressFinalize(this);
    }
}
