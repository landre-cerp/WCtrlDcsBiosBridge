using System.IO;
using Newtonsoft.Json;
using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Config;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Devices.Cdu;

internal sealed class CduRenderState
{
    public object SyncRoot { get; } = new();

public int BacklightBrightnessPercent { get; set; } = 100;
public int DisplayBrightnessPercent { get; set; } = 100;
public int LedBrightnessPercent { get; set; } = 100;
public bool BrightnessDirty { get; set; } = false;

    public bool LedFail { get; set; }
    public bool LedFm1 { get; set; }
    public bool LedFm2 { get; set; }
    public bool LedFm { get; set; }
    public bool LedInd { get; set; }
    public bool LedRdy { get; set; }

    /// <summary>
    /// The PFP's EXEC annunciator. The MCDU has no such lamp and the PFPs have no RDY, so an
    /// aircraft with something to say about execution sets both and each panel lights the one
    /// it carries — writing a LED a panel does not have costs nothing, the device ignores it.
    /// </summary>
    public bool LedExec { get; set; }
    public bool LedStatus { get; set; }
    public bool LedMcdu { get; set; }
    public bool LedMenu { get; set; }
    public bool LedDspy { get; set; }
    public bool LedMsg { get; set; }
    public bool LedOfst { get; set; }

    public bool LedsDirty { get; set; } = true;

    /// <summary>
    /// Forgets which annunciators were lit, after the device itself has been blanked. This
    /// state outlives the listener that wrote it — the same session serves the next aircraft —
    /// so leaving it claiming a lamp is lit while the hardware is dark would keep the next
    /// session from lighting it again when the same value comes back.
    /// </summary>
    public void ForgetLeds()
    {
        LedFail = LedFm1 = LedFm2 = LedFm = LedInd = LedRdy = LedExec = LedStatus = LedMcdu = LedMenu = LedDspy = LedMsg = LedOfst = false;
        LedsDirty = true;
    }

    public McduFontFile? Font { get; set; }
    public bool FontDirty { get; set; }
}

/// <summary>
/// A connected CDU. Everything the bridge and the device test write to it goes through here,
/// under one lock.
/// </summary>
internal sealed class CduSession : DeviceSession
{
    /// <summary>
    /// Fonts uploaded in close succession corrupt the panel's glyphs until it is replugged.
    /// The exact limit is not known; this is a margin.
    /// </summary>
    public static readonly TimeSpan MinimumFontInterval = TimeSpan.FromSeconds(3);

    private readonly TimeProvider _time;
    private long? _fontSentAt;

    /// <summary>What the next aircraft wants, until its first page is drawn.</summary>
    private ((int Lines, int Columns) Size, string GreenRgb)? _pendingScreen;

    public ICdu Device { get; }
    public override ICdu Cdu => Device;
    public CduRenderState State { get; } = new();

    public override event EventHandler Disconnected
    {
        add => Device.Disconnected += value;
        remove => Device.Disconnected -= value;
    }

    public CduSession(ICdu device, DeviceIdentifier deviceId, string displayName, TimeProvider? time = null)
        : base(deviceId, displayName)
    {
        Device = device;
        _time = time ?? TimeProvider.System;
    }

    internal override void Initialise()
    {
        lock (State.SyncRoot)
        {
            Device.Reset();
            State.ForgetLeds();
        }
    }

    /// <summary>
    /// Clears the panel for a screen of the bridge's own, undoing whatever the last aircraft
    /// set up. Nothing is sent to the display, which keeps the old page until the caller draws
    /// the new one. Only leaving another grid, the C-130J's, blanks it: the driver does.
    /// </summary>
    public void BeginScene(bool manageLighting)
    {
        lock (State.SyncRoot)
        {
            Device.Output.Clear();
            Device.Screen.Clear();
            _pendingScreen = null;
            SetUpScreen(Device.DefaultScreenSize, Palette.DefaultGreenRgb);

            Device.Leds.TurnAllOn(false);
            Device.RefreshLeds();
            State.ForgetLeds();

            // A brightness the last aircraft had no time to show is not for this scene.
            State.BrightnessDirty = false;
            if (manageLighting) SetBrightness(100, 100, 100);
        }
    }

    /// <summary>
    /// Asks for a grid and a green, null being the panel's own. The panel outlives whoever
    /// draws on it, so both are set every time rather than inherited from the last one. They
    /// wait for the first page: the driver blanks the panel on changing grid, and that page can
    /// be held back for seconds by its font.
    /// </summary>
    public void RequestScreen((int Lines, int Columns)? size, string? greenRgb)
    {
        lock (State.SyncRoot)
        {
            _pendingScreen = (size ?? Device.DefaultScreenSize, greenRgb ?? Palette.DefaultGreenRgb);
        }
    }

    /// <summary>The grid pages must be built for, including one not on the panel yet.</summary>
    public (int Lines, int Columns) ScreenSize
    {
        get
        {
            lock (State.SyncRoot)
            {
                return _pendingScreen?.Size ?? (Device.Screen.LineCount, Device.Screen.ColumnCount);
            }
        }
    }

    // The display is not refreshed: the caller is about to draw on it.
    private void SetUpScreen((int Lines, int Columns) size, string greenRgb)
    {
        Device.SetScreenSize(size.Lines, size.Columns);
        Device.Palette.Green.CopyFrom(PaletteColour.Parse(greenRgb));
        Device.RefreshPalette(forceDisplayRefresh: false);
    }

    /// <summary>
    /// The panels lose their glyphs with the power and then draw no text at all. Sends the
    /// A-10C's font unless this connection has already sent one.
    /// </summary>
    public void SendDefaultFontIfNoneWasSent()
    {
        lock (State.SyncRoot)
        {
            if (_fontSentAt != null) return;

            var path = AircraftListener.ResolveFontForPanel(AircraftRegistry.A10C.FontFile, Device.MaxGlyphHeight);
            SendFont(JsonConvert.DeserializeObject<McduFontFile>(File.ReadAllText(path))
                     ?? throw new InvalidDataException($"Empty font file: {path}"));
        }
    }

    private bool IsTooSoonForAnotherFont =>
        _fontSentAt is { } sentAt && _time.GetElapsedTime(sentAt) < MinimumFontInterval;

    private void SendFont(McduFontFile font)
    {
        Device.UseFont(font, useFullWidth: true);
        _fontSentAt = _time.GetTimestamp();
    }

    /// <summary>
    /// Pushes the annunciators, if any of them moved. Runs on its own tick, far more often
    /// than the screen: a flashing caution lamp sampled at 10 Hz blinks visibly slower than
    /// the one in the cockpit, and this costs nothing on the ticks where nothing changed.
    /// </summary>
    public void RenderLeds()
    {
        lock (State.SyncRoot)
        {
            if (!State.LedsDirty) return;

            Device.Leds.Fail = State.LedFail;
            Device.Leds.Fm1 = State.LedFm1;
            Device.Leds.Fm2 = State.LedFm2;
            Device.Leds.Fm = State.LedFm;
            Device.Leds.Ind = State.LedInd;
            Device.Leds.Rdy = State.LedRdy;
            Device.Leds.Exec = State.LedExec;
            Device.Leds.Line = State.LedStatus;
            Device.Leds.Mcdu = State.LedMcdu;
            Device.Leds.Menu = State.LedMenu;
            Device.Leds.Dspy = State.LedDspy;
            Device.Leds.Msg = State.LedMsg;
            Device.Leds.Ofst = State.LedOfst;
            Device.RefreshLeds();
            State.LedsDirty = false;
        }
    }

    public void Render(Screen source)
    {
        lock (State.SyncRoot)
        {
            var font = State.FontDirty ? State.Font : null;

            // The page may rely on glyphs only its own font has, so it waits for it too.
            if (font != null && IsTooSoonForAnotherFont) return;

            var newScreen = _pendingScreen;
            if (newScreen is { } screen)
            {
                // Before the font, which is laid out for the grid.
                SetUpScreen(screen.Size, screen.GreenRgb);
                _pendingScreen = null;
            }

            if (font != null)
            {
                SendFont(font);
                State.FontDirty = false;
            }

            Device.Screen.CopyFrom(source);
            // A new green has to be drawn even if the characters are the same.
            Device.RefreshDisplay(skipDuplicateCheck: newScreen != null);

            if (State.BrightnessDirty)
            {
                Device.BacklightBrightnessPercent = State.BacklightBrightnessPercent;
                Device.DisplayBrightnessPercent = State.DisplayBrightnessPercent;
                Device.LedBrightnessPercent = State.LedBrightnessPercent;
                Device.RefreshBrightnesses();
                State.BrightnessDirty = false;
            }

            RenderLeds();
        }
    }

    internal override void Close(CloseResetOptions? options)
    {
        lock (State.SyncRoot)
        {
            Device.Output.Clear();
            Device.Screen.Clear();
            Device.ClearFramebuffer();
            Device.Leds.TurnAllOn(false);
            Device.RefreshLeds();
            Device.RefreshDisplay();
            State.ForgetLeds();
            State.BrightnessDirty = false;

            // Not ICdu.Cleanup: the driver takes its brightnesses in another order than the
            // interface names them.
            if (options != null)
                SetBrightness(options.BrightnessPercent, options.BrightnessPercent, options.Markers ? 0 : 100);
        }
    }

    private void SetBrightness(int backlight, int display, int leds)
    {
        Device.BacklightBrightnessPercent = backlight;
        Device.DisplayBrightnessPercent = display;
        Device.LedBrightnessPercent = leds;
        // The setters skip a value they already hold, which may not be what the panel shows.
        Device.RefreshBrightnesses();
    }

    public override void Dispose() => (Device as IDisposable)?.Dispose();
}
