using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WwDevicesDotNet;
using WwDevicesDotNet.Winctrl.Agp32;
using WwDevicesDotNet.Winctrl.FcuAndEfis;
using WwDevicesDotNet.Winctrl.Icp;
using WwDevicesDotNet.Winctrl.Pap3;
using WwDevicesDotNet.Winctrl.Rmp32;
using WwDevicesDotNet.Winctrl.Ufc2;

namespace WCtrlDcsBiosBridge.Services.Diagnostics;

/// <summary>What a device shows when everything on it is lit.</summary>
internal static class DeviceTestPattern
{
    private const string FillCharacters = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";

    private static readonly Colour[] FillColours =
        [Colour.White, Colour.Green, Colour.Cyan, Colour.Amber, Colour.Magenta, Colour.Yellow, Colour.Red];

    /// <summary>The LED family of a panel, or null for one without LEDs (PDC-3, ICP, UFC 2).</summary>
    public static LedDeviceFamily? FamilyOf(IFrontpanel panel) => panel switch
    {
        FcuEfisDevice => LedDeviceFamily.FcuEfis,
        Pap3Device => LedDeviceFamily.Pap3,
        Agp32Device => LedDeviceFamily.Agp32,
        Rmp32Device => LedDeviceFamily.Rmp32,
        _ => null
    };

    public static IFrontpanelState? DisplayOf(IFrontpanel panel) => panel switch
    {
        IcpDevice => IcpDisplay(),
        Ufc2Device => Ufc2Display(),
        _ => DisplayFor(FamilyOf(panel))
    };

    public static Ufc2State Ufc2Display() => new()
    {
        ScratchpadString1 = "8",
        ScratchpadString2 = "8",
        ScratchpadNumber = "8888888",
        Option1 = "8888",
        Option2 = "8888",
        Option3 = "8888",
        Option4 = "8888",
        Option5 = "8888",
        Option1Cued = true,
        Option2Cued = true,
        Option3Cued = true,
        Option4Cued = true,
        Option5Cued = true,
        Comm1 = "18",
        Comm2 = "18"
    };

    public static IcpState IcpDisplay()
    {
        var state = new IcpState();
        Array.Fill(state.Lines, new string('8', IcpState.ColumnCount));
        return state;
    }

    public static IFrontpanelState? DisplayFor(LedDeviceFamily? family) => family switch
    {
        LedDeviceFamily.FcuEfis => new FcuEfisState
        {
            Speed = 888,
            Heading = 359, // the driver allows no more, so this one cannot show eights
            Altitude = 88888,
            VerticalSpeed = 8888,
            SpeedManaged = true,
            HeadingManaged = true,
            AltitudeManaged = true,
            LatIndicator = true,
            LvlIndicator = true,
            LvlLeftBracket = true,
            LvlRightBracket = true,
            VsHorzIndicator = true,
            LeftBaroPressure = 8888,
            LeftBaroQnh = true,
            LeftBaroQfe = true,
            RightBaroPressure = 8888,
            RightBaroQnh = true,
            RightBaroQfe = true
        },
        // MagneticActivated stays off: it holds the A/T switch, it is not a light.
        LedDeviceFamily.Pap3 => new Pap3State
        {
            SpeedDisplay = "888",
            PltCourse = "888",
            CplCourse = "888",
            HeadingDisplay = "888",
            AltitudeDisplay = "88888",
            VerticalSpeedDisplay = "8888"
        },
        LedDeviceFamily.Agp32 => new Agp32State
        {
            ChrDisplay = "8888",
            ClockDisplay = "888888",
            EtDisplay = "8888"
        },
        LedDeviceFamily.Rmp32 => new Rmp32State
        {
            ActiveDisplay = "888.888",
            StandbyDisplay = "888.888"
        },
        _ => null
    };

    /// <summary>Every LED of the catalogue, lit, so one added there is tested as well.</summary>
    public static IFrontpanelLeds? LedsFor(LedDeviceFamily? family)
    {
        IFrontpanelLeds? leds = family switch
        {
            LedDeviceFamily.FcuEfis => new FcuEfisLeds(),
            LedDeviceFamily.Pap3 => new Pap3Leds(),
            LedDeviceFamily.Agp32 => new Agp32State.Agp32Leds(),
            LedDeviceFamily.Rmp32 => new Rmp32Leds(),
            _ => null
        };

        if (leds != null)
        {
            foreach (var led in LedCatalog.For(family!.Value)) led.Set?.Invoke(leds, true);
        }

        return leds;
    }

    /// <summary>Fills every cell, one colour per line, with the device name in the middle.</summary>
    public static void FillScreen(Screen screen, string deviceName)
    {
        screen.Clear();

        var next = 0;
        for (var line = 0; line < screen.LineCount; line++)
        {
            screen.Goto(line);
            screen.Colour = FillColours[line % FillColours.Length];
            for (var column = 0; column < screen.ColumnCount; column++)
                screen.Put(FillCharacters[next++ % FillCharacters.Length], advanceColumn: true);
        }

        // Printable ASCII only: a multi-byte character shifts every cell after it.
        var name = new string(deviceName.Where(c => c is >= ' ' and <= '~').ToArray());
        if (name.Length > screen.ColumnCount) name = name[..screen.ColumnCount];

        var middle = screen.LineCount / 2;
        var blank = new string(' ', screen.ColumnCount);
        for (var line = Math.Max(0, middle - 1); line <= Math.Min(screen.LineCount - 1, middle + 1); line++)
        {
            screen.Goto(line);
            screen.Write(blank);
        }

        screen.Goto(middle);
        screen.Colour = Colour.White;
        screen.CentreColumnFor(name);
        screen.Write(name);
    }
}
