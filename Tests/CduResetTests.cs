using System.Reflection;
using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Devices.Cdu;
using WwDevicesDotNet;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class CduResetTests
{
    private static (ICdu Cdu, DeviceTesterTests.FakeCdu Fake) NewCdu()
    {
        var cdu = DispatchProxy.Create<ICdu, DeviceTesterTests.FakeCdu>();
        return (cdu, (DeviceTesterTests.FakeCdu)(object)cdu);
    }

    internal static CduSession Session(ICdu cdu, TimeProvider? time = null) =>
        new(cdu, SupportedDevices.AllSupportedDevices.First(), "PFP", time);

    [Fact]
    public void ChangingScene_NeverResetsNorBlanksTheCdu()
    {
        var (cdu, fake) = NewCdu();
        using var context = new CduDeviceContext(Session(cdu), new UserOptions(), switchWithSeat: true);

        context.ShowWaitingScreen();
        context.ShowSeatSelectionScreen(AircraftRegistry.A10C);
        context.ResetForNewCycle();
        context.ShowWaitingScreen();

        Assert.DoesNotContain(nameof(ICdu.Reset), fake.Calls);
        Assert.DoesNotContain(nameof(ICdu.ClearFramebuffer), fake.Calls);
        // One frame a screen: no empty one in between.
        Assert.Equal(3, fake.Calls.Count(c => c == nameof(ICdu.RefreshDisplay)));
    }

    /// <summary>What the C-130J leaves behind: its own grid and green, and lit annunciators.</summary>
    [Fact]
    public void BeginScene_UndoesWhatTheAircraftSetUp()
    {
        var (cdu, fake) = NewCdu();
        var session = Session(cdu);
        session.PrepareScreen((14, 25), "112233");
        session.State.LedFail = true;
        session.RenderLeds();

        session.BeginScene(manageLighting: true);

        Assert.Equal((14, 24), fake.ScreenSizes[^1]);
        Assert.Equal(PaletteColour.Parse(Palette.DefaultGreenRgb).ToString(), cdu.Palette.Green.ToString());
        Assert.False(cdu.Leds.Fail);
        Assert.False(session.State.LedFail);
        Assert.Equal(100, fake.Set(nameof(ICdu.BacklightBrightnessPercent)));
    }

    [Fact]
    public void Brightness_IsLeftAloneWhenTheUserManagesIt()
    {
        var (cdu, fake) = NewCdu();
        var session = Session(cdu);
        cdu.Leds.Fail = true;

        session.BeginScene(manageLighting: false);
        session.Close(null);

        Assert.False(cdu.Leds.Fail);
        Assert.Contains(nameof(ICdu.RefreshDisplay), fake.Calls);
        Assert.DoesNotContain(nameof(ICdu.RefreshBrightnesses), fake.Calls);
        Assert.Null(fake.Set(nameof(ICdu.BacklightBrightnessPercent)));
        Assert.Null(fake.Set(nameof(ICdu.DisplayBrightnessPercent)));
    }

    [Theory]
    [InlineData(true, true, 0, 0)]
    [InlineData(true, false, 0, 100)]
    [InlineData(false, true, 80, 0)]
    public void Close_LeavesTheLightsAsTheOptionsSay(bool backlight, bool markers, int expectedBacklight, int expectedLeds)
    {
        var (cdu, fake) = NewCdu();

        Session(cdu).Close(new CloseResetOptions(backlight, markers));

        Assert.Equal(expectedBacklight, fake.Set(nameof(ICdu.BacklightBrightnessPercent)));
        Assert.Equal(expectedBacklight, fake.Set(nameof(ICdu.DisplayBrightnessPercent)));
        Assert.Equal(expectedLeds, fake.Set(nameof(ICdu.LedBrightnessPercent)));
        Assert.Contains(nameof(ICdu.RefreshBrightnesses), fake.Calls);
    }

    [Fact]
    public void UpdatingTheWaitingScreen_OnlyRedraws()
    {
        var (cdu, fake) = NewCdu();
        using var context = new CduDeviceContext(Session(cdu), new UserOptions(), switchWithSeat: true);
        context.ShowWaitingScreen();
        fake.Calls.Clear();

        context.UpdateWaitingScreen(null, "0.11.4");

        Assert.Equal([nameof(ICdu.RefreshDisplay)], fake.Calls);
    }
}
