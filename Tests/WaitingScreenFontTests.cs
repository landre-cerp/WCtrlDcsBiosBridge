using System.Reflection;
using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Devices.Cdu;
using WCtrlDcsBiosBridge.Services.Diagnostics;
using WwDevicesDotNet;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class WaitingScreenFontTests
{
    private sealed class FakeTime : TimeProvider
    {
        private long _now;
        public override long TimestampFrequency => TimeSpan.TicksPerSecond;
        public override long GetTimestamp() => _now;
        public void Advance(TimeSpan by) => _now += by.Ticks;
    }

    private static (ICdu Cdu, DeviceTesterTests.FakeCdu Fake) NewCdu()
    {
        var cdu = DispatchProxy.Create<ICdu, DeviceTesterTests.FakeCdu>();
        return (cdu, (DeviceTesterTests.FakeCdu)(object)cdu);
    }

    private static int FontsSent(DeviceTesterTests.FakeCdu fake) => fake.Calls.Count(c => c == nameof(ICdu.UseFont));

    [Fact]
    public void WaitingScreen_SendsAFontOnceBeforeItsText()
    {
        var (cdu, fake) = NewCdu();
        using var context = new CduDeviceContext(cdu, new UserOptions(), switchWithSeat: true);

        context.ShowWaitingScreen();
        context.ShowWaitingScreen();

        Assert.Equal(1, FontsSent(fake));
        Assert.True(fake.Calls.IndexOf(nameof(ICdu.UseFont)) < fake.Calls.IndexOf(nameof(ICdu.RefreshDisplay)));
    }

    [Fact]
    public void AircraftFont_WaitsUntilTheDefaultOneIsOldEnough()
    {
        var (cdu, fake) = NewCdu();
        var time = new FakeTime();
        var renderer = new CduRenderer(cdu, time);
        var state = new CduRenderState();
        var aircraftFont = new McduFontFile();

        renderer.SendDefaultFontIfNoneWasSent(state);
        state.Font = aircraftFont;
        state.FontDirty = true;

        time.Advance(CduFonts.MinimumInterval - TimeSpan.FromMilliseconds(1));
        renderer.Render(new Screen(14, 24), state);
        Assert.Equal(1, FontsSent(fake));
        Assert.DoesNotContain(nameof(ICdu.RefreshDisplay), fake.Calls);

        time.Advance(TimeSpan.FromMilliseconds(1));
        renderer.Render(new Screen(14, 24), state);
        Assert.Same(aircraftFont, fake.Font);
        Assert.Contains(nameof(ICdu.RefreshDisplay), fake.Calls);
    }

    [Fact]
    public void AircraftFont_WaitsAfterTheDeviceTestToo()
    {
        var (cdu, fake) = NewCdu();
        using (var tester = new CduTester(cdu, "PFP")) tester.LightAll();

        var state = new CduRenderState { Font = new McduFontFile(), FontDirty = true };
        new CduRenderer(cdu).Render(new Screen(14, 24), state);

        Assert.Equal(1, FontsSent(fake));
        Assert.True(state.FontDirty);
    }

    [Fact]
    public void AircraftFont_IsSentAtOnceWhenNoneWasSentBefore()
    {
        var (cdu, fake) = NewCdu();
        var state = new CduRenderState { Font = new McduFontFile(), FontDirty = true };

        new CduRenderer(cdu, new FakeTime()).Render(new Screen(14, 24), state);

        Assert.Equal(1, FontsSent(fake));
    }
}
