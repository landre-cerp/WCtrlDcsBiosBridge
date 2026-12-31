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
        using var context = new CduDeviceContext(CduResetTests.Session(cdu), new UserOptions(), switchWithSeat: true);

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
        var session = CduResetTests.Session(cdu, time);
        var aircraftFont = new McduFontFile();

        session.SendDefaultFontIfNoneWasSent();
        session.State.Font = aircraftFont;
        session.State.FontDirty = true;

        time.Advance(CduSession.MinimumFontInterval - TimeSpan.FromMilliseconds(1));
        session.Render(new Screen(14, 24));
        Assert.Equal(1, FontsSent(fake));
        Assert.DoesNotContain(nameof(ICdu.RefreshDisplay), fake.Calls);

        time.Advance(TimeSpan.FromMilliseconds(1));
        session.Render(new Screen(14, 24));
        Assert.Same(aircraftFont, fake.Font);
        Assert.Contains(nameof(ICdu.RefreshDisplay), fake.Calls);
    }

    [Fact]
    public void AircraftFont_WaitsAfterTheDeviceTestToo()
    {
        var (cdu, fake) = NewCdu();
        var session = CduResetTests.Session(cdu);
        using (var tester = new CduTester(session)) tester.LightAll();

        session.State.Font = new McduFontFile();
        session.State.FontDirty = true;
        session.Render(new Screen(14, 24));

        Assert.Equal(1, FontsSent(fake));
        Assert.True(session.State.FontDirty);
    }

    [Fact]
    public void AircraftFont_IsSentAtOnceWhenNoneWasSentBefore()
    {
        var (cdu, fake) = NewCdu();
        var session = CduResetTests.Session(cdu, new FakeTime());
        session.State.Font = new McduFontFile();
        session.State.FontDirty = true;

        session.Render(new Screen(14, 24));

        Assert.Equal(1, FontsSent(fake));
    }
}
