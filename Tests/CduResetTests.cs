using System.Reflection;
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

    [Fact]
    public void UpdatingTheWaitingScreen_RedrawsWithoutAReset()
    {
        var (cdu, fake) = NewCdu();
        using var context = new CduDeviceContext(cdu, new UserOptions(), switchWithSeat: true);

        context.ShowWaitingScreen();
        context.UpdateWaitingScreen(null, "0.11.4");

        Assert.Single(fake.Calls, nameof(ICdu.Reset));
        Assert.Equal(2, fake.Calls.Count(c => c == nameof(ICdu.RefreshDisplay)));
    }

    [Fact]
    public void Cleanup_LeavesTheBrightnessAloneWhenTheUserManagesIt()
    {
        var (cdu, fake) = NewCdu();
        cdu.Leds.Fail = true;

        new AircraftCduContext(cdu, manageLighting: false).Cleanup();

        // ICdu.Cleanup is what turns the backlights off.
        Assert.DoesNotContain(nameof(ICdu.Cleanup), fake.Calls);
        Assert.False(cdu.Leds.Fail);
        Assert.Equal([nameof(ICdu.ClearFramebuffer), nameof(ICdu.RefreshLeds), nameof(ICdu.RefreshDisplay)], fake.Calls);
    }

    [Fact]
    public void Cleanup_TurnsTheBacklightsOffWhenTheAppManagesThem()
    {
        var (cdu, fake) = NewCdu();

        new AircraftCduContext(cdu, manageLighting: true).Cleanup();

        Assert.Contains(nameof(ICdu.Cleanup), fake.Calls);
    }
}
