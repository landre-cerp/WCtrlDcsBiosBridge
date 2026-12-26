using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Aircrafts.F14;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class F14PanelTests
{
    private const int Max = 65535;

    // Drums recorded in the simulator, the first two in a steep climb and a steep dive.
    [Theory]
    [InlineData(0.0755, 0.9337, 0.9454, 9945)]
    [InlineData(0.1841, 0.9407, 0.9757, 19976)]
    [InlineData(0.0, 0.5998, 0.0182, 6018)]
    [InlineData(0.0033, 0.7426, 0.9843, 7984)]
    [InlineData(0.0074, 0.8613, 0.9915, 8992)]
    [InlineData(0.2, 0.3, 0.1276, 23128)]
    [InlineData(0.0, 0.5266, 0.9746, 5975)]
    [InlineData(0.0, 0.617, 0.9617, 6962)]
    [InlineData(0.0, 0.5877, 0.0, 6000)]
    // Just before and just after a carry, drums still or lagging.
    [InlineData(0.0, 0.5, 0.96, 5960)]
    [InlineData(0.0, 0.6, 0.999, 5999)]
    [InlineData(0.0998, 0.998, 0.01, 10010)]
    [InlineData(0.1, 0.0, 0.999, 9999)]
    public void ReadsTheAltimeter(double tenThousands, double thousands, double pointer, int feet) =>
        Assert.Equal(feet, F14_Gauges.ToFeet(tenThousands, thousands, pointer));

    [Theory]
    [InlineData(0.295, 0.9506, 0.9075, 0.9, 2999)]
    [InlineData(0.297, 0.9733, 0.9203, 0.8975, 2999)]
    [InlineData(0.2981, 0.9808, 0.9553, 0.9491, 2999)]
    [InlineData(0.3, 0.0, 0.0, 0.0997, 3001)]
    [InlineData(0.2857, 0.925, 0.9015, 0.6886, 2997)]
    [InlineData(0.2494, 0.9072, 0.8231, 0.9253, 2989)]
    [InlineData(0.2451, 0.906, 0.8002, 0.7001, 2987)]
    [InlineData(0.2607, 0.9086, 0.9, 0.2, 2992)]
    [InlineData(0.2996, 0.996, 0.996, 0.96, 3000)]
    [InlineData(0.2999, 0.9999, 0.9999, 0.99, 3000)]
    [InlineData(0.29989, 0.99989, 0.99989, 0.98999, 3000)]
    [InlineData(0.29, 0.9, 0.59999, 0.5, 2965)]
    [InlineData(0.29998, 0.0, 0.0, 0.0, 3000)]
    public void ReadsThePressureSetting(double first, double second, double third, double fourth, int pressure) =>
        Assert.Equal(pressure, F14_Gauges.ToPressure(new[] { first, second, third, fourth }));

    [Theory]
    [InlineData(0.0, -6000)]
    [InlineData(0.1839, -2000)]
    [InlineData(0.3, -1000)]
    [InlineData(0.5, 0)]
    [InlineData(0.6, 500)]
    [InlineData(0.8169, 2000)]
    [InlineData(1.0, 6000)]
    public void ReadsTheVerticalSpeedNeedle(double position, int feetPerMinute) =>
        Assert.InRange(F14_Gauges.ToFeetPerMinute((uint)Math.Round(position * Max), Max),
            feetPerMinute - 20, feetPerMinute + 20);

    [Theory]
    [InlineData(0.0, 0)]
    [InlineData(0.2513, 90)]
    [InlineData(0.7511, 270)]
    [InlineData(1.0, 0)]
    public void ReadsTheCourseKnob(double position, int course) =>
        Assert.Equal(course, F14_Gauges.ToCourse((uint)Math.Round(position * Max), Max));

    [Theory]
    [InlineData(0u, 0u, 2u, 0u, "")]
    [InlineData(1u, 0u, 1u, 0u, "CmdA")]
    [InlineData(0u, 1u, 2u, 0u, "AltHold")]
    [InlineData(1u, 1u, 1u, 1u, "AltHold CmdA")]
    [InlineData(1u, 1u, 1u, 0u, "AltHold CmdA")]
    [InlineData(1u, 1u, 2u, 0u, "AltHold CmdA HdgSel")]
    [InlineData(1u, 0u, 0u, 1u, "CmdA")]
    [InlineData(1u, 0u, 0u, 0u, "CmdA Lnav")]
    public void LightsTheAutopilotPanel(uint engage, uint altitude, uint heading, uint reference, string lit)
    {
        var deck = new FlightDeckState();
        var autopilot = new F14_Autopilot(deck);
        autopilot.SetReferenceLight(reference);
        autopilot.SetAltitude(altitude);
        autopilot.SetHeading(heading);
        autopilot.SetEngage(engage);

        var on = LedCatalog.For(LedDeviceFamily.Pap3).Select(d => d.Id)
            .Where(id => deck.TryGetDefaultLed(LedDeviceFamily.Pap3, id, out var state) && state)
            .OrderBy(id => id, StringComparer.Ordinal);

        Assert.Equal(lit, string.Join(' ', on));
        Assert.Equal(lit.Contains("CmdA"), deck.TryGetDefaultLed(LedDeviceFamily.FcuEfis, "Ap1", out var ap1) && ap1);
        Assert.Equal(lit.Contains("AltHold"), deck.AltitudeHold);
        Assert.Equal(lit.Contains("HdgSel"), deck.HeadingHold);
    }

    [Theory]
    [InlineData("F-14B")]
    [InlineData("F-14B(U)")]
    public void TheEditorDescribesWhatLightsThePanelLeds(string aircraft)
    {
        var defaults = LedDefaults.ForDisplayName(aircraft);

        Assert.All(new[] { "CmdA", "AltHold", "HdgSel", "Lnav" }, led =>
            Assert.NotNull(defaults.For(LedDeviceFamily.Pap3, led).ComputedFrom));
        Assert.NotNull(defaults.For(LedDeviceFamily.FcuEfis, "Ap1").ComputedFrom);
    }
}
