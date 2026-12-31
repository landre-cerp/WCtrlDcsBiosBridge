using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class AJS37RegistryTests
{
    [Fact]
    public void DetectedByItsDcsBiosName()
    {
        Assert.Same(AircraftRegistry.AJS37, AircraftRegistry.FindByDcsBiosName("AJS37"));
    }

    [Fact]
    public void IsInTheRegistry()
    {
        Assert.Contains(AircraftRegistry.AJS37, AircraftRegistry.All);
        Assert.Same(AircraftRegistry.AJS37, AircraftRegistry.Find(AircraftRegistry.AJS37.ModuleId));
        Assert.Contains("AJS37.json", AircraftRegistry.ExpectedJsonFiles);
    }

    [Fact]
    public void DoesNotShadowAnotherAircraft()
    {
        var names = AircraftRegistry.All.SelectMany(d => d.DcsBiosNames).ToList();

        Assert.All(AircraftRegistry.AJS37.DcsBiosNames, own =>
            Assert.DoesNotContain(names, other =>
                other != own && own.StartsWith(other, StringComparison.OrdinalIgnoreCase)));
    }
}
