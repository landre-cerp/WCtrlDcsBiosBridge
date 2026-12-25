using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Aircrafts.F14;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class F14RmpRadioTests
{
    private sealed class Rig
    {
        public readonly F14_RadioState State = new()
        {
            UhfFreq = "251.000", UhfFunction = 2, UhfFreqMode = 1,
            VuhfFreq = "124.500", VuhfMode = 1, VuhfFreqMode = 1,
        };
        public readonly RadioPanelState Panel = new();
        public readonly FlightDeckState Deck = new();
        public readonly List<(string Control, string Value)> Sent = new();
        public readonly F14_RmpRadio Radio;

        public Rig()
        {
            Radio = new F14_RmpRadio(State, Panel, (c, v) => Sent.Add((c, v)), Deck.SetSignal);
            Radio.Refresh();
        }

        public void Press(params RadioPanelKey[] keys)
        {
            foreach (var key in keys) Panel.Press(key);
        }

        public (string, string) Shown => (Panel.Active, Panel.Standby);
    }

    [Fact]
    public void StartsOnThePilotsUhfWithItsKeyLit()
    {
        var rig = new Rig();

        Assert.Equal(("251.000", "251.000"), rig.Shown);
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot2));
    }

    [Fact]
    public void TheVhfKeysPickTheRadioAndTheThirdDoesNothing()
    {
        var rig = new Rig();

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.Equal(("124.500", "124.500"), rig.Shown);
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot2));

        rig.Press(RadioPanelKey.ShowComm3, RadioPanelKey.ShowAdf, RadioPanelKey.ShowNav);
        Assert.Equal(("124.500", "124.500"), rig.Shown);

        rig.Press(RadioPanelKey.ShowComm1);
        Assert.Equal(("251.000", "251.000"), rig.Shown);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void SwapSetsTheRadioAndKeepsTheOldFrequencyAsStandby()
    {
        var rig = new Rig();

        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.FineUp);
        Assert.Equal(("251.000", "252.025"), rig.Shown);
        Assert.Empty(rig.Sent);

        rig.Press(RadioPanelKey.Swap);
        Assert.Equal(new[] { ("UHF_FREQ", "252.025") }, rig.Sent);

        rig.State.UhfFreq = "252.025";
        rig.Radio.Refresh();
        Assert.Equal(("252.025", "251.000"), rig.Shown);
    }

    [Fact]
    public void EachRadioKeepsItsOwnStandbyAndControl()
    {
        var rig = new Rig();

        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.ShowComm2, RadioPanelKey.CoarseDown);
        Assert.Equal(("124.500", "123.500"), rig.Shown);

        rig.Press(RadioPanelKey.Swap);
        Assert.Equal(new[] { ("VUHF_FREQ", "123.500") }, rig.Sent);

        rig.Press(RadioPanelKey.ShowComm1);
        Assert.Equal(("251.000", "252.000"), rig.Shown);
    }

    [Fact]
    public void TheArc182TakesItsLowBandAsDcsBiosPadsIt()
    {
        var rig = new Rig();
        rig.State.VuhfFreq = " 87.975";
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.FineUp);

        Assert.Equal(("87.975", "108.000"), rig.Shown);
    }

    [Fact]
    public void KnobPushCopiesTheActiveIntoTheStandby()
    {
        var rig = new Rig();

        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Sync);

        Assert.Equal(("251.000", "251.000"), rig.Shown);
    }

    [Fact]
    public void SwapWithNothingTunedSendsNothing()
    {
        var rig = new Rig();

        rig.Press(RadioPanelKey.Swap);

        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void PresetShowsTheChannelAndTheRingsChangeIt()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.CoarseUp);                   // standby 252.000
        rig.State.UhfFreqMode = 0;
        rig.State.UhfDisplay = "     2 ";
        rig.Radio.Refresh();

        Assert.Equal(("CH   2", ""), rig.Shown);

        rig.Press(RadioPanelKey.Sync, RadioPanelKey.Swap);
        Assert.Empty(rig.Sent);

        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.FineUp, RadioPanelKey.CoarseDown, RadioPanelKey.FineDown);
        Assert.Equal(
            new[]
            {
                ("PLT_UHF1_PRESETS", "INC"), ("PLT_UHF1_PRESETS", "INC"),
                ("PLT_UHF1_PRESETS", "DEC"), ("PLT_UHF1_PRESETS", "DEC"),
            },
            rig.Sent);

        // The standby tuned before is still there.
        rig.State.UhfFreqMode = 1;
        rig.Radio.Refresh();
        Assert.Equal(("251.000", "252.000"), rig.Shown);
    }

    [Fact]
    public void PresetOnTheArc182HasItsOwnChannel()
    {
        var rig = new Rig();
        rig.State.VuhfFreqMode = 3;
        rig.State.VuhfDisplay = "    12 ";
        rig.Press(RadioPanelKey.ShowComm2);

        Assert.Equal(("CH  12", ""), rig.Shown);

        rig.Press(RadioPanelKey.FineUp);
        Assert.Equal(new[] { ("RIO_VUHF_PRESETS", "INC") }, rig.Sent);
    }

    [Theory]
    [InlineData(0)]   // 243
    [InlineData(2)]   // G
    [InlineData(4)]   // READ
    [InlineData(5)]   // LOAD
    public void ThereIsNoStandbyOutsideManual(int mode)
    {
        var rig = new Rig();
        rig.State.VuhfFreqMode = mode;
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.CoarseUp, RadioPanelKey.Sync, RadioPanelKey.Swap);

        Assert.Empty(rig.Sent);
        Assert.Equal(("124.500", ""), rig.Shown);
    }

    [Fact]
    public void TheUhfGuardBlanksTheStandbyAndKeepsItForLater()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.CoarseUp);                   // standby 252.000
        rig.State.UhfFreqMode = 2;
        rig.State.UhfFreq = "243.000";
        rig.Radio.Refresh();

        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Sync, RadioPanelKey.Swap);

        Assert.Empty(rig.Sent);
        Assert.Equal(("243.000", ""), rig.Shown);

        rig.State.UhfFreqMode = 1;
        rig.State.UhfFreq = "251.000";
        rig.Radio.Refresh();
        Assert.Equal(("251.000", "252.000"), rig.Shown);
    }

    [Fact]
    public void TheBrightnessIsThatOfTheRadioShown()
    {
        var rig = new Rig();
        Assert.Null(rig.Panel.Brightness);

        rig.State.UhfBrightness = 85;
        rig.State.VuhfBrightness = 255;
        rig.Radio.Refresh();
        Assert.Equal((byte)85, rig.Panel.Brightness);

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.Equal((byte)255, rig.Panel.Brightness);
    }

    [Fact]
    public void TheLampTestLightsBothDisplaysOfItsRadioOnly()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.CoarseUp);                   // standby 252.000
        rig.State.UhfOwnDisplay = "888.888";
        rig.Radio.Refresh();
        Assert.Equal(("888.888", "888.888"), rig.Shown);

        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Sync, RadioPanelKey.Swap);
        Assert.Empty(rig.Sent);

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.Equal(("124.500", "124.500"), rig.Shown);

        rig.State.UhfOwnDisplay = "251.000";
        rig.Press(RadioPanelKey.ShowComm1);
        Assert.Equal(("251.000", "252.000"), rig.Shown);
    }

    [Fact]
    public void ARadioThatIsOffBlanksThePanelAndKeepsItsKeyLit()
    {
        var rig = new Rig();
        rig.State.UhfFunction = 0;
        rig.Radio.Refresh();

        Assert.Equal(("", ""), rig.Shown);
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));

        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        Assert.Empty(rig.Sent);

        rig.State.UhfFunction = 1;
        rig.Radio.Refresh();
        Assert.Equal(("251.000", "251.000"), rig.Shown);
    }

    [Fact]
    public void SelFollowsTheSquelchOfTheRadioShownWhileItIsOn()
    {
        var rig = new Rig();
        rig.State.UhfSquelch = true;
        rig.Radio.Refresh();
        Assert.True(rig.Deck.RadioSquelch);

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.False(rig.Deck.RadioSquelch);

        rig.State.VuhfSquelch = true;
        rig.Radio.Refresh();
        Assert.True(rig.Deck.RadioSquelch);

        rig.State.VuhfMode = 0;
        rig.Radio.Refresh();
        Assert.False(rig.Deck.RadioSquelch);
    }

    [Fact]
    public void AmIsLitWhileTheArc182ShownIsOnAm()
    {
        var rig = new Rig();
        rig.State.VuhfAm = true;
        rig.Radio.Refresh();
        Assert.False(rig.Deck.RadioAm);

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.True(rig.Deck.RadioAm);

        rig.State.VuhfAm = false;
        rig.Radio.Refresh();
        Assert.False(rig.Deck.RadioAm);

        rig.State.VuhfAm = true;
        rig.State.VuhfMode = 0;
        rig.Radio.Refresh();
        Assert.False(rig.Deck.RadioAm);
    }
}
