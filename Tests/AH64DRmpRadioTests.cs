using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class AH64DRmpRadioTests
{
    private sealed class Rig
    {
        public readonly AH64D_RadioState State = new();
        public readonly RadioPanelState Panel = new();
        public readonly FlightDeckState Deck = new();
        public readonly List<(string Control, string Value)> Sent = new();
        public readonly AH64D_RmpRadio Radio;
        public long Now = 10_000;

        public Rig()
        {
            // As read from the simulator.
            string[] rows =
            [
                "~<>VHF*  134.000   MAN                134.000   MAN     ",
                " ==UHF*  240.000   PRE 2         L2   305.000   MAN     ",
                " ==FM1*   30.015   PRE 3    NORM L3    30.000   MAN     ",
                " ==FM2*   30.020   PRE 4         L4    30.000   MAN     ",
                " ==HF *    2.0000A MAN      LOW         2.0000A MAN     ",
            ];
            Radio = new AH64D_RmpRadio(State, Panel, (c, v) => Sent.Add((c, v)), Deck.SetSignal, () => Now);
            Radio.Update(() => rows.CopyTo(State.Rows, 0));
        }

        public (string, string) Shown => (Panel.Active, Panel.Standby);

        /// <summary>The EUFD shows these two frequencies for a radio.</summary>
        public void Eufd(int row, string name, string active, string standby) =>
            Radio.Update(() => State.Rows[row] = $" =={name}*  {active,7}   MAN                {standby,7}   MAN     ");

        public void Press(params RadioPanelKey[] keys)
        {
            foreach (var key in keys) Panel.Press(key);
        }
    }

    [Theory]
    [InlineData(nameof(RadioPanelKey.ShowComm1), "134.000", "134.000", FlightDeckSignal.RadioSlot1)]
    [InlineData(nameof(RadioPanelKey.ShowComm2), "240.000", "305.000", FlightDeckSignal.RadioSlot2)]
    [InlineData(nameof(RadioPanelKey.ShowComm3), "30.015", "30.000", FlightDeckSignal.RadioSlot3)]
    [InlineData(nameof(RadioPanelKey.ShowComm4), "30.020", "30.000", FlightDeckSignal.RadioSlot4)]
    [InlineData(nameof(RadioPanelKey.ShowComm5), "2.000", "2.000", FlightDeckSignal.RadioSlot5)]
    public void EachKeyShowsItsRadioAndLightsAlone(string key, string active, string standby, FlightDeckSignal lit)
    {
        var rig = new Rig();
        rig.Press(Enum.Parse<RadioPanelKey>(key));

        Assert.Equal((active, standby), rig.Shown);
        FlightDeckSignal[] slots =
        [
            FlightDeckSignal.RadioSlot1, FlightDeckSignal.RadioSlot2, FlightDeckSignal.RadioSlot3,
            FlightDeckSignal.RadioSlot4, FlightDeckSignal.RadioSlot5,
        ];
        Assert.Equal(new[] { lit }, slots.Where(s => rig.Deck.GetSignal(s) == true));
        Assert.Empty(rig.Sent);
    }

    [Theory]
    [InlineData(nameof(RadioPanelKey.ShowComm1), "VHF_AM_RADIO", "135.025", "134.000")]
    [InlineData(nameof(RadioPanelKey.ShowComm2), "UHF_RADIO", "306.025", "240.000")]
    [InlineData(nameof(RadioPanelKey.ShowComm3), "FM1_RADIO", "31.025", "30.015")]
    [InlineData(nameof(RadioPanelKey.ShowComm4), "FM2_RADIO", "31.025", "30.020")]
    [InlineData(nameof(RadioPanelKey.ShowComm5), "HF_RADIO", "3.001", "2.000")]
    public void SwapSendsTheStandbyAndKeepsTheOldFrequencyAsItWas(string key, string control, string sent, string standby)
    {
        var rig = new Rig();
        rig.Press(Enum.Parse<RadioPanelKey>(key), RadioPanelKey.CoarseUp, RadioPanelKey.FineUp, RadioPanelKey.Swap);

        Assert.Equal((control, sent), Assert.Single(rig.Sent));
        Assert.Equal(standby, rig.Panel.Standby);
    }

    [Fact]
    public void AfterSwapTheStandbyFollowsTheEufdAgain()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        Assert.Equal(("240.000", "240.000"), rig.Shown);

        // Not a second time before the EUFD answers.
        rig.Press(RadioPanelKey.Swap);
        Assert.Equal(("UHF_RADIO", "306.000"), Assert.Single(rig.Sent));

        rig.Eufd(1, "UHF", "306.000", "240.000");
        Assert.Equal(("306.000", "240.000"), rig.Shown);

        // The pilot swaps on the EUFD.
        rig.Eufd(1, "UHF", "240.000", "306.000");
        Assert.Equal(("240.000", "306.000"), rig.Shown);
    }

    [Fact]
    public void ATunedStandbyStaysUntilSwapWhateverTheEufdShows()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.CoarseUp);
        rig.Eufd(1, "UHF", "240.000", "263.000");
        Assert.Equal(("240.000", "306.000"), rig.Shown);
    }

    [Fact]
    public void ASwapTheRadioIgnoresIsForgotten()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.Swap);
        rig.Now += 3_000;
        rig.Radio.Update(() => { });
        Assert.Equal(("240.000", "305.000"), rig.Shown);

        rig.Press(RadioPanelKey.Swap);
        Assert.Equal(2, rig.Sent.Count);
    }

    [Fact]
    public void AnUntouchedHfStandbyIsSentToTheLastDigit()
    {
        var rig = new Rig();
        rig.Radio.Update(() => rig.State.Rows[4] = " ==HF *    2.0000A MAN      LOW        12.3456A MAN     ");
        rig.Press(RadioPanelKey.ShowComm5, RadioPanelKey.Swap);
        Assert.Equal(("HF_RADIO", "12.3456"), Assert.Single(rig.Sent));
    }

    [Fact]
    public void AnHfStandby100HzAwayIsStillSwapped()
    {
        var rig = new Rig();
        void Hf(string active, string standby) => rig.Radio.Update(() =>
            rig.State.Rows[4] = $" ==HF *   {active,7}A MAN      LOW        {standby,7}A MAN     ");
        rig.Press(RadioPanelKey.ShowComm5);

        Hf("2.0000", "2.0001");
        rig.Press(RadioPanelKey.Swap);
        Assert.Equal(("HF_RADIO", "2.0001"), Assert.Single(rig.Sent));

        // Not again until the EUFD shows it, to the last digit.
        Hf("2.0000", "2.0001");
        rig.Press(RadioPanelKey.Swap);
        Assert.Single(rig.Sent);

        Hf("2.0001", "2.0000");
        rig.Press(RadioPanelKey.Swap);
        Assert.Equal(("HF_RADIO", "2.0000"), rig.Sent[^1]);
        Assert.Equal(2, rig.Sent.Count);

        // A copy of the active is the active.
        Hf("2.0004", "3.0000");
        rig.Press(RadioPanelKey.Sync, RadioPanelKey.Swap);
        Assert.Equal(2, rig.Sent.Count);
    }

    [Fact]
    public void ThePresetPageHidesTheStandbyWithoutLosingIt()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2);
        rig.Radio.Update(() => rig.State.Rows[1] = " ==UHF*  240.000   PRE 2         L2  | PRE 7    127.500 ");
        Assert.Equal(("240.000", "305.000"), rig.Shown);
    }

    [Fact]
    public void TheLowerRingGoesToTheNextChannelFromAFrequencyBetweenTwo()
    {
        var rig = new Rig();
        rig.Eufd(2, "FM1", "40.000", "30.015");
        rig.Press(RadioPanelKey.ShowComm3, RadioPanelKey.FineUp);
        Assert.Equal("30.025", rig.Panel.Standby);
        rig.Press(RadioPanelKey.FineUp);
        Assert.Equal("30.050", rig.Panel.Standby);

        rig.Eufd(3, "FM2", "40.000", "30.020");
        rig.Press(RadioPanelKey.ShowComm4, RadioPanelKey.FineDown);
        Assert.Equal("30.000", rig.Panel.Standby);
        rig.Press(RadioPanelKey.FineDown);
        Assert.Equal("30.000", rig.Panel.Standby);
    }

    [Fact]
    public void TheRingsStopAtTheEndsOfTheBand()
    {
        var rig = new Rig();
        for (var i = 0; i < 30; i++) rig.Press(RadioPanelKey.CoarseUp);
        Assert.Equal("151.975", rig.Panel.Standby);

        rig.Press(RadioPanelKey.ShowComm5, RadioPanelKey.CoarseDown);
        Assert.Equal("2.000", rig.Panel.Standby);
        for (var i = 0; i < 40; i++) rig.Press(RadioPanelKey.CoarseUp);
        Assert.Equal("29.999", rig.Panel.Standby);
    }

    [Fact]
    public void TheKnobPushCopiesTheActiveAndSwapThenSendsNothing()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Sync, RadioPanelKey.Swap);

        Assert.Equal(("134.000", "134.000"), rig.Shown);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void SelFollowsTheAsteriskOfTheRadioShown()
    {
        var rig = new Rig();
        Assert.True(rig.Deck.RadioSquelch);

        rig.Radio.Update(() => rig.State.Rows[0] = "~<>VHF   134.000   MAN                134.000   MAN     ");
        Assert.False(rig.Deck.RadioSquelch);

        rig.Press(RadioPanelKey.ShowComm5);
        Assert.True(rig.Deck.RadioSquelch);
    }

    [Theory]
    [InlineData("")]
    [InlineData("                                                        ")]
    public void ABlankEufdBlanksThePanelAndStopsItsKeys(string row)
    {
        var rig = new Rig();
        rig.Radio.Update(() => rig.State.Rows[0] = row);
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Swap);

        Assert.Equal(("", ""), rig.Shown);
        Assert.False(rig.Deck.RadioSquelch);
        Assert.True(rig.Deck.RadioSlot1);
        Assert.Empty(rig.Sent);
    }
}
