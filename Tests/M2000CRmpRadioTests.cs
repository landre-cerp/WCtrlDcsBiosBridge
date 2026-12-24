using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class M2000CRmpRadioTests
{
    private sealed class Rig
    {
        public readonly M2000C_RadioState State = new()
        {
            VuhfFreq = "129.000", VuhfDisplay = "FF 29", VuhfMode = 1,
            UhfFreq = "251.000", UhfMode = 3, UhfPreset = 0,
        };
        public readonly RadioPanelState Panel = new();
        public readonly FlightDeckState Deck = new();
        public readonly List<(string Control, string Value)> Sent = new();
        public readonly List<(string Control, string Value)> Typed = new();
        public readonly M2000C_RmpRadio Radio;
        public long Now = 10_000;

        public Rig()
        {
            Radio = new M2000C_RmpRadio(
                State, Panel, (c, v) => Sent.Add((c, v)), Typed.AddRange, Deck.SetSignal, () => Now);
            Radio.Refresh();
        }

        public void Press(params RadioPanelKey[] keys)
        {
            foreach (var key in keys) Panel.Press(key);
        }

        public (string, string) Shown => (Panel.Active, Panel.Standby);

        /// <summary>What the keypad sequence really sends, the display flashing something after its first key.</summary>
        public List<(string Control, string Value)> Play(string? afterFirstKey = null)
        {
            var played = new List<(string Control, string Value)>();
            foreach (var (control, value) in Typed)
            {
                if (Radio.NextKey(control, value) is not { } key) continue;
                played.Add(key);
                if (played.Count != 1 || afterFirstKey == null) continue;

                var before = State.VuhfDisplay;
                State.VuhfDisplay = afterFirstKey;
                Radio.Refresh();
                State.VuhfDisplay = before;
                Radio.Refresh();
            }
            return played;
        }
    }

    [Fact]
    public void StartsOnTheVuhfWithItsKeyLit()
    {
        var rig = new Rig();

        Assert.Equal(("129.000", "129.000"), rig.Shown);
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot2));
    }

    [Fact]
    public void TheVhfKeysPickTheRadioAndTheOthersDoNothing()
    {
        var rig = new Rig();

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.Equal(("CH   1", "251.000"), rig.Shown);
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot2));

        rig.Press(RadioPanelKey.ShowComm3, RadioPanelKey.ShowAdf, RadioPanelKey.ShowNav);
        Assert.Equal(("CH   1", "251.000"), rig.Shown);

        rig.Press(RadioPanelKey.ShowComm1);
        Assert.Equal(("129.000", "129.000"), rig.Shown);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void SwapOnAManualFrequencySetsTheRadioDirectly()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.FineUp, RadioPanelKey.Swap);

        Assert.Equal(new[] { ("VUHF_RADIO", "130.025") }, rig.Sent);
        Assert.Empty(rig.Typed);

        rig.State.VuhfFreq = "130.025";
        rig.Radio.Refresh();
        Assert.Equal(("130.025", "129.000"), rig.Shown);
    }

    [Theory]
    [InlineData("FF  0")]   // P 01 to P 09
    [InlineData("FF  1")]   // P 10 to P 19
    [InlineData("*****")]
    [InlineData("")]
    public void SwapOnAChannelClearsTheProbeTypesTheFrequencyThenSetsItExactly(string display)
    {
        var rig = new Rig();
        rig.State.VuhfDisplay = display;
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.FineUp, RadioPanelKey.Swap);

        Assert.Empty(rig.Sent);
        Assert.Equal(KeysFor130025("VHF_MEM_CLR"), rig.Play());
    }

    [Fact]
    public void SwapSwitchesConfOffWhenTheReadKeyShowsAFrequency()
    {
        var rig = new Rig();
        rig.State.VuhfDisplay = "FF  0";
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.FineUp, RadioPanelKey.Swap);

        // The display goes back to the channel as soon as the key is released.
        Assert.Equal(KeysFor130025("VHF_CONF"), rig.Play(afterFirstKey: "00112"));

        // CONF is off now: the next SWAP from a channel must not switch it on again.
        rig.State.VuhfFreq = "130.025";
        rig.Now += 5_000;
        rig.Typed.Clear();
        rig.Press(RadioPanelKey.Swap);
        Assert.Contains(("VHF_MEM_CLR", "1"), rig.Play());
    }

    [Fact]
    public void TheReleaseGoesToTheKeyThatWasPressed()
    {
        var rig = new Rig();
        Assert.Equal(("VHF_MEM_CLR", "1"), rig.Radio.NextKey("CLEAR_OR_LEAVE_CONF", "1"));

        rig.State.VuhfDisplay = "00112";
        rig.Radio.Refresh();
        Assert.Equal(("VHF_MEM_CLR", "0"), rig.Radio.NextKey("CLEAR_OR_LEAVE_CONF", "0"));
    }

    private static (string, string)[] KeysFor130025(string clearOrConf) =>
    [
        ("VHF_1_READ", "1"), ("VHF_1_READ", "0"),
        (clearOrConf, "1"), (clearOrConf, "0"),
        ("VHF_1_READ", "1"), ("VHF_1_READ", "0"),
        ("VHF_3_GR", "1"), ("VHF_3_GR", "0"),
        ("VHF_0", "1"), ("VHF_0", "0"),
        ("VHF_0", "1"), ("VHF_0", "0"),
        ("VHF_2_SQL", "1"), ("VHF_2_SQL", "0"),
        ("VHF_VLD_XFR", "1"), ("VHF_VLD_XFR", "0"),
        ("VUHF_RADIO", "130.025"),
    ];

    [Fact]
    public void SwapWaitsForTheEndOfTheKeypadSequenceHoweverLate()
    {
        var rig = new Rig();
        rig.State.VuhfDisplay = "FF  0";
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        var typed = rig.Typed.Count;

        // The radio already reports the new frequency, but the sequence is not over.
        rig.State.VuhfFreq = "130.000";
        rig.State.VuhfDisplay = "FF 30";
        rig.Now += 60_000;
        rig.Press(RadioPanelKey.Swap);
        Assert.Equal(typed, rig.Typed.Count);
        Assert.Empty(rig.Sent);
        Assert.Equal(("130.000", "129.000"), rig.Shown);

        rig.Play();
        rig.Press(RadioPanelKey.Swap);
        Assert.Equal(new[] { ("VUHF_RADIO", "129.000") }, rig.Sent);
    }

    [Fact]
    public void ASequenceCutShortReleasesTheKeyItHolds()
    {
        var rig = new Rig();
        rig.Radio.ReleaseHeldKey();
        Assert.Empty(rig.Sent);

        rig.Radio.NextKey("CLEAR_OR_LEAVE_CONF", "1");
        rig.Radio.ReleaseHeldKey();
        rig.Radio.ReleaseHeldKey();
        Assert.Equal(new[] { ("VHF_MEM_CLR", "0") }, rig.Sent);
    }

    [Fact]
    public void AFinishedSequenceHoldsNoKey()
    {
        var rig = new Rig();
        rig.State.VuhfDisplay = "FF  0";
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        rig.Play();
        rig.Radio.ReleaseHeldKey();

        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void SwapWithNothingTunedSendsNothing()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.Swap);

        Assert.Empty(rig.Sent);
        Assert.Empty(rig.Typed);
    }

    [Fact]
    public void KnobPushCopiesTheActiveIntoTheStandby()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Sync);

        Assert.Equal(("129.000", "129.000"), rig.Shown);
    }

    [Theory]
    [InlineData("149.975", nameof(RadioPanelKey.FineUp), "225.000")]
    [InlineData("225.000", nameof(RadioPanelKey.FineDown), "149.975")]
    [InlineData("118.000", nameof(RadioPanelKey.FineDown), "118.000")]
    [InlineData("399.975", nameof(RadioPanelKey.CoarseUp), "399.975")]
    public void TuningStaysInTheRadiosBands(string active, string key, string standby)
    {
        var rig = new Rig();
        rig.State.VuhfFreq = active;
        rig.Press(Enum.Parse<RadioPanelKey>(key));

        Assert.Equal((active, standby), rig.Shown);
    }

    [Fact]
    public void GuardShowsItsFrequencyAloneAndKeepsTheStandbyForLater()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.CoarseUp);                   // standby 130.000
        rig.State.VuhfMode = 5;                              // VUHF_RADIO stays on 129.000
        rig.Radio.Refresh();
        Assert.Equal(("243.000", ""), rig.Shown);

        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Sync, RadioPanelKey.Swap);
        Assert.Empty(rig.Sent);
        Assert.Empty(rig.Typed);

        rig.State.VuhfMode = 1;
        rig.Radio.Refresh();
        Assert.Equal(("129.000", "130.000"), rig.Shown);
    }

    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(6)]
    public void TheModesWithoutAFunctionHaveNoStandby(int mode)
    {
        var rig = new Rig();
        rig.State.VuhfMode = mode;
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Swap);

        Assert.Equal(("129.000", ""), rig.Shown);
        Assert.Empty(rig.Sent);
        Assert.Empty(rig.Typed);
    }

    [Fact]
    public void ARadioThatIsOffBlanksThePanelAndIgnoresTheRings()
    {
        var rig = new Rig();
        rig.State.VuhfMode = 0;
        rig.State.UhfMode = 0;
        rig.Radio.Refresh();
        Assert.Equal(("", ""), rig.Shown);
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Swap);

        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.CoarseUp);
        Assert.Equal(("", ""), rig.Shown);
        Assert.Empty(rig.Sent);
        Assert.Empty(rig.Typed);
    }

    [Fact]
    public void TheUhfInF1IsBlankAndItsRingsDoNothing()
    {
        var rig = new Rig();
        rig.State.UhfMode = 5;
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.CoarseUp, RadioPanelKey.FineDown);
        Assert.Equal(("", ""), rig.Shown);
        Assert.Empty(rig.Sent);

        rig.State.UhfMode = 3;
        rig.Radio.Refresh();
        Assert.Equal(("CH   1", "251.000"), rig.Shown);
    }

    [Fact]
    public void BothRingsChangeTheUhfChannel()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.CoarseUp);
        Assert.Equal(new[] { ("UHF_PRESET_KNOB", "1") }, rig.Sent);

        rig.State.UhfPreset = 1;
        rig.State.UhfFreq = "264.000";
        rig.Radio.Refresh();
        Assert.Equal(("CH   2", "264.000"), rig.Shown);

        rig.Press(RadioPanelKey.FineDown, RadioPanelKey.Swap, RadioPanelKey.Sync);
        Assert.Equal(new[] { ("UHF_PRESET_KNOB", "1"), ("UHF_PRESET_KNOB", "0") }, rig.Sent);
    }

    [Fact]
    public void FastDetentsCountFromTheChannelAskedFor()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.FineUp, RadioPanelKey.FineUp, RadioPanelKey.FineUp);

        Assert.Equal(new[] { "1", "2", "3" }, rig.Sent.Select(s => s.Value));
    }

    [Fact]
    public void ALateReportDoesNotShiftTheChannelAfterAQuickTurnBack()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.FineUp, RadioPanelKey.FineDown);
        rig.State.UhfPreset = 1;                             // the first detent, reported late
        rig.Radio.Refresh();
        rig.Press(RadioPanelKey.FineUp);

        Assert.Equal(new[] { "1", "0", "1" }, rig.Sent.Select(s => s.Value));
    }

    [Fact]
    public void AChannelTheCockpitNeverReachedIsForgotten()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.FineUp);
        rig.State.UhfPreset = 9;                             // the pilot turned the knob
        rig.Now += 1_500;
        rig.Press(RadioPanelKey.FineUp);

        Assert.Equal(new[] { "1", "10" }, rig.Sent.Select(s => s.Value));
    }

    [Fact]
    public void TheUhfChannelsGoRound()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.FineDown);
        rig.State.UhfPreset = 19;
        rig.Radio.Refresh();
        Assert.Equal("CH  20", rig.Panel.Active);

        rig.Press(RadioPanelKey.FineUp);
        Assert.Equal(new[] { "19", "0" }, rig.Sent.Select(s => s.Value));
    }
}
