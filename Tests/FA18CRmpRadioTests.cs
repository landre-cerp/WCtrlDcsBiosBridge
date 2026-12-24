using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class FA18CRmpRadioTests
{
    private const string Knob1 = "UFC_COMM1_CHANNEL_SELECT";
    private const string Knob2 = "UFC_COMM2_CHANNEL_SELECT";

    private const int Off = 0;
    private const int Guard = 21;
    private const int Manual = 22;
    private const int Cue = 23;
    private const int Maritime = 24;

    private sealed class Rig
    {
        public readonly FA18C_RadioState Comm1 = new() { Freq = "305.000", Channel = 5 };
        public readonly FA18C_RadioState Comm2 = new() { Freq = "264.000", Channel = 2 };
        public readonly RadioPanelState Panel = new();
        public readonly FlightDeckState Deck = new();
        public readonly List<(string Control, string Value)> Sent = new();
        public readonly FA18C_RmpRadio Radio;
        public long Now = 10_000;
        private readonly List<(long Due, Action Run)> _timers = new();

        public Rig(int channel = 5)
        {
            Comm1.Channel = channel;
            Radio = new FA18C_RmpRadio(Comm1, Comm2, Panel, (c, v) => Sent.Add((c, v)), Deck.SetSignal, () => Now,
                (delay, action) => _timers.Add((Now + (long)delay.TotalMilliseconds, action)));
            Radio.Refresh();
        }

        public void Press(params RadioPanelKey[] keys)
        {
            foreach (var key in keys) Panel.Press(key);
        }

        /// <summary>Lets time pass, running what falls due on the way.</summary>
        public void Wait(long ms)
        {
            var end = Now + ms;
            while (_timers.Where(t => t.Due <= end).OrderBy(t => t.Due).FirstOrDefault() is { Run: not null } next)
            {
                _timers.Remove(next);
                Now = next.Due;
                next.Run();
            }
            Now = end;
        }

        /// <summary>Lets the knob finish turning, then returns every command sent.</summary>
        public List<(string Control, string Value)> AllSent()
        {
            while (_timers.Count > 0) Wait(_timers[0].Due - Now);
            return Sent;
        }

        /// <summary>The cockpit reports a knob position, some time after the last command.</summary>
        public void Report(int channel, long afterMs = 1_500)
        {
            Wait(afterMs);
            Comm1.Channel = channel;
            Radio.Refresh();
        }

        public (string, string) Shown => (Panel.Active, Panel.Standby);
    }

    private static IEnumerable<(string, string)> Steps(string knob, string step, int count) =>
        Enumerable.Repeat((knob, step), count);

    [Fact]
    public void APresetShowsItsChannelAndFrequencyWithTheKeyLit()
    {
        var rig = new Rig();

        Assert.Equal(("CH   5", "305.000"), rig.Shown);
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot2));
    }

    [Fact]
    public void TheVhfKeysPickTheRadioAndTheOthersDoNothing()
    {
        var rig = new Rig();

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.Equal(("CH   2", "264.000"), rig.Shown);
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot2));

        rig.Press(RadioPanelKey.ShowComm3, RadioPanelKey.ShowAdf, RadioPanelKey.ShowNav);
        Assert.Equal(("CH   2", "264.000"), rig.Shown);
        Assert.Empty(rig.AllSent());

        rig.Press(RadioPanelKey.CoarseUp);
        Assert.Equal(new[] { (Knob2, "INC") }, rig.AllSent());
    }

    [Fact]
    public void BothRingsChangeThePresetAndSwapDoesNothing()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.FineDown, RadioPanelKey.Swap);

        Assert.Equal(new[] { (Knob1, "INC"), (Knob1, "DEC") }, rig.AllSent());
    }

    [Theory]
    [InlineData(1, "DEC")]
    [InlineData(20, "INC")]
    public void TheRingsStopAtTheFirstAndLastPreset(int channel, string blocked)
    {
        var rig = new Rig(channel);
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.FineDown, RadioPanelKey.FineDown);

        // On 20 the first step is refused, on 1 the last one.
        Assert.Equal(blocked == "INC" ? "DEC DEC" : "INC DEC", string.Join(" ", rig.AllSent().Select(s => s.Value)));
    }

    [Fact]
    public void FastDetentsCountFromThePresetAskedFor()
    {
        var rig = new Rig(18);
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.FineUp, RadioPanelKey.FineUp, RadioPanelKey.FineUp);

        Assert.Equal(Steps(Knob1, "INC", 2), rig.AllSent());
    }

    [Theory]
    [InlineData(5, "DEC", 7)]
    [InlineData(1, "DEC", 3)]
    [InlineData(15, "INC", 7)]
    [InlineData(20, "INC", 2)]
    public void TheKnobPushTurnsToManualTheShorterWayAndBack(int channel, string step, int count)
    {
        var rig = new Rig(channel);
        rig.Press(RadioPanelKey.Sync);
        Assert.Equal(Steps(Knob1, step, count), rig.AllSent());

        // A channel the knob goes through is not the one to come back to.
        rig.Report(3, afterMs: 100);
        rig.Report(Manual);
        rig.Sent.Clear();
        rig.Press(RadioPanelKey.Sync);
        Assert.Equal(Steps(Knob1, step == "INC" ? "DEC" : "INC", count), rig.AllSent());
    }

    [Fact]
    public void APushRightAfterTheRingsComesBackToTheChannelTheyAskedFor()
    {
        var rig = new Rig(19);
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.Sync);   // 20, then manual
        rig.Report(Manual);
        rig.Sent.Clear();
        rig.Press(RadioPanelKey.Sync);

        Assert.Equal(Steps(Knob1, "DEC", 2), rig.AllSent());
    }

    [Fact]
    public void AChannelPickedInTheCockpitIsTheOneToComeBackTo()
    {
        var rig = new Rig();
        rig.Report(20);
        rig.Report(Manual);
        rig.Press(RadioPanelKey.Sync);

        Assert.Equal(Steps(Knob1, "DEC", 2), rig.AllSent());
    }

    [Fact]
    public void OnManualTheRingsTuneTheStandbyAndSwapExchangesIt()
    {
        var rig = new Rig(Manual);
        Assert.Equal(("305.000", "305.000"), rig.Shown);

        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.FineUp);
        Assert.Equal(("305.000", "306.025"), rig.Shown);
        Assert.Empty(rig.AllSent());

        rig.Press(RadioPanelKey.Swap);
        Assert.Equal(new[] { ("COMM1", "306.025") }, rig.AllSent());

        rig.Comm1.Freq = "306.025";
        rig.Radio.Refresh();
        Assert.Equal(("306.025", "305.000"), rig.Shown);
    }

    [Fact]
    public void EachRadioKeepsItsOwnStandby()
    {
        var rig = new Rig(Manual);
        rig.Comm2.Channel = Manual;
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.ShowComm2);
        Assert.Equal(("264.000", "264.000"), rig.Shown);

        rig.Press(RadioPanelKey.CoarseDown, RadioPanelKey.Swap);
        Assert.Equal(new[] { ("COMM2", "263.000") }, rig.AllSent());

        rig.Press(RadioPanelKey.ShowComm1);
        Assert.Equal(("305.000", "306.000"), rig.Shown);
    }

    [Fact]
    public void TheKnobTakesOneStepAtATime()
    {
        var rig = new Rig();   // 5 to manual: 7 steps
        rig.Press(RadioPanelKey.Sync);
        Assert.Single(rig.Sent);

        rig.Wait(99);
        Assert.Single(rig.Sent);
        rig.Wait(1);
        Assert.Equal(2, rig.Sent.Count);
        rig.Wait(500);
        Assert.Equal(7, rig.Sent.Count);
        rig.Wait(5_000);
        Assert.Equal(7, rig.Sent.Count);
    }

    [Fact]
    public void PushesInAHurryDoNotPileUpSteps()
    {
        var rig = new Rig();
        for (var i = 0; i < 40; i++)
        {
            rig.Press(RadioPanelKey.Sync);
            rig.Wait(25);
        }

        // One second of pushes: ten steps at most, plus the first.
        Assert.InRange(rig.Sent.Count, 1, 11);

        // An even number of pushes ends where it began.
        var sent = rig.AllSent();
        Assert.Equal(sent.Count(s => s.Value == "INC"), sent.Count(s => s.Value == "DEC"));
    }

    [Fact]
    public void ANewRequestWaitsForTheIntervalAfterTheLastStep()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.CoarseUp);
        rig.Wait(50);
        rig.Press(RadioPanelKey.CoarseUp);
        Assert.Single(rig.Sent);
        rig.Wait(50);
        Assert.Equal(2, rig.Sent.Count);
    }

    [Fact]
    public void BothKnobsReachTheirChannelWithoutStepsTogether()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.Sync, RadioPanelKey.ShowComm2, RadioPanelKey.Sync);
        Assert.Single(rig.Sent);

        // COMM 1 from 5, COMM 2 from 2.
        Assert.Equal(Steps(Knob1, "DEC", 7).Concat(Steps(Knob2, "DEC", 4)), rig.AllSent());
    }

    [Fact]
    public void DisposingStopsTheKnob()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.Sync);
        rig.Radio.Dispose();
        rig.Press(RadioPanelKey.Sync);

        Assert.Single(rig.AllSent());
    }

    [Fact]
    public void NothingIsTunedWhileTheKnobIsOnItsWay()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.Sync, RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        Assert.Equal(Steps(Knob1, "DEC", 7), rig.AllSent());

        rig.Report(Manual);
        Assert.Equal(("305.000", "305.000"), rig.Shown);
    }

    [Theory]
    [InlineData("87.975", nameof(RadioPanelKey.FineUp), "108.000")]
    [InlineData("108.000", nameof(RadioPanelKey.FineDown), "87.975")]
    [InlineData("173.975", nameof(RadioPanelKey.CoarseUp), "225.000")]
    [InlineData("30.000", nameof(RadioPanelKey.CoarseDown), "30.000")]
    [InlineData("399.975", nameof(RadioPanelKey.FineUp), "399.975")]
    public void TuningStaysInTheRadiosBands(string active, string key, string standby)
    {
        var rig = new Rig(Manual);
        rig.Comm1.Freq = active;
        rig.Press(Enum.Parse<RadioPanelKey>(key));

        Assert.Equal((active, standby), rig.Shown);
    }

    [Theory]
    [InlineData(Guard)]
    [InlineData(Cue)]
    [InlineData(Maritime)]
    public void TheSpecialChannelsShowTheirFrequencyAlone(int channel)
    {
        var rig = new Rig(channel);
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.FineDown, RadioPanelKey.Swap);

        Assert.Equal(("305.000", ""), rig.Shown);
        Assert.Empty(rig.AllSent());

        rig.Press(RadioPanelKey.Sync);
        Assert.Equal(Steps(Knob1, channel == Guard ? "INC" : "DEC", channel == Maritime ? 2 : 1), rig.AllSent());
    }

    [Fact]
    public void ARadioThatIsOffBlanksThePanelAndIgnoresItsKeys()
    {
        var rig = new Rig(Off);
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Swap, RadioPanelKey.Sync);

        Assert.Equal(("", ""), rig.Shown);
        Assert.Empty(rig.AllSent());
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
    }
}
