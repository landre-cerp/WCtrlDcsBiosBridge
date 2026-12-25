using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class A10CRmpRadioTests
{
    /// <summary>
    /// The panel wired to a small model of the cockpit: selectors take a position, wheels a step. A wheel
    /// takes 200 ms to turn one step, the last one 500 ms, and drops a step that comes in the meantime.
    /// </summary>
    private sealed class Rig
    {
        public readonly A10C_RadioState State = new()
        {
            ArcPresent = true, ArcMaster = 2, ArcSecondary = 3, ArcFreq = "124.000",
            UhfFunction = 1, UhfFreq = "251.000",
            IlsOn = true,
        };
        public readonly RadioPanelState Panel = new();
        public readonly FlightDeckState Deck = new();
        public readonly List<(string Control, string Value)> Sent = new();
        public readonly A10C_RmpRadio Radio;
        public long Now = 10_000;

        /// <summary>One wheel step in so many is lost.</summary>
        public int LoseOneIn = int.MaxValue;

        private readonly int[] _arc = [1, 2, 4, 0, 0];
        private readonly Dictionary<string, long> _turningUntil = new();
        private int _steps;

        public Rig()
        {
            int[] uhf = [0, 5, 1, 0, 0];
            uhf.CopyTo(State.UhfSelectors, 0);
            SetVhf(State.VhfAm, 9, 4, 0, 0);     // 124.000
            SetVhf(State.VhfFm, 0, 4, 0, 0);     // 34.000
            Radio = new A10C_RmpRadio(State, Panel, (c, v) => Sent.Add((c, v)), Sent.AddRange, Deck.SetSignal, () => Now);
            Radio.Refresh();
        }

        public (string, string) Shown => (Panel.Active, Panel.Standby);

        public void Press(params RadioPanelKey[] keys)
        {
            foreach (var key in keys) Panel.Press(key);
        }

        /// <summary>The cockpit takes the commands as they are sent, and reports back.</summary>
        public void Answer(int ms = 5_000)
        {
            for (var end = Now + ms; Now < end; Now += 50)
            {
                Radio.Tick();
                foreach (var (control, value) in Sent) Apply(control, value);
                Sent.Clear();
                Radio.Refresh();
            }
        }

        private static void SetVhf(A10C_VhfState vhf, params int[] wheels)
        {
            (vhf.Mode, vhf.Dial) = (1, 2);
            wheels.CopyTo(vhf.Wheels, 0);
        }

        private void Apply(string control, string value)
        {
            string[] arc = ["ARC210_100MHZ_SEL", "ARC210_10MHZ_SEL", "ARC210_1MHZ_SEL", "ARC210_100KHZ_SEL", "ARC210_25KHZ_SEL"];

            if (Array.IndexOf(arc, control) is >= 0 and var a)
            {
                _arc[a] = int.Parse(value);
                State.ArcFreq = $"{_arc[0]}{_arc[1]}{_arc[2]}.{_arc[3]}{_arc[4] * 25:00}";
            }
            else if (Array.IndexOf(A10C_RmpRadio.UhfSelectors, control) is >= 0 and var u) State.UhfSelectors[u] = int.Parse(value);
            else if (control == "ILS_MHZ") State.IlsMhz = int.Parse(value);
            else if (control == "ILS_KHZ") State.IlsKhz = int.Parse(value);
            else if (control.StartsWith("VHF") && control.Contains("_FREQ"))
            {
                var vhf = control.StartsWith("VHFAM") ? State.VhfAm : State.VhfFm;
                var wheel = control[^1] - '1';
                if (_turningUntil.TryGetValue(control, out var until) && Now < until) return;
                if (++_steps % LoseOneIn == 0) return;
                _turningUntil[control] = Now + (wheel == 3 ? 500 : 200);
                int[] count = [13, 10, 10, 4];
                vhf.Wheels[wheel] = (vhf.Wheels[wheel] + (value == "INC" ? 1 : -1) + count[wheel]) % count[wheel];
            }
        }
    }

    [Fact]
    public void TheKeysPickTheRadioAndLight()
    {
        var rig = new Rig();
        Assert.Equal(("124.000", "124.000"), rig.Shown);
        Assert.True(rig.Deck.RadioSlot1);

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.Equal(("251.000", "251.000"), rig.Shown);
        Assert.True(rig.Deck.RadioSlot2);

        rig.Press(RadioPanelKey.ShowComm3);
        Assert.Equal(("34.000", "34.000"), rig.Shown);
        Assert.True(rig.Deck.RadioSlot3);

        rig.Press(RadioPanelKey.ShowIls);
        Assert.Equal(("108.10", "108.10"), rig.Shown);
        Assert.True(rig.Deck.RadioIls);
        Assert.False(rig.Deck.RadioSlot3);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void WithoutTheArc210Vhf1IsTheVhfAm()
    {
        var rig = new Rig();
        rig.Radio.Update(() => (rig.State.ArcPresent, rig.State.ArcFreq) = (false, ""));

        Assert.Equal(("124.000", "124.000"), rig.Shown);
    }

    [Theory]
    [InlineData((int)RadioPanelKey.ShowComm1, true, "125.025", "124.000")]
    [InlineData((int)RadioPanelKey.ShowComm1, false, "125.025", "124.000")]
    [InlineData((int)RadioPanelKey.ShowComm2, true, "252.025", "251.000")]
    [InlineData((int)RadioPanelKey.ShowComm3, true, "35.025", "34.000")]
    [InlineData((int)RadioPanelKey.ShowIls, true, "109.15", "108.10")]
    public void SwapExchangesTheFrequencies(int radio, bool arc, string active, string standby)
    {
        var rig = new Rig();
        rig.State.ArcPresent = arc;
        rig.Press((RadioPanelKey)radio, RadioPanelKey.CoarseUp, RadioPanelKey.FineUp);
        Assert.Empty(rig.Sent);

        rig.Press(RadioPanelKey.Swap);
        rig.Answer();
        Assert.Equal((active, standby), rig.Shown);

        rig.Press(RadioPanelKey.Swap);
        rig.Answer();
        Assert.Equal((standby, active), rig.Shown);
    }

    [Fact]
    public void EveryIlsChannelCanBeSet()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);

        for (var i = 1; i < 40; i++)
        {
            rig.Press(RadioPanelKey.Sync, RadioPanelKey.FineUp);
            var wanted = rig.Panel.Standby;
            rig.Press(RadioPanelKey.Swap);
            rig.Answer();
            Assert.Equal(wanted, rig.Panel.Active);
        }

        Assert.Equal("111.95", rig.Panel.Active);
    }

    [Theory]
    [InlineData(int.MaxValue, 1_000)]
    [InlineData(4, 3_000)]
    public void TheWheelsArriveTheShorterWayRoundEvenWhenStepsAreLost(int loseOneIn, int ms)
    {
        var rig = new Rig { LoseOneIn = loseOneIn };
        rig.Radio.Update(() => new[] { 0, 0, 0, 0 }.CopyTo(rig.State.VhfFm.Wheels, 0));   // 30.000
        rig.Press(RadioPanelKey.ShowComm3);
        for (var i = 0; i < 40; i++) rig.Press(RadioPanelKey.CoarseUp);
        rig.Press(RadioPanelKey.FineDown);

        rig.Press(RadioPanelKey.Swap);
        rig.Answer(ms);
        Assert.Equal(("69.975", "30.000"), rig.Shown);

        rig.Press(RadioPanelKey.Swap);
        rig.Answer(ms);
        Assert.Equal(("30.000", "69.975"), rig.Shown);
    }

    [Fact]
    public void TheWheelsStopWhenTheRadioLeavesManualOrThePanelStops()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm3, RadioPanelKey.CoarseUp, RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        rig.Sent.Clear();
        rig.Radio.Update(() => rig.State.VhfFm.Dial = 3);
        rig.Now += 1_000;
        rig.Radio.Tick();
        Assert.Empty(rig.Sent);

        rig.Radio.Update(() => rig.State.VhfFm.Dial = 2);
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        rig.Sent.Clear();
        rig.Radio.Stop();
        rig.Now += 1_000;
        rig.Radio.Tick();
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void SwapWaitsForTheLastOneToShowOrToTimeOut()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm3, RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        rig.Sent.Clear();

        rig.Press(RadioPanelKey.Swap);
        Assert.Empty(rig.Sent);

        rig.Now += 9_000;
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        Assert.NotEmpty(rig.Sent);
    }

    [Fact]
    public void OnPresetTheUhfRingsStopAtTheFirstAndLastChannel()
    {
        var rig = new Rig();
        rig.Radio.Update(() => rig.State.UhfMode = 1);
        rig.Press(RadioPanelKey.ShowComm2);
        Assert.Equal(("CH   1", "251.000"), rig.Shown);

        rig.Press(RadioPanelKey.FineDown);
        Assert.Empty(rig.Sent);

        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.CoarseUp, RadioPanelKey.FineDown, RadioPanelKey.CoarseDown, RadioPanelKey.FineDown);
        Assert.Equal(new[] { "1", "2", "1", "0" }, rig.Sent.Select(s => s.Value));

        rig.Now += 5_000;
        rig.Sent.Clear();
        rig.Radio.Update(() => rig.State.UhfPreset = 18);
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.FineUp);
        Assert.Equal(("UHF_PRESET_SEL", "19"), Assert.Single(rig.Sent));
        Assert.All(rig.Sent, s => Assert.Equal("UHF_PRESET_SEL", s.Control));
    }

    [Fact]
    public void OnceTheUhfChannelArrivesTheRingsFollowTheCockpitAgain()
    {
        var rig = new Rig();
        rig.Radio.Update(() => rig.State.UhfMode = 1);
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.FineUp, RadioPanelKey.FineUp);

        // The first channel asked for passes by: the rings still count from the last one.
        rig.Radio.Update(() => rig.State.UhfPreset = 1);
        rig.Press(RadioPanelKey.FineUp);
        rig.Radio.Update(() => rig.State.UhfPreset = 2);
        rig.Radio.Update(() => rig.State.UhfPreset = 3);

        // The pilot turns the selector.
        rig.Radio.Update(() => rig.State.UhfPreset = 9);
        rig.Press(RadioPanelKey.FineUp);

        Assert.Equal(new[] { "1", "2", "3", "10" }, rig.Sent.Select(s => s.Value));
    }

    [Fact]
    public void OnPresetTheOtherRadiosStepTheirChannelKnob()
    {
        var rig = new Rig();
        rig.Radio.Update(() =>
        {
            (rig.State.ArcSecondary, rig.State.ArcChannel) = (2, "7");
            (rig.State.VhfFm.Dial, rig.State.VhfFm.Preset) = (3, 4);
        });
        Assert.Equal(("CH   7", "124.000"), rig.Shown);
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.Swap);

        rig.Press(RadioPanelKey.ShowComm3);
        Assert.Equal(("CH   5", ""), rig.Shown);
        rig.Press(RadioPanelKey.FineDown);

        Assert.Equal([("ARC210_CHN_KNB", "+6554"), ("VHFFM_PRESET", "DEC")], rig.Sent);
    }

    [Fact]
    public void OnGuardTheFrequencyIsShownAndNothingIsSent()
    {
        var rig = new Rig();
        rig.Radio.Update(() =>
        {
            rig.State.UhfMode = 2;
            rig.State.VhfFm.Dial = 0;
        });

        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        Assert.Equal(("243.000", ""), rig.Shown);

        rig.Press(RadioPanelKey.ShowComm3, RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
        Assert.Equal(("40.500", ""), rig.Shown);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void ARadioThatIsOffBlanksThePanelAndTakesNoKey()
    {
        var rig = new Rig();
        rig.Radio.Update(() =>
        {
            rig.State.ArcMaster = 0;
            rig.State.UhfFunction = 0;
            rig.State.VhfFm.Mode = 0;
            rig.State.IlsOn = false;
        });

        RadioPanelKey[] radios = [RadioPanelKey.ShowComm1, RadioPanelKey.ShowComm2, RadioPanelKey.ShowComm3, RadioPanelKey.ShowIls];
        foreach (var radio in radios)
        {
            rig.Press(radio, RadioPanelKey.CoarseUp, RadioPanelKey.Swap);
            Assert.Equal(("", ""), rig.Shown);
        }
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void TheAmKeyFollowsAndPressesTheArc210Button()
    {
        var rig = new Rig();
        rig.Radio.Update(() => rig.State.ArcModulation = "AM");
        Assert.True(rig.Deck.RadioAm);

        rig.Press(RadioPanelKey.ToggleAm);
        Assert.Equal(new[] { ("ARC210_AMP_FREQ_MODUL", "1"), ("ARC210_AMP_FREQ_MODUL", "0") }, rig.Sent);

        rig.Radio.Update(() => rig.State.ArcModulation = "FM");
        Assert.False(rig.Deck.RadioAm);
    }

    [Fact]
    public void TheAmKeyDoesNothingOnTheOtherRadiosOrWhenTheArc210IsOff()
    {
        var rig = new Rig();
        rig.Radio.Update(() => rig.State.ArcModulation = "AM");

        foreach (var radio in new[] { RadioPanelKey.ShowComm2, RadioPanelKey.ShowComm3, RadioPanelKey.ShowIls })
        {
            rig.Press(radio, RadioPanelKey.ToggleAm);
            Assert.False(rig.Deck.RadioAm);
        }

        rig.Press(RadioPanelKey.ShowComm1);
        rig.Radio.Update(() => rig.State.ArcMaster = 0);
        rig.Press(RadioPanelKey.ToggleAm);

        Assert.False(rig.Deck.RadioAm);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void TheAdfLedFollowsTheRadioShown()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowComm2);
        Assert.False(rig.Deck.RadioAdf);

        rig.Radio.Update(() => rig.State.UhfFunction = 3);
        Assert.True(rig.Deck.RadioAdf);
        Assert.Equal(("251.000", "251.000"), rig.Shown);

        rig.Press(RadioPanelKey.ShowComm3);
        Assert.False(rig.Deck.RadioAdf);

        rig.Radio.Update(() => rig.State.VhfFm.Mode = 2);
        Assert.True(rig.Deck.RadioAdf);

        rig.Radio.Update(() => rig.State.ArcMaster = 3);
        rig.Press(RadioPanelKey.ShowComm1);
        Assert.False(rig.Deck.RadioAdf);
    }

    [Fact]
    public void TheAdfKeyDoesNothing()
    {
        var rig = new Rig();
        foreach (var radio in new[] { RadioPanelKey.ShowComm1, RadioPanelKey.ShowComm2, RadioPanelKey.ShowComm3, RadioPanelKey.ShowIls })
            rig.Press(radio, RadioPanelKey.ShowAdf);

        Assert.Empty(rig.Sent);
        Assert.Equal(("108.10", "108.10"), rig.Shown);
    }

    [Fact]
    public void TheUhfAPositionIsNotAFrequency()
    {
        var rig = new Rig();
        rig.Radio.Update(() => rig.State.UhfSelectors[0] = 2);
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.CoarseUp, RadioPanelKey.Swap);

        Assert.Equal(("", ""), rig.Shown);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void SelFollowsTheSquelchOfTheRadioShown()
    {
        var rig = new Rig();
        Assert.False(rig.Deck.RadioSquelch);

        rig.Radio.Update(() => rig.State.ArcSquelch = true);
        Assert.True(rig.Deck.RadioSquelch);

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.False(rig.Deck.RadioSquelch);
        rig.Radio.Update(() => rig.State.UhfSquelch = true);
        Assert.True(rig.Deck.RadioSquelch);

        rig.Press(RadioPanelKey.ShowComm3);
        Assert.False(rig.Deck.RadioSquelch);
        rig.Radio.Update(() => rig.State.VhfFm.Squelch = 1);
        Assert.True(rig.Deck.RadioSquelch);

        rig.Press(RadioPanelKey.ShowIls);
        Assert.False(rig.Deck.RadioSquelch);
    }

    [Fact]
    public void SelIsDarkWhileTheRadioIsOff()
    {
        var rig = new Rig();
        rig.Radio.Update(() => rig.State.UhfSquelch = true);
        rig.Press(RadioPanelKey.ShowComm2);
        Assert.True(rig.Deck.RadioSquelch);

        rig.Radio.Update(() => rig.State.UhfFunction = 0);
        Assert.False(rig.Deck.RadioSquelch);
    }

    [Fact]
    public void TheDisplaysFollowTheArc210sBrightnessButtons()
    {
        var rig = new Rig();
        Assert.Equal((byte)255, rig.Panel.Brightness);

        // Reported twice while held: still one press.
        rig.Radio.Update(() => rig.State.PressDimmer(true));
        rig.Radio.Update(() => rig.State.PressDimmer(true));
        rig.Radio.Update(() => rig.State.PressDimmer(false));
        Assert.Equal((byte)238, rig.Panel.Brightness);

        // The same whichever radio is shown.
        rig.Press(RadioPanelKey.ShowComm2);
        Assert.Equal((byte)238, rig.Panel.Brightness);

        for (var i = 0; i < 14; i++)
        {
            rig.Radio.Update(() => rig.State.PressDimmer(true));
            rig.Radio.Update(() => rig.State.PressDimmer(false));
        }
        Assert.Equal((byte)0, rig.Panel.Brightness);

        rig.Radio.Update(() => rig.State.PressBrighter(true));
        Assert.Equal((byte)17, rig.Panel.Brightness);
    }

    [Fact]
    public void WithoutTheArc210ThePanelKeepsItsOwnBrightness()
    {
        var rig = new Rig();
        rig.Radio.Update(() => rig.State.ArcPresent = false);
        Assert.Null(rig.Panel.Brightness);
    }
}
