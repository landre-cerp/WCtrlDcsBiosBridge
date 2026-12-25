using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class F16CRmpRadioTests
{
    /// <summary>
    /// The panel wired to a small model of the cockpit: the DED's main page, its arrow and the ICP
    /// keys used, as seen in the simulator. The DED answers one tick late.
    /// </summary>
    private sealed class Rig
    {
        public readonly F16C_RadioState State = new();
        public readonly RadioPanelState Panel = new();
        public readonly FlightDeckState Deck = new();
        public readonly List<(string Control, string Value)> Sent = new();
        public readonly F16C_RmpRadio Radio;
        public long Now = 10_000;

        // Presets, null on manual. Arrow: 0 steerpoint, 1 VHF, 2 UHF.
        public int? Uhf = 5, Vhf = 7;
        public string UhfFreq = "254.000", VhfFreq = "141.000";
        public int Arrow;
        public string? OtherPage;
        public string Ils = "108.10";
        public bool IcpRefuses, DedLate;
        public int ReturnsMissed;
        public string Course = "";
        public string Scratchpad => _typed;
        public void PilotTypes(string text) => _typed = text;
        private bool _ilsPage, _refused, _onCourse;
        private string? _com;
        private string _typed = "";

        public Rig()
        {
            Radio = new F16C_RmpRadio(State, Panel, Send, Deck.SetSignal, () => Now);
            Report();
        }

        public (string, string) Shown => (Panel.Active, Panel.Standby);

        public void Press(params RadioPanelKey[] keys)
        {
            foreach (var key in keys) Panel.Press(key);
        }

        public void PilotReturns()
        {
            (_ilsPage, _onCourse) = (false, false);
            Report();
        }

        public void Run(int ms)
        {
            for (var end = Now + ms; Now < end;)
            {
                Now += (long)F16C_RmpRadio.TickInterval.TotalMilliseconds;
                Radio.Tick();
                Report();
            }
        }

        public void Report()
        {
            string Mark(int at) => Arrow == at ? "a" : " ";
            string Field(int? preset, string freq) => preset is int p ? $"{p,2}    " : freq[..6];

            State.UhfFreq = UhfFreq;
            State.VhfFreq = VhfFreq;
            if (!DedLate) State.DedLine4 = _ilsPage && OtherPage is null ? $"CHAN  11    FRQ  {Ils} " : "                        ";
            State.DedLine1 = OtherPage ?? (_ilsPage ? " TCN REC     ILS  ON    " : _com == "ICP_COM1_BTN" ? "     UHF     BOTH       "
                : _com != null ? "        VHF  ON         "
                : $" UHF {Mark(2)}{Field(Uhf, UhfFreq)}  STPT {Mark(0)}  1 ");
            State.DedLine3 = OtherPage ?? (_ilsPage ? (_onCourse ? "               CMD STRG " : $"       *{_typed,6}*CMD STRG ") : _com != null ? "             *     5*   "
                : $" VHF {Mark(1)}{Field(Vhf, VhfFreq)}     3:00:27 ");
            Radio.Refresh();
        }

        private void Send(string control, string value)
        {
            Sent.Add((control, value));

            if (control == "UHF_RADIO") (Uhf, UhfFreq) = (null, value);
            else if (control == "VHF_RADIO") (Vhf, VhfFreq) = (null, value);
            else if (control == "ICP_DATA_UP_DN_SW" && _ilsPage)
            {
                if (value == "0") _onCourse = !_onCourse;
            }
            else if (control == "ICP_DATA_UP_DN_SW" && value != "1") Arrow += value == "2" ? 1 : -1;
            else if (control == "ICP_DED_SW" && value != "1")
            {
                var step = value == "2" ? 1 : -1;
                if (Arrow == 2 && Uhf is int u) Uhf = (u + 19 + step) % 20 + 1;
                if (Arrow == 1 && Vhf is int v) Vhf = (v + 19 + step) % 20 + 1;
            }
            else if (value == "1" && control is "ICP_COM1_BTN" or "ICP_COM2_BTN") (_com, _typed) = (control, "");
            else if (control == "ICP_DATA_RTN_SEQ_SW" && value == "0")
            {
                if (ReturnsMissed-- > 0) return;
                if (_refused) _refused = false;
                else (_ilsPage, _onCourse) = (false, false);
            }
            else if (value == "1" && control == "ICP_BTN_1" && !_ilsPage && _com is null) (_ilsPage, _typed) = (true, "");
            else if (value == "1" && control == "ICP_ENTR_BTN" && _ilsPage)
            {
                if (IcpRefuses) _refused = true;
                else (Ils, _typed, _onCourse) = ($"{_typed[..3]}.{_typed[3..]}", "", true);
            }
            else if (value == "1" && _ilsPage && _onCourse && control.StartsWith("ICP_BTN_")) Course += control[^1];
            else if (value == "1" && control == "ICP_ENTR_BTN")
            {
                if (_com == "ICP_COM1_BTN") Uhf = int.Parse(_typed);
                else Vhf = int.Parse(_typed);
                _com = null;
            }
            else if (value == "1" && control.StartsWith("ICP_BTN_")) _typed += control[^1];
        }
    }

    private static RadioPanelKey Key(string name) => Enum.Parse<RadioPanelKey>(name);

    [Fact]
    public void APresetShowsItsChannelAndFrequencyAndTheKeysPickTheRadio()
    {
        var rig = new Rig();
        Assert.Equal(("CH   5", "254.000"), rig.Shown);
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot2));

        rig.Press(RadioPanelKey.ShowComm2);
        Assert.Equal(("CH   7", "141.000"), rig.Shown);
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot2));

        rig.Press(RadioPanelKey.ShowComm3, RadioPanelKey.ShowAdf, RadioPanelKey.ShowNav, RadioPanelKey.Swap);
        rig.Run(3_000);
        Assert.Equal(("CH   7", "141.000"), rig.Shown);
        Assert.Empty(rig.Sent);
    }

    [Theory]
    [InlineData(nameof(RadioPanelKey.ShowComm1))]
    [InlineData(nameof(RadioPanelKey.ShowComm2))]
    public void TheRingsChangeTheChannelThenTheArrowGoesBack(string radio)
    {
        var rig = new Rig { Uhf = 5, Vhf = 5 };
        rig.Report();
        rig.Press(Key(radio), RadioPanelKey.CoarseUp, RadioPanelKey.FineUp, RadioPanelKey.FineUp);

        rig.Run(1_300);
        Assert.Equal("CH   8", rig.Panel.Active);
        Assert.NotEqual(0, rig.Arrow);

        rig.Run(1_500);
        Assert.Equal(0, rig.Arrow);
        Assert.Equal((5, 8), radio == nameof(RadioPanelKey.ShowComm1) ? (rig.Vhf, rig.Uhf) : (rig.Uhf, rig.Vhf));

        // Every key pressed was released, and nothing more goes out.
        Assert.Equal("1", rig.Sent[^1].Value);
        var count = rig.Sent.Count;
        rig.Run(5_000);
        Assert.Equal(count, rig.Sent.Count);
    }

    [Theory]
    [InlineData(20, nameof(RadioPanelKey.FineUp), 1)]
    [InlineData(1, nameof(RadioPanelKey.FineDown), 20)]
    public void TheChannelsGoRound(int from, string ring, int to)
    {
        var rig = new Rig { Uhf = from };
        rig.Report();
        rig.Press(Key(ring));
        rig.Run(3_000);

        Assert.Equal(to, rig.Uhf);
        Assert.Single(rig.Sent, s => s.Control == "ICP_DED_SW" && s.Value != "1");
    }

    [Fact]
    public void AQuickTurnBackEndsWhereItStarted()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.FineUp);
        rig.Run(500);
        rig.Press(RadioPanelKey.FineDown, RadioPanelKey.FineDown);
        rig.Run(4_000);

        Assert.Equal(5, rig.Uhf);
        Assert.Equal(0, rig.Arrow);
    }

    [Fact]
    public void AnArrowThePilotMovedMeanwhileStaysThere()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.FineUp);
        rig.Run(900);
        Assert.Equal((6, 2), (rig.Uhf, rig.Arrow));

        rig.Arrow = 1;
        rig.Run(4_000);
        Assert.Equal(1, rig.Arrow);
    }

    [Fact]
    public void AnotherDedPageKeepsTheChannelShownAndStopsTheRings()
    {
        var rig = new Rig { OtherPage = "        LIST         a  " };
        rig.Report();
        rig.Press(RadioPanelKey.FineUp);
        rig.Run(2_000);

        Assert.Equal(("CH   5", "254.000"), rig.Shown);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void TheArrowGoesBackOnceTheMainPageIsUpAgain()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.FineUp);
        rig.Run(900);
        rig.OtherPage = "        LIST         a  ";
        rig.Report();
        rig.Run(3_000);
        Assert.Equal(2, rig.Arrow);

        rig.OtherPage = null;
        rig.Report();
        rig.Run(1_000);
        Assert.Equal(0, rig.Arrow);
    }

    [Fact]
    public void ThePushGoesToManualOnTheSameFrequencyThenBackToTheChannel()
    {
        var rig = new Rig { Uhf = 12 };
        rig.Report();

        rig.Press(RadioPanelKey.Sync);
        rig.Report();
        Assert.Equal(new[] { ("UHF_RADIO", "254.000") }, rig.Sent);
        Assert.Equal(("254.000", "254.000"), rig.Shown);

        rig.Sent.Clear();
        rig.Press(RadioPanelKey.Sync, RadioPanelKey.Sync);
        rig.Run(1_000);
        Assert.Equal(12, rig.Uhf);
        Assert.Equal("CH  12", rig.Panel.Active);
        Assert.Equal(
            new[] { "ICP_COM1_BTN", "ICP_BTN_1", "ICP_BTN_2", "ICP_ENTR_BTN" },
            rig.Sent.Where(s => s.Value == "1").Select(s => s.Control));
        Assert.Equal(4, rig.Sent.Count(s => s.Value == "0"));
    }

    [Fact]
    public void OnManualTheRingsTuneTheStandbyAndSwapExchangesIt()
    {
        var rig = new Rig { Vhf = null, VhfFreq = "123.350" };
        rig.Report();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.CoarseUp, RadioPanelKey.FineDown);
        Assert.Equal(("123.350", "124.325"), rig.Shown);
        Assert.Empty(rig.Sent);

        rig.Press(RadioPanelKey.Swap);
        rig.Report();
        Assert.Equal(new[] { ("VHF_RADIO", "124.325") }, rig.Sent);
        Assert.Equal(("124.325", "123.350"), rig.Shown);
    }

    [Theory]
    [InlineData("87.975", nameof(RadioPanelKey.FineUp), "108.000")]
    [InlineData("108.000", nameof(RadioPanelKey.FineDown), "87.975")]
    [InlineData("151.975", nameof(RadioPanelKey.CoarseUp), "151.975")]
    public void TheVhfStandbyStaysInWhatTheIcpAccepts(string freq, string ring, string standby)
    {
        var rig = new Rig();
        rig.State.VhfFreq = freq;
        rig.State.DedLine3 = $" VHF  {freq.PadLeft(7)[..6]}     3:00:27 ";
        rig.Press(RadioPanelKey.ShowComm2, Key(ring));

        Assert.Equal(standby, rig.Panel.Standby);
    }

    [Fact]
    public void ARadioThatIsOffIsBlankAndIgnoresTheKeys()
    {
        var rig = new Rig();
        rig.State.UhfOn = false;
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.Sync, RadioPanelKey.Swap);
        rig.Run(2_000);

        Assert.Equal(("", ""), rig.Shown);
        Assert.Empty(rig.Sent);
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));
    }

    [Fact]
    public void AnythingElseInTheChannelFieldShowsTheFrequencyOnly()
    {
        var rig = new Rig();
        rig.State.UhfFreq = "243.000";
        rig.State.DedLine1 = " UHF  GRD     STPT a  1 ";
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.Sync, RadioPanelKey.Swap);

        Assert.Equal(("243.000", ""), rig.Shown);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void ALateFirstTickDropsTheStepsAndLeavesTheArrow()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.FineUp);
        rig.Now += 4_000;
        rig.Run(3_000);

        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void LeavingTheComPageCancelsTheChannelBeingTyped()
    {
        var rig = new Rig { Uhf = null };
        rig.Report();
        rig.Press(RadioPanelKey.Sync);
        rig.Run(70);
        rig.OtherPage = "        LIST         a  ";
        rig.Report();
        rig.Run(2_000);

        Assert.Equal(new[] { ("ICP_COM1_BTN", "1"), ("ICP_COM1_BTN", "0") }, rig.Sent);
    }

    [Fact]
    public void TheChannelIsTypedOnTheVhfPageToo()
    {
        var rig = new Rig { Vhf = null, VhfFreq = "123.350" };
        rig.Report();
        rig.Press(RadioPanelKey.ShowComm2, RadioPanelKey.Sync);
        rig.Run(1_500);

        Assert.Equal(7, rig.Vhf);
    }

    [Fact]
    public void ARingTurnedBeforeTheDedAnswersThePushTunesTheStandby()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.Sync, RadioPanelKey.FineUp);
        rig.Report();
        rig.Run(2_000);

        Assert.Equal(("254.000", "254.025"), rig.Shown);
        Assert.Equal(new[] { ("UHF_RADIO", "254.000") }, rig.Sent);
    }

    [Fact]
    public void AFrequencyDcsDidNotTakeLeavesTheChannelShown()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.Sync);
        rig.Uhf = 5;
        rig.Now += 1_500;
        rig.Report();

        Assert.Equal(("CH   5", "254.000"), rig.Shown);
    }

    [Fact]
    public void TheIlsPageStaysUpUntilTheRadiosAreShownAgain()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);
        Assert.Equal(("", ""), rig.Shown);
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioIls));
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));

        rig.Run(5_000);
        Assert.Equal(("108.10", "108.10"), rig.Shown);
        Assert.StartsWith(" TCN", rig.State.DedLine1);
        Assert.Equal(new[] { ("ICP_BTN_1", "1"), ("ICP_BTN_1", "0") }, rig.Sent);

        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        Assert.Equal(2, rig.Sent.Count);

        rig.Press(RadioPanelKey.ShowComm1);
        Assert.Equal(("CH   5", "254.000"), rig.Shown);
        Assert.False(rig.Deck.GetSignal(FlightDeckSignal.RadioIls));
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioSlot1));

        rig.Run(1_000);
        Assert.StartsWith(" UHF", rig.State.DedLine1);
        Assert.Equal(new[] { ("ICP_DATA_RTN_SEQ_SW", "0"), ("ICP_DATA_RTN_SEQ_SW", "1") }, rig.Sent.Skip(2));
    }

    [Theory]
    [InlineData(0)]
    [InlineData(70)]
    [InlineData(140)]
    public void GoingBackToTheRadiosAtOnceLeavesTheMainPageUp(int ms)
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(ms);
        rig.Press(RadioPanelKey.ShowComm2);
        rig.Run(2_000);

        Assert.StartsWith(" UHF", rig.State.DedLine1);
        Assert.Equal(("CH   7", "141.000"), rig.Shown);
    }

    [Theory]
    [InlineData("108.10", nameof(RadioPanelKey.FineUp), "108.15")]
    [InlineData("108.15", nameof(RadioPanelKey.FineUp), "108.30")]
    [InlineData("108.30", nameof(RadioPanelKey.FineDown), "108.15")]
    [InlineData("109.95", nameof(RadioPanelKey.FineUp), "110.10")]
    [InlineData("109.35", nameof(RadioPanelKey.CoarseUp), "110.35")]
    [InlineData("108.10", nameof(RadioPanelKey.CoarseDown), "108.10")]
    [InlineData("111.95", nameof(RadioPanelKey.FineUp), "111.95")]
    public void TheRingsGoThroughTheIlsChannels(string active, string ring, string standby)
    {
        var rig = new Rig { Ils = active };
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.Press(Key(ring));

        Assert.Equal((active, standby), rig.Shown);
    }

    [Fact]
    public void SwapTypesTheIlsStandbyAndExchangesItEachTime()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.Press(RadioPanelKey.CoarseUp, RadioPanelKey.FineUp, RadioPanelKey.Swap, RadioPanelKey.FineUp);
        Assert.Equal(("108.10", "109.15"), rig.Shown);

        rig.Run(2_000);
        Assert.Equal("109.15", rig.Ils);
        Assert.Equal(("109.15", "108.10"), rig.Shown);

        // The cursor is now on the course: it goes back to the scratchpad first.
        rig.Press(RadioPanelKey.Swap);
        rig.Run(2_000);
        Assert.Equal("108.10", rig.Ils);
        Assert.Equal(("108.10", "109.15"), rig.Shown);
        Assert.Equal("", rig.Course);
        Assert.StartsWith(" TCN", rig.State.DedLine1);
    }

    [Fact]
    public void AfterThePilotLeftTheIlsPageItStaysClosedUntilSwap()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.PilotReturns();
        rig.Run(2_000);
        rig.Press(RadioPanelKey.FineUp);
        Assert.StartsWith(" UHF", rig.State.DedLine1);
        Assert.Equal(("108.10", "108.15"), rig.Shown);

        rig.Press(RadioPanelKey.Swap);
        rig.Run(2_000);
        Assert.Equal(("108.15", "108.10"), rig.Shown);
        Assert.StartsWith(" TCN", rig.State.DedLine1);
    }

    [Fact]
    public void AnEntryThePilotHasBegunIsLeftAlone()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.PilotTypes("11");
        rig.Report();
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.Swap);
        rig.Run(2_000);

        Assert.Equal("11", rig.Scratchpad);
        Assert.Equal(("108.10", "108.15"), rig.Shown);
    }

    [Fact]
    public void AnIlsFrequencyTheIcpRefusesChangesNothingAndThePageStillCloses()
    {
        var rig = new Rig { IcpRefuses = true };
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.Swap);
        rig.Run(3_000);
        Assert.Equal(("108.10", "108.15"), rig.Shown);

        rig.Press(RadioPanelKey.ShowComm1);
        rig.Run(3_000);
        Assert.StartsWith(" UHF", rig.State.DedLine1);
    }

    [Fact]
    public void LeavingBeforeTheDedConfirmsASwapStillExchangesTheStandby()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.DedLate = true;
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.Swap);
        while (!rig.Sent.Contains(("ICP_ENTR_BTN", "1"))) rig.Run(70);
        rig.Press(RadioPanelKey.ShowComm1);
        rig.Run(210);
        rig.DedLate = false;
        rig.Run(2_000);
        Assert.StartsWith(" UHF", rig.State.DedLine1);

        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        Assert.Equal(("108.15", "108.10"), rig.Shown);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(70)]
    [InlineData(140)]
    [InlineData(280)]
    public void ComingStraightBackToTheIlsKeepsItsPageUp(int ms)
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.Press(RadioPanelKey.ShowComm1);
        rig.Run(ms);
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(4_000);

        Assert.StartsWith(" TCN", rig.State.DedLine1);
        Assert.Equal(ms == 0 ? 2 : 6, rig.Sent.Count);
    }

    [Fact]
    public void AReturnTheIcpMissedIsSentAgain()
    {
        var rig = new Rig { ReturnsMissed = 1 };
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.Press(RadioPanelKey.ShowComm1);
        rig.Run(2_500);

        Assert.StartsWith(" UHF", rig.State.DedLine1);
        Assert.Equal(2, rig.Sent.Count(s => s == ("ICP_DATA_RTN_SEQ_SW", "0")));
    }

    [Fact]
    public void TheIlsFrequencyIsReadWithTheCursorOnIt()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.State.DedLine4 = "CHAN  11    FRQ *111.30*";
        rig.Radio.Refresh();

        Assert.Equal("111.30", rig.Panel.Active);
    }

    [Fact]
    public void AnotherPageOpenedMeanwhileStopsTheIlsTyping()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.ShowIls);
        rig.Run(1_000);
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.Swap);
        rig.Run(420);
        rig.OtherPage = "        LIST         a  ";
        rig.Report();
        rig.Radio.Tick();
        var count = rig.Sent.Count;
        rig.Run(5_000);

        Assert.InRange(rig.Sent.Count - count, 0, 1);
        Assert.Equal(("108.10", "108.15"), rig.Shown);
    }

    [Fact]
    public void OnAnotherPageTheIlsKeyOpensNothing()
    {
        var rig = new Rig { OtherPage = "        LIST         a  " };
        rig.Report();
        rig.Press(RadioPanelKey.ShowIls, RadioPanelKey.FineUp, RadioPanelKey.Swap);
        rig.Run(4_000);

        Assert.Equal(("", ""), rig.Shown);
        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void AnIlsThatIsOffIsBlankAndIgnoresTheKeys()
    {
        var rig = new Rig();
        rig.State.IlsOn = false;
        rig.Press(RadioPanelKey.ShowIls, RadioPanelKey.FineUp, RadioPanelKey.Swap);
        rig.Run(2_000);

        Assert.Equal(("", ""), rig.Shown);
        Assert.Empty(rig.Sent);
        Assert.True(rig.Deck.GetSignal(FlightDeckSignal.RadioIls));
    }

    [Fact]
    public void TheIlsPageWaitsForTheChannelBeingTurned()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.FineUp, RadioPanelKey.FineUp, RadioPanelKey.ShowIls);
        rig.Run(5_000);

        Assert.Equal(7, rig.Uhf);
        Assert.Equal(("108.10", "108.10"), rig.Shown);

        rig.Press(RadioPanelKey.ShowComm1);
        rig.Run(2_000);
        Assert.Equal(0, rig.Arrow);
    }

    [Fact]
    public void AStoppedRadioIgnoresTheKeys()
    {
        var rig = new Rig { Uhf = null };
        rig.Report();
        rig.Press(RadioPanelKey.FineUp);
        rig.Radio.Stop();
        rig.Press(RadioPanelKey.Swap);

        Assert.Empty(rig.Sent);
    }

    [Fact]
    public void StoppingReleasesTheKeyHeldAndSendsNothingMore()
    {
        var rig = new Rig();
        rig.Press(RadioPanelKey.FineUp);
        rig.Radio.Tick();
        rig.Radio.Stop();
        rig.Run(2_000);

        Assert.Equal(new[] { ("ICP_DATA_UP_DN_SW", "2"), ("ICP_DATA_UP_DN_SW", "1") }, rig.Sent);
    }
}
