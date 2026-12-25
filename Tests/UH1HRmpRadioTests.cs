using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Aircrafts.UH1H;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class UH1HRmpRadioTests
{
    // INT_MODE positions, as DCS-BIOS exports them.
    private const int Pvt = 0, Int = 1, Fm = 2, Uhf = 3, VhfAm = 4, Unused = 5;

    private static (UH1H_State State, RadioPanelState Panel, UH1H_RmpRadio Radio, List<(string Control, string Value)> Sent) Create() =>
        Create(new FlightDeckState());

    private static (UH1H_State State, RadioPanelState Panel, UH1H_RmpRadio Radio, List<(string Control, string Value)> Sent) Create(FlightDeckState deck)
    {
        var sent = new List<(string Control, string Value)>();
        var state = new UH1H_State { IntMode = VhfAm, VhfFreq = "123.450", VhfPwr = true };
        var panel = new RadioPanelState();
        var radio = new UH1H_RmpRadio(state, panel, (control, value) => sent.Add((control, value)), deck.SetSignal);
        radio.Refresh();
        return (state, panel, radio, sent);
    }

    [Theory]
    [InlineData(Pvt, 0)]
    [InlineData(Int, 0)]
    [InlineData(VhfAm, 1)]
    [InlineData(Uhf, 2)]
    [InlineData(Fm, 3)]
    [InlineData(Unused, 0)]
    public void IntModeSelectsTheRadio(int intMode, int expected) =>
        Assert.Equal((UH1HRadio)expected, UH1H_RmpRadio.RadioForIntMode(intMode));

    [Fact]
    public void StandbyStartsAtTheActiveFrequency()
    {
        var (_, panel, _, _) = Create();

        Assert.Equal("123.450", panel.Active);
        Assert.Equal("123.450", panel.Standby);
    }

    [Fact]
    public void RingsTuneTheStandbyAndLeaveTheActiveAndTheSimAlone()
    {
        var (_, panel, _, sent) = Create();

        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.FineUp);

        Assert.Equal("123.450", panel.Active);
        Assert.Equal("124.475", panel.Standby);
        Assert.Empty(sent);
    }

    [Fact]
    public void SwapSetsTheRadioToTheStandbyAndKeepsTheOldActiveAsStandby()
    {
        var (_, panel, _, sent) = Create();
        panel.Press(RadioPanelKey.CoarseUp);                // standby 124.450

        panel.Press(RadioPanelKey.Swap);

        Assert.Equal(("VHF_ARC134", "124.450"), Assert.Single(sent));
        Assert.Equal("123.450", panel.Standby);
    }

    [Fact]
    public void ActiveFollowsTheCockpitOnceTheSimAnswers()
    {
        var (state, panel, radio, _) = Create();
        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.Swap);

        state.VhfFreq = "124.450";                          // what DCS-BIOS reports back
        radio.Refresh();

        Assert.Equal("124.450", panel.Active);
        Assert.Equal("123.450", panel.Standby);
    }

    [Fact]
    public void SwappingBackRestoresTheFirstFrequency()
    {
        var (state, panel, radio, sent) = Create();
        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.Swap);
        state.VhfFreq = "124.450";
        radio.Refresh();

        panel.Press(RadioPanelKey.Swap);

        Assert.Equal(("VHF_ARC134", "123.450"), sent[^1]);
        Assert.Equal("124.450", panel.Standby);
    }

    [Fact]
    public void SwapWithNothingTunedSendsNothing()
    {
        var (_, panel, _, sent) = Create();

        panel.Press(RadioPanelKey.Swap);

        Assert.Empty(sent);
    }

    [Fact]
    public void KnobPushCopiesTheActiveIntoTheStandby()
    {
        var (_, panel, _, sent) = Create();
        panel.Press(RadioPanelKey.CoarseUp);

        panel.Press(RadioPanelKey.Sync);

        Assert.Equal("123.450", panel.Standby);
        Assert.Empty(sent);
    }

    [Fact]
    public void TuningStopsAtTheEdgesOfTheBand()
    {
        var (_, panel, _, _) = Create();

        for (var i = 0; i < 40; i++) panel.Press(RadioPanelKey.CoarseUp);
        Assert.Equal("149.975", panel.Standby);

        for (var i = 0; i < 40; i++) panel.Press(RadioPanelKey.CoarseDown);
        Assert.Equal("116.000", panel.Standby);

        Assert.Equal("123.450", panel.Active);
    }

    [Fact]
    public void EachRadioKeepsItsOwnStandbyAndSwapsOnItsOwnControl()
    {
        var (state, panel, radio, sent) = Create();
        state.UhfFunction = UHFFunctionDial.TR;
        state.UhfMode = UHFModeDial.MANUAL;
        state.UhfFreq = "251.000";

        panel.Press(RadioPanelKey.CoarseUp);                // VHF AM standby: 124.450
        state.IntMode = Uhf;
        radio.Refresh();

        Assert.Equal("251.00", panel.Active);
        Assert.Equal("251.00", panel.Standby);

        panel.Press(RadioPanelKey.FineUp);                  // UHF standby: 251.050
        panel.Press(RadioPanelKey.Swap);
        Assert.Equal(("UHF_50KHZ", "INC"), Assert.Single(sent));

        state.IntMode = VhfAm;
        radio.Refresh();
        Assert.Equal("124.450", panel.Standby);
    }

    [Fact]
    public void UhfSwapTurnsEachKnobByTheDetentsBetweenTheTwoFrequencies()
    {
        var (state, panel, radio, sent) = Create();
        state.IntMode = Uhf;
        state.UhfFunction = UHFFunctionDial.TR;
        state.UhfMode = UHFModeDial.MANUAL;
        state.UhfFreq = "263.90";                           // DCS-BIOS shows two decimals
        radio.Refresh();

        for (var i = 0; i < 12; i++) panel.Press(RadioPanelKey.CoarseDown);  // 251.900
        for (var i = 0; i < 17; i++) panel.Press(RadioPanelKey.FineDown);    // 251.050
        Assert.Equal("251.05", panel.Standby);
        panel.Press(RadioPanelKey.Swap);

        var expected = new List<(string, string)>
        {
            ("UHF_10MHZ", "DEC"),                                   // 26 -> 25
        };
        expected.AddRange(Enumerable.Repeat(("UHF_1MHZ", "DEC"), 2));       // 3 -> 1
        expected.AddRange(Enumerable.Repeat(("UHF_50KHZ", "INC"), 3));      // 900 -> 050, round past 00
        Assert.Equal(expected, sent);
        Assert.Equal("263.90", panel.Standby);
    }

    [Theory]
    [InlineData("399.95", 225_000, "UHF_10MHZ", "INC", 3)]   // 39 -> 20 -> 21 -> 22
    [InlineData("225.00", 399_950, "UHF_50KHZ", "DEC", 1)]   // 00 -> 95 is one detent back
    public void UhfKnobsTakeTheShorterWayRound(string active, int targetKhz, string control, string command, int expected)
    {
        var (state, panel, radio, sent) = Create();
        state.IntMode = Uhf;
        state.UhfFunction = UHFFunctionDial.TR;
        state.UhfMode = UHFModeDial.MANUAL;
        state.UhfFreq = active;
        radio.Refresh();

        var delta = targetKhz - (int)Math.Round(double.Parse(active, System.Globalization.CultureInfo.InvariantCulture) * 1000);
        for (var i = 0; i < Math.Abs(delta) / 1000; i++) panel.Press(delta > 0 ? RadioPanelKey.CoarseUp : RadioPanelKey.CoarseDown);
        for (var i = 0; i < Math.Abs(delta) % 1000 / 50; i++) panel.Press(delta > 0 ? RadioPanelKey.FineUp : RadioPanelKey.FineDown);
        panel.Press(RadioPanelKey.Swap);

        Assert.Equal(expected, sent.Count(s => s == (control, command)));
    }

    [Fact]
    public void FmFrequencyComesFromTheFourDialsAndIsSentWithTwoDecimals()
    {
        var (state, panel, radio, sent) = Create();
        state.IntMode = Fm;
        state.FmMode = VhfFmMode.TR;
        state.FmD1 = 2;   // 5x MHz
        state.FmD2 = 1;
        state.FmD3 = 7;
        state.FmD4 = 1;   // +50 kHz
        radio.Refresh();

        Assert.Equal("51.750", panel.Active);

        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.Swap);

        Assert.Equal(("VHF_ARC131", "52.75"), Assert.Single(sent));
    }

    [Fact]
    public void UhfPresetShowsChannelsAndSwapSetsThePreset()
    {
        var (state, panel, radio, sent) = Create();
        state.IntMode = Uhf;
        state.UhfFunction = UHFFunctionDial.TR;
        state.UhfMode = UHFModeDial.PRESET;
        state.UhfPreset = 7;
        radio.Refresh();

        Assert.Equal("CH   7", panel.Active);
        Assert.Equal("CH   7", panel.Standby);

        panel.Press(RadioPanelKey.Swap);                     // nothing to change
        Assert.Empty(sent);

        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.FineUp);
        panel.Press(RadioPanelKey.FineUp);
        Assert.Equal("CH  10", panel.Standby);

        panel.Press(RadioPanelKey.Swap);
        Assert.Equal(("UHF_PRESET", "9"), Assert.Single(sent)); // the selector position, 0-19
        Assert.Equal("CH   7", panel.Standby);

        state.UhfPreset = 10;                               // DCS reports it back
        radio.Refresh();
        Assert.Equal("CH  10", panel.Active);
        Assert.Equal("CH   7", panel.Standby);
    }

    [Fact]
    public void UhfPresetStandbyStopsAtTheFirstAndLastChannel()
    {
        var (state, panel, radio, _) = Create();
        state.IntMode = Uhf;
        state.UhfFunction = UHFFunctionDial.TR;
        state.UhfMode = UHFModeDial.PRESET;
        state.UhfPreset = 19;
        radio.Refresh();

        for (var i = 0; i < 3; i++) panel.Press(RadioPanelKey.FineUp);
        Assert.Equal("CH  20", panel.Standby);

        for (var i = 0; i < 25; i++) panel.Press(RadioPanelKey.CoarseDown);
        Assert.Equal("CH   1", panel.Standby);

        panel.Press(RadioPanelKey.Sync);
        Assert.Equal("CH  19", panel.Standby);
    }

    [Theory]
    [InlineData(Pvt)]
    [InlineData(Int)]
    [InlineData(Unused)]
    public void PanelIsBlankWhenNoRadioIsSelected(int intMode)
    {
        var (state, panel, radio, _) = Create();
        state.IntMode = intMode;
        radio.Refresh();

        Assert.Equal(string.Empty, panel.Active);
        Assert.Equal(string.Empty, panel.Standby);
    }

    [Fact]
    public void PanelIsBlankWhenTheSelectedRadioIsOff()
    {
        var (state, panel, radio, sent) = Create();
        state.VhfPwr = false;
        radio.Refresh();

        Assert.Equal(string.Empty, panel.Active);
        Assert.Equal(string.Empty, panel.Standby);

        panel.Press(RadioPanelKey.Swap);
        Assert.Empty(sent);
    }

    private static void TuneAdf(UH1H_State state, ADFMode mode)
    {
        state.adfMode = mode;
        state.adfBand = ADFBand.Mid;
        state.adfFreqPos = 12222;                           // 443 kHz on the mid band (beacon checked in the simulator)
    }

    [Fact]
    public void AdfKeyShowsTheFrequencyAndTheModeWithoutAStandby()
    {
        var (state, panel, radio, _) = Create();
        TuneAdf(state, ADFMode.ANT);
        radio.Refresh();

        panel.Press(RadioPanelKey.ShowAdf);

        Assert.Equal("443", panel.Active);
        Assert.Equal("ANT", panel.Standby);
    }

    [Fact]
    public void AdfFollowsTheDialWhileShown()
    {
        var (state, panel, radio, _) = Create();
        TuneAdf(state, ADFMode.ADF);
        panel.Press(RadioPanelKey.ShowAdf);

        state.adfBand = ADFBand.High;
        state.adfFreqPos = 9544;                            // 950 kHz on the high band
        radio.Refresh();

        Assert.Equal("950", panel.Active);
    }

    [Fact]
    public void AdfThatIsOffBlanksThePanel()
    {
        var (state, panel, radio, _) = Create();
        TuneAdf(state, ADFMode.OFF);
        radio.Refresh();

        panel.Press(RadioPanelKey.ShowAdf);

        Assert.Equal(string.Empty, panel.Active);
        Assert.Equal(string.Empty, panel.Standby);
    }

    [Fact]
    public void SwapAndSyncAreInertWhileTheAdfIsShown()
    {
        var (state, panel, radio, sent) = Create();
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowAdf);

        panel.Press(RadioPanelKey.Swap);
        panel.Press(RadioPanelKey.Sync);

        Assert.Empty(sent);
        Assert.Equal("443", panel.Active);

        panel.Press(RadioPanelKey.ShowComm1);                // the VHF AM standby was never touched
        Assert.Equal("123.450", panel.Standby);
    }

    [Fact]
    public void CoarseRingTurnsTheAdfTuningKnob()
    {
        var (state, panel, radio, sent) = Create();
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowAdf);

        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.CoarseDown);

        // A positive ADF_TUNE step lowers the UH-1H's frequency, so raising it sends a negative one.
        Assert.Equal(new[] { ("ADF_TUNE", "-200"), ("ADF_TUNE", "+200") }, sent);
    }

    [Fact]
    public void FineRingStepsTheBandAndStopsAtBothEnds()
    {
        var (state, panel, radio, sent) = Create();
        TuneAdf(state, ADFMode.ADF);                        // mid band, position 1
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowAdf);

        panel.Press(RadioPanelKey.FineUp);                  // -> 2
        panel.Press(RadioPanelKey.FineUp);                  // already last: nothing
        Assert.Equal(("ADF_BAND", "2"), Assert.Single(sent));

        state.adfBand = ADFBand.High;                       // DCS reports it
        radio.Refresh();
        sent.Clear();

        panel.Press(RadioPanelKey.FineDown);                // -> 1
        panel.Press(RadioPanelKey.FineDown);                // -> 0
        panel.Press(RadioPanelKey.FineDown);                // already first: nothing
        Assert.Equal(new[] { ("ADF_BAND", "1"), ("ADF_BAND", "0") }, sent);
    }

    [Fact]
    public void FastDetentsStepFromTheBandAskedForNotTheOneReportedBack()
    {
        var (state, panel, radio, sent) = Create();
        TuneAdf(state, ADFMode.ADF);
        state.adfBand = ADFBand.Low;
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowAdf);

        panel.Press(RadioPanelKey.FineUp);                  // DCS has not answered yet
        panel.Press(RadioPanelKey.FineUp);

        Assert.Equal(new[] { ("ADF_BAND", "1"), ("ADF_BAND", "2") }, sent);
    }

    [Fact]
    public void BandKeysDoNothingOutsideTheAdf()
    {
        var (state, panel, radio, sent) = Create();
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();

        panel.Press(RadioPanelKey.FineUp);                  // tunes the VHF standby instead

        Assert.DoesNotContain(sent, s => s.Item1 == "ADF_BAND");
    }

    [Fact]
    public void CommunicationKeyBringsTheRadioBack()
    {
        var (state, panel, radio, _) = Create();
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowAdf);

        panel.Press(RadioPanelKey.ShowComm1);

        Assert.Equal("123.450", panel.Active);
    }

    [Fact]
    public void TheAdfStaysOnWhileTheSelectorMoves()
    {
        var (state, panel, radio, sent) = Create();
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowAdf);

        state.IntMode = Uhf;
        state.UhfFunction = UHFFunctionDial.TR;
        state.UhfMode = UHFModeDial.MANUAL;
        state.UhfFreq = "251.000";
        radio.Refresh();

        Assert.Equal("443", panel.Active);
        panel.Press(RadioPanelKey.CoarseUp);
        Assert.Equal("ADF_TUNE", sent[^1].Control);

        // Released, the panel shows and tunes the radio the selector now points at.
        panel.Press(RadioPanelKey.ShowAdf);
        Assert.Equal("251.00", panel.Active);
        panel.Press(RadioPanelKey.CoarseUp);
        Assert.Equal("252.00", panel.Standby);
    }

    [Fact]
    public void AdfStaysShownWhenOtherCockpitValuesChange()
    {
        var (state, panel, radio, _) = Create();
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowAdf);

        state.VhfFreq = "130.000";                          // a radio value moves, the selector does not
        radio.Refresh();

        Assert.Equal("443", panel.Active);
    }

    private static (bool? Vhf1, bool? Vhf2, bool? Vhf3, bool? Adf) Keys(FlightDeckState deck) =>
        (deck.GetSignal(FlightDeckSignal.RadioSlot1), deck.GetSignal(FlightDeckSignal.RadioSlot2),
         deck.GetSignal(FlightDeckSignal.RadioSlot3), deck.GetSignal(FlightDeckSignal.RadioAdf));

    [Fact]
    public void TheKeyOfTheSelectedRadioIsLit()
    {
        var deck = new FlightDeckState();
        var (state, _, radio, _) = Create(deck);
        Assert.Equal((false, false, true, false), Keys(deck));          // VHF AM -> VHF3

        state.IntMode = Uhf;
        radio.Refresh();
        Assert.Equal((false, true, false, false), Keys(deck));          // UHF -> VHF2

        state.IntMode = Fm;
        radio.Refresh();
        Assert.Equal((true, false, false, false), Keys(deck));          // FM -> VHF1
    }

    [Theory]
    [InlineData(Pvt)]
    [InlineData(Int)]
    [InlineData(Unused)]
    public void NoKeyIsLitWhenNoRadioIsSelected(int intMode)
    {
        var deck = new FlightDeckState();
        var (state, _, radio, _) = Create(deck);

        state.IntMode = intMode;
        radio.Refresh();

        Assert.Equal((false, false, false, false), Keys(deck));
    }

    [Fact]
    public void TheSelectedRadioKeyStaysLitWhenThatRadioIsOff()
    {
        var deck = new FlightDeckState();
        var (state, _, radio, _) = Create(deck);

        state.VhfPwr = false;
        radio.Refresh();

        Assert.Equal((false, false, true, false), Keys(deck));
    }

    [Fact]
    public void AdfKeyReplacesTheCommunicationKeyWhileTheAdfIsShown()
    {
        var deck = new FlightDeckState();
        var (state, panel, radio, _) = Create(deck);
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();

        panel.Press(RadioPanelKey.ShowAdf);
        Assert.Equal((false, false, false, true), Keys(deck));

        panel.Press(RadioPanelKey.ShowComm1);
        Assert.Equal((false, false, true, false), Keys(deck));
    }

    [Fact]
    public void AdfKeyTogglesBackToTheSelectedRadio()
    {
        var deck = new FlightDeckState();
        var (state, panel, radio, _) = Create(deck);
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();

        panel.Press(RadioPanelKey.ShowAdf);
        Assert.Equal("ADF", panel.Standby);
        Assert.Equal((false, false, false, true), Keys(deck));

        panel.Press(RadioPanelKey.ShowAdf);
        Assert.Equal("123.450", panel.Active);
        Assert.Equal((false, false, true, false), Keys(deck));
    }

    [Fact]
    public void AdfTunesFurtherWhenTheRingTurnsFast()
    {
        var now = 0L;
        var state = new UH1H_State { IntMode = VhfAm, VhfFreq = "123.450", VhfPwr = true };
        var panel = new RadioPanelState();
        var sent = new List<(string Control, string Value)>();
        var radio = new UH1H_RmpRadio(state, panel, (c, v) => sent.Add((c, v)), (_, _) => { }, nowMs: () => now);
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowAdf);

        panel.Press(RadioPanelKey.CoarseUp);                 // first detent: slow
        now += 40; panel.Press(RadioPanelKey.CoarseUp);      // 40 ms later: fast
        now += 40; panel.Press(RadioPanelKey.CoarseUp);
        now += 300; panel.Press(RadioPanelKey.CoarseUp);     // a pause: slow again
        now += 40; panel.Press(RadioPanelKey.CoarseDown);    // reversing: slow

        Assert.Equal(new[] { "-200", "-1000", "-1000", "-200", "+200" }, sent.Select(s => s.Value));
    }

    private static void TuneNav(UH1H_State state, string freq = "112.25")
    {
        state.NavPwr = true;
        state.NavFreq = freq;
    }

    [Fact]
    public void NavKeyTogglesTheNavAndIsExclusiveWithTheAdf()
    {
        var deck = new FlightDeckState();
        var (state, panel, radio, _) = Create(deck);
        TuneNav(state);
        TuneAdf(state, ADFMode.ADF);
        radio.Refresh();

        panel.Press(RadioPanelKey.ShowNav);
        Assert.Equal("112.25", panel.Active);
        Assert.Equal((false, false, false, false), Keys(deck));
        Assert.True(deck.GetSignal(FlightDeckSignal.RadioNav));

        panel.Press(RadioPanelKey.ShowAdf);                 // NAV -> ADF
        Assert.Equal("443", panel.Active);
        Assert.False(deck.GetSignal(FlightDeckSignal.RadioNav));

        panel.Press(RadioPanelKey.ShowNav);                 // ADF -> NAV
        Assert.Equal("112.25", panel.Active);

        state.IntMode = Uhf;                                // the NAV stays while the selector moves
        radio.Refresh();
        Assert.Equal("112.25", panel.Active);

        panel.Press(RadioPanelKey.ShowNav);                 // NAV again -> the selected radio
        Assert.False(deck.GetSignal(FlightDeckSignal.RadioNav));
        Assert.Equal((false, true, false, false), Keys(deck));
    }

    [Fact]
    public void NavSwapTurnsBothKnobsTheShorterWayRound()
    {
        var (state, panel, radio, sent) = Create();
        TuneNav(state, "125.90");
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowNav);

        for (var i = 0; i < 16; i++) panel.Press(RadioPanelKey.CoarseDown);  // 109.90
        for (var i = 0; i < 3; i++) panel.Press(RadioPanelKey.FineUp);       // 110.05
        Assert.Equal("110.05", panel.Standby);
        panel.Press(RadioPanelKey.Swap);

        // 125 -> 110: 15 back or 5 forward round 126 -> 107; .90 -> .05: 3 forward round .95.
        Assert.Equal(5, sent.Count(s => s == ("VHFNAV_MHZ", "INC")));
        Assert.Equal(3, sent.Count(s => s == ("VHFNAV_KHZ", "INC")));
        Assert.Equal(8, sent.Count);
        Assert.Equal("125.90", panel.Standby);
    }

    [Fact]
    public void NavOffBlanksThePanel()
    {
        var (state, panel, radio, _) = Create();
        TuneNav(state);
        state.NavPwr = false;
        radio.Refresh();
        panel.Press(RadioPanelKey.ShowNav);

        Assert.Equal(string.Empty, panel.Active);
        Assert.Equal(string.Empty, panel.Standby);
    }

    private static (UH1H_State State, RadioPanelState Panel, UH1H_RmpRadio Radio, List<(int Steps, string[] Knobs)> Paced)
        CreateUhf(Func<long> nowMs)
    {
        var paced = new List<(int Steps, string[] Knobs)>();
        var state = new UH1H_State
        {
            IntMode = Uhf,
            UhfFunction = UHFFunctionDial.TR,
            UhfMode = UHFModeDial.MANUAL,
            UhfFreq = "251.000",
        };
        var panel = new RadioPanelState();
        var radio = new UH1H_RmpRadio(state, panel, (_, _) => { }, (_, _) => { },
            (commands, knobs) => paced.Add((commands.Count, knobs)), nowMs);
        radio.Refresh();
        return (state, panel, radio, paced);
    }

    [Fact]
    public void ASecondSwapWaitsForTheKnobsToArrive()
    {
        long now = 0;
        var (state, panel, radio, paced) = CreateUhf(() => now);
        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.Swap);                     // 251 -> 252
        panel.Press(RadioPanelKey.CoarseUp);                 // standby 252, cockpit still says 251

        panel.Press(RadioPanelKey.Swap);
        Assert.Single(paced);

        state.UhfFreq = "252.000";
        radio.Refresh();
        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.Swap);
        Assert.Equal(2, paced.Count);
    }

    [Fact]
    public void SwapStopsWaitingForKnobsThatNeverArrive()
    {
        long now = 0;
        var (_, panel, _, paced) = CreateUhf(() => now);
        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.Swap);
        panel.Press(RadioPanelKey.CoarseUp);

        now = 10_000;
        panel.Press(RadioPanelKey.Swap);

        Assert.Equal(2, paced.Count);
    }

    [Fact]
    public void SwappingToTheReportedFrequencyDropsTheStepsLeft()
    {
        long now = 0;
        var (state, panel, radio, paced) = CreateUhf(() => now);
        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.Swap);                     // on the way to 253
        state.UhfFreq = "252.000";
        radio.Refresh();

        panel.Press(RadioPanelKey.Sync);
        panel.Press(RadioPanelKey.Swap);

        Assert.Equal(0, paced[^1].Steps);
        Assert.Equal(new[] { "UHF_10MHZ", "UHF_1MHZ", "UHF_50KHZ" }, paced[^1].Knobs);
    }

    [Fact]
    public void KeysDoNothingWhenNoRadioIsSelected()
    {
        var (state, panel, radio, sent) = Create();
        state.IntMode = Pvt;
        radio.Refresh();

        panel.Press(RadioPanelKey.CoarseUp);
        panel.Press(RadioPanelKey.Swap);

        state.IntMode = VhfAm;
        radio.Refresh();
        Assert.Equal("123.450", panel.Active);
        Assert.Equal("123.450", panel.Standby);
        Assert.Empty(sent);
    }

    [Theory]
    [InlineData(Uhf, true, 0, true)]
    [InlineData(Uhf, false, 1, false)]
    [InlineData(Fm, true, 0, false)]
    [InlineData(Fm, false, 1, true)]
    [InlineData(Fm, false, 2, true)]
    [InlineData(VhfAm, true, 1, false)]
    public void SelFollowsTheSquelchOfTheRadioShown(int intMode, bool uhfSquelch, int fmSquelch, bool lit)
    {
        var deck = new FlightDeckState();
        var (state, panel, radio, _) = Create(deck);
        state.IntMode = intMode;
        state.UhfFunction = UHFFunctionDial.TR;
        state.UhfSquelch = uhfSquelch;
        state.FmMode = VhfFmMode.TR;
        state.FmSquelch = fmSquelch;
        radio.Refresh();
        Assert.Equal(lit, deck.RadioSquelch);

        // The ADF has no squelch.
        panel.Press(RadioPanelKey.ShowAdf);
        Assert.False(deck.RadioSquelch);
        panel.Press(RadioPanelKey.ShowAdf);

        state.UhfFunction = UHFFunctionDial.OFF;
        state.FmMode = VhfFmMode.OFF;
        radio.Refresh();
        Assert.False(deck.RadioSquelch);
    }
}
