using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;
using WwDevicesDotNet;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class FrontpanelHubTests
{
    internal sealed class FakeAdapter : IFrontpanelAdapter
    {
        public List<string> Calls { get; } = [];

        public IFrontpanelCapabilities Capabilities => throw new NotSupportedException();
        public string DisplayName => "Fake";
        public bool IsConnected => true;
        public void UpdateDisplay(IFrontpanelState state) { }
        public void UpdateLeds(IFrontpanelLeds leds) { }
        public void SetBrightness(byte panelBacklight, byte lcdBacklight, byte ledBacklight) => Calls.Add("brightness");
        public void Reset() => Calls.Add("reset");
    }

    private sealed class FakeRenderer : FrontpanelRenderer
    {
        public Action? OnInvalidate;
        public int Rendered;
        public int Blanked;
        public FlightDeckState? Model;

        public FakeRenderer() : base(new FakeAdapter(), manageLighting: true) { }

        public override void Invalidate()
        {
            base.Invalidate();
            OnInvalidate?.Invoke();
        }

        public override void OnAttach(FlightDeckState model) => Model = model;
        public override void OnDetach() => Model = null;
        public override void BlankPanel() => Blanked++;
        public override void RenderDisplay(FlightDeckState model) { }
        public override void RenderLeds(FlightDeckState model) => Rendered++;
    }

    /// <summary>
    /// A CDU plugged in or out attaches another model while the render loop runs: the panels
    /// take it over without going dark, and no tick lands halfway through the change.
    /// </summary>
    [Fact]
    public void ChangingTheModel_NeitherResetsThePanelsNorRendersHalfway()
    {
        var adapter = new FakeAdapter();
        var renderer = new FakeRenderer();
        using var hub = new FrontpanelHub([adapter], _ => renderer, manageLighting: true);
        hub.Attach(new FlightDeckState());

        var renderedDuringTheChange = -1;
        // From another thread, as the timer does: the lock lets its own thread back in.
        renderer.OnInvalidate = () =>
        {
            var before = renderer.Rendered;
            var tick = new Thread(hub.RenderTick);
            tick.Start();
            tick.Join();
            renderedDuringTheChange = renderer.Rendered - before;
        };

        var next = new FlightDeckState();
        hub.Attach(next);

        Assert.Equal(0, renderedDuringTheChange);
        Assert.Same(next, renderer.Model);
        Assert.DoesNotContain("reset", adapter.Calls);
        Assert.Equal(0, renderer.Blanked);

        hub.Detach();
        Assert.Equal(1, renderer.Blanked);
    }

    private readonly Dictionary<IFrontpanelAdapter, FakeRenderer> _renderers = new();

    private FrontpanelHub NewHub(params IFrontpanelAdapter[] adapters) =>
        new(adapters, a => _renderers[a] = new FakeRenderer(), manageLighting: true);

    [Fact]
    public void AddingAPanel_InitializesThatPanelOnly()
    {
        var present = new FakeAdapter();
        var added = new FakeAdapter();
        var model = new FlightDeckState();
        using var hub = NewHub(present);
        hub.Attach(model);
        present.Calls.Clear();

        hub.Add(added);

        Assert.Empty(present.Calls);
        Assert.Equal(["brightness"], added.Calls);
        Assert.Same(model, _renderers[added].Model);
        Assert.Equal(2, hub.Count);
    }

    [Fact]
    public void AddingAPanelWithoutAModel_LeavesItAlone()
    {
        var added = new FakeAdapter();
        using var hub = NewHub();

        hub.Add(added);

        Assert.Empty(added.Calls);
        Assert.Null(_renderers[added].Model);
    }

    [Fact]
    public void RemovingAPanel_StopsItAndLeavesTheOthersRunning()
    {
        var kept = new FakeAdapter();
        var removed = new FakeAdapter();
        using var hub = NewHub(kept, removed);
        hub.Attach(new FlightDeckState());
        kept.Calls.Clear();

        hub.Remove(removed);
        var (keptBefore, removedBefore) = (_renderers[kept].Rendered, _renderers[removed].Rendered);

        // A tick is skipped while the timer's own is running, so one call may render nothing.
        var keptRenders = SpinWait.SpinUntil(() =>
        {
            hub.RenderTick();
            return _renderers[kept].Rendered > keptBefore;
        }, TimeSpan.FromSeconds(5));

        Assert.True(keptRenders);
        Assert.Empty(kept.Calls);
        Assert.NotNull(_renderers[kept].Model);
        Assert.Null(_renderers[removed].Model);
        Assert.Equal(removedBefore, _renderers[removed].Rendered);
    }

    /// <summary>The listener behind the model can be gone by the time a panel comes back.</summary>
    [Fact]
    public void RemovingTheLastPanel_LetsGoOfTheModel()
    {
        var first = new FakeAdapter();
        var second = new FakeAdapter();
        using var hub = NewHub(first);
        hub.Attach(new FlightDeckState());

        hub.Remove(first);
        hub.Add(second);

        Assert.Null(_renderers[second].Model);
        Assert.Empty(second.Calls);
    }
}
