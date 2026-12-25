using System.Collections.Concurrent;
using System.Diagnostics;
using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class PacedCommandQueueTests
{
    private static async Task WaitUntil(Func<bool> condition)
    {
        var deadline = DateTime.UtcNow.AddSeconds(5);
        while (!condition() && DateTime.UtcNow < deadline) await Task.Delay(5);
        Assert.True(condition());
    }

    [Fact]
    public async Task CommandsToOneControlGoOutInOrderAndSpacedOut()
    {
        var sent = new ConcurrentQueue<(string Value, long At)>();
        using var queue = new PacedCommandQueue((_, v) => sent.Enqueue((v, Stopwatch.GetTimestamp())), TimeSpan.FromMilliseconds(60));

        queue.Replace([("K", "1"), ("K", "2"), ("K", "3")]);
        await WaitUntil(() => sent.Count == 3);

        var all = sent.ToArray();
        Assert.Equal(["1", "2", "3"], all.Select(s => s.Value));
        Assert.True(Stopwatch.GetElapsedTime(all[0].At, all[2].At) >= TimeSpan.FromMilliseconds(110));
    }

    [Fact]
    public async Task DifferentControlsTurnTogether()
    {
        var sent = new ConcurrentQueue<(string Control, long At)>();
        using var queue = new PacedCommandQueue((c, _) => sent.Enqueue((c, Stopwatch.GetTimestamp())), TimeSpan.FromMilliseconds(300));

        queue.Replace([("A", "INC"), ("A", "INC"), ("B", "DEC"), ("B", "DEC"), ("C", "INC")]);
        await WaitUntil(() => sent.Count == 5);

        var all = sent.ToArray();
        // Two rounds of 300 ms, not five.
        Assert.True(Stopwatch.GetElapsedTime(all[0].At, all[^1].At) < TimeSpan.FromMilliseconds(550));
        Assert.Equal(["A", "B", "C"], all.Take(3).Select(s => s.Control).Order());
    }

    [Fact]
    public async Task ANewTargetDropsWhatWasNotSentYet()
    {
        var sent = new ConcurrentQueue<string>();
        // The new target arrives from inside the first send, so the second command cannot slip
        // out first however late a slow machine lets this test run.
        PacedCommandQueue? queue = null;
        queue = new PacedCommandQueue((c, v) =>
        {
            sent.Enqueue(c + v);
            if (v == "1") queue!.Replace([("A", "9")]);
        }, TimeSpan.FromMilliseconds(100));
        using var owned = queue;

        queue.Replace([("A", "1"), ("A", "2"), ("A", "3")]);
        await WaitUntil(() => sent.Count >= 2);
        await Task.Delay(400);

        Assert.Equal(["A1", "A9"], sent);
    }

    [Fact]
    public async Task AppendedCommandsWaitForThoseNotSentYet()
    {
        var sent = new ConcurrentQueue<string>();
        PacedCommandQueue? queue = null;
        var second = false;
        queue = new PacedCommandQueue((_, v) =>
        {
            sent.Enqueue(v);
            if (second) return;

            // A second press arrives before the first is released.
            second = true;
            queue!.Append([("B", "1"), ("B", "0")]);
        }, TimeSpan.FromMilliseconds(50));
        using var owned = queue;

        queue.Append([("B", "1"), ("B", "0")]);
        await WaitUntil(() => sent.Count >= 3);
        await Task.Delay(200);

        Assert.Equal(["1", "0", "1", "0"], sent);
    }

    [Fact]
    public async Task ACommandAlreadyPickedUpIsDroppedByDispose()
    {
        var sent = new ConcurrentQueue<string>();
        PacedCommandQueue? queue = null;
        queue = new PacedCommandQueue((c, _) =>
        {
            sent.Enqueue(c);
            queue!.Dispose();
        }, TimeSpan.FromMilliseconds(100));

        // Both controls are due in the same round.
        queue.Replace([("A", "INC"), ("B", "INC")]);
        await WaitUntil(() => sent.Count >= 1);
        await Task.Delay(400);

        Assert.Equal(["A"], sent);
    }

    [Fact]
    public async Task ReplacingOneControlLeavesTheOthersTurning()
    {
        var sent = new ConcurrentQueue<string>();
        PacedCommandQueue? queue = null;
        queue = new PacedCommandQueue((c, v) =>
        {
            sent.Enqueue(c + v);
            if (c + v == "A1") queue!.Replace([("B", "9")]);
        }, TimeSpan.FromMilliseconds(100));
        using var owned = queue;

        queue.Replace([("A", "1"), ("A", "2")]);
        await WaitUntil(() => sent.Count >= 3);

        Assert.Equal(["A1", "A2", "B9"], sent.Order());
    }

    [Fact]
    public async Task NothingIsSentOnceDisposed()
    {
        var sent = new ConcurrentQueue<string>();
        // Disposed from inside the first send, before the second can be due.
        PacedCommandQueue? queue = null;
        queue = new PacedCommandQueue((c, _) =>
        {
            sent.Enqueue(c);
            queue!.Dispose();
        }, TimeSpan.FromMilliseconds(100));

        queue.Replace([("A", "INC"), ("A", "INC")]);
        await WaitUntil(() => sent.Count >= 1);
        await Task.Delay(500);

        Assert.Equal(["A"], sent);
    }
}
