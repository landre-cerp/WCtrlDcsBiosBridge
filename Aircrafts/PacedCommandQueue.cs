using System.Diagnostics;

namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Sends DCS-BIOS step commands (INC / DEC) at a pace a cockpit knob can follow. A knob given a
/// new step before it has finished turning to the last one drops it, so the commands of one
/// control go out a fixed interval apart. The limit is per knob (measured on the UH-1H UHF):
/// different controls turn at the same time, so a frequency set on three knobs takes as long
/// as the knob with the most steps, not their sum.
/// </summary>
internal sealed class PacedCommandQueue : IDisposable
{
    private readonly object _gate = new();
    private readonly Action<string, string> _send;
    private readonly TimeSpan _interval;

    // One lane per control, in the order they were first given. A lane keeps its commands in
    // order and remembers when it last sent one.
    private readonly List<Lane> _lanes = new();

    private bool _pumping;
    private bool _disposed;

    private sealed class Lane(string control)
    {
        public string Control { get; } = control;
        public Queue<string> Pending { get; } = new();
        public long LastSent { get; set; } = long.MinValue;
    }

    /// <param name="send">Sends one command: the control id and its argument.</param>
    /// <param name="interval">The time between two commands to the same control.</param>
    public PacedCommandQueue(Action<string, string> send, TimeSpan interval)
    {
        _send = send;
        _interval = interval;
    }

    /// <summary>
    /// Sends <paramref name="commands"/>, dropping whatever an earlier call had not sent yet: a
    /// new target replaces the old one rather than adding to it. A control that sent a command
    /// a moment ago still waits out its interval.
    /// </summary>
    public void Replace(IEnumerable<(string Control, string Value)> commands)
    {
        lock (_gate)
        {
            if (_disposed) return;

            foreach (var lane in _lanes) lane.Pending.Clear();
            foreach (var (control, value) in commands)
            {
                var lane = _lanes.Find(l => l.Control == control);
                if (lane == null) _lanes.Add(lane = new Lane(control));
                lane.Pending.Enqueue(value);
            }

            if (_pumping || _lanes.All(l => l.Pending.Count == 0)) return;
            _pumping = true;
        }

        _ = Task.Run(PumpAsync);
    }

    private async Task PumpAsync()
    {
        var interval = (long)(_interval.TotalSeconds * Stopwatch.Frequency);

        while (true)
        {
            var due = new List<(string Control, string Value)>();
            long? wait = null;

            lock (_gate)
            {
                var now = Stopwatch.GetTimestamp();
                foreach (var lane in _lanes)
                {
                    if (lane.Pending.Count == 0) continue;

                    var ready = lane.LastSent == long.MinValue ? now : lane.LastSent + interval;
                    if (ready <= now)
                    {
                        due.Add((lane.Control, lane.Pending.Dequeue()));
                        lane.LastSent = now;
                        if (lane.Pending.Count > 0) wait = Math.Min(wait ?? interval, interval);
                    }
                    else
                    {
                        wait = Math.Min(wait ?? long.MaxValue, ready - now);
                    }
                }

                if (_disposed || (due.Count == 0 && wait == null))
                {
                    _pumping = false;
                    return;
                }
            }

            foreach (var (control, value) in due)
            {
                try
                {
                    _send(control, value);
                }
                catch (Exception ex)
                {
                    // One failed send must not strand the rest, nor end the pump with _pumping set.
                    App.Logger.Error(ex, $"Sending {control} {value} failed");
                }
            }

            if (wait is long ticks)
                await Task.Delay(TimeSpan.FromSeconds(ticks / (double)Stopwatch.Frequency)).ConfigureAwait(false);
        }
    }

    /// <summary>Drops whatever is left to send. A command being sent finishes.</summary>
    public void Dispose()
    {
        lock (_gate)
        {
            _disposed = true;
            foreach (var lane in _lanes) lane.Pending.Clear();
        }
    }
}
