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

        /// <summary>Moves on each time the lane is emptied, voiding a command already picked up.</summary>
        public int Generation { get; set; }
    }

    /// <param name="send">Sends one command: the control id and its argument.</param>
    /// <param name="interval">The time between two commands to the same control.</param>
    public PacedCommandQueue(Action<string, string> send, TimeSpan interval)
    {
        _send = send;
        _interval = interval;
    }

    /// <summary>
    /// Sends <paramref name="commands"/>, dropping whatever an earlier call had not sent yet to
    /// the same controls, and to those of <paramref name="alsoDrop"/>: a new target replaces the
    /// old one rather than adding to it, and leaves other controls turning. A control that sent
    /// a command a moment ago still waits out its interval.
    /// </summary>
    public void Replace(IEnumerable<(string Control, string Value)> commands, params string[] alsoDrop) =>
        Add(commands, drop: true, alsoDrop);

    /// <summary>
    /// Sends <paramref name="commands"/> after whatever is left to send to the same controls. For a
    /// button, whose every press and release counts.
    /// </summary>
    public void Append(IEnumerable<(string Control, string Value)> commands) => Add(commands, drop: false, []);

    private void Add(IEnumerable<(string Control, string Value)> commands, bool drop, string[] alsoDrop)
    {
        var next = commands.ToList();

        lock (_gate)
        {
            if (_disposed) return;

            foreach (var lane in _lanes)
            {
                if (alsoDrop.Contains(lane.Control) || (drop && next.Any(c => c.Control == lane.Control)))
                    Empty(lane);
            }

            foreach (var (control, value) in next)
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
            var due = new List<(Lane Lane, int Generation, string Value)>();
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
                        due.Add((lane, lane.Generation, lane.Pending.Dequeue()));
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

            foreach (var (lane, generation, value) in due)
            {
                // Under the lock, so that once Replace or Dispose has returned nothing it
                // dropped goes out. The send only queues a line for DCS-BIOS.
                lock (_gate)
                {
                    if (_disposed || lane.Generation != generation) continue;

                    try
                    {
                        _send(lane.Control, value);
                    }
                    catch (Exception ex)
                    {
                        // One failed send must not strand the rest, nor end the pump with _pumping set.
                        App.Logger.Error(ex, $"Sending {lane.Control} {value} failed");
                    }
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
            foreach (var lane in _lanes) Empty(lane);
        }
    }

    private static void Empty(Lane lane)
    {
        lane.Pending.Clear();
        lane.Generation++;
    }
}
