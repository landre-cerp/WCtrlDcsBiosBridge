---
name: add-frontpanel
description: Make the bridge support a front panel that WwDevicesDotnet already drives, or change how a panel (FCU/EFIS, PAP3, PDC3, AGP32, RMP32) renders displays, LEDs or keys. Use for work on adapters, renderers, FrontpanelHub or LedCatalog.
argument-hint: "[panel]"
---

# Support a front panel in the bridge

Work on a branch. Do not commit unless the user asks. Keep comments to the strict minimum.

The USB driver belongs in the WwDevicesDotnet repository, not here. If `libs/WwDevicesDotnet` has no `<Name>Device`, stop and say the library comes first. Do not edit the submodule from this repository. Moving it to a newer library commit is a change of its own to report.

RMP32 is the most recent complete example. Search for `Rmp32` to see every place a panel appears.

## Checklist

1. `Devices/Frontpanels/<Name>Adapter.cs`
2. `FrontpanelAdapterFactory.cs`: the `switch`. A missing case returns null.
3. `Renderers/<Name>Renderer.cs`, deriving from `FrontpanelRenderer`
4. `FrontpanelHub.cs`: the `CreateRenderer` switch. A missing case leaves the panel without a renderer, with a warning in the log.
5. If it has LEDs:
   - `LedDeviceFamily` in `LedCatalog.cs`, a descriptor list, and the `For` switch
   - `FamilyLabel` in `UI/LedMappingPanel.xaml.cs`
6. `docs/LED-Mapping.md` and the README's front-panel list
7. Tests in `LedMappingTests.cs`: a setters test and a catalog-covers-every-LED test, like the RMP32's

LED ids are saved in users' mapping files. Never rename one that has shipped.

## Rendering rules

- LEDs tick at 30 Hz, displays more slowly. Send only on change: `LedsChanged(mask)` for LEDs, and compare with the last frame sent for displays.
- Some panels stop redrawing when flooded. `Rmp32Renderer` limits itself to one frame per 250 ms, without losing the final value. Take the interval from the measured limit (see Display limits), not from a guess.
- If the renderer caches what it sent, override `Invalidate()` to clear it and call the base. Otherwise the panel stays dark after a reset.
- Subscribe to keys in `OnAttach`, unsubscribe in `OnDetach`.
- If the panel keeps its last frame, override `BlankPanel()` to clear it. Otherwise the frame stays up after leaving the aircraft.
- Key handlers run on the panel's input thread: catch and log exceptions there.
- The renderer reads `FlightDeckState` and nothing about a specific aircraft. If data is missing, add a semantic property or a `FlightDeckSignal`, never an aircraft check.

## Tests

`dotnet build` is not enough (WinUI needs Visual Studio's MSBuild). On Windows, from a Developer prompt:

```
msbuild Tests/WCtrlDcsBiosBridge.Tests.csproj /restore /p:Platform=x64 /p:Configuration=Release /p:RuntimeIdentifier=win-x64
dotnet test Tests/WCtrlDcsBiosBridge.Tests.csproj --no-build --configuration Release -p:Platform=x64 -p:RuntimeIdentifier=win-x64
```

## Display limits

Do this for every new panel with a display, before choosing the renderer's interval. It needs the real panel: ask the user to plug it in, to close SimAppPro and the bridge, and to stay near it. Tell them it may freeze until it is unplugged.

Write a throwaway console program outside both repositories that references the library. Runs of 5 to 10 s are enough, except the counter test. Every frame shows a visible, increasing number.

Steps 1 and 2 go through the library. Steps 3 and 4 must bypass it, because its own pauses would cap the rate: let the library connect and initialise the panel, stop calling it, then open a second `HidStream` on the same device with HidSharp and write the display reports yourself, built as the driver builds them. Do not remove the pauses from the library for the test. If you cannot bypass them, report the panel's own limit as not tested.

1. **Counter.** At a slow, safe rate, send more than 600 updates. Report numbers have wrapped badly before: on the RMP32 and AGP32, report 512 began with `F0 02`, like the stream reset, and the display froze after 256 updates.
2. **Library rate.** Call the library as fast as it allows, with the default system timer, then with `timeBeginPeriod(1)`, which shortens its pauses.
3. **Rate ramp, direct writes.** Raise the rate in small steps, pacing with a `Stopwatch` and not `Thread.Sleep`. Repeat with LED and brightness changes mixed in.
4. **Full speed, direct writes.** Last, because it can freeze the panel: no pause at all.

After each run, check that the display still draws before starting the next one. Results obtained after a freeze are worthless.

- A successful write proves nothing: packets are lost without any error, and keys and LEDs can keep working on a frozen display.
- If the panel answers a query, time the answer. A growing delay means frames are queuing. An instant answer after a burst that should queue means the display ignores them. Check this on a healthy panel first.
- Otherwise, ask the user which number is shown and compare it with the last one sent.

If it freezes, try `Reset()` and a reconnection, then ask the user to unplug it. Note what revived it.

Reference: an MCDU draws about 18.6 screens a second and froze after a few seconds at 62. The library keeps 65 ms between screens, about 20% below the limit. Aim for a similar margin.

A freeze the library can cause is fixed in the library, not hidden in the renderer. Record the limit, the freeze and the recovery in the panel's README there. If the panel is not available, report the limits as not tested.

## Finish

Do a security review of the diff, then list what must be checked on the physical panel: displays, each LED, each key, reset, unplug and replug. Include the measured display limits, or say they were not tested.
