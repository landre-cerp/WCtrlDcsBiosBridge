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
4. `FrontpanelHub.cs`, **two places**: `CreateRenderer<...>` and the `unhandled` type pattern
5. If it has LEDs:
   - `LedDeviceFamily` in `LedCatalog.cs`, a descriptor list, and the `For` switch
   - `FamilyLabel` in `UI/LedMappingPanel.xaml.cs`
6. `docs/LED-Mapping.md` and the README's front-panel list
7. Tests in `LedMappingTests.cs`: a setters test and a catalog-covers-every-LED test, like the RMP32's

LED ids are saved in users' mapping files. Never rename one that has shipped.

## Rendering rules

- LEDs tick at 30 Hz, displays more slowly. Send only on change: `LedsChanged(mask)` for LEDs, and compare with the last frame sent for displays.
- Some panels stop redrawing when flooded. `Rmp32Renderer` limits itself to one frame per 250 ms, without losing the final value.
- If the renderer caches what it sent, override `Invalidate()` to clear it and call the base. Otherwise the panel stays dark after a reset.
- Subscribe to keys in `OnAttach`, unsubscribe in `OnDetach`.
- Key handlers run on the panel's input thread: catch and log exceptions there.
- The renderer reads `FlightDeckState` and nothing about a specific aircraft. If data is missing, add a semantic property or a `FlightDeckSignal`, never an aircraft check.

## Tests

`dotnet build` is not enough (WinUI needs Visual Studio's MSBuild). On Windows, from a Developer prompt:

```
msbuild Tests/WCtrlDcsBiosBridge.Tests.csproj /restore /p:Platform=x64 /p:Configuration=Release /p:RuntimeIdentifier=win-x64
dotnet test Tests/WCtrlDcsBiosBridge.Tests.csproj --no-build --configuration Release -p:Platform=x64 -p:RuntimeIdentifier=win-x64
```

## Finish

Do a security review of the diff, then list what must be checked on the physical panel: displays, each LED, each key, reset, unplug and replug.
