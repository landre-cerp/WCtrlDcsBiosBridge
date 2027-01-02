---
name: add-aircraft
description: Add a DCS aircraft to the bridge, or extend an existing one (CDU page, LED default, front-panel data, font, options). Use for any work on an AircraftListener, AircraftRegistry, LedDefaults or a DCS-BIOS control mapping.
argument-hint: "[aircraft]"
---

# Add or extend an aircraft

Work on a branch. Do not commit unless the user asks. Keep comments to the strict minimum.

`docs/CONTRIBUTING.md` describes the overall flow, with code samples. Where it disagrees with the code, follow the code.

## Before coding

Never guess a DCS-BIOS control id. `RegisterUInt`, `RegisterStr` and `Resolve*` throw on an id the module does not define, and that stops the listener from starting. Take ids from the module's JSON in the user's DCS-BIOS install, or ask the user to look them up in Bort. Ask too for the exact `_ACFT_NAME`.

## New aircraft

1. **Module id**: look it up in `DcsBios/dcs-bios_modules.txt`. For a variant DCS-BIOS files under another module, give it its own registry id and set `DcsBiosModuleId` (see `F14BU`).
2. **Listener** in its own folder, `Aircrafts/<module>/`, deriving from `AircraftListener`; helpers several aircraft use go in `Aircrafts/Shared/`. `F15E/F15E_Listener.cs` is the smallest, `FA18C/` is a good multi-page example.
3. **Descriptor** in `AircraftRegistry.cs`, added to `All`. Names match on prefix, in list order: a variant (`F-14BU`) goes before its base (`F-14B`).
4. **LED defaults** in `LedDefaults.cs`, keyed by the DCS-BIOS module id.
5. **Docs**: `docs/Aircraft.md` and the README's supported list.

## Where each thing goes

| Data | Place |
| --- | --- |
| CDU lines and pages | `RegisterCduControls` (only runs with a CDU) |
| Speed, gear, clock, anything a front panel shows | `RegisterFrontpanelControls` (always runs), written to `FlightDeck` |
| LED that follows one or more controls (lit if any is non-zero) | `LedDefaults`, not a handler |
| LED worked out in code | handler, plus an entry in `ComputedSignals` / `ComputedMcduLeds` |
| Brightness and cockpit lighting | `RegisterLight`, which honours "Disable Lighting Management" |
| Control missing or wrongly masked in DCS-BIOS | `RegisterRaw`, applying the mask yourself |

- A listener never references a front-panel device type.
- Scale by `ctrl.MaxValue`, with the `(ctrl, v)` overload, instead of a hard-coded 65535.
- Create pages before `Start()` ends, through `GetCompositor` or `AddNewPage`, so they get the panel's grid size.
- The brightness helpers are `SetCduDisplayBrightnessPercent`, `SetCduBacklightBrightnessPercent` and `SetCduLedBrightnessPercent`.

## Fonts

Reuse an existing font unless a glyph must be redrawn. A new font needs both `-21x31.json` and `-21x32.json` (panels differ in maximum glyph height), each with its own `CopyToOutputDirectory` entry in `WCtrlDcsBiosBridge.csproj`.

## Options (only if the aircraft needs settings)

The app is WinUI 3: no WPF-only constructs such as `HeaderedContentControl` or `x:Static`.

1. Options class and property in `Config/UserOptions.cs`.
2. Section in `UI/OptionsPanel.xaml`, copied from `F16CSection`, with its badge.
3. In `UI/OptionsPanel.xaml.cs`: key combos in the constructor's list, the section in `_aircraftSections` with the exact `DisplayName`, and each translated text in `Retranslate()`.
4. New strings in all four `Strings/*/Resources.resw`.

## Tests

Add registry tests modelled on `Tests/C130JRegistryTests.cs`: detection by real name, presence in `All`, no shadowing. Test any conversion or parsing as a pure function, as `UH1HAdfScaleTests` does.

`dotnet build` is not enough (WinUI needs Visual Studio's MSBuild). On Windows, from a Developer prompt:

```
msbuild Tests/WCtrlDcsBiosBridge.Tests.csproj /restore /p:Platform=x64 /p:Configuration=Release /p:RuntimeIdentifier=win-x64
dotnet test Tests/WCtrlDcsBiosBridge.Tests.csproj --no-build --configuration Release -p:Platform=x64 -p:RuntimeIdentifier=win-x64
```

## Finish

Do a security review of the diff, then report: control ids used and where each came from, test results, and what still has to be checked in DCS on real hardware. Never present hardware behaviour as verified.
