# Contributing Guidelines

Thank you for your interest in contributing to this C# project! 🎉  
We welcome all contributions, whether it’s bug reports, feature requests, code improvements, or documentation updates.

---

## 🚀 How to Contribute

### Prerequisites
- Ensure you have Git installed on your machine.
- Visual Studio 2026 (see [Open and Build the Project](#1b-open-and-build-the-project-new-to-visual-studio))
- .NET 10 SDK
- DCS-BIOS installed in your DCS World Saved Games folder. ( check project README for details)

### Recommended Tools
Bort https://github.com/DCS-Skunkworks/Bort or any other Dcsbios Reference tool to help you find the right addresses and values.
This is where you get "CDU_BRT" you use as a parameter to `RegisterUInt` / `RegisterStr` / `RegisterLight`:
```csharp
RegisterUInt("CDU_BRT", v => { /* handle v */ });
RegisterStr("UFC_LINE1", s => { /* handle s */ });
```

### 1. Fork & Clone
- Fork this repository.
- Clone your fork locally
- ```bash
  git clone --recurse-submodules <your-forked-repo-url>
  ```

### 1b. Open and Build the Project (new to Visual Studio?)

A **solution** file (`.sln` / `.slnx`) is just a list of the projects (`.csproj`) that build together. You open the solution, not a single file. This repository's solution is `WCtrlDcsBiosBridge.slnx`, at the repository root.

**One-time setup**
1. Install [Visual Studio 2026](https://visualstudio.microsoft.com/) — the free *Community* edition is fine. Older versions cannot target .NET 10.
2. In the Visual Studio Installer, tick the **.NET desktop development** and **WinUI application development** workloads.
3. Make sure the clone was made with `--recurse-submodules`. If the `libs/` folders are empty, run:
   ```bash
   git submodule update --init --recursive
   ```

**Open**
- Double-click `WCtrlDcsBiosBridge.slnx`, or in Visual Studio use **File → Open → Project/Solution…** and pick it.
- The **Solution Explorer** (View → Solution Explorer) shows the projects:

  | Project | Role |
  |---------|------|
  | `WCtrlDcsBiosBridge` | The application itself (startup project) |
  | `WCtrlDcsBiosBridge.DcsBios` | DCS-BIOS client code |
  | `WW-Devices-Dotnet`, `a10c-perf-lib` | Libraries from the submodules in `libs/` |
  | `WCtrlDcsBiosBridge.Tests` | Unit tests |

**Build and run**
1. In the top toolbar, set the configuration to **Debug** and the platform to **x64** (the only supported platform).
2. The first build restores the NuGet packages automatically (needs internet access).
3. **Build → Build Solution** (`Ctrl+Shift+B`) to compile, or **F5** to build and run with the debugger (`Ctrl+F5` to run without it). If the app is not the startup project, right-click `WCtrlDcsBiosBridge` in Solution Explorer → **Set as Startup Project**.
4. Compile errors appear in the **Error List** (View → Error List).

You can edit the code in any editor, but building needs Visual Studio's MSBuild: `dotnet build` and `dotnet run` fail on the WinUI project. From a Developer PowerShell:

```powershell
msbuild WCtrlDcsBiosBridge.csproj /restore /p:Platform=x64 /p:Configuration=Debug
```

### 2. Create a Branch
**If you use Visual Studio, select the WCtrlDcsBiosBridge repository**
- Create a new branch for your feature or bug fix:
  ```bash
  git checkout -b my-feature-branch
  ```
  Replace `my-feature-branch` with a descriptive name.
- I'm not strict on branch names. Here are some examples:
  - `fix-issue-123`
  - `add-new-feature`
  - `improve-documentation`

or commitize style like:
  - `feat(aircraft)/add-new-feature`
  - `fix/issue-123`
  - `docs/update-readme`

### 3. Make Changes
- Make your changes in the appropriate files.
- Follow the existing coding style and conventions.
- For C# code, target `.NET 10`
- **Naming convention for private fields:** prefix private `DCSBIOSOutput?` fields with `_` (e.g. `_CDU_BRT`, `_IAS`). This distinguishes them from local variables and matches the convention used across all aircraft listeners.

### Add a new Aircraft
Aircraft are now driven by a single registry and detected automatically from the DCS-BIOS `MetadataStart/_ACFT_NAME` value — there is no CDU menu to edit anymore.

#### 1. Find the module id and name
Look up the aircraft's module number in `DcsBios/dcs-bios_modules.txt` (for example: F-14 = 16) and its `_ACFT_NAME` value (use Bort, or run the program and start the aircraft in DCS — the wait screen shows the name as "unsupported").

#### 2. Create a listener
Add a class in its own folder, `Aircrafts/<module>/`, deriving from `AircraftListener`. You implement two methods: wire the CDU and wire the frontpanels. Helpers several aircraft use go in `Aircrafts/Shared/`. Use `RegisterUInt` / `RegisterStr` to resolve and register in one call — no field declarations needed for single-use outputs. (See the existing listeners in `Aircrafts/` for real examples; `F15E/F15E_Listener.cs` is the smallest.)

The control ids below are illustrative. Take yours from Bort or the module's JSON: an id the module does not define throws and stops the listener from starting.

```csharp
using DCS_BIOS.Serialized;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Aircrafts;

internal class F14_Listener : AircraftListener
{
    // Only declare a field when the same output is used in MORE than one method.
    // Example: a brightness knob registered in both RegisterCduControls and
    // RegisterFrontpanelControls needs its MaxValue in both handlers.
    private DCSBIOSOutput? _CONSOLE_BRT;

    // The registry factory passes UserOptions; forward it with the matching
    // descriptor to the base class.
    public F14_Listener(UserOptions options)
        : base(AircraftRegistry.F14B, options)
    {
    }

    // Only override InitializeDcsBiosOutputs when you need array loops or
    // multi-use fields. Leave it out entirely for simple listeners.
    protected override void InitializeDcsBiosOutputs()
    {
        _CONSOLE_BRT = ResolveUInt("CONSOLE_BRT");
    }

    // Wire CDU outputs. Runs only when a CDU is connected.
    protected override void RegisterCduControls()
    {
        // Single-use string output → CDU line, resolved and registered in one call.
        RegisterStr("PLT_CAP_DISPLAY", s =>
            GetCompositor(DEFAULT_PAGE).Line(0).Green().WriteLine(s));

        // Single-use integer output → CDU status LED. Only for a LED worked out in code:
        // one that simply follows a control is declared in LedDefaults (step 4).
        RegisterUInt("MASTER_MODE", v => SetCduLeds(rdy: v == 2));

        // Multi-use field: _CONSOLE_BRT was resolved in InitializeDcsBiosOutputs.
        // RegisterLight automatically skips registration when DisableLightingManagement is on.
        RegisterLight(_CONSOLE_BRT, v =>
        {
            int percent = (int)(v * 100 / _CONSOLE_BRT!.MaxValue);
            SetCduBacklightBrightnessPercent(percent);
            SetCduDisplayBrightnessPercent(percent);
            SetCduLedBrightnessPercent(percent);
        });
    }

    // Wire frontpanel outputs (FCU/EFIS, PAP3, PDC3, AGP32, RMP32, ICP, UFC 2). Always runs, even
    // with no CDU, because a frontpanel-only setup still needs the data.
    // Write semantic values into FlightDeck; renderers show what they can.
    protected override void RegisterFrontpanelControls()
    {
        // Leave empty if the aircraft has no frontpanel data, or populate
        // FlightDeck like the A-10C does, e.g.:
        // RegisterUInt("IAS_US_INT", v => FlightDeck.Speed = (int)v);

        // For outputs that need MaxValue inside the handler, use the (ctrl, v) overload:
        // RegisterUInt("CONSOLE_BRT", (ctrl, v) =>
        //     FlightDeck.ConsoleBrightness = (byte)(v * 255 / ctrl.MaxValue));
    }
}
```

#### 3. Register one descriptor
Add an `AircraftDescriptor` in `Aircrafts/AircraftRegistry.cs` and include it in the `All` list (registry order = menu order, and also match order: names match on prefix, so a variant such as `F-14BU` must come before its base `F-14B`). Provide the module id, display name, JSON and font files, the `HasSeatSelection` flag, the DCS-BIOS name(s) used for automatic detection, and the listener factory.

```csharp
public static readonly AircraftDescriptor F14B = new(
    16,                                   // module id (DcsBios/dcs-bios_modules.txt)
    "F-14B",                              // display name
    "F-14.json",                          // DCS-BIOS json file for this module
    "Resources/a10c-font-21x31.json",     // a font from Resources/
    false,                                // HasSeatSelection (true for AH-64D, CH-47F and C-130J)
    new[] { "F-14B", "F-14A-135-GR" },    // _ACFT_NAME value(s) for auto-detection, matched on prefix
    c => new F14_Listener(c.Options));    // listener factory

// ...then add it to the All list:
public static readonly IReadOnlyList<AircraftDescriptor> All = new[]
{
    A10C, AH64D, FA18C, CH47, F15E, M2000C, F16C, OH58D, UH1H, F14BU, F14B, C130J
};
```

> **Dual-seat aircraft:** set `HasSeatSelection: true` and give the listener an `isPilot` parameter, like the CH-47F: `c => new CH47F_Listener(c.Options, c.IsPilot, c.SwitchWithSeat)`.

> **Variant filed under another DCS-BIOS module:** give it a registry id of its own and set `DcsBiosModuleId` to the module that carries its controls, like `F14BU`.

> **Font:** start by reusing an existing resource — `Resources/a10c-font-21x31.json` or `Resources/ah64d-font-21x31.json`. A font file maps a **fixed** character set to bitmap glyphs; if every character you render already looks correct, there is **no point duplicating** a font just to give it a new name. Create a dedicated font only when you need to **design a special bitmap** for a character code (e.g. a custom symbol drawn when a given char code is sent). You change the glyph's bitmap (the drawing) for an existing char code — you cannot add new characters, the charset in the file is fixed. A new font needs both a `-21x31.json` and a `-21x32.json` file (panels differ in maximum glyph height), each with its own `CopyToOutputDirectory` entry in `WCtrlDcsBiosBridge.csproj`.

#### 4. Declare the LED defaults

A LED that follows one or more DCS-BIOS controls (lit when any of them is non-zero) is declared in `Aircrafts/LedDefaults.cs`, keyed by the DCS-BIOS module id, rather than written in a handler. The LED editor reads the same table to show what each LED follows.

```csharp
[16] = new AircraftLedDefaults
{
    Signals = new[]
    {
        new SignalDefault(FlightDeckSignal.GearLeftDown, "GEAR_LEFT_LT"),
    },
    McduLeds = new[]
    {
        new McduLedDefault(McduLed.Fail, "MASTER_CAUTION"),
    },
},
```

Use `PanelLeds` for a front-panel LED that has no `FlightDeckSignal`. If your listener works a LED out in code, list it in `ComputedSignals` / `ComputedMcduLeds` with a short note on what it derives from, so the editor can show it.

#### 5. (Optional) Add aircraft-specific options

Only if your aircraft needs user settings (page-switch keys, toggles). The app is WinUI 3, so WPF-only constructs (`x:Static`, `HeaderedContentControl`) do not work. Four places to touch:

**a. An options class** in `Config/UserOptions.cs`: add one property to `UserOptions` plus a
small class. Key bindings are plain strings (any valid `WwDevicesDotNet.Key` enum name):

```csharp
// in UserOptions:
public F15EOptions F15E { get; set; } = new();

public class F15EOptions
{
    public string ShowXxxKey { get; set; } = "NextPage";
}
```

**b. One UI section** in `UI/OptionsPanel.xaml`, modelled on `F16CSection`: a named `ContentControl` with a title and a "disabled while in use" badge.

```xml
<ContentControl x:Name="F15ESection" HorizontalContentAlignment="Stretch" IsTabStop="False">
    <StackPanel>
        <StackPanel Orientation="Horizontal" Margin="0,0,0,8">
            <TextBlock Text="F-15E" FontWeight="SemiBold" FontSize="13"
                       Foreground="{StaticResource SubtleTextForeground}" VerticalAlignment="Center"/>
            <Border x:Name="F15EBadge" Margin="8,0,0,0" CornerRadius="4" Padding="6,2"
                    VerticalAlignment="Center" Visibility="Collapsed"
                    Background="#1AE65100" BorderBrush="#E65100" BorderThickness="1">
                <TextBlock x:Name="DisabledWhileInUseF15EBadge" x:Uid="DisabledWhileInUseF15EBadge"
                           Text="Disabled while in use" FontSize="10" Foreground="#E65100"/>
            </Border>
        </StackPanel>
        <StackPanel Orientation="Horizontal" Margin="0,4">
            <TextBlock x:Name="ShowXxxKeyLabel" x:Uid="ShowXxxKeyLabel" Text="Show Xxx Key:"
                       VerticalAlignment="Center" Width="120"/>
            <ComboBox x:Name="F15EShowXxxKeyCombo"
                      SelectedValue="{Binding F15E.ShowXxxKey, Mode=TwoWay}"
                      SelectionChanged="ComboBox_Changed" Width="150"/>
        </StackPanel>
    </StackPanel>
</ContentControl>
```

**c. The code-behind**, `UI/OptionsPanel.xaml.cs`:

- add each key combo to the list in the constructor that sets `ItemsSource = McduKeyNames`;
- add the section to `_aircraftSections`. The name **must equal the descriptor's `DisplayName`**: that is what disables the section while the aircraft is running;
- set each translated text in `Retranslate()`.

```csharp
// in _aircraftSections:
(new[] { "F-15E" }, F15ESection, F15EBadge),

// in Retranslate():
DisabledWhileInUseF15EBadge.Text = Strings.Get("DisabledWhileInUseF15EBadge");
ShowXxxKeyLabel.Text = Strings.Get("ShowXxxKeyLabel");
```

**d. The strings**: add every new key to all four `Strings/*/Resources.resw` files.

Read the settings in your listener through the `UserOptions` the factory already passes you,
e.g. `options.F15E.ShowXxxKey`.

#### 6. Add tests and update the docs

- Add registry tests modelled on `Tests/C130JRegistryTests.cs`: detection by the real name, presence in `All`, no shadowing of another aircraft.
- Put any conversion or parsing in a pure function and test it, as `Tests/UH1HAdfScaleTests.cs` does.
- Add the aircraft to `docs/Aircraft.md` and to the README's supported list.

#### Helpers available from `AircraftListener`

| Helper | Use |
|--------|-----|
| `RegisterUInt(id, v => ...)` | Resolve + register an integer output in one call. |
| `RegisterUInt(id, (ctrl, v) => ...)` | Same, but passes the resolved `DCSBIOSOutput` as `ctrl` so you can read `ctrl.MaxValue` inside the handler. |
| `RegisterStr(id, s => ...)` | Resolve + register a string output in one call. |
| `ResolveUInt(id)` | Resolve an integer output for later use (multi-use fields or array loops). |
| `ResolveStr(id)` | Resolve a string output for later use. |
| `RegisterUInt(output, v => ...)` | Register a pre-resolved integer output. |
| `RegisterStr(output, s => ...)` | Register a pre-resolved string output. |
| `RegisterLight(id, v => ...)` | Like `RegisterUInt`, but skipped automatically when the user has **Disable Lighting Management** turned on. Use for brightness knobs and cockpit light controls. |
| `RegisterLight(id, (ctrl, v) => ...)` | Same, but passes the resolved `DCSBIOSOutput` as `ctrl` so you can read `ctrl.MaxValue` inside the handler. |
| `RegisterLight(output, v => ...)` | Same, for a pre-resolved output. |
| `RegisterRaw(address, v => ...)` | Low-level handler for raw bitfield registers when named DCS-BIOS outputs are unavailable or have incorrect mask/shift definitions (M-2000C uses this). `v` is the raw unmasked 16-bit register value; apply bitmasks manually. Also handles the address whitelist registration required by the protocol parser — no extra setup needed. |
| `GetCompositor(DEFAULT_PAGE).Line(n)...` | Write a CDU line (`.Green()`, `.White()`, `.WriteLine(...)`, ...). |
| `SetCduLeds(fail:, fm1:, fm2:, fm:, ind:, rdy:, exec:)` | Set CDU status LEDs. STATUS, MCDU, MENU, CALL/DSPY, MSG and OFST are not in it: they light from user bindings only. |
| `SetCduDisplayBrightnessPercent` / `SetCduBacklightBrightnessPercent` / `SetCduLedBrightnessPercent` | CDU brightness (0-100). |
| `FlightDeck` | Semantic front-panel state — see table below. |
| `HasCdu`, `CduDevice` | Whether a CDU is connected / the underlying device. |

#### FlightDeck properties

Populate these in `RegisterFrontpanelControls()`. Renderers read whatever properties their device can display; leave anything your aircraft does not provide as `null`.

| Property | Type | Meaning |
|----------|------|---------|
| `Speed`, `Heading`, `Altitude`, `VerticalSpeed` | `int?` | Indicated airspeed (kt), heading (°), altitude (ft), vertical speed (ft/min). |
| `FlightPathAngle` | `int?` | Selected flight path angle in tenths of a degree, shown instead of `VerticalSpeed`. |
| `Mach` | `int?` | Mach number in hundredths, shown instead of `Speed` once C/O or SPD/MACH is pressed. `RegisterActualValues()` provides it. |
| `PltCourse`, `CplCourse` | `int?` | Pilot and copilot selected course (°), shown on the PAP3. |
| `BaroPressure` | `int?` | Barometric pressure in inHg × 100 (e.g. 2992 = 29.92 inHg) or whole hPa (e.g. 1013). |
| `GearLeftDown`, `GearNoseDown`, `GearRightDown` | `bool?` | Gear down-and-locked indicators. |
| `GearWarning` | `bool?` | Gear handle red warning light. |
| `ClockUtcTime` | `string?` | UTC time as `"HHMMSS"` (e.g. `"123456"` = 12:34:56). |
| `ClockChrono` | `string?` | Chronograph as `"MMSS"` (e.g. `"0145"` = 1 min 45 s). |
| `ClockElapsedTime` | `string?` | Elapsed time as `"HHMM"` (e.g. `"0012"` = 12 min). |
| `RadioPanel` | `RadioPanelState?` | Active/standby frequencies and key handling for the RMP32 (see the UH-1H and the F-14B). |
| `DataEntryDisplay` | `DataEntryDisplayState?` | The five lines of the F-16C's DED, their formats and brightness, shown on the ICP. |
| `UpFrontController` | `UpFrontControllerState?` | The F/A-18C's UFC: scratchpad, option windows and cues, COMM channels and brightness, shown on the UFC 2. |
| `ConsoleBrightness` | `byte?` | Cockpit console backlight, 0–255. |
| `SegmentBrightnessPercent` | `int` | 7-segment display brightness, 0–100 (default 100). |

### Add or Fix a Translation

The app's UI strings live in WinUI `.resw` resource files, one folder per language, under `Strings/`:

```
Strings/en-us/Resources.resw   (English — source of truth for keys)
Strings/fr-fr/Resources.resw   (French)
Strings/de-de/Resources.resw   (German)
Strings/es-es/Resources.resw   (Spanish)
```

Every `<data name="KeyName">` entry has the same `name` across all languages; only the `<value>` text differs. Strings are looked up at runtime through `Common/Strings.cs` (`Strings.Get("KeyName")`), not standard XAML `x:Uid` — this is intentional, see the comment at the top of that file.

#### Fix an existing translation
1. Open the `Resources.resw` for the language you want to fix (e.g. `Strings/fr-fr/Resources.resw`).
2. Find the `<data name="...">` entry and edit its `<value>` text. Leave the `name` attribute untouched — it's the lookup key shared across all languages.
3. Run the app and use the language toggle button (top-right, cycles System → your Windows language → the other supported languages) to switch to the language you edited, then check the affected screen.

#### Add a new language
Adding a language touches a handful of small, well-isolated spots:
1. **New resource file:** copy `Strings/en-us/Resources.resw` to `Strings/<locale>/Resources.resw` (e.g. `Strings/it-it/`) and translate every `<value>`, keeping all `name` keys identical to the English file.
2. **Enum:** add a member to `LanguagePreference` in `Config/LanguagePreference.cs`.
3. **Detection:** add it to `LanguageDetector.SupportedLanguages` and to the two-letter mapping in `LanguageDetector.MatchLanguage` in `Common/LanguageDetector.cs`.
4. **Resource context:** add the enum → locale-tag mapping (e.g. `"it-IT"`) in the `switch` inside `Strings.BuildContext()` in `Common/Strings.cs`.
5. **Toggle UI:** add the short code (e.g. `"IT"`) and tooltip case in `MainWindow.xaml.cs` (`UpdateLanguageToggleIcon`, near the existing `LanguagePreference.French => "FR"` cases). The tooltip needs a matching `LanguageTooltip_<Language>` key added to **every** `Resources.resw`, including the new one.

No csproj changes are needed — `.resw` files under `Strings/` are picked up automatically by the build.

### 4. Test Your Changes
Automated tests (xUnit, in `Tests/`) cover the logic that needs neither DCS nor a device: registry, LED mapping, fonts, configuration, parsing. They run on every push, except for documentation-only changes. Run them before opening a pull request, from Visual Studio's Test Explorer (platform **x64**) or from a Developer PowerShell:

```powershell
msbuild Tests/WCtrlDcsBiosBridge.Tests.csproj /restore /p:Platform=x64 /p:Configuration=Release /p:RuntimeIdentifier=win-x64
dotnet test Tests/WCtrlDcsBiosBridge.Tests.csproj --no-build --configuration Release -p:Platform=x64 -p:RuntimeIdentifier=win-x64
```

`dotnet test` without `--no-build` fails, because the dotnet SDK cannot build the WinUI project.

- Add tests for any logic you add or change.
- What the tests cannot cover is the physical device: check displays, LEDs and keys in DCS on your hardware, and say in the pull request what you could not check.
- Review your code for any errors or typos.

### 5. Commit & Push
- Commit your changes with a clear message:

  ```bash
  git commit -m "Description of my changes"
  ```
- Push your changes to your forked repository:
  ```bash
  git push origin my-feature-branch
  ```

### 6. Create a Pull Request
- Go to the original repository where you want to merge your changes.
- Click on "New Pull Request".
- Select your branch with the changes and create the pull request.
- Provide a clear description of the changes and why they are needed.

---

## 📝 Guidelines

- Please ensure your code adheres to the existing code style and conventions. (any improvements are welcome)
- Write clear, concise commit messages.
- Keep your changes focused on one issue or feature.

---

## ❓ FAQ

**Q: What if I found a bug?**  
A: Please check if the bug is already reported. If not, feel free to open a new issue with steps to reproduce the bug.

**Q: Can I contribute to the documentation?**  
A: Absolutely! We welcome documentation improvements. You can follow the same process: fork, clone, branch, and contribute.

**Q: How do I know if my changes are acceptable?**  
A: Follow the coding standards of the project, test your changes, and ensure your changes are meaningful and well-explained.

---

Thank you for considering contributing to our project! Your help is greatly appreciated. If you have any questions, feel free to ask in the discussions or issues section.
