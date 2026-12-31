# LED mapping

Every LED on a Winctrl front panel or CDU can follow any DCS-BIOS indicator of the aircraft
you fly.

Most aircraft already light some of them — the AGP32 gear lights, the CDU's master caution.
Those are the **built-in** defaults, and you can see them: open the LEDs tab and each row
shows the control it already follows, greyed out. Bind something of your own and it takes over
that LED; clear the row and the built-in comes back. The FCU/EFIS and PAP3 legends start empty
on most aircraft, because nothing in an A-10C means "AP1" — those light only once you say
what they should follow. Some aircraft are the exception and light part of them out of the box:

- the C-130J, [most of the PAP3](C-130J-Setup.md#pap3-lamps);
- the A-10C, [its autopilot mode](#the-a-10cs-autopilot-modes);
- the M-2000C, [its autopilot lamps](#the-m-2000cs-autopilot-lamps);
- the F-16C, [its autopilot switches](#the-f-16cs-autopilot-switches);
- the F-14B and F-14B(U), [their autopilot](#the-f-14bs-autopilot);
- the F/A-18C, [its autothrottle](#the-fa-18cs-autothrottle).

A built-in can watch more than one control: the F-14B's gear warning lights when any of three
OFF lights does, and shows as *PLT_GEAR_L_OFF_L +2*. A few are worked out in code instead —
the M-2000C reads its annunciators out of a lighting register, so there is no control to name
and the row says *built-in, from PCN light register* instead. Either way you can bind over them.

## Binding a LED

1. Open the **LEDs** tab.
2. Pick the **aircraft** and the **panel**.
3. On the LED you want, start typing in the DCS-BIOS control box — by name (`MASTER_CAUTION`)
   or by description ("master caution") — and pick from the list.
4. Restart the bridge. Bindings are read when the aircraft's listener starts, so the aircraft
   currently flying is read-only and shows an *in use* badge.

The box lists the module's **indicator lamps** — that is 95 of the A-10C's controls, 130 of the
F-16C's. Tick **Show all integer outputs** to reach everything else: switch positions, selectors,
gauges. String outputs (CDU lines, counters) are never listed: there is no on/off to read from
them.

A lamp is simply on or off. When you bind something with more than two positions, an operator
and a value appear next to it, so you can say *lit when the gear lever is ≥ 1*. The operators
are `≠`, `=`, `≥` and `≤`, and each one tests against the value beside it — `≠ 0`, the default,
is the plain "lit whenever it is not zero".

## What wins

A binding you make replaces the built-in behaviour of that LED, and only that LED. Bind the
AGP32's `GEAR 1 DOWN` to something else and the other gear lights keep working as before.

One built-in can drive several LEDs: a single gear-in-transit warning lights the AGP32's three
red UNLK triangles and the lever's red arrow together, which is why those four rows all name
the same control.

**Disable Lighting Management** (for SimApp Pro users) only hands the panels' three
backlights over to you: your bindings and the built-in defaults keep switching LEDs on and off.

## Panels and their LEDs

| Panel | LEDs |
|---|---|
| FCU / EFIS | LOC, AP1, AP2, A/THR, EXPED, APPR, and FD / LS / CSTR / WPT / VOR.D / NDB / ARPT on each side |
| PAP-3 | N1, SPEED, VNAV, LVL CHG, HDG SEL, LNAV, VOR LOC, APP, ALT HOLD, V/S, CMD A, CWS A, CMD B, CWS B, A/T ARM, FD (L), FD (R) |
| AGP-32 | the three gear DOWN and UNLK lights, GEAR DOWN (red), BRK FAN HOT / ON, the six AUTO BRK lights, TERR ON ND |
| MCDU | FM1, IND, RDY, STATUS, FM2 (the row above the screen), FAIL, MCDU, MENU, FM |
| PFP3N / PFP4 / PFP7 | CALL (DSPY on the PFP4 and PFP7), FAIL, MSG, OFST, EXEC |
| RMP-32 | SEL, and the triangle above VHF1, VHF2, VHF3, LOAD, HF1, HF2, AM, NAV, VOR, ILS, GLS, MLS, ADF |

The RMP-32 lights nothing on most aircraft until you bind it, with a few exceptions. On the
**F-14B** and **F-14B(U)**, the VHF1 or VHF2 triangle shows which radio the panel is on: the
pilot's ARC-159 or the RIO's ARC-182. The AM triangle is lit while the ARC-182 shown has its
AM/FM switch on AM. The **M-2000C** does the same for its V/UHF and UHF
radios, the **F/A-18C** for COMM 1 and COMM 2, and the **F-16C** for COM 1 and COM 2, plus
the ILS triangle while the panel shows the ILS. The **A-10C** lights VHF1, VHF2 or VHF3 for its
ARC-210, UHF and VHF FM, the ILS triangle, the AM triangle while the ARC-210 is on AM, and the
ADF triangle while the UHF or the VHF FM it shows is in ADF. On the **UH-1H**, the VHF1, VHF2 and
VHF3 triangles show which radio the intercom selector points at (FM, UHF and VHF AM, in the
selector's order), and the ADF or NAV triangle lights while the panel shows that radio.

On the **AH-64D**, the VHF1, VHF2, VHF3, HF1 or HF2 triangle shows which radio the panel is on: VHF,
UHF, FM1, FM2 or HF.

On the **A-10C**, **AH-64D**, **F-14B**, **F-14B(U)** and **UH-1H**, SEL is lit while the squelch of
the radio shown is on. The UH-1H's VHF AM never lights it: DCS-BIOS has no squelch switch for that radio.

The PDC-3, the ICP and the UFC 2 have no LEDs of their own and are not listed.

The editor lists the MCDU and the PFPs together, under **MCDU / PFP**; the lamps only a PFP
carries are tagged *(PFP)*.

## The A-10C's autopilot modes

| LASTE panel | PAP3 | FCU |
|---|---|---|
| mode switch on PATH | V/S | no dot |
| mode switch on ALT/HDG | HDG SEL | the dots beside the heading and the altitude |
| mode switch on ALT | ALT HOLD | the dot beside the altitude |
| EAC armed | A/T ARM | A/THR |

The FCU's dots are part of its display and cannot be bound.

These show the mode selected, not that the autopilot is flying: DCS-BIOS does not say whether it is
engaged, so CMD A and AP1 stay dark. The HUD shows it.

## The M-2000C's autopilot lamps

| Lamp of the autopilot panel | PAP3 | FCU |
|---|---|---|
| A, green: engaged | CMD A | AP1 |
| P, amber: on standby, the pilot has the stick | CWS A | — |
| ALT, green: altitude hold | ALT HOLD | the dot beside the altitude |
| ALT, green, of the displayed altitude mode | LVL CHG | — |
| L, green: following the localizer | VOR LOC | LOC |
| G, green: following the glide | APP | APPR |

The altitude shown on both panels is the one set on the autopilot's selector or, while that is at
zero, the altimeter's. The heading is the aircraft's own: DCS-BIOS has no selected one.

## The F-16C's autopilot switches

| Autopilot switches | PAP3 | FCU |
|---|---|---|
| PITCH away from A/P OFF | CMD A | AP1 |
| PITCH on ALT HOLD | ALT HOLD | the dot beside the altitude |
| ROLL on HDG SEL | HDG SEL | the dot beside the heading |
| ROLL on STRG SEL | LNAV | — |

The ROLL modes only light while PITCH is away from A/P OFF. The LEDs show where the switches are, not
what the aircraft does: they stay lit while the pilot overrides the autopilot. The heading shown is the aircraft's own:
DCS-BIOS has no selected one.

## The F-14B's autopilot

The same goes for the F-14B(U).

| Autopilot panel | PAP3 | FCU |
|---|---|---|
| ENGAGE | CMD A | AP1 |
| ALT | ALT HOLD | the dot beside the altitude |
| HDG | HDG SEL | the dot beside the heading |
| GT, once engaged | LNAV | — |

ALT lights as soon as its switch is on, even before the nosewheel steering button engages the mode.
HDG and GT only light while ENGAGE is on, and GT once the VDI's A/P REF light goes out. The heading
shown is the aircraft's own: the autopilot holds it, and does not follow the HSD's heading bug.

## The F/A-18C's autothrottle

A/T ARM on the PAP3 and A/THR on the FCU light while the HUD shows ATC. The autopilot modes stay dark:
DCS-BIOS only shows them through the UFC's option cues, while its A/P page is open. The heading shown
is the aircraft's own, and the airspeed, altitude and pressure setting are the standby instruments'.
The altitude can differ from the HUD's by about 100 ft: DCS-BIOS does not export that one.

## The file

Bindings live in `ledmappings.json`, next to the executable, apart from `useroptions.json` so
that a mapping can be shared as it stands — post the file, drop it in, restart.

```json
{
  "Version": 1,
  "Bindings": [
    {
      "Aircraft": "A-10C",
      "Device": "FcuEfis",
      "Led": "Ap1",
      "Control": "MASTER_CAUTION",
      "Op": "NotEquals",
      "Value": 0
    }
  ]
}
```

- `Aircraft` — the name as the app shows it (`A-10C`, `F/A-18C`, …).
- `Device` — `FcuEfis`, `Pap3`, `Agp32`, `Mcdu` or `Rmp32`.
- `Led` — the LED id, as the editor lists it.
- `Op` — `NotEquals` (the default, shown as `≠`), `Equals` (`=`), `AtLeast` (`≥`) or
  `AtMost` (`≤`). Each is tested against `Value`, so the default pair — `NotEquals` and 0 —
  is the ordinary "lit when not zero".

Only your own bindings are stored. The built-in defaults ship with the app, so an aircraft
whose defaults are fixed or extended in a later release picks them up without you touching
the file.

A file written for an older release, or for a module DCS-BIOS has since changed, still loads:
entries naming an aircraft, a LED or a control that no longer exists are skipped with a line in
`log.txt`, and everything else is applied. The `NotZero` operator of earlier releases is read as
`NotEquals`, which alongside the 0 those files carry is the same test.

That compatibility runs one way only. A file this release writes says `NotEquals`, which an
older build of the app does not know and will refuse to load.
