---
name: update-wiki
description: Bring the GitHub wiki in line with the project after changes to the README, docs or supported aircraft and panels.
disable-model-invocation: true
argument-hint: "[page or topic]"
---

# Update the wiki

For the maintainer. If `$ARGUMENTS` names a page or topic, limit the work to it.

The wiki is a separate Git repository, usually cloned next to this one as `../WCtrlDcsBiosBridge.wiki` (branch `master`). If it is not there, ask where it is: do not clone it. Edit it directly on `master`. Never commit or push: the maintainer does.

## 1. Find what changed

1. Fetch both repositories. If the wiki has uncommitted changes or is behind its remote, say so and ask before editing.
2. Take the date of the last wiki commit (`git log -1 --format=%cI`) and list what reached this repository's `main` since then in `README.md`, `docs/`, `.github/release-template.md`, `Aircrafts/` and `Devices/Frontpanels/`.
3. That date is only a starting point: a wiki commit may have covered one topic and missed another. Also compare the facts below, whatever their date.

## 2. Compare

| Fact | Source | Wiki pages |
| --- | --- | --- |
| Supported aircraft and panels | `AircraftRegistry.All`, `FrontpanelAdapterFactory`, README | `Home`, `_Sidebar`, one page per aircraft |
| What each aircraft displays and lights | `docs/Aircraft.md`, its listener, `LedDefaults` | the aircraft's page |
| Requirements, DCS-BIOS versions, .NET version | README, `.github/release-template.md`, `WCtrlDcsBiosBridge.csproj` | `Installation`, `Home`, `Troubleshooting`, aircraft pages |
| LED mapping | `docs/LED-Mapping.md` | `LED-Mapping` |
| Lua export script | `docs/Export-Script-Setup.md`, `Services/SimExportReceiver.cs` | `Export-Script`, pages of the aircraft that need it |
| Option names and default keys | `Strings/en-us/Resources.resw`, `Config/UserOptions.cs` | every page that quotes them |

Search the whole wiki for the old wording: the same fact is often repeated on several pages. If the README or `docs/` disagree with the code, report it instead of copying the error.

## 3. Edit

- Change only what is wrong or missing. Keep each page's structure and tone.
- Quote the same DCS-BIOS versions as the README, on every page that mentions one.
- Prefer a link to a page in `docs/` over a copy of it. `Contributing` is only a link to `docs/CONTRIBUTING.md`: keep it that way.
- A new aircraft needs its own page, a row in `Home` and a line in `_Sidebar`.
- Keep each file's line endings: some pages are CRLF, others LF, and `Home` mixes both.
- Do not describe something that is not on `main` yet.

## Finish

Check that every `[[Page]]` link and every link to a file of this repository resolves. Then report the pages changed and why, what was left alone, and anything that has to be checked in DCS or on the hardware. Give the commit commands for the maintainer to run.
