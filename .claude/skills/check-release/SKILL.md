---
name: check-release
description: Pre-release check of the bridge before the maintainer pushes a version tag.
disable-model-invocation: true
argument-hint: "[vX.Y.Z]"
---

# Pre-release check for $ARGUMENTS

Read-only: change nothing, never create or push a tag. A `v*` tag publishes a public release immediately (`draft: false`).

Report each item as OK, problem, or not checked, with the evidence:

1. **Tag**: `vX.Y[.Z]`, optionally `-suffix`. It is published as a prerelease only if the name contains `alpha`, `beta` or `rc`. It must not exist already.
2. **Tree**: clean, on the intended branch, in sync with its remote. Build on Push is green for this commit. It does not run for a push that only touches documentation: then check the latest commit that triggered it, and that only documentation changed since.
3. **Submodules**: each pinned commit is reachable from its remote's main branch. List library commits not yet picked up and say whether they matter.
4. **Export protocol**: `PROTOCOL_VERSION` in `Scripts/wctrl-export/wctrl-export.lua` equals `SupportedVersion` in `Services/SimExportReceiver.cs`. If the packet format changed since the last tag, both must have been raised.
5. **DCS-BIOS versions**: minimums agree between `README.md`, `.github/release-template.md` and the setup pages in `docs/`, and cover the controls added since the last tag.
6. **Release template**: still true for the aircraft that need the Lua script.
7. **Translations**: the four `Strings/*/Resources.resw` files have the same keys.
8. **Compatibility**: LED ids, aircraft `DisplayName`s and option names saved by users are unchanged since the last tag.
9. **Wiki**: if the wiki is cloned next to this repository (`../WCtrlDcsBiosBridge.wiki`), it is in sync with its remote and covers the user-visible changes since the last tag: aircraft, panels, options, required versions. If not, recommend `/update-wiki`.
10. **Security review** of the changes since the last tag.

End with go or no-go, the blocking items, a short user-facing summary of the changes, and the tag commands for the maintainer to run.
