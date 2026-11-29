# Instructions for Claude Code

## Which Quansheng repository? Check before you start
The owner now works on the **UV-K5 V3 / UV-K1** radios only: the ones with a USB-C port that talks to a computer. Four repositories touch these radios, and it is easy to point a session at the wrong one.

| Repository | What it is | New work here? |
|---|---|---|
| `cdomotor-g/quansheng_alert_v3` | Firmware for the **V3 / UV-K1** (PY32F071 chip, bootloader 7.x, USB-C serial): the ALERT receiver app, its USB console (`docs/ALERT_SERIAL.md`) and the `TX` test-burst command. | **Yes: all radio firmware work goes here.** |
| `cdomotor-g/quansheng_alert` | Firmware for the **older** UV-K5 / K5(8) / K6 (DP32G030 chip, bootloader 2.x, no USB data). **Archived.** | No. Only if the owner says so. |
| `cdomotor-g/quansheng_alert_ALL` | The **front door**: the setup-guide website, the browser installer, and the firmware builds it collects every Monday from the two firmware repositories. Holds no firmware source. | Only for the guide, the installer or the downloads. |
| `cdomotor-g/MegaNet` (the Flood-Net app) | The **computer side**: drives a V3 radio over Web Serial (`quansheng.js`, `serial-radio.js`), builds its station table, and runs the send-and-check path test (`alert-test.js`, `alert-send.js`). | Anything that runs in the app. |

How they fit together: Flood-Net's station list becomes the radio's station table (`tools/alert/gen_stations.py` in v3, or an upload from Flood-Net over USB). Flood-Net's `quansheng.js` follows v3's `docs/ALERT_SERIAL.md`, so a change to the radio's console means a matching change in Flood-Net. quansheng_alert_ALL builds v3 every Monday and serves the installer.

**If a request seems to belong in a different repository, stop and ask.** Before changing anything, say in a line or two which repository the work seems to belong in and why, and ask the owner to confirm. For example: radio firmware work asked of `quansheng_alert` (archived, older radios) or of `quansheng_alert_ALL` (no firmware in it), or app work asked of a firmware repository. Do not quietly do the work somewhere else, and do not do it in the wrong place either.

## Atlas — this repo on the map of all the repos
- This repo is **`quansheng-v3`** on the Atlas (<https://cdomotor-g.github.io/atlas/>). How to work with the map — `atlas.json`, the repositories that rely on this one, asks, pins, status and blockers — is in the shared instructions (`shared/on-the-atlas.md` in the Atlas).
- **This repo has GitHub issues turned off**, so its drift check reports only (`issues: false`) and nobody can file an ask here: other repositories record asks for it in their own `atlas.json`. Check the Atlas panel's *Asks* when you start.

<!-- shared:start · written by tools/shared.mjs in cdomotor-g/atlas; the rules themselves live in its shared/ folder -->
## Shared instructions — loaded from the Atlas
The rules every one of my repositories shares live in one file in the Atlas: how to end a run (the run summary), pushing to `main`, plain words, private data, who clears what, and issue titles — <https://github.com/cdomotor-g/atlas/blob/main/shared/instructions.md>. This repository is on the Atlas map, so <https://github.com/cdomotor-g/atlas/blob/main/shared/on-the-atlas.md> holds as well.
`.claude/settings.json` loads them when a session starts. If they are not in front of you, fetch them before you reply (`curl -fsS https://raw.githubusercontent.com/cdomotor-g/atlas/main/shared/instructions.md`, and the same for `on-the-atlas.md`) and follow them. Where this file says something different, this file wins.
<!-- shared:end -->
