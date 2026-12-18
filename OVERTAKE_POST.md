# TrueWake – Dirty Air & Slipstream for Assetto Corsa

Following another car in AC has always felt a bit flat. You get a small draft on the straights, and that's about all. TrueWake is a CSP app that tries to make following closely feel more like it does in real racing.

When you sit behind someone, your front end goes light in fast corners, the car starts to understeer, and you pick up a proper tow on the straights. Pull half a car width out and you'll feel one side of the front wing grip again before the other. The AI cars get the same treatment, so the car behind you is fighting your wake too.

It doesn't touch any car files. Everything lives in its own app folder, and you can switch it off in game at any time.

---

## What it does

- Front and rear downforce loss behind other cars, so the balance shifts and you get understeer in fast corners
- Slipstream drag reduction that fades with distance
- Wake that bends through corners and drifts with the car ahead, instead of a straight cone
- Left/right differences when you're on the edge of the wake
- Floor and diffuser loss for ground-effect cars, ride-height sensitivity, DRS
- Brake and radiator cooling drops when you sit in dirty air for a long time (engine damage only applies if you have damage turned on)
- Works on up to 24 cars at once, AI included
- Per-car aero data for 312 cars, and it learns the downforce level of any other car (including encrypted mods) after a corner or two
- Optional extras: wake audio, light FFB effect, wake radar, 3D wake visualizer, CSV telemetry logging

---

## Requirements

- Assetto Corsa (PC)
- Custom Shaders Patch 0.2.3 or newer (build 2144+)
- Content Manager is recommended
- Python 3 is only needed if you want to use the launcher to bake data for new mod cars. It isn't needed to play.

---

## Installation

**Easy way:**
1. Extract the zip anywhere.
2. Run `TrueWake_Launcher.bat` and press `1`.
   - It finds your AC folder in Steam automatically. If it can't, it'll ask you for the path and remember it.
3. Close the launcher and start AC. Nothing else needs to stay open.

**Manual way:**
Copy the `apps` and `extension` folders from inside `src` into your Assetto Corsa root folder (the one with `acs.exe`).

---

## First time in game

1. Start a Practice, Track Day or Race session. A race with AI is the best way to try it.
2. Open **TrueWake** from the app bar on the right.
3. Look at **Physics Status** at the top of the window:
   - **Active (333 Hz Physics Worker)**: you're good to go.
   - **Read-Only Telemetry (Physics Restricted)**: click **Enable Physics on This Track**, then restart the session once. You only have to do this once per track, and **Revert Track** undoes it.

You can leave AC's own slipstream setting as it is. TrueWake accounts for it so you don't get double slipstream.

---

## The app window

There are four tabs:

- **Live**: what's happening right now. Front/floor/rear downforce loss, slipstream, the car you're following, and the car behind you.
- **Tuning**: presets (Realistic, Mild, Strong) and sliders if you want the effect stronger or weaker.
- **Visuals & Car**: 3D wake view, heatmap, radar, and your car's aero info. You can also reset the learned aero for a car here.
- **Tests & Logs**: automatic test runs and the CSV telemetry logger. You don't need any of this to drive.

---

## Good to know

- **Online:** CSP blocks apps from changing physics on public servers, so TrueWake falls back to display only (HUD and radar still work, no forces). It's meant for single player and AI races.
- **Hotlaps:** CSP marks laps as invalid when an app adds forces. Untick **Inject Physics Forces** if you're going for a leaderboard time.
- **Performance:** it costs about 1–3 ms per frame with a full 24-car grid. If you're short on frames, turn off the GPU fluid shader and leave CSV logging off.
- **Storage:** around 9 MB installed. The learned car data is about 0.5 KB per car. Logs only get written when you record them.

---

## Uninstall

Run `uninstall.bat`, or press `9` in the launcher. It removes the TrueWake app folder and its two config files and leaves everything else alone.

---

## Feedback and bug reports

If something feels off on a particular car or track, let me know. Logs help a lot.

1. In the TrueWake window, go to **Tests & Logs** and click **Record CSV Telemetry**, then drive the part that feels wrong. Stop the recording when you're done.
2. Run `TrueWake_Launcher.bat` and press `L`. It zips your TrueWake logs into one file on your desktop (`TrueWake_Logs_<date>.zip`).
3. Upload the zip to Google Drive, Dropbox or WeTransfer and post the link in this thread.
4. Say which car and track you were on and what felt wrong.

If you'd rather do it by hand, the files are in `Documents\Assetto Corsa\logs\`: `truewake_telemetry.csv`, `truewake_multicar.csv` and `custom_shaders_patch.log`.

The CSP log includes your Windows username and install folder in file paths, so check it first if you care about that.
