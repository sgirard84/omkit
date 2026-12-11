# LIVEND: Live ND32 and Live ND64

LIVEND (version 1.0, needs core API 22) adds two steps to the camera's **Live ND** (Shooting Menu 2,
Computational Modes, Live ND Shooting): **ND32 (5 EV)** and **ND64 (6 EV)**, above the camera's own ND2 to ND16. The
camera's firmware already has their names and settings; LIVEND makes them selectable and gives the exposure their
steps.

> **Status: experimental.** The menu changes were tested in the emulator, with the same data written by hand. LIVEND
> itself has not run yet, in the emulator or on a camera, and the emulator does not run Live ND shooting. LIVEND is
> not in the card bundle.

## 1. Getting started

1. Build it (`make -C OMKit/src/modules MOD=livend VERSION=1.0`) and copy `LIVEND.OMM` to `OMKIT\MODULES\` on the card.
2. In `OMKIT.INI` ([../../config.md](../../config.md)) add it to `[modules]`:

   ```ini
   [modules]
   enabled = on
   LIVEND = on
   ```

3. Switch the camera off and on.

## 2. On the camera

| Where | What changes |
|---|---|
| Shooting Menu 2, Computational Modes, Live ND Shooting, **ND Number** | the popup lists ND2 to **ND64 (6EV)**, in place of ND2 to ND16 |
| Custom Menu, **CP Button Settings** | two more rows, **Live ND Shooting: ND32 (5EV)** and **ND64 (6EV)**, to put these steps in the CP button's cycle |
| shooting with Live ND On | the exposure takes 5 or 6 EV for ND32 or ND64; the camera combines 32 or 64 frames |

The names in the menus are the camera's own, in every language.

## 3. Settings

Section `[LIVEND]` in `OMKIT.INI`:

| Key | Default | Effect |
|---|---|---|
| `max` | `64` | the highest step: `64` adds ND32 and ND64, `32` adds ND32 only |

## 4. Before you remove the card

The camera keeps the ND Number you chose. When the camera starts without OMKit while ND32 or ND64 is chosen:

- the ND Number popup shows an empty row;
- Live ND shoots without ND.

**Choose ND16 or less before you start the camera without the OMKit card.** The same applies to the CP button: take
ND32 and ND64 out of its cycle in CP Button Settings.

## 5. What is not known yet

These points need a test on a camera:

- the exposure and the image at ND32 and ND64: the OM-5 Mark II has 3 frame buffers for Live ND where the OM-1 has 6;
- the live view simulation (Live ND Shooting, LV Simulation) at ND32 and ND64;
- the Live ND sign on the shooting screen and the EXIF data of the shots;
- the CP button's cycle through ND32 and ND64.

How it works in the firmware: `src/platform/om5m2/fw1100/nddrv.c`. The API: [../../sdk.md](../../sdk.md) section 4.13b.
