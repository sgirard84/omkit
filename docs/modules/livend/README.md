# LIVEND: Live ND32 and Live ND64

LIVEND (version 1.0, needs core API 22) adds two steps to the camera's **Live ND** (Shooting Menu 2,
Computational Modes, Live ND Shooting): **ND32 (5 EV)** and **ND64 (6 EV)**, above the camera's own ND2 to ND16. The
camera's firmware already has their names and settings; LIVEND makes them selectable and gives the exposure their
steps.

> **Status: experimental.** ND32 and ND64 were used on a camera with the 0.4.0 test release: the menus, the CP button
> and the exposure work. The ND32 and ND64 signs of the CP button's strip and of the shooting screen came after that test
> and were checked in the emulator only.

## 1. Getting started

With an OMKit release (or the card bundle, `make -C OMKit card`) there is nothing to do: the card's `OMKIT` folder has
`MODULES\LIVEND.OMM`, and its `OMKIT.INI` already has `LIVEND = on`. To turn it off, set `LIVEND = off`.

On a card put together by hand:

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
| the CP button's strip (hold the CP button and turn a dial) | the cells **ND32** and **ND64** after ND16 |
| the shooting screen with Live ND On | the sign **ND32** or **ND64** in front of **-LV** |
| shooting with Live ND On | the exposure takes 5 or 6 EV for ND32 or ND64; the camera combines 32 or 64 frames |

The names in the menus are the camera's own, in every language. The camera has no picture for the signs ND32 and ND64:
LIVEND puts them together when the camera starts, from the camera's own pictures of ND2 to ND16, in the same font.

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

- the image at ND32 and ND64 over many shots: the OM-5 Mark II has 3 frame buffers for Live ND where the OM-1 has 6;
- the live view simulation (Live ND Shooting, LV Simulation) at ND32 and ND64;
- the EXIF data of the shots;
- the signs ND32 and ND64 of the CP button's strip and of the shooting screen, on the camera.

How it works in the firmware: `src/platform/om5m2/fw1100/nddrv.c`. The API: [../../sdk.md](../../sdk.md) section 4.13b.
