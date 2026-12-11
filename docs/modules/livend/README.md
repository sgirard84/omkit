# LIVEND: Live ND32 and Live ND64

LIVEND (version 1.0, needs core API 22) adds two steps to the camera's **Live ND** (Shooting Menu 2,
Computational Modes, Live ND Shooting): **ND32 (5 EV)** and **ND64 (6 EV)**, above the camera's own ND2 to ND16. The
camera's firmware already has their names and settings; LIVEND makes them selectable and gives the exposure their
steps.

> **Status: experimental.** ND32 and ND64 were used on a camera with the 0.4.0 test release: the menus, the CP button
> and the exposure work. The ND32 and ND64 signs of the CP button's strip and of the shooting screen came after that test
> and were checked in the emulator only. The limit of 4 s (ND32) and 8 s (ND64) works on the camera: the aperture stops there.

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
| the shutter speed at ND32 or ND64 | **4 s at the longest with ND32, 8 s with ND64** (ND2 to ND16 keep 60 s) |

**Why ND32 and ND64 stop at 4 s and 8 s.** Each of the 32 or 64 frames may last 1/8 s at most. With longer frames
the OM-5 Mark II fails at the end of the shot, when it writes the picture: on the camera ND32 at 4 s worked and at 5 s
failed, ND64 at 8 s worked and at 10 s failed, with noise reduction on or off. ND16 at 60 s (16 frames of 3.75 s) works.
The OM-3, which has ND64 of its own, converts the shutter speeds the same way, but its image processor has twice the
Live ND buffers (6, the OM-5 Mark II 3). So LIVEND holds the frames at 1/8 s: the slowest speed the camera offers at ND32
is 4 s and at ND64 8 s, as 60 s is at ND16: in A mode the aperture stops where the shutter speed reaches the limit,
and a longer speed set before is shot at that limit. (The OM-3 gives ND32 frames of 2 s and ND64 frames of 1 s, 60 s in
all; the OM-5 Mark II firmware gives every step above ND8 the frames of ND16, 4 s.)

The names in the menus are the camera's own, in every language. The camera has no picture for the signs ND32 and ND64:
LIVEND puts them together when the camera starts, from the camera's own pictures of ND2 to ND16, in the same font.

## 3. Settings

Section `[LIVEND]` in `OMKIT.INI`:

| Key | Default | Effect |
|---|---|---|
| `max` | `64` | the highest step: `64` adds ND32 and ND64, `32` adds ND32 only |
| `probe` | `off` | for testing only. `log` writes each Live ND shot's frames and the camera's merge, with their times, to `CORE.LOG`. `merge` does the same, and from the second shot on, it also merges frames 1 and 2 once during the shot, as the 9th frame comes in. `group` (ND16 shots of 16 frames) merges the shot in two levels: frames 1–8 during the shot, frames 9–16 at the end, then the camera merges those two results instead of the 16 frames. `chain` does the same in a way that never writes a merge's result over one of its own frames. `takeover` makes the whole merge itself, 4 frames at a time, and gives each frame's buffer back to the camera once merged, so that ND32 and ND64 keep all their frames; it starts from the second shot after you turn the camera on. In `merge`, `group`, `chain` and `takeover`, a shot may come out different or fail. |

## 4. Before you remove the card

The camera keeps the ND Number you chose. When the camera starts without OMKit while ND32 or ND64 is chosen:

- the ND Number popup shows an empty row;
- Live ND shoots without ND.

**Choose ND16 or less before you start the camera without the OMKit card.** The same applies to the CP button: take
ND32 and ND64 out of its cycle in CP Button Settings.

## 5. What is not known yet

These points need a test on a camera:

- the image at ND32 and ND64 over many shots: the OM-5 Mark II has 3 frame buffers for Live ND where the OM-1 and the
  OM-3 have 6;
- what the camera shows at ND32 and ND64 when a longer shutter speed was set before;
- the live view simulation (Live ND Shooting, LV Simulation) at ND32 and ND64;
- the EXIF data of the shots;
- the signs ND32 and ND64 of the CP button's strip and of the shooting screen, on the camera.

How it works in the firmware: `src/platform/om5m2/fw1100/nddrv.c`. The API: [../../sdk.md](../../sdk.md) section 4.13b.
