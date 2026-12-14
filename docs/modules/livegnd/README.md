# LIVEGND: Live GND2 and Live GND4

LIVEGND (version 1.0, needs core API 23) gives the OM-5 Mark II a **Live GND**, a graduated ND filter made by the camera,
after the one of the OM-3. While the module is on, the CP button's strip has two more choices after the Live ND ones:
**GND 2** (1 EV) and **GND 4** (2 EV). With one of them, the part of the picture on one side of a line (the sky) keeps
the light of a Live ND shot, and the other side (the foreground) gets 1 or 2 EV more, with a soft transition between
them. The effect is in the JPEG and in the RAW. For now Live GND works in **S and M**, reached from a Live ND step
(section 2); P and A are planned. The camera's Live ND (ND2 to ND16, and LIVEND's ND32 and ND64) stays as it is.

> **Status: experimental.** GND2 shots in S were tried on the camera (OM-5 Mark II, firmware 1.1): the sky side as shot,
> the foreground +1 EV, a smooth transition, about 3.5 s of work after the exposure. GND4 is not tried yet. The line is
> set in `OMKIT.INI` only: no line on the live view yet, no dials.

## 1. Getting started

With an OMKit test release (or the card bundle, `make -C OMKit card`) the card's `OMKIT` folder has
`MODULES\LIVEGND.OMM`, and its `OMKIT.INI` has `LIVEGND = on`. To turn it off, set `LIVEGND = off`: GND 2 and GND 4
then leave the CP strip.

On a card put together by hand:

1. Build it (`make -C OMKit/src/modules MOD=livegnd VERSION=1.0`) and copy `LIVEGND.OMM` to `OMKIT\MODULES\` on the card.
2. In `OMKIT.INI` ([../../config.md](../../config.md)) add it to `[modules]`:

   ```ini
   [modules]
   enabled = on
   LIVEGND = on
   ```

3. Switch the camera off and on.

## 2. Taking a picture

1. Set the mode dial to S or M.
2. Hold the **CP button** and turn a dial through a **Live ND** step (ND2, for example) to **GND 2** or **GND 4** (after
   ND16, or after ND64 with LIVEND). The camera's Live ND must still be on when you reach GND: the camera sets its memory
   up for the shot only then. Coming from **Off** or another mode, OMKit leaves the shot a normal picture, and the log
   says so (section 4). The strip
   says "Live GND : GND2(1EV)" or "Live GND : GND4(2EV)". The two cells can be hidden or shown in **CP Button
   Settings**, as the other computational modes.
3. Set the line in `OMKIT.INI` (section 3) before you start the camera.
4. **Expose for the foreground at -1 EV (GND2) or -2 EV (GND4)**: with exposure compensation in S, or with the
   exposure meter at -1 or -2 in M. The camera meters the shot for the frames' mean, which is what the sky keeps; the
   foreground then gets the 1 or 2 EV back. Without the compensation the foreground comes out 1 or 2 EV too bright.
5. Shoot as with Live ND: a tripod, a subject that holds still. After the exposure the camera works about 3.5 s longer
   with the line across the middle (OMKit's merge and the gain on the picture's rows).

What happens: the camera takes 2 (GND2) or 4 (GND4) frames, each of 1/2 or 1/4 of the shutter time, as a Live ND2 or
ND4 shot; OMKit merges them into their mean - the sky's exposure, so it keeps the highlights one short frame keeps - and
multiplies the foreground's side by 2 or 4, which gives it the light of the whole shutter time.

The camera keeps Live GND's choice when LIVEGND is off or removed: choose **Off** (or a Live ND step) in the CP strip
first, or the camera stays in a computational mode that does nothing.

## 3. Settings

In `OMKIT.INI`, section `[LIVEGND]`:

| Key | Values | Default | Meaning |
|---|---|---|---|
| `position` | 0..100 | 50 | the line's height through the picture's centre, percent of the picture's height from the top |
| `angle` | -180..180 | 0 | the line turned clockwise, in degrees; at 0 the dark side (the sky) is above the line, at 180 below |
| `transition` | `soft`, `medium`, `hard` | `medium` | the width of the change from dark to bright: 50 %, 25 % or 6 % of the picture's height, with an S-curve |

```ini
[LIVEGND]
position = 40
angle = 0
transition = soft
```

## 4. The log

At each change of the mode dial or of the CP choice, one line says what OMKit sees, for example `live gnd: mode 5 (P3
A4 S5 M6), CP 9 (GND2 9, GND4 10), GND on (1), number 1, filter 72, Live ND on, step 1: GND2, 2 frames`. Without a
GND shot it ends with the reason, such as `no GND: the camera's Live ND off (reach GND from a Live ND step, S or M)`.

One line a shot, about 5 s after it ends: `live gnd: GND2 shot, 2 of 2 frames merged, the gain map on 2441 rows in
3426 ms, 2090 codes clipped (mean 517 lit, 405 dark; b5dd6200, merge)`. A warning says when rows could not be reached (the gain missing there) or when the merge
failed (the picture then holds the first frame alone, without the gain).

## 5. What is not there yet

- P and A, and S or M with the camera's Live ND off: the camera does not set its memory up for a Live ND shot then (a
  test shot in A came out in bands of garbage, and the camera froze after some).
- The line on the live view, and its position and angle with the dials (planned: the front dial up and down, the rear
  dial turns it). The live view shows no darkening; only the picture has it.
- The GND sign on the shooting screen (the camera has no picture for it).
- The strip's "Filter Type" (Soft, Medium, Hard): the camera shows it, but the transition comes from `OMKIT.INI`.
- Metering for GND: the exposure compensation of step 4 is by hand.
- GND8: not planned.
