# Dice

A 3D dice roller for the [Kode Dot](https://kode.diy). Pick your dice, shake, and read the roll.

<p align="center">
  <img src="appdata/screenshots/1.png" alt="One d6 turning slowly, with the hint: Shake, tap or press blue" width="24%">
  <img src="appdata/screenshots/2.png" alt="Ten blue d20 tumbling across the tray" width="24%">
  <img src="appdata/screenshots/3.png" alt="Ten rolled d20 with their total" width="24%">
  <img src="appdata/screenshots/4.png" alt="Three d12, locked" width="24%">
</p>

## What it does

- **Real dice.** d4, d6, d8, d10, d12 and d20, up to ten at once, drawn as solid 3D shapes on a tray, with the total underneath.
- **Shake to roll.** The dice tumble, rattle and bounce for as long as you shake, and land when you stop. Harder shakes are louder and rattle more, and the vibration builds up the longer you go.
- **Or touch them.** Tap the dice, or press the blue button, for a quick roll. Hold either and they keep rolling until you let go.
- **Lock a result.** Press red and nothing changes it until you press red again, so you can pass the Dot around.
- **Fair.** The chip's hardware random number generator picks every result, with each face equally likely. The tumbling is only for show.

## Controls

| Control | What it does |
|---|---|
| Shake | Roll until you stop |
| Blue button, or a finger on the dice | Roll while held, land on release |
| Red button, short press | Lock or unlock the result |
| D-pad up / down, or + / - (hold to repeat) | More or fewer dice |
| D-pad left / right, or the arrows | Change the type of die |
| Red + D-pad left, held for 2 seconds | Back to KodeOS |

A green ring marks the best possible roll, a red ring the worst.

## Not there yet

- One type of die per roll: no mixed dice, modifiers or history.
- The speaker takes about 1.5 seconds to wake up, so a roll right after opening the app may be silent.

---

## Building

You need ESP-IDF v6.1. The Kode SDK is pinned in `main/idf_component.yml` and downloaded by the first build.

```bash
idf.py build
```

## Installing

Connect the Kode Dot with a USB cable that carries data, then:

```bash
idf.py -p PORT flash
```

The port is `/dev/ttyACM*` on Linux, `/dev/cu.usbmodem*` on macOS and `COM*` on Windows. The app goes to KodeOS's app mailbox, and KodeOS installs and opens it. Never run `idf.py erase-flash`: it erases KodeOS.

## Testing

The dice, shake detection, 3D drawing, motion and sound are plain C and are tested on a computer, with no Kode Dot or ESP-IDF:

```bash
./test/run.sh
```

## Licence

GPL-3.0-or-later: see `LICENSE` and `NOTICE.md`. Built with the [Kode SDK](https://github.com/kodediy/kode-sdk) and started from Kode's [app template](https://github.com/kodediy/kode-app-template). This is an independent app, not made or endorsed by Kode.
