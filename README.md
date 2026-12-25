![Curls on the board, next to the list of his faces and moves](images/hero.png)

# Curls

A little guy with big hair who lives on a LOLIN S3 Mini Pro. He looks around, stretches, dances and has moods, all by himself. Curls is based on his maker.

**No phone needed.** Everything happens on the board. There's no Wi-Fi, no Bluetooth, no app and no account. Give him USB power and he gets on with his day.

### [Meet him and install him](https://nrico.github.io/curls/)

The page shows all 15 faces and 12 moves. Installing needs Chrome or Edge on a computer.

![Six moments: happy, dancing, thinking, surprised, cheering, sleepy](images/moments.webp)

## What he does

- **Shake him.** His hair has eleven curls on springs, and the camera jumps in close to watch them bounce.
- **Turn him.** Stand the board on any side. A motion sensor keeps his feet pointing down.
- **Leave him be.** His mood drifts between relaxed, cheerful, neutral and, now and then, suspicious. The colors behind him and the board's light follow it.

| Button | Tap | Hold |
|---|---|---|
| **Left** | Next move | Let him act on his own, or stop |
| **Middle** | Next face | A quick flicker of expression |
| **Right** | Close-up or whole body | Startle him |

He goes back to doing his own thing 45 seconds after you stop.

## The board

It runs on the LOLIN S3 Mini Pro, a small ESP32-S3 board with its own screen, three buttons, a light, a motion sensor and an infrared transmitter. There's nothing to wire. The maker has a page with [specs and pins](https://www.wemos.cc/en/latest/s3/s3_mini_pro.html), a [schematic](https://www.wemos.cc/en/latest/_static/files/sch_s3_mini_pro_v1.0.0.pdf) and [dimensions](https://www.wemos.cc/en/latest/_static/files/dim_s3_mini_pro_v1.0.0.pdf).

**Where to buy it:** [LOLIN on AliExpress](https://www.aliexpress.com/item/3256807173247391.html) (the maker's own "Buy it" link), [Bits4Bots on Tindie](https://www.tindie.com/products/bits4bots/s3-mini-pro-v100-lolin-wifi-bluetooth-iot/) or [HiTechChain](https://hitechchain.se/en/startsida/s3-mini-pro-v100-lolin-wifi-bluetooth-iot-board-based-esp32-s3fh4r2-tft-imu) in Sweden.

## Put it on your board

1. Plug the board into a computer with a USB-C cable that carries data. [Open the installer](https://nrico.github.io/curls/) in Chrome or Edge and press **Install**.
2. Choose **USB JTAG/serial debug unit** in the browser's list and press **Connect**. The install takes about a minute.
3. He appears and looks around. If the board shows a test card first, press any button on it while the card has **no red edge**.

These boards are sold with more than one kind of screen, and they look alike. The kind Curls was made on is recognized by itself. On any other you get test cards, and the wrong ones are black, scrambled or have a thin red edge. The board remembers your choice. To choose again, hold the right button while you plug the board in. Only the first kind has been tried on a real board with this project, so if none of the cards looks right, please open an issue.

Installing replaces whatever is on the board now. The page checks that it's the right kind of board first, and asks before replacing anything it doesn't recognize.

| If this happens | Do this |
|---|---|
| The board isn't in the list | Try another cable. Then unplug the board, hold the **left button** while you plug it back in, let go and press Install again. Afterwards, unplug it and plug it in once more. |
| "Another program is using the board" | Close any serial monitor or other tab that's connected to it. |
| The install stopped partway | Press Try again. An unfinished install can't harm the board. |
| The screen stays black | Unplug the board and plug it back in. |

## Build it yourself

With [PlatformIO](https://platformio.org/install/cli) and the board plugged in:

```bash
pio run -t upload
```

| Folder | What's in it |
|---|---|
| `src/` | The board side: screen, buttons, light and motion sensor |
| `lib/puppet/` | The character. He's a jointed puppet, drawn fresh for every frame, about 30 a second |
| `host/` | Runs him on a computer and saves frames, to try changes without a board |
| `tools/` | Turns the drawings into the data in `lib/puppet/` |
| `installer/` | The installer page's source. `python3 installer/build.py --compile` rebuilds `docs/` |
| `docs/` | The finished page, served by GitHub Pages |

<details>
<summary>Commands over USB</summary>

Open a serial monitor at 115200 and type a letter: `a` next move, `e` next face, `c` close-up, `h` shake his hair, `p` startle, `t` talk, `z` act on his own or stop, `1` to `8` choose a camera shot, `k` automatic camera. If he stands the wrong way round, hold the board upright and type `u`, then turn it a quarter turn so its right edge points down and type `r`.

</details>

## License

The code is under the [MIT license](LICENSE). **The character artwork isn't covered by it:** that's the picture data in `lib/puppet/` and the clips, so please don't reuse the character elsewhere. Other people's open-source work is listed in [THIRD-PARTY.md](THIRD-PARTY.md). This is a hobby project and isn't connected with WEMOS or LOLIN.
