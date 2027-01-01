# The PiTrex: building for it, WiFi and Bluetooth

A PiTrex is a Raspberry Pi Zero in the cartridge slot, driving the console with no operating system.
The same game sources build for it as for the UVMC2. This page is how to set up its card, what the
radios do, and how to write a program that uses them.

| | first Pi Zero W | Pi Zero 2 W |
|---|---|---|
| cores | 1: the game and the drawing share it | 4: drawing has its own |
| build with | `PITREX_BOARD=zero1` | `PITREX_BOARD=zero2`, the default |
| WiFi (2.4 GHz) and Bluetooth | yes | yes |

A Pi Zero without the W has no radio. Everything else works.

## The card

The menu, the network and the programs are in
[github.com/tullulah/pitrex](https://github.com/tullulah/pitrex), which builds a whole card for both
boards:

```sh
git clone --recurse-submodules https://github.com/tullulah/pitrex.git
cd pitrex
(cd uvmc2-sdk && rustup target add arm-unknown-linux-gnueabihf armv7-unknown-linux-gnueabihf)
make PITREX_TOOLCHAIN=/path/to/gcc-arm-none-eabi-10.3/bin
```

It needs GCC 10.3 (Arm's gnu-rm 10.3-2021.10: the Pi's libraries are built with that one), Rust with
rustup, Python 3, make and curl. Copy what is **inside** `build/card/` to an empty FAT32 card.
`make zip` gives the same in one file.

On the card, `config/` has every setting, `roms/` the ROMs, and `gamedata/` (hidden) what each game
reads and saves. Games go at the top as [.uvp packages](uvp.md), and the menu installs them when it
starts.

## WiFi

1. On the card, copy `config/wifi.cfg.example` to `config/wifi.cfg` and put your network in it:

   ```
   ssid=My Network
   password=the password
   autoconnect=true
   ```

   It is kept as plain text: think of that before lending the card, or giving a copy of it away.
2. In the menu, **Settings > WiFi**. Button 4 connects or disconnects. Button 3 says whether it
   connects by itself when the console starts. Button 1 goes back.
3. When it is up, the screen shows the console's **address**, and the menu a WiFi sign in its corner.
   Two lines count what has been sent and received: if they move, the radio is alive.

Only 2.4 GHz networks: the chip of both boards has no other band. **Internet Radio** and
**Podcasts** use it, with lists you can change in `config/radio.cfg` and `config/podcasts.cfg`, one
line each: `name|address`.

### Sending a program without moving the card

With the console **in the menu** and connected:

```sh
cd pitrex/wifi/tools
python3 wifipush.py --save games/mygame.img <address> mygame.img     # writes it on the card
python3 wifipush.py --launch games/mygame.img <address>              # starts it
python3 wifilog.py 30                                                # what it says, for 30 s
```

* Wait for "written and verified", with the same CRC read back as sent, before launching. If it
  failed, what starts is the old version.
* Programs for the first Zero go in `piZero1/`, for the Zero 2 in `games/`.
* A package: `--save /mygame.uvp`, **with** the slash, and it is installed when the menu next
  starts.
* A launch sent while a game runs goes back to the menu. Launching the same path twice in a row does
  nothing, even though it answers "launching": it is taken for the same message again. Launch
  `menu` in between.
* `relanzar.sh <address> games/mygame.img` does the round trip: back to the menu, wait for the
  network, start it.

**Anyone on the network can do this.** There is no password: whoever reaches UDP port 6809 can write
on the card, start programs, and read and change the memory of the one running. Use it on a home
network you trust, and never forward that port.

## Bluetooth

**Settings > Bluetooth** has four lines; the stick chooses, button 4 acts.

| | |
|---|---|
| BLUETOOTH | on or off |
| CONTROLLERS | the list of controllers |
| AUDIO | the list of speakers and headphones |
| AUTO START | whether it is on when the console starts |

To pair something the first time:

1. Put it in pairing mode (on a DualSense, Create and PS held until the light flashes).
2. Open CONTROLLERS or AUDIO. While the list is open the console searches.
3. Choose it and press **4**. Button 2 chooses none, button 3 shows everything that was found,
   including what did not say what it is, and button 1 goes back.

It is remembered (up to six devices), and after that switching the device on is enough. A controller
nobody touches for ten minutes is let go, so that it does not run down its battery; press its button
to bring it back.

| it says | |
|---|---|
| WAITING FOR WIFI | the chip is shared and WiFi's part is not ready yet |
| NO PATCH FILE IN WIFI/ | the card lacks the chip's `.hcd` file; build the card again |
| PAIRING FAILED | it was not in pairing mode, or has another host connected |

`config/bt.cfg` holds the keys of your devices. Like `wifi.cfg`, do not share it.

**What works.** Controllers that speak Sony's format: it was written and tried with a PlayStation 5
DualSense. Another kind may pair and then do nothing; `wifilog.py` shows the reports it did not
understand, which is where to start adding one (`pad_report`, in `netmon/bt.c`). Speakers and
headphones: those with classic Bluetooth audio (A2DP, SBC), which is nearly all of them. **Bluetooth
LE** devices appear in the list marked LE and cannot be connected.

## In a game

### Keeping the radios on

By default a game takes the whole board and the menu switches the radio off before it starts. To
keep it, build with the monitor's client, which needs no change in the game's source:

```sh
make pitrex                       PITREX_WITH=<pitrex>/netmon/guest.mk PITREX_BM=<pitrex>/build/baremetal
make pitrex PITREX_BOARD=zero1    PITREX_WITH=<pitrex>/netmon/guest.mk PITREX_BM=<pitrex>/build/baremetal
```

The menu recognizes such an image and leaves WiFi and Bluetooth up.

### The controller

**It already works.** A Bluetooth controller arrives as the console's first controller: the left
stick or the directions are the stick, and the buttons are

| console | controller |
|---|---|
| 1 | west (square), L1 |
| 2 | north (triangle), L2 |
| 3 | south (cross), R2 |
| 4 | east (circle), R1 |

A game that wants all of it reads it directly, and says so, or each press would count twice:

```c
#ifdef UVM2_PITREX
#include "uvm2_pitrex_pad.h"
extern volatile int uvm2_pad_as_console;

static void read_pad(void)
{
    const struct uvm2_pitrex_pad *p = UVM2_PITREX_PAD;
    if (p->magic != UVM2_PITREX_PAD_MAGIC || p->on != 1) return;      /* none connected */
    uvm2_pad_as_console = 0;
    /* p->lx, ly, rx, ry: -128..127, right and DOWN positive. p->l2, r2: 0..255.
       p->buttons: UVM2_PAD_SOUTH, UVM2_PAD_START ... */
}
#endif
```

### The sound

Also already there. What a game sends to the jack (`uvm2_jack_write`, VPy's jukebox) comes out of
the Bluetooth speaker if there is one, in stereo, and otherwise of the **console's own speaker**,
through the sound chip, with less quality. `PITREX_SPEAKER=0` builds without that second way.

On the **first Pi Zero**, a game built with a version before v1.6.0 plays its recorded sound slow on the
console's speaker, though right over Bluetooth. Build it again with v1.6.0 or later.

What a game plays on the sound chip (`PLAY_MUSIC`, tones) comes out of the console. Only the menu
and the Vectrex emulator synthesize the chip for the speaker (`netmon/psg_bt.h`).

Bluetooth is late, around a tenth of a second in the console and more in the speaker. Music does not
mind. A picture that follows the music should ask `uvm2_jack_queued()`, or VPy's `JUKEBOX_POS`, and
not count frames.

### The network

`netmon/netmon_sock.h` in the PiTrex repository gives a program one connection to a server, and
`netaudio/` HTTP and HTTPS over it; the radio and the podcasts are the examples. `netlog()` sends a
line of text that `wifilog.py` prints.

## Building a game

A game that builds for the UVMC2 builds for a PiTrex with the same Makefile: `uvm2-sdk/uvm2.mk` has
the rules for both, and passes the game's sources and defines on without what is the cartridge's
alone.

```sh
export PITREX_BM=/path/to/pitrex/build/baremetal
export PITREX_TOOLCHAIN=/path/to/gcc-arm-none-eabi-10.3/bin
make pitrex                        # build_pitrex/mygame.img, for the Zero 2
make pitrex PITREX_BOARD=zero1     # build_pitrex1/mygame.img, for the first Zero
make uvp                           # every board in one package (docs/uvp.md)
```

A program for the PiTrex alone includes `pitrex/pitrex.mk` instead, and sets `UVM2_NAME`,
`UVM2_SRCS` and `PITREX_CFLAGS`.

| variable | |
|---|---|
| `PITREX_BM` | the baremetal tree: `build/baremetal` in the PiTrex repository once it has been built |
| `PITREX_TOOLCHAIN` | GCC 10.3's `bin` folder |
| `PITREX_CFLAGS` | the game's includes and defines, if they are not to be the cartridge's |
| `PITREX_V_API=1` | adds the `v_*` drawing API, which libvpy needs (through `uvm2.mk`, already on) |
| `PITREX_CMD_CAPACITY` | commands in a frame's list, if the game needs more here than on the UVMC2 |
| `PITREX_SPEAKER=0` | no jack sound on the console's speaker |
| `PITREX_REPORTS=1` | reports in `logs/` on the card; without it, only faults are written |
| `PITREX_WITH` | a makefile to add to the build, such as the monitor's client above |

The four buttons held together go back to the menu. Code for this board alone goes inside
`#ifdef UVM2_PITREX`.

**The first Zero has one core.** Everything the game computes and everything the beam draws come out
of the same 20 ms, so a game that is comfortable on the others may not fit: measure it there. The
SDK shows the last picture again while a late one is prepared, which keeps the screen steady when
the game runs slower.

A hidden-line 3D game can use the Zero 2's graphics unit: [pitrex-gpu.md](pitrex-gpu.md).

## If something is wrong

| | |
|---|---|
| the picture leans or text falls apart | calibrate: **Settings > Calibration**, once per console. On a Zero 2, again after moving a game to v1.6.0 if it comes out of place. Each Pi keeps its own values, on one card |
| the menu shows no address | the network's name and password, and that it is 2.4 GHz |
| a game has no WiFi or Bluetooth | it was built without `PITREX_WITH` |
| recorded sound is slow on the console's speaker, on the first Pi Zero | the game was built before v1.6.0: build it again |
| no sound at all | Settings > Sound is the menu's music only; check the speaker's connection, and try with it off |
| a game has no line in the menu | it must be installed from its `.uvp`, or have a line of its own in `vmmenu.base` |
| it stops on ERROR | `logs/` on the card has the fault |
