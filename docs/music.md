# Music

Three ways to have music, and how to put recorded music on the card.

| | sounds from | costs | good for |
|---|---|---|---|
| the sound chip | the console, every board | almost nothing: a few writes a frame | games, effects over it |
| a recording | the UVMC2's jack, USB headphones; on a PiTrex a Bluetooth speaker or the console's own | 16 KB of card a second, and PSRAM | films, title screens, songs with voice |
| both | | | effects on the chip over a recorded track |

For the chip, write a `.vmus` (Vectrex Studio has an editor, and a converter from MIDI) and play it
with `vpy_play_music` / `PLAY_MUSIC`.

## A song made for the picture

`tools/anim/make_song.py` asks a music model (ElevenLabs') for a song in **sections of known
length**. That is what makes it useful here: the cuts of an animation, the phases of a boss, the
waves of a level can be planned on the bars before there is any sound.

You need an account with them, and its API key in the environment:

```sh
export ELEVENLABS_API_KEY=...       # never in a file of the project, never in a repository
```

**1. Choose the tempo and count bars.** A section's length is `bars * beats * 60 / BPM`. Eight bars
of 4/4 at 140 BPM: 13.714 s. The service takes sections of 3 to 120 s and songs of up to 10 minutes.

**2. Write the song** as a JSON file:

```json
{ "bpm": 140, "beats": 4, "bars": 8,
  "base": ["140 BPM", "A minor", "fast melancholic trance", "clear solo female vocal",
           "four-on-the-floor kick", "rolling synth bass", "chiptune arpeggio", "polished production"],
  "sections": [
    {"text": "[Intro] {music box alone, a single line of melody}",
     "styles": ["solo music box", "sparse", "no drums"]},
    {"text": "[Verse 1]\nA first line to be sung\nAnd a second", "styles": ["tight rhythmic vocal"]},
    {"text": "[Chorus]\nThe line they will remember", "styles": ["soaring melody", "full chords"]},
    {"text": "[Outro] {music box alone, the last note left ringing}", "styles": ["ending"]} ] }
```

* `[Section]` names come first; `{braces}` are directions, not lyrics; the rest is sung, in almost
  any language, and languages can be mixed.
* The first section decides the song: give it six or seven styles (`base` is added to it). The
  others only say what changes.
* Write styles in English and be concrete: instruments, tempo, key, how the voice is.
* Ask for contrast on purpose. "near silence", "no drums", "biggest section" are what keep sixteen
  equal sections from sounding like one.

**3. Check the plan, then ask for it:**

```sh
tools/anim/make_song.py song.json song.mp3 --dry     # where each section starts; asks for nothing
tools/anim/make_song.py song.json song.mp3           # costs credits, every time
```

Keep `song.json` with the project: it is the source. Keep the `.mp3` too: asking again with the same
file gives another song. Read the service's terms for what your plan allows you to publish, and
write your own lyrics.

**4. Listen for where the bars really are.** Section lengths are kept, but a first beat can come a
few hundredths late. If the cuts feel off, shift the animation's clock by a constant, not the cuts.

## Any recording, onto the card

`audio2jack.py`, in the [Vectrex Studio](https://github.com/tullulah/vectrex-pseudo-python)
repository (`tools/audio2jack/`), converts anything `ffmpeg` reads:

```sh
audio2jack.py song.mp3 SONG.PCM --preview preview.wav    # and listen to preview.wav
audio2jack.py theme.mp3 THEME.PCM --loop 4.5             # after its end, again from 4.5 s
```

* It is 4-bit ADPCM, at 32 kHz unless `--rate` says less: 16 KB a second, about 1 MB a minute.
* The name is 8.3, at most eight letters or digits.
* A track is read into the cartridge's PSRAM: up to 5 MB in a program with no pack of recorded
  effects, 3 MB with one. At 32 kHz that is about 5 minutes 20, or 3 minutes 15.
* The `.PCM` goes in the game's folder on the card (`SONGDIR/SONG.PCM`), or in the package's
  `gamedata/` ([uvp.md](uvp.md)).

Play it from VPy with the jukebox: `JUKEBOX_DIR("SONGDIR")` once, then `MUSIC_TRACK("SONG")` every
frame. `MUSIC_VOLUME`, `SFX_SAMPLE` and the rest are in the VPy manual.

From C, the jack takes samples: `uvm2_jack_init()`, then each frame write
`uvm2_jack_space()` of them with `uvm2_jack_write` (mono) or `uvm2_jack_write_lr`, 16 bits at 32 kHz.
`uvm2_jack_queued()` says how many are still to be heard, which a picture that follows the music
must subtract.

## Where it comes out

On a UVMC2, the cartridge's jack, or USB headphones in its USB-C port, which take over while they
are plugged in. On a PiTrex, a Bluetooth speaker if the menu has one connected, otherwise the
console's own speaker ([pitrex.md](pitrex.md)). The game's code is the same.

**A UVMC2 playing on the console's speaker plays the chip only.** Music that matters in a game needs
a chip version as well, or the game is silent for whoever has nothing in the jack.
