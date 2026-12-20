#!/usr/bin/env python3
"""make_song.py SONG.json OUT.mp3 [--dry] -- a song whose sections fall on the bars, asked of
ElevenLabs' music model. docs/music.md is the method.

SONG.json says the tempo and the sections; each section is a whole number of bars, so the length of
every one is known before the song exists, and an animation can be cut on them:

    { "bpm": 140, "beats": 4, "bars": 8,
      "base": ["140 BPM", "A minor", "fast trance", "chiptune arpeggio"],
      "sections": [
        {"text": "[Intro] {music box alone}", "styles": ["solo music box", "no drums"]},
        {"text": "[Verse 1]\\nFirst line\\nSecond line", "styles": ["tight rhythmic vocal"]},
        {"text": "[Outro] {the last note left ringing}", "styles": ["ending"], "bars": 4} ] }

"base" goes with the first section's styles: it sets the song's tone. "bars" in a section replaces
the song's. Prints where each section starts; --dry stops there and asks for nothing.

THE KEY comes from the environment, ELEVENLABS_API_KEY, and nowhere else: not from this file, not
from SONG.json, and never in a repository. EVERY RUN COSTS CREDITS, also one whose song is the same:
keep the .mp3 you like, it cannot be made again."""
import argparse
import json
import os
import sys
import urllib.error
import urllib.request

URL = 'https://api.elevenlabs.io/v1/music?output_format=mp3_44100_128'
MODEL = 'music_v2_5'
CHUNK_MS = (3000, 120000)           # the service's limits for one section (its documentation, 2026-12)
SONG_MS = 600000
TIMEOUT = 600                       # seconds; a four-minute song takes a few minutes to come


def plan(song):
    beat = 60000 / song['bpm']
    chunks = []
    for i, s in enumerate(song['sections']):
        ms = round(s.get('bars', song.get('bars', 8)) * song.get('beats', 4) * beat)
        if not CHUNK_MS[0] <= ms <= CHUNK_MS[1]:
            sys.exit('section %d is %d ms long: %d to %d' % ((i + 1, ms) + CHUNK_MS))
        chunks.append({'text': s['text'], 'duration_ms': ms, 'context_adherence': 'high',
                       'positive_styles': (song.get('base', []) if i == 0 else []) + s.get('styles', []),
                       'negative_styles': s.get('not', [])})
    total = sum(c['duration_ms'] for c in chunks)
    if total > SONG_MS:
        sys.exit('the song is %d s long: at most %d' % (total // 1000, SONG_MS // 1000))
    return chunks


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('song')
    a.add_argument('out')
    a.add_argument('--dry', action='store_true', help='print the sections and stop')
    a = a.parse_args()
    with open(a.song, encoding='utf-8') as f:
        chunks = plan(json.load(f))
    at = 0
    for c in chunks:
        print('%7.2f s  %6.2f s  %s' % (at / 1000, c['duration_ms'] / 1000, c['text'].splitlines()[0]))
        at += c['duration_ms']
    print('%7.2f s  in all' % (at / 1000))
    if a.dry:
        return
    key = os.environ.get('ELEVENLABS_API_KEY')
    if not key:
        sys.exit('ELEVENLABS_API_KEY is not in the environment')
    request = urllib.request.Request(URL, json.dumps({'composition_plan': {'chunks': chunks}, 'model_id': MODEL}).encode(),
                                     {'xi-api-key': key, 'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(request, timeout=TIMEOUT) as r:
            audio = r.read()
    except urllib.error.HTTPError as e:
        sys.exit('%d %s' % (e.code, e.read()[:1500].decode(errors='replace')))
    with open(a.out, 'wb') as f:
        f.write(audio)
    print('%s: %d KB' % (a.out, len(audio) // 1024))


if __name__ == '__main__':
    main()
