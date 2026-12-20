# mpegmech

English | [简体中文](README.md)

> **PS / TS container** muxing and demuxing (C++17, zero external dependencies).
> Key difference: **input may be split arbitrarily** — feed in whatever chunk sizes you have; no 188-byte alignment required,
> no need to land on PES boundaries, and no need for a complete frame.

---

## Why Build Another One

Existing implementations all push the "alignment" burden onto the caller in their entry contracts:

| | Problem |
|---|---|
| libmpeg `ts_demuxer_input` | `assert(188 == bytes); assert(0x47 == data[0]);` — `assert` is disabled in Release builds, so once the start is off by one byte it slices rigidly every 188 bytes: **PIDs are completely scrambled, with no error, no crash — just garbage output** |
| libmpeg `ps_demuxer_input` | Returns "how many bytes were consumed", so the caller must `memcpy` the leftover tail itself; if it misses or misplaces it, the stream stays permanently misaligned — again **without any error being reported** |
| ffmpeg | Tolerates it, but its size and dependencies make it unsuitable for embedded boards |

mpegmech folds all three concerns into the library: **internal buffering + a synchronous state machine + loss-of-sync recovery**.
`feed()` promises to consume everything; its return value only reports errors, not "how many bytes were consumed".

---

## Quick Start

### Demuxing: Container Stream → ES Frames

```cpp
#include <mpegmech/mpegmech.hpp>

using namespace mpegmech;

DemuxerConfig cfg;                          // Default: auto-detect PS / TS
std::error_code ec;

auto dx = Demuxer::create(
    cfg,
    [](const FrameInfo& fi, span<const std::uint8_t> es) {
        // fi.codec / fi.pts / fi.dts / fi.flags are already populated
        // es is AnnexB (H.26x) or ADTS (AAC); valid only inside this callback
        onFrame(fi, es);
    },
    [](const StreamInfo& si) {
        // A new stream appeared / codec changed; guaranteed to fire before the first frame of that stream
    },
    ec);

if (!dx) { /* ec explains why */ }

// Network receive: arbitrary chunk lengths, no alignment needed
while (auto n = sock.recv(buf, sizeof(buf))) {
    dx->feed(span<const std::uint8_t>(buf, n));
}
dx->flush();                                 // End of stream
```

### Muxing: ES Frames → Container Stream

```cpp
MuxerConfig cfg;                             // Default: TS
std::error_code ec;

auto mx = Muxer::create(cfg,
    [](span<const std::uint8_t> out) {
        // out can be sent directly: TS is a multiple of 188 bytes, PS is a complete pack
        sock.send(out.data(), out.size());
    },
    ec);

StreamConfig sc;
sc.codec = Codec::h264;
auto sid = mx->addStream(sc, ec);          // Returns the stream index on success, nullopt on failure
if (!sid) { /* ec explains why */ }

mx->write(*sid, FrameFlag::key, pts, dts, annexb_frame);   // One call per frame
mx->flush();
```

---

## Supported Scope

| Item | Content |
|---|---|
| Containers | MPEG-2 PS (including reading MPEG-1-compatible streams), MPEG-2 TS (single-program muxing, multi-program demuxing) |
| Video | H.264 / H.265 / H.266 / MPEG-4 / MPEG-2 / MPEG-1 / SVAC / AVS3 |
| Audio | AAC / MP3 / AC3 / EAC3 / G.711A / G.711U / G.722 / G.723 / G.729 / OPUS / SVAC |
| v1 priority | H.264 + H.265 + AAC + G.711A/U |
| Dependencies | C++17 standard library only |
| Platforms | Windows x64 (development), Linux aarch64 (target board) |

**Not included**: decoding/encoding, RTP packetization, RTSP signaling, transcoding, raw ES framing (muxing requires whole-frame input).

---

## Key Contracts

| Contract | Description |
|---|---|
| `feed()` consumes everything | Does not return the number of bytes consumed; any unframed tail is buffered internally by the library |
| Callbacks execute synchronously | Triggered on the `feed()` / `flush()` stack, serially, never concurrently; re-entrancy is not allowed inside callbacks |
| `payload` lifetime | Points to an internal library buffer; **invalidated after the callback returns** |
| One memcpy per frame | In TS, a frame is spread across multiple 188-byte packets and is physically non-contiguous, so zero-copy is not feasible |
| AAC frame boundaries | The demux TS path splits one PES into individual frames by ADTS `frame_length` (PTS advances by 1024 samples); the PS path uses PES boundaries |
| Threading model | A single object is not thread-safe; separate objects share no state |
| Error reporting | `std::error_code`, no exceptions |

---

## Building

```bash
cmake -S . -B build
cmake --build build --config Release

# Tests (each *.cpp is a standalone executable; you can also run ctest directly)
ctest --test-dir build --output-on-failure

# Examples / tools
cmake -S . -B build -DMPEGMECH_BUILD_EXAMPLES=ON
```

For cross-compilation (aarch64), see the header comment in `CMakeLists.txt`.

### Test Assets

Round-trip tests and split-invariance tests need a few raw-stream assets, searched for in the order
`$MPEGMECH_TEST_DATA` → `/tmp` → current directory. **If an asset is missing, the corresponding subsection is skipped automatically**
(it is never faked as a pass; the output prints "跳过"):

| File | Content |
|---|---|
| `test_h264_aud.h264` | Raw H.264 stream with AUD |
| `test_nob.h265` | Raw H.265 stream |
| `test.aac` | ADTS-wrapped AAC |
| `ff_av.ts` | TS produced by ffmpeg (verifies "can read streams from others"): `ffmpeg -y -f lavfi -i testsrc2=size=320x240:rate=25 -f lavfi -i sine=frequency=440:sample_rate=44100:duration=3 -t 3 -c:v libx264 -x264-params aud=1 -pix_fmt yuv420p -c:a aac -b:a 64k ff_av.ts` (note: muxing raw H.264 into TS with `-c copy` fails due to missing PTS) |

### Stability

```bash
mpegmech_soak --seconds 600 --mode both      # reuse: one Demuxer fed repeatedly + reset
                                             # churn: create/destroy every round
```

Prints one RSS line every 10 seconds. **Look at the shape of the curve, not the slope**: an initial climb followed by a plateau is normal;
only a sustained linear rise indicates a leak.

---

## Using in Other Projects (find_package)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
cmake --install build                  # default prefix: Linux /usr/local
```

Then:

```cmake
find_package(mpegmech REQUIRED)
target_link_libraries(app PRIVATE mpegmech::mpegmech)
```

The library has no external dependencies; installing it yields just `include/mpegmech/*.hpp` + `lib/libmpegmech.a` +
`lib/cmake/mpegmech/`, so a single `target_link_libraries` is enough — no `-I/-L/-l` flags needed.

---

## Documentation

- **High-Level Design**: [`doc/概要设计-20261031.md`](doc/概要设计-20261031.md)
  — positioning, architecture, synchronization algorithm, memory model, test strategy, risks and milestones

---

## License

MIT. See `NOTICE` for copyright notices of the reference implementations (this library is implemented according to the ISO/IEC 13818-1 standard and
does not copy third-party code; if third-party code is borrowed later, it will be declared file by file here).
