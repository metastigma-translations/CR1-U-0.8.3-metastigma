External music replacements (CR1:U)

Put optional replacements in this folder. Use the original CR1 BGM resource name as the filename:

  bgm01, bgm02, bgm03, bgm04, bgm05, bgm06, bgm08, bgm09, bgm10, bgm11,
  bgm12, bgm13, bgm14, bgm15, bgm16, bgm17, bgm18, bgm19, bgm20, bgm21,
  bgm22, bgm23, bgm24, bgm25, bgm26, bgm27, bgm28, bgm29, bgm30, bgm31

Supported extensions:
  .flac, .wav/.wave, .aif/.aiff/.aifc, .m4a, .mp3, .ogg, .opus

Examples:
  music/bgm01.flac
  music/bgm02.mp3
  music/bgm03.ogg
  music/bgm04.opus
  music/bgm05.wav
  music/bgm06.aiff
  music/bgm29.m4a

Formats:
- FLAC: mono or stereo FLAC.
- WAV: RIFF/WAVE integer PCM (8/16/24/32-bit) and IEEE float (32/64-bit).
- AIFF: integer PCM (8/16/24/32-bit) and AIFF-C uncompressed PCM (NONE, twos, sowt, in24, in32, raw) or IEEE float (fl32, fl64).
- M4A: MP4 audio containing AAC; requires the project's FAAD2 decoder.
- MP3: MPEG-1/2/2.5 Layer III, including CBR and VBR streams.
- OGG: Ogg Vorbis (not Ogg Opus).
- OPUS: Ogg Opus; decoded to stereo at its native 48 kHz rate.
- WAV and AIFF, and the compressed formats, are converted to signed 16-bit PCM for playback. Mono and stereo are supported.

Lookup and fallback:
- The game searches its normal game folders in order. Within each folder, formats are tried in this order:
  FLAC, WAV, AIFF, M4A, MP3, OGG Vorbis, Opus.
- A valid replacement takes priority over Vita, Android and built-in tracks.
- A missing, unsupported or unreadable replacement is skipped; the next format or source is tried.
- Files are checked only when a track is requested.

The corresponding CR1 track's original loop sample is reused and scaled to the replacement's sample rate. The last two CR1 tracks are one-shot and remain one-shot. The source audio and game data are not modified; this folder is optional.
