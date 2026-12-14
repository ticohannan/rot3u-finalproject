# Voice commands

The player tells the robot when a turn is done by voice, so no button is needed at the board.

| Folder | What |
| --- | --- |
| [`vosk-voice-command-tester/`](vosk-voice-command-tester/README.md) | Tico's notebook for offline recognition of short spoken commands with [Vosk](https://alphacephei.com/vosk/) (English, Spanish, Russian): silence gates before and after a command, a confidence threshold with decoy words, a double-check by re-transcription, live waveform and decision log. Copied from [ticohannan/vosk-voice-command-tester](https://github.com/ticohannan/vosk-voice-command-tester), commit fbc7a15 |
| [`noise-tests/`](noise-tests) | Tyrece's test of five game commands against steady background noise (`Voice_Test_Notes.docx`) |

The Vosk model archives (about 40 MB each, Apache-2.0) are not copied here: `python setup_models.py` in
`vosk-voice-command-tester/` downloads and extracts them.

## Noise test (Tyrece)

Five commands, 15 tries each, at three signal-to-noise ratios.

| Command | about +6 dB | about 0 dB | about −6 dB |
| --- | --- | --- | --- |
| Begin | 14/15 | 15/15 | 10/15 |
| Finished | 15/15 | 15/15 | 12/15 |
| Goodbye | 15/15 | 15/15 | 13/15 |
| Restart | 15/15 | 15/15 | 14/15 |
| Your move | 15/15 | 15/15 | 12/15 |
| **Total** | **74/75 (98.7 %)** | **75/75 (100 %)** | **61/75 (81.3 %)** |

Recognition holds down to equal speech and noise levels; with the noise 6 dB louder than the voice,
about one command in five is missed ("Begin" is the weakest). The test used the recognizer as it is in
the tester; no code was changed for it.
