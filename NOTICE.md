# Credits

The Python code is GPL-2.0-or-later and `video-bridge/` is GPL-2.0-only, like the receiver it builds on (see `LICENSE`).
They run as separate programs. It is not affiliated with any project or company named here.

## Code this project uses

| Project | Licence | Used for |
|---|---|---|
| [FPV_Snowcatcher](https://github.com/Astro-Pete/fpv-snowcatcher) by Astro-Pete | GPL-2.0 | The whole analog video receiver and decoder behind `video-bridge/` |
| [OpenCV](https://github.com/opencv/opencv), packaged by [opencv-python](https://github.com/opencv/opencv-python) | Apache-2.0, MIT | Feature tracking, optical flow, image handling |
| [NumPy](https://github.com/numpy/numpy) | BSD-3-Clause and others | Array maths |
| [hidapi for Python](https://github.com/trezor/cython-hidapi) and [HIDAPI](https://github.com/libusb/hidapi) | BSD-3-Clause, among a choice of licences | Reading the Pocket over USB |
| [MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk) | MIT | Serving the tools to AI agents |
| [Textual](https://github.com/Textualize/textual) and [Rich](https://github.com/Textualize/rich) | MIT | The terminal app |
| [pytest](https://github.com/pytest-dev/pytest) | MIT | Tests |

FPV_Snowcatcher is itself a Rust port of these projects, as listed in its own notice:

| Project | What came from it |
|---|---|
| [devourer](https://github.com/OpenIPC/devourer) by buldo, josephnef and OpenIPC contributors | RTL8822B bring-up |
| [wifi-sdr](https://github.com/snokvist/wifi-sdr) and the [gilankpam fork](https://github.com/gilankpam/wifi-sdr) | Raw radio capture and streaming |
| [fpvDROID](https://github.com/Auburn/fpvDROID) | Analog video decoder and radio logic |
| [kepyur](https://github.com/gilankpam/kepyur) | The base fpvDROID is built on |
| [PlayRX](https://github.com/scerstt/PlayRX) | Desktop receiver design |

The adapter's firmware belongs to Realtek and is not covered by the GPL. It is not in this repository: `video-bridge`
loads `video-bridge/firmware/rtw8822b_fw.bin`, which you copy there from the FPV_Snowcatcher app, or the file named by `RTL8822B_FIRMWARE`.

`video-bridge` also uses these Rust crates, some only on other systems:

| Licence | Crates |
|---|---|
| (MIT OR Apache-2.0) AND Unicode-3.0 | unicode-ident |
| Apache-2.0 OR MIT | autocfg, pin-project-lite |
| Apache-2.0 WITH LLVM-exception OR Apache-2.0 OR MIT | linux-raw-sys, rustix |
| BSD-2-Clause OR MIT OR Apache-2.0 | mach2 |
| MIT | slab, tokio |
| MIT OR Apache-2.0 | bitflags, bumpalo, cfg-if, core-foundation, core-foundation-sys, crossbeam-channel, crossbeam-utils, env_filter, env_logger, errno, futures-core, futures-task, futures-util, io-kit-sys, js-sys, libc, log, num-complex, num-traits, once_cell, proc-macro2, quote, regex, regex-automata, regex-syntax, rustversion, syn, thiserror, thiserror-impl, wasm-bindgen, wasm-bindgen-futures, wasm-bindgen-macro, wasm-bindgen-macro-support, wasm-bindgen-shared, web-sys, windows-link, windows-sys |
| Unlicense OR MIT | aho-corasick, memchr |

It also uses [nusb](https://github.com/kevinmehall/nusb) (Apache-2.0 OR MIT), as patched by FPV_Snowcatcher.

## Projects this one learned from

No code was copied from these.

| Project | Licence | What it gave us |
|---|---|---|
| [groundbrain](https://github.com/starman-tech/groundbrain) | GPL-3.0 | Showed that a tiny whoop can be flown from a PC with analog video and a Nomad |
| [air75_raptor](https://github.com/Bhakti-A/air75_raptor), which builds on [RAPTOR](https://github.com/rl-tools/raptor) | None stated, MIT | Hover results, and ArUco markers as a source of scale |
| [crsf-tx-bench](https://github.com/elodin-sys/crsf-tx-bench) | None stated | Driving an ELRS module over USB from macOS |
| [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) | GPL-3.0 | Its source and docs: what the Nomad does when commands stop, and how its settings are read and changed |
| [Betaflight](https://github.com/betaflight/betaflight) | GPL-3.0 | Its source and docs: telemetry, flight modes, arming and failsafe behaviour |
| [k9s](https://github.com/derailed/k9s) | Apache-2.0 | The way of moving around the terminal app |
| [EdgeTX](https://github.com/EdgeTX/edgetx) | GPL-2.0 | Its source: the format of the Pocket's USB joystick reports |
| [Betaflight blackbox-tools](https://github.com/betaflight/blackbox-tools) | GPL-3.0 | Decodes the flight logs that `tools/flow_vs_gyro.py` reads |
| [CRSF specification](https://github.com/tbs-fpv/tbs-crsf-spec) by Team BlackSheep | See its repository | The radio protocol |

Written with [Devin](https://devin.ai). If a credit is missing or wrong, please open an issue.
