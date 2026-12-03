# freexen

Building blocks for a DIY 56*x key velocity-sensitive microtonal keyboard.

> **Superseded by [openxen](https://github.com/mcleinn/openxen) + [xentool](https://github.com/mcleinn/xentool).**
> openxen replaces the DIY printed switches and the single Teensy with Hall-effect modules (Wooting Lekker Tikken
> switches, one controller per module, LEDs), and xentool plays them. This repository is no longer developed.
> Its case files are still useful: `xenCase/` (frame, module top plate and bottom as DXF and STL) fits the
> openxen modules, which keep the freexen module outline. openxen also uses the Lumatone layout presets in
> `xenAssist/static/ltn`.

**Related projects:**

- [openxen](https://github.com/mcleinn/openxen): the keyboard itself (module hardware, firmware, layouts) and the tutor MCP server
- [xentool](https://github.com/mcleinn/xentool): the program that plays it (and Exquis and Wooting controllers): notes, tuning, LEDs, and the API the tutor uses
- [openxen-aitutor](https://github.com/mcleinn/openxen-aitutor): a video-call tutor (MCP client) that teaches at the keyboard through openxen's tutor (MCP server)
- [freexen](https://github.com/mcleinn/freexen): the predecessor, superseded by openxen + xentool; its case files are still useful (this repository)
