# Contributing

Thanks for taking a look. The project has three parts: a Python golden model, the VHDL-2008 design,
and the PC tools. You can work on the first and the last one without a board and without Vivado.

## Trying it without hardware

You need Python 3 with NumPy, SciPy and Pillow. `host/board_emu.py` answers like the board, with the
golden model in place of the FPGA:

```bash
python tools/gen_clips.py
python host/board_emu.py
```

`gen_clips.py` takes a few minutes. `syn_day.yuv`, which is used below, is written first.
In a second terminal:

```bash
python host/sender.py --clip clips/syn_day.yuv --board 127.0.0.1 --frames 40 --verify
```

The last line should report 40 matches, 0 different and 0 missing.

## Running the simulations

`python sim/run_sim.py` needs Vivado (2025.2 is what the project uses). Set `VIVADO_BIN` to its
`bin` folder if it is installed somewhere else. Support for a free simulator is an open issue.

## Picking something

- Issues labelled `good first issue` are small and say which file to open.
- `help wanted` issues are larger. If one says "write your plan here", please do that first, so
  nobody builds the wrong thing.
- Write a short comment on the issue before you start, so two people do not do the same work.
- One topic per pull request.

## House rules

- **The golden model decides.** The RTL must match it bit by bit. A change in behaviour starts in
  `model/golden.py` and `docs/SPEC.md`.
- **Do not make the model look like the RTL.** It is written in another way on purpose, so it does
  not repeat the same mistakes.
- **Numbers come from a tool or from the board.** Say which report or run a value comes from.
- If you could not run the simulations, say so in the pull request. That is fine.
- English in code, comments and commits.

## AI-assisted contributions

AI tools are welcome. Two conditions:

1. You have read and understood every line you submit, and you can explain it in review.
2. The pull request says which parts an AI tool wrote or changed, in one line.
