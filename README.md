# dual_pa

Calibrating one pressure advance value wasn't painful enough, so here are two.

Pressure advance with two values for Klipper and Kalico. Push is used when
the extruder speeds up, pull when it slows down. Set both the same and it
works exactly like normal pressure advance.

![Corner](docs/images/dual_pa_corner.png)

## Install

```
cd ~
git clone https://github.com/VcikeyTheCoder/dual_pa.git
bash ~/dual_pa/install.sh
```

On Kalico bleeding-edge-v2 use `bash ~/dual_pa/install_be2.sh` instead
(more in [Kalico bleeding-edge-v2](docs/Dual_PA.md#kalico-bleeding-edge-v2)).

Then add this to `printer.cfg`:

```
[dual_pa]
push_pressure_advance: 0.0578
pull_pressure_advance: 0.0493
```

Use your own values, these are just mine.

## Docs

Everything else is in [docs/Dual_PA.md](docs/Dual_PA.md): how it works,
settle time, config, commands and tuning.

## Files

| File | |
|---|---|
| `dual_pa.py` | The module (goes in `klippy/extras`, or `klippy/plugins` on Kalico) |
| `dual_pa.c` | Extruder kinematics, built into `libdual_pa.so` |
| `dual_pa.cfg` | Example config |
| `install.sh` | Install, update or `--uninstall` |
| `bleeding_edge_v2/dual_pa.py` | Version for Kalico bleeding-edge-v2 (no C part) |
| `install_be2.sh` | Install for Kalico bleeding-edge-v2 |
| `tests/` | Tests |
| `scripts/make_graphs.py` | Makes the graphs in `docs/images` |

## Maintainer

Made and maintained by ONBOX_CREATIONS. Issues and pull requests are welcome.

## Contributors

- ONBOX_CREATIONS

## License

GNU GPLv3, same as Klipper. `dual_pa.c` and parts of `dual_pa.py` are based
on Klipper's `kin_extruder.c` and `extruder.py` by Kevin O'Connor.
