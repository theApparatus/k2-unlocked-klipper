# Nozzle brushing by hand

`NOZZLE_BRUSH` holds the head still at the front while someone brushes the
nozzle. The touchscreen shows it as **Clean nozzle by hand**. Mainsail and
Fluidd show each step as a prompt with buttons.

| Stage | What happens | Ends with |
| --- | --- | --- |
| `moving` | All heaters and the part and side fans turn off. Missing axes are homed, the bed drops to half height or lower, and the head goes to the front centre. | Arrival |
| `heating` | The nozzle heats for the loaded or last used filament (`default_temp` when unknown). | Target reached, or `nozzle_wait_timeout` |
| `brushing` | One `pause_retract_length` retract, then the nozzle heater is **off**. | `DONE`, `REHEAT`, or 5 minutes |
| `hands_clear` | Asks for hand and brush to be taken out. Nothing moves. | `CLEAN`, `CANCEL`, or 1 minute |
| `cleaning` | Normal `NOZZLE_CLEAN` wipe, ending over the chute. | Parked |

`ACTION=` takes `DONE`, `REHEAT`, `CLEAN` or `CANCEL`. Only `CLEAN` moves the
head. `TEMP=` on the first command overrides the temperature. `CANCEL` works at
any stage; during `moving` it takes effect on arrival.

The timers run in Klipper, so losing the touchscreen or the network ends the
cycle the same way. A Klipper shutdown or restart turns the heaters off.

## What cannot happen while it waits

From arrival until the end, G-code that could move or heat is refused, not
queued. This covers consoles, macros, print starts, the unload after a print and
idle actions, so the motors keep holding. CFS API requests are refused too. Only
`M117`, `SET_PIN` (the chamber light), `TURN_OFF_HEATERS` and the commands that
work after a shutdown, such as `M112`, `RESTART` and `RESPOND`, still run.

Not covered: the CFS may still turn its own rollers when a spool is inserted.

## When it refuses to start

It refuses during a print, homing, manual probing, or a filament operation. A
paused print is refused as well: the bed would have to stay hot next to the
user's hand, and `RESUME` relies on the position, temperature and retract that
`PAUSE` recorded.

## Position

Defaults come from the axis limits: the middle of X, 20 mm from the front limit,
and half of the Z travel. The bed is never raised. Override them in `[box]`:

```ini
brush_pos_x: 174
brush_pos_y: 14
brush_pos_z: 176
```

`printer.nozzle_brush` reports `stage`, `target`, `remaining` (seconds),
`result` (`done`, `cancelled` or `failed`) and `message`.
