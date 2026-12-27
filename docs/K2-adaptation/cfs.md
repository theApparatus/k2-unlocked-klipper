# K2 CFS integration

The CFS stack was ported from
[Jacob10383/kalico at ae3c05e](https://github.com/Jacob10383/kalico/tree/ae3c05e7449bfa6343ae26e9a7fe59dafed14350/klippy/extras),
retaining GPLv3 attribution. `box_protocol` handles wire formats, `box_addr`
handles stable identity/address assignment, `box` owns live state and physical
operations, and `box_change` coordinates tool changes and recovery.
`box_gcode` parses slicer metadata.

Klipper ships the filament catalog in
[`klippy/extras/filament_catalog.json`](../../klippy/extras/filament_catalog.json).
Klipper loads it when `[box]` starts. Clients read presets through Moonraker's
`printer.objects.query` or `printer.objects.subscribe` using the
`filament_catalog` object. The same file maps RFID codes to presets.
Restart Klipper to apply catalog changes.

The [shared CFS API](cfs-api.md) exposes versioned requests and bounded
results for Moonraker clients without duplicating native execution.

## Side-panel RFID reader

The K2 Plus and K2 Pro profiles enable the side-panel reader. Both use the
main MCU's active-low PA5 notification and the existing RS-485 transport.
A CFS unit is optional. To disable the reader, set `enabled: False` in an
`[external_rfid_reader]` section in `printer-overrides.cfg`.

Hold a tagged spool against the marked area on the side panel to scan it.
`RFID_READER_READ` can fetch the reader's cached record for diagnostics.
A successful scan uses the CFS material mapping and updates the spool holder
profile even when filament is unloaded. The profile can be edited when the
current print does not use the spool holder. The base K2 has no side-panel
reader.

## Controller and profile contract

`[box]` requires the shared `serial_485 serial485` transport and compatible
Creality CFS firmware. Up to four boxes supply four slots each. Persisted box
identities reserve preferred addresses but do not define the online topology.
Discovery verifies identity after assignment and refuses to reassign an
already online identity returned again by discovery. A wedged controller that
reports ID 0 requires supervised physical recovery; the host does not flash it.

The printhead sensor is `filament_switch_sensor filament_sensor`. Cutter
feedback defaults to the source's nozzle-MCU PB9 input. Cutting requires the
printer's qualified `cut_pos_x`; no machine-specific cutter calibration is
supplied. The extended-zone service helper is loaded during configuration so
cutter, wastebin and cleaning travel share its bounded corridor.

`cut_strikes` in `[box]` (1 to 3, default 1) sets how often the cutter strikes
the same spot before the filament is retracted 3 mm. The lever must be back in
standby before each further strike, and a motor fault ends the cut. If the
lever sticks, the cutter tries again, but a cut never makes more than three
strokes in all. `BOX_UNLOAD STRIKES=3` uses another number for that unload
only. `BOX_CUT` does not take `STRIKES`: it retracts the filament each time, so
repeating it strikes another spot.

Every cut writes a line to `klippy.log` with a saved cut number, the strikes,
all strokes including retries, and the lever sensor edges. Two edges per stroke
are expected. A different count is only logged.

Printer profiles must provide the corresponding fan, heater, sensor and MCU
configuration. Macros such as HOME_IF_NEEDED and _RETRACT_WIPE remain in
k2-unlocked-config. The driver supplies NOZZLE_CLEAN and the BOX commands;
profiles that wrap an existing command must use deliberate command renaming.
The existing mixed Cartographer/PRTouch workflow remains the profile's
responsibility.

`NOZZLE_CLEAN` requires known XYZ and lowers the bed by `service_park_lift`
before crossing the plate. It rejects insufficient remaining Z travel. A head
already at the chute needs no extra lift. `RETURN=1` returns in XY at clearance
height before restoring the original Z. During managed homing, cleaning with
unknown Z is allowed only after bottom preparation has confirmed the switches;
that operation must use `RETURN=0`.

`clean_shake: True` in `[box]` adds an optional side-to-side shake over the
chute after the final purge chunk only. It is off by default. After the
first scraper pass the nozzle swings five times between
the purge position and a point 7 mm to its right to drop a loose strand
into the chute before the remaining wipes. The stroke is shortened when
needed to stay within the existing scraper geometry. It uses the printer's
configured `max_accel` and a velocity capped at the lower of 400 mm/s and
the configured `max_velocity`. Normal cleaning motion limits return
immediately after the shake. Intermediate purge chunks, homing, probing,
standalone cleaning, and end-of-print cleaning are unchanged. With XYZ
homed, `NOZZLE_CLEAN SHAKE=1` enables the extra shake for that one clean
for comparison; `SHAKE=0` or omitting the argument leaves a regular
standalone clean. The existing scraper passes and final purge chute exit
remain unchanged.

## Persistence and readiness

`state_path` defaults to `filament_box.json` beside the active printer
configuration. An explicit path can retain an existing store during migration;
do not replace it with another printer's runtime file. Profiles follow box
identity rather than transient address. The external spool has a stable stored
identity even when its displayed slot changes with online topology.

Clients can display verified CFS addresses during discovery and fill in
slots as inlet readings arrive. `driver_ready` means enumeration and RFID
initialization finished. `data_ready` describes the current sensor snapshot.
Use `box.cfs_ready` to decide when to offer printing and filament operations.
The `startup_phase` field reports `discovering`, `initializing`, `ready` or
`error`. Show `startup_error` when present. `cfs_manual_ready` is also true
when only an old CFS error is left: Load and Unload may run, and clear it.

A successful discovery with no controllers permits external spool use
immediately. A connected controller can report idle before automatic
preloading begins. Klipper checks for consistent, verified paths and spool
presence across two idle polling intervals. A conflict, missing response
or change in the readings restarts this check. A persistent conflict
reports an error and can recover when the path stabilizes. Print admission
and manual filament operations share this check. Homing, heating and
cancellation remain independent.

Disconnect invalidates operations, stops polling and cancels deferred runout. A new
connection refreshes identity reservations from the persisted store. Results
from an earlier connection cannot restore readiness after disconnect.

A CFS unit can answer a poll without identifying the loaded filament path.
A four-byte normal status (command `0x0A`, status zero) lacks the downstream
lane mask. The unit stays online and reports `UNSUPPORTED_STATUS` with a
firmware compatibility message. Its state is unknown. A four-byte slot event
(status `0x30`) still follows the existing event handling rules.

While this fault is present, `data_ready` is false and `loaded_slot` is null.
Loads and unloads require a fresh, usable status from every controller. If
the feeding unit loses usable status, printing pauses for manual recovery.
A valid six-byte status clears the format fault. If replies stop, the usual
disconnect threshold applies. This diagnostic does not enable control of
controllers with a different protocol.

With one idle unit reporting this fault, `BOX_QUERY_HUB` reads the
downstream sensors twice in one serial session. The console reports
the hub mask, the asserted lane (A through D, none or conflict), and the
printhead sensor. The command discards inconsistent or expired samples.
It does not run RFID, change the loaded slot or permit a load. A zero mask
only means no hub sensor was active. Filament can remain elsewhere in
the tube. Separate sensor replies cannot provide an atomic status.

At discovery the normal status poll runs before RFID initialization. This
preserves slot events while checking for a valid six-byte normal status
from every discovered controller. No RFID policy command (even disabling
insertion reading) or forced scan is sent with an unknown status format.
Startup scans also require idle controllers, empty downstream masks, clear
hub readings and a clear printhead sensor. After a reconnect or a skipped
initialization, a successful poll can restore the reader policy without
replaying startup scans. The response format check does not identify a
specific firmware version.

The two sensor selectors share the same reply format and command (0x08).
After a timeout the serial worker refuses further sensor queries and RFID
writes to that address, including queued requests and explicit retries.
A serial port reopen or a new box driver cannot establish that a delayed
reply has left the bus. The affected box reports `SENSOR_REPLY_UNCERTAIN`
and serial status lists `blocked_cfs_masks`. Stop the job, let the printer
cool, and power cycle the printer and CFS together before using the path.
The block lasts for the lifetime of the Klipper serial transport object.
A host-only restart is not proof that the controller has reset.

Between five-second idle snapshots, Klipper checks online CFS inlet masks
once per second. A change triggers a full snapshot immediately. Tracking
retains its own polling schedule. Exclusive operations such as a forced RFID
read suspend polling until the shared transport is available again.

RFID startup and insertion reads are optional persisted settings. Forced reads
can move filament and occupy the shared transport for a long time; qualify
these operations and controller response times before enabling automatic reads.
Each physical slot reports `rfid_reading` while a forced read selects it or
the controller reports a busy tag. Unit-wide preload counts only when
exactly one insertion is pending on that unit. Several
slots can read at once. During startup, `boxes` can appear before `data_ready`
so clients can display those slots. The readiness checks still apply.

Optional Spoolman integration uses Moonraker; it is not required for motion.

## Loading, feeding and unloading

Loading performs the firmware stage sequence with no automatic write retry.
Printhead arrival and buffer completion are verified before the final nudge and
steady-feed tracking. A missing sensor, timeout, buffer failure or transport
loss prevents successful completion. The firmware owns steady feeding once
tracking is enabled; the host monitors its state, encoder and printhead sensor.

Unloading disables tracking, retracts the buffer/path and verifies that both
CFS ownership and the printhead sensor are clear. A returned command response
alone does not establish an empty path. Operations require fresh, usable
state from every known online controller; absent or wire-error state is
published as unverified and cannot confirm unload. Extruder retraction, cutting, hotend
feed, purge and final-temperature handling are coordinated by the change
executor, with checkpoints retained for retry and paused-print recovery.
For a print change without a transition purge, the 15 mm prime runs after the
nozzle reaches the target filament temperature. A hotter transition purge is
followed by a prime at print temperature after cooling. The final snap retract
is restored when motion returns to the print; a paused print restores it after
`RESUME_BASE`.

When an unload keeps failing, `BOX_RELEASE` lets go of the filament so it can
be pulled out by hand. It parks at the chute, heats the nozzle for the loaded
filament and backs the extruder out in 20 mm steps. The CFS takes up each step,
and the extruder stops when the printhead sensor clears, when it is 40 mm ahead
of what the CFS odometer shows, or after 200 mm. The buffer holds about 40 mm:
an unbroken filament that is turned back further than that wedges at the
printhead. The same 40 mm applies when the CFS does not answer, because it may
still grip its end. Only the external spool, and a loose piece at the printhead
whose hub lane is already clear, are backed out 200 mm without the CFS.

It then turns the extruder motor off, since an enabled motor holds whatever is
between the gears, and the CFS pulls. If the printhead sensor is clear or the
buffer emptied, that is the path retract that ends a normal unload, without the
toolhead moves after a stall. If the buffer does not empty, which fails a normal
unload, the filament is probably broken: the CFS pulls until its hub lane
clears, for at most five pulls of about five seconds. It stops earlier on a
motor stall, a lost reply, a cancelled API request, or two pulls in a row
without odometer movement. A cancel takes effect only after a path retract. A
last cut known to be unfinished rules that retract out while the printhead
sensor sees filament.

If the printhead does not let go, pull the filament out there. The CFS still
grips its end, so `BOX_UNLOAD` or `BOX_RELEASE CFS_ONLY=1` has to pull the rest
back. `CFS_ONLY=1` refuses unless the printhead sensor is clear, so nothing
heats and only the CFS moves.

Release works with a latched CFS fault, the external spool, or no CFS. It never
feeds forward. It never cuts either, because a second cut after an unfinished
one can leave a loose piece. The nozzle heater is off afterwards, including
after a failure.

The command reports what the sensors read in one line, followed by up to three
numbered steps. A `Release details` line in the console and log has the
distances and sensor states. Filament resting on the printhead switch reads the
same as gripped filament, so a detected sensor does not show whether the gears
let go, and no sensor sees inside the tube. The report also says so when the
last cut did not finish. The slot stays loaded
until the sensors clear; it can then be loaded again without a restart. A
printing job refuses the command. A paused one accepts it, and `RESUME` then
needs a slot to be loaded first.

The driver saves that a cut has started just before the stroke, and clears it
once the cutter is back in standby, the printhead sensor clears, or a purge has
moved the filament on. A cut stopped by a motor fault or a firmware crash is
therefore still known after a restart, as `cut_unfinished` in the `box` status.
Unloads and tool changes then stop before heating or moving and point to
`BOX_RELEASE`: they would retract and cut again, and the piece between the two
cuts could come loose. A retry of the same change, which has not moved the
filament since, and `BOX_CUT` still cut. The settings file is not forced to
disk, so a power loss can lose the record.

The `[box]` purge lengths are millimetres of filament sent into the chute,
separate from `hotend_feed_length`. A continuously loaded CFS slot gets
`purge_loaded` at the next print start, including after a restart. A newly fed
path uses `purge_same`, `purge_color`, or `purge_unknown` according to the
persisted `hotend_filament` identity and the target slot profile. A valid
slicer flush matrix or explicit `CFS_SELECT_TOOL FLUSH_VOLUME` takes precedence
for a print transition; both specify volume in mm³. `flush_multiplier` scales
the selected chute purge. G-code metadata normalizes Creality Print's raw
matrix with the file's slicer multiplier. OrcaSlicer exports the matrix with its
multiplier already applied. If a file names both slicers, the first recognized
`generated by` header determines the matrix and tower rules. This keeps a
second Creality Print header in an OrcaSlicer file from scaling the matrix
again. `LOAD_FILAMENT SLOT=... PURGE=<mm>` overrides the chute length for a
manual load.

Matrix, multiplier, and tower fields present in a complete slicer
configuration block following the executable section take precedence over
conflicting comments outside it. If those settings are still ambiguous, or an explicit
Creality Print multiplier is invalid or overflows, the existing fallback
purge applies. Conflicting tower settings only disable tower eligibility when
the actual configuration cannot be determined. Valid explicit settings,
including zero volumes, retain their existing semantics. The parser does not
rewrite executable G-code or impose a slicer profile.

When an OrcaSlicer or Creality Print file enables tower purging, the change
engine checks the generated purge moves around each mapped tool change.
A transition with its own tower purge skips the additional chute flush.
The chute policy still applies at print start and when the file has no tower
purge for the transition. Hotend feeding and priming follow the usual CFS
routine.

An external spool can be changed by hand while Klipper is stopped. After a
restart its identity is unconfirmed, so its first print uses `purge_unknown`.
If the same spool stayed loaded and still matches its configured profile,
`BOX_CONFIRM_EXTERNAL` marks it confirmed for this Klipper session. A completed
external load and purge also confirms it. Unloading clears that confirmation.

A likely clog during printing pauses the print and blocks ordinary resume
until recovery is addressed. Ambiguous simultaneous hub paths publish a
conflict and reject operations. Successful final state is required before
committing the active slot or clearing a recovery checkpoint. A cutter that
fails to return to standby after its bounded retries fails the operation; a
failed Z return is also propagated.

## Slicer compatibility

The CFS uses standard `T0`, `T1` and subsequent tool commands. The print's
tool-to-slot map determines which spool each command selects. OrcaSlicer's
generic Moonraker agent reads the K2-compatible `T1`–`T4` tray fields in
`/printer/objects/query?box` for inventory. Pick the physical slots in the
printer's print dialog when starting an uploaded file through Moonraker.

K2 Unlocked handles the unload, load and chute purge when the file
selects a tool. Set the slicer to use numbered `T` commands. The default
purge routine uses the file's flush matrix where available.

Creality Print's stock custom multicolor path interleaves `M8200` with
motion, cutting, retraction and extrusion. Use a profile with standard
`T` commands for K2 Unlocked. When `M8200` appears in the metadata samples
or executes without a locally configured handler, Klipper reports that
the file must be resliced.

## Upstream lifecycle adaptations

The upstream filament sensor emits insert/runout events after its existing
startup, debounce and enable guards. Print completion, error, cancellation and
reset emit lifecycle events that clear stale CFS recovery state. Virtual-SD
file loading emits its event after file and print-stat initialization, allowing
a validated tool map to be installed before print execution.

Temperature waits use the upstream reactor and reject unverified temperature
or cancelled heating. Part-fan overrides use the upstream speed status and
restore the prior command. Failed service-motion state restoration requests
shutdown rather than reporting a successful operation with temporary limits.

`runout_defer_distance` defaults to zero, preserving immediate sensor fallback.
A positive qualified distance lets the next infill marker trigger recovery
first, with executed net extrusion bounding the delay. Retraction does not
consume that distance budget. Deferral is cancelled on print reset or
disconnect; missing extrusion-position data falls back to immediate recovery.

## Validation and hardware qualification

Run `python3 -m unittest discover -s test/k2` in the Klipper environment.
Synthetic controllers and upstream helper classes exercise protocol envelopes,
address verification, reconnects, stale enumeration, load stages, buffer and
sensor failures, unload verification, coherent live state, hub conflicts,
steady-feed clog response, retry checkpoints, hotend preparation, lifecycle
events and bounded runout deferral.

Before deployment, qualify each controller revision, addressing and hot-plug
recovery, filament-path lengths, sensor polarity, cutter position/return,
extended-zone geometry, hotend feed and purge, buffer behavior, runout distance,
clog thresholds, broken filament, external-spool attendance and resume position.
Verify fan/heater/G-code state after every failure and retry.

Some firmware commands are long transactions. An active transaction or CFS
session delays other requests on the shared UART, including motor diagnostics.
Measure that latency and verify independent stall/stop behavior during loading,
unloading and RFID reads. Loss of UART communication alone cannot prove an
already running CFS motor stopped; qualify the firmware watchdog and recovery.
No CFS hardware, cutter, heater or printer was operated for this port.

Service feed, purge and external-spool extrusion are divided at the active
extruder's `max_extrude_only_distance`; the upstream 50 mm default is supported.
Saved service states normalize `M221` to 100 percent so physical filament lengths
and purge volumes do not inherit a print's flow override. The original multiplier
is restored with the saved state. Tests use upstream G-code coordinate handling
and the native extruder move validator for this boundary.

A transport-only disconnect invalidates live state and operations, pauses an
active print and retains its logical tool map, path ownership and recovery
context. It preserves Klipper's ready state so a later transport-ready event can
restart enumeration and polling. A full Klipper shutdown/disconnect clears the
terminal session instead. The shared motor-bus driver may also request shutdown
on reader/writer errors; a CFS pause does not override that shutdown policy.

Reconnect enumeration retains a job's controller identities and slot topology,
including missing controllers, so a physical target cannot become External.
Missing controllers remain eligible for reclaim; unverified state blocks resume.
New controllers are deferred while a job or loaded path owns the topology.
Reconnect after that session ends to adopt them. A different UID at a retained
address requests shutdown rather than silently rebinding the job.

Exceptional exits after load feed starts attempt a stage-6 stop inside the
reserved transport session, including sensor failure and host cancellation.
Stop delivery is best effort: an unreachable controller is reported, the original
failure is retained and the hotend-feed checkpoint remains pending. This does
not replace independent controller protection when communication is lost.
