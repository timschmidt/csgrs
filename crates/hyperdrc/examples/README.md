# HyperDRC examples

[hyperdrc-config.json](hyperdrc-config.json) is a starting point for
reviewing a board. Set the limits to match the fabricator, assembly
process and release requirements for your project.

## Run the example

From the HyperDRC crate directory, try the checked-in two-layer via
fixture with the example configuration.

```sh
cargo run --locked -- \
  --config examples/hyperdrc-config.json \
  --kicad-pcb tests/fixtures/native-circle-via.kicad_pcb \
  --allow-findings --format json
```

The fixture has one via on net `N`. It exercises board loading and has
no USB traces. The command reports findings without making those findings
fail the process. Replace the fixture with your board and omit
`--allow-findings` to use the exit status for review.

## Adjust the rules

- Set distances in millimeters and areas in square millimeters. Supply JSON
  numbers directly. Unknown keys are ignored, so check spelling. A matching
  command-line threshold takes precedence over the file.
- The example selects both copper layers and describes a two-layer FR-4
  stackup. Its outer traces can be reviewed with the microstrip model.
  Centered stripline requires an inner trace between reference layers.
- The `controlled signal defaults` class has no net selectors. Edit its
  0.12 mm minimum width once for both `USB_D+` and `USB_D-`. Each child
  selects its own net and assigns a role in the `usb` pair. A local
  value overrides the inherited constraint. The 90 Ω target and 10 Ω
  tolerance describe the pair. The impedance estimates screen the
  supplied geometry and stackup.
- The `power` class selects `VBUS` and names beginning with `PWR_` inside
  the `power-entry` window. Its current and voltage settings are width
  and clearance screens.
- Review the full-production artifact and layer requirements, generated
  dates, assembly settings and fabrication limits separately. A single
  KiCad board cannot supply all the release artifacts.

See the [HyperDRC README](../README.md) for the command-line options.
