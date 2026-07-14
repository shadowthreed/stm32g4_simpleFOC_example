# Current-sense hardware notes

## Confirmed board modification

The three low-side phase-current sampling shunts `R18`, `R19`, and `R20`
(U/V/W phases) have each been changed from the schematic value of `3 mOhm` to:

```text
100 mOhm || 200 mOhm = 66.67 mOhm
```

Use `Rshunt = 0.06667 ohm` in current-sense calculations and firmware. Do not
reuse the original schematic shunt value for the modified board.

This modification applies only to the three phase-current shunts. It does not
describe or change the DC-bus single shunt `R25`, which is marked `2 mOhm` in
the schematic.
