---
name: logisim-circ
description: Read, netlist and simulate Logisim-evolution *.circ files without the GUI. Rebuilds connectivity from component coordinates and wires, reports floating/dead/short wiring, and can prove a ripple-carry adder against every input state. Use for .circ files, "check my Logisim adder / half adder / circuit", "why is this LED dark", reviewing student circuits, or any task where the Logisim GUI is not available.
---

# Logisim `.circ` files: read, netlist, verify

A `.circ` file is XML, but it contains **no netlist**. Components carry only a
`loc` and wires are orthogonal segments; connectivity is purely geometric, done
by the editor. So "open the file and read the logic" requires recomputing the
nets. `scripts/circ.py` does that.

## Fast path

```bash
python scripts/circ.py info        FILE.circ      # circuits, libraries, component counts
python scripts/circ.py netlist     FILE.circ      # every component with its nets + static checks
python scripts/circ.py lights      FILE.circ      # switch order, LED stack (LSB first)
python scripts/circ.py sim         FILE.circ --set sw0=1 --set sw1=1
python scripts/circ.py verify-adder FILE.circ     # all 2**switches states vs A+B
python scripts/circ.py verify-table FILE.circ \   # verify against truth table CSV
    --when (100,200)=A --when (100,220)=B \
    --then (300,200)=Sum --then (300,220)=Cout \
    --table truth.csv
```

`netlist` is also the self-check of the geometry model: any `[GEOMETRY] wire ends
touching nothing` line means the pin-offset table below no longer matches the
file (other Logisim version, custom library, non-medium gate size). Do not trust
nets until that list is empty — or, if the dangles are exactly one side of every
LED, see "LED has one pin" below.

## Geometry (verified against Logisim-evolution source)

| component | pins |
|---|---|
| AND / OR / NAND / NOR gate | inputs `(x-50, y±20)`, output `(x, y)` |
| XOR / XNOR gate | inputs `(x-60, y±20)` (`setAdditionalWidth(10)`), output `(x, y)` |
| LED (I/O library) | **one** input at `(x, y)`; the body is drawn to the right |
| Switch (Input/Output-Extra) | west input `(x-20, y)`, east output `(x, y)` |
| Power / Ground / Pin | single pin at `(x, y)` |

Gate inputs are spaced by `AbstractGate.getInputOffset`: 2 inputs → `-20, +20`;
3 → `-20, 0, +20`; 4 → `-20, -10, +10, +20`; more → 10 px steps. A file that
sets `size` (narrow 30 / wide 70) shifts these by 10 px each way — check with
`netlist` if a gate's inputs all come out dangling.

`facing` rotates: east `(dx,dy)`, north `(dy,-dx)`, west `(-dx,-dy)`,
south `(-dy,dx)`.

Wires connect when an endpoint lands on a pin or on another wire (T-junction,
mid-segment counts). Two pins at the same point connect with no wire.

## Semantics that matter for the verdict

- **Switch** is a two-terminal part: west = input, east = output. Open switch
  puts `U` (undefined) on the output; closed copies the west value. Students
  wire it to VCC, so an open switch leaves the gate input floating and Logisim
  shows `E`. When asked to ignore that, model open = 0 (i.e. assume pull-downs)
  — that is exactly what `sim` / `verify-adder` do, and say so in the report.
- **LED has one pin**, at its `loc`. Any wire drawn at `loc+20` (a "cathode to
  ground" rail) is a dead net: it touches nothing. It does not break the
  circuit, but it means the LED does need no return path. This is the single
  most common false alarm, so check it before reporting a "missing ground".
- **Subcircuits need `Pin` components** to be reusable. A sketch whose input
  wires just stop at the canvas edge is a drawing, not a block: Logisim will
  not let you place it as a component, and it simulates with floating inputs.
- Ripple-carry adders as "2 half adders + OR" per bit: bit 0 = one XOR + one
  AND; bit i>0 = 2 XOR + 2 AND + 1 OR. Count gates first — a mismatch means a
  stage is duplicated or missing.

## Truth table verification (`verify-table`)

Generic truth-table checker using coordinate-based I/O specification.

**Semantic meaning:** "When the wire at (x,y) is high, the wire at (x1,y1) should be high."

```bash
python scripts/circ.py verify-table FILE.circ \
    --when (100,200)=A --when (100,220)=B --when (100,240)=Cin \
    --then (300,200)=Sum --then (300,220)=Cout \
    --table truth.csv
```

**Coordinate specification:**
- `--when (x,y)=LABEL` — input condition: inject value into the wire/net at coordinate (x,y)
- `--then (x,y)=LABEL` — expected output: check the wire/net at coordinate (x,y)

The coordinate must lie on a wire segment or component pin. The system automatically finds the net containing that point.

**CSV format:**
```csv
A,B,Cin,Sum,Cout
0,0,0,0,0
0,0,1,1,0
0,1,0,1,0
...
```

First row is header (column names must match `--when`/`--then` labels).
Each subsequent row is a test case with 0/1 values.

**How it works:**
1. For each test case, the input values are injected directly into the specified nets (overriding any other drivers)
2. The circuit is evaluated in topological order
3. The output values at the specified coordinates are compared against expected values

## Reporting checklist

1. Gate/component census against the intended function (`info`).
2. `netlist`: geometry dangles, floating inputs, dead outputs, double-driven
   nets, loose pins.
3. `verify-adder` or `verify-table`: functional correctness check.
4. Only then discuss style (labels, unused subcircuits, redundant wire).

## Files

- `scripts/circ.py` — parser, net builder, simulator, adder prover. Pure stdlib;
  the geometry table and the pin model are the parts to edit for other
  components (seven-segment, splitter, register).
