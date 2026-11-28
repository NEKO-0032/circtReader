#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""circ.py - read, netlist and simulate Logisim-Evolution *.circ files.

Logisim stores a circuit as a list of components (with a location) plus a list
of orthogonal wire segments.  There is no netlist in the file: connectivity is
purely geometric.  This script rebuilds it, so that a circuit can be reviewed
without opening the GUI.

Calibrated geometry (Logisim-Evolution 3.x / 4.x / 5.x, 10 px grid):

    gate  AND/OR/NAND/NOR    inputs (x-50, y-20)/(x-50, y+20)   output (x, y)
    gate  XOR/XNOR           inputs (x-60, y-20)/(x-60, y+20)   output (x, y)
    LED (I/O)                ONE input at (x, y) - the body extends to x+20
    Switch (Input/Output-Extra)  west input (x-20, y) -- east output (x, y)
    Power / Ground           single pin at (x, y)
    Pin                      single pin at (x, y)

Gate pins spread by 20 px per input; a gate with n inputs is centred on y.
A rotated component follows ``facing``.  Wires connect when an endpoint lands
on another wire (T-junction) or on a pin, exactly like the editor.

Run ``netlist`` first on an unfamiliar file: it lists every wire endpoint that
does NOT land on a pin or another wire.  A non-empty list means the geometry
model above disagrees with the file (different Logisim version or custom
library), so trust the nets only after that list is empty.

Subcommands
    info   FILE                     libraries, circuits, component inventory
    netlist FILE [--circuit NAME]   components with their nets + static checks
    sim    FILE --set I=0/1 ...     evaluate one input state, print LED values
    verify-adder FILE               prove an n-bit ripple-carry adder over all
                                    2**switches input states
    lights FILE                     print the LED stack (LSB -> MSB order guess)
"""

from __future__ import annotations

import argparse
import csv
import re
import sys
import xml.etree.ElementTree as ET
from collections import Counter, defaultdict

# --------------------------------------------------------------- geometry ---

FACING = {
    "east": lambda dx, dy: (dx, dy),
    "north": lambda dx, dy: (dy, -dx),
    "west": lambda dx, dy: (-dx, -dy),
    "south": lambda dx, dy: (-dy, dx),
}
GATE_IN_DX = {"XOR Gate": 60, "XNOR Gate": 60}   # XOR is 10 px wider on input side
SWITCH_LEN = 20


def parse_loc(text):
    m = re.match(r"\s*\((-?\d+)\s*,\s*(-?\d+)\)", text or "")
    if not m:
        raise ValueError("bad location %r" % (text,))
    return int(m.group(1)), int(m.group(2))


def input_ys(n):
    """Vertical offsets of an n-input gate's pins (AbstractGate.getInputOffset).

    Assumes the default gate size ("medium" = 50); a file that sets the size
    attribute to narrow/wide changes the spacing and is reported as dangling.
    """
    if n <= 1:
        return [0]
    if n == 2:
        return [-20, 20]
    if n == 3:
        return [-20, 0, 20]
    if n == 4:
        return [-20, -10, 10, 20]
    if n % 2:
        return [-5 * (n - 1) + 10 * i for i in range(n)]
    return [-5 * n + 10 * i + (10 if i >= n // 2 else 0) for i in range(n)]


def on_seg(p, a, b):
    """True when point p lies on the axis-aligned segment a-b (inclusive)."""
    (px, py), (ax, ay), (bx, by) = p, a, b
    if ax == bx:
        return px == ax and min(ay, by) <= py <= max(ay, by)
    if ay == by:
        return py == ay and min(ax, bx) <= px <= max(ax, bx)
    return False


class DSU:
    def __init__(self):
        self.parent = {}

    def find(self, x):
        self.parent.setdefault(x, x)
        root = x
        while self.parent[root] != root:
            root = self.parent[root]
        while self.parent[x] != root:          # path compression
            self.parent[x], x = root, self.parent[x]
        return root

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.parent[rb] = ra

    def same(self, a, b):
        return self.find(a) == self.find(b)


# -------------------------------------------------------------- components --

class Comp:
    __slots__ = ("idx", "kind", "name", "lib", "loc", "attrs", "pins")

    def __init__(self, idx, kind, name, lib, loc, attrs):
        self.idx = idx
        self.kind = kind
        self.name = name
        self.lib = lib
        self.loc = loc
        self.attrs = attrs
        self.pins = []

    @property
    def facing(self):
        return self.attrs.get("facing", "east")

    def __repr__(self):
        return "%s#%d@%s" % (self.name, self.idx, self.loc)


def _place(loc, facing, local):
    f = FACING.get(facing, FACING["east"])
    return [(loc[0] + dx, loc[1] + dy) for dx, dy in (f(*p) for p in local)]


def make_pins(c):
    """Return the connection points of a component, in pin order.

    Order matters: gate -> inputs then output; switch -> (left, right);
    LED -> (signal, return).
    """
    if c.kind == "gate":
        n = int(c.attrs.get("inputs", "2"))
        dx = GATE_IN_DX.get(c.name, 50)
        local = [(-dx, dy) for dy in input_ys(n)] + [(0, 0)]
        return _place(c.loc, c.facing, local)
    if c.kind == "led":
        return [c.loc]  # single port at loc, not rotated (facing only moves the body)
    if c.kind == "switch":
        return _place(c.loc, c.facing, [(-SWITCH_LEN, 0), (0, 0)])
    if c.kind in ("power", "ground", "pin"):
        return _place(c.loc, c.facing, [(0, 0)])
    return []


# ------------------------------------------------------------------ design --

class Design:
    def __init__(self, path, circuit=None):
        root = ET.parse(path).getroot()
        self.path = path
        self.source = root.get("source")
        self.libs = {l.get("name"): l.get("desc") for l in root.findall("lib")}
        circuits = {c.get("name"): c for c in root.findall("circuit")}
        self.circuit_names = list(circuits)

        main = root.find("main")
        wanted = circuit or (main.get("name") if main is not None else None)
        if wanted not in circuits:
            if len(circuits) == 1:
                wanted = next(iter(circuits))
            else:
                raise SystemExit("circuit %r not found; have %s"
                                 % (wanted, self.circuit_names))
        self.circuit = wanted
        el = circuits[wanted]

        self.comps = []
        for e in el.findall("comp"):
            name = e.get("name")
            lib = self.libs.get(e.get("lib"), "#lib%s" % e.get("lib"))
            attrs = {a.get("name"): a.get("val") for a in e.findall("a")}
            loc = parse_loc(e.get("loc"))
            if lib == "#Gates":
                kind = "gate"
            elif lib == "#Wiring":
                kind = {"Power": "power", "Ground": "ground",
                        "Pin": "pin"}.get(name, "other")
            elif name == "LED":
                kind = "led"
            elif name == "Switch":
                kind = "switch"
            else:
                kind = "other"
            c = Comp(len(self.comps), kind, name, lib, loc, attrs)
            c.pins = make_pins(c)
            self.comps.append(c)

        self.wires = []
        for e in el.findall("wire"):
            self.wires.append((parse_loc(e.get("from")), parse_loc(e.get("to"))))

        self._build_nets()

    # -- connectivity -------------------------------------------------------
    def _build_nets(self):
        dsu = self.dsu = DSU()
        points = set()
        for a, b in self.wires:
            dsu.union(a, b)
            points.update((a, b))
        for c in self.comps:
            for p in c.pins:
                dsu.find(p)
                points.add(p)
        for p in points:
            for a, b in self.wires:
                if on_seg(p, a, b):
                    dsu.union(p, a)

        ids = {}
        for p in points:
            r = dsu.find(p)
            if r not in ids:
                ids[r] = len(ids)
        self.net_id = ids
        self.net_points = defaultdict(set)
        for p in points:
            self.net_points[self.net_of(p)].add(p)

        self.pnets = [[self.net_of(p) for p in c.pins] for c in self.comps]
        self.gates = [c.idx for c in self.comps if c.kind == "gate"]
        self.powers = [c.idx for c in self.comps if c.kind == "power"]
        self.grounds = [c.idx for c in self.comps if c.kind == "ground"]
        self.switches = [c.idx for c in self.comps if c.kind == "switch"]
        self.leds = [c.idx for c in self.comps if c.kind == "led"]
        self.pins = [c.idx for c in self.comps if c.kind == "pin"]

        self.driverg = defaultdict(list)          # net -> gate indices
        for g in self.gates:
            self.driverg[self.out_net(g)].append(g)
        self.sw_out = {}                          # net -> switch index
        for s in self.switches:
            self.sw_out.setdefault(self.sw_right(s), s)
        self.led_by_signal = defaultdict(list)
        for i in self.leds:
            self.led_by_signal[self.led_signal(i)].append(i)
        self._topo()

    def net_of(self, point):
        return self.net_id[self.dsu.find(point)]

    def find_net_at(self, x, y):
        """Find the net at coordinate (x, y).

        Checks if the point lies on any wire segment or matches any component pin.
        Returns net_id or None if no net found at that location.
        """
        point = (x, y)
        # Check if point is on any wire
        for a, b in self.wires:
            if on_seg(point, a, b):
                return self.net_of(point)
        # Check if point matches any component pin
        for c in self.comps:
            for p in c.pins:
                if p == point:
                    return self.net_of(p)
        return None

    def in_nets(self, g):
        return self.pnets[g][:-1]

    def out_net(self, g):
        return self.pnets[g][-1]

    def sw_left(self, s):
        return self.pnets[s][0]

    def sw_right(self, s):
        return self.pnets[s][1]

    def led_signal(self, l):
        return self.pnets[l][0]

    def led_return(self, l):
        return None

    def _topo(self):
        deps = {g: set() for g in self.gates}
        for g in self.gates:
            for n in self.in_nets(g):
                deps[g].update(self.driverg.get(n, ()))
        order, done = [], set()
        pending = dict((g, set(d)) for g, d in deps.items())
        while pending:
            ready = [g for g, d in pending.items() if not (d - done)]
            if not ready:                          # combinational loop
                self.topo_cycle = sorted(pending)
                order.extend(sorted(pending))
                return
            for g in sorted(ready):
                order.append(g)
                done.add(g)
                del pending[g]
        self.topo_cycle = []
        self.topo = order

    # -- evaluation ---------------------------------------------------------
    def evaluate(self, sw_state):
        """sw_state: dict switch idx -> 0/1.  Open switch = 0 by convention.

        Logisim reports an open switch as a floating node; with no pull-down
        the gate input shows E.  Treating it as 0 is the "assuming pull-downs"
        convention requested for reviewing switch-driven inputs.
        """
        val = {}
        for c in self.powers:
            val[self.pnets[c][0]] = 1
        for c in self.grounds:
            val[self.pnets[c][0]] = 0
        conflicts = set()
        for s in self.switches:
            left, right = self.sw_left(s), self.sw_right(s)
            if left in val and right in val and val[left] != val[right]:
                conflicts.add(right)
            val[right] = val.get(left, 0) if sw_state.get(s) else 0
        for g in self.topo:
            ins = [val.get(n, 0) for n in self.in_nets(g)]
            out = self.out_net(g)
            if out in val and val[out] != _gate(self.comps[g].name, ins):
                conflicts.add(out)
            val[out] = _gate(self.comps[g].name, ins)
        self.last_conflicts = conflicts
        return val

    def evaluate_with_injections(self, net_values):
        """Evaluate with direct net value injection.

        net_values: dict net_id -> 0/1. These override any other drivers.
        Returns val dict and conflicts set.
        """
        val = {}
        # Start with power/ground
        for c in self.powers:
            val[self.pnets[c][0]] = 1
        for c in self.grounds:
            val[self.pnets[c][0]] = 0
        # Apply switches (open = 0)
        for s in self.switches:
            left, right = self.sw_left(s), self.sw_right(s)
            val[right] = val.get(left, 0)
        # Apply injected values (override everything)
        for net, v in net_values.items():
            val[net] = v
        # Evaluate gates in topological order
        conflicts = set()
        for g in self.topo:
            ins = [val.get(n, 0) for n in self.in_nets(g)]
            out = self.out_net(g)
            if out in val and val[out] != _gate(self.comps[g].name, ins):
                # Only conflict if not overridden by injection
                if out not in net_values:
                    conflicts.add(out)
            val[out] = _gate(self.comps[g].name, ins)
        # Re-apply injected values after gate evaluation (they take precedence)
        for net, v in net_values.items():
            val[net] = v
        self.last_conflicts = conflicts
        return val

    def led_values(self, sw_state):
        val = self.evaluate(sw_state)
        return dict((l, val.get(self.led_signal(l), 0)) for l in self.leds)

    # -- static checks ------------------------------------------------------
    def static_checks(self):
        report = []
        dangle = []
        pinset = set(p for c in self.comps for p in c.pins)
        ends = set()
        for a, b in self.wires:
            ends.update((a, b))
        for p in sorted(ends):
            if p in pinset:
                continue
            touches = sum(1 for a, b in self.wires if a == p or b == p or on_seg(p, a, b))
            if touches < 2:
                dangle.append(p)
        if dangle:
            report.append(("GEOMETRY", "wire ends touching nothing: %s"
                           % ", ".join(str(p) for p in dangle)))

        loose = []
        for c in self.comps:
            for k, p in enumerate(c.pins):
                on_wire = any(on_seg(p, a, b) for a, b in self.wires)
                meets_pin = any(p in other.pins for other in self.comps if other is not c)
                if not on_wire and not meets_pin:
                    loose.append("%s@%s pin%d" % (c.name, c.loc, k))
        if loose:
            report.append(("LOOSE", "component pins wired to nothing: %s"
                           % ", ".join(loose)))

        driven = set(self.driverg) | set(self.sw_out)
        for c in self.powers:
            driven.add(self.pnets[c][0])
        for c in self.grounds:
            driven.add(self.pnets[c][0])
        floating = []
        for g in self.gates:
            for k, n in enumerate(self.in_nets(g)):
                if n not in driven:
                    floating.append((g, k, n))
        if floating:
            report.append(("FLOATING", "gate inputs with no driver: %s"
                           % ", ".join("%s in%d net%d" % (self.comps[g].name, k, n)
                                       for g, k, n in floating)))

        sw_inputs = sum(1 for g in self.gates for n in self.in_nets(g) if n in self.sw_out)
        report.append(("INFO", "%d gate inputs are driven by a switch "
                       "(open switch = floating in Logisim)" % sw_inputs))

        multi = [n for n, gs in self.driverg.items() if len(gs) > 1]
        if multi:
            report.append(("CONFLICT", "nets with two gate outputs: %s" % multi))

        consumed = set()
        for g in self.gates:
            consumed.update(self.in_nets(g))
        for l in self.leds:
            consumed.add(self.led_signal(l))
        dead = [g for g in self.gates if self.out_net(g) not in consumed]
        if dead:
            report.append(("DEAD", "gate outputs feeding nothing: %s"
                           % ", ".join("%s@%s" % (self.comps[g].name, self.comps[g].loc)
                                       for g in dead)))

        if getattr(self, "topo_cycle", []):
            report.append(("CYCLE", "combinational loop through %s"
                           % [self.comps[g].name for g in self.topo_cycle]))
        return report


def _gate(name, ins):
    key = name.replace(" Gate", "").upper()
    if not ins:
        return 0
    a = ins[0]
    if key in ("NOT",):
        return 0 if a else 1
    if key in ("BUFFER",):
        return a
    if key == "AND":
        return int(all(ins))
    if key == "NAND":
        return 0 if all(ins) else 1
    if key == "OR":
        return int(any(ins))
    if key == "NOR":
        return 0 if any(ins) else 1
    if key == "XOR":
        r = 0
        for v in ins:
            r ^= v
        return r
    if key == "XNOR":
        r = 0
        for v in ins:
            r ^= v
        return 1 - r
    raise ValueError("unsupported gate %r" % name)


# ------------------------------------------------------------------ orders --

def parse_pin_spec(spec, d):
    """Resolve a pin spec to a component index and a getter function.

    Supported forms:
        swN        - switch index (by position order, 0-based)
        ledN       - LED index (by position order, 0-based)
        pin:LABEL  - Pin component whose label attr equals LABEL
    """
    if spec.startswith("sw"):
        idx = int(spec[2:])
        order = switch_order(d)
        if idx >= len(order):
            raise SystemExit("switch %s out of range (have %d)" % (spec, len(order)))
        return order[idx], "switch"
    if spec.startswith("led"):
        idx = int(spec[3:])
        order = sorted(d.leds, key=lambda i: (d.comps[i].loc[1], d.comps[i].loc[0]))
        if idx >= len(order):
            raise SystemExit("led %s out of range (have %d)" % (spec, len(order)))
        return order[idx], "led"
    if spec.startswith("pin:"):
        label = spec[4:]
        matches = [c.idx for c in d.comps if c.kind == "pin" and c.attrs.get("label") == label]
        if not matches:
            raise SystemExit("no Pin with label %r" % label)
        return matches[0], "pin"
    raise SystemExit("unknown pin spec %r (use swN, ledN, or pin:LABEL)" % spec)


def switch_order(d):
    """Human order: left-to-right, top-to-bottom (the way the editor lists them)."""
    return sorted(d.switches, key=lambda i: (d.comps[i].loc[1] // 20, d.comps[i].loc[0]))


def led_stack(d):
    """Return (sum LEDs LSB->MSB, carry/extra LEDs) using the biggest column."""
    if not d.leds:
        return [], []
    xs = Counter(d.comps[i].loc[0] for i in d.leds)
    column = max(xs, key=lambda x: xs[x])
    stack = sorted([i for i in d.leds if d.comps[i].loc[0] == column],
                   key=lambda i: d.comps[i].loc[1])
    rest = [i for i in d.leds if d.comps[i].loc[0] != column]
    return stack, rest


# --------------------------------------------------------------- commands ---

def cmd_info(args):
    d = Design(args.file, args.circuit)
    print("file      : %s" % d.path)
    print("producer  : Logisim-Evolution %s" % d.source)
    print("circuits  : %s (main = %s)" % (d.circuit_names, d.circuit))
    print("libraries : %s" % ", ".join("%s=%s" % (k, v) for k, v in sorted(d.libs.items())))
    counts = Counter(c.name for c in d.comps)
    print("components:")
    for name, n in sorted(counts.items(), key=lambda kv: (-kv[1], kv[0])):
        print("   %4d  %s" % (n, name))
    print("wires     : %d segments, %d nets" % (len(d.wires), len(d.net_points)))
    print("switches  : %d" % len(d.switches))
    print("LEDs      : %d" % len(d.leds))
    return 0


def cmd_netlist(args):
    d = Design(args.file, args.circuit)
    print("== %s ==" % d.circuit)
    for c in d.comps:
        if not c.pins:
            extra = " text=%r" % c.attrs["text"] if "text" in c.attrs else ""
            print("%-4d %-14s %-10s%s" % (c.idx, c.name, c.loc, extra))
            continue
        names = []
        for k, n in enumerate(d.pnets[c.idx]):
            names.append("net%d" % n)
        role = []
        if c.kind == "gate":
            role = ["in%d" % i for i in range(len(c.pins) - 1)] + ["out"]
        elif c.kind == "switch":
            role = ["left", "right"]
        elif c.kind == "led":
            role = ["signal"]
        print("%-4d %-14s %-10s %s" % (c.idx, c.name, c.loc,
                                        ", ".join("%s=%s" % r for r in zip(role or
                                                                          [str(i) for i in range(len(c.pins))],
                                                                          names))))
    print()
    for level, msg in d.static_checks():
        print("[%s] %s" % (level, msg))
    return 0


def cmd_lights(args):
    d = Design(args.file, args.circuit)
    stack, rest = led_stack(d)
    print("switch order (index -> position):")
    for k, s in enumerate(switch_order(d)):
        print("   sw%-2d comp%-3d @%s   net%d -- net%d"
              % (k, s, d.comps[s].loc, d.sw_left(s), d.sw_right(s)))
    print("sum LEDs, top to bottom:")
    for k, l in enumerate(stack):
        print("   bit%-2d comp%-3d @%s  signal net%d"
              % (k, l, d.comps[l].loc, d.led_signal(l)))
    for l in rest:
        print("   extra comp%-3d @%s  signal net%d"
              % (l, d.comps[l].loc, d.led_signal(l)))
    return 0


def cmd_sim(args):
    d = Design(args.file, args.circuit)
    order = switch_order(d)
    by_label = {"sw%d" % k: s for k, s in enumerate(order)}
    state = {}
    for item in args.set or []:
        key, _, raw = item.partition("=")
        if key not in by_label:
            raise SystemExit("unknown switch %r (use sw0..sw%d)"
                             % (key, len(order) - 1))
        state[by_label[key]] = int(raw)
    val = d.led_values(state)
    for l in d.leds:
        print("LED comp%-3d @%-10s = %d  (signal net%d)"
              % (l, d.comps[l].loc, val[l], d.led_signal(l)))
    if d.last_conflicts:
        print("!! driver conflicts on nets %s" % sorted(d.last_conflicts))
    entries = " ".join("sw%d=%d" % (k, state.get(s, 0)) for k, s in enumerate(order))
    stack, rest = led_stack(d)
    bits = "".join(str(val[l]) for l in reversed(stack))
    extra = "".join(str(val[l]) for l in rest)
    print("state: %s" % entries)
    print("sum LEDs (MSB..LSB) = %s%s" % (extra, bits))
    return 0


def _cone_net(d, net, cache, seen):
    key = ("net", net)
    if key in cache:
        return cache[key]
    res = set()
    if net in d.sw_out:
        res.add(d.sw_out[net])
    for g in d.driverg.get(net, ()):
        res |= _cone_gate(d, g, cache, seen)
    cache[key] = res
    return res


def _cone_gate(d, g, cache, seen):
    key = ("gate", g)
    if key in cache:
        return cache[key]
    if g in seen:
        return set()
    seen = seen | {g}
    res = set()
    for n in d.in_nets(g):
        res |= _cone_net(d, n, cache, seen)
    cache[key] = res
    return res


def cmd_verify(args):
    d = Design(args.file, args.circuit)
    order = switch_order(d)
    stack, rest = led_stack(d)
    nbits = len(stack)
    if nbits < 1:
        raise SystemExit("no LED stack found")
    print("== %s: %d-bit ripple-carry adder check ==" % (d.circuit, nbits))
    print("switches: %d, sum LEDs: %d, extra LEDs: %d"
          % (len(order), len(stack), len(rest)))

    cache = {}
    cones = []
    for l in stack:
        cone = _cone_net(d, d.led_signal(l), cache, frozenset())
        cones.append(cone)

    pairs = []
    prev = set()
    ok = True
    for i, cone in enumerate(cones):
        new = cone - prev
        if len(new) != 2:
            ok = False
            print("bit%d: cone has %d switch(es) new (%s) - expected 2"
                  % (i, len(new), sorted(new)))
            pairs.append(None)
        else:
            pairs.append(sorted(new))
        prev = cone

    for i, p in enumerate(pairs):
        if p is None:
            continue
        print("bit%d: sw%d + sw%d   gates=%s"
              % (i, p[0], p[1], _stage_desc(d, stack[i])))

    if not ok:
        print("\nstructural check FAILED - cannot map switches to operand bits")
        return 1

    # bit i must equal A_i xor B_i xor carry_in under that mapping
    total = 1 << len(order)
    pos = {s: k for k, s in enumerate(order)}   # switch comp idx -> pattern bit
    print("\nverifying all %d input states ..." % total)
    bad = 0
    first = []
    carry_bad = 0
    for pattern in range(total):
        state = {}
        for k, s in enumerate(order):
            state[s] = (pattern >> k) & 1
        val = d.led_values(state)
        a = sum(((pattern >> pos[p[0]]) & 1) << i for i, p in enumerate(pairs))
        b = sum(((pattern >> pos[p[1]]) & 1) << i for i, p in enumerate(pairs))
        expected = a + b
        got = 0
        for i, l in enumerate(stack):
            got |= val[l] << i
        if got != expected & ((1 << nbits) - 1):
            bad += 1
            if len(first) < 8:
                first.append((a, b, expected, got))
        if rest:
            want = 1 if expected >> nbits else 0
            if val[rest[0]] != want:
                carry_bad += 1
    if bad:
        print("MISMATCH on %d/%d states" % (bad, total))
        for a, b, e, g in first:
            print("   %3d + %3d = %3d (expect low %d bits %3d) -> got %d"
                  % (a, b, e, nbits, e & ((1 << nbits) - 1), g))
    else:
        print("sum bits : OK   (0 mismatches over %d states)" % total)
    if rest:
        print("carry    : %s   (%d bad states)"
              % ("OK" if carry_bad == 0 else "BROKEN", carry_bad))

    for level, msg in d.static_checks():
        print("[%s] %s" % (level, msg))
    return 0 if bad == 0 and carry_bad == 0 else 1


def _stage_desc(d, led):
    """Short description of the gate that drives a sum LED."""
    net = d.led_signal(led)
    gs = d.driverg.get(net, [])
    if not gs:
        return "driven by a switch/wire only"
    g = d.comps[gs[0]]
    return "%s@%s" % (g.name, g.loc)


def parse_coord(coord_str):
    """Parse coordinate string like '100,200' to (100, 200) tuple."""
    m = re.match(r'\s*\(\s*(-?\d+)\s*,\s*(-?\d+)\s*\)\s*', coord_str)
    if not m:
        raise SystemExit("invalid coordinate %r (use format: (x,y))" % coord_str)
    return int(m.group(1)), int(m.group(2))


def cmd_verify_table(args):
    """Verify a circuit against a truth table (CSV file).

    Uses coordinate-based input/output specification:
    --when (x,y)=LABEL : input condition - when wire at (x,y) is high
    --then (x,y)=LABEL : expected output - wire at (x,y) should be high

    CSV format: first row is header with input/output names matching --when/--then labels.
    Each subsequent row is a test case with 0/1 values.
    """
    d = Design(args.file, args.circuit)

    # parse input specs: --when (x,y)=LABEL
    inputs = []  # list of (label, net_id)
    for item in args.when:
        coord_str, _, label = item.partition("=")
        if not label:
            raise SystemExit("--when must be (x,y)=LABEL (e.g. (100,200)=A)")
        coord = parse_coord(coord_str)
        net = d.find_net_at(*coord)
        if net is None:
            raise SystemExit("no wire found at %s" % (coord,))
        inputs.append((label, net, coord))

    # parse output specs: --then (x,y)=LABEL
    outputs = []  # list of (label, net_id)
    for item in args.then:
        coord_str, _, label = item.partition("=")
        if not label:
            raise SystemExit("--then must be (x,y)=LABEL (e.g. (300,200)=Sum)")
        coord = parse_coord(coord_str)
        net = d.find_net_at(*coord)
        if net is None:
            raise SystemExit("no wire found at %s" % (coord,))
        outputs.append((label, net, coord))

    # read CSV
    with open(args.table, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = list(reader)

    if not rows:
        raise SystemExit("truth table is empty")

    # validate CSV headers
    expected_headers = {label for label, _, _ in inputs} | {label for label, _, _ in outputs}
    csv_headers = set(rows[0].keys())
    missing = expected_headers - csv_headers
    if missing:
        raise SystemExit("CSV missing columns: %s" % sorted(missing))

    print("== %s: truth-table verification ==" % d.circuit)
    print("inputs : %s" % ", ".join("%s@%s -> net%d" % (lbl, coord, net)
                                     for lbl, net, coord in inputs))
    print("outputs: %s" % ", ".join("%s@%s -> net%d" % (lbl, coord, net)
                                     for lbl, net, coord in outputs))
    print("test cases: %d" % len(rows))

    bad = 0
    first_errors = []
    for row_idx, row in enumerate(rows, 1):
        # build net injections from input columns
        net_injections = {}
        for label, net, coord in inputs:
            val_str = row[label].strip()
            val = int(val_str) if val_str in ("0", "1") else None
            if val is None:
                raise SystemExit("row %d: invalid input value %r for %s" % (row_idx, val_str, label))
            net_injections[net] = val

        # simulate with injections
        val = d.evaluate_with_injections(net_injections)

        # check outputs
        for label, net, coord in outputs:
            expected = int(row[label].strip())
            got = val.get(net, 0)
            if got != expected:
                bad += 1
                if len(first_errors) < 10:
                    inputs_str = ", ".join("%s=%s" % (lbl, row[lbl]) for lbl, _, _ in inputs)
                    first_errors.append("row %d [%s]: %s@%s expected %d, got %d" %
                                        (row_idx, inputs_str, label, coord, expected, got))

    if bad:
        print("\nFAILED: %d mismatch(es)" % bad)
        for err in first_errors:
            print("   " + err)
    else:
        print("\nPASSED: all %d test cases match" % len(rows))

    for level, msg in d.static_checks():
        print("[%s] %s" % (level, msg))
    return 0 if bad == 0 else 1


def build_parser():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="cmd", required=True)

    def common(sp):
        sp.add_argument("file")
        sp.add_argument("--circuit", default=None,
                        help="circuit name (default: <main>)")

    sp = sub.add_parser("info", help="inventory of circuits/components")
    common(sp)
    sp.set_defaults(func=cmd_info)

    sp = sub.add_parser("netlist", help="components with nets + static checks")
    common(sp)
    sp.set_defaults(func=cmd_netlist)

    sp = sub.add_parser("lights", help="switch/LED ordering")
    common(sp)
    sp.set_defaults(func=cmd_lights)

    sp = sub.add_parser("sim", help="evaluate one switch state")
    common(sp)
    sp.add_argument("--set", action="append", metavar="SW=0/1",
                    help="switch state, repeatable (sw0..swN)")
    sp.set_defaults(func=cmd_sim)

    sp = sub.add_parser("verify-adder", help="prove a ripple-carry adder")
    common(sp)
    sp.set_defaults(func=cmd_verify)

    sp = sub.add_parser("verify-table", help="verify circuit against truth table CSV")
    common(sp)
    sp.add_argument("--when", action="append", metavar="(x,y)=LABEL",
                    help="input condition: e.g. (100,200)=A, (100,220)=B")
    sp.add_argument("--then", action="append", metavar="(x,y)=LABEL",
                    help="expected output: e.g. (300,200)=Sum, (300,220)=Cout")
    sp.add_argument("--table", required=True, metavar="CSV",
                    help="truth table CSV file (header row + 0/1 values)")
    sp.set_defaults(func=cmd_verify_table)
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
