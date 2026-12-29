#!/usr/bin/env python3
"""Places, routes and pours the AQI carrier board from its schematic's netlist.
Run with KiCad's Python, after make_kicad.py. Coordinates: mm from the board's top left, seen from the FRONT."""
import heapq, math, os, re, subprocess, sys, tempfile
from pathlib import Path
import pcbnew as pn

HERE = Path(__file__).resolve().parent
SHARE = Path(os.environ.get("KICAD10_FOOTPRINT_DIR", "/usr/share/kicad/footprints"))
NAME = "aqi-carrier-rev-a"
W, H, OX, OY = 76.0, 50.0, 100.0, 60.0
SLOTS = [(42.0, 4.5, 16.5), (42.0, 29.5, 45.5)]      # x, y1, y2: keep the XIAO's heat out of the sensors
SLOT_W, POUR_X = 1.5, 40.4                            # no copper pour right of POUR_X
ANT = (13.2, 23.6, 25.7, 35.4)                        # under the C6's aerial
# ref: (x, y, angle, back?)
POS = {
    "DS1": (22, 25, 0, 0), "U3": (57, 11, 0, 0), "U4": (57, 36.5, 0, 0),
    "U1": (10.2, 29.5, 0, 1), "J1": (28.2, 44, 0, 1),
    "U2": (32.2, 29.5, 0, 1), "C3": (28.5, 37.2, 0, 1), "C1": (27.4, 29.5, 90, 1), "C2": (37.2, 29.5, 90, 1),
    "C4": (38, 22.5, 90, 1), "C5": (34.8, 22.5, 90, 1), "R1": (31, 22.5, 90, 1), "R2": (28, 22.5, 90, 1),
    "JP1": (24.8, 14.5, 0, 1), "JP2": (18.0, 14.5, 0, 1), "J2": (35.6, 14.2, 90, 1),
    "TP1": (11, 3.4, 0, 1), "TP2": (16.5, 3.4, 0, 1), "TP3": (22, 3.4, 0, 1), "TP4": (27.5, 3.4, 0, 1), "TP5": (33, 3.4, 0, 1),
    "H1": (3.7, 3.7, 0, 0), "H2": (72.3, 3.7, 0, 0), "H3": (3.7, 46.3, 0, 0), "H4": (72.3, 46.3, 0, 0),
}
WIDTH = {"+5V": 0.6, "+3V3": 0.5, "GND": 0.5}
CLR = 0.2
mm = pn.FromMM
V = lambda x, y: pn.VECTOR2I(mm(OX + x), mm(OY + y))

def netlist():
    with tempfile.TemporaryDirectory() as d:
        f = Path(d) / "n.net"
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "-o", str(f), str(HERE / f"{NAME}.kicad_sch")], check=True, stdout=subprocess.DEVNULL)
        t = f.read_text()
    comps = {}
    for b in re.split(r'\(comp\s', t[t.index("(components"):t.index("(libparts")])[1:]:
        g = lambda k: (re.search(r'\(%s "([^"]*)"' % k, b) or [0, ""])[1]
        comps[g("ref")] = (g("value"), g("footprint"), re.findall(r'\(tstamps "([^"]+)"', b)[-1], '(name "dnp")' in b)
    nets = {}
    for b in re.split(r'\(net\s', t[t.index("(nets"):])[1:]:
        n = re.search(r'\(name "([^"]*)"', b)[1]
        for r, p in re.findall(r'\(node\s*\(ref "([^"]+)"\)\s*\(pin "([^"]+)"', b): nets[r, p] = n
    return comps, nets

def build():
    path = str(HERE / f"{NAME}.kicad_pcb")
    if os.path.exists(path): os.remove(path)
    b = pn.NewBoard(path)
    ds = b.GetDesignSettings()
    ds.m_TrackMinWidth, ds.m_MinClearance, ds.m_CopperEdgeClearance = mm(0.2), mm(0.2), mm(0.4)
    ds.m_ViasMinSize, ds.m_MinThroughDrill = mm(0.6), mm(0.3)
    comps, nets = netlist(); netobj = {}
    for n in sorted(set(nets.values())):
        netobj[n] = pn.NETINFO_ITEM(b, n); b.Add(netobj[n])
    for ref, (value, fpid, ts, dnp) in comps.items():
        lib, name = fpid.split(":")
        f = pn.FootprintLoad(str(HERE / "lib/aqi.pretty" if lib == "aqi" else SHARE / f"{lib}.pretty"), name)
        f.SetFPID(pn.LIB_ID(lib, name)); f.SetReference(ref); f.SetValue(value)
        f.SetPath(pn.KIID_PATH("/" + ts)); f.SetDNP(dnp)
        if ref == "U2": f.SetField("MPN", "AP2112K-3.3TRG1"); f.GetField("MPN").SetVisible(False)
        x, y, a, back = POS[ref]; b.Add(f); f.SetPosition(V(x, y))
        if back: f.Flip(V(x, y), pn.FLIP_DIRECTION_LEFT_RIGHT)
        f.SetOrientationDegrees(f.GetOrientationDegrees() + a)
        for p in f.Pads():
            if (ref, p.GetNumber()) in nets: p.SetNet(netobj[nets[ref, p.GetNumber()]])
        r = f.Reference(); r.SetTextSize(pn.VECTOR2I(mm(0.8), mm(0.8))); r.SetTextThickness(mm(0.15))
        if ref[0] == "H" or ref[:2] == "TP" or ref in ("U3", "U4", "DS1"): r.SetVisible(False)
    def shape(kind, layer, w, *pts, mid=None):
        s = pn.PCB_SHAPE(b, kind); s.SetLayer(layer); s.SetWidth(mm(w)); 
        if mid: s.SetArcGeometry(V(*pts[0]), V(*mid), V(*pts[1]))
        else: s.SetStart(V(*pts[0])); s.SetEnd(V(*pts[1]))
        b.Add(s)
    E, R, k = pn.Edge_Cuts, 3.0, 3.0 * (1 - math.sqrt(.5))
    seg = lambda *p: shape(pn.SHAPE_T_SEGMENT, E, 0.1, *p)
    arc = lambda a, m, c: shape(pn.SHAPE_T_ARC, E, 0.1, a, c, mid=m)
    seg((R, 0), (W-R, 0)); arc((W-R, 0), (W-k, k), (W, R)); seg((W, R), (W, H-R)); arc((W, H-R), (W-k, H-k), (W-R, H))
    seg((W-R, H), (R, H)); arc((R, H), (k, H-k), (0, H-R)); seg((0, H-R), (0, R)); arc((0, R), (k, k), (R, 0))
    for x, y1, y2 in SLOTS:
        r = SLOT_W / 2; seg((x-r, y1), (x-r, y2)); seg((x+r, y1), (x+r, y2))
        arc((x-r, y1), (x, y1-r), (x+r, y1)); arc((x-r, y2), (x, y2+r), (x+r, y2))
    def zone(pts, net=None):
        z = pn.ZONE(b); ls = pn.LSET(); ls.AddLayer(pn.F_Cu); ls.AddLayer(pn.B_Cu); z.SetLayerSet(ls)
        o = z.Outline(); o.NewOutline()
        for p in pts: o.Append(V(*p))
        if net: z.SetNet(netobj[net]); z.SetLocalClearance(mm(0.3)); z.SetMinThickness(mm(0.25)); z.SetZoneName("GND")
        else:
            z.SetIsRuleArea(True); z.SetZoneName("aerial"); z.SetDoNotAllowZoneFills(True); z.SetDoNotAllowTracks(True)
            z.SetDoNotAllowVias(True); z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False)
        b.Add(z)
    box = lambda x1, y1, x2, y2: [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]
    zone(box(0.5, 0.5, POUR_X, H-0.5), "GND"); zone(box(*ANT))
    def text(t, x, y, size=1.0, back=False, just=0):
        s = pn.PCB_TEXT(b); s.SetText(t); s.SetPosition(V(x, y)); s.SetLayer(pn.B_SilkS if back else pn.F_SilkS)
        s.SetTextSize(pn.VECTOR2I(mm(size), mm(size))); s.SetTextThickness(mm(max(0.15, size*0.15))); s.SetMirrored(back)
        b.Add(s)
    text("AQI carrier  rev A  2026-12", 22, 47.6, 1.0)
    for t, x, y in (("BME688 gas", 57, 6), ("SCD43 CO2", 57, 42), ("1.3in OLED", 22, 26)): text(t, x, y)
    for t, r in zip(("5V", "3V3", "GND", "SDA", "SCL"), range(1, 6)): text(t, POS[f"TP{r}"][0], 5.5, 0.8, True)
    text("SCREEN PINS: GND VCC = both 1-2", 21.5, 17.2, 0.8, True); text("VCC GND = both 2-3", 21.5, 18.5, 0.8, True)
    for t, i in zip(("5V", "GND", "TX", "RX"), "1234"):
        p = b.FindFootprintByReference("J1").FindPadByNumber(i).GetPosition()
        text(t, pn.ToMM(p.x)-OX, 48.7, 0.8, True)
    route(b, netobj)
    b.FindFootprintByReference("U2").FindPadByNumber("2").SetLocalZoneConnection(pn.ZONE_CONNECTION_FULL)
    b.Save(path)
    b = pn.LoadBoard(path)                           # fill only once the holes and edges are known
    pn.ZONE_FILLER(b).Fill(b.Zones()); b.Save(path)

# ---------- small two-layer grid router ----------
G = 0.25
def route(b, netobj):
    nx, ny = int(W/G)+1, int(H/G)+1
    pads = []
    for f in b.GetFootprints():
        for p in f.Pads():
            c = p.GetPosition(); bb = p.GetBoundingBox()
            box = [pn.ToMM(v) for v in (bb.GetLeft()-mm(OX), bb.GetTop()-mm(OY), bb.GetRight()-mm(OX), bb.GetBottom()-mm(OY))]
            pads.append((p.GetNetname(), box, [p.IsOnLayer(pn.F_Cu), p.IsOnLayer(pn.B_Cu)], (pn.ToMM(c.x)-OX, pn.ToMM(c.y)-OY)))
    done = []                                        # (net, layer or None for via, x1, y1, x2, y2, half width)
    def blocked(net, half, via=False):
        """Where a track (or via) of this half width can't go. Vias also stay off every surface pad."""
        g = [bytearray(nx*ny), bytearray(nx*ny)]
        def stamp(ls, x1, y1, x2, y2, m, seg=None):
            for i in range(max(0, math.ceil((x1-m)/G)), min(nx-1, int((x2+m)/G))+1):
                for j in range(max(0, math.ceil((y1-m)/G)), min(ny-1, int((y2+m)/G))+1):
                    px, py = i*G, j*G
                    if seg:
                        ax, ay, bx, by = seg; dx, dy = bx-ax, by-ay; L = dx*dx+dy*dy
                        t = max(0, min(1, ((px-ax)*dx+(py-ay)*dy)/L)) if L else 0
                        d = math.hypot(px-ax-t*dx, py-ay-t*dy)
                    else: d = math.hypot(max(x1-px, 0, px-x2), max(y1-py, 0, py-y2))
                    if d < m - 1e-6:
                        for l in ls: g[l][i*ny+j] = 1
        for n, bx, on, _ in pads:
            if n != net or not n or (via and not all(on)): stamp([l for l in (0, 1) if on[l]], *bx, half + (0.3 if not n else 0.1 if n == net else CLR))
        for n, l, x1, y1, x2, y2, h in done:
            if n != net: stamp((0, 1) if l is None else (l,), min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2), half+h+CLR, (x1, y1, x2, y2))
        e = 0.45 + half
        for x, y1, y2 in SLOTS: stamp((0, 1), x-.75, y1-.75, x+.75, y2+.75, e)
        stamp((0, 1), *ANT, half + 0.1)
        for i in range(nx):
            for j in range(ny):
                if i*G < e or j*G < e or i*G > W-e or j*G > H-e: g[0][i*ny+j] = g[1][i*ny+j] = 1
        return g
    def add(net, l, x1, y1, x2, y2, w):
        if l is None:
            v = pn.PCB_VIA(b); v.SetPosition(V(x1, y1)); v.SetDrill(mm(0.3)); v.SetWidth(mm(0.6)); v.SetNet(netobj[net]); b.Add(v)
            done.append((net, None, x1, y1, x1, y1, 0.3))
        else:
            t = pn.PCB_TRACK(b); t.SetStart(V(x1, y1)); t.SetEnd(V(x2, y2)); t.SetWidth(mm(w)); t.SetLayer((pn.F_Cu, pn.B_Cu)[l]); t.SetNet(netobj[net]); b.Add(t)
            done.append((net, l, x1, y1, x2, y2, w/2))
    def connect(net, groups, w):
        """Join pad groups (lists of (x, y, layers)) one at a time to the first."""
        tree = {(l, round(x/G), round(y/G)) for x, y, ls in groups[0] for l in ls}
        exact = {(round(x/G), round(y/G)): (x, y) for gr in groups for x, y, _ in gr}
        todo = groups[1:]
        while todo:
            g, gv = blocked(net, w/2), blocked(net, 0.3, True)
            goal = {(l, round(x/G), round(y/G)): k for k, gr in enumerate(todo) for x, y, ls in gr for l in ls}
            dist = {s: 0 for s in tree}; prev = {}; q = [(0, s) for s in tree]; heapq.heapify(q); end = None
            while q:
                d, s = heapq.heappop(q)
                if d > dist[s]: continue
                if s in goal: end = s; break
                l, i, j = s
                for dx, dy, c in ((1,0,1),(-1,0,1),(0,1,1),(0,-1,1),(1,1,1.414),(1,-1,1.414),(-1,1,1.414),(-1,-1,1.414)):
                    a, e = i+dx, j+dy
                    if not (0 <= a < nx and 0 <= e < ny) or (g[l][a*ny+e] and (l, a, e) not in goal): continue
                    # prefer the front, so the back pour stays whole
                    t = (l, a, e); nd = d + c*(1.0 if l == 0 else 1.6)
                    if s in prev and (i-prev[s][1], j-prev[s][2]) != (dx, dy): nd += 0.3
                    if nd < dist.get(t, 1e9): dist[t] = nd; prev[t] = s; heapq.heappush(q, (nd, t))
                if not gv[0][i*ny+j] and not gv[1][i*ny+j]:
                    t = (1-l, i, j); nd = d + 12
                    if nd < dist.get(t, 1e9): dist[t] = nd; prev[t] = s; heapq.heappush(q, (nd, t))
            if end is None: raise SystemExit(f"could not route {net}")
            path = [end]
            while path[-1] in prev: path.append(prev[path[-1]])
            tree |= set(path)
            pt = lambda s: exact.get(s[1:], (s[1]*G, s[2]*G))
            k = 0
            while k < len(path)-1:
                if path[k][0] != path[k+1][0]:
                    add(net, None, *pt(path[k]), 0, 0, 0)
                    k += 1; continue
                m = k+1; step = (path[m][1]-path[k][1], path[m][2]-path[k][2])
                while m < len(path)-1 and path[m+1][0] == path[k][0] and path[m][1:] not in exact and (path[m+1][1]-path[m][1], path[m+1][2]-path[m][2]) == step: m += 1
                add(net, path[k][0], *pt(path[k]), *pt(path[m]), w); k = m
            grp = todo.pop(goal[end]); tree |= {(l, round(x/G), round(y/G)) for x, y, ls in grp for l in ls}
    def pads_of(net):
        out = {}
        for n, bx, on, c in pads:
            if n == net: out.setdefault(c, set()).update(l for l in (0, 1) if on[l])
        return [[(x, y, sorted(ls))] for (x, y), ls in out.items()]
    # ground outside the pour (the two sensors) needs a track; the rest gets stitched to the pour
    for net in ("+5V", "+3V3", "SDA", "SCL", "PMS_TX", "PMS_RX", "OLED_P1", "OLED_P2"):
        name = next(n for n in netobj if n.lstrip("/") == net)
        connect(name, pads_of(name), WIDTH.get(net, 0.25))
    gnd = pads_of("GND"); far = [g for g in gnd if g[0][0] > POUR_X]; near = [g for g in gnd if g[0][0] <= POUR_X]
    near.sort(key=lambda g: -g[0][0]); connect("GND", far + [near[0]], 0.5)
    g = blocked("GND", 0.3, True)
    clear = lambda x, y: all(math.hypot(x-c[0], y-c[1]) > 1.8 for _, _, _, c in pads)
    spots = [(round(27.5/G), round(40.5/G))]           # ties J1's patch of front copper to the back
    spots += [(i, j) for i in range(4, int(POUR_X/G)-2, 24) for j in range(6, ny-4, 24)]
    for i, j in spots:
        corner = i*G < 4 and not 4 < j*G < H-4
        if not g[0][i*ny+j] and not g[1][i*ny+j] and clear(i*G, j*G) and not corner: add("GND", None, i*G, j*G, 0, 0, 0)

if __name__ == "__main__":
    build()
