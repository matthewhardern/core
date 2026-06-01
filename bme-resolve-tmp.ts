import { readFileSync } from "node:fs"
import { getSourcePortConnectivityMapFromCircuitJson } from "circuit-json-to-connectivity-map"

const a = JSON.parse(readFileSync(process.argv[2]!, "utf8"))
const cj: any[] = a.cj
const traces: any[] = a.traces

// source_port -> source_net name(s), via source_traces
const spNet = new Map<string, Set<string>>()
const netName = new Map<string, string>()
for (const e of cj)
  if (e.type === "source_net") netName.set(e.source_net_id, e.name)
for (const tr of cj.filter((e) => e.type === "source_trace"))
  for (const sp of tr.connected_source_port_ids ?? []) {
    const s = spNet.get(sp) ?? new Set<string>()
    for (const nid of tr.connected_source_net_ids ?? [])
      s.add(netName.get(nid) ?? nid)
    spNet.set(sp, s)
  }

// pg ports
const pgNetIds = new Set(
  cj
    .filter(
      (e) =>
        e.type === "source_net" &&
        (e.is_ground || e.is_power || e.is_positive_voltage_source),
    )
    .map((e) => e.source_net_id),
)
const pgPorts = new Set<string>()
for (const tr of cj.filter((e) => e.type === "source_trace"))
  if ((tr.connected_source_net_ids ?? []).some((n: string) => pgNetIds.has(n)))
    for (const p of tr.connected_source_port_ids ?? []) pgPorts.add(p)

// pcb_port positions
const pos = new Map<string, { x: number; y: number; pp: string }>()
for (const e of cj)
  if (e.type === "pcb_port" && e.source_port_id && typeof e.x === "number")
    pos.set(e.source_port_id, { x: e.x, y: e.y, pp: e.pcb_port_id })
const sp2pp = new Map<string, string>()
for (const [sp, v] of pos) sp2pp.set(sp, v.pp)

// union-find over pcb_port via trace endpoints (oracle tol 0.4)
const uf = new Map<string, string>()
const find = (x: string): string => {
  if (!uf.has(x)) uf.set(x, x)
  let r = x
  while (uf.get(r) !== r) r = uf.get(r)!
  uf.set(x, r)
  return r
}
const ppList = [...pos.values()]
const nearest = (p: any) => {
  let b: string | undefined
  let bd = 0.4
  for (const q of ppList) {
    const d = Math.hypot(q.x - p.x, q.y - p.y)
    if (d < bd) {
      bd = d
      b = q.pp
    }
  }
  return b
}
for (const t of traces) {
  const r = (t.route ?? []).filter((s: any) => typeof s.x === "number")
  if (r.length < 1) continue
  const x = nearest(r[0])
  const y = nearest(r[r.length - 1])
  if (x && y && x !== y) uf.set(find(x), find(y))
}

const intended: any = getSourcePortConnectivityMapFromCircuitJson(cj as any)
for (const [name, ids] of Object.entries<string[]>(intended.netMap)) {
  const real = (ids as string[]).filter((sp) => sp2pp.has(sp))
  if (real.length < 2) continue
  if (real.some((sp) => pgPorts.has(sp))) continue // signal only
  const pieces = new Set(real.map((sp) => find(sp2pp.get(sp)!)))
  if (pieces.size === 1) continue
  console.log(`\nSPLIT netMap group ${name}: ${real.length} pads, ${pieces.size} pieces`)
  for (const sp of real) {
    const piece = find(sp2pp.get(sp)!)
    const sn = [...(spNet.get(sp) ?? [])].join(",") || "(no source_net)"
    console.log(`  pad sp=${sp} piece=${piece.slice(-6)} source_net=${sn}`)
  }
}
console.log("\n(if pads in a split group belong to DIFFERENT source_nets, netMap over-merged = oracle false negative)")
