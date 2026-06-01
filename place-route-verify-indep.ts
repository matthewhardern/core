// INDEPENDENT re-verification of the loop-best artifact. Deliberately written
// differently from the spike's oracle: nets are derived from source_net
// membership (not getSourcePortConnectivityMapFromCircuitJson), endpoints are
// matched at a different tolerance, and union-find is re-implemented. If this
// agrees with the oracle (5/5 signal joined), the claim is corroborated.
import { readFileSync } from "node:fs"
const a = JSON.parse(readFileSync(process.argv[2]!, "utf8"))
const cj: any[] = a.cj
const traces: any[] = a.traces

const byType = (t: string) => cj.filter((e) => e.type === t)
const nets = byType("source_net")
const sTraces = byType("source_trace")

// net -> set of source_port_ids, via source_traces referencing that net
const netPorts = new Map<string, Set<string>>()
for (const n of nets) netPorts.set(n.source_net_id, new Set())
for (const tr of sTraces)
  for (const nid of tr.connected_source_net_ids ?? [])
    if (netPorts.has(nid))
      for (const sp of tr.connected_source_port_ids ?? [])
        netPorts.get(nid)!.add(sp)

// source_port_id -> pcb_port position
const pos = new Map<string, { x: number; y: number; pp: string }>()
for (const e of cj)
  if (e.type === "pcb_port" && e.source_port_id && typeof e.x === "number")
    pos.set(e.source_port_id, { x: e.x, y: e.y, pp: e.pcb_port_id })

// union-find over pcb_port_ids, joined by trace endpoints (tol 0.3mm)
const uf = new Map<string, string>()
const find = (x: string): string => {
  if (!uf.has(x)) uf.set(x, x)
  let r = x
  while (uf.get(r) !== r) r = uf.get(r)!
  uf.set(x, r)
  return r
}
const union = (x: string, y: string) => uf.set(find(x), find(y))
const ppList = [...pos.values()]
const nearest = (p: any): string | undefined => {
  let best: string | undefined
  let bd = 0.3
  for (const q of ppList) {
    const d = Math.hypot(q.x - p.x, q.y - p.y)
    if (d < bd) {
      bd = d
      best = q.pp
    }
  }
  return best
}
for (const t of traces) {
  const r = (t.route ?? []).filter((s: any) => typeof s.x === "number")
  if (r.length < 1) continue
  const x = nearest(r[0])
  const y = nearest(r[r.length - 1])
  if (x && y && x !== y) union(x, y)
}

let sig = 0,
  sigOk = 0,
  pg = 0,
  pgOk = 0
for (const n of nets) {
  const sps = [...netPorts.get(n.source_net_id)!].filter((sp) => pos.has(sp))
  if (sps.length < 2) continue
  const pieces = new Set(sps.map((sp) => find(pos.get(sp)!.pp))).size
  const ok = pieces === 1
  const isPG = !!(n.is_ground || n.is_power || n.is_positive_voltage_source)
  if (isPG) {
    pg++
    if (ok) pgOk++
  } else {
    sig++
    if (ok) sigOk++
  }
  console.log(
    `${isPG ? "POWER " : "SIGNAL"} ${String(n.name).padEnd(8)} ${sps.length} pads -> ${pieces} piece(s) ${ok ? "JOINED" : "SPLIT"}`,
  )
}
console.log(
  `\nINDEPENDENT VERDICT: signal nets fully joined ${sigOk}/${sig} | power nets fully joined ${pgOk}/${pg}`,
)
