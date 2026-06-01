// Validate the core route-feedback module recovers a board the base placement
// fails. Builds the packInput via core's OWN convert functions (connectors
// pinned, like the spike's ANCHOR=connectors), runs the refine loop, then checks
// signal-net connectivity with an independent oracle. Run from core:
//   bun validate-route-feedback.ts <circuit-json-path>
import { readFileSync } from "node:fs"
import { pack, type PackInput } from "calculate-packing"
import { identity } from "transformation-matrix"
import {
  findBestPackOutputViaRouteFeedback,
  buildCandidateCircuitJson,
} from "lib/components/primitive-components/Group/Group_doInitialPcbLayoutPack/findBestPackOutputViaRouteFeedback"
import { CapacityMeshSolver } from "@tscircuit/capacity-autorouter"
import { getSimpleRouteJsonFromCircuitJson } from "lib/utils/autorouting/getSimpleRouteJsonFromCircuitJson"

const path = process.argv[2]!
const cj: any[] = JSON.parse(readFileSync(path, "utf8"))

// Spike-style mint (connectors pinned) - the KNOWN-GOOD packInput, to isolate
// the module's loop+candidate-builder from core's convert path.
const byType = (t: string) => cj.filter((e) => e.type === t)
const traceW: number[] = []
for (const e of byType("pcb_trace"))
  for (const p of e.route ?? [])
    if (typeof p.width === "number") traceW.push(p.width)
traceW.sort((a, b) => a - b)
const medW = traceW.length ? traceW[Math.floor(traceW.length / 2)]! : 0.15
const minGap = Math.max(0.2, Math.min(1.0, 3 * medW))
const pcbPorts = new Map(byType("pcb_port").map((p) => [p.pcb_port_id, p]))
const sourcePorts = new Map(byType("source_port").map((p) => [p.source_port_id, p]))
const sourceComps = new Map(
  byType("source_component").map((s) => [s.source_component_id, s]),
)
const portNet = new Map<string, string>()
for (const tr of byType("source_trace")) {
  const key = tr.subcircuit_connectivity_map_key
  if (!key) continue
  for (const spid of tr.connected_source_port_ids ?? []) portNet.set(spid, key)
}
let u = 0
const netOf = (pcbPortId?: string): string => {
  if (pcbPortId) {
    const pp = pcbPorts.get(pcbPortId)
    if (pp?.source_port_id) {
      const fromTrace = portNet.get(pp.source_port_id)
      if (fromTrace) return fromTrace
      const sp = sourcePorts.get(pp.source_port_id)
      if (sp?.subcircuit_connectivity_map_key)
        return sp.subcircuit_connectivity_map_key
    }
  }
  return `u${u++}`
}
const padSize = (e: any) => {
  const d = e.width ?? (e.radius ? e.radius * 2 : null) ?? e.outer_diameter ?? 0.5
  const d2 = e.height ?? (e.radius ? e.radius * 2 : null) ?? e.outer_diameter ?? d
  return { x: d, y: d2 }
}
const padsByComp = new Map<string, any[]>()
for (const p of [...byType("pcb_smtpad"), ...byType("pcb_plated_hole")]) {
  const arr = padsByComp.get(p.pcb_component_id) ?? []
  arr.push(p)
  padsByComp.set(p.pcb_component_id, arr)
}
let nConn = 0
const components: PackInput["components"] = []
for (const pc of byType("pcb_component")) {
  const cpads = padsByComp.get(pc.pcb_component_id) ?? []
  if (cpads.length === 0) continue
  const center = pc.center ?? { x: 0, y: 0 }
  const padList = cpads.map((pd: any, i: number) => ({
    padId: pd.pcb_smtpad_id ?? pd.pcb_plated_hole_id ?? `${pc.pcb_component_id}_${i}`,
    networkId: netOf(pd.pcb_port_id),
    type: "rect" as const,
    size: padSize(pd),
    offset: { x: pd.x - center.x, y: pd.y - center.y },
  }))
  const name: string = sourceComps.get(pc.source_component_id)?.name ?? ""
  const isConnector = /^(J|CONN|P|SW|USB|JST)/i.test(name)
  if (isConnector) nConn++
  components.push({
    componentId: pc.pcb_component_id,
    pads: padList,
    ...(isConnector ? { isStatic: true, center: { x: center.x, y: center.y } } : {}),
  } as any)
}
const board = byType("pcb_board")[0]
const bounds = board
  ? {
      minX: (board.center?.x ?? 0) - board.width / 2,
      maxX: (board.center?.x ?? 0) + board.width / 2,
      minY: (board.center?.y ?? 0) - board.height / 2,
      maxY: (board.center?.y ?? 0) + board.height / 2,
    }
  : undefined
console.log(`pinned connectors: ${nConn} / ${components.length} components, minGap=${minGap.toFixed(2)}`)
const packInput: PackInput = {
  components,
  bounds,
  minGap,
  packOrderStrategy: "largest_to_smallest",
  packPlacementStrategy: "minimum_sum_squared_distance_to_network",
} as any

const best = findBestPackOutputViaRouteFeedback({
  baseCircuitJson: cj,
  packInput,
  globalTransform: identity(),
  maxIters: 16,
  log: (m) => console.log(m),
})

// Independent signal-net oracle on the committed placement.
const applied = buildCandidateCircuitJson(cj, best, identity())
const srj = (
  getSimpleRouteJsonFromCircuitJson({ circuitJson: applied }) as any
).simpleRouteJson
const solver: any = new CapacityMeshSolver(srj)
let steps = 0
while (!solver.solved && !solver.failed && steps < 300_000) {
  solver.step()
  steps++
}
const traces: any[] = solver.solved
  ? (solver.getOutputSimpleRouteJson().traces ?? [])
  : []

const nets = applied.filter((e) => e.type === "source_net")
const pgNetIds = new Set(
  nets
    .filter((n) => n.is_ground || n.is_power || n.is_positive_voltage_source)
    .map((n) => n.source_net_id),
)
const netPorts = new Map<string, Set<string>>()
for (const n of nets) netPorts.set(n.source_net_id, new Set())
for (const tr of applied.filter((e) => e.type === "source_trace"))
  for (const nid of tr.connected_source_net_ids ?? [])
    if (netPorts.has(nid))
      for (const sp of tr.connected_source_port_ids ?? [])
        netPorts.get(nid)!.add(sp)
const pos = new Map<string, { x: number; y: number; pp: string }>()
for (const e of applied)
  if (e.type === "pcb_port" && e.source_port_id && typeof e.x === "number")
    pos.set(e.source_port_id, { x: e.x, y: e.y, pp: e.pcb_port_id })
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
  const a = nearest(r[0])
  const b = nearest(r[r.length - 1])
  if (a && b && a !== b) uf.set(find(a), find(b))
}
let sig = 0
let sigOk = 0
for (const n of nets) {
  if (pgNetIds.has(n.source_net_id)) continue
  const sps = [...netPorts.get(n.source_net_id)!].filter((sp) => pos.has(sp))
  if (sps.length < 2) continue
  sig++
  if (new Set(sps.map((sp) => find(pos.get(sp)!.pp))).size === 1) sigOk++
}
console.log(`\nORACLE: signal nets fully joined ${sigOk}/${sig} (router solved=${solver.solved})`)
