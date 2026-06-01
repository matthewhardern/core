// Diff the packInput built by core's convertCircuitJsonToPackOutput vs the
// spike-style hand mint, to explain why one recovers and the other doesn't.
import { readFileSync } from "node:fs"
import {
  convertCircuitJsonToPackOutput,
  convertPackOutputToPackInput,
} from "calculate-packing"

const cj: any[] = JSON.parse(readFileSync(process.argv[2]!, "utf8"))
const byType = (t: string) => cj.filter((e) => e.type === t)

const summarize = (label: string, pi: any) => {
  const comps = pi.components ?? []
  const nets = new Set<string>()
  let padCount = 0
  for (const c of comps)
    for (const p of c.pads ?? []) {
      nets.add(p.networkId)
      padCount++
    }
  const staticN = comps.filter((c: any) => c.isStatic).length
  console.log(
    `\n[${label}] components=${comps.length} static=${staticN} pads=${padCount} distinctNets=${nets.size} minGap=${pi.minGap} bounds=${pi.bounds ? "yes" : "NONE"}`,
  )
  return nets
}

// --- core convert path ---
const connectorIds = byType("pcb_component")
  .filter((pc) => {
    const scn = byType("source_component").find(
      (s) => s.source_component_id === pc.source_component_id,
    )?.name
    return /^(J|CONN|P|SW|USB|JST)/i.test(scn ?? "")
  })
  .map((pc) => pc.pcb_component_id)
const rootGroup =
  byType("source_group").find((e) => !e.parent_source_group_id) ??
  byType("source_group")[0]
const corePI: any = {
  ...convertPackOutputToPackInput(
    convertCircuitJsonToPackOutput(cj as any, {
      source_group_id: rootGroup?.source_group_id,
      staticPcbComponentIds: connectorIds,
    } as any),
  ),
  minGap: 0.3,
}
const coreNets = summarize("core convert (minGap 0.3, no bounds)", corePI)

// --- spike mint path ---
const pcbPorts = new Map(byType("pcb_port").map((p) => [p.pcb_port_id, p]))
const sourcePorts = new Map(byType("source_port").map((p) => [p.source_port_id, p]))
const portNet = new Map<string, string>()
for (const tr of byType("source_trace")) {
  const key = tr.subcircuit_connectivity_map_key
  if (key) for (const spid of tr.connected_source_port_ids ?? []) portNet.set(spid, key)
}
let u = 0
const netOf = (id?: string) => {
  if (id) {
    const pp = pcbPorts.get(id)
    if (pp?.source_port_id) {
      const ft = portNet.get(pp.source_port_id)
      if (ft) return ft
      const sp = sourcePorts.get(pp.source_port_id)
      if (sp?.subcircuit_connectivity_map_key) return sp.subcircuit_connectivity_map_key
    }
  }
  return `u${u++}`
}
const padsByComp = new Map<string, any[]>()
for (const p of [...byType("pcb_smtpad"), ...byType("pcb_plated_hole")]) {
  const arr = padsByComp.get(p.pcb_component_id) ?? []
  arr.push(p)
  padsByComp.set(p.pcb_component_id, arr)
}
const spikeComps: any[] = []
for (const pc of byType("pcb_component")) {
  const cpads = padsByComp.get(pc.pcb_component_id) ?? []
  if (!cpads.length) continue
  const center = pc.center ?? { x: 0, y: 0 }
  spikeComps.push({
    componentId: pc.pcb_component_id,
    pads: cpads.map((pd: any) => ({
      padId: pd.pcb_smtpad_id ?? pd.pcb_plated_hole_id,
      networkId: netOf(pd.pcb_port_id),
      offset: { x: pd.x - center.x, y: pd.y - center.y },
    })),
    isStatic: connectorIds.includes(pc.pcb_component_id),
  })
}
const spikeNets = summarize("spike mint (minGap 1.0, bounds yes)", {
  components: spikeComps,
  minGap: 1.0,
  bounds: { minX: 0 },
})

// where do the network groupings differ?
console.log(
  `\nnets only in core: ${[...coreNets].filter((n) => !spikeNets.has(n)).length}, only in spike: ${[...spikeNets].filter((n) => !coreNets.has(n)).length}`,
)
console.log("sample core nets:", [...coreNets].slice(0, 8))
console.log("sample spike nets:", [...spikeNets].slice(0, 8))
