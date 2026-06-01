import { readFileSync } from "node:fs"
import { getSourcePortConnectivityMapFromCircuitJson } from "circuit-json-to-connectivity-map"

const path = process.argv[2]!
const cj: any[] = JSON.parse(readFileSync(path, "utf8"))

const nets = cj.filter((e) => e.type === "source_net")
console.log(`\n=== source_nets (${nets.length}) ===`)
for (const n of nets) {
  console.log(
    `${n.source_net_id}  name=${JSON.stringify(n.name)}  is_ground=${!!n.is_ground} is_power=${!!n.is_power} is_pos=${!!n.is_positive_voltage_source}`,
  )
}

const traces = cj.filter((e) => e.type === "source_trace")
console.log(`\n=== source_traces: ${traces.length} ===`)

// pg port set the oracle uses
const pgNetIds = new Set(
  nets
    .filter((n) => n.is_ground || n.is_power || n.is_positive_voltage_source)
    .map((n) => n.source_net_id),
)
const pgPorts = new Set<string>()
for (const tr of traces)
  if ((tr.connected_source_net_ids ?? []).some((x: string) => pgNetIds.has(x)))
    for (const p of tr.connected_source_port_ids ?? []) pgPorts.add(p)

// pcb pad presence per source port (mirror oracle's realPads filter)
const sp2pp = new Map<string, string>()
for (const e of cj)
  if (e.type === "pcb_port" && e.source_port_id)
    sp2pp.set(e.source_port_id, e.pcb_port_id)

const intended: any = getSourcePortConnectivityMapFromCircuitJson(cj as any)
console.log(`\n=== netMap (oracle grouping) ===`)
let sig = 0,
  pg = 0
for (const [name, ids] of Object.entries<string[]>(intended.netMap)) {
  const realPads = (ids as string[]).filter((sp) => sp2pp.has(sp))
  const isPG = realPads.some((sp) => pgPorts.has(sp))
  const tag = realPads.length < 2 ? "skip(<2 pads)" : isPG ? "PG" : "SIGNAL"
  if (realPads.length >= 2) isPG ? pg++ : sig++
  console.log(
    `${name}: ${ids.length} ports, ${realPads.length} with pads -> ${tag}`,
  )
}
console.log(`\nORACLE COUNT: signal=${sig} pg=${pg}`)
