/**
 * STAGE 1 spike (scratch, graduates into core/lib once proven): the inner
 * place-route feedback loop.
 *
 *   pack (anchored) -> build routing problem -> route -> read congestion mesh
 *   -> turn hot cells into repulsion obstacles -> re-pack -> re-route ...
 *
 * Lever: spatial repulsion via PackInput.obstacles (the weightedConnections
 * magnitude is a no-op, confirmed by probe). Accept gate is monotone on a
 * congestion cost while connection-coverage must not drop. Run from core:
 *   bun place-route-loop.ts
 */
import { readFileSync, writeFileSync } from "node:fs"
import { pack, type PackInput, type PackOutput } from "calculate-packing"
import {
  CapacityMeshSolver,
  convertSrjToGraphicsObject,
} from "@tscircuit/capacity-autorouter"
import { getSvgFromGraphicsObject } from "graphics-debug"
import sharp from "sharp"
import {
  PcbConnectivityMap,
  getSourcePortConnectivityMapFromCircuitJson,
} from "circuit-json-to-connectivity-map"
import { getSimpleRouteJsonFromCircuitJson } from "./lib/utils/autorouting/getSimpleRouteJsonFromCircuitJson"

const LAYER = "top"
const SECOND_LAYER = "bottom"

// ----------------------------------------------------------------------------
// Synthetic congestion-prone anchored board: two fixed chips, many movable
// passives whose nets fan through the gap between them so a naive pack crowds
// the centre. Tight bounds force contention the router will report as hot.
// ----------------------------------------------------------------------------
function syntheticBoard(nPassive = 14): PackInput {
  const components: PackInput["components"] = []
  const spread = (i: number, n: number) => -9 + (18 * i) / Math.max(1, n - 1)

  // chip A (left, fixed) with one shared "hub" pin every net hangs off
  components.push({
    componentId: "A",
    isStatic: true,
    center: { x: -13, y: 0 },
    pads: [
      { padId: "A_hub", networkId: "HUB", type: "rect", size: { x: 1, y: 1 }, offset: { x: 3, y: 0 } },
      ...Array.from({ length: nPassive }, (_, i) => ({
        padId: `A_${i}`,
        networkId: `nA${i}`,
        type: "rect" as const,
        size: { x: 0.8, y: 0.8 },
        offset: { x: 3, y: spread(i, nPassive) },
      })),
    ],
  })
  // chip B (right, fixed)
  components.push({
    componentId: "B",
    isStatic: true,
    center: { x: 13, y: 0 },
    pads: [
      { padId: "B_hub", networkId: "HUB", type: "rect", size: { x: 1, y: 1 }, offset: { x: -3, y: 0 } },
      ...Array.from({ length: nPassive }, (_, i) => ({
        padId: `B_${i}`,
        networkId: `nB${i}`,
        type: "rect" as const,
        size: { x: 0.8, y: 0.8 },
        offset: { x: -3, y: spread(i, nPassive) },
      })),
    ],
  })
  // movable passives: each bridges nA{i} (-> A) and nB{i} (-> B); one pad also
  // on the shared HUB net so they all get pulled toward the centre hub.
  for (let i = 0; i < nPassive; i++) {
    components.push({
      componentId: `P${i}`,
      pads: [
        { padId: `P${i}_a`, networkId: `nA${i}`, type: "rect", size: { x: 0.6, y: 0.5 }, offset: { x: -0.7, y: 0 } },
        { padId: `P${i}_b`, networkId: i % 2 === 0 ? `nB${i}` : "HUB", type: "rect", size: { x: 0.6, y: 0.5 }, offset: { x: 0.7, y: 0 } },
      ],
    })
  }

  return {
    components,
    bounds: { minX: -20, maxX: 20, minY: -13, maxY: 13 },
    minGap: 0.4,
    packOrderStrategy: "largest_to_smallest",
    packPlacementStrategy: "minimum_sum_squared_distance_to_network",
  }
}

// ----------------------------------------------------------------------------
// Build a SimpleRouteJson straight from a PackOutput. Connections = nets;
// obstacles = component bodies (so wires must route around parts -> contention).
// ----------------------------------------------------------------------------
function buildSrj(out: PackOutput, bounds: PackInput["bounds"], layerCount = 4) {
  const netPoints = new Map<string, Array<{ x: number; y: number }>>()
  const obstacles: any[] = []
  for (const c of out.components) {
    const xs: number[] = []
    const ys: number[] = []
    for (const p of c.pads) {
      const pt = { x: p.absoluteCenter.x, y: p.absoluteCenter.y }
      const arr = netPoints.get(p.networkId) ?? []
      arr.push(pt)
      netPoints.set(p.networkId, arr)
      xs.push(pt.x)
      ys.push(pt.y)
    }
    // component body obstacle (connectedTo = its nets, so its own pads aren't blocked)
    const minX = Math.min(...xs), maxX = Math.max(...xs)
    const minY = Math.min(...ys), maxY = Math.max(...ys)
    obstacles.push({
      obstacleId: `body_${c.componentId}`,
      type: "rect",
      layers: [LAYER, SECOND_LAYER],
      center: { x: (minX + maxX) / 2, y: (minY + maxY) / 2 },
      width: Math.max(0.6, maxX - minX) + 0.4,
      height: Math.max(0.6, maxY - minY) + 0.4,
      connectedTo: [...new Set(c.pads.map((p) => p.networkId))],
    })
  }
  const connections: any[] = []
  for (const [netId, pts] of netPoints) {
    if (pts.length < 2) continue
    connections.push({
      name: netId,
      pointsToConnect: pts.map((p) => ({ x: p.x, y: p.y, layer: LAYER })),
    })
  }
  return {
    layerCount,
    minTraceWidth: 0.15,
    obstacles,
    connections,
    bounds: bounds!,
  }
}

type Score = {
  solved: boolean
  steps: number
  coverage: number
  total: number
  missing: number
  peakPf: number
  nFail: number
  failCost: number
  heat: Array<{ id: string; x: number; y: number; w: number; h: number; pf: number }>
}

// Pf threshold above which a mesh node counts as a routing-failure hotspot.
const PF_HOT = 0.05

function routeAndScore(srj: any): Score {
  const solver: any = new CapacityMeshSolver(srj)
  let steps = 0
  while (!solver.solved && !solver.failed && steps < 300_000) {
    solver.step()
    steps++
  }
  const out: any = solver.solved ? (solver.getOutputSimpleRouteJson?.() ?? {}) : {}
  const total = srj.connections.length
  // connection-coverage: distinct connection_names that produced >=1 trace
  const covered = new Set<string>(
    (out.traces ?? []).map((t: any) => t.connection_name).filter(Boolean),
  )
  const coverage = total ? covered.size / total : 1

  // ROUTABILITY signal: per-node Pf (probability-of-failure) from the router's
  // own pathing solver. Pf concentrates at the actual failure loci and is ~0
  // when the board routes, so it predicts routability far better than raw
  // density. failCost (sum + peak Pf) is the thing to minimize toward a solve.
  const nodes: any[] = solver.capacityNodes ?? []
  const pp = solver.portPointPathingSolver
  const ws = pp?.winningSolver ?? pp?.activeSubSolver ?? pp
  const heat: Score["heat"] = []
  let peakPf = 0
  let nFail = 0
  let sumPf = 0
  for (const n of nodes) {
    let pf = 0
    try {
      const v =
        typeof ws?.computeNodePf === "function" ? ws.computeNodePf(n) : 0
      pf = typeof v === "number" && Number.isFinite(v) ? v : 0
    } catch {
      pf = 0
    }
    heat.push({ id: n.capacityMeshNodeId, x: n.center.x, y: n.center.y, w: n.width, h: n.height, pf })
    if (pf > peakPf) peakPf = pf
    if (pf >= PF_HOT) nFail++
    sumPf += pf
  }
  const failCost = sumPf + peakPf
  return {
    solved: solver.solved,
    steps,
    coverage,
    total,
    missing: total - covered.size,
    peakPf,
    nFail,
    failCost,
    heat,
  }
}

// failure hotspots -> repulsion obstacles fed into the NEXT pack (placement only)
function heatToObstacles(heat: Score["heat"], threshold: number, strength: number) {
  return heat
    .filter((h) => h.pf >= threshold)
    .map((h, i) => ({
      obstacleId: `hot_${i}`,
      absoluteCenter: { x: h.x, y: h.y },
      width: h.w * strength,
      height: h.h * strength,
    }))
}

// ----------------------------------------------------------------------------
// Mint an anchored PackInput from a real circuit-json (per pcb_component to
// dodge the group-collapse trap). Chips/connectors (>=3 pads, or U/J/SW/... ) are
// anchored at their placed centre; 2-pin passives are movable. Pure over the
// circuit-json array (no cross-package deep import). Pad offsets are absolute
// (board frame), so static parts keep their real pad positions.
// ----------------------------------------------------------------------------
const PASSIVE_FTYPES = new Set([
  "simple_resistor",
  "simple_capacitor",
  "simple_inductor",
  "simple_diode",
  "simple_led",
])

function mintAnchored(cjPath: string): {
  input: PackInput
  cj: any[]
  padPortMap: Map<string, string>
} {
  const cj = JSON.parse(readFileSync(cjPath, "utf8")) as any[]
  // Derive minGap from the board's real trace width: a courtyard gap should fit
  // at least one trace + clearance (~3x trace width), instead of a flat guess.
  const traceW: number[] = []
  for (const e of cj)
    if (e.type === "pcb_trace")
      for (const p of e.route ?? [])
        if (typeof p.width === "number") traceW.push(p.width)
  traceW.sort((a, b) => a - b)
  const medW = traceW.length ? traceW[Math.floor(traceW.length / 2)]! : 0.15
  const minGap = Math.max(0.2, Math.min(1.0, 3 * medW))
  const byType = (t: string) => cj.filter((e) => e.type === t)
  const pcbPorts = new Map(byType("pcb_port").map((p) => [p.pcb_port_id, p]))
  const sourcePorts = new Map(
    byType("source_port").map((p) => [p.source_port_id, p]),
  )
  const sourceComps = new Map(
    byType("source_component").map((s) => [s.source_component_id, s]),
  )
  const portNet = new Map<string, string>() // source_port_id -> net key (from traces)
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
  const components: PackInput["components"] = []
  const padPortMap = new Map<string, string>() // padId -> pcb_port_id (to move ports on apply)
  for (const pc of byType("pcb_component")) {
    const cpads = padsByComp.get(pc.pcb_component_id) ?? []
    if (cpads.length === 0) continue
    const center = pc.center ?? { x: 0, y: 0 }
    const padList = cpads.map((pd: any, i: number) => {
      const padId =
        pd.pcb_smtpad_id ?? pd.pcb_plated_hole_id ?? `${pc.pcb_component_id}_${i}`
      if (pd.pcb_port_id) padPortMap.set(padId, pd.pcb_port_id)
      return {
        padId,
        networkId: netOf(pd.pcb_port_id),
        type: "rect" as const,
        size: padSize(pd),
        offset: { x: pd.x - center.x, y: pd.y - center.y },
      }
    })
    // Anchor by ftype (reliable), not name regex: float only true 2-pin
    // passives (R/C/L/D/LED); everything else (chips, connectors, crystals,
    // multi-pin parts) is a fixed anchor. Fall back to a designator check only
    // when ftype is absent.
    const sc = sourceComps.get(pc.source_component_id)
    const ftype: string | undefined = sc?.ftype
    const name: string = sc?.name ?? ""
    const isPassive2pin =
      cpads.length <= 2 &&
      (ftype ? PASSIVE_FTYPES.has(ftype) : /^(R|C|L|D|LED)\d/i.test(name))
    // ANCHOR env controls how much pack places:
    //   anchored (default): chips + connectors fixed, only passives packed
    //   connectors: only board-edge connectors fixed, pack places the CHIPS too
    //   free: nothing fixed, pack places everything within bounds
    const isConnector = /^(J|CONN|P|SW|USB|JST)/i.test(name)
    const anchorMode = process.env.ANCHOR ?? "anchored"
    const anchor =
      anchorMode === "free"
        ? false
        : anchorMode === "connectors"
          ? isConnector
          : !isPassive2pin
    components.push({
      componentId: pc.pcb_component_id,
      pads: padList,
      ...(anchor ? { isStatic: true, center: { x: center.x, y: center.y } } : {}),
    })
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
  const input: PackInput = {
    components,
    bounds,
    minGap,
    packOrderStrategy: "largest_to_smallest",
    packPlacementStrategy: "minimum_sum_squared_distance_to_network",
  }
  return { input, cj, padPortMap }
}

// Apply a PackOutput back onto a copy of the circuit-json: move each component's
// center and its pads/ports to the packed absolute positions, drop existing
// routed copper. The production getSimpleRouteJsonFromCircuitJson then derives a
// correct routing problem (real layer count, clearances, obstacles) from it.
function applyPackToCj(
  cj: any[],
  out: PackOutput,
  padPortMap: Map<string, string>,
): any[] {
  const clone = cj.map((e) => ({ ...e }))
  // Type-specific maps. A single mixed map collided: pcb_smtpad/pcb_port also
  // carry a pcb_component_id, so they overwrote the real pcb_component, and the
  // center write (guarded by type==="pcb_component") silently no-op'd, leaving
  // every component at its human position. That made applyPackToCj a no-op.
  const compById = new Map<string, any>()
  const padById = new Map<string, any>()
  for (const e of clone) {
    if (e.type === "pcb_component") compById.set(e.pcb_component_id, e)
    else if (e.type === "pcb_smtpad") padById.set(e.pcb_smtpad_id, e)
    else if (e.type === "pcb_plated_hole") padById.set(e.pcb_plated_hole_id, e)
  }
  // Snapshot original pad/port positions so ports can follow their pad
  // geometrically (an smtpad sits on its port). The old padPortMap path left
  // ports stranded up to 40mm from their moved pad, which the router then tried
  // to connect, the real cause of the 0/N "unroutable" results.
  const padOrig = clone
    .filter((e) => e.type === "pcb_smtpad" || e.type === "pcb_plated_hole")
    .map((p) => ({ pad: p, ox: p.x, oy: p.y }))
  const portOrig = clone
    .filter((e) => e.type === "pcb_port")
    .map((p) => ({ port: p, ox: p.x, oy: p.y }))

  for (const comp of out.components) {
    const pcbComp = compById.get(comp.componentId)
    if (pcbComp) {
      pcbComp.center = { x: comp.center.x, y: comp.center.y }
      if (comp.ccwRotationDegrees != null) pcbComp.rotation = comp.ccwRotationDegrees
    }
    for (const pad of comp.pads as any[]) {
      const el = padById.get(pad.padId)
      if (el) {
        el.x = pad.absoluteCenter.x
        el.y = pad.absoluteCenter.y
      }
    }
  }
  // move each port onto the (now-moved) pad it originally coincided with
  for (const { port, ox, oy } of portOrig) {
    let best: any = null
    let bd = 0.1
    for (const { pad, ox: px, oy: py } of padOrig) {
      const d = Math.hypot(px - ox, py - oy)
      if (d < bd) {
        bd = d
        best = pad
      }
    }
    if (best) {
      port.x = best.x
      port.y = best.y
    }
  }
  return clone.filter((e) => e.type !== "pcb_trace" && e.type !== "pcb_via")
}

async function runLoop(
  input: PackInput,
  label: string,
  maxIters: number,
  makeSrj: (out: PackOutput) => any,
  onBest?: (bestOut: PackOutput) => void | Promise<void>,
) {
  const nAnchor = input.components.filter((c) => c.isStatic).length
  console.log(
    `\n=== ${label}: ${input.components.length} comps (${nAnchor} anchored, ${input.components.length - nAnchor} movable) bounds=${JSON.stringify(input.bounds)} ===`,
  )
  const baseOut = pack(input)
  const base = routeAndScore(makeSrj(baseOut))
  console.log(
    `iter 0 (baseline): solved=${base.solved} coverage=${base.coverage.toFixed(3)} missing=${base.missing} peakPf=${base.peakPf.toFixed(2)} nSat=${base.nFail} cost=${base.failCost.toFixed(2)} (cells=${base.heat.length}, conns=${base.total}, ${base.steps} steps)`,
  )

  let best = base
  let bestOut = baseOut
  let prev = base
  const threshold = PF_HOT
  // Vary repulsion strength across iterations so more iterations actually
  // EXPLORE different placements; when stuck for a few rounds, perturb by
  // repelling from the last candidate's hotspots (a walk) instead of best's.
  const strengths = [1.6, 2.5, 1.0, 3.5, 0.7, 2.0, 1.3, 4.0]
  let stuck = 0
  for (let iter = 1; iter <= maxIters; iter++) {
    const strength = strengths[(iter - 1) % strengths.length]!
    const heatSrc = stuck >= 3 ? prev.heat : best.heat
    const obstacles = heatToObstacles(heatSrc, threshold, strength)
    if (obstacles.length === 0) {
      console.log(`iter ${iter}: no cells >= ${threshold} Pf, converged`)
      break
    }
    const out = pack({ ...input, obstacles })
    const cand = routeAndScore(makeSrj(out))
    prev = cand
    // Routing more connections always wins; otherwise take lower congestion at
    // equal coverage. So a candidate that flips failed->solved is never rejected
    // for a congestion tick, and an already-routable board keeps de-densifying.
    const moreRouted = cand.coverage > best.coverage + 1e-9
    const sameRoutedLessCongested =
      cand.coverage >= best.coverage - 1e-9 &&
      cand.failCost < best.failCost - 1e-9
    const accept = moreRouted || sameRoutedLessCongested
    console.log(
      `iter ${iter}: ${obstacles.length} repulsors (from ${heatSrc === best.heat ? "best" : "walk"}) strength=${strength.toFixed(2)} -> solved=${cand.solved} coverage=${cand.coverage.toFixed(3)} peakPf=${cand.peakPf.toFixed(2)} nSat=${cand.nFail} cost=${cand.failCost.toFixed(2)} [${accept ? "ACCEPT" : "reject"}]`,
    )
    if (accept) {
      best = cand
      bestOut = out
      stuck = 0
    } else {
      stuck++
    }
  }
  console.log(
    `\nRESULT: baseline cost=${base.failCost.toFixed(2)} (peakPf=${base.peakPf.toFixed(2)}, nSat=${base.nFail})  ->  best cost=${best.failCost.toFixed(2)} (peakPf=${best.peakPf.toFixed(2)}, nSat=${best.nFail})  coverage ${base.coverage.toFixed(3)} -> ${best.coverage.toFixed(3)}`,
  )
  // single machine-readable line for the sweep
  console.log(
    `SWEEP_RESULT ${JSON.stringify({
      board: label,
      comps: input.components.length,
      movable: input.components.length - nAnchor,
      baseSolved: base.solved,
      baseCoverage: Number(base.coverage.toFixed(3)),
      baseCost: Number(base.failCost.toFixed(2)),
      baseNSat: base.nFail,
      finalSolved: best.solved,
      finalCoverage: Number(best.coverage.toFixed(3)),
      finalCost: Number(best.failCost.toFixed(2)),
      finalNSat: best.nFail,
      improved:
        best.coverage > base.coverage + 1e-9 ||
        best.failCost < base.failCost - 1e-9,
    })}`,
  )
  // Trustworthy check: verify the loop's BEST placement with the real signal-net
  // oracle (not the loop's own Pf/coverage metrics).
  await onBest?.(bestOut)
}

// ----------------------------------------------------------------------------
// STAGE 3: outer chip-move loop. Push each anchored chip down the local
// congestion gradient (away from nearby hot cells), then re-run the inner
// passive loop around the moved chips. Accept a chip move only if routability
// or congestion improves; otherwise revert and damp. This gives the feedback
// authority the passives-only inner loop lacks. (No edge/keepout constraints
// yet beyond bounds-clamping - that is the production hardening, not the spike.)
// ----------------------------------------------------------------------------
function nudgeChips(
  chips: PackInput["components"],
  heat: Score["heat"],
  step: number,
  bounds: PackInput["bounds"],
) {
  const hot = heat.filter((h) => h.pf >= PF_HOT)
  for (const c of chips) {
    if (!c.center) continue
    let fx = 0
    let fy = 0
    for (const h of hot) {
      const dx = c.center.x - h.x
      const dy = c.center.y - h.y
      const d2 = dx * dx + dy * dy || 1
      const d = Math.sqrt(d2)
      const w = h.pf / d2 // nearer failure hotspots push harder
      fx += (w * dx) / d
      fy += (w * dy) / d
    }
    const mag = Math.hypot(fx, fy) || 1
    c.center.x += (fx / mag) * step
    c.center.y += (fy / mag) * step
    if (bounds) {
      c.center.x = Math.max(bounds.minX, Math.min(bounds.maxX, c.center.x))
      c.center.y = Math.max(bounds.minY, Math.min(bounds.maxY, c.center.y))
    }
  }
}

function innerBest(
  input: PackInput,
  makeSrj: (out: PackOutput) => any,
  innerIters: number,
): Score {
  let best = routeAndScore(makeSrj(pack(input)))
  let strength = 1.6
  for (let i = 0; i < innerIters; i++) {
    const obs = heatToObstacles(best.heat, PF_HOT, strength)
    if (obs.length === 0) break
    const cand = routeAndScore(makeSrj(pack({ ...input, obstacles: obs })))
    const better =
      cand.coverage > best.coverage + 1e-9 ||
      (cand.coverage >= best.coverage - 1e-9 &&
        cand.failCost < best.failCost - 1e-9)
    if (better) best = cand
    else {
      strength *= 0.5
      if (strength < 0.3) break
    }
  }
  return best
}

async function runOuter(
  input: PackInput,
  label: string,
  outerIters: number,
  innerIters: number,
  makeSrj: (out: PackOutput) => any,
) {
  const chips = input.components.filter((c) => c.isStatic)
  console.log(
    `\n=== ${label}: OUTER loop, ${chips.length} movable-chip anchors, ${input.components.length - chips.length} passives ===`,
  )
  const start = innerBest(input, makeSrj, innerIters)
  console.log(
    `outer 0: solved=${start.solved} cov=${start.coverage.toFixed(3)} cost=${start.failCost.toFixed(2)} nSat=${start.nFail}`,
  )
  let best = start
  let step = 2.0
  for (let o = 1; o <= outerIters; o++) {
    const snap = chips.map((c) => ({ x: c.center!.x, y: c.center!.y }))
    nudgeChips(chips, best.heat, step, input.bounds)
    const cand = innerBest(input, makeSrj, innerIters)
    const better =
      cand.coverage > best.coverage + 1e-9 ||
      (cand.coverage >= best.coverage - 1e-9 &&
        cand.failCost < best.failCost - 1e-9)
    console.log(
      `outer ${o}: step=${step.toFixed(2)} -> solved=${cand.solved} cov=${cand.coverage.toFixed(3)} cost=${cand.failCost.toFixed(2)} nSat=${cand.nFail} [${better ? "ACCEPT" : "revert"}]`,
    )
    if (better) best = cand
    else {
      chips.forEach((c, i) => {
        c.center!.x = snap[i]!.x
        c.center!.y = snap[i]!.y
      })
      step *= 0.5
      if (step < 0.4) {
        console.log("  damped out, stopping")
        break
      }
    }
  }
  console.log(
    `\nOUTER RESULT: solved ${start.solved}->${best.solved}  cov ${start.coverage.toFixed(3)}->${best.coverage.toFixed(3)}  cost ${start.failCost.toFixed(2)}->${best.failCost.toFixed(2)}  nSat ${start.nFail}->${best.nFail}`,
  )
}

// Diagnostic: route once and dump the FAILURE signals (Pf per node, any
// per-connection failure structures, board score), to find a routability-
// predictive signal to steer the loop by instead of raw mesh density.
function dumpSignals(srj: any) {
  const solver: any = new CapacityMeshSolver(srj)
  let steps = 0
  while (!solver.solved && !solver.failed && steps < 300_000) {
    solver.step()
    steps++
  }
  console.log(
    `solved=${solver.solved} failed=${solver.failed} steps=${steps} conns=${srj.connections.length}`,
  )
  const pp = solver.portPointPathingSolver
  const ws = pp?.winningSolver ?? pp?.activeSubSolver ?? pp
  console.log(`winningSolver ctor=${ws?.constructor?.name}`)
  if (ws) {
    const fields = Object.getOwnPropertyNames(ws).filter(
      (n) => typeof ws[n] !== "function",
    )
    for (const f of fields) {
      const v = ws[f]
      if (v instanceof Map) console.log(`  field ${f}: Map(${v.size})`)
      else if (Array.isArray(v)) console.log(`  field ${f}: Array(${v.length})`)
      else if (typeof v === "number" || typeof v === "boolean")
        console.log(`  field ${f}: ${v}`)
    }
    const methods = Object.getOwnPropertyNames(
      Object.getPrototypeOf(ws),
    ).filter((n) => typeof ws[n] === "function" && n !== "constructor")
    console.log(`  methods: ${methods.join(", ")}`)
  }
  const nodes: any[] = solver.capacityNodes ?? []
  let pfPos = 0
  let pfZero = 0
  let pfNull = 0
  const pf: Array<{ id: string; x: number; y: number; pf: number }> = []
  for (const n of nodes) {
    let v: number | null = null
    try {
      v = typeof ws?.computeNodePf === "function" ? ws.computeNodePf(n) : null
    } catch {
      v = null
    }
    if (v == null) pfNull++
    else if (v > 0) {
      pfPos++
      pf.push({ id: n.capacityMeshNodeId, x: n.center.x, y: n.center.y, pf: v })
    } else pfZero++
  }
  console.log(
    `Pf over ${nodes.length} nodes: positive=${pfPos} zero=${pfZero} null=${pfNull}`,
  )
  for (const h of pf.sort((a, b) => b.pf - a.pf).slice(0, 8))
    console.log(`  topPf ${h.id} (${h.x.toFixed(1)},${h.y.toFixed(1)}) pf=${h.pf.toFixed(4)}`)
  if (typeof ws?.computeBoardScore === "function")
    console.log(`boardScore=${ws.computeBoardScore()}`)
}

// Route once and render to PNG: clean board+traces when solved, the
// mesh + partial-route debug view when it failed (so you can see what it
// managed and where it got stuck).
async function renderRoutes(srj: any, name: string) {
  const solver: any = new CapacityMeshSolver(srj)
  let steps = 0
  while (!solver.solved && !solver.failed && steps < 300_000) {
    solver.step()
    steps++
  }
  const out: any = solver.solved ? solver.getOutputSimpleRouteJson() : null
  const total = srj.connections.length
  const covered = new Set(
    (out?.traces ?? []).map((t: any) => t.connection_name).filter(Boolean),
  )
  console.log(
    `${name}: solved=${solver.solved} coverage=${covered.size}/${total} traces=${out?.traces?.length ?? 0}`,
  )
  const g =
    solver.solved && out
      ? convertSrjToGraphicsObject(out)
      : solver.visualize()
  const svg = getSvgFromGraphicsObject(g as any, { backgroundColor: "white" })
  const path = `/tmp/route-${name}.png`
  await sharp(Buffer.from(svg), { density: 140 }).png().toFile(path)
  console.log(`wrote ${path}`)
}

// Diagnose "solved but partial coverage": is the router cutting out early
// (real multi-point nets left unrouted while it flags solved), or is the
// coverage denominator inflated by trivial 1-point connections / name mismatch?
function dumpCoverage(srj: any) {
  const solver: any = new CapacityMeshSolver(srj)
  let steps = 0
  while (!solver.solved && !solver.failed && steps < 300_000) {
    solver.step()
    steps++
  }
  const out: any = solver.solved ? solver.getOutputSimpleRouteJson() : null
  const covered = new Set(
    (out?.traces ?? []).map((t: any) => t.connection_name).filter(Boolean),
  )
  const conns: any[] = srj.connections
  let trivial = 0
  const uncovered: Array<{ name: string; points: number }> = []
  for (const c of conns) {
    const n = c.pointsToConnect?.length ?? 0
    if (n <= 1) trivial++
    if (!covered.has(c.name)) uncovered.push({ name: c.name, points: n })
  }
  const pp = solver.portPointPathingSolver
  const ws = pp?.winningSolver ?? pp?.activeSubSolver ?? pp
  console.log(
    `solved=${solver.solved} failed=${solver.failed} steps=${steps}`,
  )
  console.log(
    `srj connections=${conns.length} (trivial <=1pt: ${trivial}) | covered (named trace) =${covered.size} | traces=${out?.traces?.length ?? 0}`,
  )
  console.log(
    `solver queues: processed=${ws?.processedConnectionQueue?.length} unprocessed=${ws?.unprocessedConnectionQueue?.length} totalConn=${ws?.totalConnectionCount} ripCount=${ws?.totalRipCount}`,
  )
  // PROPER electrical connectivity: union each trace's consecutive route points
  // (and coincident points where traces meet), then a net is "connected" only if
  // ALL its pads land on the SAME copper component (not just near some stray
  // trace). A pad with no copper within EPS is genuinely bare.
  const rtCounts: Record<string, number> = {}
  let emptyTraces = 0
  const allPts: Array<{ x: number; y: number }> = []
  const segs: Array<[number, number]> = []
  for (const t of out?.traces ?? []) {
    const r = t.route ?? []
    if (r.length < 2) emptyTraces++
    const idx: number[] = []
    for (const seg of r) {
      rtCounts[seg.route_type] = (rtCounts[seg.route_type] ?? 0) + 1
      if (typeof seg.x === "number") {
        allPts.push({ x: seg.x, y: seg.y })
        idx.push(allPts.length - 1)
      }
      if (seg.start) {
        allPts.push(seg.start)
        idx.push(allPts.length - 1)
      }
      if (seg.end) {
        allPts.push(seg.end)
        idx.push(allPts.length - 1)
      }
    }
    for (let k = 1; k < idx.length; k++) segs.push([idx[k - 1]!, idx[k]!])
  }
  const parent = allPts.map((_, i) => i)
  const find = (a: number): number => {
    while (parent[a] !== a) {
      parent[a] = parent[parent[a]!]!
      a = parent[a]!
    }
    return a
  }
  const union = (a: number, b: number) => {
    parent[find(a)] = find(b)
  }
  for (const [a, b] of segs) union(a, b)
  const EPS = 0.25
  for (let i = 0; i < allPts.length; i++)
    for (let j = i + 1; j < allPts.length; j++)
      if (
        Math.abs(allPts[i]!.x - allPts[j]!.x) < EPS &&
        Math.abs(allPts[i]!.y - allPts[j]!.y) < EPS
      )
        union(i, j)
  let netsConnected = 0
  let netsReal = 0
  let padsReal = 0
  let padsBare = 0
  for (const c of conns) {
    const pts = c.pointsToConnect ?? []
    if (pts.length < 2) continue
    netsReal++
    const roots = new Set<number>()
    let bareInNet = false
    for (const p of pts) {
      padsReal++
      let best = -1
      let bd = EPS
      for (let i = 0; i < allPts.length; i++) {
        const d = Math.max(
          Math.abs(allPts[i]!.x - p.x),
          Math.abs(allPts[i]!.y - p.y),
        )
        if (d < bd) {
          bd = d
          best = i
        }
      }
      if (best < 0) {
        padsBare++
        bareInNet = true
      } else roots.add(find(best))
    }
    if (!bareInNet && roots.size === 1) netsConnected++
  }
  console.log(
    `trace route_types: ${JSON.stringify(rtCounts)} emptyTraces=${emptyTraces}`,
  )
  console.log(
    `ELECTRICAL: nets fully connected ${netsConnected}/${netsReal} | real-net pads with NO copper (bare) = ${padsBare}/${padsReal}`,
  )
  const sample = (out?.traces ?? [])[0]
  if (sample) {
    console.log(
      `SAMPLE TRACE keys: ${JSON.stringify(Object.keys(sample))}`,
    )
    console.log(
      `  connection_name=${sample.connection_name} route(${sample.route?.length} segs) first3=${JSON.stringify(sample.route?.slice(0, 3))}`,
    )
    const via = sample.route?.find((s: any) => s.route_type === "via") ||
      (out.traces.flatMap((t: any) => t.route).find((s: any) => s.route_type === "via"))
    if (via) console.log(`  a via segment: ${JSON.stringify(via)}`)
  }
  console.log(`uncovered SRJ connections (name: #points):`)
  for (const u of uncovered)
    console.log(`  ${u.name}: ${u.points} points`)
  // sample of trace connection_names actually emitted (to spot name mismatch)
  const names = [
    ...new Set((out?.traces ?? []).map((t: any) => t.connection_name)),
  ].slice(0, 6)
  console.log(`sample emitted trace names: ${JSON.stringify(names)}`)
  console.log(
    `sample srj connection names: ${JSON.stringify(conns.slice(0, 6).map((c) => c.name))}`,
  )
}

// THE REAL ORACLE: route the board, merge the router's pcb_traces back into the
// circuit-json, then compare INTENDED connectivity (source ports) against
// REALIZED connectivity (PcbConnectivityMap over the routed geometry). A net is
// truly routed only if all its pcb ports land on one realized copper net.
function verifyConnectivity(placedCj: any[], tag: string) {
  // Route whatever placement is in placedCj (strip any existing copper first).
  const applied = placedCj.filter(
    (e) => e.type !== "pcb_trace" && e.type !== "pcb_via",
  )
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
  // The raw autorouter trace has no source linkage; PcbConnectivityMap needs to
  // know which ports a trace touches. Reconstruct it: tag each trace with the
  // source_port_ids of the pcb_ports its route endpoints land on (geometry).
  const portsWithPos = applied.filter(
    (e) => e.type === "pcb_port" && typeof e.x === "number",
  )
  const nearestSp = (p: any): string | undefined => {
    let best: string | undefined
    let bd = 0.4
    for (const pt of portsWithPos) {
      const d = Math.hypot(pt.x - p.x, pt.y - p.y)
      if (d < bd) {
        bd = d
        best = pt.source_port_id
      }
    }
    return best
  }
  // Each trace joins its START pad to its END pad. Union those pairs; a net is
  // routed iff all its pads land in ONE component. No over-merge: we only join
  // pads a trace actually terminates on, not anything its path passes near.
  const intended = getSourcePortConnectivityMapFromCircuitJson(applied as any)
  const sp2pp = new Map<string, string>()
  for (const e of applied)
    if (e.type === "pcb_port" && e.source_port_id)
      sp2pp.set(e.source_port_id, e.pcb_port_id)

  // Power/ground nets are connected by copper POUR on real boards, not by
  // point-to-point traces, so score them separately from signal nets.
  const pgNetIds = new Set(
    applied
      .filter(
        (e) =>
          e.type === "source_net" &&
          (e.is_ground || e.is_power || e.is_positive_voltage_source),
      )
      .map((e) => e.source_net_id),
  )
  const pgPorts = new Set<string>()
  for (const e of applied)
    if (
      e.type === "source_trace" &&
      (e.connected_source_net_ids ?? []).some((n: string) => pgNetIds.has(n))
    )
      for (const p of e.connected_source_port_ids ?? []) pgPorts.add(p)

  const uf = new Map<string, string>()
  const find = (x: string): string => {
    if (!uf.has(x)) uf.set(x, x)
    let r = x
    while (uf.get(r) !== r) r = uf.get(r)!
    uf.set(x, r)
    return r
  }
  const union = (a: string, b: string) => {
    uf.set(find(a), find(b))
  }
  let endpointPairs = 0
  let endpointsOnPad = 0
  let endpointsTotal = 0
  for (const t of traces) {
    const r = (t.route ?? []).filter((s: any) => typeof s.x === "number")
    if (r.length < 1) continue
    const a = nearestSp(r[0])
    const b = nearestSp(r[r.length - 1])
    endpointsTotal += 2
    if (a) endpointsOnPad++
    if (b) endpointsOnPad++
    if (a && b && a !== b) {
      union(a, b)
      endpointPairs++
    }
  }

  let sigTotal = 0
  let sigRouted = 0
  let pgTotal = 0
  let pgRouted = 0
  const unrouted: Array<{ ports: number; comps: number }> = []
  for (const [, ids] of Object.entries<string[]>((intended as any).netMap)) {
    const realPads = (ids as string[]).filter((sp) => sp2pp.has(sp))
    if (realPads.length < 2) continue
    const routed = new Set(realPads.map((sp) => find(sp))).size === 1
    const isPG = realPads.some((sp) => pgPorts.has(sp))
    if (isPG) {
      pgTotal++
      if (routed) pgRouted++
    } else {
      sigTotal++
      if (routed) sigRouted++
      else
        unrouted.push({
          ports: realPads.length,
          comps: new Set(realPads.map((sp) => find(sp))).size,
        })
    }
  }
  console.log(
    `[${tag}] solved=${solver.solved} | SIGNAL nets routed: ${sigRouted}/${sigTotal} | power/ground (pour-candidates) trace-joined: ${pgRouted}/${pgTotal}`,
  )
  for (const u of unrouted.slice(0, 12))
    console.log(`  unrouted SIGNAL net: ${u.ports} pads in ${u.comps} pieces`)
}

// Per-net breakdown of the loop's coverage metric: for the EXACT placement that
// produced `srj` (= makeSrj(bestOut)), route it and report, for every net, its
// pad count, whether it is a power/ground net, and whether the coverage metric
// counted it as covered (>=1 trace bearing its name). Answers "are the nets the
// 0.x coverage left out actually GND/VDD pour nets, or real signal failures?".
// Also dumps the oracle's stricter (all-pads-in-one-piece) view for the same cj
// so the two net counts can be reconciled.
function connBreakdown(placedCj: any[], srj: any, tag: string) {
  const applied = placedCj.filter(
    (e) => e.type !== "pcb_trace" && e.type !== "pcb_via",
  )
  // Which source_nets are power/ground, and which connectivity-map keys touch
  // one (a net key is PG if any source_trace on it carries a PG source_net).
  const pgNetIds = new Set(
    applied
      .filter(
        (e) =>
          e.type === "source_net" &&
          (e.is_ground || e.is_power || e.is_positive_voltage_source),
      )
      .map((e) => e.source_net_id),
  )
  // The net NAME in buildSrj is the connectivity-map key, which here is a raw id
  // (either a source_net_id like "source_net_3" or a source_trace_id like
  // "source_trace_0"). Classify each by resolving that id to PG-or-not directly.
  const traceById = new Map<string, any>()
  for (const tr of applied.filter((e) => e.type === "source_trace"))
    traceById.set(tr.source_trace_id, tr)
  const classify = (name: string): "PG" | "SIGNAL" | "UNKNOWN" => {
    if (pgNetIds.has(name)) return "PG" // name IS a PG source_net_id
    if (name.startsWith("source_net_")) return "SIGNAL" // a non-PG source_net
    const tr = traceById.get(name)
    if (tr)
      return (tr.connected_source_net_ids ?? []).some((n: string) =>
        pgNetIds.has(n),
      )
        ? "PG"
        : "SIGNAL"
    return "UNKNOWN"
  }
  // Route the very SRJ the coverage metric scores.
  const solver: any = new CapacityMeshSolver(srj)
  let steps = 0
  while (!solver.solved && !solver.failed && steps < 300_000) {
    solver.step()
    steps++
  }
  const out: any = solver.solved
    ? (solver.getOutputSimpleRouteJson?.() ?? {})
    : {}
  const covered = new Set<string>(
    (out.traces ?? []).map((t: any) => t.connection_name).filter(Boolean),
  )
  console.log(
    `\n[${tag}] coverage-view (buildSrj nets, "covered" = >=1 trace bears the net name); solved=${solver.solved}`,
  )
  let sigTot = 0,
    sigCov = 0,
    pgTot = 0,
    pgCov = 0,
    unkTot = 0,
    unkCov = 0
  const lines: string[] = []
  for (const c of srj.connections) {
    const name: string = c.name
    const nPads = c.pointsToConnect?.length ?? 0
    const cls = classify(name)
    const cov = covered.has(name)
    if (cls === "PG") {
      pgTot++
      if (cov) pgCov++
    } else if (cls === "SIGNAL") {
      sigTot++
      if (cov) sigCov++
    } else {
      unkTot++
      if (cov) unkCov++
    }
    if (!cov)
      lines.push(`  UNCOVERED ${cls.padEnd(7)} net=${name} (${nPads} pads)`)
  }
  console.log(
    `  SIGNAL nets covered ${sigCov}/${sigTot} | PG nets covered ${pgCov}/${pgTot} | UNKNOWN ${unkCov}/${unkTot} | total ${srj.connections.length}`,
  )
  for (const l of lines) console.log(l)
  // Oracle view (strict): all of a net's pads must land in one routed piece.
  verifyConnectivity(placedCj, `${tag}/oracle`)
}

// Route + render with a number printed on every pad (connection point), so we
// can correlate the picture with the connectivity result.
async function renderNumbered(srj: any, name: string) {
  const solver: any = new CapacityMeshSolver(srj)
  let steps = 0
  while (!solver.solved && !solver.failed && steps < 300_000) {
    solver.step()
    steps++
  }
  const out: any = solver.solved ? solver.getOutputSimpleRouteJson() : null
  const g: any = out ? convertSrjToGraphicsObject(out) : solver.visualize()
  const seen = new Set<string>()
  const texts: any[] = []
  let idx = 0
  for (const c of srj.connections ?? [])
    for (const p of c.pointsToConnect ?? []) {
      const key = `${p.x.toFixed(2)},${p.y.toFixed(2)}`
      if (seen.has(key)) continue
      seen.add(key)
      texts.push({
        x: p.x,
        y: p.y,
        text: String(idx),
        fontSize: 0.9,
        color: "#000000",
        anchorSide: "center",
      })
      idx++
    }
  g.texts = [...(g.texts ?? []), ...texts]
  const svg = getSvgFromGraphicsObject(g, { backgroundColor: "white" })
  const path = `/tmp/route-num-${name}.png`
  await sharp(Buffer.from(svg), { density: 160 }).png().toFile(path)
  console.log(`solved=${solver.solved} numbered ${idx} pads -> ${path}`)
}

// Diagnostic render: color every pad by its net; for UNROUTED nets, label each
// pad with the net id + an island letter (A/B/C...) showing which disconnected
// copper piece it landed in, in red so they stand out.
async function renderDiagnostic(
  cj: any[],
  packOut: PackOutput,
  padPortMap: Map<string, string>,
  name: string,
) {
  const applied = applyPackToCj(cj, packOut, padPortMap)
  const srj = (
    getSimpleRouteJsonFromCircuitJson({ circuitJson: applied }) as any
  ).simpleRouteJson
  const solver: any = new CapacityMeshSolver(srj)
  let steps = 0
  while (!solver.solved && !solver.failed && steps < 300_000) {
    solver.step()
    steps++
  }
  const out: any = solver.solved ? solver.getOutputSimpleRouteJson() : null
  const traces: any[] = out?.traces ?? []

  const portsWithPos = applied.filter(
    (e) => e.type === "pcb_port" && typeof e.x === "number",
  )
  const nearestSp = (p: any): string | undefined => {
    let best: string | undefined
    let bd = 0.4
    for (const pt of portsWithPos) {
      const d = Math.hypot(pt.x - p.x, pt.y - p.y)
      if (d < bd) {
        bd = d
        best = pt.source_port_id
      }
    }
    return best
  }
  const posOfSp = new Map<string, { x: number; y: number }>(
    portsWithPos.map((pt) => [pt.source_port_id, { x: pt.x, y: pt.y }]),
  )
  const sp2pp = new Map<string, string>()
  for (const e of applied)
    if (e.type === "pcb_port" && e.source_port_id)
      sp2pp.set(e.source_port_id, e.pcb_port_id)

  const uf = new Map<string, string>()
  const find = (x: string): string => {
    if (!uf.has(x)) uf.set(x, x)
    let r = x
    while (uf.get(r) !== r) r = uf.get(r)!
    uf.set(x, r)
    return r
  }
  for (const t of traces) {
    const r = (t.route ?? []).filter((s: any) => typeof s.x === "number")
    if (!r.length) continue
    const a = nearestSp(r[0])
    const b = nearestSp(r[r.length - 1])
    if (a && b && a !== b) uf.set(find(a), find(b))
  }

  const intended = getSourcePortConnectivityMapFromCircuitJson(applied as any)
  const palette = [
    "#e6194B", "#3cb44b", "#4363d8", "#f58231", "#911eb4",
    "#42d4f4", "#f032e6", "#9A6324", "#808000", "#000075", "#469990",
  ]
  const texts: any[] = []
  const points: any[] = []
  let netIdx = 0
  let unroutedNets = 0
  for (const [, ids] of Object.entries<string[]>((intended as any).netMap)) {
    const pads = (ids as string[]).filter(
      (sp) => sp2pp.has(sp) && posOfSp.has(sp),
    )
    if (pads.length < 2) continue
    const color = palette[netIdx % palette.length]!
    const shortNet = `n${netIdx}`
    netIdx++
    const roots = [...new Set(pads.map((sp) => find(sp)))]
    const routed = roots.length === 1
    if (!routed) unroutedNets++
    const letter = new Map(
      roots.map((r, i) => [r, String.fromCharCode(65 + i)]),
    )
    for (const sp of pads) {
      const pos = posOfSp.get(sp)!
      points.push({ x: pos.x, y: pos.y, color })
      texts.push({
        x: pos.x,
        y: pos.y - 0.28,
        text: routed ? shortNet : `${shortNet}${letter.get(find(sp))}`,
        fontSize: routed ? 0.32 : 0.42,
        color: routed ? color : "#d00000",
        anchorSide: "center",
      })
    }
  }
  const g: any = out ? convertSrjToGraphicsObject(out) : solver.visualize()
  g.points = [...(g.points ?? []), ...points]
  g.texts = [...(g.texts ?? []), ...texts]
  const svg = getSvgFromGraphicsObject(g, { backgroundColor: "white" })
  const path = `/tmp/route-diag-${name}.png`
  await sharp(Buffer.from(svg), { density: 260 }).png().toFile(path)
  console.log(
    `diag: ${netIdx} nets, ${unroutedNets} unrouted (red labels w/ island letters) -> ${path}`,
  )
}

// Render a given placement (route it, draw obstacles=component courtyards +
// pads + any traces). Works whether or not routing succeeds, so you can SEE
// the placement (clustered vs spread) regardless of route outcome.
async function renderPlacement(placedCj: any[], name: string) {
  const routable = placedCj.filter(
    (e) => e.type !== "pcb_trace" && e.type !== "pcb_via",
  )
  const srj = (
    getSimpleRouteJsonFromCircuitJson({ circuitJson: routable }) as any
  ).simpleRouteJson
  const solver: any = new CapacityMeshSolver(srj)
  let steps = 0
  while (!solver.solved && !solver.failed && steps < 300_000) {
    solver.step()
    steps++
  }
  const out: any = solver.solved ? solver.getOutputSimpleRouteJson() : null
  let g: any
  try {
    g = convertSrjToGraphicsObject((out ?? srj) as any)
  } catch {
    g = solver.visualize()
  }
  const svg = getSvgFromGraphicsObject(g, { backgroundColor: "white" })
  await sharp(Buffer.from(svg), { density: 150 }).png().toFile(`/tmp/${name}.png`)
  console.log(`${name}: solved=${solver.solved} -> /tmp/${name}.png`)
}

async function main() {
  const arg = process.argv[2] ?? "synthetic"
  const maxIters = Number(process.argv[3] ?? 5)
  if (arg === "synthetic") {
    const input = syntheticBoard()
    // toy board: we own the (2-layer) stackup, so a hand-built SRJ is fine.
    await runLoop(input, "synthetic", maxIters, (out) =>
      buildSrj(out, input.bounds, 2),
    )
  } else {
    const { input, cj, padPortMap } = mintAnchored(arg)
    const mode = process.argv[4]
    const label = arg.split("/").pop()!
    // real board: route via the production builder, which reads the true layer
    // count / clearances / obstacles from the circuit-json (no hand-built SRJ).
    const makeSrj = (out: PackOutput) =>
      (
        getSimpleRouteJsonFromCircuitJson({
          circuitJson: applyPackToCj(cj, out, padPortMap),
        }) as any
      ).simpleRouteJson
    if (mode === "applycheck") {
      const out = pack(input)
      const applied = applyPackToCj(cj, out, padPortMap)
      const comps = applied.filter((e) => e.type === "pcb_component")
      const padsByComp: Record<string, any[]> = {}
      for (const e of applied)
        if (e.type === "pcb_smtpad" || e.type === "pcb_plated_hole")
          (padsByComp[e.pcb_component_id] ??= []).push(e)
      const portById = new Map(
        applied
          .filter((e) => e.type === "pcb_port")
          .map((p) => [p.pcb_port_id, p]),
      )
      const movableSet = new Set(
        input.components.filter((c) => !c.isStatic).map((c) => c.componentId),
      )
      let worstCenter = 0
      let worstPortPad = 0
      let n = 0
      for (const c of comps) {
        if (!movableSet.has(c.pcb_component_id)) continue
        const pads = padsByComp[c.pcb_component_id] ?? []
        if (!pads.length) continue
        n++
        const cx = pads.reduce((s, p) => s + p.x, 0) / pads.length
        const cy = pads.reduce((s, p) => s + p.y, 0) / pads.length
        worstCenter = Math.max(
          worstCenter,
          Math.hypot(c.center.x - cx, c.center.y - cy),
        )
        for (const p of pads) {
          const port = portById.get(p.pcb_port_id)
          if (port)
            worstPortPad = Math.max(
              worstPortPad,
              Math.hypot(port.x - p.x, port.y - p.y),
            )
        }
      }
      // Did the APPLIED board actually move off the human positions, or is it
      // still the human board? Compare applied component centers to original.
      const humanCenter = new Map<string, { x: number; y: number }>()
      for (const e of cj)
        if (e.type === "pcb_component") humanCenter.set(e.pcb_component_id, e.center)
      const vsHuman: number[] = []
      for (const c of comps) {
        if (!movableSet.has(c.pcb_component_id)) continue
        const h = humanCenter.get(c.pcb_component_id)
        if (h) vsHuman.push(Math.hypot(c.center.x - h.x, c.center.y - h.y))
      }
      vsHuman.sort((a, b) => b - a)
      const meanVsHuman =
        vsHuman.reduce((s, x) => s + x, 0) / (vsHuman.length || 1)
      console.log(
        `applycheck (movable=${n}): worst |center - padCentroid| = ${worstCenter.toFixed(2)}mm | worst |port - pad| = ${worstPortPad.toFixed(2)}mm`,
      )
      console.log(
        `  APPLIED vs HUMAN center: mean ${meanVsHuman.toFixed(2)}mm, max ${vsHuman[0]?.toFixed(2)}mm  (near 0 => apply didn't move; large => moved)`,
      )
    } else if (mode === "packdump") {
      const out = pack(input)
      const statById = new Map(
        input.components.map((c) => [c.componentId, c.isStatic]),
      )
      const mov = out.components.find((c) => !statById.get(c.componentId))!
      console.log("OUT comp keys:", JSON.stringify(Object.keys(mov)))
      console.log(
        `OUT componentId=${mov.componentId} center=${JSON.stringify(mov.center)} pad0.padId=${(mov.pads as any)?.[0]?.padId} pad0.absC=${JSON.stringify((mov.pads as any)?.[0]?.absoluteCenter)}`,
      )
      const human = cj.find(
        (e) => e.type === "pcb_component" && e.pcb_component_id === mov.componentId,
      )
      console.log(`CJ human center=${JSON.stringify(human?.center)}`)
      const applied = applyPackToCj(cj, out, padPortMap)
      const appComp = applied.find(
        (e) => e.type === "pcb_component" && e.pcb_component_id === mov.componentId,
      )
      console.log(`APPLIED center=${JSON.stringify(appComp?.center)}`)
    } else if (mode === "diffpass") {
      const out = pack(input)
      const orig = new Map<string, { x: number; y: number }>()
      for (const e of cj)
        if (e.type === "pcb_component") orig.set(e.pcb_component_id, e.center)
      const movableSet = new Set(
        input.components.filter((c) => !c.isStatic).map((c) => c.componentId),
      )
      const ds: number[] = []
      for (const c of out.components) {
        if (!movableSet.has(c.componentId)) continue
        const o = orig.get(c.componentId)
        if (!o) continue
        ds.push(Math.hypot(c.center.x - o.x, c.center.y - o.y))
      }
      ds.sort((a, b) => b - a)
      const mean = ds.reduce((s, x) => s + x, 0) / (ds.length || 1)
      console.log(
        `movable passives: ${ds.length} | moved >0.5mm: ${ds.filter((d) => d > 0.5).length} | mean disp ${mean.toFixed(2)}mm | max ${ds[0]?.toFixed(2)}mm`,
      )
      console.log(
        `  top displacements (mm): ${ds.slice(0, 8).map((d) => d.toFixed(1)).join(", ")}`,
      )
    } else if (mode === "packpic") {
      const am = process.env.ANCHOR ?? "anchored"
      await renderPlacement(
        applyPackToCj(cj, pack(input), padPortMap),
        `pack-${am}-${label}`,
      )
    } else if (mode === "pair") {
      await renderPlacement(cj, `pair-${label}-HUMAN`)
      await renderPlacement(
        applyPackToCj(cj, pack(input), padPortMap),
        `pair-${label}-PACK`,
      )
    } else if (mode === "diag") {
      await renderDiagnostic(
        cj,
        pack(input),
        padPortMap,
        label.replace(/[^\w]+/g, "_"),
      )
    } else if (mode === "rendernum") {
      await renderNumbered(makeSrj(pack(input)), label.replace(/[^\w]+/g, "_"))
    } else if (mode === "verify") {
      verifyConnectivity(applyPackToCj(cj, pack(input), padPortMap), "pack")
    } else if (mode === "verifyorig") {
      verifyConnectivity(cj, "human")
    } else if (mode === "coverage") {
      dumpCoverage(makeSrj(pack(input)))
    } else if (mode === "render") {
      await renderRoutes(makeSrj(pack(input)), label.replace(/[^\w]+/g, "_"))
    } else if (mode === "signal") {
      dumpSignals(makeSrj(pack(input)))
    } else if (mode === "outer") {
      await runOuter(input, label, Number(process.argv[5] ?? 8), maxIters, makeSrj)
    } else if (mode === "conndiag") {
      await runLoop(input, label, maxIters, makeSrj, (bestOut) => {
        const placed = applyPackToCj(cj, bestOut, padPortMap)
        connBreakdown(placed, makeSrj(bestOut), "loop-best")
        // Dump a self-contained artifact so the routability of the loop-best
        // placement can be re-verified INDEPENDENTLY (no homemade instrument):
        // applied cj (ports positioned) + the production-routed traces.
        const applied = placed.filter(
          (e) => e.type !== "pcb_trace" && e.type !== "pcb_via",
        )
        const srjP = (
          getSimpleRouteJsonFromCircuitJson({ circuitJson: applied }) as any
        ).simpleRouteJson
        const sv: any = new CapacityMeshSolver(srjP)
        let st = 0
        while (!sv.solved && !sv.failed && st < 300_000) {
          sv.step()
          st++
        }
        const outP: any = sv.solved
          ? (sv.getOutputSimpleRouteJson?.() ?? { traces: [] })
          : { traces: [] }
        const artifactPath = process.env.ARTIFACT ?? "/tmp/loopbest-artifact.json"
        writeFileSync(
          artifactPath,
          JSON.stringify({
            board: label,
            solved: sv.solved,
            cj: applied,
            traces: outP.traces ?? [],
          }),
        )
        console.log(`wrote artifact ${artifactPath} (solved=${sv.solved})`)
      })
    } else {
      if (mode) (input as any).packPlacementStrategy = mode
      const safe = label.replace(/[^\w]+/g, "_")
      await runLoop(input, label, maxIters, makeSrj, async (bestOut) => {
        verifyConnectivity(applyPackToCj(cj, bestOut, padPortMap), "loop-best")
        // Render the recovered placement (routed) + the human board for before/after.
        await renderRoutes(makeSrj(bestOut), `loopbest-${safe}`)
        const humanSrj = (
          getSimpleRouteJsonFromCircuitJson({ circuitJson: cj }) as any
        ).simpleRouteJson
        await renderRoutes(humanSrj, `human-${safe}`)
      })
    }
  }
}
main()
