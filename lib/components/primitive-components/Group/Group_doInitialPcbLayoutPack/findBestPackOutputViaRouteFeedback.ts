import { pack, type PackInput, type PackOutput } from "calculate-packing"
import { CapacityMeshSolver } from "@tscircuit/capacity-autorouter"
import { transformPCBElements } from "@tscircuit/circuit-json-util"
import {
  compose,
  identity,
  rotate,
  translate,
  type Matrix,
} from "transformation-matrix"
import { getSimpleRouteJsonFromCircuitJson } from "lib/utils/autorouting/getSimpleRouteJsonFromCircuitJson"

// Pf threshold above which a router mesh node counts as a routing-failure
// hotspot (a cell the router struggled to push capacity through).
const PF_HOT = 0.05
const MAX_ROUTE_STEPS = 300_000

type HeatCell = {
  x: number
  y: number
  w: number
  h: number
  pf: number
}

type Score = {
  solved: boolean
  coverage: number
  failCost: number
  heat: HeatCell[]
}

/**
 * Apply a PackOutput onto a CLONE of the base circuit-json (never the live db),
 * using the SAME transform composition as applyPackOutput so the placement we
 * evaluate matches the one that will eventually be committed. transformPCBElements
 * moves a component together with its pads and ports, so the routed result is
 * geometrically faithful. Existing copper is dropped; the router re-derives it.
 */
export const buildCandidateCircuitJson = (
  baseCircuitJson: any[],
  packOutput: PackOutput,
  globalTransform: Matrix,
): any[] => {
  const clone: any[] = baseCircuitJson.map((e) => structuredClone(e))
  const compById = new Map<string, any>()
  for (const e of clone)
    if (e.type === "pcb_component") compById.set(e.pcb_component_id, e)

  for (const packed of packOutput.components) {
    const comp = compById.get(packed.componentId)
    if (!comp) continue // pcb_group entries are handled by the real apply only
    const originalCenter = comp.center ?? { x: 0, y: 0 }
    const rotationDegrees =
      packed.ccwRotationDegrees ?? packed.ccwRotationOffset ?? 0
    const matrix = compose(
      globalTransform,
      translate(packed.center.x, packed.center.y),
      rotate((rotationDegrees * Math.PI) / 180),
      translate(-originalCenter.x, -originalCenter.y),
    )
    const related = clone.filter(
      (e) => "pcb_component_id" in e && e.pcb_component_id === packed.componentId,
    )
    transformPCBElements(related as any, matrix)
  }

  return clone.filter((e) => e.type !== "pcb_trace" && e.type !== "pcb_via")
}

/**
 * Route a candidate placement and score it. coverage = fraction of connections
 * that produced at least one trace; failCost = sum+peak of the router's per-node
 * probability-of-failure (Pf), which concentrates at the real failure loci and
 * is ~0 on a board that routes. heat carries the per-node Pf so the caller can
 * repulse movable parts off the hotspots.
 */
const routeAndScore = (srj: any): Score => {
  const solver: any = new CapacityMeshSolver(srj)
  let steps = 0
  while (!solver.solved && !solver.failed && steps < MAX_ROUTE_STEPS) {
    solver.step()
    steps++
  }
  const out: any = solver.solved
    ? (solver.getOutputSimpleRouteJson?.() ?? {})
    : {}
  const total = srj.connections.length
  const covered = new Set<string>(
    (out.traces ?? []).map((t: any) => t.connection_name).filter(Boolean),
  )
  const coverage = total ? covered.size / total : 1

  const nodes: any[] = solver.capacityNodes ?? []
  const pp = solver.portPointPathingSolver
  const ws = pp?.winningSolver ?? pp?.activeSubSolver ?? pp
  const heat: HeatCell[] = []
  let peakPf = 0
  let sumPf = 0
  for (const n of nodes) {
    let pf = 0
    try {
      const v = typeof ws?.computeNodePf === "function" ? ws.computeNodePf(n) : 0
      pf = typeof v === "number" && Number.isFinite(v) ? v : 0
    } catch {
      pf = 0
    }
    heat.push({ x: n.center.x, y: n.center.y, w: n.width, h: n.height, pf })
    if (pf > peakPf) peakPf = pf
    sumPf += pf
  }
  return { solved: solver.solved, coverage, failCost: sumPf + peakPf, heat }
}

// Turn routing-failure hotspots into repulsion obstacles for the next pack. The
// obstacle is sized by `strength` so the packer pushes movable parts off the
// cell; static (anchored) components are unaffected by the packer.
const heatToObstacles = (
  heat: HeatCell[],
  threshold: number,
  strength: number,
) =>
  heat
    .filter((h) => h.pf >= threshold)
    .map((h, i) => ({
      obstacleId: `route_hot_${i}`,
      absoluteCenter: { x: h.x, y: h.y },
      width: h.w * strength,
      height: h.h * strength,
    }))

/**
 * Refine a PCB placement using routing feedback. Packs once, routes, repulses
 * movable components off the routing-failure hotspots, re-packs, and keeps the
 * best placement found. Search is exploratory (varied repulsion strength + a
 * walk-perturbation when stuck) so it does not stall in a local basin.
 *
 * Pure over circuit-json: returns the best PackOutput. The caller commits it via
 * the normal applyPackOutput. Routing here is throwaway scoring only.
 */
export const findBestPackOutputViaRouteFeedback = (opts: {
  baseCircuitJson: any[]
  packInput: PackInput
  globalTransform?: Matrix
  maxIters?: number
  log?: (msg: string) => void
}): PackOutput => {
  const {
    baseCircuitJson,
    packInput,
    globalTransform = identity(),
    maxIters = 16,
    log,
  } = opts

  const makeSrj = (out: PackOutput) =>
    (
      getSimpleRouteJsonFromCircuitJson({
        circuitJson: buildCandidateCircuitJson(
          baseCircuitJson,
          out,
          globalTransform,
        ),
      }) as any
    ).simpleRouteJson

  const baseOut = pack(packInput)
  let best = routeAndScore(makeSrj(baseOut))
  let bestOut = baseOut
  let prev = best
  log?.(
    `route-feedback baseline: solved=${best.solved} coverage=${best.coverage.toFixed(3)} cost=${best.failCost.toFixed(2)}`,
  )

  // Vary repulsion strength across iterations so more iterations EXPLORE; when
  // stuck for a few rounds, perturb off the last candidate's hotspots (a walk)
  // to escape the basin. No early stop: run the full budget, track the best.
  const strengths = [1.6, 2.5, 1.0, 3.5, 0.7, 2.0, 1.3, 4.0]
  let stuck = 0
  for (let iter = 1; iter <= maxIters; iter++) {
    const strength = strengths[(iter - 1) % strengths.length]!
    const heatSrc = stuck >= 3 ? prev.heat : best.heat
    const obstacles = heatToObstacles(heatSrc, PF_HOT, strength)
    if (obstacles.length === 0) break // no failure hotspots -> converged

    let candOut: PackOutput
    let cand: Score
    try {
      candOut = pack({ ...packInput, obstacles })
      cand = routeAndScore(makeSrj(candOut))
    } catch {
      stuck++
      continue
    }
    prev = cand

    // Routing more connections always wins; otherwise take lower congestion at
    // equal coverage, so a flip to fully-routed is never rejected over a tick.
    const moreRouted = cand.coverage > best.coverage + 1e-9
    const sameRoutedLessCongested =
      cand.coverage >= best.coverage - 1e-9 &&
      cand.failCost < best.failCost - 1e-9
    if (moreRouted || sameRoutedLessCongested) {
      best = cand
      bestOut = candOut
      stuck = 0
    } else {
      stuck++
    }
  }

  log?.(
    `route-feedback best: solved=${best.solved} coverage=${best.coverage.toFixed(3)} cost=${best.failCost.toFixed(2)}`,
  )
  return bestOut
}
