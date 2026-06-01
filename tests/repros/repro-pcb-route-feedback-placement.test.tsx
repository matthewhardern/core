import { expect, test } from "bun:test"
import { getTestFixture } from "tests/fixtures/get-test-fixture"

// Smoke test for packPlacementStrategy="route_feedback": the PCB pack phase
// should pack, route internally to refine placement, and commit a placement
// without throwing, leaving every component positioned and the board routable.
test("pcb route_feedback placement renders end to end", async () => {
  const { circuit } = getTestFixture()

  circuit.add(
    <board width="22mm" height="22mm">
      <group packPlacementStrategy="route_feedback">
        <chip
          name="U1"
          footprint="soic8"
          connections={{
            pin1: "net.GND",
            pin2: ".R1 > .pin1",
            pin3: ".C1 > .pin1",
            pin8: "net.V3_3",
          }}
        />
        <resistor name="R1" resistance="10k" footprint="0402" />
        <capacitor name="C1" capacitance="100nF" footprint="0402" />
        <trace from=".R1 > .pin2" to="net.V3_3" />
        <trace from=".C1 > .pin2" to="net.GND" />
      </group>
    </board>,
  )

  await circuit.renderUntilSettled()
  const cj = circuit.getCircuitJson()

  const pcbComponents = cj.filter((e) => e.type === "pcb_component")
  expect(pcbComponents.length).toBe(3)

  // Placement ran: components carry finite centers.
  for (const comp of pcbComponents as any[]) {
    expect(Number.isFinite(comp.center?.x)).toBe(true)
    expect(Number.isFinite(comp.center?.y)).toBe(true)
  }

  // The refine commits a routable placement: no unconnected pcb ports.
  const unconnected = cj.filter(
    (e) => e.type === "pcb_port_not_connected_error",
  )
  expect(unconnected.length).toBe(0)
})
