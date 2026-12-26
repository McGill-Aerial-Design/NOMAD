# Plugin-owned ground link router

The NOMAD plugin runs this C# router inside Mission Planner. It combines configured
physical telemetry links into one bidirectional loopback connection for the host.
Physical links and the preferred link are saved per aircraft profile.

![NOMAD Links settings with ELRS and LTE links](../../../docs/images/router-settings.png)

## Configure a route

1. Disconnect Mission Planner before changing aircraft or route settings.
2. Open **NOMAD → Settings → Links**. Add the reviewed UDP, TCP or serial physical
   links and select the preferred enabled link. The dialogs distinguish local UDP
   listening ports, remote TCP server ports and explicit COM devices.
3. Enable the router, review the local UDPCl port,
   then Save. An empty physical-link list opens no connections.
4. Connect Mission Planner using **UDPCl**, host `127.0.0.1`, and that profile's
   `RouterLocalPort`. The plugin creates one bidirectional consumer named
   `mission_planner`.
5. Verify the live aircraft and inspect **Link Status** before using controls.

A UDP link without an inbound peer needs explicit `RemoteHost` and `RemotePort`
to deliver outbound data. TCP and COM require explicit endpoints. Never point a
physical link back at the router's own loopback consumer.

## Routing behavior

The engine retains UDP/TCP/serial transport, MAVLink frame parsing, link health,
active-link failover/recovery, duplicate suppression and parameter-transaction pinning.
Commands leave on one selected link. A failed send is reported without engine-level
frame retry; MP owns higher-level command retries. A frame with a wrong checksum is not passed on, and it counts as a
frame error of its link; the search for the next frame starts inside its bytes. The router has the checksum seed only of
the messages that it reads. For all others, 1 of 256 damaged frames passes, and Mission Planner drops that one. A link that has the aircraft does not
prove command authority or physical aircraft outcomes.

### When a link has the aircraft

A link **has the aircraft** if a frame of the autopilot of the selected aircraft arrived in the last 3.5 s. The health and
the notices use this rule. The flight commands of NOMAD have the same limit for the heartbeat.

- An autopilot is a sender whose heartbeat has an autopilot type or component 1, and not the type of a ground station.
- Each frame of the autopilot counts, not only its heartbeat. Thus a radio that loses many frames keeps the aircraft.
- `RADIO_STATUS` does not count, because the radio makes it.
- The selected aircraft is the system ID that is selected in Mission Planner. The router reads it in each cycle. While
  nothing is selected, the last selection stays.
- If the selected ID was not an autopilot since the start of the router, each aircraft counts. A new selection or a stop of
  the router ends this memory. A link that closes does not.

The router prefers a link that has the selected aircraft, then a link that has a different aircraft, then a link that gets
data. The second step is for an aircraft that was replaced while the old ID is still selected. A link that lost the selected
aircraft and still gets data keeps its place for 30 s, because its commands can still arrive.

| The active link gets | Has the aircraft | Health | The router |
|---|---|---|---|
| Frames of the selected autopilot | Yes | From loss, rate and heartbeat | Keeps the link |
| Only frames of a different autopilot | No, after 3.5 s | Critical | Changes at once to a link that has the selected aircraft |
| Only frames of a station, companion, gimbal or radio | No, after 3.5 s | Critical | Changes at once to a link that has the selected aircraft, and after 30 s to a link that has a different one |
| No frames | No, after 3 s | Disconnected | Changes at once to a link that gets data |
| No aircraft, and no other link has one | No | Critical | Keeps the link |
| No aircraft, but the operator selected the link | No | Critical or Disconnected | Keeps the link |

The operator sees "lost the aircraft" or "Aircraft not heard" in a notice. After a new selection, the notices start again.
The router goes back to the preferred link when that link has the aircraft and a health of Fair or better for 10 s.
Parameter requests stay on one link for 4 s. They leave it earlier if only the active link has the aircraft.

### What a link without the aircraft gets

A peer can wait for a first packet after a battery change, and only a write shows that a TCP peer is gone. Therefore a
link without an aircraft gets a heartbeat for each heartbeat of the ground station, but never a command:

- The heartbeat has the system ID 254, or 253 if the ground station uses 254. ArduPilot counts only the ID of its own ground
  station for the ground station failsafe. Thus this heartbeat cannot stop the failsafe or start it again.
- It has no signature.
- A link that has a different aircraft gets nothing.
- A UDP link without `RemoteHost` gets nothing. Its peer must speak first.
- These writes have their own thread. A blocked port does not hold a command of a different link.

The active link gets each heartbeat and each command while it gets data. This is also true if the data comes only from a
radio or a companion computer, as in Mission Planner without the router.

ArduPilot starts its ground station failsafe after 5 s without a heartbeat of its station (`FS_GCS_TIMEOUT`). If the
aircraft hears the station but the station does not hear the aircraft, this occurs:

- All links are silent: the failsafe starts one time.
- The active link still gets data from a radio or a companion computer: the failsafe does not start.

The manager disposes old sockets/workers before replacing routing settings.
Unchanged settings keep physical links running. Profile changes require an explicit
host reconnection and live-aircraft verification.

## Validate changes

From the repository root, after building the plugin:

```powershell
pixi run test-ground-router-logic
pixi run test-plugin-router-ui
```

The logic gate compiles the engine and plugin owner and exercises real loopback
sockets: frame splits/batching, dedup, failover, parameter pinning,
ownership replacement, UTC jumps, reconnect and bounded load. These tests do not
qualify ELRS/LTE RF links, physical takeover or aircraft failsafes.

See [architecture](../../../docs/architecture.md) and
[operations](../../../docs/operations.md) for current product ownership.
