# Mall Emergency & Fire Safety — Standard Operating Procedure

Document: MALL-FS-SOP · Revision 3 · Owner: Mall Safety & Security Office
Applies to: all mall staff, security officers, and the autonomous fire-fighting robot.

---

## [SOP-00] Purpose, Scope & Emergency Exit Map
**Zone:** `general`

**Safety Warning:** Life safety comes first: evacuate people before protecting property.

This SOP defines how staff and the autonomous fire-fighting robot respond to smoke and fire in each mall zone.

### Emergency Exits
1. Main Exit (South-West) — primary public exit, grid cells [5,0]–[5,1].
2. East Emergency Exit E-1 — grid cell [3,5], serves the electrical wing and the east corridor.
3. South Emergency Exit S-2 — grid cell [5,5], serves the food court.
4. North Service Exit N-1 — grid cell [0,0], serves the north retail corridor.

### Emergency Contacts
- Civil Defense (Fire Brigade): 180
- Ambulance: 123
- Police: 122
- Mall Security Control Room: internal extension 100

### Command Roles
- Incident Commander: duty Security Supervisor until Civil Defense arrives.
- Floor Wardens: guide shoppers to the assigned exits and perform zone sweeps.
- Technical Officer: isolates power and gas on the Incident Commander's order.

---

## [SOP-01] Smoke Pre-Alert Protocol
**Zone:** `smoke`

**Safety Warning:** Smoke without visible flame can hide a growing fire: treat every smoke alert as a potential fire until it is verified.

### Immediate Actions
1. Raise a Level-1 Pre-Alert to the Security Control Room and log the affected cells.
2. Dispatch the nearest Floor Warden to verify the source visually within 2 minutes.
3. Keep the robot on standby at its dock with the water pump OFF; do not spray on smoke alone.
4. Switch HVAC in the affected zone to smoke-extract mode to avoid spreading smoke to other zones.
5. Stop new shoppers from entering the affected zone.

### Escalation
1. If flame, heat, or rising smoke density is confirmed, escalate to the zone fire protocol immediately.
2. If the source is a false alarm (steam, cooking fumes, dust), record the cause and stand down.

---

## [SOP-02] Electrical Room Fire — Class C High-Voltage
**Zone:** `electrical_room`
**Fire Class:** Class C (energized electrical equipment)

**Safety Warning:** STRICTLY NO WATER — energized high-voltage equipment. Water or foam can cause electrocution and arc flash. The robot must hold its water pump (SAFETY HOLD).

### Immediate Actions
1. Robot enters SAFETY HOLD: stop, keep a safe standoff, and never spray water into the electrical room.
2. Technical Officer isolates Main Breaker #3 from the remote panel in the Security Control Room.
3. Deploy CO2 or dry-chemical (ABC powder) extinguishers only; never water or foam.
4. Only trained staff wearing insulated gloves may approach, and only after power isolation is confirmed.
5. Keep the electrical room door closed to starve the fire of oxygen if it cannot be fought safely.

### Evacuation Route
1. Evacuate the north-east wing immediately through East Emergency Exit E-1.
2. Use North Service Exit N-1 as the secondary route if E-1 is blocked by smoke.
3. Floor Wardens sweep the adjacent corridor cells [1,3]–[1,5] and confirm they are empty.

### Notification
1. Notify Civil Defense (180) immediately and state "Class C electrical fire, power isolation in progress".
2. Inform the utility provider and building management of the power shutdown.

---

## [SOP-03] Food Court Fire — Class A/K Kitchen & Crowd Fire
**Zone:** `food_court`
**Fire Class:** Class A (ordinary combustibles) and Class K (cooking oils and fats)

**Safety Warning:** Never spray a water jet on burning cooking oil (Class K) — use a wet-chemical extinguisher or fine water mist only. High crowd density: prevent stampedes.

### Immediate Actions
1. Cut gas line valve G-2 at the food court gas manifold immediately.
2. Kitchen staff activate hood suppression systems and use Class K wet-chemical extinguishers on oil fires.
3. The robot may deploy water or fine mist on Class A materials (seating, packaging, decor) once gas is shut off.
4. Switch off cooking equipment and electrical supply to food court stalls.

### Evacuation Route
1. Evacuate the crowd through South Emergency Exit S-2 and East Emergency Exit E-1.
2. Floor Wardens use calm, repeated announcements; do not run, do not use escalators toward the fire.
3. Direct people away from the Main Exit corridor to avoid crowd crush at a single exit.
4. Assist children, elderly, and people with disabilities first.

### Notification
1. Notify Civil Defense (180) and report "Food court fire, gas isolated, crowd evacuating".
2. Request an ambulance (123) if any smoke inhalation or burns are reported.

---

## [SOP-04] Main Exit Fire — Egress Blockage Protocol
**Zone:** `main_exit`
**Fire Class:** Class A (typical), egress-critical

**Safety Warning:** The primary escape route is compromised: redirect every shopper to secondary emergency exits immediately.

### Immediate Actions
1. Announce that the Main Exit is closed and redirect shoppers to the secondary emergency exits.
2. Prioritize path clearance: the robot suppresses the fire to reopen the exit corridor as fast as possible.
3. Prop open secondary exit doors and unlock all emergency exit hardware.
4. Station Floor Wardens at corridor junctions to stop people moving toward the Main Exit.

### Evacuation Route
1. If the Main Exit is blocked, redirect shoppers to North Service Exit N-1 and East Emergency Exit E-1.
2. Use South Emergency Exit S-2 for people in the food court area.
3. Do not reopen the Main Exit until the Incident Commander declares it clear.

### Notification
1. Notify Civil Defense (180) and report "Main exit blocked by fire, secondary exits in use".

---

## [SOP-05] Retail Corridor Fire — Standard Class A Protocol
**Zone:** `retail_corridor`
**Fire Class:** Class A (clothing, paper, plastics, furnishings)

**Safety Warning:** Contain the fire to the affected shop units — close fire shutters and evacuate adjacent stores before suppression.

### Immediate Actions
1. Close fire shutters of the affected and neighboring shop units to contain the fire.
2. The robot deploys the water pump on the fire from the nearest safe standoff cell.
3. Staff may use water or ABC extinguishers on small Class A fires if it is safe to do so.
4. Shut down HVAC recirculation in the corridor to limit smoke spread.

### Evacuation Route
1. Evacuate adjacent stores on both sides of the corridor first.
2. Guide shoppers to the nearest exit that does not pass the fire (Main Exit or North Service Exit N-1).
3. Floor Wardens sweep fitting rooms, restrooms, and stock rooms.

### Notification
1. Notify Civil Defense (180) if the fire is not controlled within 2 minutes or spreads beyond one unit.

---

## [SOP-06] Robot Water Safety Gate Rules
**Zone:** `general`

**Safety Warning:** The robot never sprays water in a zone marked water_allowed = false; it enters SAFETY HOLD and waits for human responders.

### Rules
1. Water is allowed in the food court (Class A materials only), main exit, and retail corridor.
2. Water is forbidden in the electrical room: the robot stops (command S) and holds its standoff position.
3. The robot never drives into a burning cell; it sprays from an adjacent safe standoff cell.
4. When several fires burn at once, the robot attacks the highest-priority cluster first (zone weight, cluster size, distance).
5. The water pump is switched OFF (command X) as soon as the target cell is extinguished.

---

## [SOP-07] Incident Report Template & Checklist
**Zone:** `report`

**Safety Warning:** Complete the incident report within 24 hours and preserve evidence (camera frames, robot logs).

### Checklist
1. Date, time, and duration of the incident.
2. Zone(s) and grid cells affected.
3. Detection source (camera AI, smoke detector, staff report).
4. Fire class and severity level.
5. Suppression method used (robot water pump, CO2, dry chemical, wet chemical).
6. Power or gas isolation performed (breaker or valve ID).
7. Evacuation routes used and headcount confirmation.
8. Injuries, Civil Defense attendance, and damage summary.
9. Robot command log and camera evidence attached.
10. Corrective actions and sign-off by the Incident Commander.
