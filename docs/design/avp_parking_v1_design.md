# AVP Parking Map V1 - Final Design Specification

## 1. Approval

- Milestone: PP02.01
- Status: APPROVED
- Approved steps: MD-R01, MD-R02, MD-R03
- Approved decisions: MD-D01 through MD-D22
- Acceptance criteria: MG-C01 through MG-C12

## 2. Map Identity

- Map ID: avp_parking_v1
- Map version: 1.0.0
- Format: Lanelet2 OSM
- Frame ID: map
- Projection: Local Cartesian
- Origin latitude: 0.0 deg
- Origin longitude: 0.0 deg
- Origin altitude: 0.0 m
- Position unit: meter
- Angle unit: radian
- Map bounds: x=[0,34], y=[0,20]
- Map source: direct Lanelet2 generation
- MetaDrive conversion: not used

## 3. Vehicle Geometry

- Reference point: rear axle center
- Wheelbase: 2.790 m
- Wheel tread: 1.640 m
- Front overhang: 1.000 m
- Rear overhang: 1.100 m
- Vehicle length: 4.890 m
- Vehicle width: 1.896 m
- Maximum steering angle: 0.700 rad
- Safety margin: 0.100 m
- Body center offset: (1.345, 0.0) m
- Collision footprint:
  - x=[-1.2,3.89]
  - y=[-1.048,1.048]

## 4. Layout

- Two opposing parking rows
- Six parking spaces per row
- Total parking spaces: 12
- Parking angle: 90 degrees
- Parking width: 3.0 m
- Parking length: 6.0 m
- Main aisle width: 8.0 m
- Each road lane width: 4.0 m
- Parking row length: 18.0 m
- End clearance: 8.0 m at each end

## 5. Road Lanelets

| ID | X interval | Y interval | Direction | Centerline Y |
|---|---|---|---|---|
|101|0-8|6-10|East|8|
|102|8-14|6-10|East|8|
|103|14-20|6-10|East|8|
|104|20-26|6-10|East|8|
|105|26-34|6-10|East|8|
|201|8-0|10-14|West|12|
|202|14-8|10-14|West|12|
|203|20-14|10-14|West|12|
|204|26-20|10-14|West|12|
|205|34-26|10-14|West|12|

Expected following relations:

- 101 -> 102 -> 103 -> 104 -> 105
- 205 -> 204 -> 203 -> 202 -> 201

No U-turn lanelets.
No lane change to the opposite-direction lane.

Consecutive lanelets share endpoint Point IDs.
Opposite-direction lanelets share the center boundary
with the appropriate inverted orientation.

## 6. Parking Areas

| Area ID | Parking ID | X range | Y range | Approach IDs |
|---|---|---|---|---|
|1001|P01|8-11|14-20|101,102,202,203|
|1002|P02|11-14|14-20|101,102,202,203|
|1003|P03|14-17|14-20|102,103,203,204|
|1004|P04|17-20|14-20|102,103,203,204|
|1005|P05|20-23|14-20|103,104,204,205|
|1006|P06|23-26|14-20|103,104,204,205|
|1007|P07|8-11|0-6|101,102,202,203|
|1008|P08|11-14|0-6|101,102,202,203|
|1009|P09|14-17|0-6|102,103,203,204|
|1010|P10|17-20|0-6|102,103,203,204|
|1011|P11|20-23|0-6|103,104,204,205|
|1012|P12|23-26|0-6|103,104,204,205|

North row entrance: y=14, inward yaw=+pi/2.
South row entrance: y=6, inward yaw=-pi/2.

Entrance endpoints are ordered by increasing x when
converted into the common ParkingArea model.

Each entrance is a LineString belonging to the
corresponding Area outer boundary.

Parking goal pose is calculated dynamically from
parking geometry and vehicle body center offset.

## 7. Maneuver Areas

| Area ID | Region ID | X range | Y range |
|---|---|---|---|
|2001|main_aisle|0-34|6-14|
|2002|west_end|0-8|0-20|
|2003|east_end|26-34|0-20|

The union of maneuver areas is 464 square meters.

Mission drivable region:
road region UNION maneuver region UNION authorized parking.

Unauthorized parking spaces are excluded.

Static obstacles are defined separately in scenario YAML.

## 8. Semantic Attributes

Road Lanelet:
- type=lanelet
- subtype=road
- location=urban
- one_way=yes
- participant:vehicle=yes

Parking Area:
- type=multipolygon
- subtype=parking
- avp:role=parking_area
- avp:parking_id
- avp:approach_lanelet_ids

Parking Entrance:
- avp:role=parking_entrance
- avp:parking_id

Maneuver Area:
- type=multipolygon
- avp:role=maneuver_area
- avp:region_id

AVP-prefixed attributes are project-specific semantics.

## 9. Primitive IDs

- Road Lanelets: 101-105, 201-205
- Parking Areas: 1001-1012
- Maneuver Areas: 2001-2003
- Points: 10000-19999
- LineStrings: 20000-29999

## 10. Default Mission

- Start pose: (4.0,8.0,0.0)
- Start speed: 0.0 m/s
- Start lanelet: 101
- Target parking: P03
- Parking mode: FORWARD
- Motion policy: FORWARD_ONLY
- Expected goal: (15.5,15.655,pi/2)
- Pickup pose: (29.0,8.0,0.0)
- Pickup lanelet: 105

## 11. Implementation Paths

- scripts/map_generation/generate_avp_parking_v1.py
- simulation/maps/avp_parking_v1/avp_parking_v1.osm

## 12. Acceptance Criteria

- MG-C01: OSM generation
- MG-C02: Lanelet2 load-back
- MG-C03: 10 Road Lanelets
- MG-C04: 12 Parking Areas
- MG-C05: 3 Maneuver Areas
- MG-C06: 12 valid parking entrances
- MG-C07: Geometry matches design
- MG-C08: No primitive ID conflicts
- MG-C09: Expected directed vehicle routing
- MG-C10: Parking semantics and approach associations
- MG-C11: Projection round-trip tolerance of 0.001 m
- MG-C12: Preserve PP01 packages and existing maps

## 13. Limitations

- No U-turn routing connection in V1.
- No dynamic obstacles.
- No algorithmic parking feasibility claim.
- No swept-footprint verification at design stage.
- No direct Autoware compatibility claim.
- No modification of the approved PP01 baseline.
