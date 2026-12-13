# Mapping input compatibility

The current Mapping agreement provides a progressively updated 2.5D raster with 0.10 m cells. This document compares it with the shipped input contract. It proposes no implementation or interface changes.

| Mapping agreement | Implemented coverage | Compatibility |
|---|---|---|
| Ground elevation (m) | WorldModel.elevation_m, NumPy array of shape (rows, cols), converted to native float | Pass observed heights in metres. NaN means no elevation observation. Infinity is rejected. |
| FREE / OCCUPIED / UNKNOWN | WorldModel.occupancy, immutable int8 array with the same shape | Recode producer values to FREE=0, OCCUPIED=1, UNKNOWN=−1. Elevation validity and occupancy are independent. |
| Dimensions, resolution, origin | GridGeometry.rows, cols, resolution_m, origin_x_m, origin_y_m | 0.10 m is accepted. Axis-aligned raster only. Origin is the lower-left outer face, rows increase y, columns increase x. Index, origin and axis conventions must agree. |
| Frame, map identity, map revision | WorldModel.frame_id, GraphGenerator(map_id, ...), update(..., map_revision=...) | Map ID and revision live outside WorldModel. Revisions increase as nonnegative integers. No grid orientation transform is ingested. |
| Slope, roughness, step height | No per-cell fields for these layers | Existing WALK and transition checks derive their own support and motion geometry from elevation and occupancy. Supplied terrain descriptors cannot override or supplement those checks. |
| Elevation variance, ground confidence, observed status, timestamp | No confidence, variance, timestamp or observed-mask fields | Mapping must communicate missing elevation as NaN and unknown occupancy as UNKNOWN. The separate observed mask, confidence thresholds and time semantics require agreement before use. |
| Obstacle distance, object footprint, visible obstacle height | No dedicated layers | The categorical occupancy raster is the current collision input for the ground footprint. Distance, semantic footprint and obstacle height are not retained or treated as clearance. |
| Semantic class, semantic confidence, object ID | No semantic layers or object references | The graph and Cost publication cannot carry these fields today. |
| Overhead clearance and passing-underneath observations | No 2.5D overhead or underside field | The images show a proposed clearance field. Mapping previously reported that full overhead and known-free 3D evidence are unavailable. Confirm observable underside format, spatial coverage, confidence, and how unknown is represented. |
| Known-free 3D airspace | Optional WorldModel.airspace holds aligned Airspace voxel evidence | A 2.5D height, visible obstacle top, or isolated underside estimate cannot establish a complete swept volume. Omit the air layer with the current Mapping feed. F then publishes ground only. |

## Integration implications

Each update supplies the full accumulated WorldModel snapshot. WorldModel copies its arrays into immutable storage. Progressive observations are supported inside a fixed frame, origin, dimensions and resolution. Resizing, an origin change or a frame change requires a new generator instance. Existing incremental invalidation observes changes in ground occupancy, elevation and optional voxel occupancy. Changes confined to unsupported layers cannot trigger a graph update on their own.

The existing SyntheticMapAdapter is for an earlier fixture format with centimetre heights and −1/0/100 occupancy. A Mapping producer can construct WorldModel directly after aligning and encoding the agreed fields. No live Mapping adapter exists for the richer agreement.

**Open compatibility issues:** Confirm the producer's axis and revision conventions if they differ from the implemented conventions. Confirm how observed status maps into each supported layer. Agree on the passing-underneath representation before making clearance-dependent decisions from it. Ground integration is possible with the supported subset. Verified flight and directional air transitions require independently supplied aligned observed 3D evidence. A 0.10 m input is supported by the type contract. Mission 7's synthetic validation used its own raster resolution and does not establish performance or reachability for the live Mapping feed.

[Input implementation](m4_planning_core/world.py) · [Airspace evidence](m4_planning_core/airspace.py) · [Synthetic fixture adapter](m4_planning_core/adapter.py) · [Mission 8 handover](MISSION_8_HANDOVER.md)
