# Candidate surface algorithm spike (milestone 8)

## Current generator

After seam reconciliation, automatic ledge detection uses generated floors and
physical collision independently of authored navigation. It clips overlapping
boundary spans and can insert receiving edges inside lower floor triangles,
preserving the floor planes and connectivity around interior port endpoints.
Matched external portals remain pinned. Proposed ledge partitions commit only after
topology validation; unrepresentable proposals are omitted with warnings while
independent valid drops and the supporting floor survive. Allocation failures stop
generation. Ordinary floor paths already satisfy
traversal; separate floors receive clear downward connections before island
compaction. Validated descents extend an anchored network downward from reachable
departure floors, including chains of descents. A landing in that network cannot
retain an otherwise inaccessible floor above it merely because it has a downward exit.
In entrance-anchored exterior selections, descended-to floors must also have a directed
route back to a matched door or required authored crossing, so one-way drops cannot
retain surrounding scenery with no exit.
Scarce departure apertures are allocated before broad floors consume
their receiving edges, and existing valid links are reused when rebuilding.
Standing-body sweeps follow the actual collision support within the configured
floor-height approximation allowance. Uneven support within walking climb remains
traversable, with the same extra headroom reserved for stepping. Thin walls, ceilings and navigation
exclusions still block the swept volume; horizontal voids supply no landing route.

Solid landings must exceed walking climb and stay below the resolved
`fJumpFallHeightMinNPC`, with vertical voxel uncertainty. Missing settings use the
game default; invalid settings disable drops. Deep landings covered by physical
water can absorb a larger fall; water depth must accommodate the standing profile.
Effective CELL/WRLD planes and placed horizontal water-shader surfaces supply this
coverage, independently of authored water flags. Water-supported searches account
for the greater horizontal projection of deep descents. These surfaces supply no
solid raster floor. Floor simplification preserves walking components and exact
departure and landing triangles for generated drops, allows bounded boundary trimming
elsewhere, and remaps linked triangles. Batch caches retain collision, water coverage
and the resolved fall ceiling.
Automatic drop generation remains within each generated CELL; validation can
follow ordinary cell portals to prove an equivalent route outside that CELL.

Creation Kit dropdowns are authored traversal permissions, not a runtime damage
test: actors trust them without evaluating obstacles or fall distance. See the
[Creation Kit navmesh guidance](https://ck.uesp.net/wiki/Category:Navmesh) and
[Bethesda editor workflow](https://geckwiki.com/index.php/Navmesh_Creation_Workflow).
The NPC fall-height setting, rather than the player's threshold, bounds solid-ground
falls; [fall-damage mod settings](https://www.nexusmods.com/skyrim/mods/73286)
document their separate roles. Runtime scripts and actor-specific movement or
damage changes are outside this static collision check.

The application now uses Recast Navigation for candidate generation. The
polygon-based measurements and decisions below document the previous spike and
remain useful as comparison evidence; they do not describe the active run path.
The Recast adapter consumes supported terrain and collision, clips input to a supported halo around the
selected exterior CELL, converts Skyrim world Z-up to Recast Y-up, and runs Recast's voxel rasterization, walkability
filters, radius erosion, configurable region partitioning, contour construction,
polygon mesh construction, and floor-height detail sampling. Vertical collision
faces remain rasterization input as obstructions, even though their horizontal
projection has no area.
The Skyrim extraction layer tags assets in the landscape rock directory as
obstacle-only collision, normalizing case, separators and the optional meshes
prefix. The neutral generator consumes this tag without interpreting model
names. Every tagged face contributes a solid raster span but cannot become
a walkable floor, including through coincident terrain or low-obstacle promotion.
The policy leaves architectural stone and terrain eligible for navigation.
Furniture and container base records, and bases explicitly carrying Skyrim's
Obstacle header flag, retain supported collision with the same obstacle-only tag.
These placements cannot become floor evidence or seam-repair anchors. The flag
follows winning overrides, historical versions and effective runtime base swaps.
Other static collision is eligible regardless of asset filename or clutter/furniture
directory; slope, climb, clearance, erosion, region size and reachability determine
its surviving floor.
Inventory placements retain their existing exclusion policy. Extraction triangulates closed
`bhkConvexVerticesShape` vertex hulls and boxes, and tessellates spheres and capsule
sides with hemispherical ends, including through list and shape-transform wrappers.
Shape and compressed-chunk transforms apply in Havok space; active `bhkRigidBodyT`
transforms precede conversion to model units and the collision target's non-root
node ancestry, then the placed-reference transform, which replaces the NIF root transform. Ordinary `bhkRigidBody`
translation and rotation are inactive. Shared shapes retain each distinct placement.
Convex hull construction uses exact orientation signs for nearly coplanar samples,
preserving closed, consistently wound boundaries without moving source vertices.
Convex skin radii are not expanded; degenerate hulls and invalid primitive dimensions
supply no collision. Without supported collision these obstacles
remain unsupported for generation; visual fallback meshes do not supply permanent obstruction.
Shape decoding requires physical contact response and excludes nonphysical Skyrim
collision layers, including NonCollidable and triggers. Havok phantom bodies are
query volumes: extraction excludes them without a required-geometry failure while
retaining physical siblings in the same asset. Unknown bodies and incomplete solid
collision remain failures. A shape's presence or an asset's clutter classification
cannot create solid collision.
The same filter applies to inspection, generation and collision-impact selection.
Base records carrying the supported editor-marker flag supply no runtime geometry
and do not request model assets. The flag follows winning and historical base records
and effective runtime swaps; names and model availability do not determine this exclusion.
The supported flag types follow [xEdit's record definitions](https://github.com/TES5Edit/TES5Edit/blob/dev-4.1.6/Core/wbDefinitionsTES5.pas).

Persistent static fire effects supply a `navigation_exclusion` source even when their
NIF has no supported solid collision. Extraction bounds visible coal, ember and
log meshes in model coordinates, including shape and ancestor transforms, then
applies the placed reference transform. Flame geometry supplies bounds when fuel
is absent. Glow and distortion billboards do not define the footprint. The closed
exclusion bounds are obstacle-only policy geometry, distinct from Havok collision
and display meshes. Their raster spans prevent navigation across the fire bed
while keeping surrounding hearth floors eligible. Assets with no recognized fuel
or flame geometry report unsupported coverage. This asset policy is shared by
inspection, single-cell generation, batch generation and collision-impact selection.
Candidate source evidence records the obstacle tag, and obstacle triangles are
counted in `rejected_obstruction`.

Fire bounds are rectangular. A containing static hearth's decoded recessed bed
supplies their XY extent and orientation. Transient fire effects, hazards and
scripted activators supply no permanent exclusion; trap mechanisms retain collision.
Collision-impact selection includes historical hearth/fire dependencies.

Operable DOOR references do not supply permanent collision or render geometry:
their closed model pose would obstruct an intended portal. Extraction records
them as excluded while preserving reference metadata for exit matching. Exterior
non-automatic teleport doors with valid base-object bounds and reciprocal arrival metadata
supply an obstacle-only volume from their placed bounds: teleportation does not
provide a same-world route through the threshold into scenery. Exit matching uses
the reciprocal arrival position on the accessible side. Missing or invalid return
metadata supplies no boundary volume. This policy uses geometry and teleport
records independently of authored NAVM. Static door frames, thresholds and
adjoining floors remain eligible geometry. Automatic DOOR trigger bounds describe
activation space, so they supply no solid threshold volume; their reciprocal
arrival positions still anchor generated navigation.
Stateful ACTI passages use the same open-traversal policy for their movable parts:
animated panel branches supply neither permanent collision nor display fallback,
while fixed frame and threshold siblings remain eligible. Paired Open/Close NIF
sequences identify panels without relying on model names; behavior-graph assets
with door, gate or portcullis names use their changing transform controllers.
Descendant collision and render shapes follow the panel policy. Containers and
furniture keep their ordinary obstacle policy. External HKX state graphs are not
evaluated, so extraction omits moving panels rather than guessing a parked pose.
Collision-impact selection compares threshold volumes at their historical
placement/base-record versions and includes destination entrances when return-side
teleport metadata changes.

Before ledge rejection, standing-clearance filtering and radius erosion, the
adapter repairs narrow unsupported raster seams between collision pieces. Both
endpoints must be supported standing floors within the profile's climb limit.
The unsupported width is bounded by the agent radius at the effective voxel
resolution. Inserted columns use the higher endpoint's floor and require clear
standing volume. Slope-rejected risers at or below the crossing height permit
bounded steps between supported treads. Explicitly excluded obstacle collision
cannot anchor or fill a crossing; solids intruding into standing volume block it.
Proposals inspect the unchanged heightfield, so repairs cannot chain across a
wider void. Ordinary walkability filters still apply to the completed field.
Candidate warnings report repaired columns. This automatic stage uses the same
movement and voxel settings in single-cell and batch generation.

Region partitioning defaults to watershed; the
CLI and Windows UI also expose monotone and layer partitioning. The selected
strategy is recorded in `candidate-navm.json`. It exports Recast height-detail triangles for the neutral
candidate JSON/OBJ and combined GLB. Horizontal voxel size grows with the
extracted area to limit grid dimensions. Finer voxels resolve narrow stair treads,
while larger extracted areas can lose them. The navigation profile supplies
traversable climb and other movement limits. The shared CLI/UI advanced settings
configure requested horizontal and vertical voxel sizes, contour simplification
error, optional maximum edge length and merge-area multiplier. Contour error is
an upper bound: if simplification collapses a surviving voxel region or produces
inverted or nonconvex coarse polygons, construction retries the complete contour
set at finer tolerance until every retained region has a consistent mesh.
Coarse polygons must have the expected Recast winding and cannot reuse a directed
edge on the same floor. Neighboring regions share one simplification pass, preserving their
common interfaces without overlapping coarse and fine boundaries.
Recast can collapse a watershed region enclosed by one other region even at zero
contour error. If refinement cannot produce consistent polygons for every retained region, the adapter
repartitions the already-retained spans with layer partitioning and rebuilds the
complete contour set. Recovery preserves the initial walkability and island
filtering decisions, and reports its use in candidate warnings; the recorded
partitioning setting remains the requested strategy. Unrepresentable recovered
regions still fail generation.
Supported geometry must fit Recast's packed vertical span range at the requested
vertical voxel size. The adapter rejects unrepresentable extents before
rasterization can clamp distant solids into artificial floors. Cached batch
candidates undergo the same scene-height validation without rerunning Recast.
Missing retained-region contours remain failures. Batch generation logs cell-local
failures and continues without replacing those cells' authored geometry.
Recast merges convex contour polygons before height sampling and triangulates the
result for the neutral mesh. Disconnected
regions below the profile's minimum area are removed. Watershed and monotone
partitioning can merge small adjacent regions; layer partitioning does not use
the merge threshold. Recast converts the area thresholds to horizontal voxel
cells. This filters small orphan surfaces before polygon construction.
The compact heightfield stays alive through detail construction. Sampling
spacing scales with horizontal voxel size. Height approximation error is bounded
by the larger of the movement profile's climb and the vertical voxel size.
This lets straight stairs form compact ramp surfaces without reproducing every
riser; the voxel filters enforce climb, clearance and obstacle exclusion before
simplification. Turns, landings and nonplanar terrain add height samples where
needed. Detail vertices use world coordinates and patch-local triangle indices;
conversion restores Skyrim axes, removes Recast's additional height offset, and joins shared
patch vertices before adjacency and reachability filtering. Landings and stair
interiors therefore retain floor evidence beyond the contour corners. Long
contour edges and detail sampling limits still require scene inspection.

After CELL clipping, a neutral surface cleanup removes redundant samples before
source evidence, regions, doors or portals receive triangle identities. A sample
inside the floor can be removed only when its complete incident fan is coplanar.
An exposed sample additionally requires a straight boundary in world XYZ and
must respect the configured contour edge-length limit. The fan's untouched rim
is triangulated without moving its vertices or changing the floor footprint.
This removes small straight-edge triangles and redundant planar detail across
Recast patch interfaces while preserving obstacle openings and narrow routes.
Boundary height bends, silhouette corners, mixed triangle flags, CELL seam samples
and ambiguous or unrepresentable fans remain intact. This stage preserves floor
heights with only double arithmetic roundoff, leaving the vertical approximation
budget available for cleanup after connection repair.
Disjoint fan edits run in bounded passes; cleanup favors safety over a minimum
possible triangle count. Both desktop and CLI generation use this automatic
stage, including batch workers. The candidate pipeline revision invalidates
cached meshes produced with different simplification semantics.

After authored border repairs, a second cleanup reduces triangle count on uneven
floors and collision outlines. It exhausts footprint-preserving vertex removals
before spending the boundary trimming budget. Smallest-first exposed-triangle
pruning and low-area boundary fan cuts then remove detail within that shared
budget, followed by a final pruning pass. Leaves attached by one shared edge
can be pruned; a triangle with one exposed edge requires an interior opposite vertex,
preserving an alternate shared-edge route through that fan.
Triangles spanning a passage between boundary vertices and entire islands remain
intact. Every removed footprint must stay inside a horizontal band around the
immutable original boundary of its own connected floor. The band width derives
from the agent footprint diameter, and cumulative removed horizontal area is
capped separately for each original connected floor.

Several original boundary segments can jointly cover a long, thin triangle.
Coverage is proven by subdividing its footprint into pieces whose corners lie
within one convex segment-distance band. A piece with unproven interior coverage
at the subdivision limit is retained. Corner-only distance tests are insufficient.
Pruning changes no surviving floor heights. Fan retriangulation can
trim outward ears, but never fill concave obstacle corners. Both pruning and fan
cuts consume the same original-boundary and area budgets, preventing progressive
inward peeling. New boundary edges respect the configured contour edge limit.

Vertical approximation during fan cleanup is bounded by the vertical voxel size
against the candidate entering this stage. Nearly planar patches can be
validated against a fitted plane. Other patches compare original and replacement
heights at every vertex of their projected triangle intersections, including edge
crossings. The height difference is affine on each intersection, so those checks
bound the error throughout the retained floor without requiring a planar patch.
Immutable contributor unions preserve this bound across all passes;
contributor neighborhoods are bounded to keep approximation local. Replacement
slopes stay within the greater of the movement profile's slope limit and the
original patch's slope envelope. The approximation pass runs once, after the
generator's exact cleanup, so separate stages do not spend the height budget twice.
Door and portal triangles are pinned; protected vertices may bound an interior
retriangulation that preserves every rim vertex and edge, allowing redundant
interior detail to be removed beside protected floor boundaries.
Source contributors, region membership and connection indices are remapped
transactionally, and failed topology validation leaves the candidate intact.
Single-cell runs invoke this pass after reachability filtering; batch workers
invoke it before caching and generated-to-generated border reconciliation, so
reciprocal generated triangle identities remain under the batch linker's control.

`polygons_before_simplification` records Recast triangles after CELL clipping,
before this cleanup and component retention. `output_polygons` records the
surviving result; their difference also includes unreachable component removal.
Warnings separately report triangle reductions and local error budgets. Counts after
border stitching can include additional portal repair triangles. Cleanup does
not impose an engine triangle budget or remove necessary geometry to hit one.
Reductions depend on redundant floor detail and boundary slivers; curved terrain,
height transitions and narrow passages can require substantially more triangles
than flat floors.

Automated checks verify coverage at matching floor heights, shared-edge
reachability, clearance rejection and separation of stacked levels. Geometry,
parameters and expectations live in the test builders; exported scenes and
reports provide inspection evidence. Coverage and route connectivity are checked
separately from topology, since a valid mesh can still omit intended routes.
Coarse voxels can erase valid treads before detail sampling; climb is rounded
down to whole vertical voxels. A world-aligned vertical voxel lattice keeps shared
floors quantized consistently across cells with different minimum collision heights.
Candidate warnings report quantization and
adaptive horizontal resolution instead of silently presenting requested values
as the effective constraints.

After polygon construction and CELL clipping, single-cell generation retains all
surviving walkable components until authored border matching finishes. It then
uses the shared reachability filter. Contiguous exterior selections with matched
doors retain entrance-reachable networks and supported routes replacing required
authored crossings to untouched neighbors. Required crossings remain access anchors
even when their route reaches an entrance outside the selected area. Incidental
boundary matches and area ranking cannot retain disconnected scenery in that area.
Doorless selections and interiors retain the largest connected floor by horizontal
area, plus components reaching a matched door or authored neighbor.
Cells without authored navigation or doors can therefore receive generated floors,
including interiors. Door matching selects the closest compatible triangle within
the horizontal and vertical reach derived from the movement profile and voxel sizes.
Other isolated floors are removed; open borders and vertex-only contact do not
provide access anchors. Filtering
preserves source evidence and remaps polygon, neighbor, region, door and vertex
indices; removed triangles are counted in `rejected_unreachable`. Exterior input
includes a halo sized for radius erosion and neighboring voxels; the resulting
mesh is clipped to the selected CELL after Recast construction. This preserves
walkable seams where supported terrain or collision continues across the border.

With an adjacent NAVM, stitching matches complete authored boundary edges at
compatible heights. Selected-cell authored external links also define required
crossings, resolved through neighboring return entries or a geometric edge match.
Both single-cell and batch linking repair complete authored partitions spanning
multiple generated fans, including when there is no selected-cell authored NAVM.
The neighboring authored floor bounds repair depth in that case. Matching repeats
after successful repairs so endpoint alignment can expose earlier partitions.
New authored height bends can use supported interior samples with step-bounded
height displacement. If continuous floor triangulation cannot preserve the slope
envelope, a narrow border strip can retain authored heights and join the supporting
floor at a climb-compatible internal edge. The floor keeps its sampled heights;
both levels retain their slopes. Cavity growth preserves these step interfaces.
When direct subdivision cannot retain a crossing, stitching replaces a connected
boundary cavity with a triangulation constrained by the complete neighboring edge
and the untouched interior rim. Its repair depth follows the authored floor
triangle, with height matching accounting for authored endpoint drift. Dynamic
programming considers alternative diagonals and bounds replacement slopes by the
configured limit or the existing generated cavity's slope envelope, whichever is
greater; required crossings also retain the selected authored floor's envelope.
Terminal chains can end short of a portal or turn into the cell: endpoint projection
and the authored floor's repair bounds select the complete cavity.
Within a simple cavity, stitching tries the projected cuts and compatible boundary
vertices beyond either portal endpoint. Every consumed boundary sample remains in
the exterior repair band; the untouched interior rim keeps its vertex identities.
These alternative cuts can absorb seam slivers and terminal turns without relaxing
endpoint height limits, replacement slopes, or preservation of established portals.
Candidate cache compatibility includes these provisional authored-border repairs.
Near-coincident endpoints align through their incident fans before cavity
construction. Removed seam height detail can become a bounded interior sample
when rim-only triangulation cannot preserve the floor's slope envelope. Cavity
growth includes incident triangles reaching the repair band through a vertex;
their centroids need not be inside it. Source contributors, region membership, door anchors, and other portals
are remapped transactionally. Missing authored crossings produce warnings and
leave open boundaries, including when no candidate floor survives.
The shared Cell runner supplies generation input to identify authored crossings
onto excluded obstacle collision. When no compatible generated boundary floor
survives, positive upward collision support at both interior anchor samples closes
that crossing with a warning. Render fallback, untagged collision and missing source
evidence cannot establish obstacle-floor closure. Plugin export removes incoming
links for every omitted crossing.
At shared CELL corners, separate authored endpoint heights join through internal
step edges. Strip samples move into supported floor within the strip inset and
share a slope-bounded plane; the interior floor retains its sampled heights.
Bookkeeping repair compacts unused vertices and rebuilds invalid region membership,
door region joins, adjacency and contours before revalidation. Incomplete source
evidence and invalid geometry remain failures.
Single-cell generation fails export on invalid topology. Plugin and load-order
batches skip cell-local generation/topology failures and preserve those cells as
authored neighbors. Complete successful candidates are reconciled together;
cell-attributed reconciliation failures can be skipped after complete graph rollback
under the continue error policy. Unattributable graph errors stop export.
Compatible collinear generated subdivisions are coalesced
by retriangulating their incident fans while preserving the interior rim and
horizontal footprint. Mixed regions or flags, existing portal triangles, invalid
topology, and nonwalkable replacements prevent coalescing.
A containing generated edge can be split into smaller
segments to match authored partitions, retaining its remaining triangles and
updating region, provenance, and door joins. Near-coincident endpoints are aligned
to avoid collapsed connector triangles. Subdivision commits only when every
existing portal survives; incompatible proposals leave the candidate unchanged.
Extensions obey distance, step, slope,
and welding constraints. Inward authored offsets trim generated fans; outward
offsets add connectors. Matched endpoints preserve the exact authored edge,
including bounded deviations from the nominal CELL border. Explicit reciprocal
authored crossings can retain endpoint drift within the movement profile's border halo; incidental geometric
matches keep the general authored-border tolerance. Other generated
vertices stay inside the CELL. Terminal seam endpoints extend through their
complete incident fans when movement and topology permit, preserving shared
interior vertices. Short corner edges select their nearest CELL side, and one
triangle can consume portals on multiple sides. Unmatched CELL seam wedges
retract through interior fans, preserving their floor plane and shared interior
edges. Fan centers use double intermediates and every child must retain positive
horizontal winding in the stored float coordinates. If neither the seam inset nor
the floor centroid is strictly interior after rounding, the triangle stays intact
and the subsequent validated endpoint movement retracts its seam. This preserves
thin floor triangles without requiring an unrepresentable interior sample.
Unpaired border vertices move inward with the agent footprint and weld
tolerance bounding the displacement. Matched endpoints remain pinned. Inward
movement follows exact coincident vertex uses, keeping distinct thin-edge
endpoints separate even when they fall within one weld-tolerance bucket. Moves
must preserve positive area, the affected floor slope envelope and existing portals;
an unmovable seam retains valid floor with an open-boundary warning. Each nonplanar fan can try individual
floor-centroid directions when its average would increase the slope envelope.
Fan slope comparisons allow floating-point roundoff.
Unmatched border vertices and edges describe incomplete connectivity and produce warnings.
The shared reachability filter retains the largest connected floor plus components
with a real neighboring portal or matched door. Region, source, door, vertex and portal indices are compacted;
contours are rebuilt from the final boundaries. Stitch validation requires exact
reversed endpoint equality and unique consuming edges for every saved portal.
No portal is invented across unsupported gaps.
Entrance positions appear as orange markers, including unmatched entrances.
See the [glossary](glossary.md) for the Creation Kit border-bar interpretation
and the distinction between neighboring geometry and saved return links.

Exterior terrain can come from coordinate-matched parent LAND only through explicit
WRLD inheritance when the child has no LAND. Authored references and NAVMs remain
in their owning worldspace. Engine default water elevations resolve through the
world hierarchy rather than becoming literal water planes.

Authored crossings are repair targets for single cells and for the outside boundary of
any generated selection. Both authored floor triangles bound the repair cavity;
height variation follows the selected authored floor, with resolved submerged
swimming crossings using the supported water column. Continuous components are
repaired independently of height-step interfaces and flag changes. Partial floor
support and terminal chains can seed a repair. Connected cavities preserve pinned
portals and interior rims; floor samples and wider strips distribute height changes
within the slope envelope before climb-compatible internal joins.

When a required crossing remains missing, nearby authoritative floor may support
bounded edits to the adjacent authored boundary fan. An offset beyond direct climb
matching must move toward the corroborated floor within the repair height budget;
source comparisons allow raster height rounding. Shared matched endpoints remain
fixed, and repair revisits crossings made compatible by later partitions.
Endpoint movement is limited
by the movement profile's border halo, climb and slope budget. Local free fan
heights may relax within those bounds, preserving per-face winding and slope;
unrelated portals and matched endpoints stay fixed. A short terminal triangle may
extend an existing generated fan within that same halo. No authored floor is copied
into the generated interior. Candidates carry original-position checked edit plans
in `authored_border_vertex_edits`; export verifies and merges those plans and
rebuilds edited neighbor spatial grids without renumbering their geometry or
connection tables. A crossing that remains missing is omitted with a warning.

Plugin and load-order scopes retain all surviving Recast floor components, including
isolated interiors and exterior borders awaiting generated neighbors. Only untouched
cells supply authored border edges; batch stitching provisionally preserves unpaired seams
and unanchored components. The complete generated set supplies common
seam partitions, compatible shared heights and reciprocal generated triangle indices.
Partition endpoints come only from overlapping, height-compatible floor groups;
contours on unrelated stacked surfaces cannot subdivide a crossing below them.
Height correction is shared in proportion to each seam triangle's interior depth,
limiting deformation of thin clipped floors. Subdivision centers interpolate the
adjusted triangle corners to keep the repair continuous.
Shared corner heights are planned together; established portal endpoints remain pinned.
Linking repeats until corner welding exposes no new compatible shared intervals.
Different authored corner heights use separate vertices and climb-compatible internal
edges. Thin float-coordinate strips use boundary triangulation when an interior
centroid cannot be represented or would lie outside the CELL due to offset authored portals.
Triangle subdivision preserves regions, flags, source joins and door anchors. Exact
XY edge matching and mutual nearest-height adjacency distinguish thin edges and
stacked floors; contour tracing follows incident triangle adjacency.

`--skip-existing-navmesh` protects cells with winning NAVM records. Other selected
cells provisionally retain every walkable component and link to each other's generated mesh,
including when the plugin starts without navmesh. Valid empty targets remain completed
replacements when source geometry contains no supported walkable floor.

Shared reachability joins batch shared-edge components through reciprocal
generated portals. Matched doors and untouched authored neighbors anchor accessible
networks. Each contiguous selected exterior area and each interior also retains
its largest network by horizontal area. Remaining isolated roofs and other floors
are removed regardless of their area or the number of CELLs they span. Open borders,
generated portals alone and vertex-only contact do not anchor islands. Separate
selected areas and worldspaces retain independent primary networks. Filtering runs
for fresh and cached candidates, remapping geometry, evidence, regions, doors and
both generated portal destinations before rebuilding contours and validating topology.
Removed triangles contribute to `rejected_unreachable`.

Recast height-detail patches are checked before the compact heightfield is released.
An overlapping patch is retriangulated with its original boundary and floor samples;
valid patches keep their triangulation. Exact sampled endpoints remain shared with
neighboring patches. Repair does not reuse authored geometry. The repaired detail
edges are checked again; unresolved overlaps fail generation. Coarse partition
validation precedes detail sampling because normalizing an inverted coarse face
can put it on the same side of a shared edge as its neighbor. Those coplanar
triangles overlap in horizontal area even when a scene viewer displays a continuous floor.

Source-triangle provenance is recovered by the closest source height at each
generated triangle's XY centroid. This is an approximate audit join after
voxelization. Recast's smoothing and erosion can remove small supported areas;
output is still an inspection candidate and is not Bethesda NAVM serialization.
Agent dimensions, clearance, slope, step height, radius and minimum region area
feed the Recast build through the shared navigation profile. Voxel/contour
controls come from `RecastSettings` and are retained in candidate JSON and cache
fingerprints. Weld tolerance controls later geometry/border matching; profile
contour tolerance and cell-border policy remain export evidence and do not
control voxel construction. See [advanced generation settings](operator-workflow.md#advanced-generation-settings).

A Windows UI terrain-only run on a local exterior CELL on 2026-09-29 produced
516 Recast candidate triangles in two connected regions. Its candidate topology
validated and `scene.glb` contained a `Candidate NAVM` object with 516 triangles.
The named CELL is reproduction data rather than a special-case rule.

## Evidence and decision

The shared application paths classify the final candidate after authored-border
reshaping. `TagCandidateTriangles` compares world-space centroids against the
effective CELL/WRLD water plane for water tags, independently of authored water
markings. Preferred-path tags use the closest overlapping authored floor;
water and preferred-path bits are independent. Unmarked authored surfaces constrain nearest-height
matching, preventing lower route markings from leaking onto upper surfaces.
Water and preferred-path classification each have an independent enable setting
and change flags only. It is approximate at boundaries
and does not infer preference where authored route intent is unavailable.


The local exterior benchmark is the existing `output/default` export
for CELL `00008EA2` at (26, 25). Its saved `geometry.json` identifies the
winning LAND and collision sources and contains 98,558 source triangles:
2,048 LAND, 17,748 collision, and 78,762 render fallback. The run reports
306 missing models among 643 references with model paths. These counts were
read from the saved export on 2026-09-27; the asset bytes are local and are not
committed. The benchmark manifest still has no configured interior or bridge
cell, so coordinate alignment for those cases is **unverified**. The roadmap's
real interior/exterior decision gate is therefore not claimed as passed.

At 16 Skyrim units per horizontal sample, a single 4,096-unit cell needs
65,536 heightfield columns; at 8 units it needs 262,144. Multiple layers per
column are necessary for overpasses. The current evidence has only 19,796
authoritative terrain/collision triangles, so a voxel grid would allocate
many columns without evidence and would rasterize exact LAND/bridge edges.
Its fixed resolution also makes a narrow passage change with cell placement.

An end-to-end read-only run against the installed vanilla `Skyrim.esm` CELL
`00008EA2` at (26, 25), using `--terrain-only --generate-candidate` and
an 18-unit climb, completed in 8.45 seconds on this development machine. The
decoded LAND supplied 2,048 triangles. The candidate accepted 1,639,
rejected 409 for slope, and emitted 1,639 polygons in 89 regions with valid
index/adjacency/contour topology. The combined GLB has a separate Candidate
NAVM layer and 6,089 displayed triangles. The source LAND bounds are
X 106,496–110,592 and Y 102,400–106,496; candidate vertices are emitted in
that same world coordinate system. This run measures the whole parser/export
path, not just generation, and excludes collision by request. Its fragmented
regions are a review signal, not evidence of playable navigation.

The local Riverwood CELL reproduction uses the five supported collision
placements beneath the existing elevated walkway NAVM. Before the region and
inset fixes, that walkway had no candidate polygons. In a 2026-09-28 run with
one neighboring-cell ring and the historical 18-unit climb, the candidate
had 83 walkway polygons in one region; all 18 existing walkway NAVM polygon centroids lay on
those candidate polygons at the same height. Candidate topology was valid.
This checks coverage of one known structure, not navigation quality across all
bridges or stairs. The local asset cache supplied 755 models; 222 referenced
models remained unavailable in that run.

A 2026-09-28 terrain-only rerun of the local exterior benchmark with the
interior simplifier and the historical 18-unit climb had 2,202 polygons
after filtering and edge splitting, then 1,984 after simplification (218 fewer, 9.9%). It kept
four connected regions and passed candidate topology validation. This
resolved load order selected an exterior CELL override, so its counts differ
from the earlier vanilla run above. A synthetic flat grid of 72 source
triangles produces fewer than 36 candidate polygons with identical area;
peak, opening, stacked-level, and ripple fixtures check the guarded cases.

Choose **polygon-based construction** for this milestone. Filter original
terrain/collision triangles, canonicalize near-coincident placed-mesh seams
within 0.25 world units, split partial edges at compatible T junctions,
form regions through traversable shared edges, inset exposed edges by agent
radius, split partial edges created by that inset, then triangulate the clipped
polygons. This retains vertical layers
and a direct source-triangle audit trail; seam vertices may move by at most
0.25 world units. After region filtering, interior vertices of convex,
connected fans are removed when all contributing source triangles and the
replacement triangles stay within half a step-height-bounded height tolerance
of the same fitted plane. The total vertical difference is at most the
smaller of 16 world units or the fixed step height. The
replacement triangles must still satisfy the fixed slope, clearance, and
wall-obstruction checks. Fan boundaries, including obstacle openings, cell
borders, and distinct height levels, are retained exactly. This reduces
surface detail without relaxing
source eligibility or create links. Runtime
and memory scaling are tied primarily to source triangle and edge counts.
The measured source distribution above is evidence for that choice, not a
performance result for the new generator. Re-run this comparison with real
interior and bridge scenes before treating generated candidates as production
navigation.

## Scope and limitations

Generation is opt-in and emits a neutral JSON candidate plus OBJ and GLB
inspection views. The JSON includes the fixed human settings and all parameter
values, source-triangle provenance (including LAND sample coordinates),
regions, contours, polygon neighbors, and topology findings.
`polygons[].source_triangles` and `regions[].source_triangles` join to
`source_triangles[].input_index`; each `geometry_source` joins to
`geometry_sources[]`. `polygons[].source_triangle` remains a primary source
index for simple joins; a simplified polygon can cover several input triangles,
all of which appear in its `source_triangles` list. It does not assign a
Bethesda FormID or serialize NVNM.
The candidate is reproducible for identical scene geometry, source order, and
fixed settings. Triangle order from the resolved load order is part of the input.
Live placed DOOR references, including doors enabled later by gameplay, are matched to nearby generated polygons at
compatible heights. Every retained component must reach a matched entrance or a
CELL boundary edge. For exterior targets with
a resolved load order, `border_links` records neighboring NAVM targets for complete
matched edges and marks required authored crossings for reachability filtering.
The guarded writer serializes matched door and border portals.

Only LAND and supported Havok collision are eligible by default. Render
fallback remains diagnostic evidence and is never silently promoted to
walkable ground or an authoritative obstruction. Unsupported collision,
missing meshes, and incomplete LAND can leave real walkable areas absent.
Clearance uses vertical triangle intersections at triangle vertices, edge
midpoints, and centroid. A steep wall from another collision placement that
traverses a floor triangle from side to side is an obstruction. Rails and
posts in the same placed mesh do not discard the entire floor triangle;
local obstacle trimming is still incomplete. These discrete tests cannot prove
continuous capsule clearance or door semantics. The agent-radius inset
addresses exposed region edges, but complex corners and very thin triangles
may be removed. Exterior selection without neighbors uses triangle centroids
within the selected cell, and the border policy preserves its outer edges.
With `--neighboring-cell-radius`, the generator includes extracted neighbor
cells and welds matching border edges into the same region when their height
difference fits the step profile. Candidate surfaces are clipped to the outer
bounds of the extracted exterior area, including triangles that merely cross
those bounds; a missing neighbor never becomes an invented link.
Independent surfaces on different levels remain separate unless a traversable
step or ramp provides a shared edge; matching XY coordinates alone do not join
stacked floors. Supported collision missing from a walkway can still leave it
uncovered, and unsupported crossings require inspection rather than a guessed
bridge.

## Batch target boundaries

Plugin and load-order scopes reuse this generator per target CELL, with
neighboring source geometry and persistent placements provided by the impact
index. The candidate bounds remain the target CELL bounds. Generated borders
must be reconciled to reciprocal generated triangle identities before combined
plugin serialization. See [batch rebuilding](batch-rebuilding.md).
