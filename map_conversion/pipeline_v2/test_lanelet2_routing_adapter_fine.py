from lanelet2_routing_adapter_fine import (
    Lanelet2RoutingAdapter,
    source_id_text,
)

adapter = Lanelet2RoutingAdapter()

# --------------------------------------------------
# 1. Basic graph statistics
# --------------------------------------------------

nodes = set(adapter.source_to_lanelet.keys())

edges = {
    (source, target)
    for source, targets in adapter.allowed_adjacency.items()
    for target in targets
}

print("========== GRAPH STATISTICS ==========")
print(f"Nodes: {len(nodes)}")
print(f"Edges: {len(edges)}")

# --------------------------------------------------
# 2. Find a valid route
# --------------------------------------------------

# Select a real edge as a guaranteed reachable test.
valid_edge = sorted(
    edges,
    key=lambda e: (source_id_text(e[0]), source_id_text(e[1]))
)[0]

start, goal = valid_edge

route = adapter.shortest_path(start, goal)

print("\n========== VALID ROUTE TEST ==========")
print("Start:", source_id_text(start))
print("Goal: ", source_id_text(goal))

if route is None:
    raise RuntimeError("A direct authoritative edge was not routable")

print("Route:")
for i, lane_id in enumerate(route):
    print(f"  {i}: {source_id_text(lane_id)}")

# --------------------------------------------------
# 3. Validate every route transition
# --------------------------------------------------

route_edges = list(zip(route[:-1], route[1:]))

invalid_route_edges = [
    (source, target)
    for source, target in route_edges
    if not adapter.is_transition_allowed(source, target)
]

print("\n========== ROUTE WHITELIST CHECK ==========")
print("Route transitions:", len(route_edges))
print("Invalid transitions:", len(invalid_route_edges))

for source, target in invalid_route_edges:
    print(source_id_text(source), "->", source_id_text(target))

# --------------------------------------------------
# 4. Test excluded geometric edges
# --------------------------------------------------

excluded = adapter.excluded_geometric_edges

excluded_allowed = [
    (source, target)
    for source, target in excluded
    if adapter.is_transition_allowed(source, target)
]

print("\n========== EXCLUDED EDGE TEST ==========")
print("Excluded geometric edges:", len(excluded))
print("Incorrectly accepted:", len(excluded_allowed))

# --------------------------------------------------
# 5. Test all authoritative edges
# --------------------------------------------------

failed_edges = []

for source, target in edges:
    path = adapter.shortest_path(source, target)

    if path is None:
        failed_edges.append((source, target))
        continue

    if len(path) != 2:
        failed_edges.append((source, target))
        continue

print("\n========== ALL EDGE TEST ==========")
print("Authoritative edges:", len(edges))
print("Failed direct routes:", len(failed_edges))

# --------------------------------------------------
# 6. Final checks
# --------------------------------------------------

checks = {
    "node_count_matches_adapter":
        len(nodes) == len(adapter.source_to_lanelet),
    "edge_count_matches_authoritative_graph":
        len(edges) == sum(
            len(targets)
            for targets in adapter.allowed_adjacency.values()
        ),
    "valid_route_found": route is not None,
    "route_uses_only_authoritative_edges": len(invalid_route_edges) == 0,
    "excluded_edges_not_accepted": len(excluded_allowed) == 0,
    "all_authoritative_edges_routable": len(failed_edges) == 0,
}

print("\n========== FINAL CHECKS ==========")

for name, passed in checks.items():
    print(f"[{'PASS' if passed else 'FAIL'}] {name}")

print(
    "\nFINAL STATUS:",
    "BFS_ROUTING_PASSED"
    if all(checks.values())
    else "REVIEW_REQUIRED"
)

if not all(checks.values()):
    raise SystemExit(1)
