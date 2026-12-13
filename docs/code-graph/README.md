# Code graph (graphify)

A [graphify](https://github.com/safishamsi/graphify) knowledge graph of the robot code (`TeamCode` + docs), built by AST extraction (no LLM, no API key).
756 nodes, 1992 edges, 25 communities. Built 2026-12-12 from commit `ca4cecd` on `pedro-pathing`.

## Files
- `graph.json`: the graph itself (what graphify queries).
- `graph.html`: interactive view; open it in a browser.
- `GRAPH_REPORT.md`: god nodes, communities, surprising connections, suggested questions.

## Use it with graphify
From the repo root:

```sh
mkdir -p graphify-out && cp docs/code-graph/graph.json graphify-out/
graphify query "how does TrackingShooter decide when to open the gate?"
graphify callers TrackingShooter.act
graphify path "MatchTeleOp" "CellShot"
```

Or in Claude Code: `/graphify query "..."`.

## Rebuild it after code changes
```sh
/graphify .          # in Claude Code, from the repo root
# or: graphify update
```
Then copy `graphify-out/graph.json`, `graph.html` and `GRAPH_REPORT.md` back into `docs/code-graph/`.
(`graphify-out/` itself is not committed; its `.graphify_python` / `.graphify_root` hold local paths.)

Health note: 262 dangling edges and 68 collapsed edges, expected from references to the FTC SDK and Pedro Pathing, which are not in the scan.
