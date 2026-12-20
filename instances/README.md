# Shared 2D map contract

JSON keys:
- `name`: benchmark identifier
- `bounds`: `[xmin, ymin, xmax, ymax]`
- `start`, `goal`: 2D coordinates
- `obstacles`: list of polygons, each polygon a list of `[x,y]` vertices

Assumptions: point robot, axis-aligned rectangular workspace, polygonal obstacles. Obstacle interiors are forbidden; touching their boundaries is permitted.

These are **team starter maps**, not original experiment files supplied by the FPP authors.
