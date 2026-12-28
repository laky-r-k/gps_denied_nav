# Media inventory

These paths are reserved for the four real recordings the project author plans to provide. No demonstration recordings are in the repository yet. Add the actual GIFs after capture; do not use synthetic screenshots or results as project evidence.

## Videos and animated recordings

| File | Capture | Documentation location / purpose |
|---|---|---|
| `demos/takeoff.gif` | Aircraft takeoff in Gazebo with enough view to identify the aircraft and scene | README Demonstration; takeoff sequence |
| `demos/landing.gif` | Aircraft landing in Gazebo, including touchdown if visible | README Demonstration; landing sequence |
| `demos/waypoint_navigation.gif` | Aircraft following the loaded QGroundControl waypoint mission; show the map/waypoints and simulated aircraft when practical | README Demonstration; waypoint workflow (does not claim estimator validation) |
| `demos/optical_flow.gif` | Downward camera with `/vo/tracks` overlay showing detected/tracked features and inlier motion | README Demonstration; optical-flow visualization |

## Recording checklist

- Include enough context to identify the world, aircraft, mode and source of displayed data.
- Keep UI overlays and labels readable; avoid cropping away axis units or coordinate-frame context.
- Keep the four requested clips focused on the simulation behavior and optical-flow display.
- Record interruptions or unsuccessful behavior honestly when they occur.
- Experimental result media can be added after the corresponding estimator is validated and raw data is documented in `docs/experiments.md`.
