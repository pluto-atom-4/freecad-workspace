## Practice migrate a controller program from c to Python

Moose path-following controller ported from C to Python for Webots.

- Controller: `controllers/moose_path_following/moose_path_following.py`
- World: `worlds/moose_demo.wbt` (uses controller `moose_path_following`)
- Autopilot follows 13 GPS waypoints; keys: arrows drive, `A` toggles autopilot, `P` prints position.
- Not yet run in Webots; the port was checked against the original C by reading.

---
