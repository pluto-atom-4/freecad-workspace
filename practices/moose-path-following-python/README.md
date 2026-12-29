## Practice migrate a controller program from c to Python

Moose path-following controller ported from C to Python for Webots.

- Controller: `controllers/moose_path_following/moose_path_following.py`
- World: `worlds/moose_demo.wbt` (uses controller `moose_path_following`)
- Autopilot follows 13 GPS waypoints; keys: arrows drive, `A` toggles autopilot, `P` prints position.
- Not yet run in Webots; the port was checked against the original C by reading.

---

## Run the moose world with the MCP bridge

1. Install the bridge into the world (creates `moose_demo.wbt.bak` first):
   `install_bridge_into_world(world_path="<absolute path>/practices/moose-path-following-python/worlds/moose_demo.wbt")`
2. Reload `moose_demo.wbt` in Webots.
3. Check the bridge: `get_simulation_state` should return the world name, not a connection error (127.0.0.1:10022).

The world file is untracked in git, so this edit stays local and is not part of the PR.
