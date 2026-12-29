## Practice migrate a controller program from c to Python

Moose path-following controller ported from C to Python for Webots.

- Controller: `controllers/moose_path_following/moose_path_following.py`
- World: `worlds/moose_demo.wbt` (uses controller `moose_path_following`)
- Autopilot follows 13 GPS waypoints; keys: arrows drive, `A` toggles autopilot, `P` prints position.
- Not yet run in Webots; the port was checked against the original C by reading.

---

## Run the moose world with the MCP bridge

Run these from a Claude Code session with the Webots MCP server connected. The bridge command is an MCP tool, not a shell command.

1. Ask Claude to call `install_bridge_into_world` on `practices/moose-path-following-python/worlds/moose_demo.wbt` (absolute path). It backs up the world to `moose_demo.wbt.bak`, adds the `mcp_bridge` robot, and copies the `mcp_bridge` and `mcp_robot` controllers into `controllers/`.
2. In Webots, reload `moose_demo.wbt`. Keep the window open.
3. Ask Claude to check `get_simulation_state`. It should name the moose world, not report a connection error on 127.0.0.1:10022.
4. In the Webots console, look for `You can drive this robot:`. Its absence means the moose controller did not start.

The world and the copied controllers are untracked in git, so these local changes are not part of the PR.

## Check the bridge copies

`controllers/mcp_bridge/` and `controllers/mcp_robot/` are copies of the MCP server's bridge. To check they still match the installed server (default `~/.local/opt/webotMCP/controllers`):

    python3 practices/moose-path-following-python/tools/check_bridge_sync.py

It exits 1 on any difference. If it fails, re-run `install_bridge_into_world` and commit the updated files.
