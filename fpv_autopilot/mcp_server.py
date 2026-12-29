"""The autopilot's tools for AI agents, over MCP on stdin and stdout.

Agents can look at everything and run every tool except those that can spin the motors. Those are refused here, because a
person has to be next to the quad, so they can only be started by hand. Changing the Nomad's settings is left out too.
"""
from typing import Annotated, Any

from mcp.server.mcpserver import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from mcp.types import ToolAnnotations
from pydantic import Field

from . import bench_log, catalog, devices
from .jobs import Jobs

INSTRUCTIONS = """\
Ground-side autopilot for one real quadcopter. Start with get_status.
Tools run one at a time in the background: start one, then call get_output until running is false.
You cannot arm the quad or spin its motors; ask the user to run ./autopilot arm themselves, next to the quad with its
props off. Before start_radio_tool, ask the user whether anyone is flying: it transmits on the quad's own link."""
LIMIT_S = {"link": 60.0}
DEFAULT_LIMIT_S = 300.0

LOOK = ToolAnnotations(read_only_hint=True, open_world_hint=False)
RUN = ToolAnnotations(read_only_hint=False, destructive_hint=False, open_world_hint=False)
TRANSMIT = ToolAnnotations(read_only_hint=False, destructive_hint=True, open_world_hint=True)

server = MCPServer("vision-autopilot", instructions=INSTRUCTIONS)
jobs = Jobs()


def _tool(key: str) -> catalog.Tool:
    if key not in catalog.BY_KEY:
        raise ToolError(f"No tool {key!r}. There are: {', '.join(catalog.BY_KEY)}")
    return catalog.BY_KEY[key]


def _start(name: str, args: list[str], limit_s: float) -> dict[str, Any]:
    try:
        jobs.start(name, args, limit_s)
    except RuntimeError as e:
        raise ToolError(str(e)) from None
    return {"started": name, "stops_after_s": limit_s, "next": "call get_output"}


def _start_tool(tool: catalog.Tool) -> dict[str, Any]:
    if problems := catalog.problems(tool, devices.connected()):
        raise ToolError("\n".join(problems))
    return _start(tool.key, tool.args(), LIMIT_S.get(tool.key, DEFAULT_LIMIT_S))


@server.tool(annotations=LOOK)
def get_status() -> dict[str, Any]:
    """Which devices are plugged in, every tool with what it needs and whether it can start, and what is running."""
    plugged = devices.connected()
    return {
        "devices": [{"name": k.name, "connected": k.key in plugged, "about": k.about,
                     **({} if k.key in plugged else {"to_connect": k.missing})} for k in devices.KINDS],
        "tools": [{"key": t.key, "name": t.name, "about": t.about, "steps": list(t.steps), "radio": t.radio,
                   "start_with": {catalog.NOTHING: "start_tool", catalog.TRANSMITS: "start_radio_tool"}.get(
                       t.radio, "only a person can start this: ./autopilot arm"),
                   "missing": catalog.problems(t, plugged)} for t in catalog.TOOLS],
        "running": jobs.job.name if jobs.job and jobs.job.running else None,
    }


@server.tool(annotations=RUN)
def start_tool(key: Annotated[str, Field(description="A tool key from get_status whose radio is off")]) -> dict[str, Any]:
    """Start a tool that transmits nothing, such as the hover simulator or the live video check."""
    tool = _tool(key)
    if tool.radio == catalog.TRANSMITS:
        raise ToolError(f"{key} transmits. Ask the user if anyone is flying, then use start_radio_tool.")
    if tool.radio != catalog.NOTHING:
        raise ToolError(f"{key} spins the motors, so only a person can start it: ./autopilot {key}")
    return _start_tool(tool)


@server.tool(annotations=TRANSMIT)
def start_radio_tool(
    key: Annotated[str, Field(description="A tool key from get_status whose radio is sends")],
    user_says_nobody_is_flying: Annotated[bool, Field(description="True only if the user has just told you so")],
) -> dict[str, Any]:
    """Start a tool that transmits disarmed channels on the quad's own radio link. It cannot arm, but if someone is flying
    on the Pocket it can make the quad fall. Ask the user first, every time."""
    tool = _tool(key)
    if tool.radio == catalog.NOTHING:
        raise ToolError(f"{key} doesn't transmit. Use start_tool.")
    if tool.radio != catalog.TRANSMITS:
        raise ToolError(f"{key} spins the motors, so only a person can start it: ./autopilot {key}")
    if not user_says_nobody_is_flying:
        raise ToolError("Ask the user whether anyone is flying first.")
    return _start_tool(tool)


@server.tool(annotations=LOOK)
def get_output(wait_s: Annotated[float, Field(ge=0, le=30, description="Wait this long for it to finish")] = 10) -> dict[str, Any]:
    """Output of the tool that is running, or of the last one that ran."""
    job = jobs.job
    if not job:
        raise ToolError("Nothing has been started yet.")
    job.wait(wait_s)
    return {"tool": job.name, "running": job.running, "exit_code": job.process.returncode, "output": job.output()}


@server.tool(annotations=RUN)
def stop_tool() -> dict[str, Any]:
    """Stop the running tool. Safe at any time; a radio tool sends disarm before it ends."""
    if not jobs.job:
        raise ToolError("Nothing has been started yet.")
    jobs.job.stop()
    return get_output(0)


@server.tool(annotations=LOOK)
def list_flights() -> list[dict[str, Any]]:
    """Flight recordings, newest first, with the decoded blackbox logs of the same day."""
    return [{"recording": f.video.name, "date": f.date, "logs": [p.name for p in f.logs]} for f in catalog.flights()]


@server.tool(annotations=RUN)
def start_flight_check(recording: Annotated[str, Field(description="A recording name from list_flights")]) -> dict[str, Any]:
    """Compare a recording's image motion with the gyro, and find which log belongs to it. Can take a few minutes."""
    flight = next((f for f in catalog.flights() if f.video.name == recording), None)
    if not flight:
        raise ToolError(f"No recording {recording!r}. Use list_flights.")
    if not flight.logs:
        raise ToolError(f"There are no decoded logs from {flight.date} to compare with.")
    return _start(recording, flight.args(), 900.0)


@server.tool(annotations=LOOK)
def list_bench_runs() -> list[dict[str, Any]]:
    """Logged radio bench runs, newest first."""
    runs = bench_log.load_runs()
    return [{"started": bench_log.started(r), "seconds": round(r[-1]["t"] - r[0]["t"], 1), "result": bench_log.outcome(r)}
            for r in reversed(runs)]


@server.tool(annotations=LOOK)
def get_bench_run(started: Annotated[str, Field(description="The started value from list_bench_runs")]) -> str:
    """One bench run in detail: key presses, arming, faults and telemetry gaps."""
    for run in reversed(bench_log.load_runs()):
        if bench_log.started(run) == started:
            return "\n".join(bench_log.describe(run))
    raise ToolError(f"No bench run started at {started!r}. Use list_bench_runs.")


def main() -> None:
    try:
        server.run("stdio")
    finally:
        if jobs.job:
            jobs.job.stop()
