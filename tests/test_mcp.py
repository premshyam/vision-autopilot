import asyncio
import json
import os
import signal
import sys
import time
from pathlib import Path

import pytest
from mcp import Client, StdioServerParameters
from test_radio import FakeNomad

from fpv_autopilot import catalog, devices, jobs, mcp_server
from fpv_autopilot.mcp_server import server

ROOT = Path(__file__).resolve().parents[1]
ALL = frozenset(k.key for k in devices.KINDS)


def value(result):
    assert not result.is_error, result.content
    s = result.structured_content
    return s["result"] if s and set(s) == {"result"} else s


def error(result):
    assert result.is_error, result
    return result.content[0].text


@pytest.fixture
def talk(monkeypatch):
    """Run an async conversation with the server in this process, with every device present unless told otherwise."""
    monkeypatch.setattr(devices, "nomad_port", lambda: "/dev/fake")
    monkeypatch.setattr(devices, "connected", lambda: ALL)
    monkeypatch.setattr(catalog, "BRIDGE", ROOT)
    monkeypatch.setattr(mcp_server, "jobs", jobs.Jobs())

    def go(conversation):
        async def main():
            async with Client(server) as client:
                return await conversation(client)
        return asyncio.run(main())
    yield go
    if mcp_server.jobs.job:
        mcp_server.jobs.job.stop()


@pytest.fixture
def started(monkeypatch):
    calls = []
    monkeypatch.setattr(catalog, "command", lambda args: calls.append(args) or [sys.executable, "-c", "print('hi')"])
    return calls


def test_status_covers_everything(talk):
    async def chat(c):
        return value(await c.call_tool("get_status", {}))
    status = talk(chat)
    assert [t["key"] for t in status["tools"]] == list(catalog.BY_KEY) and len(status["devices"]) == len(devices.KINDS)
    assert "only a person" in next(t for t in status["tools"] if t["key"] == "arm")["start_with"]


def test_no_call_can_arm_or_change_settings(talk, started):
    async def chat(c):
        tools = (await c.list_tools()).tools
        assert not [t.name for t in tools if "arm" in t.name or "set_" in t.name]
        for name, args in (("start_tool", {"key": "arm"}),
                           ("start_radio_tool", {"key": "arm", "user_says_nobody_is_flying": True}),
                           ("start_radio_tool", {"key": "link --allow-arm", "user_says_nobody_is_flying": True}),
                           ("start_flight_check", {"recording": "../tools/bench.py"})):
            error(await c.call_tool(name, args))
        assert not started
        for key, tool in catalog.BY_KEY.items():
            for name, args in (("start_tool", {"key": key}),
                               ("start_radio_tool", {"key": key, "user_says_nobody_is_flying": True})):
                await c.call_tool(name, args)
                mcp_server.jobs.job and mcp_server.jobs.job.wait(10)
    talk(chat)
    assert started and not [a for a in started if "--allow-arm" in a or "--set" in a]


def test_radio_tools_are_separate_marked_and_need_the_users_word(talk, started):
    async def chat(c):
        marks = {t.name: t.annotations for t in (await c.list_tools()).tools}
        assert marks["start_radio_tool"].destructive_hint and marks["get_status"].read_only_hint
        assert "start_radio_tool" in error(await c.call_tool("start_tool", {"key": "link"}))
        assert "Ask the user" in error(await c.call_tool("start_radio_tool", {"key": "link", "user_says_nobody_is_flying": False}))
        error(await c.call_tool("start_radio_tool", {"key": "link"}))
        assert not started
        value(await c.call_tool("start_radio_tool", {"key": "link", "user_says_nobody_is_flying": True}))
    talk(chat)
    assert started == [["bench.py", "/dev/fake"]]


def test_missing_device_is_explained(talk, started, monkeypatch):
    monkeypatch.setattr(devices, "connected", lambda: frozenset())

    async def chat(c):
        return error(await c.call_tool("start_tool", {"key": "sticks"}))
    assert "Pocket not found" in talk(chat) and not started


def test_one_at_a_time_with_output_and_stop(talk, monkeypatch):
    code = "import time\nprint('one\\rtwo', flush=True)\ntime.sleep(60)"
    monkeypatch.setattr(catalog, "command", lambda args: [sys.executable, "-c", code])

    async def chat(c):
        assert "Nothing" in error(await c.call_tool("get_output", {}))
        value(await c.call_tool("start_tool", {"key": "sim"}))
        assert "still running" in error(await c.call_tool("start_tool", {"key": "report"}))
        out = value(await c.call_tool("get_output", {"wait_s": 1}))
        assert out["running"] and out["output"].strip() == "two"
        assert not value(await c.call_tool("stop_tool", {}))["running"]
        value(await c.call_tool("start_tool", {"key": "sim"}))
    talk(chat)


def test_a_job_stops_at_its_limit(monkeypatch):
    monkeypatch.setattr(catalog, "command", lambda args: [sys.executable, "-c", "import time; time.sleep(60)"])
    job = jobs.Job("x", [], 0.5)
    job.wait(10)
    assert not job.running


def test_a_real_radio_tool_sends_only_disarmed_channels(talk, monkeypatch, tmp_path):
    nomad = FakeNomad()
    try:
        monkeypatch.setattr(devices, "nomad_port", lambda: nomad.path)
        real = catalog.command
        monkeypatch.setattr(catalog, "command", lambda args: real([*args, "--log-dir", str(tmp_path)]))

        async def chat(c):
            value(await c.call_tool("start_radio_tool", {"key": "link", "user_says_nobody_is_flying": True}))
            out = value(await c.call_tool("get_output", {"wait_s": 3}))
            assert out["running"] and "disarmed" in out["output"]
            os.write(mcp_server.jobs.job.master, b"a")
            time.sleep(0.5)
            return value(await c.call_tool("stop_tool", {}))
        out = talk(chat)
        assert out["exit_code"] == 0 and nomad.frames and not any(nomad.armed())
    finally:
        nomad.close()


@pytest.mark.parametrize("how", ["disconnect", "kill"])
def test_radio_goes_quiet_when_the_agent_or_server_goes(tmp_path, how):
    nomad = FakeNomad()
    code = (f"import os; from fpv_autopilot import catalog, devices, mcp_server\n"
            f"open({str(tmp_path / 'pid')!r}, 'w').write(str(os.getpid()))\n"
            f"devices.nomad_port = lambda: {nomad.path!r}; devices.connected = lambda: frozenset(['nomad'])\n"
            f"real = catalog.command; catalog.command = lambda a: real([*a, '--log-dir', {str(tmp_path / 'log')!r}])\n"
            f"mcp_server.main()")
    params = StdioServerParameters(command=sys.executable, args=["-c", code], cwd=str(ROOT))

    async def main():
        async with Client(params) as c:
            value(await c.call_tool("start_radio_tool", {"key": "link", "user_says_nobody_is_flying": True}))
            value(await c.call_tool("get_output", {"wait_s": 3}))
            assert nomad.frames
            if how == "kill":
                os.kill(int((tmp_path / "pid").read_text()), signal.SIGKILL)
    try:
        try:
            asyncio.run(main())
        except Exception:
            assert how == "kill"
        time.sleep(4)
        count = len(nomad.frames)
        time.sleep(1)
        assert len(nomad.frames) == count and not any(nomad.armed())
    finally:
        nomad.close()


def test_the_launcher_serves_mcp():
    async def main():
        async with Client(StdioServerParameters(command=str(ROOT / "autopilot"), args=["mcp"], cwd="/")) as c:
            assert "cannot arm" in c.instructions
            return value(await c.call_tool("get_status", {}))
    assert json.dumps(asyncio.run(main()))
