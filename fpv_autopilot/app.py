"""The terminal app: lists of tools, devices, flights and bench runs, moved through like k9s.

It never transmits. A tool runs as its own process with the terminal to itself, so its prompts, keys and safety checks
are exactly those it has when started by hand.
"""
import argparse
import signal
import sys
import time

from rich.text import Text
from textual import work
from textual.app import App, ComposeResult, SuspendNotSupported
from textual.binding import Binding
from textual.containers import Horizontal, VerticalScroll
from textual.screen import ModalScreen
from textual.widgets import DataTable, Footer, Input, Static

from . import bench_log, catalog, devices
from .drawing import beside, stick_box
from .pocket import Pocket

VIEWS = {"tools": "Tools", "devices": "Devices", "flights": "Flights", "runs": "Bench runs"}
COLUMNS = {
    "tools": ("TOOL", "READY", "RADIO", "GROUP"),
    "devices": ("DEVICE", "CONNECTED"),
    "flights": ("DATE", "RECORDING", "LOGS THAT DAY"),
    "runs": ("STARTED", "LENGTH", "RESULT"),
}
ENTER = {"tools": "run this tool", "devices": "show the tools that use it", "flights": "compare the video with that day's logs",
         "runs": "scroll the details"}
HELP = f"""\
Moving around
  1 2 3 4        switch view: {', '.join(VIEWS.values())}
  up, down       choose a row (j and k work too)
  Enter          open the chosen row
  Esc            go back, or clear a filter
  the mouse      works as well

Finding things
  /              filter the list: type part of a name
  :              go to a view or tool by name, for example  :devices  or  :sim

Other
  ?              this help
  q              quit

The panel on the right explains the chosen row and what it still needs.
RADIO says what a tool transmits: off is nothing, sends is disarmed signals,
and MOTORS means it can spin them. Those tools warn you and ask before they start.

Press Esc to close this help."""


class Help(ModalScreen):
    BINDINGS = [("escape,question_mark,q,enter", "dismiss", "Close")]

    def compose(self) -> ComposeResult:
        yield Static(HELP, id="help", markup=False)


class Confirm(ModalScreen[bool]):
    """The warning before anything that can spin the motors."""
    BINDINGS = [("enter,y", "dismiss(True)", "Start"), ("escape,n,q", "dismiss(False)", "Cancel")]

    def __init__(self, tool: catalog.Tool, notes: list[str]):
        super().__init__()
        self.tool, self.notes = tool, notes

    def compose(self) -> ComposeResult:
        text = Text(f"{self.tool.name}: MOTORS WILL SPIN\n", "bold red")
        text.append("Enter to start, Esc to cancel\n\n", "bold")
        text.append("".join(f"  {i}. {s}\n" for i, s in enumerate(self.tool.steps, 1)), "not bold default")
        text.append("".join(f"\n{n}\n" for n in self.notes), "yellow")
        yield Static(text, id="confirm")


class LiveSticks(ModalScreen):
    """The Pocket's sticks and switches as they move. It only reads the Pocket, and lets go of it when closed."""
    BINDINGS = [Binding("escape,q", "dismiss", "Back", key_display="Esc")]
    NAMES = ("roll", "pitch", "throttle", "yaw", "ch 5", "ANGLE (6)", "ch 7", "ch 8")
    ARM = 10
    POLL_S, RETRY_S = 0.05, 1.0

    def __init__(self):
        super().__init__()
        self.pocket: Pocket | None = None
        self.retry_at = 0.0
        self.low, self.high = [9999.0] * 8, [0.0] * 8

    def compose(self) -> ComposeResult:
        yield Static(id="sticks")
        yield Footer()

    def on_mount(self) -> None:
        self.poll()
        self.set_interval(self.POLL_S, self.poll)

    def on_unmount(self) -> None:
        self.let_go()

    def let_go(self) -> None:
        if self.pocket:
            self.pocket.close()
            self.pocket = None

    def poll(self) -> None:
        now = time.monotonic()
        if not self.pocket and now >= self.retry_at:
            self.retry_at = now + self.RETRY_S
            try:
                self.pocket = Pocket()
            except OSError:
                pass
        if self.pocket:
            self.pocket.poll()
            if not self.pocket.alive:
                self.let_go()
        self.query_one("#sticks", Static).update(self.picture())

    def picture(self) -> Text:
        text = Text("Pocket sticks", "bold").append("   only reads, sends nothing to the quad\n\n", "not bold dim")
        if not self.pocket:
            return text.append("No Pocket in joystick mode. Plug it in by USB and choose USB Joystick (HID) on its screen.", "not bold yellow")
        if not (sticks := self.pocket.latest):
            return text.append("Connected. Waiting for the first stick reading: move a stick."
                               if not self.pocket.unreadable else
                               "The readings can't be understood. Set the model's USB joystick mode to Classic.", "not bold yellow")
        ch = sticks.channels
        self.low, self.high = [min(p) for p in zip(self.low, ch)], [max(p) for p in zip(self.high, ch)]
        out = Text().append_text(text)
        for line in beside(stick_box("throttle / yaw", ch[3], ch[2]), stick_box("pitch / roll", ch[0], ch[1])):
            out.append_text(line).append("\n")
        for i, name in enumerate(self.NAMES):
            out.append(f"{name:<10}", "dim").append(f"{ch[i]:>5.0f}", "bold cyan").append(f"  {self.low[i]:.0f}-{self.high[i]:.0f}".ljust(17), "dim")
            out.append("\n" if i % 2 else "")
        armed, angle = sticks.switch(self.ARM), ch[5] > 1700
        others = [str(i + 9) for i, on in enumerate(sticks.switches) if on and i + 9 != self.ARM]
        out.append("\n").append(" ARM ON " if armed else " arm off ", "bold white on red" if armed else "dim")
        out.append("  ").append(" ANGLE ON " if angle else " angle off ", "bold black on green" if angle else "dim")
        out.append(f"   other switches on: {', '.join(others) or 'none'}")
        return out.append("   over Bluetooth: bench only" if self.pocket.wireless else "", "yellow")


class Autopilot(App):
    TITLE = "autopilot"
    ENABLE_COMMAND_PALETTE = False
    CSS = """
    #title, #views, #status { height: 1; padding: 0 1; }
    #title { background: $primary-darken-2; }
    #body { height: 1fr; }
    DataTable { width: 3fr; height: 1fr; border: round $primary; }
    #side { width: 2fr; min-width: 34; border: round $primary; padding: 0 1; }
    #side:focus { border: round $accent; }
    #prompt { display: none; height: 3; }
    #prompt.open { display: block; }
    #sticks { height: 1fr; padding: 0 1; background: $surface; }
    Help, Confirm { align: center middle; }
    #confirm { width: 80; max-width: 100%; height: auto; max-height: 100%; border: round $error; padding: 1 2; background: $surface; }
    #help { width: 80; max-width: 100%; height: auto; max-height: 100%; border: round $accent; padding: 1 2; background: $surface; }
    """
    BINDINGS = [
        Binding("1", "view('tools')", "Tools", show=False),
        Binding("2", "view('devices')", "Devices", show=False),
        Binding("3", "view('flights')", "Flights", show=False),
        Binding("4", "view('runs')", "Bench runs", show=False),
        Binding("j", "move(1)", show=False),
        Binding("k", "move(-1)", show=False),
        Binding("slash", "prompt('/')", "Filter", key_display="/"),
        Binding("colon", "prompt(':')", "Go to", key_display=":"),
        Binding("escape", "back", "Back", key_display="Esc"),
        Binding("question_mark", "help", "Help", key_display="?"),
        Binding("q", "quit", "Quit"),
    ]

    def __init__(self):
        super().__init__()
        self.view, self.filter, self.mode = "tools", "", "/"
        self.plugged: frozenset[str] = frozenset()
        self.rows: dict[str, object] = {}
        self.launching = False

    def compose(self) -> ComposeResult:
        yield Static(id="title")
        yield Static(id="views")
        with Horizontal(id="body"):
            yield DataTable(cursor_type="row", zebra_stripes=True)
            with VerticalScroll(id="side"):
                yield Static(id="detail")
        yield Static(id="status")
        yield Input(id="prompt")
        yield Footer()

    def on_mount(self) -> None:
        self.table = self.query_one(DataTable)
        self.action_view("tools")
        self.scan()
        self.set_interval(2, self.scan)

    @work(thread=True, exclusive=True)
    def scan(self) -> None:
        try:
            plugged = devices.connected()
        except Exception:
            return
        self.call_from_thread(self.found, plugged)

    def found(self, plugged: frozenset[str]) -> None:
        if plugged != self.plugged:
            self.plugged = plugged
            self.show()

    # views

    def items(self) -> dict[str, tuple[object, tuple]]:
        if self.view == "tools":
            colour = {catalog.ARMS: "bold red", catalog.TRANSMITS: "yellow"}
            return {t.key: (t, (Text(t.name, "bold"), self.ready(t), Text(t.radio, colour.get(t.radio, "dim")), t.group))
                    for t in catalog.TOOLS}
        if self.view == "devices":
            return {k.key: (k, (Text(k.name, "bold"), Text("yes", "green") if k.key in self.plugged else Text("no", "dim")))
                    for k in devices.KINDS}
        if self.view == "flights":
            return {str(f.video): (f, (f.date, Text(f.video.name, "bold"), str(len(f.logs)) if f.logs else Text("none", "yellow")))
                    for f in catalog.flights()}
        return {str(i): (r, (bench_log.started(r), f"{r[-1]['t'] - r[0]['t']:.0f} s", bench_log.outcome(r)))
                for i, r in reversed(list(enumerate(bench_log.load_runs())))}

    def ready(self, tool: catalog.Tool) -> Text:
        if not catalog.problems(tool, self.plugged):
            return Text("ready", "green")
        missing = [k.name for k in devices.KINDS if k.key in tool.needs and k.key not in self.plugged]
        return Text(f"needs {missing[0] if missing else 'setup'}" + (f" +{len(missing) - 1}" if len(missing) > 1 else ""), "yellow")

    def matches(self, item: object, cells: tuple) -> bool:
        text = " ".join(str(c) for c in cells)
        if isinstance(item, catalog.Tool):
            text += " " + item.key + " " + " ".join(k.name for k in devices.KINDS if k.key in item.needs)
        return self.filter.lower() in text.lower()

    def show(self) -> None:
        chosen = self.chosen_key()
        self.table.clear(columns=True)
        self.table.add_columns(*COLUMNS[self.view])
        items = self.items()
        shown = {k: v for k, v in items.items() if self.matches(*v)}
        self.rows = {k: item for k, (item, _) in shown.items()}
        for key, (_, cells) in shown.items():
            self.table.add_row(*cells, key=key)
        if chosen in self.rows:
            self.table.move_cursor(row=list(self.rows).index(chosen))
        self.table.border_title = f"{VIEWS[self.view]} ({len(shown)})" + (f"  filter: {self.filter}" if self.filter else "")
        title = Text("autopilot  ", "bold")
        for k in devices.KINDS:
            on = k.key in self.plugged
            title.append(f"  {'●' if on else '○'} {k.name}", "green" if on else "dim")
        self.query_one("#title", Static).update(title)
        views = Text()
        for i, (key, name) in enumerate(VIEWS.items(), 1):
            views.append(f" {i} {name} ", "reverse bold" if key == self.view else "")
            views.append("  ")
        self.query_one("#views", Static).update(views)
        self.explain()

    def chosen_key(self) -> str | None:
        keys = list(self.rows)
        return keys[self.table.cursor_row] if 0 <= self.table.cursor_row < len(keys) else None

    def chosen(self) -> object | None:
        return self.rows.get(self.chosen_key())

    def explain(self) -> None:
        """Fill the side panel for the chosen row, and the line that says what Enter does."""
        item, text = self.chosen(), Text()
        side, status = self.query_one("#side"), self.query_one("#status", Static)
        side.border_title = "About this"
        hint = f"Up/Down to choose, Enter to {ENTER[self.view]}, ? for help"
        if item is None:
            if self.filter:
                text.append(f"Nothing matches \"{self.filter}\".\n\nPress Esc to clear the filter.")
            elif self.view == "flights":
                text.append(f"No recordings found in\n{catalog.VIDEOS}\n\nSet AUTOPILOT_VIDEOS and AUTOPILOT_LOGS to look elsewhere.")
            else:
                text.append("Nothing here yet. Run a tool from the Bench group and its log will appear here.")
            hint = "Esc to go back, ? for help"
        elif isinstance(item, catalog.Tool):
            text.append(item.name + "\n", "bold")
            text.append(item.about + "\n", "bold red" if item.radio == catalog.ARMS else "")
            problems = catalog.problems(item, self.plugged)
            if problems:
                hint = "Not ready yet: the panel on the right says what to do. ? for help"
                text.append("\nBefore you can run it\n", "bold yellow")
                text.append("".join(f"  - {p}\n" for p in problems))
            for w in catalog.warnings(item, self.plugged):
                text.append(f"\n{w}\n", "yellow")
            text.append("\nSteps\n", "bold")
            text.append("".join(f"  {i}. {s}\n" for i, s in enumerate(item.steps, 1)))
            text.append(f"\nShortcut: ./autopilot {item.key}", "dim")
        elif isinstance(item, devices.Kind):
            on = item.key in self.plugged
            text.append(item.name + "\n", "bold").append(item.about + "\n\n")
            text.append("Connected." if on else f"Not connected. {item.missing}", "green" if on else "yellow")
        elif isinstance(item, catalog.Flight):
            text.append(item.video.name + "\n\n", "bold")
            if item.logs:
                text.append("Checks the video's motion against the gyro, and finds which of that day's logs belongs to it. "
                            "The first time can take a minute or two.\n\nLogs from that day\n")
                text.append("".join(f"  {p.name}\n" for p in item.logs))
            else:
                text.append(f"No decoded blackbox logs for {item.date} in\n{catalog.LOGS}", "yellow")
        else:
            text.append("\n".join(bench_log.describe(item)))
        self.query_one("#detail", Static).update(text)
        side.scroll_home(animate=False)
        status.update(Text(hint, "dim"))

    # keys

    def action_view(self, view: str, filter: str = "") -> None:
        self.view, self.filter, self.rows = view, filter, {}
        self.close_prompt()
        self.show()

    def action_move(self, by: int) -> None:
        self.table.move_cursor(row=self.table.cursor_row + by)

    def action_help(self) -> None:
        self.push_screen(Help())

    def action_back(self) -> None:
        if self.query_one("#prompt").has_class("open"):
            self.close_prompt()
            if self.mode == "/":
                self.filter = ""
                self.show()
        elif self.focused is not self.table:
            self.table.focus()
        elif self.filter:
            self.filter = ""
            self.show()
        elif self.view != "tools":
            self.action_view("tools")

    def action_prompt(self, mode: str) -> None:
        self.mode = mode
        prompt = self.query_one("#prompt", Input)
        prompt.placeholder = ("Type part of a name, then Enter. Esc clears it." if mode == "/" else
                              "Type a name, then Enter: " + ", ".join([*VIEWS, *catalog.BY_KEY]))
        prompt.value = ""
        prompt.border_title = "Filter" if mode == "/" else "Go to"
        prompt.add_class("open")
        prompt.focus()

    def close_prompt(self) -> None:
        self.query_one("#prompt").remove_class("open")
        self.table.focus()

    def on_input_changed(self, event: Input.Changed) -> None:
        if self.mode == "/" and event.input.has_class("open"):
            self.filter = event.value
            self.show()

    def on_input_submitted(self, event: Input.Submitted) -> None:
        self.close_prompt()
        if self.mode == "/":
            return
        name = event.value.strip().lower()
        if not name:
            return
        views = [v for v in VIEWS if v.startswith(name)]
        tools = [k for k in catalog.BY_KEY if k.startswith(name)]
        if name in catalog.BY_KEY or (len(tools) == 1 and not views):
            self.action_view("tools")
            self.table.move_cursor(row=list(self.rows).index(name if name in catalog.BY_KEY else tools[0]))
        elif len(views) == 1:
            self.action_view(views[0])
        else:
            self.notify(f"No single match for \"{name}\". Try: " + ", ".join([*VIEWS, *catalog.BY_KEY]), severity="warning")

    def on_data_table_row_highlighted(self) -> None:
        self.explain()

    def on_data_table_row_selected(self) -> None:
        item = self.chosen()
        if isinstance(item, catalog.Tool):
            if problems := catalog.problems(item, self.plugged):
                self.notify("\n".join(problems), title=f"{item.name} can't start yet", severity="warning")
            elif item.key == "sticks":
                self.push_screen(LiveSticks())
            elif item.radio == catalog.ARMS:
                self.push_screen(Confirm(item, catalog.warnings(item, self.plugged)),
                                 lambda yes: self.launch(item.name, [*item.args(), "--confirmed"]) if yes else None)
            else:
                self.launch(item.name, item.args())
        elif isinstance(item, devices.Kind):
            self.action_view("tools", item.name)
        elif isinstance(item, catalog.Flight):
            if item.logs:
                self.launch(item.video.name, item.args())
            else:
                self.notify("There are no decoded logs from that day to compare with.", severity="warning")
        elif item:
            self.query_one("#side").focus()

    def launch(self, name: str, args: list[str]) -> None:
        """Hand the terminal to a tool, then take it back."""
        if self.launching:
            return
        self.launching = True
        try:
            with self.suspend():
                hand_over(name, args)
        except SuspendNotSupported:
            self.notify("This terminal can't hand over to a tool. Use the shortcut shown on the right.", severity="error")
        finally:
            self.launching = False
        self.show()


def hand_over(name: str, args: list[str]) -> None:
    # Ctrl-C is for the tool. A handler, unlike SIG_IGN, is not passed on to it.
    before = signal.signal(signal.SIGINT, lambda *_: None)
    try:
        print(f"\n--- {name} ---\n", flush=True)
        code = catalog.run(args)
        time.sleep(0.2)
        try:
            input(f"\n--- {'finished' if code == 0 else f'stopped (code {code})'}. Press Enter to go back ---")
        except EOFError:
            pass
    finally:
        signal.signal(signal.SIGINT, before)


def main() -> None:
    names = "\n".join(f"  {t.key:<9} {t.name}{'  (SPINS MOTORS)' if t.radio == catalog.ARMS else ''}" for t in catalog.TOOLS)
    ap = argparse.ArgumentParser(prog="./autopilot", formatter_class=argparse.RawDescriptionHelpFormatter,
                                 description="Open the terminal app, or run one tool straight away.", epilog="tools:\n" + names +
                                 "\n\nfor AI agents:\n  mcp       serve the tools over MCP on stdin and stdout; it cannot arm")
    ap.add_argument("tool", nargs="?", choices=[*catalog.BY_KEY, "mcp"], metavar="tool")
    if not (key := ap.parse_args().tool):
        Autopilot().run()
        return
    if key == "mcp":
        from . import mcp_server
        mcp_server.main()
        return
    tool = catalog.BY_KEY[key]
    if problems := catalog.problems(tool, devices.connected()):
        sys.exit("\n".join(problems))
    try:
        sys.exit(catalog.run(tool.args()))
    except KeyboardInterrupt:
        sys.exit(130)
