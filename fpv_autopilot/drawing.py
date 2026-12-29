"""Stick pictures for the terminal, shared by the app and the flight dashboard. Knows nothing of the radio."""
from rich.text import Text

STICK_W, STICK_H = 21, 9


def stick_box(title: str, x: float | None, y: float | None, auto: tuple[float, float] | None = None) -> list[Text]:
    """A stick seen from above, from channel values. The pilot's is a round mark; what the autopilot sends, a diamond."""
    cells = [[("·", "dim") if r == STICK_H // 2 or c == STICK_W // 2 else (" ", "") for c in range(STICK_W)] for r in range(STICK_H)]

    def put(at_x, at_y, mark, style):
        c, r = (round(max(0, min(1, (v - 988) / 1024)) * (n - 1)) for v, n in ((at_x, STICK_W), (at_y, STICK_H)))
        cells[STICK_H - 1 - r][c] = (mark, style)

    if x is not None and y is not None:
        put(x, y, "●", "bold cyan")
    if auto:
        put(*auto, "◆", "bold green")
    return framed(title, [Text.assemble(*row) for row in cells], STICK_W)


def framed(title: str, rows: list[Text], width: int) -> list[Text]:
    return [Text(f"╭ {title} ".ljust(width + 1, "─") + "╮", "dim"),
            *(Text.assemble(("│", "dim"), row, ("│", "dim")) for row in rows),
            Text("╰" + "─" * width + "╯", "dim")]


def beside(*blocks: list[Text]) -> list[Text]:
    return [Text(" ").join(row) for row in zip(*blocks)]
