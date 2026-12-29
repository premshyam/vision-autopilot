"""The last question before the motors can spin."""
import sys


def confirm() -> None:
    try:
        answer = input("Press Enter to start, or n to cancel: ").strip().lower()
    except EOFError:
        answer = "n"
    if answer.startswith(("n", "q")):
        sys.exit("not confirmed")
