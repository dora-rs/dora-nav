"""pytest hooks of the runtime_v2 offline suites."""


def pytest_terminal_summary(terminalreporter):
    """Name the LiDAR tick p99 budget(s) the run used, even with -q (p99_budget.py)."""
    from .p99_budget import summary_lines
    for line in summary_lines():
        terminalreporter.write_line(line)
