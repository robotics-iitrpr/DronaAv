"""Unit tests for PlutoNode telemetry polling decimation."""

from types import SimpleNamespace

from plutodrone.PlutoNode import PlutoNode, STATIC_DIAG_CMDS


def _make_stub_node(divider: int = 3):
    populated = set()
    pro = SimpleNamespace(has_static_cmd=lambda cmd: cmd in populated)
    node = SimpleNamespace(telemetry_poll_divider=divider, pro=pro)
    node._next_telemetry_batch = PlutoNode._next_telemetry_batch.__get__(
        node, SimpleNamespace
    )
    return node, populated


def test_decimates_telemetry_while_preserving_slow_and_static_probes():
    node, populated = _make_stub_node(divider=3)
    fast = [105, 108, 102, 109, 110]
    slow = [104, 101]
    static_attempts = {cmd: 0 for cmd in STATIC_DIAG_CMDS}

    batches = [
        node._next_telemetry_batch(t, fast, slow, static_attempts)
        for t in range(12)
    ]

    # Only every 3rd tick polls telemetry (ticks 0, 3, 6, 9 -> ~15.2 Hz @ 45.5 Hz loop)
    assert [t for t, b in enumerate(batches) if b is not None] == [0, 3, 6, 9]
    # poll_idx 0 and 3 include slow requests; poll_idx 2 (tick 6) probes a static cmd
    assert batches[0] == fast + slow
    assert batches[3] == fast
    assert batches[6] == fast + [STATIC_DIAG_CMDS[0]]
    assert static_attempts[STATIC_DIAG_CMDS[0]] == 1
    assert batches[9] == fast + slow

    populated.add(STATIC_DIAG_CMDS[0])
    # poll_idx = 10 (tick 30): 10 % 3 != 0 and 10 % 4 == 2 -> probes next missing static cmd
    b30 = node._next_telemetry_batch(30, fast, slow, static_attempts)
    assert b30 == fast + [STATIC_DIAG_CMDS[1]]


def test_divider_one_matches_legacy_every_tick():
    node, _ = _make_stub_node(divider=1)
    fast = [105, 108]
    slow = [104, 101]
    static_attempts = {cmd: 0 for cmd in STATIC_DIAG_CMDS}

    batches = [
        node._next_telemetry_batch(t, fast, slow, static_attempts)
        for t in range(4)
    ]
    assert all(b is not None for b in batches)
    assert batches[0] == fast + slow
    assert batches[2] == fast + [STATIC_DIAG_CMDS[0]]
