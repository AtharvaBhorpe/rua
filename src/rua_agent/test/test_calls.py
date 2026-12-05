"""Each harness call is declared once, in rpc.CALLS: the server, the agent's client and this test read it."""

import ast
from pathlib import Path

from rua_agent import rpc, sdk
from rua_agent.harness import Harness


def test_each_declared_call_is_exactly_one_method():
    for name, how in rpc.CALLS.items():
        who, wait = how.split()
        assert who in ("agent", "server") and wait in ("lock", "free", "idle"), (name, how)
        owners = [c.__name__ for c in Harness.__mro__ if callable(vars(c).get(name))]
        assert len(owners) == 1, f"'{name}' must be one Harness method; it is defined in {owners}"
        assert who == "server" or not hasattr(sdk.Episode, name), f"ep.{name} is a skill: it hides the call"


def test_no_call_is_declared_twice():
    """A dict literal keeps the last of two equal keys without a word."""
    tree = ast.parse(Path(rpc.__file__).read_text())
    node = next(n.value for n in tree.body if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", None) == "CALLS")
    keys = [k.value for k in node.keys]
    assert len(keys) == len(set(keys)), sorted(k for k in keys if keys.count(k) > 1)
