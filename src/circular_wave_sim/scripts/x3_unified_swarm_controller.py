#!/usr/bin/env python3
"""CLI-compatible unified Line Wave / Circular Wave wrapper around UnifiedHealingSwarmNode."""

from pathlib import Path
import sys
from typing import List, Optional

_HERE = Path(__file__).resolve().parent
for _cand in (_HERE, _HERE.parent / 'circular_motion'):
    _cand_str = str(_cand)
    if _cand.is_dir() and _cand_str not in sys.path:
        sys.path.insert(0, _cand_str)

from unified_healing_swarm import (  # noqa: E402
    SwarmState,
    UnifiedHealingSwarmNode,
    run_unified_entry,
)

__all__ = ['UnifiedHealingSwarmNode', 'SwarmState', 'main']


def main(args: Optional[List[str]] = None) -> None:
    run_unified_entry(
        args=args,
        default_task='line_wave',
        node_name='unified_healing_swarm',
    )


if __name__ == '__main__':
    main()
