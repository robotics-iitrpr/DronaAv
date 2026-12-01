#!/usr/bin/env python3
"""Backward-compatible Circular Wave entry point delegating to UnifiedHealingSwarmNode."""

from pathlib import Path
import sys
from typing import List, Optional

_MODULE_DIR = str(Path(__file__).resolve().parent)
if _MODULE_DIR not in sys.path:
    sys.path.insert(0, _MODULE_DIR)

from unified_healing_swarm import (  # noqa: E402
    SwarmState,
    UnifiedHealingSwarmNode,
    run_unified_entry,
)

CircularStructureGenerator = UnifiedHealingSwarmNode

__all__ = ['CircularStructureGenerator', 'SwarmState', 'main']


def main(args: Optional[List[str]] = None) -> None:
    run_unified_entry(
        args=args,
        default_task='circular_wave',
        node_name='circular_structure_generator',
    )


if __name__ == '__main__':
    main()
