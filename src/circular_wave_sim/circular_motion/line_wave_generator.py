#!/usr/bin/env python3
"""First-class Self-Healing Task 1 Line Wave entry point (Remote E-Stop + Safe Land)."""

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

LineWaveGenerator = UnifiedHealingSwarmNode

__all__ = ['LineWaveGenerator', 'SwarmState', 'main']


def main(args: Optional[List[str]] = None) -> None:
    run_unified_entry(
        args=args,
        default_task='line_wave',
        node_name='line_wave_generator',
    )


if __name__ == '__main__':
    main()
