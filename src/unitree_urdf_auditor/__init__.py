"""Public exports for unitree_urdf_auditor."""

from typing import List, Optional

from .auditor import UrdfAuditReport, audit_urdf_file, audit_urdf_text, build_demo_urdf


def cli_main(argv: Optional[List[str]] = None) -> int:
    from .cli import main

    return main(argv)

__all__ = [
    "UrdfAuditReport",
    "audit_urdf_file",
    "audit_urdf_text",
    "build_demo_urdf",
    "cli_main",
]
__version__ = "1.0.0"
