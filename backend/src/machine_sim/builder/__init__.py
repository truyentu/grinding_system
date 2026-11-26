"""MachineSim Studio M7 CAD Machine Builder & Portable `.msim` Archive package."""

from machine_sim.builder.assembly_ops import (
    apply_assembly_operation,
    attach_imported_cad_link,
    clone_machine_package,
    create_blank_manifest,
    matrix_to_rpy_deg,
    rpy_deg_to_matrix,
)
from machine_sim.builder.cad_importer import (
    DEFAULT_MAX_FACES,
    SUPPORTED_CAD_EXTENSIONS,
    CadBounds,
    CadImportResult,
    compute_cad_bounds,
    import_cad_bytes,
)
from machine_sim.builder.package_archive import (
    MAX_ARCHIVE_UNCOMPRESSED_BYTES,
    export_msim_archive,
    import_msim_archive,
)

__all__ = [
    "CadBounds",
    "CadImportResult",
    "DEFAULT_MAX_FACES",
    "MAX_ARCHIVE_UNCOMPRESSED_BYTES",
    "SUPPORTED_CAD_EXTENSIONS",
    "apply_assembly_operation",
    "attach_imported_cad_link",
    "clone_machine_package",
    "compute_cad_bounds",
    "create_blank_manifest",
    "export_msim_archive",
    "import_cad_bytes",
    "import_msim_archive",
    "matrix_to_rpy_deg",
    "rpy_deg_to_matrix",
]
