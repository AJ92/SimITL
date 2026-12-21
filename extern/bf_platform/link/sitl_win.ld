/*
 * Windows PE/COFF linker script for Betaflight Parameter Groups (.pg_registry).
 *
 * Upstream src/platform/SIMULATOR/link/sitl.ld uses `INSERT BEFORE .fini_array;`
 * which is ELF-specific and does not exist in MinGW PE/COFF output sections.
 */

SECTIONS {
  .pg_registry BLOCK( DEFINED(__section_alignment__) ? __section_alignment__ : 4 ) : SUBALIGN(4)
  {
    PROVIDE_HIDDEN (__pg_registry_start = . );
    PROVIDE_HIDDEN (___pg_registry_start = . );
    KEEP (*(.pg_registry))
    KEEP (*(SORT(.pg_registry.*)))
    PROVIDE_HIDDEN (__pg_registry_end = . );
    PROVIDE_HIDDEN (___pg_registry_end = . );

    PROVIDE_HIDDEN (__pg_resetdata_start = . );
    PROVIDE_HIDDEN (___pg_resetdata_start = . );
    KEEP (*(.pg_resetdata))
    PROVIDE_HIDDEN (__pg_resetdata_end = . );
    PROVIDE_HIDDEN (___pg_resetdata_end = . );
  }
}
INSERT AFTER .text;
