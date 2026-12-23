/*
 * Build-time verifier for SimITL CLI <-> PG registry integrity.
 *
 * Links directly against the built SimITL shared library and checks that every
 * entry in Betaflight's CLI valueTable[] resolves via pgFind().
 */

#include <stdio.h>
#include "bf_bridge.h"

int main(void)
{
    const int missing = bf_bridge_verify_cli_pgs();
    if (missing > 0) {
        fprintf(stderr, "[pg-verify] FAILED: %d CLI setting(s) reference missing PG(s)\n", missing);
        return 1;
    }
    printf("[pg-verify] OK: all CLI settings resolve to registered PGs\n");
    return 0;
}
