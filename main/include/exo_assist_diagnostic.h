#ifndef EXO_ASSIST_DIAGNOSTIC_H
#define EXO_ASSIST_DIAGNOSTIC_H
#include "exo_assist_diag_wire.h"
#include "exo_adaptive_runtime.h"
/* Pure reporting: no control mutation, transport, allocation or clock reads. */
void exo_assist_diagnostic_reasons(const exo_assist_chain_t *chain,
    const exo_assist_snapshot_t *contract,uint16_t words[2][EXO_ASSIST_DIAG_WORDS]);
void exo_assist_diagnostic_pack(const exo_assist_chain_t *chain,
    const exo_assist_snapshot_t *contract,uint16_t words[2][EXO_ASSIST_DIAG_WORDS]);
#endif
