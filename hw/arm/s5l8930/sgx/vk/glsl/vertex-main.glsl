/*
 * gpu vertex stage, part 2 of 2: vertex.c run_vertex after its fetch. the host defines VERTEX_PA, the primary
 * attribute words a vertex has, VERTEX_O, the output registers it reads back, and the draw's usse_run_program()
 * before this part
 */

void main()
{
    uint i = gl_GlobalInvocationID.x;

    if (i >= pc.count) {
        return;
    }
    usse_state_init();
    /* constant bounds, so the register files stay in gpu registers (usse-core.glsl) */
    for (uint k = 0u; k < uint(USSE_FILE); k++) {
        file_store(BANK_SA, int(k), vin[pc.sa_at + k]);
    }
    for (uint k = 0u; k < uint(VERTEX_PA); k++) {
        file_store(BANK_PA, int(k), vin[pc.pa_at + i * uint(VERTEX_PA) + k]);
    }
    usse_run_program();
    if (usse_status != USSE_OK) {
        atomicOr(vstatus[pc.draw], 1u);
    }
    uint at = pc.out_at + i * uint(VERTEX_O + 8);

    for (uint k = 0u; k < uint(VERTEX_O); k++) {
        vout[at + k] = file_load(BANK_O, int(k));
    }
    for (uint k = 0u; k < 8u; k++) {
        vout[at + uint(VERTEX_O) + k] = usse_clip[k];
    }
}
