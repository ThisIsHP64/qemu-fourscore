/*
 * gpu vertex stage, part 1 of 2: the buffers of a batch of draws (vk/vk-vertex.c). one invocation runs a draw's
 * vertex program for one vertex, so a dispatch is one draw
 */

layout(local_size_x = 64) in;

/* per draw its secondary attributes (USSE_FILE words), then the primary attributes of each vertex */
layout(std430, binding = 0) readonly buffer In { uint vin[]; };
/* per vertex the output registers, then the clip plane distances */
layout(std430, binding = 1) writeonly buffer Out { uint vout[]; };
/* a word per draw, set when one of its vertices failed */
layout(std430, binding = 2) buffer Status { uint vstatus[]; };

layout(push_constant) uniform Push {
    uint sa_at;   /* words into vin */
    uint pa_at;
    uint out_at;  /* words into vout */
    uint count;   /* vertices */
    uint draw;    /* the status word */
} pc;

/* a program that samples never comes here */
bool usse_texture_sample(uint state[4], uint dim, vec3 coord, int lod_mode, float lod, float grad[6],
                         bool has_grad, bool raw, out uint res[4], out uint count)
{
    count = 0u;
    return false;
}
