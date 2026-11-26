/*
 * test-sgx-render.c with every render also drawn by the gpu pixel stage (on the software vulkan device) and
 * compared with the cpu's
 */
#define SGX_TEST_GPU 1
#include "test-sgx-render.c"
