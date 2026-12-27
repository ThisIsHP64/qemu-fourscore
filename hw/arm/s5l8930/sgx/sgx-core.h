/*
 * which powervr core a job is for. both phones share one renderer: the vdm stream, the ta state and every drawing
 * stage are the same, and only the formats listed in docs/iphone5/sgx543.md differ
 */
#ifndef HW_ARM_S5L8930_SGX_CORE_H
#define HW_ARM_S5L8930_SGX_CORE_H

typedef enum SGXCore {
    SGX_CORE_535 = 0,  /* iphone 4, usse */
    SGX_CORE_543 = 1,  /* iphone 5, usse2 */
} SGXCore;

#endif
