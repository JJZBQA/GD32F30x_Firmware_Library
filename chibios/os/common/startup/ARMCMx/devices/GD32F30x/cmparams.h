#ifndef CMPARAMS_H
#define CMPARAMS_H

#define CORTEX_MODEL            4
#define CORTEX_HAS_FPU          1
#define CORTEX_PRIORITY_BITS    4
#define CORTEX_NUM_VECTORS      88

#if !defined(_FROM_ASM_)
#include "gd32f30x.h"

/* Define __STATIC_FORCEINLINE for old CMSIS that lacks it (ARMCLANG compat) */
#if !defined(__STATIC_FORCEINLINE)
#if defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050)
#define __STATIC_FORCEINLINE  __attribute__((always_inline)) static inline
#elif defined(__CC_ARM)
#define __STATIC_FORCEINLINE  static __forceinline
#endif
#endif

#if CORTEX_MODEL != __CORTEX_M
#error "CMSIS __CORTEX_M mismatch"
#endif

#if CORTEX_HAS_FPU != __FPU_PRESENT
#error "CMSIS __FPU_PRESENT mismatch"
#endif

#if CORTEX_PRIORITY_BITS != __NVIC_PRIO_BITS
#error "CMSIS __NVIC_PRIO_BITS mismatch"
#endif

#endif

#endif
