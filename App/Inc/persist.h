/**
 ******************************************************************************
 * @file    persist.h
 * @brief   [L1/core] Persist everything learned about the connected motor
 *          (hall map, current zeros, R/L, gains, limits) to the last flash
 *          page with magic/version/CRC32. Survives power cycle; a version
 *          bump invalidates old blobs (re-learn required by design).
 ******************************************************************************
 */
#ifndef PERSIST_H
#define PERSIST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

uint8_t Persist_Load(void);   /* 1 if a valid blob was loaded+applied */
uint8_t Persist_Save(void);   /* 1 on success (verified by re-load)   */

#ifdef __cplusplus
}
#endif

#endif /* PERSIST_H */
