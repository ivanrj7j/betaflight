/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include "fc/rc_modes.h"

typedef struct box_s {
    const char *boxName;            // GUI-readable box name
    const uint8_t boxId;            // see boxId_e
    const uint8_t permanentId;      // permanent ID used to identify BOX. This ID is unique for one function, DO NOT REUSE IT
} box_t;

#define PERMANENT_ID_NONE 255

struct boxBitmask_s;
struct sbuf_s;
typedef int serializeBoxFn(struct sbuf_s *dst, const box_t *box);

#ifdef USE_MSP
const box_t *findBoxByBoxId(boxId_e boxId);
const box_t *findBoxByPermanentId(uint8_t permanentId);
int packFlightModeFlags(struct boxBitmask_s *mspFlightModeFlags);
int serializeBoxNameFn(struct sbuf_s *dst, const box_t *box);
int serializeBoxPermanentIdFn(struct sbuf_s *dst, const box_t *box);
void serializeBoxReply(struct sbuf_s *dst, int page, serializeBoxFn *serializeBox);
void initActiveBoxIds(void);
bool getBoxIdState(boxId_e boxid);
#else
static inline const box_t *findBoxByBoxId(boxId_e boxId) { (void)boxId; return NULL; }
static inline const box_t *findBoxByPermanentId(uint8_t permanentId) { (void)permanentId; return NULL; }
static inline int packFlightModeFlags(struct boxBitmask_s *mspFlightModeFlags) { (void)mspFlightModeFlags; return 0; }
static inline int serializeBoxNameFn(struct sbuf_s *dst, const box_t *box) { (void)dst; (void)box; return -1; }
static inline int serializeBoxPermanentIdFn(struct sbuf_s *dst, const box_t *box) { (void)dst; (void)box; return -1; }
static inline void serializeBoxReply(struct sbuf_s *dst, int page, serializeBoxFn *serializeBox) { (void)dst; (void)page; (void)serializeBox; }
static inline void initActiveBoxIds(void) {}
static inline bool getBoxIdState(boxId_e boxid) { (void)boxid; return false; }
#endif
