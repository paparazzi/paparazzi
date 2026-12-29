/*
 * Copyright (C) 2016 Alexandre Bustico, Gautier Hattenberger
 *
 * This file is part of paparazzi.
 *
 * paparazzi is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * paparazzi is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with paparazzi; see the file COPYING.  If not, see
 * <http://www.gnu.org/licenses/>.
 */

/**
 * @file arch/chibios/modules/tlsf/tlsf_malloc_arch.c
 *
 * Dynamic memory allocation based on TLSF library.
 *
 */

#include <ch.h>
#include <tlsf.h>
#include "modules/tlsf/tlsf_malloc.h"


struct _tlsf_memory_heap_t {
  tlsf_t tlsf;
  mutex_t *mtx;
  uint8_t *pools;     ///< memory of the pools, after the TLSF control structure
  size_t pools_size;  ///< size of that memory [bytes]
};


#ifdef HEAP_CCM
#define HEAP_CCM_BUFFER HEAP_CCM ## _buffer
#define HEAP_CCM_MTX    HEAP_CCM ## _mtx
static uint8_t HEAP_CCM_BUFFER[HEAP_CCM_SIZE] __attribute__((section(HEAP_CCM_SECTION), aligned(8))) ;
static MUTEX_DECL(HEAP_CCM_MTX);
tlsf_memory_heap_t HEAP_CCM;
#endif

#ifdef HEAP_SRAM
#define HEAP_SRAM_BUFFER HEAP_SRAM ## _buffer
#define HEAP_SRAM_MTX    HEAP_SRAM ## _mtx
static uint8_t HEAP_SRAM_BUFFER[HEAP_SRAM_SIZE] __attribute__((section(HEAP_SRAM_SECTION), aligned(8))) ;
static MUTEX_DECL(HEAP_SRAM_MTX);
tlsf_memory_heap_t HEAP_SRAM;
#endif

#ifdef HEAP_EXTERN
#define HEAP_EXTERN_BUFFER HEAP_EXTERN ## _buffer
#define HEAP_EXTERN_MTX    HEAP_EXTERN ## _mtx
static uint8_t HEAP_EXTERN_BUFFER[HEAP_EXTERN_SIZE] __attribute__((section(HEAP_EXTERN_SECTION), aligned(8))) ;
static MUTEX_DECL(HEAP_EXTERN_MTX);
tlsf_memory_heap_t HEAP_EXTERN;
#endif

static void stat_tlsf_walker(void *ptr, size_t size, int used, void *user);

#if defined RTOS_DEBUG && RTOS_DEBUG == 1
static void error_cb(const char *msg)
{
  chSysHalt(msg);
}
#else
#define error_cb NULL
#endif

/* A TLSF pool is at most tlsf_block_size_max() (2^MAX_FLI): a larger heap is split in several pools.
 * Gives the size of the next pool at offset off of the pools, 0 when there is none left. */
static size_t heap_pool_size(const tlsf_memory_heap_t *heap, size_t off)
{
  const size_t max = tlsf_block_size_max();
  size_t n = heap->pools_size > off ? heap->pools_size - off : 0;
  if (n > max) {
    n = max;
  }
  // a rest too small for a block is not a pool
  return n >= tlsf_pool_overhead() + tlsf_block_size_min() ? n : 0;
}

static void heap_init(tlsf_memory_heap_t *heap, mutex_t *mtx, uint8_t *buf, size_t size)
{
  heap->mtx = mtx;
  heap->tlsf = tlsf_create(buf, error_cb);
  heap->pools = buf + tlsf_size();
  heap->pools_size = size - tlsf_size();
  size_t n;
  for (size_t off = 0; (n = heap_pool_size(heap, off)) > 0; off += n) {
    tlsf_add_pool(heap->tlsf, heap->pools + off, n);
  }
}

void tlsf_init_heaps(void)
{
#ifdef HEAP_CCM
  heap_init(&HEAP_CCM, &HEAP_CCM_MTX, HEAP_CCM_BUFFER, HEAP_CCM_SIZE);
#endif
#ifdef HEAP_SRAM
  heap_init(&HEAP_SRAM, &HEAP_SRAM_MTX, HEAP_SRAM_BUFFER, HEAP_SRAM_SIZE);
#endif
#ifdef HEAP_EXTERN
  heap_init(&HEAP_EXTERN, &HEAP_EXTERN_MTX, HEAP_EXTERN_BUFFER, HEAP_EXTERN_SIZE);
#endif
}

void *tlsf_get_heap_addr(const tlsf_memory_heap_t *heap)
{
  return heap->tlsf;
}

void *tlsf_malloc_r(tlsf_memory_heap_t *heap, size_t bytes)
{
  chMtxLock(heap->mtx);
  void *ret = tlsf_malloc(heap->tlsf, bytes);
  chMtxUnlock(heap->mtx);
  return ret;
}

void *tlsf_memalign_r(tlsf_memory_heap_t *heap, size_t align, size_t bytes)
{
  chMtxLock(heap->mtx);
  void *ret = tlsf_memalign(heap->tlsf, align, bytes);
  chMtxUnlock(heap->mtx);
  return ret;
}

void *tlsf_realloc_r(tlsf_memory_heap_t *heap, void *ptr, size_t bytes)
{
  chMtxLock(heap->mtx);
  void *ret = tlsf_realloc(heap->tlsf, ptr, bytes);
  chMtxUnlock(heap->mtx);
  return ret;
}

void  tlsf_free_r(tlsf_memory_heap_t *heap, void *ptr)
{
  chMtxLock(heap->mtx);
  tlsf_free(heap->tlsf, ptr);
  chMtxUnlock(heap->mtx);
}


void tlsf_stat_r(tlsf_memory_heap_t *heap, struct tlsf_stat_t *stat)
{
  stat->mused = stat->mfree = 0;
  chMtxLock(heap->mtx);
  size_t n;
  for (size_t off = 0; (n = heap_pool_size(heap, off)) > 0; off += n) {
    tlsf_walk_pool(heap->pools + off, &stat_tlsf_walker, stat);
  }
  chMtxUnlock(heap->mtx);
}


/* Returns nonzero if any internal consistency check fails. */
int tlsf_check_r(tlsf_memory_heap_t *heap)
{
  int ret = 0;
  chMtxLock(heap->mtx);
  ret = tlsf_check(heap->tlsf);
  size_t n;
  for (size_t off = 0; ret == 0 && (n = heap_pool_size(heap, off)) > 0; off += n) {
    ret = tlsf_check_pool(heap->pools + off);
  }

  chMtxUnlock(heap->mtx);
  return ret;
}


static void stat_tlsf_walker(void *ptr, size_t size, int used, void *user)
{
  (void) ptr;
  struct tlsf_stat_t *tstat = (struct tlsf_stat_t *) user;
  if (used) {
    tstat->mused  += size;
  } else {
    tstat->mfree += size;
  }
}

