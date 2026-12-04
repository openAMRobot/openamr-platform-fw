/* SPDX-License-Identifier: MIT */
/*
 * Platform hooks libmicroros needs on bare metal (OAMR_BASE_UROS only).
 * Ported from #55 (boards/stm32/telemetry_image/src/tlm_uros.c).
 *
 * clock_gettime and usleep use HAL_GetTick (1 ms). The C heap is not used:
 * malloc and friends are wrapped (cmake/oamr_base_io.cmake) to a fatal stop
 * through Error_Handler; micro-ROS allocates from its static arena.
 */
#include "main.h"
#include "app_time.h"

#include <stddef.h>
#include <stdint.h>
#include <time.h>

int clock_gettime(clockid_t clock_id, struct timespec *tp);
int usleep(unsigned int usec);
int rand(void);
void srand(unsigned seed);

int clock_gettime(clockid_t clock_id, struct timespec *tp)
{
  uint64_t ms = app_monotonic_us() / 1000U;
  (void)clock_id;
  tp->tv_sec = (time_t)(ms / 1000U);
  tp->tv_nsec = (long)((ms % 1000U) * 1000000U);
  return 0;
}

int usleep(unsigned int usec)
{
  uint32_t start = HAL_GetTick();
  uint32_t ms = (usec + 999U) / 1000U;
  while ((HAL_GetTick() - start) < ms)
  {
  }
  return 0;
}

/* newlib-nano rand() allocates its state on the heap; rmw_microxrcedds
 * draws the XRCE client key from rand(). xorshift32, not for anything that
 * needs unpredictability. */
static uint32_t rand_state = 0x9E3779B9U;

void srand(unsigned seed)
{
  rand_state = (seed != 0U) ? (uint32_t)seed : 0x9E3779B9U;
}

int rand(void)
{
  rand_state ^= rand_state << 13;
  rand_state ^= rand_state >> 17;
  rand_state ^= rand_state << 5;
  return (int)(rand_state & 0x7FFFFFFFU);
}

void *__wrap_malloc(size_t n);
void *__wrap_calloc(size_t n, size_t s);
void *__wrap_realloc(void *p, size_t n);
void __wrap_free(void *p);
void *__wrap__malloc_r(void *r, size_t n);
void *__wrap__calloc_r(void *r, size_t n, size_t s);
void *__wrap__realloc_r(void *r, void *p, size_t n);
void __wrap__free_r(void *r, void *p);

void *__wrap_malloc(size_t n)
{
  (void)n;
  Error_Handler();
  return NULL;
}
void *__wrap_calloc(size_t n, size_t s)
{
  (void)n;
  (void)s;
  Error_Handler();
  return NULL;
}
void *__wrap_realloc(void *p, size_t n)
{
  (void)p;
  (void)n;
  Error_Handler();
  return NULL;
}
void __wrap_free(void *p)
{
  if (p != NULL)
  {
    Error_Handler();
  }
}
void *__wrap__malloc_r(void *r, size_t n)
{
  (void)r;
  return __wrap_malloc(n);
}
void *__wrap__calloc_r(void *r, size_t n, size_t s)
{
  (void)r;
  return __wrap_calloc(n, s);
}
void *__wrap__realloc_r(void *r, void *p, size_t n)
{
  (void)r;
  return __wrap_realloc(p, n);
}
void __wrap__free_r(void *r, void *p)
{
  (void)r;
  __wrap_free(p);
}
