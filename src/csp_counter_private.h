#pragma once

/**
 * Statistics counters written from more than one thread.
 *
 * Since the socketcan and KISS drivers got per-interface TX threads, an
 * interface's counters are bumped both on sender threads (queue refusals in
 * the tx_enqueue hook, tx/txbytes/tx_error in csp_send_direct_iface()) and
 * on its TX thread (deadline drops, write failures). A plain ++ there loses
 * counts. These use relaxed atomics: a count only has to add up, it orders
 * nothing. GCC/Clang builtins, so the counter fields stay plain uint32_t and
 * every reader keeps working.
 */

#include <stdint.h>

static inline void csp_counter_add(uint32_t * counter, uint32_t n) {
	(void)__atomic_fetch_add(counter, n, __ATOMIC_RELAXED);
}

static inline void csp_counter_inc(uint32_t * counter) {
	csp_counter_add(counter, 1U);
}

/** Raise @p counter to @p value if it is lower (a high-water mark). */
static inline void csp_counter_max(uint32_t * counter, uint32_t value) {
	uint32_t cur = __atomic_load_n(counter, __ATOMIC_RELAXED);
	while ((value > cur) &&
		   !__atomic_compare_exchange_n(counter, &cur, value, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
		/* cur was reloaded by the failed exchange; retry while still lower */
	}
}

static inline uint32_t csp_counter_get(const uint32_t * counter) {
	return __atomic_load_n(counter, __ATOMIC_RELAXED);
}
