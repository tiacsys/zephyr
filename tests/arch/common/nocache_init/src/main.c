/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Andrei-Edward Popa
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>

#include <zephyr/linker/section_tags.h>
#include <zephyr/ztest.h>

/**
 * @brief Verify the initial values of variables in non-cacheable memory.
 *
 * @details
 * A variable with __nocache_load is in the non-cacheable data section and gets
 * its initial value at startup. A variable with __nocache is in the
 * non-cacheable section that the startup code clears. The test runs on targets
 * with non-cacheable memory support that do not execute in place.
 *
 * Test steps:
 * - Read a variable with __nocache_load and the initial value 0x12345678.
 * - Read a variable with __nocache and no initial value.
 *
 * Expected result:
 * - The first variable is 0x12345678.
 * - The second variable is 0.
 *
 * @testid{TSPEC-ARCHCOMMON-067}
 * @draft
 * @see __nocache_load
 * @see __nocache
 */
ZTEST(nocache_init, test_initial_values)
{
	static volatile uint32_t initialized __nocache_load = 0x12345678U;
	static volatile uint32_t zeroed __nocache;

	zassert_equal(initialized, 0x12345678U, "Uncached initializer was overwritten");
	zassert_equal(zeroed, 0U, "Uncached BSS was not zeroed");
}

ZTEST_SUITE(nocache_init, NULL, NULL, NULL, NULL, NULL);
