/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Suspend/resume tests for the Ameba SoCs.
 *
 * These are regression guards for the SoC power-management port, not a
 * demonstration of it. Suspend-to-RAM on this hardware depends on the flash and
 * SRAM layout, on which devicetree nodes are enabled, on the secure image and
 * bootloader restoring state the resume path does not re-initialise, and on the
 * timers that survive the power-down -- all of which are maintained by other
 * people for other reasons (TF-M, MCUboot/OTA, drivers). Every check below
 * corresponds to a defect that was actually hit during the port, so that
 * re-introducing one fails here instead of silently taking the AP down.
 *
 * Two kinds of check:
 *
 *   - Build-time (BUILD_ASSERT below): the devicetree and Kconfig premises the
 *     PM code relies on. These fail the build with an explanation rather than
 *     hanging a board, and they are the ones most likely to catch a change made
 *     elsewhere in the tree.
 *   - Run-time: one cycle of the requested state per case, then
 *     pm_check_resume_invariants() over everything the resume path has to bring
 *     back. The kernel-clock bounds are part of this: k_uptime_get() is fed by
 *     the SoC's own sleep-time recovery, so it catches that going wrong in
 *     either direction -- under-reporting (the clock stalling across the sleep)
 *     and over-reporting (the ROM's SYSTIMER_GetPassTick() taking a reset
 *     counter for a wrapped one and crediting ~2^32 ticks).
 *
 * The residency the kernel idles to reaches hardware on every target, so an idle
 * k_msleep() comes back on its own: the ameba PMC owns a wake timer on the Cortex-M
 * SoCs, and on AmebaSmart the LP core arms an AON timer from the sleep time the AP
 * publishes. test_kernel_deadline_ends_the_sleep checks exactly that, with no wake
 * source armed by anyone.
 *
 * The wake-source cases nevertheless block on a semaphore their callback gives
 * rather than on a kernel timeout, so that each one proves its own source ended
 * the sleep rather than the kernel's deadline doing it.
 */

#include <ameba_soc.h>

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/rtc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_SOC_SERIES_AMEBASMART)
#include <zephyr/arch/arm/cortex_a_r/cpu.h>
#include <zephyr/arch/arm/cortex_a_r/lib_helpers.h>
#else
#include <cmsis_core.h>
#endif

/*
 * The secure world keeps its session state across a power-gate only where the
 * secure image is resumed rather than rebuilt: amebagreen2, which executes in
 * place and is re-entered, and AmebaDplus, which is RAM-loaded and has its
 * partitions' RAM preserved by the bootloader. Elsewhere it re-runs its reset
 * vector and a volatile key does not outlive the sleep.
 */
#if defined(CONFIG_BUILD_WITH_TFM) &&                                                              \
	(defined(CONFIG_SOC_SERIES_AMEBAG2) || defined(CONFIG_SOC_SERIES_AMEBADPLUS))
#define PM_KEEPS_SECURE_SESSION 1
#include <psa/crypto.h>
#else
#define PM_KEEPS_SECURE_SESSION 0
#endif

/* ------------------------------------------------- build-time invariants */

BUILD_ASSERT(IS_ENABLED(CONFIG_PM), "these tests only mean anything with CONFIG_PM");

/*
 * Whether this target has a basic timer to spare as an armable wake source, i.e.
 * whether its boards/<soc>_wake_sources.dtsi defines the pm-wake-counter alias.
 * The Cortex-M SoCs do (amebag2 timer1, amebadplus timer4) and the counter case
 * plus the assertions below apply there. AmebaSmart does not: TIMER0 is the PM
 * timebase and also the only wake-capable basic timer, so everything that needs
 * the alias is left out there rather than pointed at TIMER0.
 */
#define PM_HAS_WAKE_COUNTER DT_NODE_EXISTS(DT_ALIAS(pm_wake_counter))

/*
 * The idle path only suspends a CPU that declares idle states. On AmebaSmart
 * under SMP that includes the secondary: without cpu-power-states its pm_policy
 * returns NULL, it never parks or hotplugs off, and CPU0 hot-spins waiting for
 * it instead of cluster-power-gating.
 */
BUILD_ASSERT(DT_NODE_HAS_PROP(DT_PATH(cpus, cpu_0), cpu_power_states),
	     "cpu0 declares no cpu-power-states, so the idle path never suspends");
#if defined(CONFIG_SMP)
BUILD_ASSERT(DT_NODE_HAS_PROP(DT_PATH(cpus, cpu_1), cpu_power_states),
	     "cpu1 declares no cpu-power-states: it never parks or hotplugs off and CPU0 cannot "
	     "cluster-power-gate");
#endif

/*
 * A wake source is only armed if it carries BOTH wakeup-source (the board
 * overlay's job) and wakeup-source-id (the SoC devicetree's job) --
 * ameba_universal_wakeup_init() skips a node that is missing either, without
 * complaining, and the AP then never returns from the power-down.
 */
#define ASSERT_ARMABLE_WAKE_SOURCE(node_id, name)                                                  \
	BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(node_id), name " is disabled, so it cannot wake the " \
							    "AP");                                 \
	BUILD_ASSERT(DT_PROP_OR(node_id, wakeup_source, 0),                                        \
		     name " is not flagged wakeup-source, so ameba_universal_wakeup_init() skips " \
			  "it");                                                                   \
	BUILD_ASSERT(DT_NODE_HAS_PROP(node_id, wakeup_source_id),                                  \
		     name " carries no wakeup-source-id, so there is no PMC wake event to enable")

#if PM_HAS_WAKE_COUNTER
ASSERT_ARMABLE_WAKE_SOURCE(DT_ALIAS(pm_wake_counter), "the pm-wake-counter");
#endif
ASSERT_ARMABLE_WAKE_SOURCE(DT_NODELABEL(rtc), "the rtc");

#if !defined(CONFIG_SOC_SERIES_AMEBASMART)
/*
 * On the Cortex-M SoCs the wake path is Zephyr's own: ameba_universal_wakeup_init()
 * is compiled out unless an MCUboot or TF-M BL2 chain is in use, because on the
 * plain ameba-loader targets the KM0 image arms the wake sources instead. Built
 * for one of those, every case here would power the AP down for good.
 */
BUILD_ASSERT(IS_ENABLED(CONFIG_BOOTLOADER_MCUBOOT) || IS_ENABLED(CONFIG_TFM_BL2),
	     "nothing arms a wake source on this target: soc/realtek/ameba/common/pm.c only "
	     "compiles ameba_universal_wakeup_init() for the MCUboot / TF-M BL2 chains");

/*
 * TIMER0 is TIM0 / TIMER0_REG_BASE, the always-on reference that
 * soc_early_init_hook() starts (SYSTIMER_Init) and that the PM code reads to
 * recover the time spent asleep. Enabling the node hands the same hardware to
 * the counter driver, whose init reprograms it without re-enabling it and whose
 * counter_start() resets it mid-run -- which stops the kernel clock across
 * suspend and then makes the ROM's wrap branch credit 2^32 ticks (uptime jumps
 * by 36:24:32).
 */
BUILD_ASSERT(!DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(timer0)),
	     "TIMER0 is the ameba system timebase the PM tick recovery reads, not a spare "
	     "counter: enabling the node stops it");
#if PM_HAS_WAKE_COUNTER
BUILD_ASSERT(!DT_SAME_NODE(DT_ALIAS(pm_wake_counter), DT_NODELABEL(timer0)),
	     "pm-wake-counter must not be TIMER0 (see above); use one of the wake-capable "
	     "basic timers instead");
#endif

/*
 * Which SRAM window the image runs out of is the layout invariant that took the
 * longest to find: sram0 is the 4 KB-bootloader window, correct for //mcuboot
 * and the plain ameba-loader, while a TF-M build must use sram0_ns, which starts
 * above BL2's 32 KB resident window and the secure image's data. Pointing an NS
 * build at sram0 puts it underneath the secure image.
 */
#if defined(CONFIG_BUILD_WITH_TFM)
BUILD_ASSERT(DT_SAME_NODE(DT_CHOSEN(zephyr_sram), DT_NODELABEL(sram0_ns)),
	     "a TF-M non-secure build must run out of sram0_ns, not the bootloader-sized sram0");
#else
BUILD_ASSERT(DT_SAME_NODE(DT_CHOSEN(zephyr_sram), DT_NODELABEL(sram0)),
	     "a non-TF-M build must run out of sram0: sram0_ns is carved out for the TF-M split "
	     "and wastes the memory below it");
#endif
#endif /* !CONFIG_SOC_SERIES_AMEBASMART */

/* ------------------------------------------------------------- parameters */

/* How long the wake source is armed for. */
#define WAKE_MS 1000

/*
 * Bounds on the wall time one sleep cycle may be credited with. The lower bound
 * is below WAKE_MS because the ameba RTC alarm only has a one-second
 * granularity; the upper bound is WAKE_MS plus what the wake path itself may
 * add, which differs by an order of magnitude between //mcuboot and //ns (where
 * the secure image re-initialises on every wake).
 */
#define CREDIT_MIN_MS 800
#define CREDIT_MAX_MS (WAKE_MS + 1000)

/*
 * Failure guard only, not the deadline under test: it bounds the wait if a wake
 * source never fires at all. It is itself a kernel deadline, so where one reaches
 * hardware (PM_KERNEL_DEADLINE_WAKES) it ends the sleep and the case fails on the
 * zassert_ok() below rather than hanging the run.
 */
#define WAKE_TIMEOUT_MS (WAKE_MS + 4000)

#if defined(CONFIG_SOC_SERIES_AMEBASMART)
/*
 * AmebaSmart differs from the Cortex-M SoCs in ways the assertions have to allow
 * for. The kernel clock itself is not one of them any more: the ARM generic timer
 * is reset with the cluster, but it is the system timer's low-power companion --
 * TIM0, read from soc/realtek/ameba/amebasmart/pm.c -- that reports the gated
 * duration, and the driver repairs both accumulators from it, so the same credit
 * bounds apply here as everywhere else.
 *
 * - Under SMP, CPU0 must not sleep until CPU1 has parked in WFE (CG) or powered
 *   itself off (PG); until then it abandons the attempt and the idle loop
 *   retries, so one sleep can be announced as several enter/exit pairs.
 */
#define PM_CREDITS_GATED_TIME    1
#define PM_ONE_ATTEMPT_PER_SLEEP 0
#define PM_COVERS_CLOCK_GATE     1
#define PM_KERNEL_DEADLINE_WAKES 1
#else
#define PM_CREDITS_GATED_TIME    1
#define PM_ONE_ATTEMPT_PER_SLEEP 1
#define PM_COVERS_CLOCK_GATE     1
#define PM_KERNEL_DEADLINE_WAKES 1
#endif

/* The ameba system timer (TIM0) runs off the 32.768 kHz always-on domain. */
#define AMEBA_SYSTIMER_HZ 32768U

/* ------------------------------------------------------------- canaries */

/*
 * RAM that the resume path must bring back untouched. .noinit is the
 * interesting section: a suspend-to-RAM resume comes back with RAM intact, so
 * anything that overwrites it -- a secure image or bootloader whose data now
 * overlaps the non-secure image, a resume path running on the wrong stack -- is
 * a layout regression. The boot counter is here for the coarser version of the
 * same failure: if the wake path faults or the watchdog fires, the image
 * restarts and this reads 2 or more.
 */
#define BOOT_MAGIC 0x504d4254 /* 'PMBT' */
static uint32_t boot_magic __noinit;
static uint32_t boot_count __noinit;

#define RAM_CANARY_WORDS 256
static uint32_t ram_canary[RAM_CANARY_WORDS] __noinit;

static uint32_t ram_canary_word(size_t i)
{
	return 0xa5a50000U + (uint32_t)i;
}

/*
 * Read-only data, which on the //ns and //mcuboot targets is executed and read
 * in place out of flash: checking it after a resume also exercises the flash
 * controller and the RSIP XIP window still being configured. On AmebaSmart the
 * image runs from DRAM, where the same check covers the DRAM/PSRAM re-init.
 */
#define ROM_CANARY_WORD(i, _) (0x5a5a0000U + (i))
static const uint32_t rom_canary[] = {LISTIFY(16, ROM_CANARY_WORD, (,))};

/* --------------------------------------------------- CPU state baselines */

#if !defined(CONFIG_SOC_SERIES_AMEBASMART)
#if defined(CONFIG_CPU_CORTEX_M_HAS_VTOR)
#if defined(CONFIG_SRAM_VECTOR_TABLE)
#define EXPECTED_VTOR ((uint32_t)((uintptr_t)_sram_vector_start))
#else
#define EXPECTED_VTOR ((uint32_t)((uintptr_t)_vector_start))
#endif
#endif /* CONFIG_CPU_CORTEX_M_HAS_VTOR */

#if defined(CPACR_PRESENT)
static uint32_t cpacr_at_boot;
#endif
#endif /* !CONFIG_SOC_SERIES_AMEBASMART */

static void cpu_state_baseline(void)
{
#if !defined(CONFIG_SOC_SERIES_AMEBASMART) && defined(CPACR_PRESENT)
	cpacr_at_boot = SCB->CPACR;
#endif
}

/*
 * Everything the resume path has to have brought back before the kernel may run
 * again. On the Cortex-M SoCs all of this rides on the SCB snapshot the PM code
 * takes before the power-down (soc/realtek/ameba/common/pm.c): the wake enters
 * through the ROM's RamWakeupFun, not Reset_Handler, so nothing that
 * Reset_Handler would normally set up is restored by hardware.
 */
static void pm_check_resume_invariants(void)
{
#if defined(CONFIG_SOC_SERIES_AMEBASMART)
	uint32_t sctlr = read_sctlr();

	zassert_true((sctlr & SCTLR_C_BIT) != 0U,
		     "the D-cache is off after the resume (SCTLR=%08x)", sctlr);
	zassert_true((sctlr & SCTLR_I_BIT) != 0U,
		     "the I-cache is off after the resume (SCTLR=%08x)", sctlr);
#else
	/*
	 * Caches: the first resume used to come back with both off and leave
	 * them off, which stretched the next power-down's handshake past the
	 * budget the NP allows and made it bounce the AP awake instead of gating
	 * it -- a second-cycle symptom of a first-cycle defect.
	 */
	zassert_true((SCB->CCR & SCB_CCR_IC_Msk) != 0U,
		     "the I-cache is off after the resume (CCR=%08x)", (unsigned int)SCB->CCR);
	zassert_true((SCB->CCR & SCB_CCR_DC_Msk) != 0U,
		     "the D-cache is off after the resume (CCR=%08x)", (unsigned int)SCB->CCR);

#if defined(CONFIG_CPU_CORTEX_M_HAS_VTOR)
	/*
	 * The vector table: a resume that comes back with VTOR at its reset
	 * value takes the next interrupt through whatever the ROM left at
	 * address 0, which is how the AP ends up executing ROM addresses
	 * instead of faulting somewhere legible.
	 */
	zassert_equal(SCB->VTOR & SCB_VTOR_TBLOFF_Msk, EXPECTED_VTOR & SCB_VTOR_TBLOFF_Msk,
		      "VTOR is %08x after the resume, expected the image's vector table at %08x",
		      (unsigned int)SCB->VTOR, (unsigned int)EXPECTED_VTOR);
#endif

#if defined(CPACR_PRESENT)
	/* Coprocessor access, or the first floating-point instruction after a
	 * resume takes a usage fault.
	 */
	zassert_equal(SCB->CPACR, cpacr_at_boot, "CPACR is %08x after the resume, was %08x at boot",
		      (unsigned int)SCB->CPACR, (unsigned int)cpacr_at_boot);
#endif
#endif /* CONFIG_SOC_SERIES_AMEBASMART */

	for (size_t i = 0; i < ARRAY_SIZE(rom_canary); i++) {
		zassert_equal(rom_canary[i], ROM_CANARY_WORD(i, _),
			      "read-only data reads %08x at word %u, expected %08x -- the flash "
			      "or XIP window is not configured as it was before the sleep",
			      (unsigned int)rom_canary[i], (unsigned int)i,
			      (unsigned int)ROM_CANARY_WORD(i, _));
	}

	for (size_t i = 0; i < ARRAY_SIZE(ram_canary); i++) {
		zassert_equal(ram_canary[i], ram_canary_word(i),
			      ".noinit word %u reads %08x, expected %08x -- something wrote over "
			      "non-secure RAM across the sleep",
			      (unsigned int)i, (unsigned int)ram_canary[i],
			      (unsigned int)ram_canary_word(i));
	}

	zassert_equal(boot_count, 1,
		      "the image restarted %u times; the resume path did not come back through "
		      "s2ram",
		      boot_count);
}

/* -------------------------------------------------------- state counting */

static atomic_t entry_count[PM_STATE_COUNT];
static atomic_t exit_count[PM_STATE_COUNT];

/* Given by whichever wake source ended the sleep. */
static K_SEM_DEFINE(wake_sem, 0, 1);

/*
 * Under SMP every idle CPU runs the notifiers, but only CPU0 drives the SoC
 * sleep (the secondary parks or hotplugs itself off), so only its transitions
 * describe what the SoC actually did. arch_curr_cpu() reads as CPU 0 on the
 * uniprocessor builds.
 */
static bool pm_on_sleep_driving_cpu(void)
{
	return arch_curr_cpu()->id == 0U;
}

static void notify_pm_state_entry(enum pm_state state)
{
	if (pm_on_sleep_driving_cpu()) {
		atomic_inc(&entry_count[state]);
	}
}

/*
 * Counted only against an entry this run has already seen. The two notifications
 * bracket a sleep but the counters are zeroed between cases, so an exit can arrive
 * for a sleep whose entry was cleared -- the case that was waiting on that sleep
 * resumes when the system timer hands the slept time back, which the kernel does
 * after the exit notification, so the case can be into the next reset before the
 * secondary CPU has run its own notifiers. Ignoring the unpaired ones keeps
 * "entered N times, left N times" a statement about this run's sleeps.
 */
static void notify_pm_state_exit(enum pm_state state)
{
	if (pm_on_sleep_driving_cpu() &&
	    atomic_get(&exit_count[state]) < atomic_get(&entry_count[state])) {
		atomic_inc(&exit_count[state]);
	}
}

static struct pm_notifier notifier = {
	.state_entry = notify_pm_state_entry,
	.state_exit = notify_pm_state_exit,
};

static void pm_counters_reset(void)
{
	for (int i = 0; i < PM_STATE_COUNT; i++) {
		atomic_clear(&entry_count[i]);
		atomic_clear(&exit_count[i]);
	}
}

/* Leave only `keep` selectable, so the idle path cannot pick a neighbouring
 * state and make the result ambiguous.
 */
static void pm_states_restrict_to(enum pm_state keep)
{
	for (int i = 0; i < PM_STATE_COUNT; i++) {
		if (i != keep) {
			pm_policy_state_lock_get(i, PM_ALL_SUBSTATES);
		}
	}
}

static void pm_states_unrestrict(enum pm_state keep)
{
	for (int i = 0; i < PM_STATE_COUNT; i++) {
		if (i != keep) {
			pm_policy_state_lock_put(i, PM_ALL_SUBSTATES);
		}
	}
}

/*
 * Sleep through one cycle of `state` and check what came back. The wake source
 * is expected to have been armed by the caller.
 */
static void pm_expect_sleep_cycle(enum pm_state state)
{
	int entries;
	int exits;
	int64_t elapsed;
	int64_t start;
#if PM_CREDITS_GATED_TIME
	uint32_t systimer_start;
	uint32_t systimer_ms;
#endif

	k_sem_reset(&wake_sem);
	pm_counters_reset();
	pm_states_restrict_to(state);

	start = k_uptime_get();
#if PM_CREDITS_GATED_TIME
	systimer_start = SYSTIMER_TickGet();
#endif
	zassert_ok(k_sem_take(&wake_sem, K_MSEC(WAKE_TIMEOUT_MS)),
		   "the armed wake source never fired");
#if PM_CREDITS_GATED_TIME
	systimer_ms = (uint32_t)(((uint64_t)(SYSTIMER_TickGet() - systimer_start) * MSEC_PER_SEC) /
				 AMEBA_SYSTIMER_HZ);
#endif
	elapsed = k_uptime_get() - start;

	pm_states_unrestrict(state);

	/*
	 * The wake ISR runs as soon as pm_state_exit_post_ops() unlocks interrupts,
	 * which is before the exit notification. On SMP the other core is already
	 * free to run this thread at that point, so give the sleep-driving CPU a
	 * moment to finish the notification before reading the counters.
	 */
	(void)WAIT_FOR(atomic_get(&exit_count[state]) >= atomic_get(&entry_count[state]),
		       10 * USEC_PER_MSEC, k_busy_wait(10));

	entries = (int)atomic_get(&entry_count[state]);
	exits = (int)atomic_get(&exit_count[state]);

	zassert_true(entries >= 1, "state %d was never entered", state);
	zassert_equal(exits, entries, "state %d entered %d times but left %d", state, entries,
		      exits);
	if (PM_ONE_ATTEMPT_PER_SLEEP) {
		zassert_equal(entries, 1, "entered state %d %d times, expected 1", state, entries);
	}

#if PM_CREDITS_GATED_TIME
	/*
	 * The reference the tick recovery is built on: TIM0 has to keep counting
	 * across the power-down, and has to not be reset behind the PM code's
	 * back. Checked before the kernel clock, because the kernel clock is
	 * derived from it -- if this one is wrong, the next check only says so
	 * indirectly.
	 */
	zassert_between_inclusive(systimer_ms, CREDIT_MIN_MS, CREDIT_MAX_MS,
				  "the ameba system timer advanced %u ms across a sleep the wake "
				  "source ended after %d ms: it is not the continuous reference "
				  "the tick recovery assumes",
				  systimer_ms, WAKE_MS);

	/* Under-reporting: the kernel clock stalled across the sleep. */
	zassert_true(elapsed >= CREDIT_MIN_MS,
		     "kernel clock advanced only %d ms across a sleep the wake source ended "
		     "after %d ms -- the SoC's sleep-time recovery is under-reporting",
		     (int)elapsed, WAKE_MS);
#endif

	/* Over-reporting: it credited more than the wake source could have taken. */
	zassert_true(elapsed <= CREDIT_MAX_MS,
		     "kernel clock advanced %d ms across a sleep the wake source ended "
		     "after %d ms -- the SoC's sleep-time recovery is over-reporting",
		     (int)elapsed, WAKE_MS);

	pm_check_resume_invariants();
}

/* ---------------------------------------------------------------- wake sources */

#if PM_HAS_WAKE_COUNTER
static const struct device *const counter_dev = DEVICE_DT_GET(DT_ALIAS(pm_wake_counter));
#endif
static const struct device *const rtc_dev = DEVICE_DT_GET(DT_NODELABEL(rtc));

#if PM_HAS_WAKE_COUNTER
static void counter_wake_cb(const struct device *dev, uint8_t chan, uint32_t ticks, void *user)
{
	ARG_UNUSED(chan);
	ARG_UNUSED(ticks);
	ARG_UNUSED(user);

	counter_cancel_channel_alarm(dev, 0);
	k_sem_give(&wake_sem);
}

static void counter_wake_arm(void)
{
	struct counter_alarm_cfg cfg = {
		.callback = counter_wake_cb,
		.ticks = counter_us_to_ticks(counter_dev, WAKE_MS * 1000U),
		.user_data = NULL,
		/*
		 * Relative, not COUNTER_ALARM_CFG_ABSOLUTE: the ameba LP
		 * basic-timer driver only reprograms the period and rejects
		 * absolute alarms with -ENOTSUP, which would leave the alarm
		 * unarmed and the AP asleep for good.
		 */
		.flags = 0,
	};

	zassert_true(device_is_ready(counter_dev), "%s not ready", counter_dev->name);
	zassert_ok(counter_set_channel_alarm(counter_dev, 0, &cfg));
	zassert_ok(counter_start(counter_dev));
}
#endif /* PM_HAS_WAKE_COUNTER */

static void rtc_wake_cb(const struct device *dev, uint16_t id, void *user)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(user);

	k_sem_give(&wake_sem);
}

static void rtc_wake_arm(void)
{
	/* Sat Jan 01 2022 00:00:00, plus the alarm one second later. The ameba
	 * RTC alarm has a one-second granularity, so WAKE_MS is rounded there.
	 */
	struct rtc_time now = {
		.tm_sec = 0,
		.tm_min = 0,
		.tm_hour = 0,
		.tm_mday = 1,
		.tm_mon = 0,
		.tm_year = 122,
		.tm_wday = 6,
		.tm_yday = 1,
		.tm_isdst = -1,
		.tm_nsec = 0,
	};
	struct rtc_time alarm = now;
	const uint16_t mask =
		RTC_ALARM_TIME_MASK_SECOND | RTC_ALARM_TIME_MASK_MINUTE | RTC_ALARM_TIME_MASK_HOUR;

	alarm.tm_sec = WAKE_MS / MSEC_PER_SEC;

	zassert_true(device_is_ready(rtc_dev), "%s not ready", rtc_dev->name);
	zassert_ok(rtc_set_time(rtc_dev, &now));
	/*
	 * Callback before the alarm time: rtc_alarm_set_time() is what enables the
	 * alarm interrupt (RTC_AlarmCmd(ENABLE) in the ameba driver), while
	 * rtc_alarm_set_callback() only stores the pointer. The other order leaves a
	 * window with the alarm live and no callback registered; the ameba ISR is
	 * NULL-safe there and only records the alarm as pending, so the callback
	 * would be dropped rather than the ISR misbehaving -- but there is no reason
	 * to leave the window open.
	 */
	zassert_ok(rtc_alarm_set_callback(rtc_dev, 0, rtc_wake_cb, NULL));
	zassert_ok(rtc_alarm_set_time(rtc_dev, 0, mask, &alarm));
}

/* ---------------------------------------------------------------------- tests */

#if PM_CREDITS_GATED_TIME
/*
 * The always-on reference on its own, with no power-down involved: TIM0 must be
 * running and counting at 32.768 kHz by the time the application starts. Runs
 * first and takes no measurable time, so a broken timebase is reported here
 * rather than as a confusing sleep-time failure -- and it catches the case where
 * something stopped TIM0 (an overlay enabling &timer0, a boot flow that dropped
 * SYSTIMER_Init) even where the kernel clock happens to look fine.
 */
ZTEST(realtek_pm, test_ameba_system_timebase_runs)
{
	const uint32_t wait_us = 200000U;
	uint32_t start = SYSTIMER_TickGet();
	uint32_t elapsed_ms;

	k_busy_wait(wait_us);
	elapsed_ms = (uint32_t)(((uint64_t)(SYSTIMER_TickGet() - start) * MSEC_PER_SEC) /
				AMEBA_SYSTIMER_HZ);

	/* Wide bounds on purpose: this is here to catch a stopped or reset
	 * timer, not to measure the 32 kHz oscillator's accuracy.
	 */
	zassert_between_inclusive(elapsed_ms, (wait_us / 2000U), (wait_us / 500U),
				  "the ameba system timer advanced %u ms while the CPU busy-waited "
				  "%u ms: it is stopped, reset, or not the 32.768 kHz reference "
				  "the PM code assumes",
				  elapsed_ms, wait_us / 1000U);
}

#if defined(CONFIG_SOC_SERIES_AMEBAG2)
/*
 * The same reference, but entered the way a warm reset enters it. A reset that
 * leaves the always-on domain standing -- the watchdog, a software reset -- comes
 * back with the RTC clock still enabled and the system timer stopped with the AP
 * domain, and SOC_OSC131_Enable() has to start the timer on that path too. It used
 * to return early instead, which left TIM0 reading 0 for the rest of the boot: no
 * fault, no log, just a kernel clock that stops advancing across every sleep and
 * timeouts that never expire.
 *
 * Reproduced by putting the SoC in that state rather than by resetting the chip,
 * which would restart the suite and trip the boot-count invariant. The timebase is
 * restored before the assert so that a failure here does not take the sleeping
 * cases with it.
 *
 * amebadplus has no equivalent of this function -- its system timer is started
 * elsewhere -- and whether it survives a warm reset is unverified.
 */
extern u32 SOC_OSC131_Enable(void);

ZTEST(realtek_pm, test_ameba_system_timebase_restarts_on_warm_boot)
{
	const uint32_t wait_us = 200000U;
	uint32_t start;
	uint32_t elapsed_ms;

	zassert_true(RCC_PeriphClockEnableChk(APBPeriph_RTC_CLOCK),
		     "the RTC clock is off, so this does not reproduce a warm boot");

	RTIM_Cmd(TIM0, DISABLE);

	SOC_OSC131_Enable();

	start = SYSTIMER_TickGet();
	k_busy_wait(wait_us);
	elapsed_ms = (uint32_t)(((uint64_t)(SYSTIMER_TickGet() - start) * MSEC_PER_SEC) /
				AMEBA_SYSTIMER_HZ);

	SYSTIMER_Init();

	zassert_between_inclusive(elapsed_ms, (wait_us / 2000U), (wait_us / 500U),
				  "the ameba system timer advanced %u ms after the warm-boot entry "
				  "path re-ran: that path leaves it stopped, so the kernel clock "
				  "will not survive a sleep once the chip has been reset by "
				  "anything short of a power cycle",
				  elapsed_ms);
}
#endif /* CONFIG_SOC_SERIES_AMEBAG2 */
#endif

/*
 * The kernel's own deadline has to end the sleep, with no wake source armed by
 * anyone. This is what an ordinary k_msleep() over an idle system depends on, and
 * for a long time it did not hold here: the residency the kernel idles to never
 * reached the PMC, so whichever state the policy picked was entered and only a
 * wake source the application had armed itself could end it -- an application that
 * simply slept would gate the AP and never come back.
 *
 * Every sleeping state the chain supports, because the policy picks between them by
 * how long the idle window is: 1 s clears both residencies, so each is forced in
 * turn instead.
 */
#if PM_KERNEL_DEADLINE_WAKES
ZTEST(realtek_pm, test_kernel_deadline_ends_the_sleep)
{
	static const enum pm_state states[] = {
#if PM_COVERS_CLOCK_GATE
		PM_STATE_SUSPEND_TO_IDLE,
#endif
		PM_STATE_SUSPEND_TO_RAM,
	};

	for (int i = 0; i < ARRAY_SIZE(states); i++) {
		enum pm_state state = states[i];
		int64_t start;
		int64_t elapsed;
		int entries;

		pm_counters_reset();
		pm_states_restrict_to(state);

		start = k_uptime_get();
		k_msleep(WAKE_MS);
		elapsed = k_uptime_get() - start;

		pm_states_unrestrict(state);
		entries = (int)atomic_get(&entry_count[state]);

		zassert_true(entries >= 1,
			     "state %d was never entered, so the sleep proves nothing", state);
		/*
		 * Lower bound guards a deadline that fires early (a stale or
		 * mis-scaled wake time), the upper one guards the deadline never
		 * arriving and something else -- a stray interrupt, the log backend --
		 * ending the sleep instead. Resume from a power-gate costs a couple of
		 * hundred milliseconds on top, hence the asymmetry.
		 */
		zassert_between_inclusive((int)elapsed, WAKE_MS - 100, WAKE_MS + 600,
					  "k_msleep(%d) took %d ms in state %d with no wake "
					  "source armed",
					  WAKE_MS, (int)elapsed, state);

		pm_check_resume_invariants();
	}
}
#endif

#if PM_KERNEL_DEADLINE_WAKES && defined(CONFIG_SOC_SERIES_AMEBASMART)
/*
 * Latch AON_BIT_TIM_ISR with the interrupt enable off, so nothing on the LP core
 * clears it: what the previous sleep leaves behind when its AON timer expires
 * after something else has already woken the AP, and the LP core takes the next
 * request before its lowest-priority AON handler has run. Returns whether the
 * status bit is set.
 */
static bool aon_timer_leave_stale_pending(void)
{
	AONTimer_INT(DISABLE);
	AONTimer_Setting(1);

	return WAIT_FOR((HAL_READ32(SYSTEM_CTRL_BASE_LP, REG_AON_TIM_ISR) & AON_BIT_TIM_ISR) != 0U,
			50 * USEC_PER_MSEC, k_busy_wait(100));
}

/*
 * The kernel deadline again, but entered with a stale AON timer interrupt pending.
 * The LP core arms the AON timer for every sleep with a deadline
 * (ap_wakeup_timer_init()), and has to clear the stale status before enabling the
 * interrupt: enabling it first fires the interrupt at once, before the AP has
 * gated, and the sleep that follows is left with no wake event.
 */
ZTEST(realtek_pm, test_kernel_deadline_ends_the_sleep_after_stale_aon)
{
	static const enum pm_state states[] = {
#if PM_COVERS_CLOCK_GATE
		PM_STATE_SUSPEND_TO_IDLE,
#endif
		PM_STATE_SUSPEND_TO_RAM,
	};

	for (int i = 0; i < ARRAY_SIZE(states); i++) {
		enum pm_state state = states[i];
		int64_t start;
		int64_t elapsed;
		int entries;

		zassert_true(aon_timer_leave_stale_pending(),
			     "the AON timer status did not latch, so there is nothing stale to "
			     "test against");

		pm_counters_reset();
		pm_states_restrict_to(state);

		start = k_uptime_get();
		k_msleep(WAKE_MS);
		elapsed = k_uptime_get() - start;

		pm_states_unrestrict(state);
		entries = (int)atomic_get(&entry_count[state]);

		zassert_true(entries >= 1,
			     "state %d was never entered, so the sleep proves nothing", state);
		zassert_between_inclusive(
			(int)elapsed, WAKE_MS - 100, WAKE_MS + 600,
			"k_msleep(%d) took %d ms in state %d entered with a stale "
			"AON timer interrupt pending",
			WAKE_MS, (int)elapsed, state);
		/*
		 * The stale interrupt wakes the AP straight back up and the idle loop
		 * sleeps again, so the deadline is still met and only the count shows
		 * it. Under SMP the count also includes the attempts CPU0 abandons while
		 * CPU1 is not parked or offline, so it says nothing there.
		 */
		if (!IS_ENABLED(CONFIG_SMP)) {
			zassert_equal(entries, 1,
				      "entered state %d %d times for one k_msleep(): the stale AON "
				      "timer interrupt ended the first sleep before the AP had "
				      "gated",
				      state, entries);
		}

		pm_check_resume_invariants();
	}
}
#endif

#if PM_HAS_WAKE_COUNTER
ZTEST(realtek_pm, test_suspend_to_ram_counter)
{
	counter_wake_arm();
	pm_expect_sleep_cycle(PM_STATE_SUSPEND_TO_RAM);
}
#endif

ZTEST(realtek_pm, test_suspend_to_ram_rtc)
{
	rtc_wake_arm();
	pm_expect_sleep_cycle(PM_STATE_SUSPEND_TO_RAM);
}

#if PM_COVERS_CLOCK_GATE
/*
 * Clock-gating, which nothing else exercises: the residency policy only picks it
 * for an idle window between its own residency and the deeper state's -- 5.0 to
 * 7.5 ms as the devicetree stands -- so nothing else ever enters it, and on the
 * //ns variant it stayed broken for as long as it was uncovered. The rtc
 * case covers the targets without a counter wake source, AmebaSmart among them.
 */
#if PM_HAS_WAKE_COUNTER
ZTEST(realtek_pm, test_suspend_to_idle_counter)
{
	counter_wake_arm();
	pm_expect_sleep_cycle(PM_STATE_SUSPEND_TO_IDLE);
}
#endif

ZTEST(realtek_pm, test_suspend_to_idle_rtc)
{
	rtc_wake_arm();
	pm_expect_sleep_cycle(PM_STATE_SUSPEND_TO_IDLE);
}
#endif

/*
 * Repeated power-gating: on the Cortex-M SoCs the first resume used to leave
 * both caches off for good, which stretched the next sleep's gating handshake
 * past the budget the NP allows and made it bounce the AP awake instead of
 * gating it; on AmebaSmart the secondary core has to be restarted and
 * context-restored on every warm boot. Both show up from the second cycle on,
 * never the first.
 */
ZTEST(realtek_pm, test_suspend_to_ram_repeated)
{
	for (int i = 0; i < 3; i++) {
#if PM_HAS_WAKE_COUNTER
		counter_wake_arm();
#else
		rtc_wake_arm();
#endif
		pm_expect_sleep_cycle(PM_STATE_SUSPEND_TO_RAM);
	}
}

#if PM_KEEPS_SECURE_SESSION
/*
 * A volatile key lives in the crypto partition's own RAM with no persistent copy,
 * so it is the sharpest probe for whether the secure world was resumed or
 * rebuilt: a rebuilt one re-runs psa_crypto_init() and resets the key slots
 * (measured -136, PSA_ERROR_INVALID_HANDLE).
 *
 * Checked through the ciphertext rather than the handle alone, since a slot that
 * survived by address but lost its material would still accept the handle.
 * AES-GCM is what the secure world is configured for.
 */
ZTEST(realtek_pm, test_volatile_key_survives_power_gate)
{
	static const uint8_t key_data[16] = {
		0x0f, 0x1e, 0x2d, 0x3c, 0x4b, 0x5a, 0x69, 0x78,
		0x87, 0x96, 0xa5, 0xb4, 0xc3, 0xd2, 0xe1, 0xf0,
	};
	static const uint8_t nonce[12] = {
		0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb,
	};
	static const uint8_t plaintext[] = "ameba pm volatile key probe";
	psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
	uint8_t ct_before[sizeof(plaintext) + 16];
	uint8_t ct_after[sizeof(plaintext) + 16];
	size_t len_before;
	size_t len_after;
	psa_key_id_t key;
	psa_status_t rc;

	rc = psa_crypto_init();
	zassert_equal(rc, PSA_SUCCESS, "psa_crypto_init: %d", rc);

	psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_ENCRYPT);
	psa_set_key_algorithm(&attr, PSA_ALG_GCM);
	psa_set_key_type(&attr, PSA_KEY_TYPE_AES);
	psa_set_key_bits(&attr, 8U * sizeof(key_data));
	/* Lifetime is left at its default, which is volatile. */

	rc = psa_import_key(&attr, key_data, sizeof(key_data), &key);
	zassert_equal(rc, PSA_SUCCESS, "psa_import_key: %d", rc);

	rc = psa_aead_encrypt(key, PSA_ALG_GCM, nonce, sizeof(nonce), NULL, 0, plaintext,
			      sizeof(plaintext), ct_before, sizeof(ct_before), &len_before);
	zassert_equal(rc, PSA_SUCCESS, "psa_aead_encrypt before the sleep: %d", rc);

	counter_wake_arm();
	pm_expect_sleep_cycle(PM_STATE_SUSPEND_TO_RAM);

	rc = psa_aead_encrypt(key, PSA_ALG_GCM, nonce, sizeof(nonce), NULL, 0, plaintext,
			      sizeof(plaintext), ct_after, sizeof(ct_after), &len_after);
	zassert_equal(rc, PSA_SUCCESS,
		      "the volatile key did not survive the power-gate (%d): the secure "
		      "world was rebuilt rather than resumed",
		      rc);
	zassert_equal(len_before, len_after);
	zassert_mem_equal(ct_before, ct_after, len_before,
			  "the key slot survived the power-gate but its material did not");

	rc = psa_destroy_key(key);
	zassert_equal(rc, PSA_SUCCESS, "psa_destroy_key: %d", rc);
}
#endif

static void *realtek_pm_setup(void)
{
	if (boot_magic != BOOT_MAGIC) {
		boot_magic = BOOT_MAGIC;
		boot_count = 1;

		for (size_t i = 0; i < ARRAY_SIZE(ram_canary); i++) {
			ram_canary[i] = ram_canary_word(i);
		}
	} else {
		boot_count++;
	}

	cpu_state_baseline();
	pm_notifier_register(&notifier);

	/* Deep-sleep does not resume yet; keep it out of every case. */
	pm_policy_state_lock_get(PM_STATE_SOFT_OFF, PM_ALL_SUBSTATES);

	return NULL;
}

/*
 * Put back the wake sources the case armed, so the next one sleeps on its own
 * terms. Cancelling an alarm does not do it: a wakeup-source node is armed in the
 * PMC once at boot, and the PMC decides what may wake the AP whether or not the
 * peripheral's own interrupt is unmasked -- so a counter still free running, which
 * is what counter_start() asks for and what cancelling its alarm deliberately does
 * not undo, goes on producing wake events and takes the cases after it into never
 * sleeping at all.
 */
static void realtek_pm_after(void *fixture)
{
	ARG_UNUSED(fixture);

#if PM_HAS_WAKE_COUNTER
	if (device_is_ready(counter_dev)) {
		(void)counter_stop(counter_dev);
	}
#endif

	/* A zero mask is how the RTC API spells "disable the alarm"; the callback is
	 * dropped after it, so the alarm is never live without a handler.
	 */
	if (device_is_ready(rtc_dev)) {
		(void)rtc_alarm_set_time(rtc_dev, 0, 0, NULL);
		(void)rtc_alarm_set_callback(rtc_dev, 0, NULL, NULL);
	}
}

ZTEST_SUITE(realtek_pm, NULL, realtek_pm_setup, NULL, realtek_pm_after, NULL);
