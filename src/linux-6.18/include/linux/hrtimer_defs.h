/* SPDX-License-Identifier: GPL-2.0 */
/*
 * =============================================================================
 * [Linux 6.18 LTS 분석] include/linux/hrtimer_defs.h
 * =============================================================================
 * per-CPU hrtimer 관리 구조체(hrtimer_cpu_base)와 클록별 베이스(hrtimer_clock_base),
 * 그리고 HARD vs SOFT 8개 클록 베이스 열거형(enum hrtimer_base_type) 정의.
 *
 * PREEMPT_RT 핵심 설계:
 *   1. 4종 클록(MONOTONIC / REALTIME / BOOTTIME / TAI)을 HARD(0..3)와 SOFT(4..7)
 *      두 세트로 복제하여 총 8개의 독립된 RB-tree(timerqueue)를 유지한다.
 *   2. hrtimer_cpu_base->lock은 hardirq(hrtimer_interrupt)에서도 잡아야 하므로
 *      반드시 raw_spinlock_t로 유지한다.
 *   3. active_bases 8비트 비트마스크(하위 4비트 HARD / 상위 4비트 SOFT)로
 *      활성 타이머 존재 여부를 O(1)에 판별한다.
 * =============================================================================
 */
#ifndef _LINUX_HRTIMER_DEFS_H
#define _LINUX_HRTIMER_DEFS_H

#include <linux/ktime.h>
#include <linux/timerqueue.h>
#include <linux/seqlock.h>

#ifdef CONFIG_HIGH_RES_TIMERS

/*
 * The resolution of the clocks. The resolution value is returned in
 * the clock_getres() system call to give application programmers an
 * idea of the (in)accuracy of timers. Timer values are rounded up to
 * this resolution values.
 */
# define HIGH_RES_NSEC		1
# define KTIME_HIGH_RES		(HIGH_RES_NSEC)
# define MONOTONIC_RES_NSEC	HIGH_RES_NSEC
# define KTIME_MONOTONIC_RES	KTIME_HIGH_RES

#else

# define MONOTONIC_RES_NSEC	LOW_RES_NSEC
# define KTIME_MONOTONIC_RES	KTIME_LOW_RES

#endif

#ifdef CONFIG_64BIT
# define __hrtimer_clock_base_align	____cacheline_aligned
#else
# define __hrtimer_clock_base_align
#endif

/**
 * struct hrtimer_clock_base - the timer base for a specific clock
 * @cpu_base:		per cpu clock base
 * @index:		clock type index for per_cpu support when moving a
 *			timer to a base on another cpu.
 * @clockid:		clock id for per_cpu support
 * @seq:		seqcount around __run_hrtimer
 * @running:		pointer to the currently running hrtimer
 * @active:		red black tree root node for the active timers
 * @offset:		offset of this clock to the monotonic base
 */
/*
 * [클록별 타이머 베이스]
 * 각 CPU의 hrtimer_cpu_base.clock_base[8] 배열 원소.
 * active(timerqueue_head)가 만료 시각 순으로 정렬된 RB-tree(leftmost 캐시 포함)를 들고 있으며,
 * 현재 콜백이 실행 중인 타이머는 timer->state가 아니라 이 구조체의 running 포인터로 추적한다.
 */
struct hrtimer_clock_base {
	struct hrtimer_cpu_base	*cpu_base;	/* 상위 per-CPU 베이스 역참조 */
	unsigned int		index;		/* enum hrtimer_base_type 인덱스 (0..7) */
	clockid_t		clockid;	/* 대응 POSIX clockid (CLOCK_MONOTONIC 등) */
	seqcount_raw_spinlock_t	seq;		/* hrtimer_active()의 lockless 스냅샷 판별용 seqcount */
	struct hrtimer		*running;	/* 현재 콜백 실행 중인 타이머 포인터 (콜백 내 free 허용 목적) */
	struct timerqueue_head	active;		/* 만료 시각 순 RB-tree + 가장 빠른 노드(next) 캐시 */
	ktime_t			offset;		/* MONOTONIC 기준 이 클록의 오프셋 (REALTIME/BOOTTIME/TAI) */
} __hrtimer_clock_base_align;

/*
 * [HARD vs SOFT 이중 클록 베이스 배치 (총 8개)]
 * 앞 절반(0..3)은 hardirq 컨텍스트(hrtimer_interrupt)에서 직접 만료되는 HARD 베이스,
 * 뒷 절반(4..7)은 SoftIRQ 컨텍스트(PREEMPT_RT에서는 ktimers/%u)에서 만료되는 SOFT 베이스다.
 *
 * __hrtimer_setup()에서 SOFT 타이머는 단순히 base += HRTIMER_MAX_CLOCK_BASES / 2 (+4)
 * 오프셋만 더해 정확히 대칭되는 *_SOFT 베이스로 배치된다.
 */
enum  hrtimer_base_type {
	HRTIMER_BASE_MONOTONIC,		/* [0] HARD: 단조 증가 클록 */
	HRTIMER_BASE_REALTIME,		/* [1] HARD: 벽시계(wall-clock) */
	HRTIMER_BASE_BOOTTIME,		/* [2] HARD: suspend 포함 부팅 이후 시간 */
	HRTIMER_BASE_TAI,		/* [3] HARD: 국제원자시(윤초 미적용) */
	HRTIMER_BASE_MONOTONIC_SOFT,	/* [4] SOFT: 단조 증가 클록 (ktimers/%u 실행) */
	HRTIMER_BASE_REALTIME_SOFT,	/* [5] SOFT: 벽시계 (ktimers/%u 실행) */
	HRTIMER_BASE_BOOTTIME_SOFT,	/* [6] SOFT: 부팅 이후 시간 (ktimers/%u 실행) */
	HRTIMER_BASE_TAI_SOFT,		/* [7] SOFT: 국제원자시 (ktimers/%u 실행) */
	HRTIMER_MAX_CLOCK_BASES,	/* 총 8개 (HARD 4 + SOFT 4) */
};

/**
 * struct hrtimer_cpu_base - the per cpu clock bases
 * @lock:		lock protecting the base and associated clock bases
 *			and timers
 * @cpu:		cpu number
 * @active_bases:	Bitfield to mark bases with active timers
 * @clock_was_set_seq:	Sequence counter of clock was set events
 * @hres_active:	State of high resolution mode
 * @in_hrtirq:		hrtimer_interrupt() is currently executing
 * @hang_detected:	The last hrtimer interrupt detected a hang
 * @softirq_activated:	displays, if the softirq is raised - update of softirq
 *			related settings is not required then.
 * @nr_events:		Total number of hrtimer interrupt events
 * @nr_retries:		Total number of hrtimer interrupt retries
 * @nr_hangs:		Total number of hrtimer interrupt hangs
 * @max_hang_time:	Maximum time spent in hrtimer_interrupt
 * @softirq_expiry_lock: Lock which is taken while softirq based hrtimer are
 *			 expired
 * @online:		CPU is online from an hrtimers point of view
 * @timer_waiters:	A hrtimer_cancel() invocation waits for the timer
 *			callback to finish.
 * @expires_next:	absolute time of the next event, is required for remote
 *			hrtimer enqueue; it is the total first expiry time (hard
 *			and soft hrtimer are taken into account)
 * @next_timer:		Pointer to the first expiring timer
 * @softirq_expires_next: Time to check, if soft queues needs also to be expired
 * @softirq_next_timer: Pointer to the first expiring softirq based timer
 * @clock_base:		array of clock bases for this cpu
 *
 * Note: next_timer is just an optimization for __remove_hrtimer().
 *	 Do not dereference the pointer because it is not reliable on
 *	 cross cpu removals.
 */
/*
 * [per-CPU hrtimer 관리 구조체]
 * CPU마다 하나씩(DEFINE_PER_CPU hrtimer_bases) 존재하며 해당 CPU의 8개 클록 베이스를 통괄한다.
 * - lock:                hardirq(hrtimer_interrupt)에서도 획득하므로 raw_spinlock_t 필수.
 * - active_bases:        하위 4비트(HRTIMER_ACTIVE_HARD) / 상위 4비트(HRTIMER_ACTIVE_SOFT)로
 *                        활성 타이머가 들어있는 베이스를 O(1)에 판별하는 비트마스크.
 * - softirq_activated:   HRTIMER_SOFTIRQ(ktimers/%u)가 이미 깨워졌음을 표시하는 플래그.
 * - softirq_expiry_lock: (PREEMPT_RT 전용) SOFT 타이머 실행 완료 대기 시 busy-wait livelock을
 *                        막고 PI를 적용하기 위한 sleeping spinlock_t(rt_mutex_base).
 */
struct hrtimer_cpu_base {
	raw_spinlock_t			lock;			/* hardirq 안전 보호 락 (sleeping 금지) */
	unsigned int			cpu;
	unsigned int			active_bases;		/* bit 0..3: HARD 활성, bit 4..7: SOFT 활성 */
	unsigned int			clock_was_set_seq;
	unsigned int			hres_active		: 1,
					in_hrtirq		: 1,
					hang_detected		: 1,
					softirq_activated       : 1, /* ktimers/%u로 이미 위임되어 처리 대기 중 */
					online			: 1;
#ifdef CONFIG_HIGH_RES_TIMERS
	unsigned int			nr_events;
	unsigned short			nr_retries;
	unsigned short			nr_hangs;
	unsigned int			max_hang_time;
#endif
#ifdef CONFIG_PREEMPT_RT
	/*
	 * [PREEMPT_RT 전용 SOFT 만료 동기화 락]
	 * ktimers/%u가 SOFT 콜백을 돌리는 동안 이 sleeping spinlock_t를 잡고,
	 * hrtimer_cancel()이 완료를 기다릴 때 이 락을 획득 시도해 PI로 ktimers/%u를 밀어준다.
	 * (softirq.c의 tasklet_sync_callback.cb_lock과 동일한 livelock 방지 패턴)
	 * Non-RT 커널에서는 timer callback 처리 중 더 높은 우선순위의 테스크가 준비되어도 
	 * callback 처리중엔 선점하지 못함. PREEMPT_RT 에서는 busy wait 대신 PI 부스팅을 하고
	 * 다시 잠듬.
	 */
	spinlock_t			softirq_expiry_lock;
	atomic_t			timer_waiters;
#endif
	ktime_t				expires_next;		/* HARD+SOFT 통합 최단 만료 시각 (하드웨어 타이머 프로그래밍 기준) */
	struct hrtimer			*next_timer;
	ktime_t				softirq_expires_next;	/* SOFT 베이스들 중 최단 만료 시각 (ktimers 깨울 시점 판정용) */
	struct hrtimer			*softirq_next_timer;
	struct hrtimer_clock_base	clock_base[HRTIMER_MAX_CLOCK_BASES];
	call_single_data_t		csd;
} ____cacheline_aligned;


#endif
