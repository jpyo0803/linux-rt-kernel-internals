/* SPDX-License-Identifier: GPL-2.0 */
/*
 * =============================================================================
 * [Linux 6.18 LTS 분석] include/linux/hrtimer_types.h
 * =============================================================================
 * 개별 고해상도 타이머 객체(struct hrtimer)의 최소 타입 정의.
 * (헤더 순환 참조를 피하기 위해 struct hrtimer_clock_base / hrtimer_cpu_base는
 *  hrtimer_defs.h로, API 선언은 hrtimer.h로 분리되어 있다.)
 *
 * PREEMPT_RT 핵심 포인트:
 *   - struct hrtimer가 자신의 실행 컨텍스트(is_soft, is_hard)를 명시적으로 보관한다.
 *   - Linux 6.18에서는 구 hrtimer_init() + function 직접 대입 패턴이 폐기되고,
 *     function 필드가 __private으로 보호되어 hrtimer_setup()으로만 초기화한다.
 * =============================================================================
 */
#ifndef _LINUX_HRTIMER_TYPES_H
#define _LINUX_HRTIMER_TYPES_H

#include <linux/types.h>
#include <linux/timerqueue_types.h>

struct hrtimer_clock_base;

/*
 * Return values for the callback function
 */
enum hrtimer_restart {
	HRTIMER_NORESTART,	/* Timer is not restarted */
	HRTIMER_RESTART,	/* Timer must be restarted */
};

/**
 * struct hrtimer - the basic hrtimer structure
 * @node:	timerqueue node, which also manages node.expires,
 *		the absolute expiry time in the hrtimers internal
 *		representation. The time is related to the clock on
 *		which the timer is based. Is setup by adding
 *		slack to the _softexpires value. For non range timers
 *		identical to _softexpires.
 * @_softexpires: the absolute earliest expiry time of the hrtimer.
 *		The time which was given as expiry time when the timer
 *		was armed.
 * @function:	timer expiry callback function
 * @base:	pointer to the timer base (per cpu and per clock)
 * @state:	state information (See bit values above)
 * @is_rel:	Set if the timer was armed relative
 * @is_soft:	Set if hrtimer will be expired in soft interrupt context.
 * @is_hard:	Set if hrtimer will be expired in hard interrupt context
 *		even on RT.
 *
 * The hrtimer structure must be initialized by hrtimer_setup()
 */
/*
 * [struct hrtimer]
 * - base:    이 타이머가 소속된 per-CPU 클록 베이스 포인터.
 *            HARD(0..3) 또는 SOFT(4..7) 8개 베이스 중 하나를 가리킨다.
 * - is_soft: 1이면 SoftIRQ 컨텍스트(PREEMPT_RT에서는 ktimers/%u)에서 만료 콜백 실행.
 * - is_hard: 1이면 PREEMPT_RT에서도 hardirq 컨텍스트(hrtimer_interrupt)에서 직접 실행.
 *            호출자가 HRTIMER_MODE_HARD를 명시한 경우에만 1로 설정된다.
 */
struct hrtimer {
	struct timerqueue_node		node;		/* RB-tree(timerqueue) 노드 및 최후 만료 시각(node.expires) */
	ktime_t				_softexpires;	/* 범위 타이머의 최초 만료 시각(slack 적용 전) */
	enum hrtimer_restart		(*__private function)(struct hrtimer *); /* 만료 콜백 (hrtimer_setup으로 설정) */
	struct hrtimer_clock_base	*base;		/* 소속 per-CPU 클록 베이스 (HARD 0..3 / SOFT 4..7) */
	u8				state;		/* HRTIMER_STATE_INACTIVE(0) 또는 HRTIMER_STATE_ENQUEUED(1) */
	u8				is_rel;		/* 상대 시간(HRTIMER_MODE_REL)으로 등록되었는지 여부 */
	u8				is_soft;	/* SoftIRQ(RT에서는 ktimers/%u) 만료 여부 */
	u8				is_hard;	/* PREEMPT_RT에서도 hardirq 강제 만료 여부 (HRTIMER_MODE_HARD) */
};

#endif /* _LINUX_HRTIMER_TYPES_H */
