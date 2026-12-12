#ifndef __LINUX_SPINLOCK_TYPES_H
#define __LINUX_SPINLOCK_TYPES_H

/*
 * include/linux/spinlock_types.h - generic spinlock type definitions
 *                                  and initializers
 *
 * portions Copyright 2005, Red Hat, Inc., Ingo Molnar
 * Released under the General Public License (GPL).
 */

/*
 * =============================================================================
 * [Linux 6.18 LTS 분석] include/linux/spinlock_types.h
 * =============================================================================
 * CONFIG_PREEMPT_RT 활성화 여부에 따라 spinlock_t의 실제 메모리 레이아웃 자체가
 * 컴파일 타임에 완전히 분기된다.
 *
 *   - Non-RT (!CONFIG_PREEMPT_RT): spinlock_t == struct raw_spinlock (busy-wait, 선점 금지)
 *   - RT     ( CONFIG_PREEMPT_RT): spinlock_t == struct rt_mutex_base (sleeping lock + PI)
 *
 * 스케줄러 코어, 저수준 Hard IRQ, rt_mutex 내부 wait_lock 등 반드시 비선점/원자적이어야 하는
 * 경로는 raw_spinlock_t를 직접 사용하여 이 치환 대상에서 제외된다.
 * =============================================================================
 */

#include <linux/spinlock_types_raw.h>

#ifndef CONFIG_PREEMPT_RT

/*
 * [Non-RT 경로]
 * spinlock_t가 raw_spinlock을 그대로 감싼다.
 * 락 보유 중 preempt_disable()이 걸리므로, 일반 태스크가 락을 쥐고 있는 동안
 * 같은 CPU에서 더 높은 우선순위의 RT 태스크가 깨어나도 즉시 선점할 수 없다.
 */
/* Non PREEMPT_RT kernels map spinlock to raw_spinlock */
typedef struct spinlock {
	union {
		struct raw_spinlock rlock;

#ifdef CONFIG_DEBUG_LOCK_ALLOC
# define LOCK_PADSIZE (offsetof(struct raw_spinlock, dep_map))
		struct {
			u8 __padding[LOCK_PADSIZE];
			struct lockdep_map dep_map;
		};
#endif
	};
} spinlock_t;

#define ___SPIN_LOCK_INITIALIZER(lockname)	\
	{					\
	.raw_lock = __ARCH_SPIN_LOCK_UNLOCKED,	\
	SPIN_DEBUG_INIT(lockname)		\
	SPIN_DEP_MAP_INIT(lockname) }

#define __SPIN_LOCK_INITIALIZER(lockname) \
	{ { .rlock = ___SPIN_LOCK_INITIALIZER(lockname) } }

#define __SPIN_LOCK_UNLOCKED(lockname) \
	(spinlock_t) __SPIN_LOCK_INITIALIZER(lockname)

#define DEFINE_SPINLOCK(x)	spinlock_t x = __SPIN_LOCK_UNLOCKED(x)

#else /* !CONFIG_PREEMPT_RT */

/*
 * [PREEMPT_RT 경로]
 * spinlock_t의 내부 구현체가 struct rt_mutex_base로 대체된다.
 *
 * - 락 경합 시 CPU를 점유하며 spin하지 않고 슬립(blocking)한다.
 * - 락 보유 중에도 선점이 가능(preemptible)하여 RT 태스크의 지연을 제한한다.
 * - rt_mutex_base 기반이므로 Priority Inheritance(PI)를 통해 우선순위 역전을 방지한다.
 * - 이처럼 구조체 레이아웃 자체가 컴파일 타임에 바뀌므로, PREEMPT_DYNAMIC만으로는
 *   부팅 시 Non-RT <-> PREEMPT_RT 전환이 불가능하다.
 */
/* PREEMPT_RT kernels map spinlock to rt_mutex */
#include <linux/rtmutex.h>

typedef struct spinlock {
	struct rt_mutex_base	lock;
#ifdef CONFIG_DEBUG_LOCK_ALLOC
	struct lockdep_map	dep_map;
#endif
} spinlock_t;

#define __SPIN_LOCK_UNLOCKED(name)				\
	{							\
		.lock = __RT_MUTEX_BASE_INITIALIZER(name.lock),	\
		SPIN_DEP_MAP_INIT(name)				\
	}

#define __LOCAL_SPIN_LOCK_UNLOCKED(name)			\
	{							\
		.lock = __RT_MUTEX_BASE_INITIALIZER(name.lock),	\
		LOCAL_SPIN_DEP_MAP_INIT(name)			\
	}

#define DEFINE_SPINLOCK(name)					\
	spinlock_t name = __SPIN_LOCK_UNLOCKED(name)

#endif /* CONFIG_PREEMPT_RT */

#include <linux/rwlock_types.h>

#endif /* __LINUX_SPINLOCK_TYPES_H */
