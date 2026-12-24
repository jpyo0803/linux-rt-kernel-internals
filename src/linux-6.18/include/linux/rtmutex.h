/* SPDX-License-Identifier: GPL-2.0 */
/*
 * RT Mutexes: blocking mutual exclusion locks with PI support
 *
 * started by Ingo Molnar and Thomas Gleixner:
 *
 *  Copyright (C) 2004-2006 Red Hat, Inc., Ingo Molnar <mingo@redhat.com>
 *  Copyright (C) 2006, Timesys Corp., Thomas Gleixner <tglx@timesys.com>
 *
 * This file contains the public data structure and API definitions.
 */

/*
 * =============================================================================
 * [Linux 6.18 LTS 분석] include/linux/rtmutex.h
 * =============================================================================
 * Priority Inheritance(PI)를 지원하는 rt_mutex의 핵심 자료구조와 공개 API 정의.
 * PREEMPT_RT에서는 spinlock_t와 rwlock_t 모두 내부적으로 struct rt_mutex_base를
 * 사용한다.
 * =============================================================================
 */

#ifndef __LINUX_RT_MUTEX_H
#define __LINUX_RT_MUTEX_H

#include <linux/compiler.h>
#include <linux/linkage.h>
#include <linux/rbtree_types.h>
#include <linux/spinlock_types_raw.h>

extern int max_lock_depth;

/*
 * [rt_mutex_base 구조체]
 * - wait_lock: 이 락 자체의 waiters 트리와 owner 상태를 보호하는 내부 락.
 *              반드시 raw_spinlock_t여야 한다(rt_mutex 구현 자체가 다시 rt_mutex로
 *              슬립하면 순환 의존이 발생함).
 * - waiters:   이 락을 기다리는 태스크들을 우선순위 순으로 정렬하는 RB-tree.
 *              rb_root_cached를 사용해 최고 우선순위 대기자(leftmost)를 O(1)에 조회한다.
 * - owner:     현재 락을 보유한 task_struct 포인터.
 *              task_struct는 최소 2바이트 이상 정렬되므로 최하위 1비트를
 *              RT_MUTEX_HAS_WAITERS 플래그로 겸용한다.
 */
struct rt_mutex_base {
	raw_spinlock_t		wait_lock;	/* waiters 트리 및 owner 상태 전이를 직렬화하는 내부 raw spinlock */
	struct rb_root_cached   waiters;	/* 우선순위 순 대기자 RB-tree (leftmost 캐시로 top waiter를 O(1) 조회) */
	struct task_struct	*owner;		/* 현재 소유자 포인터 (bit 0은 RT_MUTEX_HAS_WAITERS 플래그로 겸용) */
};

#define __RT_MUTEX_BASE_INITIALIZER(rtbasename)				\
{									\
	.wait_lock = __RAW_SPIN_LOCK_UNLOCKED(rtbasename.wait_lock),	\
	.waiters = RB_ROOT_CACHED,					\
	.owner = NULL							\
}

/**
 * rt_mutex_base_is_locked - is the rtmutex locked
 * @lock: the mutex to be queried
 *
 * Returns true if the mutex is locked, false if unlocked.
 */
static inline bool rt_mutex_base_is_locked(struct rt_mutex_base *lock)
{
	/* owner 포인터나 RT_MUTEX_HAS_WAITERS 비트 중 하나라도 설정되어 있으면 잠김 상태로 간주 */
	return READ_ONCE(lock->owner) != NULL;
}

#ifdef CONFIG_RT_MUTEXES
/*
 * owner 포인터의 최하위 비트(bit 0).
 * 대기자가 1명 이상 붙으면 owner = (task_struct *) | RT_MUTEX_HAS_WAITERS 로 설정된다.
 * 언락 fast path의 cmpxchg(owner, current, NULL)가 자동으로 실패하게 만들어
 * 대기자 깨우기와 PI deboost가 필요한 slow path(rt_mutex_slowunlock)로 유도하는 장치다.
 */
#define RT_MUTEX_HAS_WAITERS	1UL

/* owner 포인터에서 하위 플래그 비트를 마스킹해 순수 task_struct 포인터만 추출 */
static inline struct task_struct *rt_mutex_owner(struct rt_mutex_base *lock)
{
	unsigned long owner = (unsigned long) READ_ONCE(lock->owner);

	return (struct task_struct *) (owner & ~RT_MUTEX_HAS_WAITERS);
}
#endif
extern void rt_mutex_base_init(struct rt_mutex_base *rtb);

/**
 * The rt_mutex structure
 *
 * @wait_lock:	spinlock to protect the structure
 * @waiters:	rbtree root to enqueue waiters in priority order;
 *              caches top-waiter (leftmost node).
 * @owner:	the mutex owner
 */
/*
 * 공개 rt_mutex 래퍼 구조체.
 * 실제 락·PI 동작은 모두 내부의 rt_mutex_base가 담당하며,
 * spinlock_t(PREEMPT_RT)는 dep_map을 spinlock 측에 따로 두므로 rt_mutex_base만 직접 내장한다.
 */
struct rt_mutex {
	struct rt_mutex_base	rtmutex;
#ifdef CONFIG_DEBUG_LOCK_ALLOC
	struct lockdep_map	dep_map;
#endif
};

struct rt_mutex_waiter;
struct hrtimer_sleeper;

#ifdef CONFIG_DEBUG_RT_MUTEXES
extern void rt_mutex_debug_task_free(struct task_struct *tsk);
#else
static inline void rt_mutex_debug_task_free(struct task_struct *tsk) { }
#endif

#define rt_mutex_init(mutex) \
do { \
	static struct lock_class_key __key; \
	__rt_mutex_init(mutex, __func__, &__key); \
} while (0)

#ifdef CONFIG_DEBUG_LOCK_ALLOC
#define __DEP_MAP_RT_MUTEX_INITIALIZER(mutexname)	\
	.dep_map = {					\
		.name = #mutexname,			\
		.wait_type_inner = LD_WAIT_SLEEP,	\
	}
#else
#define __DEP_MAP_RT_MUTEX_INITIALIZER(mutexname)
#endif

#define __RT_MUTEX_INITIALIZER(mutexname)				\
{									\
	.rtmutex = __RT_MUTEX_BASE_INITIALIZER(mutexname.rtmutex),	\
	__DEP_MAP_RT_MUTEX_INITIALIZER(mutexname)			\
}

#define DEFINE_RT_MUTEX(mutexname) \
	struct rt_mutex mutexname = __RT_MUTEX_INITIALIZER(mutexname)

extern void __rt_mutex_init(struct rt_mutex *lock, const char *name, struct lock_class_key *key);

#ifdef CONFIG_DEBUG_LOCK_ALLOC
extern void rt_mutex_lock_nested(struct rt_mutex *lock, unsigned int subclass);
extern void _rt_mutex_lock_nest_lock(struct rt_mutex *lock, struct lockdep_map *nest_lock);
#define rt_mutex_lock(lock) rt_mutex_lock_nested(lock, 0)
#define rt_mutex_lock_nest_lock(lock, nest_lock)			\
	do {								\
		typecheck(struct lockdep_map *, &(nest_lock)->dep_map);	\
		_rt_mutex_lock_nest_lock(lock, &(nest_lock)->dep_map);	\
	} while (0)

#else
extern void rt_mutex_lock(struct rt_mutex *lock);
#define rt_mutex_lock_nested(lock, subclass) rt_mutex_lock(lock)
#define rt_mutex_lock_nest_lock(lock, nest_lock) rt_mutex_lock(lock)
#endif

extern int rt_mutex_lock_interruptible(struct rt_mutex *lock);
extern int rt_mutex_lock_killable(struct rt_mutex *lock);
extern int rt_mutex_trylock(struct rt_mutex *lock);

extern void rt_mutex_unlock(struct rt_mutex *lock);

#endif
