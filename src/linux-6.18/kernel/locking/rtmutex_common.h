/* SPDX-License-Identifier: GPL-2.0 */
/*
 * RT Mutexes: blocking mutual exclusion locks with PI support
 *
 * started by Ingo Molnar and Thomas Gleixner:
 *
 *  Copyright (C) 2004-2006 Red Hat, Inc., Ingo Molnar <mingo@redhat.com>
 *  Copyright (C) 2006, Timesys Corp., Thomas Gleixner <tglx@timesys.com>
 *
 * This file contains the private data structure and API definitions.
 */

/*
 * =============================================================================
 * [Linux 6.18 LTS 분석] kernel/locking/rtmutex_common.h
 * =============================================================================
 * rt_mutex 내부에서 대기자(waiter)와 PI 트리를 관리하기 위한 비공개 자료구조 정의.
 *
 * 핵심 설계는 이중 RB-tree 구조다:
 *   1. lock->waiters  (waiter->tree 연결): 특정 락 하나를 기다리는 대기자들 중
 *      최고 우선순위 대기자(top waiter)를 O(1)에 찾기 위한 트리.
 *   2. owner->pi_waiters (waiter->pi_tree 연결): 특정 태스크(owner)가 보유 중인
 *      여러 락 각각의 top waiter들만 모아둔 트리. owner가 상속받아야 할 최종
 *      최고 우선순위를 O(1)에 계산할 수 있다.
 * =============================================================================
 */

#ifndef __KERNEL_RTMUTEX_COMMON_H
#define __KERNEL_RTMUTEX_COMMON_H

#include <linux/debug_locks.h>
#include <linux/rtmutex.h>
#include <linux/sched/wake_q.h>


/*
 * This is a helper for the struct rt_mutex_waiter below. A waiter goes in two
 * separate trees and they need their own copy of the sort keys because of
 * different locking requirements.
 *
 * @entry:		rbtree node to enqueue into the waiters tree
 * @prio:		Priority of the waiter
 * @deadline:		Deadline of the waiter if applicable
 *
 * See rt_waiter_node_less() and waiter_*_prio().
 */
/*
 * RB-tree 정렬 키 복사본을 담는 보조 노드.
 * waiter 하나가 lock->waiters(wait_lock 보호)와 owner->pi_waiters(pi_lock 보호)
 * 두 트리에 동시에 속하므로, 서로 다른 락 아래서 안전하게 정렬 키를 유지하기 위해
 * 각 트리마다 prio/deadline 복사본을 별도로 가진다.
 */
struct rt_waiter_node {
	struct rb_node	entry;		/* RB-tree 연결 노드 */
	int		prio;		/* 대기자 우선순위 (작을수록 높은 우선순위) */
	u64		deadline;	/* SCHED_DEADLINE 태스크인 경우 마감시한 비교 키 */
};

/*
 * This is the control structure for tasks blocked on a rt_mutex,
 * which is allocated on the kernel stack on of the blocked task.
 *
 * @tree:		node to enqueue into the mutex waiters tree
 * @pi_tree:		node to enqueue into the mutex owner waiters tree
 * @task:		task reference to the blocked task
 * @lock:		Pointer to the rt_mutex on which the waiter blocks
 * @wake_state:		Wakeup state to use (TASK_NORMAL or TASK_RTLOCK_WAIT)
 * @ww_ctx:		WW context pointer
 *
 * @tree is ordered by @lock->wait_lock
 * @pi_tree is ordered by rt_mutex_owner(@lock)->pi_lock
 */
/*
 * [rt_mutex_waiter — 블로킹된 태스크의 커널 스택에 할당되는 대기자 노드]
 * - tree:       lock->waiters RB-tree에 연결되는 노드 (lock->wait_lock 보호)
 * - pi_tree:    owner->pi_waiters RB-tree에 연결되는 노드 (owner->pi_lock 보호).
 *               해당 락의 top waiter일 때만 owner->pi_waiters에 등록된다.
 * - task:       대기 중인 태스크 포인터
 * - lock:       대기 대상 rt_mutex_base 포인터
 * - wake_state: 일반 rt_mutex는 TASK_NORMAL, PREEMPT_RT spinlock은 TASK_RTLOCK_WAIT
 */
struct rt_mutex_waiter {
	struct rt_waiter_node	tree;		/* lock->waiters 트리 소속 노드 (lock->wait_lock 보호) */
	struct rt_waiter_node	pi_tree;	/* owner->pi_waiters 트리 소속 노드 (owner->pi_lock 보호) */
	struct task_struct	*task;		/* 이 대기표를 생성하고 블로킹된 태스크 */
	struct rt_mutex_base	*lock;		/* 대기 대상 rt_mutex_base */
	unsigned int		wake_state;	/* 깨울 때 매칭할 상태 (TASK_NORMAL 또는 TASK_RTLOCK_WAIT) */
	struct ww_acquire_ctx	*ww_ctx;	/* wound-wait mutex 사용 시 컨텍스트 */
};

/**
 * struct rt_wake_q_head - Wrapper around regular wake_q_head to support
 *			   "sleeping" spinlocks on RT
 * @head:		The regular wake_q_head for sleeping lock variants
 * @rtlock_task:	Task pointer for RT lock (spin/rwlock) wakeups
 */
/*
 * wait_lock 해제 이후 대기자를 깨우기 위한 지연 wakeup 큐.
 * 일반 rt_mutex 대기자는 wake_q_head(TASK_NORMAL)에 적재하고,
 * PREEMPT_RT spinlock/rwlock 대기자는 saved_state를 건드리지 않고 TASK_RTLOCK_WAIT만
 * 깨워야 하므로 rtlock_task 슬롯으로 분리해 보관한다.
 */
struct rt_wake_q_head {
	struct wake_q_head	head;
	struct task_struct	*rtlock_task;
};

#define DEFINE_RT_WAKE_Q(name)						\
	struct rt_wake_q_head name = {					\
		.head		= WAKE_Q_HEAD_INITIALIZER(name.head),	\
		.rtlock_task	= NULL,					\
	}

/*
 * PI-futex support (proxy locking functions, etc.):
 */
extern void rt_mutex_init_proxy_locked(struct rt_mutex_base *lock,
				       struct task_struct *proxy_owner);
extern void rt_mutex_proxy_unlock(struct rt_mutex_base *lock);
extern int __rt_mutex_start_proxy_lock(struct rt_mutex_base *lock,
				     struct rt_mutex_waiter *waiter,
				     struct task_struct *task,
				     struct wake_q_head *);
extern int rt_mutex_start_proxy_lock(struct rt_mutex_base *lock,
				     struct rt_mutex_waiter *waiter,
				     struct task_struct *task);
extern int rt_mutex_wait_proxy_lock(struct rt_mutex_base *lock,
			       struct hrtimer_sleeper *to,
			       struct rt_mutex_waiter *waiter);
extern bool rt_mutex_cleanup_proxy_lock(struct rt_mutex_base *lock,
				 struct rt_mutex_waiter *waiter);

extern int rt_mutex_futex_trylock(struct rt_mutex_base *l);
extern int __rt_mutex_futex_trylock(struct rt_mutex_base *l);

extern void rt_mutex_futex_unlock(struct rt_mutex_base *lock);
extern bool __rt_mutex_futex_unlock(struct rt_mutex_base *lock,
				struct rt_wake_q_head *wqh);

extern void rt_mutex_postunlock(struct rt_wake_q_head *wqh);

/*
 * Must be guarded because this header is included from rcu/tree_plugin.h
 * unconditionally.
 */
#ifdef CONFIG_RT_MUTEXES
static inline int rt_mutex_has_waiters(struct rt_mutex_base *lock)
{
	return !RB_EMPTY_ROOT(&lock->waiters.rb_root);
}

/*
 * Lockless speculative check whether @waiter is still the top waiter on
 * @lock. This is solely comparing pointers and not derefencing the
 * leftmost entry which might be about to vanish.
 */
static inline bool rt_mutex_waiter_is_top_waiter(struct rt_mutex_base *lock,
						 struct rt_mutex_waiter *waiter)
{
	struct rb_node *leftmost = rb_first_cached(&lock->waiters);

	return rb_entry(leftmost, struct rt_mutex_waiter, tree.entry) == waiter;
}

/* lock->waiters 트리에서 가장 우선순위가 높은 1등 대기자(leftmost)를 O(1)에 반환 */
static inline struct rt_mutex_waiter *rt_mutex_top_waiter(struct rt_mutex_base *lock)
{
	struct rb_node *leftmost = rb_first_cached(&lock->waiters);
	struct rt_mutex_waiter *w = NULL;

	lockdep_assert_held(&lock->wait_lock);

	if (leftmost) {
		w = rb_entry(leftmost, struct rt_mutex_waiter, tree.entry);
		BUG_ON(w->lock != lock);
	}
	return w;
}

static inline int task_has_pi_waiters(struct task_struct *p)
{
	return !RB_EMPTY_ROOT(&p->pi_waiters.rb_root);
}

/* 태스크 p가 보유한 모든 락의 top waiter들 중 최고 우선순위 대기자(PI 기부자)를 O(1)에 반환 */
static inline struct rt_mutex_waiter *task_top_pi_waiter(struct task_struct *p)
{
	lockdep_assert_held(&p->pi_lock);

	return rb_entry(p->pi_waiters.rb_leftmost, struct rt_mutex_waiter,
			pi_tree.entry);
}

/*
 * Constants for rt mutex functions which have a selectable deadlock
 * detection.
 *
 * RT_MUTEX_MIN_CHAINWALK:	Stops the lock chain walk when there are
 *				no further PI adjustments to be made.
 *
 * RT_MUTEX_FULL_CHAINWALK:	Invoke deadlock detection with a full
 *				walk of the lock chain.
 */
/*
 * PI 체인 순회 깊이 정책:
 * - RT_MUTEX_MIN_CHAINWALK: 더 이상 우선순위 변경이 불필요한 지점에서 즉시 순회 종료 (RT spinlock 기본값)
 * - RT_MUTEX_FULL_CHAINWALK: 우선순위 변경이 없더라도 데드락 검사를 위해 체인 끝까지 순회 (PI-futex 등)
 */
enum rtmutex_chainwalk {
	RT_MUTEX_MIN_CHAINWALK,
	RT_MUTEX_FULL_CHAINWALK,
};

static inline void __rt_mutex_base_init(struct rt_mutex_base *lock)
{
	raw_spin_lock_init(&lock->wait_lock);
	lock->waiters = RB_ROOT_CACHED;
	lock->owner = NULL;
}

/* Debug functions */
static inline void debug_rt_mutex_unlock(struct rt_mutex_base *lock)
{
	if (IS_ENABLED(CONFIG_DEBUG_RT_MUTEXES))
		DEBUG_LOCKS_WARN_ON(rt_mutex_owner(lock) != current);
}

static inline void debug_rt_mutex_proxy_unlock(struct rt_mutex_base *lock)
{
	if (IS_ENABLED(CONFIG_DEBUG_RT_MUTEXES))
		DEBUG_LOCKS_WARN_ON(!rt_mutex_owner(lock));
}

static inline void debug_rt_mutex_init_waiter(struct rt_mutex_waiter *waiter)
{
	if (IS_ENABLED(CONFIG_DEBUG_RT_MUTEXES))
		memset(waiter, 0x11, sizeof(*waiter));
}

static inline void debug_rt_mutex_free_waiter(struct rt_mutex_waiter *waiter)
{
	if (IS_ENABLED(CONFIG_DEBUG_RT_MUTEXES))
		memset(waiter, 0x22, sizeof(*waiter));
}

/* 일반 rt_mutex 대기자 초기화 (wake_state = TASK_NORMAL) */
static inline void rt_mutex_init_waiter(struct rt_mutex_waiter *waiter)
{
	debug_rt_mutex_init_waiter(waiter);
	RB_CLEAR_NODE(&waiter->pi_tree.entry);
	RB_CLEAR_NODE(&waiter->tree.entry);
	waiter->wake_state = TASK_NORMAL;
	waiter->task = NULL;
}

/* PREEMPT_RT spinlock/rwlock 전용 대기자 초기화 (상태 보존을 위해 TASK_RTLOCK_WAIT 사용) */
static inline void rt_mutex_init_rtlock_waiter(struct rt_mutex_waiter *waiter)
{
	rt_mutex_init_waiter(waiter);
	waiter->wake_state = TASK_RTLOCK_WAIT;
}

#else /* CONFIG_RT_MUTEXES */
/* Used in rcu/tree_plugin.h */
static inline struct task_struct *rt_mutex_owner(struct rt_mutex_base *lock)
{
	return NULL;
}
#endif  /* !CONFIG_RT_MUTEXES */

#endif
