// SPDX-License-Identifier: GPL-2.0-only
#ifndef __LINUX_SPINLOCK_RT_H
#define __LINUX_SPINLOCK_RT_H

/*
 * =============================================================================
 * [Linux 6.18 LTS 분석] include/linux/spinlock_rt.h
 * =============================================================================
 * CONFIG_PREEMPT_RT=y 일 때 spinlock.h가 포함하는 RT 전용 API 매핑 헤더.
 *
 * 핵심 포인트:
 *   1. spin_lock() / spin_unlock()이 rt_spin_lock() / rt_spin_unlock()으로 매핑된다.
 *   2. spin_lock_irq() / spin_lock_irqsave()는 실제로 하드웨어 IRQ를 비활성화하지 않는다.
 *      PREEMPT_RT에서는 대부분의 IRQ 핸들러가 커널 스레드(Threaded IRQ)로 실행되므로,
 *      로컬 CPU 인터럽트를 막아 결정론적 지연을 악화시킬 필요 없이 rt_spin_lock()만으로
 *      상호 배제가 성립한다. (진짜 hardirq에서 쓰는 락은 raw_spinlock_t 사용 필수)
 * =============================================================================
 */

#ifndef __LINUX_INSIDE_SPINLOCK_H
#error Do not include directly. Use spinlock.h
#endif

#ifdef CONFIG_DEBUG_LOCK_ALLOC
extern void __rt_spin_lock_init(spinlock_t *lock, const char *name,
				struct lock_class_key *key, bool percpu);
#else
static inline void __rt_spin_lock_init(spinlock_t *lock, const char *name,
				struct lock_class_key *key, bool percpu)
{
}
#endif

#define __spin_lock_init(slock, name, key, percpu)		\
do {								\
	rt_mutex_base_init(&(slock)->lock);			\
	__rt_spin_lock_init(slock, name, key, percpu);		\
} while (0)

#define _spin_lock_init(slock, percpu)				\
do {								\
	static struct lock_class_key __key;			\
	__spin_lock_init(slock, #slock, &__key, percpu);	\
} while (0)

#define spin_lock_init(slock)		_spin_lock_init(slock, false)
#define local_spin_lock_init(slock)	_spin_lock_init(slock, true)

extern void rt_spin_lock(spinlock_t *lock) __acquires(lock);
extern void rt_spin_lock_nested(spinlock_t *lock, int subclass)	__acquires(lock);
extern void rt_spin_lock_nest_lock(spinlock_t *lock, struct lockdep_map *nest_lock) __acquires(lock);
extern void rt_spin_unlock(spinlock_t *lock)	__releases(lock);
extern void rt_spin_lock_unlock(spinlock_t *lock);
extern int rt_spin_trylock_bh(spinlock_t *lock);
extern int rt_spin_trylock(spinlock_t *lock);

static __always_inline void spin_lock(spinlock_t *lock)
{
	rt_spin_lock(lock);
}

#ifdef CONFIG_LOCKDEP
# define __spin_lock_nested(lock, subclass)				\
	rt_spin_lock_nested(lock, subclass)

# define __spin_lock_nest_lock(lock, nest_lock)				\
	do {								\
		typecheck(struct lockdep_map *, &(nest_lock)->dep_map);	\
		rt_spin_lock_nest_lock(lock, &(nest_lock)->dep_map);	\
	} while (0)
# define __spin_lock_irqsave_nested(lock, flags, subclass)	\
	do {							\
		typecheck(unsigned long, flags);		\
		flags = 0;					\
		__spin_lock_nested(lock, subclass);		\
	} while (0)

#else
 /*
  * Always evaluate the 'subclass' argument to avoid that the compiler
  * warns about set-but-not-used variables when building with
  * CONFIG_DEBUG_LOCK_ALLOC=n and with W=1.
  */
# define __spin_lock_nested(lock, subclass)	spin_lock(((void)(subclass), (lock)))
# define __spin_lock_nest_lock(lock, subclass)	spin_lock(((void)(subclass), (lock)))
# define __spin_lock_irqsave_nested(lock, flags, subclass)	\
	spin_lock_irqsave(((void)(subclass), (lock)), flags)
#endif

#define spin_lock_nested(lock, subclass)		\
	__spin_lock_nested(lock, subclass)

#define spin_lock_nest_lock(lock, nest_lock)		\
	__spin_lock_nest_lock(lock, nest_lock)

#define spin_lock_irqsave_nested(lock, flags, subclass)	\
	__spin_lock_irqsave_nested(lock, flags, subclass)

/*
 * BH(SoftIRQ) 변형: local_bh_disable() 후 rt_spin_lock()을 획득한다.
 * PREEMPT_RT에서는 BH 비활성화 구간도 선점·슬립이 가능하므로 이 조합이 합법적이다.
 */
static __always_inline void spin_lock_bh(spinlock_t *lock)
{
	/* Investigate: Drop bh when blocking ? */
	local_bh_disable(); // preempt_count 대신 current->softirq_disable_cnt를 증가시켜 선점을 막지 않음
	rt_spin_lock(lock); // 잠들 수 있는 spin_lock
}

/*
 * IRQ 변형: 하드웨어 인터럽트를 비활성화(local_irq_disable)하지 않는다.
 * Forced Threaded IRQ 모델에 따라 일반 드라이버 인터럽트 핸들러도 스레드 컨텍스트에서
 * 실행되므로, 인터럽트 차단에 따른 worst-case IRQ latency 증가를 방지한다.
 */
static __always_inline void spin_lock_irq(spinlock_t *lock)
{
	// local_irq_disable();  <- 제거
	// preempt_disable();    <- 제거
	rt_spin_lock(lock);
}

/*
 * spin_lock_irqsave() 역시 인터럽트 플래그를 실제로 저장/차단하지 않고
 * 컴파일러 경고 방지용으로 flags = 0만 대입한 뒤 일반 spin_lock()을 호출한다.
 * 여기서 spin_lock은 내부적으로 rt_mutex_base 사용.
 */
#define spin_lock_irqsave(lock, flags)			 \
	do {						 \
		typecheck(unsigned long, flags);	 \
		flags = 0;				 \
		spin_lock(lock);			 \
	} while (0)

static __always_inline void spin_unlock(spinlock_t *lock)
{
	rt_spin_unlock(lock);
}

static __always_inline void spin_unlock_bh(spinlock_t *lock)
{
	rt_spin_unlock(lock);
	local_bh_enable();
}

/* spin_lock_irq / spin_lock_irqsave와 대칭: 인터럽트 복원 없이 rt_spin_unlock()만 수행 */
static __always_inline void spin_unlock_irq(spinlock_t *lock)
{
	rt_spin_unlock(lock);
}

static __always_inline void spin_unlock_irqrestore(spinlock_t *lock,
						   unsigned long flags)
{
	rt_spin_unlock(lock);
}

#define spin_trylock(lock)				\
	__cond_lock(lock, rt_spin_trylock(lock))

#define spin_trylock_bh(lock)				\
	__cond_lock(lock, rt_spin_trylock_bh(lock))

#define spin_trylock_irq(lock)				\
	__cond_lock(lock, rt_spin_trylock(lock))

#define spin_trylock_irqsave(lock, flags)		\
({							\
	int __locked;					\
							\
	typecheck(unsigned long, flags);		\
	flags = 0;					\
	__locked = spin_trylock(lock);			\
	__locked;					\
})

/* RT 락은 보유 중에도 선점 가능하므로 lock-break용 경합 체크(spin_is_contended)가 불필요 */
#define spin_is_contended(lock)		(((void)(lock), 0))

/* rt_mutex_base의 owner 포인터가 설정되어 있는지 검사 */
static inline int spin_is_locked(spinlock_t *lock)
{
	return rt_mutex_base_is_locked(&lock->lock);
}

#define assert_spin_locked(lock) BUG_ON(!spin_is_locked(lock))

#include <linux/rwlock_rt.h>

#endif
