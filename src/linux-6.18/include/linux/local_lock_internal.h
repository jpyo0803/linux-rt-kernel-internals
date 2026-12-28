/* SPDX-License-Identifier: GPL-2.0 */
/*
 * =============================================================================
 * [Linux 6.18 LTS 분석] include/linux/local_lock_internal.h
 * =============================================================================
 * per-CPU 자료구조 보호를 위한 local_lock_t의 Non-RT vs PREEMPT_RT 이중 구현.
 *
 * 도입 배경:
 *   기존 커널은 per-CPU 변수(SLUB 캐시, 네트워크 큐 등)를 보호하기 위해
 *   preempt_disable()이나 local_irq_disable()을 직접 호출했다. 그러나 이는
 *   단일 per-CPU 자료구조를 보호하려다 CPU 전체의 선점과 하드웨어 인터럽트를
 *   전면 차단하는 과도한 부작용을 낳는다.
 *
 *   local_lock_t는 보호 대상을 자료구조 단위로 명시하여:
 *     - Non-RT:     기존과 동일한 preempt_disable() / local_irq_save()로 치환 (오버헤드 0)
 *     - PREEMPT_RT: per-CPU spinlock_t(rt_mutex_base)로 치환 -> 선점 허용 + PI 지원
 * =============================================================================
 */
#ifndef _LINUX_LOCAL_LOCK_H
# error "Do not include directly, include linux/local_lock.h"
#endif

#include <linux/percpu-defs.h>
#include <linux/lockdep.h>

#ifndef CONFIG_PREEMPT_RT

/*
 * [Non-RT 경로]
 * CONFIG_DEBUG_LOCK_ALLOC=n 이면 크기 0인 빈 구조체로 컴파일된다.
 * 즉 일반 커널에서는 메모리·런타임 오버헤드가 전혀 없으며, lockdep 활성 시에만
 * per-CPU 락 순서 검증용 메타데이터(dep_map, owner)가 추가된다.
 */
typedef struct {
#ifdef CONFIG_DEBUG_LOCK_ALLOC
	struct lockdep_map	dep_map;
	struct task_struct	*owner;
#endif
} local_lock_t;

/* local_trylock() and local_trylock_irqsave() only work with local_trylock_t */
typedef struct {
#ifdef CONFIG_DEBUG_LOCK_ALLOC
	struct lockdep_map	dep_map;
	struct task_struct	*owner;
#endif
	u8		acquired;
} local_trylock_t;

#ifdef CONFIG_DEBUG_LOCK_ALLOC
# define LOCAL_LOCK_DEBUG_INIT(lockname)		\
	.dep_map = {					\
		.name = #lockname,			\
		.wait_type_inner = LD_WAIT_CONFIG,	\
		.lock_type = LD_LOCK_PERCPU,		\
	},						\
	.owner = NULL,

# define LOCAL_TRYLOCK_DEBUG_INIT(lockname)		\
	LOCAL_LOCK_DEBUG_INIT(lockname)

static inline void local_lock_acquire(local_lock_t *l)
{
	lock_map_acquire(&l->dep_map);
	DEBUG_LOCKS_WARN_ON(l->owner);
	l->owner = current;
}

static inline void local_trylock_acquire(local_lock_t *l)
{
	lock_map_acquire_try(&l->dep_map);
	DEBUG_LOCKS_WARN_ON(l->owner);
	l->owner = current;
}

static inline void local_lock_release(local_lock_t *l)
{
	DEBUG_LOCKS_WARN_ON(l->owner != current);
	l->owner = NULL;
	lock_map_release(&l->dep_map);
}

static inline void local_lock_debug_init(local_lock_t *l)
{
	l->owner = NULL;
}
#else /* CONFIG_DEBUG_LOCK_ALLOC */
# define LOCAL_LOCK_DEBUG_INIT(lockname)
# define LOCAL_TRYLOCK_DEBUG_INIT(lockname)
static inline void local_lock_acquire(local_lock_t *l) { }
static inline void local_trylock_acquire(local_lock_t *l) { }
static inline void local_lock_release(local_lock_t *l) { }
static inline void local_lock_debug_init(local_lock_t *l) { }
#endif /* !CONFIG_DEBUG_LOCK_ALLOC */

#define INIT_LOCAL_LOCK(lockname)	{ LOCAL_LOCK_DEBUG_INIT(lockname) }
#define INIT_LOCAL_TRYLOCK(lockname)	{ LOCAL_TRYLOCK_DEBUG_INIT(lockname) }

#define __local_lock_init(lock)					\
do {								\
	static struct lock_class_key __key;			\
								\
	debug_check_no_locks_freed((void *)lock, sizeof(*lock));\
	lockdep_init_map_type(&(lock)->dep_map, #lock, &__key,  \
			      0, LD_WAIT_CONFIG, LD_WAIT_INV,	\
			      LD_LOCK_PERCPU);			\
	local_lock_debug_init(lock);				\
} while (0)

#define __local_trylock_init(lock) __local_lock_init((local_lock_t *)lock)

#define __spinlock_nested_bh_init(lock)				\
do {								\
	static struct lock_class_key __key;			\
								\
	debug_check_no_locks_freed((void *)lock, sizeof(*lock));\
	lockdep_init_map_type(&(lock)->dep_map, #lock, &__key,  \
			      0, LD_WAIT_CONFIG, LD_WAIT_INV,	\
			      LD_LOCK_NORMAL);			\
	local_lock_debug_init(lock);				\
} while (0)

#define __local_lock_acquire(lock)					\
	do {								\
		local_trylock_t *tl;					\
		local_lock_t *l;					\
									\
		l = (local_lock_t *)(lock);				\
		tl = (local_trylock_t *)l;				\
		_Generic((lock),					\
			local_trylock_t *: ({				\
				lockdep_assert(tl->acquired == 0);	\
				WRITE_ONCE(tl->acquired, 1);		\
			}),						\
			local_lock_t *: (void)0);			\
		local_lock_acquire(l);					\
	} while (0)

/* Non-RT: preempt_disable() / local_irq_disable() / local_irq_save()로 직접 매핑 */
#define __local_lock(lock)					\
	do {							\
		preempt_disable();				\
		__local_lock_acquire(lock);			\
	} while (0)

#define __local_lock_irq(lock)					\
	do {							\
		local_irq_disable();				\
		__local_lock_acquire(lock);			\
	} while (0)

#define __local_lock_irqsave(lock, flags)			\
	do {							\
		local_irq_save(flags);				\
		__local_lock_acquire(lock);			\
	} while (0)

#define __local_trylock(lock)					\
	({							\
		local_trylock_t *tl;				\
								\
		preempt_disable();				\
		tl = (lock);					\
		if (READ_ONCE(tl->acquired)) {			\
			preempt_enable();			\
			tl = NULL;				\
		} else {					\
			WRITE_ONCE(tl->acquired, 1);		\
			local_trylock_acquire(			\
				(local_lock_t *)tl);		\
		}						\
		!!tl;						\
	})

#define __local_trylock_irqsave(lock, flags)			\
	({							\
		local_trylock_t *tl;				\
								\
		local_irq_save(flags);				\
		tl = (lock);					\
		if (READ_ONCE(tl->acquired)) {			\
			local_irq_restore(flags);		\
			tl = NULL;				\
		} else {					\
			WRITE_ONCE(tl->acquired, 1);		\
			local_trylock_acquire(			\
				(local_lock_t *)tl);		\
		}						\
		!!tl;						\
	})

/* preemption or migration must be disabled before calling __local_lock_is_locked */
#define __local_lock_is_locked(lock) READ_ONCE(this_cpu_ptr(lock)->acquired)

#define __local_lock_release(lock)					\
	do {								\
		local_trylock_t *tl;					\
		local_lock_t *l;					\
									\
		l = (local_lock_t *)(lock);				\
		tl = (local_trylock_t *)l;				\
		local_lock_release(l);					\
		_Generic((lock),					\
			local_trylock_t *: ({				\
				lockdep_assert(tl->acquired == 1);	\
				WRITE_ONCE(tl->acquired, 0);		\
			}),						\
			local_lock_t *: (void)0);			\
	} while (0)

#define __local_unlock(lock)					\
	do {							\
		__local_lock_release(lock);			\
		preempt_enable();				\
	} while (0)

#define __local_unlock_irq(lock)				\
	do {							\
		__local_lock_release(lock);			\
		local_irq_enable();				\
	} while (0)

#define __local_unlock_irqrestore(lock, flags)			\
	do {							\
		__local_lock_release(lock);			\
		local_irq_restore(flags);			\
	} while (0)

#define __local_lock_nested_bh(lock)				\
	do {							\
		lockdep_assert_in_softirq();			\
		local_lock_acquire((lock));			\
	} while (0)

#define __local_unlock_nested_bh(lock)				\
	local_lock_release((lock))

#else /* !CONFIG_PREEMPT_RT */

/*
 * [PREEMPT_RT 경로]
 * local_lock_t가 per-CPU spinlock_t(= struct rt_mutex_base)로 매핑된다.
 *
 * - preempt_disable()이나 local_irq_disable() 대신 migrate_disable() + spin_lock() 사용
 * - 해당 per-CPU 자료구조에 접근하는 태스크끼리만 직렬화하고, 무관한 RT 태스크의
 *   선점과 하드웨어 인터럽트 수신은 그대로 허용한다.
 * - 동일 CPU의 다른 태스크가 같은 local_lock에 경합하면 rt_mutex 기반 PI로 역전을 방지한다.
 */
/*
 * On PREEMPT_RT local_lock maps to a per CPU spinlock, which protects the
 * critical section while staying preemptible.
 */
typedef spinlock_t local_lock_t;
typedef spinlock_t local_trylock_t;

#define INIT_LOCAL_LOCK(lockname) __LOCAL_SPIN_LOCK_UNLOCKED((lockname))
#define INIT_LOCAL_TRYLOCK(lockname) __LOCAL_SPIN_LOCK_UNLOCKED((lockname))

#define __local_lock_init(l)					\
	do {							\
		local_spin_lock_init((l));			\
	} while (0)

#define __local_trylock_init(l)			__local_lock_init(l)

/*
 * 선점은 허용하되 현재 CPU의 per-CPU 락 포인터가 이동 중에 바뀌지 않도록
 * spin_lock() 진입 전에 먼저 migrate_disable()로 CPU를 고정한다.
 */
#define __local_lock(__lock)					\
	do {							\
		migrate_disable();				\
		spin_lock((__lock));				\
	} while (0)

/* IRQ 변형 역시 하드웨어 인터럽트를 끄지 않고 일반 __local_lock()으로 매핑 */
#define __local_lock_irq(lock)			__local_lock(lock)

#define __local_lock_irqsave(lock, flags)			\
	do {							\
		typecheck(unsigned long, flags);		\
		flags = 0;					\
		__local_lock(lock);				\
	} while (0)

/* 획득의 역순: per-CPU spinlock(rt_mutex) 해제 후 CPU 이동 재허용 */
#define __local_unlock(__lock)					\
	do {							\
		spin_unlock((__lock));				\
		migrate_enable();				\
	} while (0)

#define __local_unlock_irq(lock)		__local_unlock(lock)

#define __local_unlock_irqrestore(lock, flags)	__local_unlock(lock)

/* 이미 SoftIRQ(BH 비활성화) 구간 내부에서 중첩 획득할 때는 추가 migrate_disable 불필요 */
#define __local_lock_nested_bh(lock)				\
do {								\
	lockdep_assert_in_softirq_func();			\
	spin_lock((lock));					\
} while (0)

#define __local_unlock_nested_bh(lock)				\
do {								\
	spin_unlock((lock));					\
} while (0)

/*
 * PREEMPT_RT의 local_trylock은 내부적으로 rt_mutex 기반 spin_trylock을 호출하므로
 * NMI나 진짜 hardirq 컨텍스트에서는 안전하게 실패(0)를 반환하도록 방어한다.
 */
#define __local_trylock(lock)					\
	({							\
		int __locked;					\
								\
		if (in_nmi() | in_hardirq()) {			\
			__locked = 0;				\
		} else {					\
			migrate_disable();			\
			__locked = spin_trylock((lock));	\
			if (!__locked)				\
				migrate_enable();		\
		}						\
		__locked;					\
	})

#define __local_trylock_irqsave(lock, flags)			\
	({							\
		typecheck(unsigned long, flags);		\
		flags = 0;					\
		__local_trylock(lock);				\
	})

/* migration must be disabled before calling __local_lock_is_locked */
#define __local_lock_is_locked(__lock)					\
	(rt_mutex_owner(&this_cpu_ptr(__lock)->lock) == current)

#endif /* CONFIG_PREEMPT_RT */
