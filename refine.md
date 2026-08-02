# xv6 Slab Allocator + MLFQ Scheduler Implementation Plan

## Context

This is for the user's resume project: extending xv6 beyond standard MIT 6.S081 labs with two kernel features — **Slab 内存分配器** and **MLFQ 多级反馈队列调度器**. The goal is to have concrete, interview-worthy kernel code that distinguishes them from other candidates who only completed the standard labs.

**Repository**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\` (branch: `riscv`, clean upstream xv6-riscv)

**Recommendation**: Start from the clean `xv6-riscv` repo rather than the lab repo (`MIT6.S081-2020fall`), because:
- Lab branches have lab-specific scaffolding and test code that may conflict
- Clean base makes these extensions clearly the user's own work
- Create a new branch `slab-mlfq` from `riscv`

---

## Part 1: Slab Allocator

### Step 1.1 — Create `kernel/slab.h`

New file. Define the slab cache structure:

```c
#ifndef SLAB_H
#define SLAB_H

#include "spinlock.h"

#define SLAB_NAME_MAX 16
#define NSIZECLASS    7   // 32, 64, 128, 256, 512, 1024, 2048

struct slab_cache {
  struct spinlock lock;
  int obj_size;           // size of each object in bytes
  int objs_per_slab;      // objects per 4KB page (PGSIZE / obj_size)
  void *freelist;         // head of embedded free list
  int allocated;          // stats: currently allocated count
  int total;              // stats: total objects ever sliced
  char name[SLAB_NAME_MAX];
};

void            slabinit(void);
void            slab_cache_init(struct slab_cache *sc, int obj_size, const char *name);
void           *slab_alloc(struct slab_cache *sc);
void            slab_free(struct slab_cache *sc, void *obj);
void           *kmalloc(int size);
void            kfree_sized(void *ptr, int size);
void            slabinfo(void);

#endif
```

### Step 1.2 — Create `kernel/slab.c`

New file. Full implementation:

```c
#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "riscv.h"
#include "defs.h"
#include "slab.h"

// Embedded free list node — stored inside free objects themselves (first 8 bytes).
// No extra metadata overhead.
struct slab_node {
  struct slab_node *next;
};

// Generic size-class caches for kmalloc/kfree_sized.
static int size_classes[NSIZECLASS] = { 32, 64, 128, 256, 512, 1024, 2048 };
static struct slab_cache size_caches[NSIZECLASS];

void
slabinit(void)
{
  char name[SLAB_NAME_MAX];
  for(int i = 0; i < NSIZECLASS; i++){
    snprintf(name, sizeof(name), "size-%d", size_classes[i]);
    slab_cache_init(&size_caches[i], size_classes[i], name);
  }
}

void
slab_cache_init(struct slab_cache *sc, int obj_size, const char *name)
{
  // Minimum object size must hold a pointer (for embedded free list).
  if(obj_size < (int)sizeof(struct slab_node))
    obj_size = sizeof(struct slab_node);

  initlock(&sc->lock, "slab");
  sc->obj_size = obj_size;
  sc->objs_per_slab = PGSIZE / obj_size;
  sc->freelist = 0;
  sc->allocated = 0;
  sc->total = 0;
  // Copy name.
  for(int i = 0; i < SLAB_NAME_MAX - 1 && name[i]; i++)
    sc->name[i] = name[i];
}

// Grow the cache by one page: kalloc a 4KB page, slice into objects,
// chain them onto the free list.
static int
slab_grow(struct slab_cache *sc)
{
  char *page = kalloc();
  if(page == 0)
    return -1;

  // Slice the page into objects of sc->obj_size.
  int n = sc->objs_per_slab;
  for(int i = 0; i < n; i++){
    struct slab_node *node = (struct slab_node *)(page + i * sc->obj_size);
    node->next = (struct slab_node *)sc->freelist;
    sc->freelist = node;
  }
  sc->total += n;
  return 0;
}

void *
slab_alloc(struct slab_cache *sc)
{
  acquire(&sc->lock);

  // If free list empty, grow by one page.
  if(sc->freelist == 0){
    if(slab_grow(sc) < 0){
      release(&sc->lock);
      return 0; // out of memory
    }
  }

  // Pop from free list head — O(1).
  struct slab_node *node = (struct slab_node *)sc->freelist;
  sc->freelist = node->next;
  sc->allocated++;

  release(&sc->lock);

  // Zero the allocated object.
  memset(node, 0, sc->obj_size);
  return (void *)node;
}

void
slab_free(struct slab_cache *sc, void *obj)
{
  if(obj == 0)
    panic("slab_free: null");

  // Fill with junk for debugging (like kfree fills with 1).
  memset(obj, 0xAB, sc->obj_size);

  acquire(&sc->lock);

  // Push onto free list head — O(1).
  struct slab_node *node = (struct slab_node *)obj;
  node->next = (struct slab_node *)sc->freelist;
  sc->freelist = node;
  sc->allocated--;

  release(&sc->lock);
}

void *
kmalloc(int size)
{
  // Find the smallest size class that fits.
  for(int i = 0; i < NSIZECLASS; i++){
    if(size_classes[i] >= size)
      return slab_alloc(&size_caches[i]);
  }
  // Larger than 2048: fall back to full page allocation.
  return kalloc();
}

void
kfree_sized(void *ptr, int size)
{
  // Find the matching size class.
  for(int i = 0; i < NSIZECLASS; i++){
    if(size_classes[i] >= size){
      slab_free(&size_caches[i], ptr);
      return;
    }
  }
  // Was allocated via kalloc.
  kfree(ptr);
}

// Print slab cache statistics (for debugging).
void
slabinfo(void)
{
  printf("%-16s %8s %8s %8s\n", "CACHE", "OBJSIZE", "ALLOC", "TOTAL");
  for(int i = 0; i < NSIZECLASS; i++){
    struct slab_cache *sc = &size_caches[i];
    acquire(&sc->lock);
    printf("%-16s %8d %8d %8d\n", sc->name, sc->obj_size, sc->allocated, sc->total);
    release(&sc->lock);
  }
}
```

### Step 1.3 — Modify `Makefile`

**File**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\Makefile`

Add `$K/slab.o` to the OBJS list (after `$K/kalloc.o`).

### Step 1.4 — Modify `kernel/defs.h`

**File**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\kernel\defs.h`

After the kalloc section (`void kinit();`), add:

```c
// slab.c
void            slabinit(void);
void           *kmalloc(int);
void            kfree_sized(void*, int);
void            slabinfo(void);
```

Also add `#include "slab.h"` is NOT needed in defs.h — the struct-specific functions (`slab_cache_init`, `slab_alloc`, `slab_free`) are used only by files that `#include "slab.h"` directly (file.c). The generic `kmalloc/kfree_sized/slabinit/slabinfo` go in defs.h.

### Step 1.5 — Modify `kernel/main.c`

**File**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\kernel\main.c`

After `kinit();` (line 19), add:

```c
    slabinit();      // slab allocator (builds on kalloc)
```

### Step 1.6 — Convert `kernel/file.c` to use slab

**File**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\kernel\file.c`

**a)** Add include at top:
```c
#include "slab.h"
```

**b)** Replace the global `ftable` struct. Change from:
```c
struct {
  struct spinlock lock;
  struct file file[NFILE];
} ftable;
```
To:
```c
struct {
  struct spinlock lock;
  int nfile;  // current number of allocated files (enforce NFILE limit)
} ftable;

struct slab_cache file_cache;
```

**c)** Modify `fileinit()` — add slab cache initialization:
```c
void
fileinit(void)
{
  initlock(&ftable.lock, "ftable");
  ftable.nfile = 0;
  slab_cache_init(&file_cache, sizeof(struct file), "file");
}
```

**d)** Rewrite `filealloc()`:
```c
struct file*
filealloc(void)
{
  struct file *f;

  acquire(&ftable.lock);
  if(ftable.nfile >= NFILE){
    release(&ftable.lock);
    return 0;
  }
  ftable.nfile++;
  release(&ftable.lock);

  f = (struct file *)slab_alloc(&file_cache);
  if(f == 0){
    acquire(&ftable.lock);
    ftable.nfile--;
    release(&ftable.lock);
    return 0;
  }
  f->ref = 1;
  return f;
}
```

**e)** Rewrite `fileclose()`:
```c
void
fileclose(struct file *f)
{
  struct file ff;

  acquire(&ftable.lock);
  if(f->ref < 1)
    panic("fileclose");
  if(--f->ref > 0){
    release(&ftable.lock);
    return;
  }
  ff = *f;
  f->ref = 0;
  f->type = FD_NONE;
  ftable.nfile--;
  release(&ftable.lock);

  if(ff.type == FD_PIPE){
    pipeclose(ff.pipe, ff.writable);
  } else if(ff.type == FD_INODE || ff.type == FD_DEVICE){
    begin_op();
    iput(ff.ip);
    end_op();
  }

  slab_free(&file_cache, f);
}
```

**f)** `filedup()` — no change needed (only modifies ref count).

### Step 1.7 — Build and verify Part 1

```bash
cd C:\Users\01\Desktop\学习资料\XV6\xv6-riscv
make clean && make qemu
```

In xv6 shell, run `ls`, `cat`, `echo hello > test.txt`, `cat test.txt` to verify file operations work. Then run `usertests` to ensure nothing broke.

---

## Part 2: MLFQ Scheduler

### Step 2.1 — Add constants to `kernel/param.h`

**File**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\kernel\param.h`

Append after the last `#define`:

```c
#define NQUEUE          4     // MLFQ priority levels (0=highest)
#define BOOST_INTERVAL  100   // ticks between priority resets (anti-starvation)
```

### Step 2.2 — Add fields to `struct proc` in `kernel/proc.h`

**File**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\kernel\proc.h`

Add before the closing `};` of `struct proc`:

```c
  int priority;            // MLFQ level (0=highest, NQUEUE-1=lowest)
  int ticks_used;          // ticks consumed in current time quantum
```

### Step 2.3 — Add MLFQ data and functions to `kernel/proc.c`

**File**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\kernel\proc.c`

**a)** After `struct proc proc[NPROC];` (line 11), add:

```c
// MLFQ: time slice per priority level (in ticks).
// Higher priority = shorter slice = more responsive.
int mlfq_timeslice[NQUEUE] = { 1, 2, 4, 8 };
```

**b)** Add `mlfq_boost()` function (place after the timeslice array):

```c
// Reset all processes to highest priority. Prevents starvation.
void
mlfq_boost(void)
{
  struct proc *p;
  for(p = proc; p < &proc[NPROC]; p++){
    acquire(&p->lock);
    if(p->state != UNUSED){
      p->priority = 0;
      p->ticks_used = 0;
    }
    release(&p->lock);
  }
}
```

**c)** In `allocproc()`, after `p->state = USED;`, add:

```c
  p->priority = 0;
  p->ticks_used = 0;
```

**d)** In `freeproc()`, before `p->state = UNUSED;`, add:

```c
  p->priority = 0;
  p->ticks_used = 0;
```

**e)** Replace `scheduler()` entirely:

```c
void
scheduler(void)
{
  struct proc *p;
  struct cpu *c = mycpu();

  c->proc = 0;
  for(;;){
    intr_on();
    intr_off();

    int found = 0;

    // MLFQ: scan from highest priority (0) to lowest (NQUEUE-1).
    for(int level = 0; level < NQUEUE; level++){
      for(p = proc; p < &proc[NPROC]; p++){
        acquire(&p->lock);
        if(p->state == RUNNABLE && p->priority == level){
          p->state = RUNNING;
          c->proc = p;
          swtch(&c->context, &p->context);
          c->proc = 0;
          found = 1;
        }
        release(&p->lock);
      }
      if(found)
        break;  // served a process; restart from level 0
    }

    if(found == 0){
      asm volatile("wfi");
    }
  }
}
```

**f)** In `sleep()`, before `sched();`, add MLFQ promotion for voluntary yield:

```c
  // MLFQ: voluntary sleep rewards I/O-bound processes.
  p->ticks_used = 0;
  if(p->priority > 0)
    p->priority--;
```

**g)** In `procdump()`, change the printf to include priority info:

```c
    printf("%d %s %s prio=%d", p->pid, state, p->name, p->priority);
```

### Step 2.4 — Add MLFQ declarations to `kernel/defs.h`

**File**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\kernel\defs.h`

In the `// proc.c` section, after `void yield(void);`, add:

```c
void            mlfq_boost(void);
extern int      mlfq_timeslice[];
```

### Step 2.5 — Modify timer handling in `kernel/trap.c`

**File**: `C:\Users\01\Desktop\学习资料\XV6\xv6-riscv\kernel\trap.c`

**a)** In `usertrap()`, replace:

```c
  if(which_dev == 2)
    yield();
```

With:

```c
  if(which_dev == 2){
    // Periodic priority boost (anti-starvation).
    acquire(&tickslock);
    uint t = ticks;
    release(&tickslock);
    if(t > 0 && (t % BOOST_INTERVAL) == 0)
      mlfq_boost();

    // Track ticks, demote if time slice exhausted, then yield.
    struct proc *p = myproc();
    acquire(&p->lock);
    p->ticks_used++;
    if(p->ticks_used >= mlfq_timeslice[p->priority]){
      p->ticks_used = 0;
      if(p->priority < NQUEUE - 1)
        p->priority++;
    }
    p->state = RUNNABLE;
    sched();
    release(&p->lock);
  }
```

**b)** In `kerneltrap()`, replace:

```c
  if(which_dev == 2 && myproc() != 0)
    yield();
```

With:

```c
  if(which_dev == 2 && myproc() != 0){
    struct proc *p = myproc();
    acquire(&p->lock);
    p->ticks_used++;
    if(p->ticks_used >= mlfq_timeslice[p->priority]){
      p->ticks_used = 0;
      if(p->priority < NQUEUE - 1)
        p->priority++;
    }
    p->state = RUNNABLE;
    sched();
    release(&p->lock);
  }
```

### Step 2.6 — Build and verify Part 2

```bash
make clean && make qemu
```

Verify: boot succeeds, shell responsive, run `ls`, `cat`, `echo` commands. Run `usertests` for full validation.

---

## Implementation Order Summary

| Step | Action | Files |
|------|--------|-------|
| 0 | `git checkout -b slab-mlfq` | — |
| 1.1 | Create slab.h | kernel/slab.h (new) |
| 1.2 | Create slab.c | kernel/slab.c (new) |
| 1.3 | Add slab.o to Makefile | Makefile |
| 1.4 | Add slab declarations | kernel/defs.h |
| 1.5 | Call slabinit() in boot | kernel/main.c |
| 1.6 | Convert file.c to slab | kernel/file.c |
| 1.7 | **Build & test Part 1** | `make clean && make qemu` |
| 2.1 | Add MLFQ constants | kernel/param.h |
| 2.2 | Add proc fields | kernel/proc.h |
| 2.3 | Add MLFQ logic to proc.c | kernel/proc.c |
| 2.4 | Add MLFQ declarations | kernel/defs.h |
| 2.5 | Modify timer handling | kernel/trap.c |
| 2.6 | **Build & test Part 2** | `make clean && make qemu` |

## Verification

1. **Boot test**: xv6 boots without panic
2. **Basic commands**: `ls`, `echo hello`, `cat README`, `mkdir test` all work
3. **File stress**: Open/close many files to exercise slab file allocation
4. **usertests**: Run the built-in `usertests` program — all tests should pass
5. **procdump**: Press Ctrl+P in qemu to see process list with priority info
6. **Scheduler behavior**: Run a CPU-bound process (e.g., loop) and an I/O-bound process (e.g., `cat`) simultaneously — I/O-bound should remain responsive (high priority)
