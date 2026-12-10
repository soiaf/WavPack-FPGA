// SPDX-License-Identifier: GPL-3.0-only
// heapwatch.c -- memory diagnostics for the WavPack player on the Game Bub. Not part of the player engine.
//
// Built in only with gamebub/build_firmware.sh --diag (heapwatch_cfg.h: HEAPWATCH 1); otherwise the functions below are stubs
// and the heap hooks do nothing. Used by src/wavplayer.rs while /sdcard/wavplayer/memlog.txt exists.
//
// Why: Rust's allocator wrapper (wavplayer.rs memwatch) sees only Rust's allocations, and the system's least free heap was
// ~10 KB below what it saw. ESP-IDF's heap hooks (CONFIG_HEAP_USE_HOOKS) see every allocation and free, from C and Rust, any
// task. Per measurement window (heapwatch_start .. the next start) this keeps:
//   - the least free heap right after any allocation (exact: a moving realloc's malloc is seen while the old block is held),
//     and the allocation that took it there (size, caps, task, call stack);
//   - every allocation of HW_BIG bytes or more (the last HW_RING of them): when, size, caps, task, how long it lived (or still
//     held), the free heap after it, and its call stack (PCs: decode them like a crash backtrace);
//   - the number of allocations.
// Also: every task's least free stack (FreeRTOS high-water marks), and the heap's capabilities (internal / DMA: free, largest
// block, least, blocks).
// Cost when built in: ~2.5 KB of static RAM (the ring); per allocation, while on, one free-heap query and, for big ones, a
// stack walk; per free, a scan of the ring.

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "sdkconfig.h"
#include "heapwatch_cfg.h"

int heapwatch_rec(int i, char *buf, int len);

#if HEAPWATCH

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_debug_helpers.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define HW_RING 32
#define HW_BIG 1024
#define HW_DEPTH 8          // frames kept: the hook, the heap's own (2-4), then the caller's

typedef struct {
    uint32_t t_us;           // since the window's start
    uint32_t size, caps;
    uint32_t life_us;        // 0: still held
    uint32_t free_after;
    void *ptr;
    char task[8];
    uint32_t pc[HW_DEPTH];
} hw_rec_t;

static hw_rec_t recs[HW_RING];
static hw_rec_t least_rec;
static volatile uint32_t rec_n, n_alloc;
static volatile int on;
static volatile size_t least = SIZE_MAX;
static volatile int64_t t0;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

static uint32_t IRAM_ATTR stack_pc(uint32_t pc)
{
    // a windowed call's return address: the top 2 bits are the window increment
    if (pc & 0x80000000u) pc = (pc & 0x3fffffffu) | 0x40000000u;
    return pc - 3;
}

static void IRAM_ATTR fill(hw_rec_t *r, void *ptr, size_t size, uint32_t caps, size_t fr)
{
    r->t_us = (uint32_t)(esp_timer_get_time() - t0);
    r->size = size;
    r->caps = caps;
    r->life_us = 0;
    r->free_after = fr;
    r->ptr = ptr;
    memset(r->task, 0, sizeof r->task);
    if (xPortInIsrContext()) {
        memcpy(r->task, "ISR", 3);
    } else {
        const char *n = pcTaskGetName(NULL);
        if (n) strncpy(r->task, n, sizeof r->task - 1);
    }
    memset(r->pc, 0, sizeof r->pc);
    esp_backtrace_frame_t f;
    esp_backtrace_get_start(&f.pc, &f.sp, &f.next_pc);
    f.exc_frame = NULL;
    r->pc[0] = stack_pc(f.pc);
    for (int k = 1; k < HW_DEPTH && f.next_pc != 0; k++) {
        if (!esp_backtrace_get_next_frame(&f)) break;
        r->pc[k] = stack_pc(f.pc);
    }
}

void IRAM_ATTR esp_heap_trace_alloc_hook(void *ptr, size_t size, uint32_t caps)
{
    if (!on || !ptr) return;
    size_t fr = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    int is_least = 0, big = size >= HW_BIG;
    uint32_t i = 0;
    portENTER_CRITICAL_SAFE(&mux);
    n_alloc++;
    if (fr < least) { least = fr; is_least = 1; }
    if (big) i = rec_n++ % HW_RING;
    portEXIT_CRITICAL_SAFE(&mux);
    if (!big && !is_least) return;
    hw_rec_t r;
    fill(&r, ptr, size, caps, fr);
    portENTER_CRITICAL_SAFE(&mux);
    if (big) recs[i] = r;
    if (is_least && fr <= least) least_rec = r;
    portEXIT_CRITICAL_SAFE(&mux);
}

void IRAM_ATTR esp_heap_trace_free_hook(void *ptr)
{
    if (!on || !ptr) return;
    uint32_t now = (uint32_t)(esp_timer_get_time() - t0);
    portENTER_CRITICAL_SAFE(&mux);
    uint32_t n = rec_n < HW_RING ? rec_n : HW_RING;
    for (uint32_t k = 0; k < n; k++) {
        if (recs[k].ptr == ptr && recs[k].life_us == 0) {
            recs[k].life_us = (now - recs[k].t_us) | 1;
            break;
        }
    }
    if (least_rec.ptr == ptr && least_rec.life_us == 0) least_rec.life_us = (now - least_rec.t_us) | 1;
    portEXIT_CRITICAL_SAFE(&mux);
}

int heapwatch_on(int v)
{
    on = v;
    return 1;
}

void heapwatch_start(void)
{
    size_t fr = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    portENTER_CRITICAL(&mux);
    rec_n = 0;
    n_alloc = 0;
    least = fr;
    memset(&least_rec, 0, sizeof least_rec);
    t0 = esp_timer_get_time();
    portEXIT_CRITICAL(&mux);
}

unsigned heapwatch_least(void)
{
    return (unsigned)least;
}

static int fmt(char *buf, int len, const char *what, const hw_rec_t *r)
{
    char life[24];
    if (r->life_us) snprintf(life, sizeof life, "freed after %lu us", (unsigned long)r->life_us);
    else snprintf(life, sizeof life, "held");
    int n = snprintf(buf, len, "%s+%lu ms %6lu B caps %05lx %-7s %s, free after %lu, pc", what, (unsigned long)(r->t_us / 1000),
                     (unsigned long)r->size, (unsigned long)r->caps, r->task, life, (unsigned long)r->free_after);
    for (int k = 0; k < HW_DEPTH && r->pc[k] && n < len; k++) n += snprintf(buf + n, len - n, " %08lx", (unsigned long)r->pc[k]);
    return n < len ? n : len - 1;
}

// i = -1: the window's summary (least free and the allocation that took it there, allocations); i = 0.. : the big
// allocations, oldest first; returns the length, or -1 when there are no more
int heapwatch_rec(int i, char *buf, int len)
{
    hw_rec_t r;
    if (i < 0) {
        portENTER_CRITICAL(&mux);
        r = least_rec;
        uint32_t na = n_alloc, nb = rec_n;
        size_t l = least;
        portEXIT_CRITICAL(&mux);
        int n = snprintf(buf, len, "  heapwatch: least %u, %lu allocations, %lu of %d B or more; least at ", (unsigned)l,
                         (unsigned long)na, (unsigned long)nb, HW_BIG);
        if (n >= len) return len - 1;
        if (!r.size) return n + snprintf(buf + n, len - n, "(start)");
        return n + fmt(buf + n, len - n, "", &r);
    }
    portENTER_CRITICAL(&mux);
    uint32_t nb = rec_n;
    uint32_t have = nb < HW_RING ? nb : HW_RING;
    if ((uint32_t)i >= have) {
        portEXIT_CRITICAL(&mux);
        return -1;
    }
    uint32_t first = nb < HW_RING ? 0 : nb % HW_RING;
    r = recs[(first + i) % HW_RING];
    portEXIT_CRITICAL(&mux);
    return fmt(buf, len, "    big ", &r);
}

// every task's least free stack: "tasks (least free stack, bytes): name n, ..."
int heapwatch_tasks(char *buf, int len)
{
#if CONFIG_FREERTOS_USE_TRACE_FACILITY
    static TaskStatus_t st[28];
    UBaseType_t n = uxTaskGetSystemState(st, 28, NULL);
    int k = snprintf(buf, len, "  tasks (least free stack, bytes):");
    for (UBaseType_t i = 0; i < n && k < len; i++)
        k += snprintf(buf + k, len - k, " %s %u", st[i].pcTaskName, (unsigned)st[i].usStackHighWaterMark);
    return k < len ? k : len - 1;
#else
    return snprintf(buf, len, "  tasks: (no CONFIG_FREERTOS_USE_TRACE_FACILITY)");
#endif
}

// the heap by capability: total, free, largest block, least, free / used blocks
int heapwatch_regions(char *buf, int len)
{
    static const struct { uint32_t caps; const char *name; } c[] = {
        {MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT, "internal"},
        {MALLOC_CAP_DMA, "dma"},
        {MALLOC_CAP_SPIRAM, "psram"},
    };
    int k = snprintf(buf, len, "  heap:");
    for (unsigned i = 0; i < sizeof c / sizeof c[0] && k < len; i++) {
        multi_heap_info_t m;
        heap_caps_get_info(&m, c[i].caps);
        k += snprintf(buf + k, len - k, " %s total %u free %u largest %u least %u blocks %u free / %u used;", c[i].name,
                      (unsigned)heap_caps_get_total_size(c[i].caps), (unsigned)m.total_free_bytes,
                      (unsigned)m.largest_free_block, (unsigned)m.minimum_free_bytes, (unsigned)m.free_blocks,
                      (unsigned)m.allocated_blocks);
    }
    return k < len ? k : len - 1;
}

#else // !HEAPWATCH: stubs (the heap hooks, if CONFIG_HEAP_USE_HOOKS is set, do nothing)

#include "esp_attr.h"
void IRAM_ATTR esp_heap_trace_alloc_hook(void *ptr, size_t size, uint32_t caps) { (void)ptr; (void)size; (void)caps; }
void IRAM_ATTR esp_heap_trace_free_hook(void *ptr) { (void)ptr; }
int heapwatch_on(int v) { (void)v; return 0; }
void heapwatch_start(void) {}
unsigned heapwatch_least(void) { return 0; }
int heapwatch_rec(int i, char *buf, int len) { (void)i; (void)buf; (void)len; return -1; }
int heapwatch_tasks(char *buf, int len) { return snprintf(buf, len, "  tasks: (heapwatch not built in: build_firmware.sh --diag)"); }
int heapwatch_regions(char *buf, int len) { return snprintf(buf, len, "  heap: (heapwatch not built in)"); }

#endif
