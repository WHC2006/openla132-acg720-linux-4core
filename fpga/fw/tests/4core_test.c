/* 4-core OpenLA132 bare-metal / AMP verification test.
 *
 * Boot contract:
 *   BootROM loads this image at 0x00200000 and releases cores 1..3 to the
 *   secondary_entry in the image header (0x00200000), so all four cores enter
 *   _start at 0x00200000. Each core identifies itself through CSR.CPUNUM
 *   (CSR 0x20), core 0 runs the orchestrator, cores 1..3 run the worker loop.
 *
 * Tested features:
 *   - per-core boot / CPUNUM identification (entry.S sets per-core SP)
 *   - L1 I/D caches enabled in direct-address cached mode (DATM/DATF=01,
 *     restricted to DDR3 by the SoC physical-address cacheability gate)
 *   - per-core and shared DDR3 read/write without crosstalk
 *   - bidirectional IPI (SOC_CTRL IPIC -> CSR.ESTAT.IP[12], write-1-to-clear)
 *   - concurrent 4-core DDR3 write/read stress with L1 caches enabled
 *   - shared-line ping-pong / cross-core coherence stress (COHERENCE_TEST)
 *   - cross-core ll.w/sc.w atomic counter with LL reservation invalidation
 */
typedef unsigned int  u32;
typedef unsigned char u8;

#define UART_BASE 0x1fe00000u
#define UART_REG(n) (*(volatile u32 *)(UART_BASE + ((n) << 2)))

#define SOC_CTRL_BASE 0x1fe02000u
#define SOC_REG(n) (*(volatile u32 *)(SOC_CTRL_BASE + ((n) << 2)))

#define IPI_SEND(c)   (0x08 + (c))
#define IPI_STATUS(c) (0x0c + (c))
#define IPI_CLEAR(c)  (0x10 + (c))

#define DDR_BASE       0x01000000u
#define SLOT_STRIDE    0x200u
#define CMD_OFF        0x1000u
#define STOP_BIT       0x100u
#define STRESS_BIT     0x200u
#define ATOMIC_BIT     0x400u
#define ACK_OFF        0x1100u
#define SHARED_OFF     0x2000u
#define STRESS_WORDS   1024u
#define STRESS_ITERS   16u
#define STRESS_BASE    (DDR_BASE + SHARED_OFF)
#define ATOMIC_OFF     0x8000u
#define ATOMIC_ADDR    (DDR_BASE + ATOMIC_OFF)
#define ATOMIC_ITERS   20000u

#define MAGIC_PER_CORE 0xa5c30000u
#define MAGIC_DONE     0x5e4d0000u
#define MAGIC_STRESS   0x57e50000u
#define MAGIC_ATOMIC   0x0a700000u
#define IPI_BIT        (1u << 12)

static inline u32 get_cpunum(void)
{
    u32 v;
    __asm__ __volatile__("csrrd %0, 0x20" : "=r"(v));
    return v;
}

static inline u32 get_estat(void)
{
    u32 v;
    __asm__ __volatile__("csrrd %0, 0x5" : "=r"(v));
    return v;
}

static inline void ack_ipi(void)
{
    u32 v = IPI_BIT;
    __asm__ __volatile__("csrwr %0, 0x5" : : "r"(v) : "memory");
}

static void uart_putc(u8 c)
{
    while (!(UART_REG(5) & 0x20u))
        ;
    UART_REG(0) = c;
}

static inline void raw_mark(u32 c)
{
    *(volatile u32 *)UART_BASE = c;
}

static void uart_puts(const char *s)
{
    while (*s)
        uart_putc((u8)*s++);
}

static void uart_hex(u32 v)
{
    int i;
    static const char digits[] = "0123456789abcdef";
    uart_putc('0');
    uart_putc('x');
    for (i = 28; i >= 0; i -= 4)
        uart_putc((u8)digits[(v >> i) & 0xf]);
}

static void uart_dec(u32 v)
{
    char buf[12];
    int i = 0;
    if (v == 0u) {
        uart_putc('0');
        return;
    }
    while (v && i < (int)sizeof(buf)) {
        buf[i++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (i--)
        uart_putc((u8)buf[i]);
}

static int wait_ipi(u32 timeout)
{
    u32 i;
    for (i = 0; i < timeout; i++) {
        if (get_estat() & IPI_BIT) {
            ack_ipi();
            return 1;
        }
    }
    return 0;
}

static void send_ipi(u32 core)
{
    __asm__ __volatile__("dbar 0" ::: "memory");
    SOC_REG(IPI_SEND(core)) = 1u;
}

static void write_pattern(volatile u32 *base, u32 seed, u32 words)
{
    u32 i;
    for (i = 0; i < words; i++)
        base[i] = seed ^ (i * 0x9e3779b9u) ^ (i << 7);
}

static int check_pattern(volatile u32 *base, u32 seed, u32 words)
{
    u32 i;
    for (i = 0; i < words; i++) {
        u32 exp = seed ^ (i * 0x9e3779b9u) ^ (i << 7);
        if (base[i] != exp)
            return 0;
    }
    return 1;
}

static void worker(u32 cpu)
{
    raw_mark(0x4au + cpu);                     /* J/K/L in worker() */
    uart_puts("[4CORE] worker entry cpu=");
    raw_mark(0x4du + cpu);                     /* M/N/O after puts */

    uart_dec(cpu);
    uart_puts("\r\n");
    volatile u32 *slot = (volatile u32 *)(DDR_BASE + cpu * SLOT_STRIDE);
    volatile u32 *cmd = (volatile u32 *)(DDR_BASE + CMD_OFF);
    volatile u32 *ack = (volatile u32 *)(DDR_BASE + ACK_OFF);
    u32 iter = 0;

    /* Announce readiness to core 0. */
    write_pattern(slot + 4, MAGIC_PER_CORE ^ cpu, 16);
    __asm__ __volatile__("dbar 0" ::: "memory");
    slot[0] = MAGIC_PER_CORE | cpu;
    __asm__ __volatile__("dbar 0" ::: "memory");
    send_ipi(0);
    uart_puts("[4CORE] worker announced cpu=");
    uart_dec(cpu);
    uart_puts("\r\n");

    for (;;) {
        if (!wait_ipi(20000000u))
            continue;
        if (*cmd & STOP_BIT) {
            ack[cpu] = MAGIC_DONE | cpu;
            __asm__ __volatile__("dbar 0" ::: "memory");
            send_ipi(0);
            break;
        }
        if (*cmd & STRESS_BIT) {
            /* Each core owns a disjoint slice of the shared region and
             * repeatedly overwrites/verifies it concurrently. */
            volatile u32 *mine = (volatile u32 *)(STRESS_BASE +
                                                  cpu * STRESS_WORDS * 4u);
            u32 k;
            for (k = 0; k < STRESS_ITERS; k++) {
                write_pattern(mine, 0x10000000u ^ (cpu << 8) ^ k,
                              STRESS_WORDS);
                __asm__ __volatile__("dbar 0" ::: "memory");
                if (!check_pattern(mine, 0x10000000u ^ (cpu << 8) ^ k,
                                   STRESS_WORDS)) {
                    slot[8] = 0xdead0000u | (k << 4) | cpu;
                    __asm__ __volatile__("dbar 0" ::: "memory");
                    send_ipi(0);
                    while (1)
                        ;
                }
            }
            slot[2] = MAGIC_STRESS | cpu;
            __asm__ __volatile__("dbar 0" ::: "memory");
            send_ipi(0);
            continue;
        }
#ifdef COHERENCE_TEST
        if (*cmd & ATOMIC_BIT) {
            /* Cross-core shared counter using ll.w/sc.w. */
            u32 k;
            for (k = 0; k < ATOMIC_ITERS; k++) {
                volatile u32 *p = (volatile u32 *)ATOMIC_ADDR;
                u32 old, tmp;
                do {
                    __asm__ __volatile__("ll.w %0, %1, 0"
                                         : "=&r"(old) : "r"(p) : "memory");
                    tmp = old + 1u;
                    __asm__ __volatile__("sc.w %0, %1, 0"
                                         : "+r"(tmp) : "r"(p) : "memory");
                } while (tmp == 0u);
            }
            slot[3] = MAGIC_ATOMIC | cpu;
            __asm__ __volatile__("dbar 0" ::: "memory");
            send_ipi(0);
            continue;
        }
#endif
        iter++;
        slot[1] = iter;
        __asm__ __volatile__("dbar 0" ::: "memory");
        send_ipi(0);
    }

    for (;;)
        __asm__ __volatile__("idle 0");
}

static int wait_slot(volatile u32 *slots, u32 field, u32 match, u32 matchmask)
{
    u32 i, c, ok;
    for (i = 0; i < 40000000u; i++) {
        if (get_estat() & IPI_BIT)
            ack_ipi();
        ok = 0;
        for (c = 1; c < 4u; c++) {
            u32 v = slots[c * (SLOT_STRIDE / 4u) + field];
            if ((v & matchmask) == match)
                ok |= 1u << c;
        }
        if (ok == 0x0eu)
            return 1;
    }
    return 0;
}

static void core0_main(void)
{
    uart_puts("[4CORE] core0_main start\r\n");
    volatile u32 *slots = (volatile u32 *)DDR_BASE;
    volatile u32 *cmd = (volatile u32 *)(DDR_BASE + CMD_OFF);
    volatile u32 *ack = (volatile u32 *)(DDR_BASE + ACK_OFF);
    volatile u32 *shared = (volatile u32 *)(DDR_BASE + SHARED_OFF);
    u32 i, c, ok;

    uart_puts("\r\n[4CORE] 4-core OpenLA132 bare-metal test\r\n");

    /* Core 0 owns its own slot and the shared header region. */
    write_pattern(slots, 0xa5c30000u, 16);
    *cmd = 0;
    for (c = 0; c < 4u; c++)
        ack[c] = 0;
    write_pattern(shared, 0x55aa1234u, 64);
    __asm__ __volatile__("dbar 0" ::: "memory");

    /* Wait for workers 1..3 to announce themselves through IPI to core 0.
     * Multiple worker IPIs can collapse into one pending bit, so poll the
     * per-core slot as well (and keep draining IPI as it arrives). */
    if (!wait_slot(slots, 0, MAGIC_PER_CORE, 0xffffff00u)) {
        uart_puts("[4CORE] FAIL: workers ready timeout\r\n");
        return;
    }
    uart_puts("[4CORE] PASS: cores 1..3 booted, cpunum/IPI up\r\n");

    for (c = 1; c < 4u; c++) {
        if (!check_pattern((volatile u32 *)(DDR_BASE + c * SLOT_STRIDE) + 4,
                           MAGIC_PER_CORE ^ c, 16)) {
            uart_puts("[4CORE] FAIL: worker slot pattern cpu=");
            uart_dec(c);
            uart_puts("\r\n");
            return;
        }
    }

    /* Bidirectional ping-pong, one core at a time so IPI pending bits do
     * not collapse: core0 sends IPI, worker returns a single IPI. */
    for (i = 0; i < 16u; i++) {
        c = 1u + (i % 3u);
        send_ipi(c);
        if (!wait_ipi(20000000u)) {
            uart_puts("[4CORE] FAIL: no IPI back from cpu=");
            uart_dec(c);
            uart_puts("\r\n");
            return;
        }
    }
    uart_puts("[4CORE] PASS: IPI ping-pong x16\r\n");

    /* Self IPI to core 0. */
    send_ipi(0);
    if (!wait_ipi(2000000u)) {
        uart_puts("[4CORE] FAIL: self IPI timeout\r\n");
        return;
    }
    uart_puts("[4CORE] PASS: core0 self IPI\r\n");

    /* Concurrent shared DDR3 stress: all 4 cores write/verify their own
     * disjoint slice of a shared region at the same time. */
    for (c = 1; c < 4u; c++)
        slots[c * (SLOT_STRIDE / 4u) + 2u] = 0;
    *cmd = STRESS_BIT;
    __asm__ __volatile__("dbar 0" ::: "memory");
    for (c = 1; c < 4u; c++)
        send_ipi(c);

    {
        volatile u32 *mine = (volatile u32 *)STRESS_BASE;
        u32 k;
        for (k = 0; k < STRESS_ITERS; k++) {
            write_pattern(mine, 0x10000000u ^ k, STRESS_WORDS);
            __asm__ __volatile__("dbar 0" ::: "memory");
            if (!check_pattern(mine, 0x10000000u ^ k, STRESS_WORDS)) {
                uart_puts("[4CORE] FAIL: core0 stress mismatch\r\n");
                return;
            }
        }
    }

    if (!wait_slot(slots, 2, MAGIC_STRESS, 0xffffff00u)) {
        uart_puts("[4CORE] FAIL: stress completion timeout\r\n");
        return;
    }
    for (c = 1; c < 4u; c++) {
        if ((slots[c * (SLOT_STRIDE / 4u) + 8u] & 0xffff0000u) ==
            0xdead0000u) {
            uart_puts("[4CORE] FAIL: worker stress cpu=");
            uart_dec(c);
            uart_puts(" code=");
            uart_hex(slots[c * (SLOT_STRIDE / 4u) + 8u]);
            uart_puts("\r\n");
            return;
        }
    }
    uart_puts("[4CORE] PASS: 4-core shared DDR3 concurrent stress\r\n");

#ifdef COHERENCE_TEST
    for (c = 1; c < 4u; c++)
        slots[c * (SLOT_STRIDE / 4u) + 3u] = 0;
    *(volatile u32 *)ATOMIC_ADDR = 0u;
    __asm__ __volatile__("dbar 0" ::: "memory");
    *cmd = ATOMIC_BIT;
    __asm__ __volatile__("dbar 0" ::: "memory");
    for (c = 1; c < 4u; c++)
        send_ipi(c);
    for (i = 0; i < ATOMIC_ITERS; i++) {
        volatile u32 *p = (volatile u32 *)ATOMIC_ADDR;
        u32 old, tmp;
        do {
            __asm__ __volatile__("ll.w %0, %1, 0"
                                 : "=&r"(old) : "r"(p) : "memory");
            tmp = old + 1u;
            __asm__ __volatile__("sc.w %0, %1, 0"
                                 : "+r"(tmp) : "r"(p) : "memory");
        } while (tmp == 0u);
    }
    if (!wait_slot(slots, 3, MAGIC_ATOMIC, 0xffffff00u)) {
        uart_puts("[4CORE] FAIL: atomic completion timeout\r\n");
        return;
    }
    uart_puts("[4CORE] atomic counter = ");
    uart_dec(*(volatile u32 *)ATOMIC_ADDR);
    uart_puts(*(volatile u32 *)ATOMIC_ADDR == 4u * ATOMIC_ITERS
              ? " PASS\r\n" : " FAIL\r\n");
#endif

    /* Stop all workers and wait for their final acknowledgement. */
    *cmd = STOP_BIT;
    __asm__ __volatile__("dbar 0" ::: "memory");
    for (c = 1; c < 4u; c++)
        send_ipi(c);
    ok = 0;
    for (i = 0; i < 20000000u && ok != 0x0eu; i++) {
        if (get_estat() & IPI_BIT)
            ack_ipi();
        for (c = 1; c < 4u; c++) {
            if ((ack[c] & 0xffffff00u) == MAGIC_DONE)
                ok |= 1u << c;
        }
    }
    if (ok == 0x0eu)
        uart_puts("[4CORE] ALL TESTS PASSED\r\n");
    else
        uart_puts("[4CORE] FAIL: worker stop handshake\r\n");
}

/* BootROM keeps cores 1..3 in reset for normal SD/UART payloads (its SD
 * header stores secondary_entry=0 for the UART flash path).  Core 0 releases
 * the workers itself through SOC_CTRL once the image is in DDR3. */
static void release_secondary_cores(void)
{
    uart_puts("[4CORE] releasing secondary cores\r\n");
    uart_puts("W1");
    SOC_REG(1) = 0x00200000u;
    uart_puts("W2");
    SOC_REG(2) = 0x00200000u;
    uart_puts("W3");
    SOC_REG(3) = 0x00200000u;
    uart_puts("WB");
    __asm__ __volatile__("dbar 0" ::: "memory");
    uart_puts("WR");
#ifdef STAGGER_RELEASE
    {
        volatile u32 d;
        SOC_REG(0) = 0x03u;
        for (d = 0; d < 200000u; d++) ;
        SOC_REG(0) = 0x07u;
        for (d = 0; d < 200000u; d++) ;
        SOC_REG(0) = 0x0fu;
    }
#elif defined(RELEASE_MASK)
    SOC_REG(0) = RELEASE_MASK;
#else
    SOC_REG(0) = 0x0fu;
#endif
    uart_puts("WD");
    __asm__ __volatile__("dbar 0" ::: "memory");
    uart_puts("RELEASED\r\n");
}

static inline void enable_l1_cache(void)
{
    u32 crmd;
    /* CRMD.DATM[8:7]=01, DATF[6:5]=01: coherent cached for DA mode.  The
     * LSU tag-compare forces non-DDR physical addresses uncached so MMIO
     * (UART/SD/SOC_CTRL) keeps working while DDR3 uses L1. */
    __asm__ __volatile__("csrrd %0, 0x0" : "=r"(crmd));
    crmd &= ~0x1e0u;
    crmd |= 0x0a0u;
    __asm__ __volatile__("csrwr %0, 0x0" : : "r"(crmd) : "memory");
    __asm__ __volatile__("dbar 0" ::: "memory");
}

void test_entry(void) __attribute__((noreturn, used));
void test_entry(void)
{
    u32 cpu = get_cpunum() & 0x3u;
    if (cpu != 0u) raw_mark(0x41u + cpu);      /* A/B/C after prologue */
    if (cpu == 0u)
        uart_puts("[4CORE] cpu0 entered test_entry\r\n");
#ifndef NO_L1
    enable_l1_cache();
#endif
    if (cpu != 0u) raw_mark(0x44u + cpu);      /* D/E/F after cache enable */
    if (cpu == 0u) {
        uart_puts("[4CORE] L1 I/D cache enabled (write-through + snoop)\r\n");
        release_secondary_cores();
        core0_main();
    } else {
        raw_mark(0x47u + cpu);                 /* G/H/I before worker() */
        worker(cpu);
    }

    for (;;)
        __asm__ __volatile__("idle 0");
}
