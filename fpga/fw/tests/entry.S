/* 4-core bare-metal entry stub.
 *
 * All four cores enter at 0x00200000 from reset (core 0 via BootROM jump,
 * cores 1..3 via SOC_CTRL CORE_BOOT_PC/CORE_RELEASE).  Each core reads its
 * CPUNUM and selects an independent 32KB stack near the top of the 128MB
 * DDR3 window before entering C code, because GPRs reset to zero on the
 * secondary cores.
 */
    .section .text.start, "ax"
    .globl _start
    .type _start, @function
_start:
    csrrd   $t0, 0x20           /* CSR.CPUNUM */
    andi    $t0, $t0, 0x3
    /* Raw UART marker for bring-up debugging (no cache/stack needed). */
    li.w    $t1, 0x1fe00000
    ori     $t2, $t0, 0x30
    st.w    $t2, $t1, 0
#ifdef QUIET_WORKERS
    beqz    $t0, 2f
1:
    idle    0
    b       1b
2:
#endif
    slli.w  $t0, $t0, 15        /* cpu * 0x8000 */
    li.w    $sp, 0x07fff000     /* top of 128MB DDR (stack grows down) */
    sub.w   $sp, $sp, $t0
    bl      test_entry
1:
    b       1b
    .size _start, . - _start
