/* Flash word writer, run from SRAM by OpenOCD.
 * r0 = destination, r1 = DTCM source, r2 = count of 16-byte flash words.
 * r3 = control register of the already unlocked bank.
 * r0 returns the bank's error bits, or zero.
 */
.syntax unified
.cpu cortex-m7
.thumb
.section .text
.global write_flash
.thumb_func
write_flash:
    cpsid i
    ldr r4, =0x07fe0000
    ldr r9, =0x58004800
    movw r10, #0xaaaa
    movs r5, #2
    str r5, [r3]
    cbz r2, done
next:
    ldmia r1!, {r5-r8}
    stmia r0!, {r5-r8}
    dsb
wait_ready:
    ldr r5, [r3, #4]
    tst r5, r4
    bne failed
    tst r5, #7
    bne wait_ready
    str r10, [r9]
    subs r2, #1
    bne next
done:
    movs r0, #0
    b stop
failed:
    ands r0, r5, r4
stop:
    movs r5, #0
    str r5, [r3]
    dsb
    bkpt #0
    b .
