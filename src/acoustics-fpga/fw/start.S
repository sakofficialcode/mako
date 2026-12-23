/* Start-up for the MicroBlaze MCS: reset vector, stack, zeroed .bss, main. No interrupts are used. */
        .section .vectors.reset, "ax"
        .global _reset
_reset: brai    _start

        .text
        .global _start
_start: addik   r1, r0, _stack_top
        addik   r5, r0, __bss_start
        addik   r6, r0, __bss_end
clr:    rsub    r18, r5, r6
        blei    r18, run
        swi     r0, r5, 0
        brid    clr
        addik   r5, r5, 4
run:    brlid   r15, main
        nop
hang:   bri     hang
