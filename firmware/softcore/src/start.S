// Reset entry for the in-FPGA controller core.
//
// The program and its data live in one block-RAM image that the bitstream
// initialises, so .data is already in place at reset and only .bss needs
// clearing. Nothing here uses a CSR or the compressed set, so the same file
// serves every core tried (PicoRV32 has no CSRs unless configured with them).

    .section .text.start, "ax", @progbits
    .option push
    .option norvc
    .globl _start
_start:
    la      sp, __stack_top
    la      t0, __bss_start
    la      t1, __bss_end
1:
    bgeu    t0, t1, 2f
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       1b
2:
    call    main
// main() does not return. If it ever did, stopping here stops the watchdog
// writes too, and the plane falls back to passing reports through untouched.
3:
    j       3b
    .option pop
