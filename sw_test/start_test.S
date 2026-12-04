/* ISA test cho cac lenh vua sua. Ket qua: word tai RES_BASE + 4*i = 1 (PASS) / 2 (FAIL) */
#define RES_BASE 0xC00
#define DONE_ADDR 0xCFC

.macro PASS idx
    li   t6, 1
    sw   t6, (\idx*4)(s11)
.endm
.macro FAIL idx
    li   t6, 2
    sw   t6, (\idx*4)(s11)
.endm

.section .text.init
.global _start
_start:
    li   sp, 0xF00
    li   s11, RES_BASE

/* ---------- T0-T6: BRANCH ---------- */
    li   a0, 3
    li   a1, 5
    blt  a0, a1, 1f          /* T0: 3 < 5 -> phai nhay */
    FAIL 0
    j    2f
1:  PASS 0
2:  blt  a1, a0, 1f          /* T1: 5 < 3 -> khong nhay */
    PASS 1
    j    2f
1:  FAIL 1
2:  li   a2, -1
    li   a3, 1
    blt  a2, a3, 1f          /* T2: -1 < 1 (co dau) -> nhay */
    FAIL 2
    j    2f
1:  PASS 2
2:  bltu a2, a3, 1f          /* T3: 0xFFFFFFFF < 1 (khong dau) -> khong nhay */
    PASS 3
    j    2f
1:  FAIL 3
2:  bge  a1, a0, 1f          /* T4: 5 >= 3 -> nhay */
    FAIL 4
    j    2f
1:  PASS 4
2:  bge  a2, a3, 1f          /* T5: -1 >= 1 -> khong nhay */
    PASS 5
    j    2f
1:  FAIL 5
2:  bgeu a2, a3, 1f          /* T6: 0xFFFFFFFF >= 1 (khong dau) -> nhay */
    FAIL 6
    j    2f
1:  PASS 6
2:

/* ---------- T7: LUI (s0 != 0 de lo loi rs1 + imm) ---------- */
    addi s0, x0, 77          /* lui a0,0x12345 co instr[19:15] = 8 = s0 */
    lui  a0, 0x12345
    addi t0, x0, 0x123       /* tao 0x12345000 khong dung LUI */
    slli t0, t0, 8
    addi t0, t0, 0x45
    slli t0, t0, 12
    beq  a0, t0, 1f
    FAIL 7
    j    2f
1:  PASS 7
2:

/* ---------- T8: AUIPC ---------- */
    jal  ra, 3f              /* ra = dia chi cua lenh auipc ben duoi */
3:  auipc a1, 0              /* a1 phai = pc cua chinh no = ra */
    beq  a1, ra, 1f
    FAIL 8
    j    2f
1:  PASS 8
2:

/* ---------- T9-T10: JALR ---------- */
    jal  t0, after_func      /* t0 = dia chi func */
func:
    addi a4, a4, 1
    jalr x0, 0(ra)           /* return */
after_func:
    li   a4, 0
    jalr ra, 0(t0)           /* T9: goi func */
    jalr ra, 1(t0)           /* T10a: (t0 + 1) & ~1 = t0 */
    mv   ra, t0
    jalr ra, 0(ra)           /* T10b: rd == rs1 */
    li   t1, 3
    beq  a4, t1, 1f          /* func phai chay 3 lan va quay ve dung cho */
    FAIL 9
    j    2f
1:  PASS 9
2:

/* ---------- T10-T11: SB/LB/LBU, SH/LH/LHU ---------- */
    li   t0, 0xB00
    sw   x0, 0(t0)
    li   t1, 0x80
    sb   t1, 1(t0)           /* ghi 0x80 vao byte 1 */
    lw   t2, 0(t0)
    li   t3, 0x00008000
    bne  t2, t3, 1f
    lb   t2, 1(t0)
    li   t3, 0xFFFFFF80
    bne  t2, t3, 1f
    lbu  t2, 1(t0)
    li   t3, 0x80
    bne  t2, t3, 1f
    PASS 10
    j    2f
1:  FAIL 10
2:  sw   x0, 4(t0)
    li   t1, 0x8001
    sh   t1, 6(t0)           /* ghi 0x8001 vao nua cao */
    lw   t2, 4(t0)
    li   t3, 0x80010000
    bne  t2, t3, 1f
    lh   t2, 6(t0)
    li   t3, 0xFFFF8001
    bne  t2, t3, 1f
    lhu  t2, 6(t0)
    li   t3, 0x8001
    bne  t2, t3, 1f
    PASS 11
    j    2f
1:  FAIL 11
2:

/* ---------- T12: cycle counter @ 0x5000_0000 ---------- */
    li   t0, 0x50000000
    lw   t1, 0(t0)
    nop
    nop
    lw   t2, 0(t0)
    bgtu t2, t1, 1f
    FAIL 12
    j    2f
1:  PASS 12
2:

/* ---------- T13-T14: code C (goi ham, de quy, mang int8) ---------- */
    call c_tests

    li   t0, DONE_ADDR
    li   t1, 0xC0FFEE
    sw   t1, 0(t0)
end_loop:
    j    end_loop
