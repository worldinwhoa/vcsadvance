@ glue.s - Atari 2600 memory map for the ARM6502 core (VCSAdvance, an Atari 2600 emulator for the GBA).
@ The 2600 decodes 13 address bits:  A12=1 cartridge,  A7=0 TIA,  A7=1 A9=0 RAM,  A7=1 A9=1 RIOT.
@ Handlers are called by the core with addy (r12) = address, and for writes r0 = value.
@ Read handlers return r0 and must keep r3-r11 and addy; write handlers must keep r3-r11.
@ TIA writes are not handled here: they are logged and replayed by lineEnd() in vcs.c when the
@ scanline is finished. A log entry is one word: register | value<<8 | cycle of the line<<16.
@ The log is pushed onto the ARM stack (a single store): while the 6502 runs, the stack below
@ m6502TiaLogTop holds only this line's entries, and anything else that uses the stack (calls
@ into C, interrupts) works below them and leaves sp where it was. The core resets sp to
@ m6502TiaLogTop after each line.
#include "M6502.i"

	.syntax unified
	.arm
	.section .iwram, "ax", %progbits
	.balign 256

	.global cartRead
	.global cartReadIO
	.global tiaStoreZp
	.global tiaStoreZpI
	.global cartWrite
	.global tiaZpRead
	.global tiaZpReadI
	.global tiaZpReadS
	.global tiaZpWrite
	.global tiaZpWriteI
	.global tiaPushWrite
	.global tiaPopRead
	.global cartWriteRmw
	.global tiaZpRmwRead
	.global tiaZpRmwReadI
	.global tiaZpRmwWrite
	.global tiaZpRmwWriteI

iwramPage:
@ The 4K cartridge bank the CPU sees (the 6502 PC points into it). The core charges a taken branch's
@ page-crossing cycle by comparing bit 8 of the HOST address before and after the branch (opBCC..
@ in M6502mac.h), so romWin must sit on a 256-byte boundary: then the host page bits are the
@ 2600's and branch timing is exact. (Until 2026-12 it sat 0x90 bytes past a boundary, which made
@ every branch whose target is 0x70 bytes or less from a 2600 page edge take the wrong number of
@ cycles; that garbled the Activision status lines, see SPEEDUP-NOTES.txt.)
	.global romWin
romWin:	.space 4096
@ The 2600 RAM (RAM $80-$FF is zp[$80-$FF]; the stack uses the same bytes). It follows romWin, so it
@ is on a 256-byte boundary too: a game that runs code from its RAM (E.T.) gets the 2600's page bits
@ for branch timing (translate6502PCToOffset in M6502.s points the PC into zp). (Until 2026-12 it
@ was in vcs.c, 4-byte aligned, and code run from RAM read the wrong memory.)
	.global zp
zp:	.space 512
@----------------------------------------------------------------------------
cartRead:
@----------------------------------------------------------------------------
	tst addy,#0x1000
	beq 1f
	mov r1,addy,lsl#20
	mov r1,r1,lsr#20			@ offset in the 4K cartridge window
	ldr r2,=romHotLo
	ldr r2,[r2]
	cmp r1,r2					@ bank-switch hotspots need C
	bhs 2f
	ldr r2,=romWin
	ldrb r0,[r2,r1]
	bx lr
cartReadIO:					@ A12=0 (the core reads cartridge ROM itself)
1:	tst addy,#0x80
	beq tiaAbsRead
	tst addy,#0x200
	andeq r0,addy,#0x7F			@ RAM $80-$FF (all mirrors)
	orreq r0,r0,#0x80
	ldrbeq r0,[m6502zpage,r0]
	bxeq lr
2:	stmfd sp!,{r2,r3,r12,lr}
	mov r0,addy
	mov r1,cycles
	mov r2,m6502pc				@ (where the next instruction is: vcsRead looks for a timer wait loop)
	bl vcsRead					@ u32 vcsRead(u32 addr, s32 cycles, const u8 *pc)
	ldr r1,=skipCycles			@ the game was only waiting for its timer:
	ldr r2,[r1]					@ move the 6502 clock forward
	cmp r2,#0
	subne cycles,cycles,r2,lsl#8
	movne r2,#0
	strne r2,[r1]
	ldmfd sp!,{r2,r3,r12,lr}
	bx lr
	.pool


@----------------------------------------------------------------------------
cartWrite:
@----------------------------------------------------------------------------
	tst addy,#0x1000
	bne 2f
	tst addy,#0x80
	beq tiaAbsWrite
	tst addy,#0x200
	andeq r1,addy,#0x7F
	orreq r1,r1,#0x80
	strbeq r0,[m6502zpage,r1]
	bxeq lr
2:	stmfd sp!,{r3,lr}			@ cartridge (bank switching) or RIOT timer: C
	mov r1,r0
	mov r0,addy
	mov r3,#4
	mov r2,cycles
	bl vcsWrite					@ u32 vcsWrite(u32 addr, u32 val, s32 cycles, u32 delay): returns addr
	mov r12,r0					@ (addy, which the C call does not keep)
	ldmfd sp!,{r3,lr}
	bx lr


@----------------------------------------------------------------------------
@ TIA writes. The core's counter holds (cycles left in the line - 1) at the start of an instruction
@ (an instruction starts on this line while it is >= 0, i.e. on cycles 0-75), so the cycle of the
@ line a write lands on is 75 - counter + 3 for a zero-page store or + 4 for the others.
@ WSYNC: the write halts the CPU until the next line starts. If the write itself is already on the
@ next line (an instruction started at cycle 74-75), the CPU halts until the end of THAT line.
@ Both set the counter very negative; vcsLine tells them apart by how negative (bits 30-31 are not
@ kept: m6502OutOfCycles sign-extends bit 29; the instruction may still take up to 8 cycles off):
@ WSYNC  $F0000000 | counter (counter >= 0)  -> about -$10000000 (vcsLine: >= -$14000000)
@ late   $E8000000 | flags                   -> about -$18000000 (vcsLine: <  -$14000000)
tiaAbsWrite:				@ r0 = value, addy = address (A7=0)
@----------------------------------------------------------------------------
	and r1,addy,#0x3F
	cmp r1,#0x02
	beq wsyncA
	and r0,r0,#0xFF
	orr r1,r1,r0,lsl#8
#if defined(TRACE)
	orr r1,r1,#0x80				@ TRACE build: bits 6-7 = which path logged the write (vcs.c traceLine)
#endif
	bic r0,cycles,#0xFF
	rsb r0,r0,#79<<8			@ (75 + 4 - counter) << 8
	b tiaLogPut					@ (addy is kept: a read-modify-write writes the same address twice)
@----------------------------------------------------------------------------
tiaZpWriteI:				@ r0 = value, addy = address<<24
@----------------------------------------------------------------------------
	and r1,addy,#0x3F000000
	mov r1,r1,lsr#24
	cmp r1,#0x02
	beq wsyncA
	and r0,r0,#0xFF
	orr r1,r1,r0,lsl#8
#if defined(TRACE)
	orr r1,r1,#0x40				@ TRACE build: zero page indexed path
#endif
	bic r0,cycles,#0xFF
	rsb r0,r0,#79<<8
	b tiaLogPut
@----------------------------------------------------------------------------
tiaPushWrite:				@ r0 = value, r2 = address (PHP/PHA with S below $80)
@----------------------------------------------------------------------------
	mov addy,r2
@----------------------------------------------------------------------------
tiaZpWrite:					@ r0 = value, addy = $00-$7F
@----------------------------------------------------------------------------
	and r1,addy,#0x3F
	cmp r1,#0x02
	beq wsyncZ
	and r0,r0,#0xFF
	orr r1,r1,r0,lsl#8
	bic r0,cycles,#0xFF
	rsb r0,r0,#78<<8			@ (75 + 3 - counter) << 8
tiaLogPut:					@ r1 = register | value<<8, r0 = cycle<<8
	orr r1,r1,r0,lsl#8
	str r1,[sp,#-4]!			@ (at most 26 writes fit in a line)
	bx lr
wsyncZ:						@ WSYNC from a zero-page write (cycle 78 - counter)
	cmp cycles,#2<<8
	blt wsyncLate
	orr cycles,cycles,#0xF0000000	@ WSYNC: stop the CPU until the end of this line (vcsLine
	bx lr							@ sees the very negative cycle count and starts the next at 0)
wsyncA:						@ WSYNC from an absolute-type write (cycle 79 - counter)
	cmp cycles,#3<<8
	orrge cycles,cycles,#0xF0000000
	bxge lr
wsyncLate:					@ the write is on the next line already: halt to the end of that one
	and cycles,cycles,#0xFF		@ (the 6502 flags live in the low byte)
	orr cycles,cycles,#0xE8000000
	bx lr

@----------------------------------------------------------------------------
@ STA/STX/STY $nn and $nn,X/Y to the TIA (from opSTORE in M6502mac.h): r0 = value (clean).
@ They log the write and finish the instruction themselves, saving a call and return.
tiaStoreZp:					@ addy = $00-$7F, 3 cycles
@----------------------------------------------------------------------------
	and r1,addy,#0x3F
	cmp r1,#0x02
	beq 1f
	orr r1,r1,r0,lsl#8
	bic r0,cycles,#0xFF
	rsb r0,r0,#78<<8
	orr r1,r1,r0,lsl#8
	str r1,[sp,#-4]!
	ldrb r0,[m6502pc],#1
	subs cycles,cycles,#3*CYCLE
	ldrpl pc,[m6502ptr,r0,lsl#2]
	b m6502OutOfCycles
1:	bl wsyncZ					@ WSYNC (lr is free: the store ends the instruction here)
	ldrb r0,[m6502pc],#1
	b m6502OutOfCycles
@----------------------------------------------------------------------------
tiaStoreZpI:				@ addy = address<<24, 4 cycles
@----------------------------------------------------------------------------
	and r1,addy,#0x3F000000
	mov r1,r1,lsr#24
	cmp r1,#0x02
	beq 1f
	orr r1,r1,r0,lsl#8
#if defined(TRACE)
	orr r1,r1,#0x40				@ TRACE build: zero page indexed path
#endif
	bic r0,cycles,#0xFF
	rsb r0,r0,#79<<8
	orr r1,r1,r0,lsl#8
	str r1,[sp,#-4]!
	ldrb r0,[m6502pc],#1
	subs cycles,cycles,#4*CYCLE
	ldrpl pc,[m6502ptr,r0,lsl#2]
	b m6502OutOfCycles
1:	bl wsyncA					@ WSYNC
	ldrb r0,[m6502pc],#1
	b m6502OutOfCycles

@----------------------------------------------------------------------------
@ TIA reads: collision latches and buttons, done here instead of in C (same rules as vcsRead).
tiaZpReadS:					@ result sign-extended into m6502nz
@----------------------------------------------------------------------------
	str lr,[sp,#-4]!
	mov r0,addy
	bl tiaRead
	ldr lr,[sp],#4
	mov r0,r0,lsl#24
	mov m6502nz,r0,asr#24
	bx lr
@----------------------------------------------------------------------------
tiaZpReadI:					@ addy = address<<24
@----------------------------------------------------------------------------
	mov r0,addy,lsr#24
	b tiaRead
@----------------------------------------------------------------------------
tiaPopRead:					@ PLA/PLP/RTI with S below $80 (M6502mac.h pop8): r2 = address $00-$7F.
@----------------------------------------------------------------------------
@ The 6502 reads the TIA there. Atlantis points S into the TIA to write ENAM/ENABL with PHP and
@ moves it back with PLA (about 250 a frame), so this stays in IWRAM. The value goes to zp[r2],
@ where pop8 then loads it. Keeps r2 and r3-r12 (uses r0-r1).
	stmfd sp!,{r2,lr}			@ (below the TIA log, and gone again before the next write)
	mov r0,r2
	bl tiaRead
	ldmfd sp!,{r2,lr}
	strb r0,[m6502zpage,r2]
	bx lr
@----------------------------------------------------------------------------
tiaAbsRead:					@ addy = address (A12=0, A7=0)
tiaZpRead:					@ addy = $00-$7F
@----------------------------------------------------------------------------
	mov r0,addy
tiaRead:					@ r0 = address; returns the value in r0, uses r1-r2
	ldr r2,=tiaIo
	tst r0,#0x08
	bne 3f
	ldr r1,[r2,#8]				@ collision latch: cxLastFrame
	ldr r2,[r2,#4]				@ frameNo
	sub r1,r2,r1
	cmp r1,#1					@ collisions are only worked out while the game reads them
	ldr r1,=tiaIo
	str r2,[r1,#8]				@ cxLastFrame = frameNo
	andhi r0,r0,#0x3F			@ they were not: nothing to report
	bxhi lr
	ldr r1,[r1,#12]				@ cx: bit 2r = D7, bit 2r+1 = D6
	and r2,r0,#0x07
	mov r2,r2,lsl#1
	mov r1,r1,lsr r2
	and r2,r1,#1
	and r1,r1,#2
	and r0,r0,#0x3F
	orr r0,r0,r2,lsl#7
	orr r0,r0,r1,lsl#5
	bx lr
3:	ldr r1,[r2,#4]				@ INPT0-5 (reading them also counts for the collisions)
	str r1,[r2,#8]
	and r1,r0,#0x0F
	and r0,r0,#0x3F
	cmp r1,#0x0D
	orreq r0,r0,#0x80			@ INPT5: never pressed
	cmp r1,#0x0C
	ldrbeq r1,[r2,#16]			@ INPT4: fire button
	orreq r0,r0,r1
	bx lr
	.pool

@----------------------------------------------------------------------------
	.align 2
	.global ioSince
	.global frameNo
	.global cxLastFrame
	.global cx
	.global inFire
tiaIo:							@ shared with vcs.c (tiaRead uses fixed offsets)
ioSince:	.word 0
frameNo:	.word 0
cxLastFrame: .word 0xFFFF0000
cx:			.word 0			@ collision latches (bit 2r = D7, bit 2r+1 = D6 of register r)
inFire:		.byte 0x80
	.align 2


	.section .ewram, "ax", %progbits
	.align 2
@----------------------------------------------------------------------------
@ Read-modify-write instructions (M6502mac.h readWriteMem / writeMemRmw). The 6502 writes the old
@ value back on the cycle after the read, then the new value on the next cycle: both writes reach
@ the TIA (the old value is what the TIA read gave: collision bits). Rare (RMW on the TIA, or with
@ absolute addressing): in EWRAM, to keep IWRAM for the stack.
cartWriteRmw:				@ absolute kinds: one cycle passes before each of the two writes.
@----------------------------------------------------------------------------
	sub cycles,cycles,#CYCLE	@ r0 must survive: the instruction goes on with it (the old value
	str r0,rmwR0				@ after the first write, ISB/RRA after the second). The TIA, RIOT
	str lr,rmwLr				@ and cartridge paths of cartWrite do not keep it. (Not on the stack:
	bl cartWrite				@ the TIA log may grow there.)
	ldr r0,rmwR0
	ldr lr,rmwLr
	bx lr
rmwR0:	.word 0
rmwLr:	.word 0
@----------------------------------------------------------------------------
tiaZpRmwRead:				@ $nn (5 cycles): read on cycle 3, old value written on cycle 4
@----------------------------------------------------------------------------
	str lr,[sp,#-4]!
	mov r0,addy
	bl tiaRead
	ldr lr,[sp],#4
	bic r1,cycles,#0xFF
	rsb r2,r1,#79<<8			@ cycle << 8
	and r1,addy,#0x3F
	b rmwOld
@----------------------------------------------------------------------------
tiaZpRmwReadI:				@ $nn,X (6 cycles): addy = address<<24, old value written on cycle 5
@----------------------------------------------------------------------------
	str lr,[sp,#-4]!
	mov r0,addy,lsr#24
	bl tiaRead
	ldr lr,[sp],#4
	bic r1,cycles,#0xFF
	rsb r2,r1,#80<<8
	mov r1,addy,lsr#24
	and r1,r1,#0x3F
rmwOld:						@ r0 = value (kept for the instruction), r1 = register, r2 = cycle << 8
	cmp r1,#0x02
	beq wsyncR
	orr r1,r1,r0,lsl#8
	orr r1,r1,r2,lsl#8
	str r1,[sp,#-4]!
	bx lr
@----------------------------------------------------------------------------
tiaZpRmwWrite:				@ $nn: new value on cycle 5
@----------------------------------------------------------------------------
	bic r2,cycles,#0xFF
	rsb r2,r2,#80<<8
	and r1,addy,#0x3F
	b rmwNew
@----------------------------------------------------------------------------
tiaZpRmwWriteI:				@ $nn,X: new value on cycle 6
@----------------------------------------------------------------------------
	bic r2,cycles,#0xFF
	rsb r2,r2,#81<<8
	mov r1,addy,lsr#24
	and r1,r1,#0x3F
rmwNew:						@ (r0 kept: ISB/RRA go on with it)
	cmp r1,#0x02
	beq wsyncR
	orr r1,r1,r2,lsl#8
	and r2,r0,#0xFF
	orr r1,r1,r2,lsl#8
	str r1,[sp,#-4]!
	bx lr
wsyncR:						@ WSYNC from a read-modify-write (r2 = the write's cycle << 8)
	cmp r2,#76<<8
	orrle cycles,cycles,#0xF0000000
	bxle lr
	b wsyncLate

@----------------------------------------------------------------------------
@ 3F (Tigervision) cartridges: any write to $00-$3F also puts a 2K bank at $1000-$17FF (the games
@ write the TIA at $40-$7F). Only for such a cartridge vcsInit points the STA/STX/STY opcodes with
@ zero-page and absolute addresses here (vcs.c patch3F): each works out its address, tells vcs.c
@ (cart3F) when it is $00-$3F, and goes on to the usual handler, which does the write. Other games
@ never come here, so the TIA write paths above stay as they were.
	.macro st3F name, k, reg, mode
	.global \name
\name:
	ldrb r1,[m6502pc]			@ the operand: $nn or the low byte of $nnnn
	.if \mode == 1				@ $nn,X / $nn,Y
	add r1,r1,\reg,lsr#24
	and r1,r1,#0xFF
	.endif
	.if \mode == 2				@ $nnnn: $00-$3F and its mirrors (A6-A12 = 0)
	ldrb r2,[m6502pc,#1]
	orr r1,r1,r2,lsl#8
	bic r1,r1,#0xE000
	.endif
	cmp r1,#0x40
	bhs 1f
	stmfd sp!,{r3,lr}			@ (below the TIA log; m6502nz lives in r3)
	.if \mode == 1
	ldrb r0,[m6502pc,#-1]		@ STY $nn,X / STA $nn,X / STX $nn,Y
	cmp r0,#0x94
	moveq r0,m6502y,lsr#24
	cmp r0,#0x95
	moveq r0,m6502a,lsr#24
	cmp r0,#0x96
	moveq r0,m6502x,lsr#24
	.else
	mov r0,\reg,lsr#24
	.endif
	bl cart3F					@ void cart3F(u32 value)
	ldmfd sp!,{r3,lr}
1:	ldr r1,=st3FOrig
	ldr pc,[r1,#\k*4]			@ the usual handler
	.endm
	st3F st3F84, 0, m6502y, 0
	st3F st3F85, 1, m6502a, 0
	st3F st3F86, 2, m6502x, 0
	st3F st3F94, 3, m6502x, 1
	st3F st3F95, 4, m6502x, 1
	st3F st3F96, 5, m6502y, 1
	st3F st3F8C, 6, m6502y, 2
	st3F st3F8D, 7, m6502a, 2
	st3F st3F8E, 8, m6502x, 2
	.pool
	.global st3FOrig
st3FOrig:	.space 9*4			@ the core's handlers of those opcodes (vcs.c patch3F)

	.end
