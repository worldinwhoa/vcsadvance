//
//  M6502mac.h
//  ARMM6502
//
#if !__ASSEMBLER__
	#error This header file is only for use in assembly files!
#endif

#include "M6502.i"

#if defined(CPU_2600)
	#define SPROT lsr		/* 2600: stack page = zero page */
#else
	#define SPROT ror
#endif

#if defined(W65C02)
	#define R65C02
#endif
#if defined(R65C02)
	#define M65C02
#endif
;@----------------------------------------------------------------------------

	.macro m6502BailOut			;@ This can be used to exit emulation early.
	orr cycles,cycles,#0xF0000000
	.endm

	.macro m6502FixCycles		;@ Used to fix Cycles after early BailOut.
	mov cycles,cycles,lsl#4
	mov cycles,cycles,asr#4
	.endm

	.macro loadLastBank reg
	ldr \reg,[m6502ptr,#m6502LastBank]
	.endm

	.macro storeLastBank reg
	str \reg,[m6502ptr,#m6502LastBank]
	.endm

	.macro encodePC				;@ Translate m6502pc from M6502 PC to rom offset
	bl translate6502PCToOffset	;@ In=m6502pc, Out=m6502pc,r0=lastBank
	.endm

	.macro reEncodePC			;@ Retranslate m6502pc romoffset
	bl reTranslate6502PCToOffset
	.endm

	.macro encodeP extra	;@ Pack M6502 flags into r0
	and r0,cycles,#CYC_D+CYC_I+CYC_C+CYC_V
	tst m6502nz,#PSR_N
	orrne r0,r0,#N				;@ N
	tst m6502nz,#0xff
	orreq r0,r0,#Z				;@ Z
	orr r0,r0,#\extra			;@ R (& B)
	.endm

	.macro decodePF			;@ Unpack M6502 flags from r0
	bic cycles,cycles,#CYC_D+CYC_I+CYC_C+CYC_V
	bic m6502nz,r0,#0xFD		;@ r0 is signed
	eor m6502nz,m6502nz,#Z
	and r0,r0,#D+I+C+V
	orr cycles,cycles,r0		;@ DICV
	.endm

	.macro getNextOpcode
	ldrb r0,[m6502pc],#1
	.endm

#ifdef CPU_RP2A03
	.equ CYC_MULT, 3
#else
	.equ CYC_MULT, 1
#endif

#if defined(CPU_2600)
;@ 2600: TIA writes are logged, and RIOT timer accesses timed, on the cycle the counter shows when the
;@ access is made (glue.s: zero page = start + 3, the rest = start + 4). For the addressing modes whose
;@ bus access comes later than that, the core takes those cycles off before the access (the
;@ instruction's own count is lower by as much, so the total stays right):
	.equ EAT_IIX, 2		;@ ($nn,X): read or write on cycle 6
	.equ EAT_IIY, 1		;@ ($nn),Y read: cycle 5 (6 when a page is crossed: doIIY adds that one)
	.equ EAT_IIYW, 2	;@ ($nn),Y write: cycle 6
	.equ EAT_AXW, 1		;@ $nnnn,X / $nnnn,Y write: cycle 5 (and the read of a read-modify-write)
	.equ EAT_RMW, 2		;@ read-modify-write, absolute kinds: the old value is written back 1 cycle
						;@ after the read, the new one 1 cycle later (glue.s cartWriteRmw takes each)
#else
	.equ EAT_IIX, 0
	.equ EAT_IIY, 0
	.equ EAT_IIYW, 0
	.equ EAT_AXW, 0
	.equ EAT_RMW, 0
#endif

#ifdef DEBUG
	.macro executeOpcode count
	subs cycles,cycles,#(\count)*CYC_MULT*CYCLE
	b fetchDebug
	.endm

	.macro executeOpcode_c count
	sbcs cycles,cycles,#(\count)*CYC_MULT*CYCLE
	b fetchDebug
	.endm

	.macro executeNext
	getNextOpcode
	b fetchDebug
	.endm
#else
	.macro executeOpcode count
	subs cycles,cycles,#(\count)*CYC_MULT*CYCLE
	ldrpl pc,[m6502ptr,r0,lsl#2]
	b m6502OutOfCycles
	.endm

	.macro executeOpcode_c count
	sbcs cycles,cycles,#(\count)*CYC_MULT*CYCLE
	ldrpl pc,[m6502ptr,r0,lsl#2]
	b m6502OutOfCycles
	.endm

	.macro executeNext
	getNextOpcode
	ldr pc,[m6502ptr,r0,lsl#2]
	.endm
#endif
	.macro fetch count
	getNextOpcode
	executeOpcode \count
	.endm

	.macro fetch_c count	;@ Same as fetch except it adds the Carry (bit 0) also.
	getNextOpcode
	executeOpcode_c \count
	.endm

	.macro eatCycles count
	sub cycles,cycles,#(\count)*CYC_MULT*CYCLE
	.endm

	.macro clearCycles
	mvns r0,cycles,asr#CYC_SHIFT			;@
	addmi cycles,cycles,r0,lsl#CYC_SHIFT	;@ Consume all remaining cycles plus 1.
	.endm

	.macro zeroCycles
	and cycles,cycles,#CYC_MASK	;@ Save CPU bits
	.endm

/*	.macro readMem8
	add r0,m6502ptr,#m6502ReadTbl
	and r1,addy,#0xE000
	mov lr,pc
	ldr pc,[r0,r1,lsr#11]		;@ In: addy,r1=addy&0xe000
0:								;@ Out: r0=val (bits 8-31=0 (LSR,ROR,INC,DEC,ASL)), addy preserved for RMW instructions
	.endm*/

	.macro readMem8
	bl memRead8
	.endm

	.macro readMemABS
	bl memRead8ABS
	.endm

	.macro readMemIIX
	bl memRead8IIX
	.endm

	.macro readMemIIY
	bl memRead8IIY
	.endm

	.macro readMemAIY
	bl memRead8AIY
	.endm

	.macro readMemAIX
	bl memRead8AIX
	.endm

	.macro readMemZInd
	bl memRead8ZInd
	.endm

#if defined(CPU_6510)
	.macro readMemZP
	bl ram_R
	.endm

	.macro readMemZPI
	bl ram_low_R
	.endm
#elif defined(CPU_2600)
	.macro readMemZP			;@ Atari 2600: zero page $00-$7F is the TIA chip, $80-$FF is RAM
	cmp addy,#0x80
	ldrbhs r0,[m6502zpage,addy]
	bllo tiaZpRead
	.endm

	.macro readMemZPI
	cmp addy,#0x80000000
	ldrbhs r0,[m6502zpage,addy,lsr#24]
	bllo tiaZpReadI
	.endm
#else
	.macro readMemZP
	ldrb r0,[m6502zpage,addy]
	.endm

	.macro readMemZPI
	ldrb r0,[m6502zpage,addy,lsr#24]
	.endm
#endif

	.macro readMemZPS
#if defined(CPU_2600)
	cmp addy,#0x80
	ldrsbhs m6502nz,[m6502zpage,addy]
	bllo tiaZpReadS
#else
	ldrsb m6502nz,[m6502zpage,addy]
#endif
	.endm

	.macro readMemIMM
	ldrb r0,[m6502pc],#1
	.endm

	.macro readMemIMMS
	ldrsb m6502nz,[m6502pc],#1
	.endm

	.macro readMem
	.ifeq AddressMode-_ABS
		readMem8
	.endif
	.ifeq AddressMode-_ZP
		readMemZP
	.endif
	.ifeq AddressMode-_ZPI
		readMemZPI
	.endif
	.ifeq AddressMode-_IMM
		readMemIMM
	.endif
	.endm

	.macro readMemS
	.ifeq AddressMode-_ABS
		readMem8
		orr m6502nz,r0,r0,lsl#24
	.endif
	.ifeq AddressMode-_ZP
		readMemZPS
	.endif
	.ifeq AddressMode-_IMM
		readMemIMMS
	.endif
	.endm


/*	.macro writeMem8
	add r2,m6502ptr,#m6502WriteTbl
	and r1,addy,#0xE000
	mov lr,pc
	ldr pc,[r2,r1,lsr#11]		;@ In: addy,r0=val(bits 8-31=?),r1=addy&0xe000(for CDRAM_W)
0:								;@ Out: r0,r1,r2,addy=?
	.endm
*/

	.macro writeMem8
#if defined(CPU_2600)
	bl cartWrite
#else
	bl memWrite8
#endif
	.endm

#if defined(CPU_6510)
	.macro writeMemZP
	bl ram_W
	.endm

	.macro writeMemZPI
	bl ram_low_W
	.endm
#elif defined(CPU_2600)
	.macro writeMemZP
	cmp addy,#0x80
	strbhs r0,[m6502zpage,addy]
	bllo tiaZpWrite
	.endm

	.macro writeMemZPI
	cmp addy,#0x80000000
	strbhs r0,[m6502zpage,addy,lsr#24]
	bllo tiaZpWriteI
	.endm
#else
	.macro writeMemZP
	strb r0,[m6502zpage,addy]
	.endm

	.macro writeMemZPI
	strb r0,[m6502zpage,addy,lsr#24]
	.endm
#endif

	.macro writeMem
	.ifeq AddressMode-_ABS
		writeMem8
	.endif
	.ifeq AddressMode-_ZP
		writeMemZP
	.endif
	.ifeq AddressMode-_ZPI
		writeMemZPI
	.endif
	.endm

	.macro readWriteMem				;@ !! Crazy Maniacs use this feature !!
#if defined(CPU_2600)
	;@ 2600: the old value is written back on the cycle after the read (TIA: logged, see glue.s)
	.ifeq AddressMode-_ABS
		readMem8
		bl cartWriteRmw
	.endif
	.ifeq AddressMode-_ZP
		cmp addy,#0x80
		ldrbhs r0,[m6502zpage,addy]
		bllo tiaZpRmwRead
	.endif
	.ifeq AddressMode-_ZPI
		cmp addy,#0x80000000
		ldrbhs r0,[m6502zpage,addy,lsr#24]
		bllo tiaZpRmwReadI
	.endif
	.exitm
#endif
	.ifeq AddressMode-_ABS
		readMem8
#if defined(M65C02)
		readMem8
#else
		writeMem8
#endif
	.endif
	.ifeq AddressMode-_ZP
		readMemZP
	.endif
	.ifeq AddressMode-_ZPI
		readMemZPI
	.endif
	.endm
;@----------------------------------------------------------------------------

	.macro writeMemRmw				;@ the final write of a read-modify-write instruction
#if defined(CPU_2600)
	.ifeq AddressMode-_ABS
		bl cartWriteRmw
	.endif
	.ifeq AddressMode-_ZP
		cmp addy,#0x80
		strbhs r0,[m6502zpage,addy]
		bllo tiaZpRmwWrite
	.endif
	.ifeq AddressMode-_ZPI
		cmp addy,#0x80000000
		strbhs r0,[m6502zpage,addy,lsr#24]
		bllo tiaZpRmwWriteI
	.endif
#else
	writeMem
#endif
	.endm

	.macro decBranch base, cyc		;@ to decimal-mode ADC/SBC, keeping the instruction's cycle count
#if defined(CPU_2600)
	.if (\cyc) == 2
	bne \base\()2
	.elseif (\cyc) == 3
	bne \base\()3
	.elseif (\cyc) == 4
	bne \base\()4
	.elseif (\cyc) == 5
	bne \base\()5
	.elseif (\cyc) == 6
	bne \base\()6
	.elseif (\cyc) == 7
	bne \base\()7
	.elseif (\cyc) == 8
	bne \base\()8
	.else
	.error "decBranch: no entry for this cycle count"
	.endif
#else
	bne \base
#endif
	.endm

	.macro push16				;@ Push r0
	mov r1,r0,lsr#8
	strb r1,[m6502zpage,m6502sp,SPROT#24]
	sub m6502sp,m6502sp,#0x01000000
	strb r0,[m6502zpage,m6502sp,SPROT#24]
	sub m6502sp,m6502sp,#0x01000000
	.endm						;@ r1,r2=?

	.macro push8 reg
#if defined(CPU_2600)
	;@ the 2600 stack lives in zero page; S below $80 writes the TIA
	mov r2,m6502sp,lsr#24
	cmp r2,#0x80
	strbhs \reg,[m6502zpage,r2]
	bllo tiaPushWrite
#else
	strb \reg,[m6502zpage,m6502sp,SPROT#24]
#endif
	sub m6502sp,m6502sp,#0x01000000
	.endm						;@r2=?

	.macro pop16				;@ Pop m6502pc
	add m6502sp,m6502sp,#0x01000000
	ldrb m6502pc,[m6502zpage,m6502sp,SPROT#24]
	add m6502sp,m6502sp,#0x01000000
	ldrb r0,[m6502zpage,m6502sp,SPROT#24]
	orr m6502pc,m6502pc,r0,lsl#8
	.endm						;@ r0,r1=?

	.macro pop8 reg
	add m6502sp,m6502sp,#0x01000000
	mov r2,m6502sp,SPROT#24
#if defined(CPU_2600)
	;@ the 2600 stack lives in zero page; S below $80 reads the TIA (glue.s tiaPopRead puts the
	;@ value in zp[r2]; until 2026-12 the pop read zp there, which the TIA never writes)
	cmp r2,#0x80
	bllo tiaPopRead
#endif
	ldrsb \reg,[m6502zpage,r2]	;@ Signed for PLA, PLX, PLY, PLP & RTI
	.endm						;@ r2=?

;@----------------------------------------------------------------------------
;@ doXXX: load addy, increment m6502pc


	.equ _IMM,	1				;@ Immediate
	.equ _ZP,	2				;@ Zero page
	.equ _ZPI,	3				;@ Zero page indexed
	.equ _ABS,	4				;@ Absolute

	.macro doABS			;@ Absolute				$nnnn
	.set AddressMode, _ABS
	ldrb addy,[m6502pc],#1
	ldrb r0,[m6502pc],#1
	orr addy,addy,r0,lsl#8
	.endm

	.macro doAIX			;@ Absolute indexed X	$nnnn,X
	.set AddressMode, _ABS
	ldrb addy,[m6502pc],#1
	ldrb r0,[m6502pc],#1
	cmn m6502x,addy,lsl#24
	subcs cycles,cycles,#CYC_MULT*CYCLE	;@ Waste a cycle if address crosses a page
	add addy,addy,m6502x,lsr#24
	add addy,addy,r0,lsl#8
;@	bic addy,addy,#0xff0000
	.endm

	.macro doAIX_W			;@ Absolute indexed X	$nnnn,X; Write
	.set AddressMode, _ABS
	ldrb addy,[m6502pc],#1
	ldrb r0,[m6502pc],#1
	add addy,addy,m6502x,lsr#24
	add addy,addy,r0,lsl#8
;@	bic addy,addy,#0xff0000
	.if EAT_AXW
	sub cycles,cycles,#EAT_AXW*CYCLE
	.endif
	.endm

	.macro doAIY			;@ Absolute indexed Y	$nnnn,Y
	.set AddressMode, _ABS
	ldrb addy,[m6502pc],#1
	ldrb r0,[m6502pc],#1
	cmn m6502y,addy,lsl#24
	subcs cycles,cycles,#CYC_MULT*CYCLE	;@ Waste a cycle if address crosses a page
	add addy,addy,m6502y,lsr#24
	add addy,addy,r0,lsl#8
;@	bic addy,addy,#0xff0000
	.endm

	.macro doAIY_W			;@ Absolute indexed Y	$nnnn,Y; Write
	.set AddressMode, _ABS
	ldrb addy,[m6502pc],#1
	ldrb r0,[m6502pc],#1
	add addy,addy,m6502y,lsr#24
	add addy,addy,r0,lsl#8
;@	bic addy,addy,#0xff0000
	.if EAT_AXW
	sub cycles,cycles,#EAT_AXW*CYCLE
	.endif
	.endm

	.macro doIMM			;@ Immediate			#$nn
	.set AddressMode, _IMM
	.endm

	.macro doIIX			;@ Indexed indirect X	($nn,X)
	.set AddressMode, _ABS
	ldrb r0,[m6502pc],#1
	add r0,m6502x,r0,lsl#24
	ldrb addy,[m6502zpage,r0,lsr#24]
	add r0,r0,#0x01000000
	ldrb r1,[m6502zpage,r0,lsr#24]
	orr addy,addy,r1,lsl#8
	.if EAT_IIX
	sub cycles,cycles,#EAT_IIX*CYCLE
	.endif
	.endm

	.macro doIIY			;@ Indirect indexed Y	($nn),Y
	.set AddressMode, _ABS
	ldrb r0,[m6502pc],#1
	mov r0,r0,lsl#24
	ldrb addy,[m6502zpage,r0,lsr#24]
	add r0,r0,#0x01000000
	ldrb r1,[m6502zpage,r0,lsr#24]
	cmn m6502y,addy,lsl#24
	subcs cycles,cycles,#CYC_MULT*CYCLE	;@ Waste a cycle if address crosses a page
	add addy,addy,m6502y,lsr#24
	add addy,addy,r1,lsl#8
;@	bic addy,addy,#0xff0000
	.if EAT_IIY
	sub cycles,cycles,#EAT_IIY*CYCLE
	.endif
	.endm

	.macro doIIY_W			;@ Indirect indexed Y	($nn),Y; Write
	.set AddressMode, _ABS
	ldrb r0,[m6502pc],#1
	mov r0,r0,lsl#24
	ldrb addy,[m6502zpage,r0,lsr#24]
	add r0,r0,#0x01000000
	ldrb r1,[m6502zpage,r0,lsr#24]
	add addy,addy,m6502y,lsr#24
	add addy,addy,r1,lsl#8
;@	bic addy,addy,#0xff0000
	.if EAT_IIYW
	sub cycles,cycles,#EAT_IIYW*CYCLE
	.endif
	.endm

	.macro doZPI			;@ Zeropage indirect	($nn)
	.set AddressMode, _ABS
	ldrb r0,[m6502pc],#1
	ldrb addy,[r0,m6502zpage]!
	ldrb r1,[r0,#1]
	orr addy,addy,r1,lsl#8
	.endm

	.macro doZ				;@ Zero page			$nn
	.set AddressMode, _ZP
	ldrb addy,[m6502pc],#1
	.endm

#if defined(R65C02)
	.macro doZ2				;@ Zero page			$nn
	.set AddressMode, _ZP
	ldrb addy,[m6502pc],#2	;@ Ugly thing for BBR/BBS
	.endm
#endif

	.macro doZIX			;@ Zero page indexed X	$nn,X
	.set AddressMode, _ZP
	ldrb addy,[m6502pc],#1
	add addy,m6502x,addy,lsl#24
	mov addy,addy,lsr#24
	.endm

	.macro doZIXf			;@ Zero page indexed X	$nn,X
	.set AddressMode, _ZPI
	ldrb addy,[m6502pc],#1
	add addy,m6502x,addy,lsl#24
	.endm

	.macro doZIY			;@ Zero page indexed Y	$nn,Y
	.set AddressMode, _ZP
	ldrb addy,[m6502pc],#1
	add addy,m6502y,addy,lsl#24
	mov addy,addy,lsr#24
	.endm

	.macro doZIYf			;@ Zero page indexed Y	$nn,Y
	.set AddressMode, _ZPI
	ldrb addy,[m6502pc],#1
	add addy,m6502y,addy,lsl#24
	.endm

;@----------------------------------------------------------------------------

	.macro opKIL					;@ Lock cpu
	mov r11,r11
	b m6502StpWai
	.endm

	.macro opADC cyc
#ifndef CPU_RP2A03
	tst cycles,#CYC_D
	decBranch opADC_Dec \cyc
#endif
	tst cycles,cycles,lsr#1        	;@ Get C
	subcs r0,r0,#0x00000100
	orr cycles,cycles,#CYC_C+CYC_V	;@ Prepare C & V
	adcs m6502a,m6502a,r0,ror#8
	bicvc cycles,cycles,#CYC_V		;@ V
	getNextOpcode
	mov m6502nz,m6502a,asr#24		;@ NZ
	executeOpcode_c \cyc
	.endm

#ifndef CPU_RP2A03
#if defined(M65C02)
	.macro opADCD cyc
	tst cycles,cycles,lsr#1        	;@ Get C

	mov r1,r0,lsl#28
	subcs r1,r1,#0xF0000001
	adcs m6502a,r1,m6502a,ror#28
	cmncc m6502a,#0x60000000
	addcs m6502a,m6502a,#0x60000000

	orr cycles,cycles,#CYC_C+CYC_V	;@ Prepare C & V

	mov r0,r0,lsr#4
	subcs r0,r0,#0x00000010
	mov m6502a,m6502a,ror#4
	adcs m6502a,m6502a,r0,ror#4
	bicvc cycles,cycles,#CYC_V		;@ V is set after high addition, before fixup
	cmncc m6502a,#0x60000000
	addcs m6502a,m6502a,#0x60000000
	getNextOpcode
	mov m6502nz,m6502a,asr#24		;@ N & Z is after fixup
	executeOpcode_c \cyc
	.endm
#else
	.macro opADCD cyc
	tst cycles,cycles,lsr#1        	;@ Get C
	adc m6502nz,r0,m6502a,lsr#24	;@ Z is set with normal addition

	mov r1,r0,lsl#28
	subcs r1,r1,#0xF0000001
	adcs m6502a,r1,m6502a,ror#28
	cmncc m6502a,#0x60000000
	addcs m6502a,m6502a,#0x60000000

	orr cycles,cycles,#CYC_C+CYC_V	;@ Prepare C & V

	mov r0,r0,lsr#4
	subcs r0,r0,#0x00000010
	mov m6502a,m6502a,ror#4
	adcs m6502a,m6502a,r0,ror#4
	orrmi m6502nz,m6502nz,#PSR_N	;@ N & V is set after high addition, before fixup
	bicvc cycles,cycles,#CYC_V		;@ V
	cmncc m6502a,#0x60000000
	addcs m6502a,m6502a,#0x60000000
	fetch_c \cyc
	.endm
#endif
#endif // !CPU_RP2A03

	.macro opAND cyc
	and m6502a,m6502a,r0,lsl#24
	getNextOpcode
	mov m6502nz,m6502a,asr#24		;@ NZ
	executeOpcode \cyc
	.endm

	.macro opARR cyc
	readMem
	and r1,m6502a,r0,lsl#24
	tst cycles,cycles,lsr#1			;@ Get C
	orr cycles,cycles,#CYC_C+CYC_V	;@ Prepare C & V
	mov m6502a,r1,rrx
	eor r0,m6502a,r1
	tst r0,#0x40000000
	biceq cycles,cycles,#CYC_V		;@ V
	mov m6502nz,m6502a,asr#24		;@ NZ
#ifndef CPU_RP2A03
	tst cycles,#CYC_D
	bne .F0
#endif
	tst m6502a,m6502a,lsr#31
	b .F1
.F0:
	mov m6502a,m6502a,ror#28
	and r0,r1,#0x0F000000
	cmp r0,#0x05000000
	addpl m6502a,m6502a,#0x60000000
	mov m6502a,m6502a,ror#4
	and r0,r1,#0xF0000000
	cmp r0,#0x50000000
	addcs m6502a,m6502a,#0x60000000
.F1:
	and m6502a,m6502a,#0xff000000
	fetch_c \cyc
	.endm

	.macro opASL cyc
	readWriteMem
	 mov cycles,cycles,lsr#1		;@ Get C
	 add r0,r0,r0
	 orrs m6502nz,r0,r0,lsl#24		;@ NZ
	 adc cycles,cycles,cycles		;@ Set C
	writeMemRmw
	fetch \cyc
	.endm

#if defined(R65C02)
	.macro opBBR bit
	doZ2
	readMemZP
	tst r0,#1<<(\bit)
	bne noBBranch
	ldrsbeq r0,[m6502pc,#-1]
	addeq m6502pc,m6502pc,r0
	fetch 6
	.endm

	.macro opBBRx bit
	doZ2
	readMemZP
	tst r0,#1<<(\bit)
	bne noBBranch
	ldrsbeq r0,[m6502pc,#-1]
	addeq m6502pc,m6502pc,r0
	cmp r0,#-3
	andeq cycles,cycles,#CYC_MASK	;@ Save CPU bits
	fetch 6
	.endm

	.macro opBBS bit
	doZ2
	readMemZP
	tst r0,#1<<(\bit)
	beq noBBranch
	ldrsbne r0,[m6502pc,#-1]
	addne m6502pc,m6502pc,r0
	fetch 6
	.endm

	.macro opBBSx bit
	doZ2
	readmemzp
	tst r0,#1<<(\bit)
	beq noBBranch
	ldrsbne r0,[m6502pc,#-1]
	addne m6502pc,m6502pc,r0
	cmp r0,#-3
	andeq cycles,cycles,#CYC_MASK	;@ Save CPU bits
	fetch 6
	.endm
#endif // defined(R65C02)
#if defined(M65C02)
	.macro opBITimm
	and r0,r0,m6502a,lsr#24			;@ Z
	and m6502nz,m6502nz,0x80000000	;@ Keep old N
	orr m6502nz,m6502nz,r0			;@ Z
	getNextOpcode
	executeOpcode 2
	.endm
#endif // defined(M65C02)

	.macro opBIT cyc
	bic cycles,cycles,#CYC_V		;@ Clear V
	tst r0,#V
	and m6502nz,r0,m6502a,lsr#24	;@ Z
	orr m6502nz,m6502nz,r0,lsl#24	;@ N
	getNextOpcode
	orrne cycles,cycles,#CYC_V		;@ V
	executeOpcode \cyc
	.endm

	.macro opBCC
	ldrsb r0,[m6502pc],#1
	tst cycles,#CYC_C				;@ Test Carry
	mov r1,m6502pc,lsl#23			;@ Prepare check of page crossing
	subeq cycles,cycles,#CYC_MULT*CYCLE
	addeq m6502pc,m6502pc,r0
	eors r1,r1,m6502pc,lsl#23		;@ Check page crossing
	submi cycles,cycles,#CYC_MULT*CYCLE
	fetch 2
	.endm

	.macro opBCS
	ldrsb r0,[m6502pc],#1
	tst cycles,#CYC_C				;@ Test Carry
	mov r1,m6502pc,lsl#23			;@ Prepare check of page crossing
	subne cycles,cycles,#CYC_MULT*CYCLE
	addne m6502pc,m6502pc,r0
	eors r1,r1,m6502pc,lsl#23		;@ Check page crossing
	submi cycles,cycles,#CYC_MULT*CYCLE
	fetch 2
	.endm

	.macro opBEQ
	ldrsb r0,[m6502pc],#1
	tst m6502nz,#0xff
	mov r1,m6502pc,lsl#23			;@ Prepare check of page crossing
	subeq cycles,cycles,#CYC_MULT*CYCLE
	addeq m6502pc,m6502pc,r0
	eors r1,r1,m6502pc,lsl#23		;@ Check page crossing
	submi cycles,cycles,#CYC_MULT*CYCLE
	fetch 2
	.endm

	.macro opBMI
	ldrsb r0,[m6502pc],#1
	tst m6502nz,#0x80000000
	mov r1,m6502pc,lsl#23			;@ Prepare check of page crossing
	subne cycles,cycles,#CYC_MULT*CYCLE
	addne m6502pc,m6502pc,r0
	eors r1,r1,m6502pc,lsl#23		;@ Check page crossing
	submi cycles,cycles,#CYC_MULT*CYCLE
	fetch 2
	.endm

	.macro opBNE
	ldrsb r0,[m6502pc],#1
	tst m6502nz,#0xff
	mov r1,m6502pc,lsl#23			;@ Prepare check of page crossing
	subne cycles,cycles,#CYC_MULT*CYCLE
	addne m6502pc,m6502pc,r0
	eors r1,r1,m6502pc,lsl#23		;@ Check page crossing
	submi cycles,cycles,#CYC_MULT*CYCLE
	fetch 2
	.endm

	.macro opBPL
	ldrsb r0,[m6502pc],#1
	tst m6502nz,#0x80000000
	mov r1,m6502pc,lsl#23			;@ Prepare check of page crossing
	subeq cycles,cycles,#CYC_MULT*CYCLE
	addeq m6502pc,m6502pc,r0
	eors r1,r1,m6502pc,lsl#23		;@ Check page crossing
	submi cycles,cycles,#CYC_MULT*CYCLE
	fetch 2
	.endm

	.macro opBVC
	ldrsb r0,[m6502pc],#1
	tst cycles,#CYC_V
	mov r1,m6502pc,lsl#23			;@ Prepare check of page crossing
	subeq cycles,cycles,#CYC_MULT*CYCLE
	addeq m6502pc,m6502pc,r0
	eors r1,r1,m6502pc,lsl#23		;@ Check page crossing
	submi cycles,cycles,#CYC_MULT*CYCLE
	fetch 2
	.endm

	.macro opBVS
	ldrsb r0,[m6502pc],#1
	tst cycles,#CYC_V
	mov r1,m6502pc,lsl#23			;@ Prepare check of page crossing
	subne cycles,cycles,#CYC_MULT*CYCLE
	addne m6502pc,m6502pc,r0
	eors r1,r1,m6502pc,lsl#23		;@ Check page crossing
	submi cycles,cycles,#CYC_MULT*CYCLE
	fetch 2
	.endm

	.macro opCOMP reg cyc
	subs m6502nz,\reg,r0,lsl#24
	orr cycles,cycles,#CYC_C		;@ Prepare C
	getNextOpcode
	mov m6502nz,m6502nz,asr#24		;@ NZ
	executeOpcode_c \cyc
	.endm

	.macro opDCP cyc				;@ Decrease Compare
	readWriteMem
	sub r0,r0,#1
	subs m6502nz,m6502a,r0,lsl#24
	mov m6502nz,m6502nz,asr#24		;@ NZ
	orr cycles,cycles,#CYC_C		;@ Prepare C
	biccc cycles,cycles,#CYC_C
	writeMemRmw
	fetch \cyc
	.endm

	.macro opDEC cyc
	readWriteMem
	sub r0,r0,#1
	orr m6502nz,r0,r0,lsl#24		;@ NZ
	writeMemRmw
	fetch \cyc
	.endm

	.macro opEOR cyc
	eor m6502a,m6502a,r0,lsl#24
	getNextOpcode
	mov m6502nz,m6502a,asr#24		;@ NZ
	executeOpcode \cyc
	.endm


	.macro opINC cyc
	readWriteMem
	add r0,r0,#1
	orr m6502nz,r0,r0,lsl#24		;@ NZ
	writeMemRmw
	fetch \cyc
	.endm

	.macro opISB cyc
	readWriteMem
	add r0,r0,#0x01
	and r0,r0,#0xFF					;@ This is only needed for decimal mode.
	writeMemRmw
#ifndef CPU_RP2A03
	tst cycles,#CYC_D
	decBranch opSBC_Dec \cyc
#endif
	tst cycles,cycles,lsr#1			;@ Get C
	sbcs m6502a,m6502a,r0,lsl#24
	and m6502a,m6502a,#0xff000000
	mov m6502nz,m6502a,asr#24	 	;@ NZ
	orr cycles,cycles,#CYC_C+CYC_V	;@ Prepare C & V
	bicvc cycles,cycles,#CYC_V		;@ V
	fetch_c \cyc
	.endm

	.macro opLAS cyc
	and m6502a,m6502sp,r0,lsl#24
	and m6502x,m6502sp,r0,lsl#24
	orr m6502sp,m6502a,#1
	getNextOpcode
	mov m6502nz,m6502a,asr#24
	executeOpcode \cyc
	.endm

	.macro opLAX cyc
	readMemS
	mov m6502a,m6502nz,lsl#24
	getNextOpcode
	mov m6502x,m6502nz,lsl#24
	executeOpcode \cyc
	.endm

	.macro opLOAD reg cyc
	readMemS
	getNextOpcode
	mov \reg,m6502nz,lsl#24
	executeOpcode \cyc
	.endm

	.macro opLoadAbsX reg cyc
	readMemAIX
	orr m6502nz,r0,r0,lsl#24
	getNextOpcode
	mov \reg,m6502nz,lsl#24
	executeOpcode \cyc
	.endm

	.macro opLSR cyc
#if defined(CPU_2600)
	.set LsrGeneric, 1					;@ 2600: zero page can be the TIA, take the general path
#else
	.set LsrGeneric, 0
#endif
	.if LsrGeneric || (AddressMode == _ABS)
		readWriteMem
		movs r0,r0,lsr#1
		orr cycles,cycles,#CYC_C	;@ Prepare C
		biccc cycles,cycles,#CYC_C
		mov m6502nz,r0				;@ Z, (N=0)
		writeMemRmw
		fetch \cyc
		.exitm
	.endif
	.ifeq AddressMode-_ZP
		ldrb m6502nz,[m6502zpage,addy]
		orr cycles,cycles,#CYC_C	;@ Prepare C
		movs m6502nz,m6502nz,lsr#1	;@ Z, (N=0)
		getNextOpcode
		strb m6502nz,[m6502zpage,addy]
		executeOpcode_c \cyc
	.endif
	.ifeq AddressMode-_ZPI
		ldrb m6502nz,[m6502zpage,addy,lsr#24]
		orr cycles,cycles,#CYC_C	;@ Prepare C
		movs m6502nz,m6502nz,lsr#1	;@ Z, (N=0)
		getNextOpcode
		strb m6502nz,[m6502zpage,addy,lsr#24]
		executeOpcode_c \cyc
	.endif
	.endm

	.macro opLXA cyc
	readMem
#ifdef CPU_RP2A03
	orr m6502a,m6502a,#0xFF000000
#else
	orr m6502a,m6502a,#0xEE000000
#endif
	and m6502a,m6502a,r0,lsl#24
	mov m6502x,m6502a
	getNextOpcode
	mov m6502nz,m6502a,asr#24		;@ NZ
	executeOpcode \cyc
	.endm

	.macro opORA cyc
	orr m6502a,m6502a,r0,lsl#24
	getNextOpcode
	mov m6502nz,m6502a,asr#24		;@ NZ
	executeOpcode \cyc
	.endm

	.macro opRLA cyc
	readWriteMem
	movs cycles,cycles,lsr#1		;@ Get C
	adc r0,r0,r0
	ands m6502a,m6502a,r0,lsl#24
	mov m6502nz,m6502a,asr#24		;@ NZ
	adc cycles,cycles,cycles		;@ Set C
	writeMemRmw
	fetch \cyc
	.endm

	.macro opRMB bit
	doZ
	readMemZP
	bic r0,r0,#1<<(\bit)
	writeMemZP
	fetch 5
	.endm

	.macro opROL cyc
	readWriteMem
	movs cycles,cycles,lsr#1		;@ Get C
	adc r0,r0,r0
	orrs m6502nz,r0,r0,lsl#24		;@ NZ
	adc cycles,cycles,cycles		;@ Set C
	writeMemRmw
	fetch \cyc
	.endm

	.macro opROR cyc
	readWriteMem
	movs cycles,cycles,lsr#1		;@ Get C
	orrcs r0,r0,#0x100
	movs r0,r0,lsr#1
	adc cycles,cycles,cycles		;@ Set C
	orr m6502nz,r0,r0,lsl#24		;@ NZ
	writeMemRmw
	fetch \cyc
	.endm

	.macro opRRA cyc
	readWriteMem
	movs cycles,cycles,lsr#1		;@ Get C
	orrcs r0,r0,#0x100
	movs r0,r0,lsr#1
	adc cycles,cycles,cycles		;@ Set C
	writeMemRmw
#ifndef CPU_RP2A03
	tst cycles,#CYC_D
	decBranch opADC_Dec \cyc
#endif
	tst cycles,cycles,lsr#1			;@ Get C
	subcs r0,r0,#0x00000100
	adcs m6502a,m6502a,r0,ror#8
	mov m6502nz,m6502a,asr#24		;@ NZ
	orr cycles,cycles,#CYC_C+CYC_V	;@ Prepare C & V
	bicvc cycles,cycles,#CYC_V		;@ V
	fetch_c \cyc
	.endm

	.macro opSAX cyc
#if defined(CPU_2600)
	and r0,m6502a,m6502x
	opSTORE r0 \cyc
#else
	and r0,m6502a,m6502x
	mov r0,r0,lsr#24
	writeMem
	fetch \cyc
#endif
	.endm

	.macro opSBC cyc
#ifndef CPU_RP2A03
	tst cycles,#CYC_D
	decBranch opSBC_Dec \cyc
#endif
	tst cycles,cycles,lsr#1			;@ Get C
	sbcs m6502a,m6502a,r0,lsl#24
	orr cycles,cycles,#CYC_C+CYC_V	;@ Prepare C & V
	and m6502a,m6502a,#0xff000000
	bicvc cycles,cycles,#CYC_V		;@ V
	getNextOpcode
	mov m6502nz,m6502a,asr#24		;@ NZ
	executeOpcode_c \cyc
	.endm

#ifndef CPU_RP2A03
#if defined(M65C02)
	.macro opSBCD cyc
	tst cycles,cycles,lsr#1			;@ Get C
	subcc r0,r0,#0x00000100
	eor r1,r0,m6502a,lsr#24
	sbcs m6502a,m6502a,r0,ror#8
	eor r1,r1,m6502a,lsr#24
	subcc m6502a,m6502a,#0x60000000
	orr cycles,cycles,#CYC_C+CYC_V	;@ Prepare C & V
	bicvc cycles,cycles,#CYC_V		;@ V
	tst r1,#0x10					;@ This should not change C
	subne m6502a,m6502a,#0x06000000

	getNextOpcode
	mov m6502nz,m6502a,asr#24 		;@ NZ
	executeOpcode_c \cyc
	.endm
#else
	.macro opSBCD cyc
	tst cycles,cycles,lsr#1			;@ Get C
	subcc r0,r0,#0x00000100
	sbcs m6502a,m6502a,r0,ror#8
	mov m6502nz,m6502a,asr#24 		;@ NZ
	bic cycles,cycles,#CYC_C+CYC_V	;@ Clear C & V
	orrcs cycles,cycles,#CYC_C		;@ C
	orrvs cycles,cycles,#CYC_V		;@ V
	subcc m6502a,m6502a,#0x60000000

	mov m6502a,m6502a,ror#28
	mvn r0,r0,ror#31
	cmp m6502a,r0,lsl#27
	subcs m6502a,m6502a,#0x60000000
	getNextOpcode
	mov m6502a,m6502a,ror#4
	executeOpcode \cyc
	.endm
#endif
#endif // !CPU_RP2A03

	.macro opSBX cyc
	readMem
	and m6502x,m6502x,m6502a
	subs m6502x,m6502x,r0,lsl#24
	mov m6502nz,m6502x,asr#24	 	;@ NZ
	getNextOpcode
	orr cycles,cycles,#CYC_C		;@ Prepare C
	executeOpcode_c \cyc
	.endm

	.macro opSHA_ABS_Y cyc
	ldrb addy,[m6502pc],#1
	ldrb r1,[m6502pc],#1
	adds addy,m6502y,addy,lsl#24

	add r0,r1,#0x01
	and r0,r0,m6502x,lsr#24
	and r0,r0,m6502a,lsr#24

	orrcc addy,addy,r1
	orrcs addy,addy,r0
	mov addy,addy,ror#24
	writeMem
	fetch \cyc
	.endm

	.macro opSHA_IND_Y cyc
	ldrb r0,[m6502pc],#1
	ldrb addy,[r0,m6502zpage]!
	ldrb r1,[r0,#1]
	adds addy,m6502y,addy,lsl#24

	add r0,r1,#0x01
	and r0,r0,m6502x,lsr#24
	and r0,r0,m6502a,lsr#24

	orrcc addy,addy,r1
	orrcs addy,addy,r0
	mov addy,addy,ror#24
	writeMem
	fetch \cyc
	.endm

	.macro opSHS_ABS_Y cyc
	ldrb addy,[m6502pc],#1
	ldrb r1,[m6502pc],#1
	adds addy,m6502y,addy,lsl#24

	add r0,r1,#0x01
	and m6502sp,m6502x,m6502a
	and r0,r0,m6502sp,lsr#24

	orrcc addy,addy,r1
	orrcs addy,addy,r0
	mov addy,addy,ror#24
	writeMem

	orr m6502sp,m6502sp,#1			;@ Set back Stack page.
	fetch \cyc
	.endm

	.macro opSHX_ABS_Y cyc
	ldrb addy,[m6502pc],#1
	ldrb r1,[m6502pc],#1
	adds addy,m6502y,addy,lsl#24

	add r0,r1,#0x01
	and r0,r0,m6502x,lsr#24

	orrcc addy,addy,r1
	orrcs addy,addy,r0
	mov addy,addy,ror#24
	writeMem
	fetch \cyc
	.endm

	.macro opSHY_ABS_X cyc
	ldrb addy,[m6502pc],#1
	ldrb r1,[m6502pc],#1
	adds addy,m6502x,addy,lsl#24

	add r0,r1,#0x01
	and r0,r0,m6502y,lsr#24

	orrcc addy,addy,r1
	orrcs addy,addy,r0
	mov addy,addy,ror#24
	writeMem
	fetch \cyc
	.endm

	.macro opSLO cyc
	readWriteMem
	add r0,r0,r0
	orrs m6502a,m6502a,r0,lsl#24
	mov m6502nz,m6502a,asr#24		;@ NZ
	orr cycles,cycles,#CYC_C		;@ Prepare C
	biccc cycles,cycles,#CYC_C		;@ C
	writeMemRmw
	fetch \cyc
	.endm

	.macro opSMB bit
	doZ
	readMemZP
	orr r0,r0,#1<<(\bit)
	writeMemZP
	fetch 5
	.endm

	.macro opSRE cyc
	readWriteMem
	movs r0,r0,lsr#1
	eor m6502a,m6502a,r0,lsl#24
	mov m6502nz,m6502a,asr#24		;@ NZ
	orr cycles,cycles,#CYC_C		;@ Prepare C
	biccc cycles,cycles,#CYC_C		;@ C
	writeMemRmw
	fetch \cyc
	.endm

	.macro opSTORE reg cyc
	mov r0,\reg,lsr#24
#if defined(CPU_2600)
	;@ 2600: a zero-page store to the TIA jumps to glue.s, which logs it and fetches the next opcode
	.ifeq AddressMode-_ZP
	cmp addy,#0x80
	bcc tiaStoreZp
	strb r0,[m6502zpage,addy]
	fetch \cyc
	.exitm
	.endif
	.ifeq AddressMode-_ZPI
	cmp addy,#0x80000000
	bcc tiaStoreZpI
	strb r0,[m6502zpage,addy,lsr#24]
	fetch \cyc
	.exitm
	.endif
#endif
	writeMem
	fetch \cyc
	.endm

	.macro opSTZ cyc
	mov r0,#0
	writeMem
	fetch \cyc
	.endm

#if defined(M65C02)
	.macro opTRB cyc
	readMem
	and r1,r0,m6502a,lsr#24			;@ Flags
	bic r0,r0,m6502a,lsr#24			;@ Result
	bic m6502nz,m6502nz,#0xFF
	orr m6502nz,m6502nz,r1			;@ Z
	writeMem
	fetch \cyc
	.endm

	.macro opTSB cyc
	readMem
	and r1,r0,m6502a,lsr#24			;@ Flags
	orr r0,r0,m6502a,lsr#24			;@ Result
	bic m6502nz,m6502nz,#0xFF
	orr m6502nz,m6502nz,r1			;@ Z
	writeMem
	fetch \cyc
	.endm
#endif // defined(M65C02)

;@----------------------------------------------------------------------------
