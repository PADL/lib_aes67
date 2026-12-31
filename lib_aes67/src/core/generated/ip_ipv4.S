	.issue_mode single
	.file	"ip_ipv4.cpp"
	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI0_0:
	.long	65536
	.text
	.globl	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE
	.p2align	1
	.type	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE,@function
	.cc_top _ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.function,_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE
	.p2align 2
_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	mov r1, r0
	ldaw r4, sp[1]
	ldc r5, 20
	mov r0, r4
	mov r2, r5
	bl memcpy
	ldc r0, 0
	mkmsk r2, 1
	mov r1, r0
.LBB0_1:
	lsu r3, r0, r5
	bf r3, .LBB0_2
	add r3, r4, r0
	ld8u r11, r4[r0]
	shl r11, r11, 8
	ld8u r3, r3[r2]
	or r3, r11, r3
	add r1, r3, r1
	add r0, r0, 2
	bu .LBB0_1
.LBB0_2:
	ldw r0, cp[.LCPI0_0]
.LBB0_3:
	lsu r2, r1, r0
	bt r2, .LBB0_5
	shr r2, r1, 16
	zext r1, 16
	add r1, r1, r2
	bu .LBB0_3
.LBB0_5:
	mkmsk r0, 16
	andnot r0, r1
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom _ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.function
.Lfunc_end0:
	.size	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE, .Lfunc_end0-_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE

	.globl	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE
	.p2align	1
	.type	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE,@function
	.cc_top _ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.function,_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE
	.p2align 2
_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r4, r0
	ldc r5, 11
	ldc r0, 0
	st8 r0, r4[r5]
	ldc r6, 10
	st8 r0, r4[r6]
	mov r0, r4
	bl _ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE
	byterev r0, r0
	shr r1, r0, 16
	shr r0, r0, 24
	st8 r0, r4[r5]
	st8 r1, r4[r6]
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.function
.Lfunc_end1:
	.size	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE, .Lfunc_end1-_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE

	.globl	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE
	.p2align	1
	.type	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE,@function
	.cc_top _ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.function,_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE
	.p2align 2
_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE:
	ENTSP_lu6 2
	bl _ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE
	eq r0, r0, 0
	retsp 2
	.cc_bottom _ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.function
.Lfunc_end2:
	.size	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE, .Lfunc_end2-_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE

	.globl	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.nstackwords
	.weak	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.nstackwords
	.set	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.nstackwords,((memcpy.nstackwords) + 8)
	.globl	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxcores
	.weak	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxcores
	.set	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxcores,memcpy.maxcores $M 1
	.globl	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxtimers
	.weak	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxtimers
	.set	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxtimers,memcpy.maxtimers $M 0
	.globl	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxchanends
	.weak	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxchanends
	.set	_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxchanends,memcpy.maxchanends $M 0
	.globl	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.nstackwords
	.weak	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.nstackwords
	.set	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.nstackwords,((_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.nstackwords) + 4)
	.globl	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxcores
	.weak	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxcores
	.set	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxcores,_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxcores $M 1
	.globl	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxtimers
	.weak	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxtimers
	.set	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxtimers,_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxtimers $M 0
	.globl	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxchanends
	.weak	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxchanends
	.set	_ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxchanends,_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxchanends $M 0
	.globl	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.nstackwords
	.weak	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.nstackwords
	.set	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.nstackwords,((_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.nstackwords) + 2)
	.globl	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.maxcores
	.weak	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.maxcores
	.set	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.maxcores,_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxcores $M 1
	.globl	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.maxtimers
	.weak	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.maxtimers
	.set	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.maxtimers,_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxtimers $M 0
	.globl	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.maxchanends
	.weak	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.maxchanends
	.set	_ZN9statusbar2ip20verify_ipv4_checksumERKNS0_10IPv4HeaderE.maxchanends,_ZN9statusbar2ip23calculate_ipv4_checksumERKNS0_10IPv4HeaderE.maxchanends $M 0
