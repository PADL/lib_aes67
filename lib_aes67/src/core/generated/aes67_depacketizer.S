	.issue_mode single
	.file	"aes67_depacketizer.cpp"
	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI0_0:
	.long	65537
	.text
	.globl	_ZN4padl5aes6712Depacketizer5resetEv
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer5resetEv,@function
	.cc_top _ZN4padl5aes6712Depacketizer5resetEv.function,_ZN4padl5aes6712Depacketizer5resetEv
	.p2align 2
_ZN4padl5aes6712Depacketizer5resetEv:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r4, r0
	ldc r0, 32
	ld8u r0, r4[r0]
	eq r0, r0, 1
	ldc r5, 0
	bf r0, .LBB0_2
	ldaw r0, r4[8]
	st8 r5, r0[r5]
.LBB0_2:
	stw r5, r4[9]
	ldc r0, 48
	add r0, r4, r0
	ldc r1, 52
	add r1, r4, r1
	stw r5, r0[0]
	ldc r0, 2
	stw r0, r1[0]
	ldc r0, 56
	add r0, r4, r0
	stw r5, r0[0]
	ldc r0, 60
	add r0, r4, r0
	stw r5, r0[0]
	ldc r0, 64
	add r0, r4, r0
	ldw r1, cp[.LCPI0_0]
	stw r1, r0[0]
	ldc r0, 68
	add r0, r4, r0
	stw r5, r0[0]
	ldc r0, 72
	st8 r5, r4[r0]
	ldc r0, 74
	add r0, r4, r0
	ldc r2, 26
	mov r1, r5
	bl memset
	ldc r0, 208
	add r0, r4, r0
	stw r5, r0[0]
	ldc r0, 224
	st8 r5, r4[r0]
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZN4padl5aes6712Depacketizer5resetEv.function
.Lfunc_end0:
	.size	_ZN4padl5aes6712Depacketizer5resetEv, .Lfunc_end0-_ZN4padl5aes6712Depacketizer5resetEv

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI1_0:
	.long	65537
	.text
	.globl	_ZN4padl5aes6712Depacketizer16restart_sequenceEv
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer16restart_sequenceEv,@function
	.cc_top _ZN4padl5aes6712Depacketizer16restart_sequenceEv.function,_ZN4padl5aes6712Depacketizer16restart_sequenceEv
	.p2align 2
_ZN4padl5aes6712Depacketizer16restart_sequenceEv:
	ENTSP_lu6 2
	ldc r1, 48
	add r2, r0, r1
	ldc r1, 52
	add r3, r0, r1
	ldc r1, 0
	stw r1, r2[0]
	ldc r2, 2
	stw r2, r3[0]
	ldc r2, 56
	add r2, r0, r2
	stw r1, r2[0]
	ldc r2, 60
	add r2, r0, r2
	stw r1, r2[0]
	ldc r2, 64
	add r2, r0, r2
	ldw r3, cp[.LCPI1_0]
	stw r3, r2[0]
	ldc r2, 68
	add r2, r0, r2
	stw r1, r2[0]
	ldc r2, 72
	st8 r1, r0[r2]
	ldc r2, 74
	add r0, r0, r2
	ldc r2, 26
	bl memset
	retsp 2
	.cc_bottom _ZN4padl5aes6712Depacketizer16restart_sequenceEv.function
.Lfunc_end1:
	.size	_ZN4padl5aes6712Depacketizer16restart_sequenceEv, .Lfunc_end1-_ZN4padl5aes6712Depacketizer16restart_sequenceEv

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI2_0:
	.long	65537
	.text
	.globl	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy,@function
	.cc_top _ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.function,_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy
	.p2align 2
_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy:
	ENTSP_lu6 18
	stw r4, sp[16]
	stw r5, sp[15]
	stw r6, sp[14]
	stw r7, sp[13]
	stw r8, sp[12]
	stw r9, sp[11]
	stw r10, sp[10]
	mkmsk r8, 1
	ld8u r11, r2[r8]
	zext r11, 7
	ldc r4, 12
	ld8u r4, r1[r4]
	eq r11, r11, r4
	ldc r4, 0
	bf r11, .LBB2_12
	ldw r9, r2[4]
	ldc r8, 2
	bf r9, .LBB2_12
	add r11, r1, 2
	ld16s r5, r11[r4]
	ld8u r6, r1[r4]
	mkmsk r10, 2
	lsu r7, r10, r6
	mov r11, r4
	bt r7, .LBB2_4
	ldaw r11, cp[.Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5]
	ldw r11, r11[r6]
.LBB2_4:
	zext r5, 16
	mul r11, r11, r5
	remu r11, r9, r11
	bt r11, .LBB2_12
	stw r7, sp[9]
	bt r7, .LBB2_6
	ldaw r11, cp[.Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5]
	ldw r11, r11[r6]
	bu .LBB2_8
.LBB2_6:
	ldc r11, 0
.LBB2_8:
	mul r11, r11, r5
	divu r11, r9, r11
	ldw r7, r1[4]
	lsu r11, r7, r11
	bf r11, .LBB2_9
.LBB2_12:
	st8 r8, r0[r4]
	ldc r1, 4
	st8 r4, r0[r1]
.LBB2_36:
	ldw r10, sp[10]
	ldw r9, sp[11]
	ldw r8, sp[12]
	ldw r7, sp[13]
	ldw r6, sp[14]
	ldw r5, sp[15]
	ldw r4, sp[16]
	retsp 18
.LBB2_9:
	ldc r11, 26
	ld8u r11, r1[r11]
	eq r11, r11, 1
	stw r0, sp[8]
	bf r11, .LBB2_13
	ldc r0, 22
	add r7, r1, r0
	mov r0, r3
	stw r1, sp[4]
	mov r8, r2
	stw r3, sp[5]
	bl __misaligned_load
	ldw r3, sp[5]
	mov r2, r8
	ldw r1, sp[4]
	stw r0, sp[7]
	ldw r0, sp[8]
	ldc r11, 0
	ld16s r11, r7[r11]
	zext r11, 16
	add r7, r7, 2
	ldc r8, 0
	ld16s r7, r7[r8]
	shl r7, r7, 16
	or r11, r11, r7
	ldw r7, sp[7]
	eq r11, r7, r11
	bf r11, .LBB2_11
.LBB2_13:
	ldw r11, sp[20]
	stw r11, sp[7]
	ldw r11, sp[19]
	stw r11, sp[6]
	ldw r11, r2[2]
	byterev r4, r11
	ldaw r7, r1[8]
	ldc r11, 32
	ld8u r11, r1[r11]
	eq r11, r11, 1
	bf r11, .LBB2_29
	stw r7, sp[3]
	ldw r11, r1[7]
	stw r4, sp[2]
	eq r8, r11, r4
	bf r8, .LBB2_16
	ldw r7, r1[9]
	mov r0, r3
	stw r1, sp[4]
	mov r4, r2
	stw r3, sp[5]
	bl __misaligned_load
	ldw r3, sp[5]
	mov r2, r4
	ldw r1, sp[4]
	mov r11, r0
	ldw r0, sp[8]
	eq r11, r7, r11
	bf r11, .LBB2_16
	ldw r0, r1[11]
	ldw r3, r1[10]
	ldc r4, 0
	ldw r11, sp[6]
	lsub r11, r3, r11, r3, r4
	ldw r7, sp[7]
	lsub r0, r11, r7, r0, r11
	lss r7, r4, r11
	mov r0, r11
	bt r7, .LBB2_27
	mov r0, r4
.LBB2_27:
	ashr r11, r11, 32
	bt r11, .LBB2_30
	mov r4, r3
	bu .LBB2_30
.LBB2_16:
	ldw r4, r1[11]
	ldw r11, r1[10]
	ldc r9, 0
	ldw r7, sp[6]
	lsub r7, r11, r7, r11, r9
	ldw r9, sp[7]
	lsub r4, r9, r9, r4, r7
	bt r9, .LBB2_17
	ldw r4, r1[1]
	lsu r11, r11, r4
	bu .LBB2_19
.LBB2_11:
	mkmsk r8, 2
	bu .LBB2_12
.LBB2_17:
	ashr r11, r9, 32
.LBB2_19:
	eq r11, r11, 0
	ldw r7, sp[3]
	bt r11, .LBB2_22
	bt r8, .LBB2_24
	ldc r10, 4
	bu .LBB2_24
.LBB2_22:
	ldc r10, 0
	st8 r10, r7[r10]
	stw r10, r1[9]
	ldc r0, 48
	add r0, r1, r0
	ldc r11, 52
	add r11, r1, r11
	stw r10, r0[0]
	ldc r0, 2
	stw r0, r11[0]
	ldc r0, 56
	add r0, r1, r0
	stw r10, r0[0]
	ldc r0, 60
	add r0, r1, r0
	stw r10, r0[0]
	ldc r0, 64
	add r0, r1, r0
	ldw r11, cp[.LCPI2_0]
	stw r11, r0[0]
	ldc r0, 68
	add r0, r1, r0
	stw r10, r0[0]
	ldc r0, 72
	st8 r10, r1[r0]
	ldc r0, 74
	add r0, r1, r0
	ldc r11, 26
	mov r8, r1
	mov r1, r10
	mov r9, r2
	mov r2, r11
	mov r4, r3
	bl memset
	mov r3, r4
	mov r2, r9
	mov r1, r8
	ldw r0, sp[8]
	ldc r11, 208
	add r11, r1, r11
	stw r10, r11[0]
	ldc r11, 224
	st8 r10, r1[r11]
	ldc r11, 21
	mkmsk r4, 1
	st8 r4, r1[r11]
	ldc r11, 20
	ld8u r11, r1[r11]
	ldw r4, sp[2]
	bf r11, .LBB2_29
	ldc r10, 6
.LBB2_24:
	ldc r1, 0
	mov r2, r1
	st8 r10, r0[r2]
	ldc r1, 4
	bu .LBB2_35
.LBB2_29:
	stw r4, r1[7]
	ldc r4, 0
	mkmsk r0, 1
	st8 r0, r7[r4]
	mov r0, r3
	mov r8, r1
	mov r9, r2
	bl __misaligned_load
	mov r2, r9
	mov r1, r8
	stw r0, r1[9]
	ldw r9, r2[4]
	mov r0, r4
.LBB2_30:
	ldw r7, sp[9]
	ldw r3, sp[6]
	stw r3, r1[10]
	ldw r3, sp[7]
	stw r3, r1[11]
	ldc r3, 0
	mov r11, r3
	bt r7, .LBB2_32
	ldaw r11, cp[.Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5]
	ldw r11, r11[r6]
.LBB2_32:
	mul r11, r11, r5
	divu r5, r9, r11
	add r2, r2, 2
	ld16s r2, r2[r3]
	byterev r2, r2
	shr r2, r2, 16
	stw r0, sp[1]
	mov r0, r1
	mov r1, r2
	mov r2, r5
	mov r3, r4
	bl _ZN4padl5aes6712Depacketizer14admit_sequenceEtmy
	bf r0, .LBB2_33
	ldw r0, sp[8]
	stw r5, r0[0]
	ldc r1, 4
	mkmsk r2, 1
.LBB2_35:
	st8 r2, r0[r1]
	bu .LBB2_36
.LBB2_33:
	ldc r0, 0
	ldc r1, 5
	ldw r2, sp[8]
	st8 r1, r2[r0]
	ldc r1, 4
	st8 r0, r2[r1]
	bu .LBB2_36
	.cc_bottom _ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.function
.Lfunc_end2:
	.size	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy, .Lfunc_end2-_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy

	.globl	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE
	.p2align	2
	.type	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE,@function
	.cc_top _ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.function,_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE
	.p2align 2
_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	stw r9, sp[2]
	stw r10, sp[1]
	mkmsk r4, 1
	ld8u r11, r2[r4]
	zext r11, 7
	ldc r5, 12
	ld8u r5, r1[r5]
	eq r7, r11, r5
	ldc r5, 0
	mov r6, r4
	mov r11, r4
	bf r7, .LBB3_14
	ldw r2, r2[4]
	ldc r6, 2
	bf r2, .LBB3_6
	add r11, r1, 2
	ld16s r8, r11[r5]
	ld8u r9, r1[r5]
	mkmsk r7, 2
	lsu r10, r7, r9
	mov r11, r5
	bt r10, .LBB3_4
	ldaw r11, cp[.Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5]
	ldw r11, r11[r9]
.LBB3_4:
	zext r8, 16
	mul r11, r11, r8
	remu r11, r2, r11
	bf r11, .LBB3_7
.LBB3_6:
	mov r11, r4
.LBB3_14:
	st8 r6, r0[r5]
	st8 r11, r0[r4]
	ldw r10, sp[1]
	ldw r9, sp[2]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
.LBB3_7:
	bt r10, .LBB3_9
	ldaw r11, cp[.Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5]
	ldw r11, r11[r9]
	bu .LBB3_10
.LBB3_9:
	ldc r11, 0
.LBB3_10:
	mul r11, r11, r8
	divu r2, r2, r11
	ldw r11, r1[4]
	lsu r2, r11, r2
	mov r11, r4
	bt r2, .LBB3_14
	ldc r2, 26
	ld8u r2, r1[r2]
	eq r2, r2, 1
	bf r2, .LBB3_13
	ldc r2, 22
	add r8, r1, r2
	mov r6, r0
	mov r0, r3
	bl __misaligned_load
	mov r1, r0
	mov r0, r6
	ldc r2, 0
	ld16s r3, r8[r2]
	zext r3, 16
	add r11, r8, 2
	ld16s r2, r11[r2]
	shl r2, r2, 16
	or r2, r3, r2
	eq r1, r1, r2
	mov r6, r7
	mov r11, r4
	bf r1, .LBB3_14
.LBB3_13:
	ldc r6, 0
	mov r11, r6
	bu .LBB3_14
	.cc_bottom _ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.function
.Lfunc_end3:
	.size	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE, .Lfunc_end3-_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI4_0:
	.long	65537
	.text
	.globl	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy,@function
	.cc_top _ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.function,_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy
	.p2align 2
_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy:
	ENTSP_lu6 12
	stw r4, sp[11]
	stw r5, sp[10]
	stw r6, sp[9]
	stw r7, sp[8]
	stw r8, sp[7]
	stw r9, sp[6]
	stw r10, sp[5]
	mov r5, r1
	mov r4, r0
	ldw r6, sp[14]
	ldw r10, sp[13]
	ldaw r11, r5[8]
	ldc r0, 32
	ld8u r8, r5[r0]
	eq r0, r8, 1
	mkmsk r9, 1
	bf r0, .LBB4_4
	stw r10, sp[4]
	ldw r0, r5[7]
	stw r2, sp[3]
	eq r10, r0, r2
	bf r10, .LBB4_9
	stw r6, sp[2]
	ldw r0, r5[9]
	stw r0, sp[1]
	mov r0, r3
	mov r7, r3
	mov r6, r11
	bl __misaligned_load
	mov r11, r6
	mov r3, r7
	ldw r1, sp[1]
	eq r0, r1, r0
	ldw r6, sp[2]
	bf r0, .LBB4_9
	ldw r10, sp[4]
	ldw r2, sp[3]
.LBB4_4:
	bf r8, .LBB4_19
	ldw r0, r5[11]
	ldw r1, r5[10]
	ldc r7, 0
	lsub r2, r1, r10, r1, r7
	lsub r0, r2, r6, r0, r2
	lss r3, r7, r2
	mov r0, r2
	bt r3, .LBB4_7
	mov r0, r7
.LBB4_7:
	ashr r2, r2, 32
	bt r2, .LBB4_20
	mov r7, r1
	bu .LBB4_20
.LBB4_9:
	ldw r1, r5[11]
	ldw r0, r5[10]
	ldc r8, 0
	ldw r2, sp[4]
	lsub r2, r0, r2, r0, r8
	lsub r2, r1, r6, r1, r2
	bt r1, .LBB4_10
	ldw r1, r5[1]
	lsu r0, r0, r1
	eq r0, r0, 0
	bf r0, .LBB4_13
.LBB4_17:
	st8 r8, r11[r8]
	stw r8, r5[9]
	ldc r0, 48
	add r0, r5, r0
	ldc r1, 52
	add r1, r5, r1
	stw r8, r0[0]
	ldc r0, 2
	stw r0, r1[0]
	ldc r0, 56
	add r0, r5, r0
	stw r8, r0[0]
	ldc r0, 60
	add r0, r5, r0
	stw r8, r0[0]
	ldc r0, 64
	add r0, r5, r0
	ldw r1, cp[.LCPI4_0]
	stw r1, r0[0]
	ldc r0, 68
	add r0, r5, r0
	stw r8, r0[0]
	ldc r0, 72
	st8 r8, r5[r0]
	ldc r0, 74
	add r0, r5, r0
	ldc r2, 26
	mov r1, r8
	mov r7, r3
	mov r10, r11
	bl memset
	mov r11, r10
	mov r3, r7
	ldc r0, 208
	add r0, r5, r0
	stw r8, r0[0]
	ldc r0, 224
	st8 r8, r5[r0]
	ldc r0, 21
	mkmsk r1, 1
	st8 r1, r5[r0]
	ldc r0, 20
	ld8u r0, r5[r0]
	eq r0, r0, 1
	ldw r10, sp[4]
	ldw r2, sp[3]
	bf r0, .LBB4_19
	ldc r0, 6
	st8 r0, r4[r8]
	mov r9, r8
	bu .LBB4_21
.LBB4_19:
	stw r2, r5[7]
	ldc r7, 0
	st8 r9, r11[r7]
	mov r0, r3
	bl __misaligned_load
	stw r0, r5[9]
	mov r0, r7
.LBB4_20:
	stw r10, r5[10]
	stw r6, r5[11]
	stw r0, r4[1]
	stw r7, r4[0]
	bu .LBB4_21
.LBB4_10:
	ashr r0, r1, 32
	eq r0, r0, 0
	bt r0, .LBB4_17
.LBB4_13:
	bt r10, .LBB4_14
	ldc r0, 4
	bu .LBB4_16
.LBB4_14:
	mkmsk r0, 2
.LBB4_16:
	ldc r9, 0
	st8 r0, r4[r9]
.LBB4_21:
	ldc r0, 8
	st8 r9, r4[r0]
	ldw r10, sp[5]
	ldw r9, sp[6]
	ldw r8, sp[7]
	ldw r7, sp[8]
	ldw r6, sp[9]
	ldw r5, sp[10]
	ldw r4, sp[11]
	retsp 12
	.cc_bottom _ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.function
.Lfunc_end4:
	.size	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy, .Lfunc_end4-_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI5_0:
	.long	65537
.LCPI5_1:
	.long	4294964296
	.text
	.globl	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy,@function
	.cc_top _ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.function,_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy
	.p2align 2
_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy:
	ENTSP_lu6 10
	stw r4, sp[9]
	stw r5, sp[8]
	stw r6, sp[7]
	stw r7, sp[6]
	stw r8, sp[5]
	stw r9, sp[4]
	stw r10, sp[3]
	mov r6, r1
	mov r5, r0
	ldw r0, sp[11]
	ldc r7, 0
	ldc r1, 3000
	lmul r1, r4, r2, r1, r7, r7
	eq r11, r0, r1
	stw r2, sp[2]
	bt r11, .LBB5_1
	lsu r1, r1, r0
	bu .LBB5_3
.LBB5_1:
	lsu r1, r4, r3
.LBB5_3:
	ldc r0, 48
	add r8, r5, r0
	ldc r0, 56
	add r0, r5, r0
	ldc r3, 72
	ldc r11, 74
	bf r1, .LBB5_4
	ldc r1, 52
	add r1, r5, r1
	ldc r9, 0
	stw r9, r8[0]
	ldc r2, 2
	stw r2, r1[0]
	stw r9, r0[0]
	ldc r0, 60
	add r0, r5, r0
	stw r9, r0[0]
	ldc r0, 64
	add r0, r5, r0
	ldw r1, cp[.LCPI5_0]
	stw r1, r0[0]
	ldc r0, 68
	add r0, r5, r0
	stw r9, r0[0]
	st8 r9, r5[r3]
	add r0, r5, r11
	ldc r2, 26
	mov r1, r9
	bl memset
	mov r4, r9
	mov r10, r9
	bu .LBB5_6
.LBB5_4:
	ld8u r1, r8[r7]
	ldc r2, 52
	add r2, r5, r2
	ldw r2, r2[0]
	ldw r4, r0[0]
	ldc r0, 50
	add r0, r5, r0
	ld16s r9, r0[r7]
	eq r0, r2, 0
	and r10, r1, r0
.LBB5_6:
	mov r0, r8
	mov r1, r6
	bl _ZN4padl3rtp11RtpSequence6updateEt
	bt r0, .LBB5_8
	bt r10, .LBB5_43
.LBB5_8:
	add r0, r9, r4
	sub r0, r6, r0
	ldw r1, cp[.LCPI5_1]
	add r0, r0, r1
	zext r0, 16
	ldc r1, 62436
	lsu r0, r1, r0
	mkmsk r8, 1
	xor r1, r10, r8
	or r0, r1, r0
	bt r0, .LBB5_19
	ldc r0, 100
	add r1, r5, r0
	ldc r0, 0
	ld16s r1, r1[r0]
	sub r1, r6, r1
	zext r1, 16
	ldc r2, 3000
	lsu r2, r1, r2
	ldc r1, 120
	add r1, r5, r1
	bf r2, .LBB5_10
	ldc r2, 92
	add r2, r5, r2
	ldw r11, r2[0]
	ldw r4, r2[1]
	ldw r3, r1[0]
	ldw r2, r1[1]
	eq r7, r4, r2
	bt r7, .LBB5_12
	lsu r7, r4, r2
	bf r7, .LBB5_15
	bu .LBB5_16
.LBB5_10:
	ldw r2, r1[1]
	ldw r3, r1[0]
	mov r11, r0
	mov r4, r0
	bu .LBB5_18
.LBB5_12:
	lsu r7, r11, r3
	bt r7, .LBB5_16
.LBB5_15:
	mov r4, r2
.LBB5_16:
	bt r7, .LBB5_18
	mov r11, r3
.LBB5_18:
	lsub r11, r3, r3, r11, r0
	lsub r11, r2, r2, r4, r11
	stw r3, r1[0]
	stw r2, r1[1]
	ldc r1, 92
	add r1, r5, r1
	stw r0, r1[1]
	stw r0, r1[0]
.LBB5_19:
	ldc r0, 74
	add r0, r5, r0
	ldc r7, 0
	ld16s r1, r0[r7]
	ldc r4, 72
	ld8u r3, r5[r4]
	eq r2, r3, 1
	bf r2, .LBB5_23
	mov r2, r1
	zext r2, 16
	eq r2, r6, r2
	bt r2, .LBB5_23
	sub r2, r6, r1
	zext r2, 16
	ldc r11, 2999
	lsu r11, r11, r2
	bt r11, .LBB5_23
	stw r10, sp[1]
	mov r0, r5
	mov r1, r6
	ldw r3, sp[2]
	bl _ZN4padl5aes6712Depacketizer14advance_windowEttmb
	bu .LBB5_42
.LBB5_23:
	bf r3, .LBB5_41
	sub r1, r1, r6
	mov r2, r1
	zext r2, 16
	ldc r3, 100
	lsu r2, r3, r2
	bt r2, .LBB5_41
	ldc r0, 76
	add r2, r5, r0
	shr r0, r1, 5
	ldc r3, 2047
	and r3, r0, r3
	zext r1, 5
	mkmsk r0, 1
	shl r1, r0, r1
	ldw r11, r2[r3]
	and r4, r11, r1
	bt r4, .LBB5_43
	or r1, r11, r1
	stw r1, r2[r3]
	ldc r1, 128
	add r2, r5, r1
	ldw r3, r2[1]
	ldw r11, r2[0]
	ldc r1, 0
	ldw r8, sp[2]
	ladd r4, r11, r11, r8, r1
	add r3, r3, r4
	stw r11, r2[0]
	stw r3, r2[1]
	ldc r2, 120
	add r2, r5, r2
	ldw r4, r2[1]
	ldw r6, r2[0]
	lsub r7, r3, r6, r8, r1
	sub r11, r4, r7
	bt r7, .LBB5_27
	lsu r4, r6, r3
	bu .LBB5_29
.LBB5_41:
	add r1, r5, r4
	st8 r8, r1[r7]
	st16 r6, r0[r7]
	ldc r0, 76
	add r0, r5, r0
	ldc r1, 80
	add r1, r5, r1
	stw r7, r1[2]
	stw r7, r1[1]
	stw r7, r1[0]
	stw r8, r0[0]
.LBB5_42:
	mov r7, r8
.LBB5_43:
	mov r0, r7
	ldw r10, sp[3]
	ldw r9, sp[4]
	ldw r8, sp[5]
	ldw r7, sp[6]
	ldw r6, sp[7]
	ldw r5, sp[8]
	ldw r4, sp[9]
	retsp 10
.LBB5_27:
	lsu r4, r4, r11
.LBB5_29:
	mov r6, r1
	bt r4, .LBB5_31
	mov r6, r11
.LBB5_31:
	mov r11, r1
	bt r4, .LBB5_33
	mov r11, r3
.LBB5_33:
	stw r11, r2[0]
	stw r6, r2[1]
	ldc r2, 92
	add r2, r5, r2
	ldw r4, r2[1]
	ldw r5, r2[0]
	lsub r6, r3, r5, r8, r1
	sub r11, r4, r6
	bt r6, .LBB5_34
	lsu r4, r5, r3
	bu .LBB5_36
.LBB5_34:
	lsu r4, r4, r11
.LBB5_36:
	mov r5, r1
	bt r4, .LBB5_38
	mov r5, r11
.LBB5_38:
	bt r4, .LBB5_40
	mov r1, r3
.LBB5_40:
	stw r1, r2[0]
	stw r5, r2[1]
	mov r7, r0
	bu .LBB5_43
	.cc_bottom _ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.function
.Lfunc_end5:
	.size	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy, .Lfunc_end5-_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI6_0:
	.long	65537
.LCPI6_1:
	.long	65536
	.text
	.weak	_ZN4padl3rtp11RtpSequence6updateEt
	.p2align	2
	.type	_ZN4padl3rtp11RtpSequence6updateEt,@function
	.cc_top _ZN4padl3rtp11RtpSequence6updateEt.function,_ZN4padl3rtp11RtpSequence6updateEt
	.p2align 2
_ZN4padl3rtp11RtpSequence6updateEt:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[0]
	ldc r2, 0
	ld8u r3, r0[r2]
	eq r3, r3, 1
	bf r3, .LBB6_2
	add r3, r0, 2
	ldc r11, 0
	ld16s r3, r3[r11]
	ldw r11, r0[1]
	bf r11, .LBB6_8
.LBB6_4:
	add r3, r3, 1
	zext r3, 16
	eq r3, r1, r3
	bf r3, .LBB6_7
	sub r3, r11, 1
	stw r3, r0[1]
	add r11, r0, 2
	st16 r1, r11[r2]
	bt r3, .LBB6_17
	stw r1, r0[3]
	ldw r1, cp[.LCPI6_0]
	stw r1, r0[4]
	ldc r1, 0
	stw r1, r0[2]
	mkmsk r2, 1
	stw r2, r0[5]
	bu .LBB6_17
.LBB6_2:
	mkmsk r3, 1
	st8 r3, r0[r2]
	stw r1, r0[3]
	add r11, r0, 2
	ldw r3, cp[.LCPI6_0]
	stw r3, r0[4]
	stw r2, r0[2]
	stw r2, r0[5]
	sub r3, r1, 1
	st16 r3, r11[r2]
	ldw r11, r0[1]
	bt r11, .LBB6_4
.LBB6_8:
	sub r11, r1, r3
	zext r11, 16
	ldc r4, 2999
	lsu r4, r4, r11
	bt r4, .LBB6_12
	zext r3, 16
	lsu r2, r1, r3
	bf r2, .LBB6_11
	ldw r2, r0[2]
	ldw r3, cp[.LCPI6_1]
	add r2, r2, r3
	stw r2, r0[2]
.LBB6_11:
	add r2, r0, 2
	ldc r3, 0
	st16 r1, r2[r3]
	bu .LBB6_16
.LBB6_7:
	mkmsk r3, 1
	stw r3, r0[1]
	add r0, r0, 2
	st16 r1, r0[r2]
	bu .LBB6_17
.LBB6_12:
	ldc r3, 65436
	lsu r3, r3, r11
	bt r3, .LBB6_16
	ldw r3, r0[4]
	eq r3, r3, r1
	bf r3, .LBB6_14
	stw r1, r0[3]
	add r2, r0, 2
	ldc r3, 0
	st16 r1, r2[r3]
	ldw r1, cp[.LCPI6_0]
	stw r1, r0[4]
	stw r3, r0[2]
	stw r3, r0[5]
.LBB6_16:
	ldw r1, r0[5]
	add r1, r1, 1
	stw r1, r0[5]
	mkmsk r2, 1
.LBB6_17:
	mov r0, r2
	ldw r4, sp[0]
	ldaw sp, sp[2]
	retsp 0
.LBB6_14:
	add r1, r1, 1
	zext r1, 16
	stw r1, r0[4]
	bu .LBB6_17
	.cc_bottom _ZN4padl3rtp11RtpSequence6updateEt.function
.Lfunc_end6:
	.size	_ZN4padl3rtp11RtpSequence6updateEt, .Lfunc_end6-_ZN4padl3rtp11RtpSequence6updateEt

	.globl	_ZN4padl5aes6712Depacketizer5placeEtmb
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer5placeEtmb,@function
	.cc_top _ZN4padl5aes6712Depacketizer5placeEtmb.function,_ZN4padl5aes6712Depacketizer5placeEtmb
	.p2align 2
_ZN4padl5aes6712Depacketizer5placeEtmb:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	stw r9, sp[2]
	mov r11, r2
	ldc r2, 74
	add r5, r0, r2
	ldc r4, 0
	ld16s r7, r5[r4]
	ldc r6, 72
	ld8u r8, r0[r6]
	eq r2, r8, 1
	bf r2, .LBB7_4
	mov r2, r7
	zext r2, 16
	eq r2, r1, r2
	bt r2, .LBB7_4
	sub r2, r1, r7
	zext r2, 16
	ldc r9, 2999
	lsu r9, r9, r2
	bt r9, .LBB7_4
	stw r3, sp[1]
	mov r3, r11
	bl _ZN4padl5aes6712Depacketizer14advance_windowEttmb
	mkmsk r4, 1
	bu .LBB7_23
.LBB7_4:
	bf r8, .LBB7_22
	sub r2, r7, r1
	mov r3, r2
	zext r3, 16
	ldc r7, 100
	lsu r3, r7, r3
	bt r3, .LBB7_22
	ldc r1, 76
	add r3, r0, r1
	shr r1, r2, 5
	ldc r5, 2047
	and r5, r1, r5
	zext r2, 5
	mkmsk r1, 1
	shl r2, r1, r2
	ldw r6, r3[r5]
	and r7, r6, r2
	bt r7, .LBB7_23
	or r2, r6, r2
	stw r2, r3[r5]
	ldc r2, 128
	add r3, r0, r2
	ldw r4, r3[1]
	ldw r5, r3[0]
	ldc r2, 0
	ladd r6, r5, r5, r11, r2
	add r4, r4, r6
	stw r5, r3[0]
	stw r4, r3[1]
	ldc r3, 120
	add r3, r0, r3
	ldw r6, r3[1]
	ldw r7, r3[0]
	lsub r8, r4, r7, r11, r2
	sub r5, r6, r8
	bt r8, .LBB7_8
	lsu r6, r7, r4
	mov r7, r2
	bf r6, .LBB7_11
	bu .LBB7_12
.LBB7_22:
	add r2, r0, r6
	mkmsk r3, 1
	st8 r3, r2[r4]
	st16 r1, r5[r4]
	ldc r1, 76
	add r1, r0, r1
	ldc r2, 80
	add r0, r0, r2
	stw r4, r0[2]
	stw r4, r0[1]
	stw r4, r0[0]
	stw r3, r1[0]
	mov r4, r3
	bu .LBB7_23
.LBB7_8:
	lsu r6, r6, r5
	mov r7, r2
	bt r6, .LBB7_12
.LBB7_11:
	mov r7, r5
.LBB7_12:
	mov r5, r2
	bt r6, .LBB7_14
	mov r5, r4
.LBB7_14:
	stw r5, r3[0]
	stw r7, r3[1]
	ldc r3, 92
	add r0, r0, r3
	ldw r4, r0[1]
	ldw r5, r0[0]
	lsub r6, r3, r5, r11, r2
	sub r11, r4, r6
	bt r6, .LBB7_15
	lsu r4, r5, r3
	mov r5, r2
	bf r4, .LBB7_18
	bu .LBB7_19
.LBB7_15:
	lsu r4, r4, r11
	mov r5, r2
	bt r4, .LBB7_19
.LBB7_18:
	mov r5, r11
.LBB7_19:
	bt r4, .LBB7_21
	mov r2, r3
.LBB7_21:
	stw r2, r0[0]
	stw r5, r0[1]
	mov r4, r1
.LBB7_23:
	mov r0, r4
	ldw r9, sp[2]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom _ZN4padl5aes6712Depacketizer5placeEtmb.function
.Lfunc_end7:
	.size	_ZN4padl5aes6712Depacketizer5placeEtmb, .Lfunc_end7-_ZN4padl5aes6712Depacketizer5placeEtmb

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI8_0:
	.long	4294964296
	.text
	.globl	_ZN4padl5aes6712Depacketizer11notify_stepEbtt
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer11notify_stepEbtt,@function
	.cc_top _ZN4padl5aes6712Depacketizer11notify_stepEbtt.function,_ZN4padl5aes6712Depacketizer11notify_stepEbtt
	.p2align 2
_ZN4padl5aes6712Depacketizer11notify_stepEbtt:
	ENTSP_lu6 0
	extsp 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	stw r8, sp[0]
	bf r1, .LBB8_12
	ldw r11, cp[.LCPI8_0]
	add r3, r3, r11
	zext r3, 16
	ldc r11, 62436
	lsu r3, r11, r3
	bt r3, .LBB8_12
	ldc r3, 100
	add r11, r0, r3
	ldc r3, 0
	ld16s r11, r11[r3]
	sub r2, r2, r11
	zext r2, 16
	ldc r11, 3000
	lsu r4, r2, r11
	ldc r2, 120
	add r2, r0, r2
	ldc r11, 92
	bf r4, .LBB8_3
	add r4, r0, r11
	ldw r6, r4[0]
	ldw r7, r4[1]
	ldw r5, r2[0]
	ldw r4, r2[1]
	eq r8, r7, r4
	bt r8, .LBB8_5
	lsu r8, r7, r4
	bf r8, .LBB8_8
	bu .LBB8_9
.LBB8_3:
	ldw r4, r2[1]
	ldw r5, r2[0]
	mov r6, r3
	mov r7, r3
	bu .LBB8_11
.LBB8_5:
	lsu r8, r6, r5
	bt r8, .LBB8_9
.LBB8_8:
	mov r7, r4
.LBB8_9:
	bt r8, .LBB8_11
	mov r6, r5
.LBB8_11:
	lsub r6, r5, r5, r6, r3
	lsub r6, r4, r4, r7, r6
	stw r5, r2[0]
	stw r4, r2[1]
	add r0, r0, r11
	stw r3, r0[1]
	stw r3, r0[0]
.LBB8_12:
	mov r0, r1
	ldw r8, sp[0]
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	ldaw sp, sp[6]
	retsp 0
	.cc_bottom _ZN4padl5aes6712Depacketizer11notify_stepEbtt.function
.Lfunc_end8:
	.size	_ZN4padl5aes6712Depacketizer11notify_stepEbtt, .Lfunc_end8-_ZN4padl5aes6712Depacketizer11notify_stepEbtt

	.globl	_ZN4padl5aes6712Depacketizer14advance_windowEttmb
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer14advance_windowEttmb,@function
	.cc_top _ZN4padl5aes6712Depacketizer14advance_windowEttmb.function,_ZN4padl5aes6712Depacketizer14advance_windowEttmb
	.p2align 2
_ZN4padl5aes6712Depacketizer14advance_windowEttmb:
	ENTSP_lu6 16
	stw r4, sp[15]
	stw r5, sp[14]
	stw r6, sp[13]
	stw r7, sp[12]
	stw r8, sp[11]
	stw r9, sp[10]
	stw r10, sp[9]
	mov r6, r2
	mov r4, r1
	mov r5, r0
	ldw r11, sp[17]
	ldc r2, 0
	mov r0, r2
	mov r1, r2
	bf r11, .LBB9_2
	sub r0, r6, 1
	ldc r1, 0
	lmul r1, r0, r0, r3, r1, r1
.LBB9_2:
	ldc r3, 120
	add r3, r5, r3
	ldw r11, r3[1]
	ldw r7, r3[0]
	ladd r7, r2, r7, r0, r2
	ladd r7, r11, r11, r1, r7
	stw r2, r3[0]
	stw r11, r3[1]
	ldc r2, 100
	lsu r3, r2, r6
	ldc r9, 76
	ldc r8, 74
	bf r3, .LBB9_3
	add r3, r5, r8
	ldc r11, 0
	ld16s r3, r3[r11]
	add r2, r5, r2
	st16 r3, r2[r11]
	ldc r2, 92
	add r2, r5, r2
	stw r1, r2[1]
	stw r0, r2[0]
	ldc r0, 102
	add r0, r5, r0
	st16 r11, r0[r11]
	add r0, r5, r9
	stw r11, r0[0]
	stw r11, r0[1]
	stw r11, r0[2]
	stw r11, r0[3]
	bu .LBB9_19
.LBB9_3:
	ldc r0, 102
	add r3, r5, r0
	ldc r0, 0
	ld16s r11, r3[r0]
	zext r11, 16
	ldc r1, 99
	lsu r7, r1, r11
	ldc r1, 92
	bt r7, .LBB9_9
	add r11, r11, 1
	st16 r11, r3[r0]
	zext r11, 16
	eq r11, r11, r2
	add r2, r5, r1
	mov r3, r0
	bt r11, .LBB9_6
	ldw r3, r2[1]
.LBB9_6:
	mov r7, r0
	bt r11, .LBB9_8
	ldw r7, r2[0]
.LBB9_8:
	stw r7, r2[0]
	stw r3, r2[1]
.LBB9_9:
	add r7, r5, r9
	ldc r2, 128
	sub r2, r2, r6
	shr r3, r2, 5
	mov r11, r2
	zext r11, 5
	add r1, r5, r1
	bf r11, .LBB9_10
	ldaw r2, r7[r3]
	stw r7, sp[7]
	stw r0, sp[8]
	stw r2, sp[5]
	stw r11, sp[6]
	stw r1, sp[3]
	stw r0, sp[4]
	ldaw r0, sp[1]
	ldaw r1, sp[7]
	ldaw r2, sp[5]
	ldaw r3, sp[3]
	bl _ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_
	bt r6, .LBB9_15
	bu .LBB9_19
.LBB9_10:
	ldc r0, 97
	lsu r0, r6, r0
	bt r0, .LBB9_12
	mkmsk r10, 2
	bu .LBB9_16
.LBB9_12:
	ldaw r0, r1[-r3]
	shr r2, r2, 3
	mov r1, r7
	bl memmove
	bf r6, .LBB9_19
.LBB9_15:
	shr r10, r6, 5
	ldc r0, 32
	lsu r0, r6, r0
	bt r0, .LBB9_17
.LBB9_16:
	shl r2, r10, 2
	ldc r1, 0
	mov r0, r7
	bl memset
.LBB9_17:
	zext r6, 5
	bf r6, .LBB9_19
	ldc r0, 32
	sub r0, r0, r6
	mkmsk r1, 32
	shr r0, r1, r0
	ldw r1, r7[r10]
	andnot r1, r0
	stw r1, r7[r10]
.LBB9_19:
	add r0, r5, r9
	ldw r1, r0[0]
	mkmsk r2, 1
	or r1, r1, r2
	stw r1, r0[0]
	add r0, r5, r8
	ldc r1, 0
	st16 r4, r0[r1]
	ldw r10, sp[9]
	ldw r9, sp[10]
	ldw r8, sp[11]
	ldw r7, sp[12]
	ldw r6, sp[13]
	ldw r5, sp[14]
	ldw r4, sp[15]
	retsp 16
	.cc_bottom _ZN4padl5aes6712Depacketizer14advance_windowEttmb.function
.Lfunc_end9:
	.size	_ZN4padl5aes6712Depacketizer14advance_windowEttmb, .Lfunc_end9-_ZN4padl5aes6712Depacketizer14advance_windowEttmb

	.globl	_ZN4padl5aes6712Depacketizer9mark_lateEtm
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer9mark_lateEtm,@function
	.cc_top _ZN4padl5aes6712Depacketizer9mark_lateEtm.function,_ZN4padl5aes6712Depacketizer9mark_lateEtm
	.p2align 2
_ZN4padl5aes6712Depacketizer9mark_lateEtm:
	ENTSP_lu6 6
	stw r4, sp[5]
	stw r5, sp[4]
	stw r6, sp[3]
	stw r7, sp[2]
	stw r8, sp[1]
	ldc r3, 128
	lsu r11, r1, r3
	bf r11, .LBB10_18
	ldc r11, 76
	add r11, r0, r11
	shr r4, r1, 5
	zext r1, 5
	mkmsk r5, 1
	shl r5, r5, r1
	ldw r6, r11[r4]
	and r1, r6, r5
	bt r1, .LBB10_17
	or r5, r6, r5
	stw r5, r11[r4]
	add r11, r0, r3
	ldw r4, r11[1]
	ldw r5, r11[0]
	ldc r3, 0
	ladd r6, r5, r5, r2, r3
	add r4, r4, r6
	stw r5, r11[0]
	stw r4, r11[1]
	ldc r11, 120
	add r11, r0, r11
	ldw r6, r11[1]
	ldw r7, r11[0]
	lsub r8, r4, r7, r2, r3
	sub r5, r6, r8
	bt r8, .LBB10_3
	lsu r6, r7, r4
	mov r7, r3
	bf r6, .LBB10_6
	bu .LBB10_7
.LBB10_3:
	lsu r6, r6, r5
	mov r7, r3
	bt r6, .LBB10_7
.LBB10_6:
	mov r7, r5
.LBB10_7:
	mov r5, r3
	bt r6, .LBB10_9
	mov r5, r4
.LBB10_9:
	stw r5, r11[0]
	stw r7, r11[1]
	ldc r11, 92
	add r0, r0, r11
	ldw r4, r0[1]
	ldw r5, r0[0]
	lsub r6, r2, r5, r2, r3
	sub r11, r4, r6
	bt r6, .LBB10_10
	lsu r4, r5, r2
	mov r5, r3
	bf r4, .LBB10_13
	bu .LBB10_14
.LBB10_10:
	lsu r4, r4, r11
	mov r5, r3
	bt r4, .LBB10_14
.LBB10_13:
	mov r5, r11
.LBB10_14:
	bt r4, .LBB10_16
	mov r3, r2
.LBB10_16:
	stw r3, r0[0]
	stw r5, r0[1]
.LBB10_17:
	eq r0, r1, 0
	ldw r8, sp[1]
	ldw r7, sp[2]
	ldw r6, sp[3]
	ldw r5, sp[4]
	ldw r4, sp[5]
	retsp 6
.LBB10_18:
	ldaw r11, cp[.L.str.2]
	mov r0, r11
	bl _ZNSt3__120__throw_out_of_rangeB8nn200100EPKc
	.cc_bottom _ZN4padl5aes6712Depacketizer9mark_lateEtm.function
.Lfunc_end10:
	.size	_ZN4padl5aes6712Depacketizer9mark_lateEtm, .Lfunc_end10-_ZN4padl5aes6712Depacketizer9mark_lateEtm

	.globl	_ZN4padl5aes6712Depacketizer12start_windowEt
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer12start_windowEt,@function
	.cc_top _ZN4padl5aes6712Depacketizer12start_windowEt.function,_ZN4padl5aes6712Depacketizer12start_windowEt
	.p2align 2
_ZN4padl5aes6712Depacketizer12start_windowEt:
	ENTSP_lu6 0
	ldc r2, 72
	mkmsk r3, 1
	st8 r3, r0[r2]
	ldc r2, 74
	add r2, r0, r2
	ldc r11, 0
	st16 r1, r2[r11]
	ldc r1, 76
	add r1, r0, r1
	ldc r2, 80
	add r0, r0, r2
	stw r11, r0[0]
	stw r11, r0[1]
	stw r11, r0[2]
	stw r3, r1[0]
	retsp 0
	.cc_bottom _ZN4padl5aes6712Depacketizer12start_windowEt.function
.Lfunc_end11:
	.size	_ZN4padl5aes6712Depacketizer12start_windowEt, .Lfunc_end11-_ZN4padl5aes6712Depacketizer12start_windowEt

	.globl	_ZN4padl5aes6712Depacketizer11notify_jumpEty
	.p2align	2
	.type	_ZN4padl5aes6712Depacketizer11notify_jumpEty,@function
	.cc_top _ZN4padl5aes6712Depacketizer11notify_jumpEty.function,_ZN4padl5aes6712Depacketizer11notify_jumpEty
	.p2align 2
_ZN4padl5aes6712Depacketizer11notify_jumpEty:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[0]
	ldc r11, 101
	lsu r1, r1, r11
	bt r1, .LBB12_2
	ldc r1, 74
	add r1, r0, r1
	ldc r11, 0
	ld16s r1, r1[r11]
	ldc r4, 100
	add r4, r0, r4
	st16 r1, r4[r11]
	ldc r1, 92
	add r1, r0, r1
	stw r3, r1[1]
	stw r2, r1[0]
	ldc r1, 102
	add r0, r0, r1
	st16 r11, r0[r11]
	bu .LBB12_8
.LBB12_2:
	ldc r1, 102
	add r2, r0, r1
	ldc r1, 0
	ld16s r3, r2[r1]
	zext r3, 16
	ldc r11, 99
	lsu r11, r11, r3
	bt r11, .LBB12_8
	add r3, r3, 1
	st16 r3, r2[r1]
	zext r3, 16
	ldc r2, 100
	eq r3, r3, r2
	ldc r2, 92
	add r0, r0, r2
	mov r2, r1
	bt r3, .LBB12_5
	ldw r2, r0[1]
.LBB12_5:
	bt r3, .LBB12_7
	ldw r1, r0[0]
.LBB12_7:
	stw r1, r0[0]
	stw r2, r0[1]
.LBB12_8:
	ldw r4, sp[0]
	ldaw sp, sp[2]
	retsp 0
	.cc_bottom _ZN4padl5aes6712Depacketizer11notify_jumpEty.function
.Lfunc_end12:
	.size	_ZN4padl5aes6712Depacketizer11notify_jumpEty, .Lfunc_end12-_ZN4padl5aes6712Depacketizer11notify_jumpEty

	.weak	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc
	.p2align	2
	.type	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc,@function
	.cc_top _ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.function,_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc
	.p2align 2
_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc:
	ENTSP_lu6 2
	mov r1, r0
	ldaw r11, cp[.L.str.1]
	mov r0, r11
	bl _ZNSt3__122__libcpp_verbose_abortEPKcz
	.cc_bottom _ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.function
.Lfunc_end13:
	.size	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc, .Lfunc_end13-_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc

	.weak	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_
	.p2align	2
	.type	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_,@function
	.cc_top _ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.function,_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_
	.p2align 2
_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_:
	ENTSP_lu6 0
	extsp 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	stw r10, sp[0]
	ldw r6, r2[0]
	ldw r11, r1[0]
	sub r11, r6, r11
	shl r11, r11, 3
	ldw r7, r2[1]
	ldw r1, r1[1]
	sub r1, r7, r1
	add r5, r1, r11
	mkmsk r1, 1
	lss r1, r5, r1
	bt r1, .LBB14_23
	ldc r4, 32
	mkmsk r10, 32
	bf r7, .LBB14_14
	lss r11, r5, r7
	mov r8, r5
	bt r11, .LBB14_4
	mov r8, r7
.LBB14_4:
	sub r11, r4, r7
	sub r4, r7, r8
	shl r4, r10, r4
	shr r11, r10, r11
	and r9, r4, r11
	ldw r6, r6[0]
	ldw r10, r3[1]
	lss r11, r10, r8
	mov r7, r10
	bt r11, .LBB14_6
	mov r7, r8
.LBB14_6:
	and r6, r9, r6
	mov r9, r8
	ldc r4, 32
	bf r7, .LBB14_11
	sub r11, r4, r10
	sub r4, r10, r7
	mkmsk r1, 32
	shl r4, r1, r4
	shr r11, r1, r11
	and r11, r4, r11
	ldw r9, r3[0]
	ldw r10, r9[0]
	andnot r10, r11
	stw r10, r9[0]
	ldw r11, r3[1]
	ldw r4, r2[1]
	lsu r1, r4, r11
	bt r1, .LBB14_8
	sub r1, r4, r11
	shr r11, r6, r1
	bu .LBB14_10
.LBB14_8:
	sub r1, r11, r4
	shl r11, r6, r1
.LBB14_10:
	or r1, r11, r10
	stw r1, r9[0]
	ldw r1, r3[1]
	sub r1, r1, r7
	zext r1, 5
	stw r1, r3[1]
	sub r9, r8, r7
	ldc r4, 32
.LBB14_11:
	sub r5, r5, r8
	mkmsk r1, 1
	lss r1, r9, r1
	bt r1, .LBB14_12
	neg r1, r9
	ldw r11, r3[0]
	sub r11, r11, 4
	stw r11, r3[0]
	zext r1, 5
	stw r1, r3[1]
	mkmsk r10, 32
	shl r1, r10, r1
	ldw r4, r11[0]
	andnot r4, r1
	stw r4, r11[0]
	ldw r1, r2[1]
	add r4, r9, r7
	sub r1, r1, r4
	stw r1, r2[1]
	ldw r4, r3[1]
	sub r1, r4, r1
	shl r1, r6, r1
	ldw r4, r11[0]
	or r1, r1, r4
	ldc r4, 32
	stw r1, r11[0]
.LBB14_14:
	lss r1, r5, r4
	bt r1, .LBB14_15
.LBB14_16:
	ldw r1, r3[1]
	sub r7, r4, r1
	shr r8, r10, r7
	not r9, r8
	mkmsk r10, 6
.LBB14_17:
	ldw r1, r2[0]
	sub r1, r1, 4
	stw r1, r2[0]
	ldw r1, r1[0]
	ldw r11, r3[0]
	ldw r4, r11[0]
	and r4, r4, r9
	shr r6, r1, r7
	or r4, r4, r6
	stw r4, r11[0]
	sub r11, r11, 4
	stw r11, r3[0]
	ldw r4, r11[0]
	and r4, r4, r8
	stw r4, r11[0]
	ldw r6, r3[1]
	shl r1, r1, r6
	or r1, r1, r4
	stw r1, r11[0]
	ldaw r6, r5[-8]
	lsu r1, r10, r5
	mov r5, r6
	bt r1, .LBB14_17
	bu .LBB14_18
.LBB14_12:
	mkmsk r10, 32
	lss r1, r5, r4
	bf r1, .LBB14_16
.LBB14_15:
	mov r6, r5
.LBB14_18:
	mkmsk r10, 1
	lss r1, r6, r10
	mkmsk r9, 32
	bt r1, .LBB14_23
	ldc r4, 32
	sub r1, r4, r6
	shl r1, r9, r1
	ldw r11, r2[0]
	sub r11, r11, 4
	stw r11, r2[0]
	ldw r2, r11[0]
	and r2, r2, r1
	ldw r8, r3[1]
	sub r7, r4, r8
	lss r1, r8, r6
	mov r5, r8
	bt r1, .LBB14_21
	mov r5, r6
.LBB14_21:
	sub r1, r8, r5
	shl r1, r9, r1
	shr r11, r9, r7
	and r1, r1, r11
	ldw r7, r3[0]
	ldw r11, r7[0]
	andnot r11, r1
	stw r11, r7[0]
	ldw r1, r3[1]
	sub r1, r4, r1
	shr r1, r2, r1
	or r1, r1, r11
	stw r1, r7[0]
	ldw r1, r3[1]
	sub r1, r1, r5
	zext r1, 5
	stw r1, r3[1]
	sub r4, r6, r5
	lss r1, r4, r10
	bt r1, .LBB14_23
	sub r1, r7, 4
	stw r1, r3[0]
	neg r11, r4
	zext r11, 5
	stw r11, r3[1]
	shl r11, r9, r11
	ldw r4, r1[0]
	andnot r4, r11
	stw r4, r1[0]
	ldw r11, r3[1]
	add r11, r6, r11
	ldaw r11, r11[-8]
	shl r2, r2, r11
	or r2, r2, r4
	stw r2, r1[0]
.LBB14_23:
	ldw r1, r3[0]
	stw r1, r0[0]
	ldw r1, r3[1]
	stw r1, r0[1]
	ldw r10, sp[0]
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	ldaw sp, sp[8]
	retsp 0
	.cc_bottom _ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.function
.Lfunc_end14:
	.size	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_, .Lfunc_end14-_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_

	.section	.cp.rodata.string,"aMSc",@progbits
	.cc_top .L.str.1.data,.L.str.1
	.p2align	2
	.type	.L.str.1,@object
	.size	.L.str.1, 66
.L.str.1:
.asciiz"out_of_range was thrown in -fno-exceptions mode with message \"%s\""
	.cc_bottom .L.str.1.data
	.cc_top .L.str.2.data,.L.str.2
	.p2align	2
	.type	.L.str.2,@object
	.size	.L.str.2, 34
.L.str.2:
.asciiz"bitset test argument out of range"
	.cc_bottom .L.str.2.data
	.section	.cp.rodata.cst16,"aMc",@progbits,16
	.cc_top .Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5.data,.Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5
	.p2align	2
	.type	.Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5,@object
	.size	.Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5, 16
.Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5:
	.long	2
	.long	3
	.long	4
	.long	4
	.cc_bottom .Lswitch.table._ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.5.data
	.globl	_ZN4padl5aes6712Depacketizer5resetEv.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer5resetEv.nstackwords
	.set	_ZN4padl5aes6712Depacketizer5resetEv.nstackwords,((memset.nstackwords) + 4)
	.globl	_ZN4padl5aes6712Depacketizer5resetEv.maxcores
	.weak	_ZN4padl5aes6712Depacketizer5resetEv.maxcores
	.set	_ZN4padl5aes6712Depacketizer5resetEv.maxcores,memset.maxcores $M 1
	.globl	_ZN4padl5aes6712Depacketizer5resetEv.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer5resetEv.maxtimers
	.set	_ZN4padl5aes6712Depacketizer5resetEv.maxtimers,memset.maxtimers $M 0
	.globl	_ZN4padl5aes6712Depacketizer5resetEv.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer5resetEv.maxchanends
	.set	_ZN4padl5aes6712Depacketizer5resetEv.maxchanends,memset.maxchanends $M 0
	.globl	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.nstackwords
	.set	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.nstackwords,((memset.nstackwords) + 2)
	.globl	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.maxcores
	.weak	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.maxcores
	.set	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.maxcores,memset.maxcores $M 1
	.globl	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.maxtimers
	.set	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.maxtimers,memset.maxtimers $M 0
	.globl	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.maxchanends
	.set	_ZN4padl5aes6712Depacketizer16restart_sequenceEv.maxchanends,memset.maxchanends $M 0
	.globl	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.nstackwords
	.set	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.nstackwords,((_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.nstackwords $M __misaligned_load.nstackwords $M memset.nstackwords) + 18)
	.globl	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxcores
	.weak	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxcores
	.set	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxcores,_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxcores $M __misaligned_load.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxtimers
	.set	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxtimers,_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxtimers $M __misaligned_load.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxchanends
	.set	_ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxchanends,_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxchanends $M __misaligned_load.maxchanends $M memset.maxchanends $M 0
	.globl	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.nstackwords
	.weak	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.nstackwords
	.set	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.nstackwords,((__misaligned_load.nstackwords) + 8)
	.globl	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.maxcores
	.weak	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.maxcores
	.set	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.maxcores,__misaligned_load.maxcores $M 1
	.globl	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.maxtimers
	.weak	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.maxtimers
	.set	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.maxtimers,__misaligned_load.maxtimers $M 0
	.globl	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.maxchanends
	.weak	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.maxchanends
	.set	_ZNK4padl5aes6712Depacketizer13check_payloadERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressE.maxchanends,__misaligned_load.maxchanends $M 0
	.globl	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.nstackwords
	.set	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.nstackwords,((__misaligned_load.nstackwords $M memset.nstackwords) + 12)
	.globl	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.maxcores
	.weak	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.maxcores
	.set	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.maxcores,__misaligned_load.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.maxtimers
	.set	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.maxtimers,__misaligned_load.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.maxchanends
	.set	_ZN4padl5aes6712Depacketizer12admit_sourceEmRKN9statusbar2ip11IPv4AddressEy.maxchanends,__misaligned_load.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.nstackwords
	.set	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.nstackwords,((_ZN4padl3rtp11RtpSequence6updateEt.nstackwords $M _ZN4padl5aes6712Depacketizer14advance_windowEttmb.nstackwords $M memset.nstackwords) + 10)
	.globl	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxcores
	.weak	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxcores
	.set	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxcores,_ZN4padl3rtp11RtpSequence6updateEt.maxcores $M _ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxtimers
	.set	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxtimers,_ZN4padl3rtp11RtpSequence6updateEt.maxtimers $M _ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxchanends
	.set	_ZN4padl5aes6712Depacketizer14admit_sequenceEtmy.maxchanends,_ZN4padl3rtp11RtpSequence6updateEt.maxchanends $M _ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3rtp11RtpSequence6updateEt.nstackwords
	.weak	_ZN4padl3rtp11RtpSequence6updateEt.nstackwords
	.set	_ZN4padl3rtp11RtpSequence6updateEt.nstackwords,2
	.globl	_ZN4padl3rtp11RtpSequence6updateEt.maxcores
	.weak	_ZN4padl3rtp11RtpSequence6updateEt.maxcores
	.set	_ZN4padl3rtp11RtpSequence6updateEt.maxcores,1
	.globl	_ZN4padl3rtp11RtpSequence6updateEt.maxtimers
	.weak	_ZN4padl3rtp11RtpSequence6updateEt.maxtimers
	.set	_ZN4padl3rtp11RtpSequence6updateEt.maxtimers,0
	.globl	_ZN4padl3rtp11RtpSequence6updateEt.maxchanends
	.weak	_ZN4padl3rtp11RtpSequence6updateEt.maxchanends
	.set	_ZN4padl3rtp11RtpSequence6updateEt.maxchanends,0
	.globl	_ZN4padl5aes6712Depacketizer5placeEtmb.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer5placeEtmb.nstackwords
	.set	_ZN4padl5aes6712Depacketizer5placeEtmb.nstackwords,((_ZN4padl5aes6712Depacketizer14advance_windowEttmb.nstackwords) + 8)
	.globl	_ZN4padl5aes6712Depacketizer5placeEtmb.maxcores
	.weak	_ZN4padl5aes6712Depacketizer5placeEtmb.maxcores
	.set	_ZN4padl5aes6712Depacketizer5placeEtmb.maxcores,_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxcores $M 1
	.globl	_ZN4padl5aes6712Depacketizer5placeEtmb.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer5placeEtmb.maxtimers
	.set	_ZN4padl5aes6712Depacketizer5placeEtmb.maxtimers,_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxtimers $M 0
	.globl	_ZN4padl5aes6712Depacketizer5placeEtmb.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer5placeEtmb.maxchanends
	.set	_ZN4padl5aes6712Depacketizer5placeEtmb.maxchanends,_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxchanends $M 0
	.globl	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.nstackwords
	.set	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.nstackwords,6
	.globl	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.maxcores
	.weak	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.maxcores
	.set	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.maxcores,1
	.globl	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.maxtimers
	.set	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.maxtimers,0
	.globl	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.maxchanends
	.set	_ZN4padl5aes6712Depacketizer11notify_stepEbtt.maxchanends,0
	.globl	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.nstackwords
	.set	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.nstackwords,((_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.nstackwords $M memmove.nstackwords $M memset.nstackwords) + 16)
	.globl	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxcores
	.weak	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxcores
	.set	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxcores,_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxcores $M memmove.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxtimers
	.set	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxtimers,_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxtimers $M memmove.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxchanends
	.set	_ZN4padl5aes6712Depacketizer14advance_windowEttmb.maxchanends,_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxchanends $M memmove.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl5aes6712Depacketizer9mark_lateEtm.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer9mark_lateEtm.nstackwords
	.set	_ZN4padl5aes6712Depacketizer9mark_lateEtm.nstackwords,((_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.nstackwords) + 6)
	.globl	_ZN4padl5aes6712Depacketizer9mark_lateEtm.maxcores
	.weak	_ZN4padl5aes6712Depacketizer9mark_lateEtm.maxcores
	.set	_ZN4padl5aes6712Depacketizer9mark_lateEtm.maxcores,_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxcores $M 1
	.globl	_ZN4padl5aes6712Depacketizer9mark_lateEtm.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer9mark_lateEtm.maxtimers
	.set	_ZN4padl5aes6712Depacketizer9mark_lateEtm.maxtimers,_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxtimers $M 0
	.globl	_ZN4padl5aes6712Depacketizer9mark_lateEtm.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer9mark_lateEtm.maxchanends
	.set	_ZN4padl5aes6712Depacketizer9mark_lateEtm.maxchanends,_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxchanends $M 0
	.globl	_ZN4padl5aes6712Depacketizer12start_windowEt.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer12start_windowEt.nstackwords
	.set	_ZN4padl5aes6712Depacketizer12start_windowEt.nstackwords,0
	.globl	_ZN4padl5aes6712Depacketizer12start_windowEt.maxcores
	.weak	_ZN4padl5aes6712Depacketizer12start_windowEt.maxcores
	.set	_ZN4padl5aes6712Depacketizer12start_windowEt.maxcores,1
	.globl	_ZN4padl5aes6712Depacketizer12start_windowEt.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer12start_windowEt.maxtimers
	.set	_ZN4padl5aes6712Depacketizer12start_windowEt.maxtimers,0
	.globl	_ZN4padl5aes6712Depacketizer12start_windowEt.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer12start_windowEt.maxchanends
	.set	_ZN4padl5aes6712Depacketizer12start_windowEt.maxchanends,0
	.globl	_ZN4padl5aes6712Depacketizer11notify_jumpEty.nstackwords
	.weak	_ZN4padl5aes6712Depacketizer11notify_jumpEty.nstackwords
	.set	_ZN4padl5aes6712Depacketizer11notify_jumpEty.nstackwords,2
	.globl	_ZN4padl5aes6712Depacketizer11notify_jumpEty.maxcores
	.weak	_ZN4padl5aes6712Depacketizer11notify_jumpEty.maxcores
	.set	_ZN4padl5aes6712Depacketizer11notify_jumpEty.maxcores,1
	.globl	_ZN4padl5aes6712Depacketizer11notify_jumpEty.maxtimers
	.weak	_ZN4padl5aes6712Depacketizer11notify_jumpEty.maxtimers
	.set	_ZN4padl5aes6712Depacketizer11notify_jumpEty.maxtimers,0
	.globl	_ZN4padl5aes6712Depacketizer11notify_jumpEty.maxchanends
	.weak	_ZN4padl5aes6712Depacketizer11notify_jumpEty.maxchanends
	.set	_ZN4padl5aes6712Depacketizer11notify_jumpEty.maxchanends,0
	.globl	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.nstackwords
	.weak	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.nstackwords
	.set	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.nstackwords,((_ZNSt3__122__libcpp_verbose_abortEPKcz.nstackwords) + 2)
	.globl	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxcores
	.weak	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxcores
	.set	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxcores,_ZNSt3__122__libcpp_verbose_abortEPKcz.maxcores $M 1
	.globl	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxtimers
	.weak	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxtimers
	.set	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxtimers,_ZNSt3__122__libcpp_verbose_abortEPKcz.maxtimers $M 0
	.globl	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxchanends
	.weak	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxchanends
	.set	_ZNSt3__120__throw_out_of_rangeB8nn200100EPKc.maxchanends,_ZNSt3__122__libcpp_verbose_abortEPKcz.maxchanends $M 0
	.globl	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.nstackwords
	.weak	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.nstackwords
	.set	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.nstackwords,8
	.globl	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxcores
	.weak	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxcores
	.set	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxcores,1
	.globl	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxtimers
	.weak	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxtimers
	.set	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxtimers,0
	.globl	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxchanends
	.weak	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxchanends
	.set	_ZNSt3__125__copy_backward_unalignedB8nn200100INS_8__bitsetILj4ELj128EEELb0EEENS_14__bit_iteratorIT_Lb0ELi0EEENS3_IS4_XT0_ELi0EEES6_S5_.maxchanends,0
