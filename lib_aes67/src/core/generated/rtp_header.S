	.issue_mode single
	.file	"rtp_header.cpp"
	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI0_0:
	.long	4294967231
.LCPI0_1:
	.long	262140
	.text
	.globl	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE
	.p2align	2
	.type	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE,@function
	.cc_top _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.function,_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE
	.p2align 2
_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE:
	ENTSP_lu6 18
	stw r4, sp[17]
	stw r5, sp[16]
	stw r6, sp[15]
	stw r7, sp[14]
	stw r8, sp[13]
	stw r9, sp[12]
	stw r10, sp[11]
	mov r4, r0
	ldw r10, r1[1]
	stw r10, sp[7]
	ldw r8, r1[0]
	stw r8, sp[6]
	ldc r0, 11
	lsu r0, r0, r10
	bt r0, .LBB0_3
	ldaw r0, sp[8]
	mkmsk r1, 2
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r0, sp[8]
	bu .LBB0_2
.LBB0_3:
	ldc r6, 0
	ld8u r9, r8[r6]
	sext r9, 8
	ldw r0, cp[.LCPI0_0]
	lss r5, r0, r9
	mkmsk r7, 1
	ld8u r0, r8[r7]
	stw r0, sp[5]
	ldc r0, 2
	ld8u r0, r8[r0]
	stw r0, sp[3]
	mkmsk r0, 2
	ld8u r0, r8[r0]
	stw r0, sp[2]
	add r0, r8, 4
	bl __misaligned_load
	stw r0, sp[4]
	add r0, r8, 8
	bl __misaligned_load
	mov r11, r0
	bt r5, .LBB0_2
	ldaw r5, r10[-3]
	ldaw r2, r8[3]
	shl r0, r9, 2
	ldc r1, 60
	and r0, r0, r1
	lsu r1, r5, r0
	bf r1, .LBB0_5
	ldaw r0, sp[8]
	mkmsk r1, 2
	stw r11, sp[1]
	mov r6, r2
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	mov r2, r6
	ldw r11, sp[1]
	ldw r6, sp[8]
	bu .LBB0_7
.LBB0_5:
	sub r5, r5, r0
	add r2, r2, r0
.LBB0_7:
	ldc r0, 16
	and r0, r9, r0
	bf r0, .LBB0_18
	bt r6, .LBB0_18
	mkmsk r0, 1
	lsu r1, r0, r5
	bt r1, .LBB0_12
	ldaw r0, sp[8]
	mkmsk r1, 2
	mov r6, r11
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	mov r11, r6
	ldw r0, sp[8]
	bt r0, .LBB0_2
	mov r6, r5
	bu .LBB0_13
.LBB0_12:
	sub r1, r5, 2
	mov r6, r1
	lsu r0, r0, r1
	bt r0, .LBB0_15
.LBB0_13:
	ldaw r0, sp[8]
	mkmsk r1, 2
	mov r5, r11
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	mov r11, r5
	ldw r0, sp[8]
	mov r5, r6
	bt r0, .LBB0_2
	ldc r0, 0
	bu .LBB0_16
.LBB0_15:
	ldc r0, 2
	ld8u r0, r2[r0]
	mkmsk r1, 2
	ld8u r1, r2[r1]
	shl r1, r1, 8
	or r0, r1, r0
	sub r5, r5, 4
	byterev r0, r0
	ldc r1, 14
	shr r0, r0, r1
	ldw r1, cp[.LCPI0_1]
	and r0, r0, r1
	lsu r1, r5, r0
	bf r1, .LBB0_16
	ldaw r0, sp[8]
	mkmsk r1, 2
	mov r6, r5
	mov r5, r11
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	mov r11, r5
	mov r5, r6
	ldw r6, sp[8]
	bu .LBB0_18
.LBB0_16:
	sub r5, r5, r0
	ldc r6, 0
.LBB0_18:
	bf r6, .LBB0_19
.LBB0_2:
	ldc r7, 0
	st8 r7, r4[r7]
.LBB0_26:
	ldc r0, 20
	st8 r7, r4[r0]
	ldw r10, sp[11]
	ldw r9, sp[12]
	ldw r8, sp[13]
	ldw r7, sp[14]
	ldw r6, sp[15]
	ldw r5, sp[16]
	ldw r4, sp[17]
	retsp 18
.LBB0_19:
	sub r0, r10, r5
	ldc r1, 32
	and r3, r9, r1
	mkmsk r1, 32
	mov r2, r5
	bf r3, .LBB0_23
	add r2, r8, r10
	ld8u r2, r2[r1]
	bf r2, .LBB0_2
	lsu r3, r5, r2
	bt r3, .LBB0_2
	add r2, r0, r2
	sub r2, r10, r2
.LBB0_23:
	ldw r3, sp[2]
	shl r3, r3, 8
	mov r6, r5
	ldw r5, sp[3]
	or r3, r3, r5
	mov r5, r6
	eq r1, r2, r1
	bt r1, .LBB0_25
	mov r5, r2
.LBB0_25:
	add r0, r8, r0
	ldc r1, 0
	st8 r9, r4[r1]
	ldw r2, sp[5]
	st8 r2, r4[r7]
	add r2, r4, 2
	st16 r3, r2[r1]
	ldw r1, sp[4]
	stw r1, r4[1]
	stw r11, r4[2]
	stw r0, r4[3]
	stw r5, r4[4]
	bu .LBB0_26
	.cc_bottom _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.function
.Lfunc_end0:
	.size	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE, .Lfunc_end0-_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE

	.globl	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE
	.p2align	2
	.type	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE,@function
	.cc_top _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.function,_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE
	.p2align 2
_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE:
	ENTSP_lu6 20
	stw r4, sp[19]
	stw r5, sp[18]
	stw r6, sp[17]
	stw r7, sp[16]
	stw r8, sp[15]
	mov r4, r0
	ldw r0, r3[0]
	stw r0, sp[1]
	ldw r0, r3[1]
	stw r0, sp[2]
	ldc r3, 12
	lsu r3, r0, r3
	bt r3, .LBB1_2
	ldaw r0, r0[-3]
	lsu r0, r0, r2
	bt r0, .LBB1_2
	ldaw r6, sp[1]
	add r1, r1, 1
	ldaw r0, sp[10]
	ldc r5, 11
	mov r2, r5
	bl memcpy
	ldw r8, r6[1]
	ldw r7, r6[0]
	stw r7, sp[3]
	ldc r6, 0
	stw r6, sp[4]
	stw r7, sp[5]
	stw r8, sp[6]
	ldaw r0, sp[3]
	stw r0, sp[7]
	stw r6, sp[8]
	bl _ZNSt3__115system_categoryEv
	stw r0, sp[9]
	lsu r0, r5, r8
	bt r0, .LBB1_5
	ldaw r0, sp[13]
	mkmsk r1, 1
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r0, sp[13]
	ldw r1, sp[14]
	stw r1, sp[9]
	stw r0, sp[8]
	bf r0, .LBB1_10
.LBB1_9:
	st8 r6, r4[r6]
	bu .LBB1_11
.LBB1_2:
	ldc r0, 0
	st8 r0, r4[r0]
	ldc r1, 4
	st8 r0, r4[r1]
	bu .LBB1_12
.LBB1_5:
	ldc r0, 128
	st8 r0, r7[r6]
	add r0, r7, 1
	ldaw r1, sp[10]
	ldc r2, 11
	bl memcpy
	ldw r0, sp[7]
	ldw r1, r0[2]
	ldw r2, r0[1]
	ldaw r2, r2[3]
	mkmsk r3, 32
	eq r3, r2, r3
	bf r3, .LBB1_7
	ldw r2, r0[3]
.LBB1_7:
	stw r1, r0[0]
	stw r2, r0[1]
	ldw r0, sp[8]
	bt r0, .LBB1_9
.LBB1_10:
	ldw r0, sp[7]
	ldw r0, r0[1]
	stw r0, r4[0]
	mkmsk r6, 1
.LBB1_11:
	ldc r0, 4
	st8 r6, r4[r0]
.LBB1_12:
	ldw r8, sp[15]
	ldw r7, sp[16]
	ldw r6, sp[17]
	ldw r5, sp[18]
	ldw r4, sp[19]
	retsp 20
	.cc_bottom _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.function
.Lfunc_end1:
	.size	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE, .Lfunc_end1-_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE

	.globl	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE
	.p2align	2
	.type	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE,@function
	.cc_top _ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.function,_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE
	.p2align 2
_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE:
	ENTSP_lu6 14
	stw r4, sp[12]
	stw r5, sp[11]
	stw r6, sp[10]
	stw r7, sp[9]
	stw r8, sp[8]
	mov r4, r0
	ldw r0, r3[1]
	stw r0, sp[2]
	ldw r8, r3[0]
	stw r8, sp[1]
	ldw r3, r2[0]
	stw r3, sp[3]
	ldw r5, r2[1]
	stw r5, sp[4]
	ldc r2, 12
	lsu r2, r0, r2
	bt r2, .LBB2_2
	ldaw r0, r0[-3]
	lsu r0, r0, r5
	bt r0, .LBB2_2
	add r1, r1, 1
	ldaw r6, sp[5]
	ldc r7, 11
	mov r0, r6
	mov r2, r7
	bl memcpy
	ldc r0, 0
	ldc r1, 128
	st8 r1, r8[r0]
	add r0, r8, 1
	mov r1, r6
	mov r2, r7
	bl memcpy
	bf r5, .LBB2_5
	ldaw r0, sp[3]
	ldw r1, r0[0]
	ldaw r0, r8[3]
	mov r2, r5
	bl memmove
.LBB2_5:
	ldaw r0, r5[3]
	stw r0, r4[0]
	mkmsk r0, 1
	bu .LBB2_6
.LBB2_2:
	ldc r0, 0
	st8 r0, r4[r0]
.LBB2_6:
	ldc r1, 4
	st8 r0, r4[r1]
	ldw r8, sp[8]
	ldw r7, sp[9]
	ldw r6, sp[10]
	ldw r5, sp[11]
	ldw r4, sp[12]
	retsp 14
	.cc_bottom _ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.function
.Lfunc_end2:
	.size	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE, .Lfunc_end2-_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE

	.globl	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.nstackwords
	.set	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.nstackwords,((_ZN9statusbar15make_error_codeENS_11BufferErrorE.nstackwords $M __misaligned_load.nstackwords) + 18)
	.globl	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxcores
	.weak	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxcores
	.set	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxcores,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxcores $M __misaligned_load.maxcores $M 1
	.globl	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxtimers
	.set	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxtimers,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxtimers $M __misaligned_load.maxtimers $M 0
	.globl	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxchanends
	.set	_ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxchanends,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxchanends $M __misaligned_load.maxchanends $M 0
	.globl	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.nstackwords
	.set	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.nstackwords,((_ZN9statusbar15make_error_codeENS_11BufferErrorE.nstackwords $M _ZNSt3__115system_categoryEv.nstackwords $M memcpy.nstackwords) + 20)
	.globl	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxcores
	.weak	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxcores
	.set	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxcores,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxcores $M _ZNSt3__115system_categoryEv.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxtimers
	.set	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxtimers,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxtimers $M _ZNSt3__115system_categoryEv.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxchanends
	.set	_ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxchanends,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxchanends $M _ZNSt3__115system_categoryEv.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.nstackwords
	.set	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.nstackwords,((memcpy.nstackwords $M memmove.nstackwords) + 14)
	.globl	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.maxcores
	.weak	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.maxcores
	.set	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.maxcores,memcpy.maxcores $M memmove.maxcores $M 1
	.globl	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.maxtimers
	.set	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.maxtimers,memcpy.maxtimers $M memmove.maxtimers $M 0
	.globl	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.maxchanends
	.set	_ZN4padl3rtp13serialize_rtpERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS5_IhLj4294967295EEE.maxchanends,memcpy.maxchanends $M memmove.maxchanends $M 0
