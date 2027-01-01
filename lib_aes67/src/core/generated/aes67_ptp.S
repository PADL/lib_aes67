	.issue_mode single
	.file	"aes67_ptp.cpp"
	.text
	.globl	ptp_init
	.p2align	1
	.type	ptp_init,@function
	.cc_top ptp_init.function,ptp_init
	.p2align 2
ptp_init:
	ENTSP_lu6 20
	stw r4, sp[18]
	stw r5, sp[17]
	stw r6, sp[16]
	stw r7, sp[15]
	stw r8, sp[14]
	stw r9, sp[13]
	stw r10, sp[12]
	stw r3, sp[1]
	mov r5, r0
	ldc r6, 0
	stw r6, sp[5]
	stw r6, sp[4]
	ldc r0, 8
	ldaw r7, sp[4]
	st8 r6, r7[r0]
	eq r0, r2, 0
	eq r0, r0, 0
	ldc r2, 9
	st8 r0, r7[r2]
	add r0, r7, 10
	ldc r2, 63738
	st16 r2, r0[r6]
	ldc r0, 12
	ldc r2, 254
	st8 r2, r7[r0]
	ldc r0, 14
	add r0, r7, r0
	mkmsk r2, 16
	st16 r2, r0[r6]
	ldc r0, 16
	ldc r2, 248
	st8 r2, r7[r0]
	stw r6, sp[10]
	stw r6, sp[9]
	ldc r0, 28
	mkmsk r4, 1
	st8 r4, r7[r0]
	ld8u r3, r1[r6]
	ld8u r11, r1[r4]
	ldc r0, 2
	ld8u r8, r1[r0]
	mkmsk r0, 2
	ld8u r10, r1[r0]
	ldc r0, 4
	ld8u r2, r1[r0]
	ldc r9, 5
	ld8u r0, r1[r9]
	ldaw r1, sp[2]
	st8 r3, r1[r6]
	or r3, r1, r4
	st8 r11, r3[r6]
	ldc r3, 2
	or r3, r1, r3
	st8 r8, r3[r6]
	mkmsk r3, 2
	or r3, r1, r3
	st8 r10, r3[r6]
	ldc r3, 4
	st8 r2, r1[r3]
	st8 r0, r1[r9]
	mov r0, r7
	bl _ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E
	ldc r2, 912
	mov r0, r5
	mov r1, r6
	bl memset
	ldw r0, sp[1]
	stw r0, r5[1]
	ldaw r0, r5[4]
	stw r6, sp[2]
	ldaw r2, sp[2]
	mov r1, r7
	bl _ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_
	ldw r10, sp[12]
	ldw r9, sp[13]
	ldw r8, sp[14]
	ldw r7, sp[15]
	ldw r6, sp[16]
	ldw r5, sp[17]
	ldw r4, sp[18]
	retsp 20
	.cc_bottom ptp_init.function
.Lfunc_end0:
	.size	ptp_init, .Lfunc_end0-ptp_init

	.weak	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E
	.p2align	1
	.type	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E,@function
	.cc_top _ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.function,_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E
	.p2align 2
_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E:
	ENTSP_lu6 10
	stw r4, sp[8]
	stw r5, sp[7]
	stw r6, sp[6]
	ldc r2, 0
	ld8u r11, r1[r2]
	mkmsk r2, 1
	ld8u r2, r1[r2]
	ldc r3, 2
	ld8u r3, r1[r3]
	mkmsk r4, 2
	ld8u r4, r1[r4]
	ldc r5, 4
	ld8u r5, r1[r5]
	ldc r6, 5
	ld8u r1, r1[r6]
	stw r1, sp[5]
	stw r5, sp[4]
	stw r4, sp[3]
	ldc r1, 254
	stw r1, sp[2]
	mkmsk r1, 8
	stw r1, sp[1]
	mov r1, r11
	bl _ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh
	ldw r6, sp[6]
	ldw r5, sp[7]
	ldw r4, sp[8]
	retsp 10
	.cc_bottom _ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.function
.Lfunc_end1:
	.size	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E, .Lfunc_end1-_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E

	.weak	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_
	.p2align	1
	.type	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_,@function
	.cc_top _ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.function,_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_
	.p2align 2
_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_:
	ENTSP_lu6 2
	stw r4, sp[1]
	mov r4, r0
	ldw r2, r2[0]
	ashr r3, r2, 32
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx
	mov r0, r4
	ldw r4, sp[1]
	retsp 2
	.cc_bottom _ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.function
.Lfunc_end2:
	.size	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_, .Lfunc_end2-_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_

	.globl	ptp_configure
	.p2align	1
	.type	ptp_configure,@function
	.cc_top ptp_configure.function,ptp_configure
	.p2align 2
ptp_configure:
	ENTSP_lu6 6
	stw r4, sp[5]
	stw r5, sp[4]
	stw r6, sp[3]
	stw r7, sp[2]
	mov r4, r1
	mov r5, r0
	ldaw r0, r5[4]
	eq r1, r2, 0
	eq r2, r1, 0
	ldw r11, r5[2]
	ldw r1, r5[3]
	ldw r6, r5[1]
	sub r6, r3, r6
	ldc r7, 10
	maccs r1, r11, r6, r7
	stw r11, r5[2]
	stw r1, r5[3]
	stw r3, r5[1]
	stw r1, sp[1]
	mov r1, r4
	mov r3, r11
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx
	ldc r0, 0
	st8 r4, r5[r0]
	ldw r7, sp[2]
	ldw r6, sp[3]
	ldw r5, sp[4]
	ldw r4, sp[5]
	retsp 6
	.cc_bottom ptp_configure.function
.Lfunc_end3:
	.size	ptp_configure, .Lfunc_end3-ptp_configure

	.globl	ptp_restart
	.p2align	1
	.type	ptp_restart,@function
	.cc_top ptp_restart.function,ptp_restart
	.p2align 2
ptp_restart:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	ldaw r11, r0[4]
	ldw r3, r0[2]
	ldw r2, r0[3]
	ldw r4, r0[1]
	sub r4, r1, r4
	ldc r5, 10
	maccs r2, r3, r4, r5
	stw r3, r0[2]
	stw r2, r0[3]
	stw r1, r0[1]
	mov r0, r11
	mov r1, r3
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom ptp_restart.function
.Lfunc_end4:
	.size	ptp_restart, .Lfunc_end4-ptp_restart

	.globl	ptp_receive
	.p2align	1
	.type	ptp_receive,@function
	.cc_top ptp_receive.function,ptp_receive
	.p2align 2
ptp_receive:
	ENTSP_lu6 4
	stw r4, sp[3]
	ldaw r11, r0[4]
	stw r1, sp[1]
	stw r2, sp[2]
	ldw r2, r0[2]
	ldw r4, r0[3]
	ldw r0, r0[1]
	sub r0, r3, r0
	ldc r1, 10
	maccs r4, r2, r0, r1
	ldaw r1, sp[1]
	mov r0, r11
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx
	ldw r4, sp[3]
	retsp 4
	.cc_bottom ptp_receive.function
.Lfunc_end5:
	.size	ptp_receive, .Lfunc_end5-ptp_receive

	.globl	ptp_poll
	.p2align	1
	.type	ptp_poll,@function
	.cc_top ptp_poll.function,ptp_poll
	.p2align 2
ptp_poll:
	ENTSP_lu6 24
	stw r4, sp[22]
	stw r5, sp[21]
	stw r6, sp[20]
	mov r4, r2
	ldaw r11, r0[4]
	ldw r2, r0[2]
	ldw r3, r0[3]
	ldw r5, r0[1]
	sub r5, r1, r5
	ldc r6, 10
	maccs r3, r2, r5, r6
	stw r2, r0[2]
	stw r3, r0[3]
	stw r1, r0[1]
	ldaw r5, sp[1]
	mov r0, r5
	mov r1, r11
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx
	ldc r0, 72
	ld8u r0, r5[r0]
	eq r0, r0, 1
	bf r0, .LBB6_1
	ldc r0, 68
	ld8u r0, r5[r0]
	stw r0, r4[0]
	ldw r0, sp[17]
	stw r0, r4[1]
	add r0, r4, 8
	ldc r2, 64
	mov r1, r5
	bl __memcpy_4
	mkmsk r0, 1
	bu .LBB6_3
.LBB6_1:
	ldc r0, 0
.LBB6_3:
	ldw r6, sp[20]
	ldw r5, sp[21]
	ldw r4, sp[22]
	retsp 24
	.cc_bottom ptp_poll.function
.Lfunc_end6:
	.size	ptp_poll, .Lfunc_end6-ptp_poll

	.globl	ptp_sent
	.p2align	1
	.type	ptp_sent,@function
	.cc_top ptp_sent.function,ptp_sent
	.p2align 2
ptp_sent:
	ENTSP_lu6 2
	ldaw r11, r0[4]
	ldw r3, r0[2]
	ldw r2, r0[3]
	ldw r0, r0[1]
	sub r0, r1, r0
	ldc r1, 10
	maccs r2, r3, r0, r1
	mov r0, r11
	mov r1, r3
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx
	retsp 2
	.cc_bottom ptp_sent.function
.Lfunc_end7:
	.size	ptp_sent, .Lfunc_end7-ptp_sent

	.globl	ptp_is_valid
	.p2align	1
	.type	ptp_is_valid,@function
	.cc_top ptp_is_valid.function,ptp_is_valid
	.p2align 2
ptp_is_valid:
	ENTSP_lu6 8
	stw r4, sp[7]
	ldaw r1, r0[4]
	ldw r3, r0[3]
	ldw r2, r0[2]
	ldaw r4, sp[1]
	mov r0, r4
	bl _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx
	ldc r0, 20
	ld8u r0, r4[r0]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom ptp_is_valid.function
.Lfunc_end8:
	.size	ptp_is_valid, .Lfunc_end8-ptp_is_valid

	.globl	ptp_get_reference
	.p2align	1
	.type	ptp_get_reference,@function
	.cc_top ptp_get_reference.function,ptp_get_reference
	.p2align 2
ptp_get_reference:
	ENTSP_lu6 24
	stw r4, sp[23]
	stw r5, sp[22]
	stw r6, sp[21]
	stw r7, sp[20]
	stw r8, sp[19]
	stw r9, sp[18]
	stw r10, sp[17]
	mov r4, r1
	mov r5, r0
	ldaw r1, r5[4]
	ldw r3, r5[3]
	ldw r2, r5[2]
	ldaw r6, sp[6]
	mov r0, r6
	bl _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx
	ldw r7, r5[2]
	ldw r8, r5[3]
	stw r8, sp[2]
	stw r7, sp[1]
	ldc r10, 0
	stw r10, sp[4]
	stw r10, sp[3]
	stw r10, sp[5]
	ldc r2, 20
	ld8u r0, r6[r2]
	mov r1, r6
	bt r0, .LBB9_2
	ldaw r1, sp[1]
.LBB9_2:
	ldaw r9, sp[12]
	mov r0, r9
	bl __memcpy_4
	mov r0, r9
	mov r1, r7
	mov r2, r8
	bl _ZNK4padl3ptp7TimeMap2atEx
	mov r2, r0
	mov r3, r1
	mov r0, r6
	mov r1, r2
	mov r2, r3
	bl _ZN4padl3ptp12to_timestampEx
	ldw r0, r5[1]
	stw r0, r4[0]
	ld16s r0, r6[r10]
	byterev r0, r0
	shr r0, r0, 16
	stw r0, r4[1]
	ldw r0, sp[7]
	shl r0, r0, 16
	ldw r1, sp[6]
	shr r1, r1, 16
	or r0, r1, r0
	byterev r0, r0
	stw r0, r4[2]
	ldw r0, sp[8]
	shl r0, r0, 16
	ldw r1, sp[7]
	shr r1, r1, 16
	or r0, r1, r0
	byterev r0, r0
	stw r0, r4[3]
	ldw r0, sp[16]
	ashr r0, r0, 6
	stw r0, r4[4]
	ldw r10, sp[17]
	ldw r9, sp[18]
	ldw r8, sp[19]
	ldw r7, sp[20]
	ldw r6, sp[21]
	ldw r5, sp[22]
	ldw r4, sp[23]
	retsp 24
	.cc_bottom ptp_get_reference.function
.Lfunc_end9:
	.size	ptp_get_reference, .Lfunc_end9-ptp_get_reference

	.weak	_ZNK4padl3ptp7TimeMap2atEx
	.p2align	1
	.type	_ZNK4padl3ptp7TimeMap2atEx,@function
	.cc_top _ZNK4padl3ptp7TimeMap2atEx.function,_ZNK4padl3ptp7TimeMap2atEx
	.p2align 2
_ZNK4padl3ptp7TimeMap2atEx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	ldw r3, r0[1]
	ldw r11, r0[0]
	ldc r4, 0
	lsub r11, r1, r1, r11, r4
	lsub r3, r2, r2, r3, r11
	ldw r3, r0[3]
	ldw r11, r0[2]
	ladd r11, r5, r11, r1, r4
	ladd r3, r6, r3, r2, r11
	bl _ZNK4padl3ptp7TimeMap6gainedEx
	ladd r2, r0, r5, r0, r4
	ladd r2, r1, r6, r1, r2
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZNK4padl3ptp7TimeMap2atEx.function
.Lfunc_end10:
	.size	_ZNK4padl3ptp7TimeMap2atEx, .Lfunc_end10-_ZNK4padl3ptp7TimeMap2atEx

	.globl	ptp_get_grandmaster
	.p2align	1
	.type	ptp_get_grandmaster,@function
	.cc_top ptp_get_grandmaster.function,ptp_get_grandmaster
	.p2align 2
ptp_get_grandmaster:
	ENTSP_lu6 2
	mov r3, r1
	ldc r1, 187
	add r1, r0, r1
	ldc r2, 8
	mov r0, r3
	bl memmove
	retsp 2
	.cc_bottom ptp_get_grandmaster.function
.Lfunc_end11:
	.size	ptp_get_grandmaster, .Lfunc_end11-ptp_get_grandmaster

	.weak	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh
	.p2align	1
	.type	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh,@function
	.cc_top _ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.function,_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh
	.p2align 2
_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh:
	ENTSP_lu6 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	mov r4, r0
	ldw r0, sp[11]
	ldw r11, sp[10]
	ldw r5, sp[9]
	ldw r6, sp[8]
	ldw r7, sp[7]
	shl r1, r1, 24
	shl r2, r2, 16
	or r1, r2, r1
	shl r2, r3, 8
	or r1, r1, r2
	or r1, r1, r7
	shl r2, r6, 24
	shl r3, r5, 16
	or r2, r2, r3
	shl r3, r11, 8
	or r2, r2, r3
	or r0, r2, r0
	byterev r5, r1
	byterev r1, r0
	add r0, r4, 4
	bl __misaligned_store
	mov r0, r4
	mov r1, r5
	bl __misaligned_store
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	retsp 6
	.cc_bottom _ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.function
.Lfunc_end12:
	.size	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh, .Lfunc_end12-_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI13_0:
	.long	8388608
.LCPI13_1:
	.long	4286578687
.LCPI13_2:
	.long	4286578688
.LCPI13_3:
	.long	1048575
	.text
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx
	.p2align	1
	.type	_ZNK4padl3ptp7TimeMap6gainedEx,@function
	.cc_top _ZNK4padl3ptp7TimeMap6gainedEx.function,_ZNK4padl3ptp7TimeMap6gainedEx
	.p2align 2
_ZNK4padl3ptp7TimeMap6gainedEx:
	ENTSP_lu6 0
	extsp 4
	stw r4, sp[2]
	stw r5, sp[1]
	stw r6, sp[0]
	ldw r11, cp[.LCPI13_0]
	lss r4, r2, r11
	ldc r3, 0
	bt r4, .LBB13_2
	mov r1, r3
.LBB13_2:
	bt r4, .LBB13_4
	mov r2, r11
.LBB13_4:
	ldw r11, cp[.LCPI13_2]
	eq r4, r2, r11
	bt r4, .LBB13_5
	ldw r4, cp[.LCPI13_1]
	lss r4, r4, r2
	bf r4, .LBB13_8
	bu .LBB13_9
.LBB13_5:
	mkmsk r4, 1
	bt r4, .LBB13_9
.LBB13_8:
	mov r1, r3
.LBB13_9:
	bt r4, .LBB13_11
	mov r2, r11
.LBB13_11:
	ldc r11, 12
	shl r11, r2, r11
	ldc r4, 20
	shr r5, r1, r4
	or r11, r5, r11
	ashr r2, r2, r4
	ldw r0, r0[4]
	ashr r4, r0, 32
	lmul r5, r6, r11, r0, r3, r3
	mul r11, r11, r4
	lmul r2, r11, r2, r0, r5, r11
	ashr r2, r11, 16
	shl r11, r11, 16
	shr r4, r6, 16
	or r11, r4, r11
	ldw r4, cp[.LCPI13_3]
	and r1, r1, r4
	mov r4, r3
	mov r5, r3
	maccs r4, r5, r1, r0
	ashr r1, r4, 32
	ashr r0, r4, 4
	ladd r3, r0, r11, r0, r3
	ladd r2, r1, r2, r1, r3
	ldw r6, sp[0]
	ldw r5, sp[1]
	ldw r4, sp[2]
	ldaw sp, sp[4]
	retsp 0
	.cc_bottom _ZNK4padl3ptp7TimeMap6gainedEx.function
.Lfunc_end13:
	.size	_ZNK4padl3ptp7TimeMap6gainedEx, .Lfunc_end13-_ZNK4padl3ptp7TimeMap6gainedEx

	.globl	ptp_init.nstackwords
	.weak	ptp_init.nstackwords
	.set	ptp_init.nstackwords,((_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.nstackwords $M _ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.nstackwords $M memset.nstackwords) + 20)
	.globl	ptp_init.maxcores
	.weak	ptp_init.maxcores
	.set	ptp_init.maxcores,_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxcores $M _ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxcores $M memset.maxcores $M 1
	.globl	ptp_init.maxtimers
	.weak	ptp_init.maxtimers
	.set	ptp_init.maxtimers,_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxtimers $M _ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxtimers $M memset.maxtimers $M 0
	.globl	ptp_init.maxchanends
	.weak	ptp_init.maxchanends
	.set	ptp_init.maxchanends,_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxchanends $M _ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.nstackwords
	.weak	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.nstackwords
	.set	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.nstackwords,((_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.nstackwords) + 10)
	.globl	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxcores
	.weak	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxcores
	.set	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxcores,_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxcores $M 1
	.globl	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxtimers
	.weak	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxtimers
	.set	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxtimers,_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxtimers $M 0
	.globl	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxchanends
	.weak	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxchanends
	.set	_ZN9statusbar3tsn13ClockIdentity10from_eui48ERKNS_4ieee5Eui48E.maxchanends,_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxchanends $M 0
	.globl	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.nstackwords
	.weak	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.nstackwords
	.set	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.nstackwords) + 2)
	.globl	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxcores
	.weak	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxcores
	.set	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxcores $M 1
	.globl	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxtimers
	.weak	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxtimers
	.set	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxtimers $M 0
	.globl	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxchanends
	.weak	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxchanends
	.set	_ZNSt3__112construct_atB8nn200100IN4padl3ptp13OrdinaryClockINS2_18AveragingEstimatorEEEJRNS2_11ClockConfigEiEPS5_EEPT_SA_DpOT0_.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxchanends $M 0
	.globl	ptp_configure.nstackwords
	.weak	ptp_configure.nstackwords
	.set	ptp_configure.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.nstackwords) + 6)
	.globl	ptp_configure.maxcores
	.weak	ptp_configure.maxcores
	.set	ptp_configure.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxcores $M 1
	.globl	ptp_configure.maxtimers
	.weak	ptp_configure.maxtimers
	.set	ptp_configure.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxtimers $M 0
	.globl	ptp_configure.maxchanends
	.weak	ptp_configure.maxchanends
	.set	ptp_configure.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxchanends $M 0
	.globl	ptp_restart.nstackwords
	.weak	ptp_restart.nstackwords
	.set	ptp_restart.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.nstackwords) + 4)
	.globl	ptp_restart.maxcores
	.weak	ptp_restart.maxcores
	.set	ptp_restart.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxcores $M 1
	.globl	ptp_restart.maxtimers
	.weak	ptp_restart.maxtimers
	.set	ptp_restart.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxtimers $M 0
	.globl	ptp_restart.maxchanends
	.weak	ptp_restart.maxchanends
	.set	ptp_restart.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxchanends $M 0
	.globl	ptp_receive.nstackwords
	.weak	ptp_receive.nstackwords
	.set	ptp_receive.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.nstackwords) + 4)
	.globl	ptp_receive.maxcores
	.weak	ptp_receive.maxcores
	.set	ptp_receive.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxcores $M 1
	.globl	ptp_receive.maxtimers
	.weak	ptp_receive.maxtimers
	.set	ptp_receive.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxtimers $M 0
	.globl	ptp_receive.maxchanends
	.weak	ptp_receive.maxchanends
	.set	ptp_receive.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxchanends $M 0
	.globl	ptp_poll.nstackwords
	.weak	ptp_poll.nstackwords
	.set	ptp_poll.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.nstackwords $M __memcpy_4.nstackwords) + 24)
	.globl	ptp_poll.maxcores
	.weak	ptp_poll.maxcores
	.set	ptp_poll.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxcores $M __memcpy_4.maxcores $M 1
	.globl	ptp_poll.maxtimers
	.weak	ptp_poll.maxtimers
	.set	ptp_poll.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxtimers $M __memcpy_4.maxtimers $M 0
	.globl	ptp_poll.maxchanends
	.weak	ptp_poll.maxchanends
	.set	ptp_poll.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxchanends $M __memcpy_4.maxchanends $M 0
	.globl	ptp_sent.nstackwords
	.weak	ptp_sent.nstackwords
	.set	ptp_sent.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.nstackwords) + 2)
	.globl	ptp_sent.maxcores
	.weak	ptp_sent.maxcores
	.set	ptp_sent.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxcores $M 1
	.globl	ptp_sent.maxtimers
	.weak	ptp_sent.maxtimers
	.set	ptp_sent.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxtimers $M 0
	.globl	ptp_sent.maxchanends
	.weak	ptp_sent.maxchanends
	.set	ptp_sent.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxchanends $M 0
	.globl	ptp_is_valid.nstackwords
	.weak	ptp_is_valid.nstackwords
	.set	ptp_is_valid.nstackwords,((_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.nstackwords) + 8)
	.globl	ptp_is_valid.maxcores
	.weak	ptp_is_valid.maxcores
	.set	ptp_is_valid.maxcores,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxcores $M 1
	.globl	ptp_is_valid.maxtimers
	.weak	ptp_is_valid.maxtimers
	.set	ptp_is_valid.maxtimers,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxtimers $M 0
	.globl	ptp_is_valid.maxchanends
	.weak	ptp_is_valid.maxchanends
	.set	ptp_is_valid.maxchanends,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxchanends $M 0
	.globl	ptp_get_reference.nstackwords
	.weak	ptp_get_reference.nstackwords
	.set	ptp_get_reference.nstackwords,((_ZN4padl3ptp12to_timestampEx.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.nstackwords $M _ZNK4padl3ptp7TimeMap2atEx.nstackwords $M __memcpy_4.nstackwords) + 24)
	.globl	ptp_get_reference.maxcores
	.weak	ptp_get_reference.maxcores
	.set	ptp_get_reference.maxcores,_ZN4padl3ptp12to_timestampEx.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxcores $M _ZNK4padl3ptp7TimeMap2atEx.maxcores $M __memcpy_4.maxcores $M 1
	.globl	ptp_get_reference.maxtimers
	.weak	ptp_get_reference.maxtimers
	.set	ptp_get_reference.maxtimers,_ZN4padl3ptp12to_timestampEx.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxtimers $M _ZNK4padl3ptp7TimeMap2atEx.maxtimers $M __memcpy_4.maxtimers $M 0
	.globl	ptp_get_reference.maxchanends
	.weak	ptp_get_reference.maxchanends
	.set	ptp_get_reference.maxchanends,_ZN4padl3ptp12to_timestampEx.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxchanends $M _ZNK4padl3ptp7TimeMap2atEx.maxchanends $M __memcpy_4.maxchanends $M 0
	.globl	_ZNK4padl3ptp7TimeMap2atEx.nstackwords
	.weak	_ZNK4padl3ptp7TimeMap2atEx.nstackwords
	.set	_ZNK4padl3ptp7TimeMap2atEx.nstackwords,((_ZNK4padl3ptp7TimeMap6gainedEx.nstackwords) + 4)
	.globl	_ZNK4padl3ptp7TimeMap2atEx.maxcores
	.weak	_ZNK4padl3ptp7TimeMap2atEx.maxcores
	.set	_ZNK4padl3ptp7TimeMap2atEx.maxcores,_ZNK4padl3ptp7TimeMap6gainedEx.maxcores $M 1
	.globl	_ZNK4padl3ptp7TimeMap2atEx.maxtimers
	.weak	_ZNK4padl3ptp7TimeMap2atEx.maxtimers
	.set	_ZNK4padl3ptp7TimeMap2atEx.maxtimers,_ZNK4padl3ptp7TimeMap6gainedEx.maxtimers $M 0
	.globl	_ZNK4padl3ptp7TimeMap2atEx.maxchanends
	.weak	_ZNK4padl3ptp7TimeMap2atEx.maxchanends
	.set	_ZNK4padl3ptp7TimeMap2atEx.maxchanends,_ZNK4padl3ptp7TimeMap6gainedEx.maxchanends $M 0
	.globl	ptp_get_grandmaster.nstackwords
	.weak	ptp_get_grandmaster.nstackwords
	.set	ptp_get_grandmaster.nstackwords,((memmove.nstackwords) + 2)
	.globl	ptp_get_grandmaster.maxcores
	.weak	ptp_get_grandmaster.maxcores
	.set	ptp_get_grandmaster.maxcores,memmove.maxcores $M 1
	.globl	ptp_get_grandmaster.maxtimers
	.weak	ptp_get_grandmaster.maxtimers
	.set	ptp_get_grandmaster.maxtimers,memmove.maxtimers $M 0
	.globl	ptp_get_grandmaster.maxchanends
	.weak	ptp_get_grandmaster.maxchanends
	.set	ptp_get_grandmaster.maxchanends,memmove.maxchanends $M 0
	.globl	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.nstackwords
	.weak	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.nstackwords
	.set	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.nstackwords,((__misaligned_store.nstackwords) + 6)
	.globl	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxcores
	.weak	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxcores
	.set	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxcores,__misaligned_store.maxcores $M 1
	.globl	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxtimers
	.weak	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxtimers
	.set	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxtimers,__misaligned_store.maxtimers $M 0
	.globl	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxchanends
	.weak	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxchanends
	.set	_ZN9statusbar3tsn13ClockIdentityC2Ehhhhhhhh.maxchanends,__misaligned_store.maxchanends $M 0
	.globl	_ZNK4padl3ptp7TimeMap6gainedEx.nstackwords
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx.nstackwords
	.set	_ZNK4padl3ptp7TimeMap6gainedEx.nstackwords,4
	.globl	_ZNK4padl3ptp7TimeMap6gainedEx.maxcores
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx.maxcores
	.set	_ZNK4padl3ptp7TimeMap6gainedEx.maxcores,1
	.globl	_ZNK4padl3ptp7TimeMap6gainedEx.maxtimers
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx.maxtimers
	.set	_ZNK4padl3ptp7TimeMap6gainedEx.maxtimers,0
	.globl	_ZNK4padl3ptp7TimeMap6gainedEx.maxchanends
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx.maxchanends
	.set	_ZNK4padl3ptp7TimeMap6gainedEx.maxchanends,0
