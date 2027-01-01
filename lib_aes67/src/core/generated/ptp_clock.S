	.issue_mode single
	.file	"ptp_clock.cpp"
	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI0_0:
	.long	1000000000
.LCPI0_1:
	.long	4294967072
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx:
	ENTSP_lu6 12
	stw r4, sp[10]
	stw r5, sp[9]
	stw r6, sp[8]
	stw r7, sp[7]
	stw r8, sp[6]
	stw r9, sp[5]
	stw r10, sp[4]
	mov r4, r3
	mov r5, r2
	mov r7, r1
	mov r6, r0
	ldc r2, 32
	bl __memcpy_4
	ldw r0, r7[5]
	ldw r1, r7[6]
	stw r4, sp[3]
	stw r4, r6[9]
	stw r5, sp[2]
	stw r5, r6[8]
	stw r1, r6[11]
	stw r0, r6[10]
	ldc r0, 48
	add r9, r6, r0
	ldc r0, 72
	add r0, r6, r0
	ldc r1, 116
	ldc r8, 0
	st8 r8, r6[r1]
	ldc r1, 120
	add r1, r6, r1
	stw r8, r1[1]
	stw r8, r1[0]
	ldc r2, 37
	mov r1, r8
	bl memset
	ldc r0, 128
	st8 r8, r6[r0]
	ldc r0, 132
	add r0, r6, r0
	stw r8, r0[1]
	stw r8, r0[0]
	ldc r0, 140
	add r0, r6, r0
	st16 r8, r0[r8]
	ldc r0, 141
	add r0, r6, r0
	stw r0, sp[1]
	ldc r0, 144
	add r0, r6, r0
	st16 r8, r0[r8]
	ldc r0, 146
	st8 r8, r6[r0]
	ldc r0, 148
	add r0, r6, r0
	st16 r8, r0[r8]
	ldc r0, 150
	st8 r8, r6[r0]
	ldc r0, 151
	add r10, r6, r0
	ldc r0, 155
	add r0, r6, r0
	mov r1, r8
	bl __misaligned_store
	mov r0, r10
	mov r1, r8
	bl __misaligned_store
	ldc r0, 160
	add r10, r6, r0
	ldc r0, 188
	add r4, r6, r0
	ldc r2, 21
	mov r0, r9
	mov r1, r8
	bl memset
	ldc r2, 25
	mov r0, r10
	mov r1, r8
	bl memset
	mov r0, r4
	bl _ZN4padl3ptp14CandidateTableC2Ev
	ldc r0, 408
	add r0, r6, r0
	ldc r1, 452
	st8 r8, r6[r1]
	ldc r1, 460
	st8 r8, r6[r1]
	ldc r1, 464
	add r4, r6, r1
	ldc r2, 42
	mov r1, r8
	bl memset
	stw r8, r4[1]
	ldw r0, cp[.LCPI0_0]
	stw r0, r4[0]
	ldc r0, 472
	st8 r8, r6[r0]
	ldc r0, 480
	st8 r8, r6[r0]
	ldc r0, 484
	add r0, r6, r0
	ldc r2, 224
	mov r1, r8
	bl memset
	ldw r10, cp[.LCPI0_1]
	ldc r4, 708
	ldc r5, 718
	ldc r9, 18
.LBB0_1:
	add r0, r6, r10
	add r1, r0, r4
	st16 r8, r1[r8]
	add r0, r0, r5
	mov r1, r8
	mov r2, r9
	bl memset
	ldaw r10, r10[7]
	bt r10, .LBB0_1
	add r0, r6, r4
	ldc r1, 744
	add r4, r6, r1
	ldc r2, 34
	mov r1, r8
	bl memset
	mkmsk r0, 1
	stw r0, r4[0]
	ldc r1, 28
	ld8u r1, r7[r1]
	ldw r2, sp[1]
	st8 r1, r2[r8]
	mkmsk r1, 5
.LBB0_3:
	eq r2, r8, 8
	bt r2, .LBB0_4
	ld8u r2, r7[r8]
	mul r0, r0, r1
	add r0, r0, r2
	stw r0, r4[0]
	add r8, r8, 1
	bu .LBB0_3
.LBB0_4:
	ldc r1, 0
	mov r0, r6
	ldw r2, sp[2]
	ldw r3, sp[3]
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx
	ldw r10, sp[4]
	ldw r9, sp[5]
	ldw r8, sp[6]
	ldw r7, sp[7]
	ldw r6, sp[8]
	ldw r5, sp[9]
	ldw r4, sp[10]
	retsp 12
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.function
.Lfunc_end0:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx, .Lfunc_end0-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx

	.weak	_ZN4padl3ptp14CandidateTableC2Ev
	.p2align	1
	.type	_ZN4padl3ptp14CandidateTableC2Ev,@function
	.cc_top _ZN4padl3ptp14CandidateTableC2Ev.function,_ZN4padl3ptp14CandidateTableC2Ev
	.p2align 2
_ZN4padl3ptp14CandidateTableC2Ev:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	stw r9, sp[2]
	stw r10, sp[1]
	mov r4, r0
	ldc r6, 0
	ldc r2, 220
	mov r1, r6
	bl memset
	ldc r8, 2
	ldc r9, 6
	ldc r10, 26
	mkmsk r7, 4
	mov r5, r6
.LBB1_1:
	add r0, r4, r5
	st16 r6, r0[r6]
	st8 r6, r0[r8]
	add r1, r0, 4
	st16 r6, r1[r6]
	st8 r6, r0[r9]
	ldaw r1, r0[4]
	st16 r6, r1[r6]
	add r0, r0, r10
	ldaw r5, r5[11]
	mov r1, r6
	mov r2, r7
	bl memset
	ldc r0, 220
	eq r0, r5, r0
	bf r0, .LBB1_1
	ldw r10, sp[1]
	ldw r9, sp[2]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom _ZN4padl3ptp14CandidateTableC2Ev.function
.Lfunc_end1:
	.size	_ZN4padl3ptp14CandidateTableC2Ev, .Lfunc_end1-_ZN4padl3ptp14CandidateTableC2Ev

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx:
	ENTSP_lu6 18
	stw r4, sp[16]
	stw r5, sp[15]
	stw r6, sp[14]
	stw r7, sp[13]
	stw r8, sp[12]
	mov r4, r3
	mov r5, r2
	mov r6, r1
	mov r7, r0
	ldaw r8, sp[1]
	mov r0, r8
	mov r1, r7
	bl _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv
	ldc r0, 144
	add r0, r7, r0
	ldc r1, 40
	ldc r2, 0
	st8 r2, r8[r1]
	stw r2, sp[10]
	stw r2, sp[9]
	stw r2, sp[8]
	ldc r2, 41
	mov r1, r8
	bl memcpy
	mov r0, r7
	mov r1, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx
	ldw r8, sp[12]
	ldw r7, sp[13]
	ldw r6, sp[14]
	ldw r5, sp[15]
	ldw r4, sp[16]
	retsp 18
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.function
.Lfunc_end2:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx, .Lfunc_end2-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r4, r0
	ldc r0, 8
	ld8u r11, r4[r0]
	ldc r6, 9
	eq r5, r1, r11
	bf r5, .LBB3_2
	ld8u r11, r4[r6]
	eq r11, r11, r2
	bt r11, .LBB3_4
.LBB3_2:
	ldw r11, sp[5]
	st8 r1, r4[r0]
	st8 r2, r4[r6]
	mov r0, r4
	mov r1, r3
	mov r2, r11
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx
	bt r5, .LBB3_4
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv
.LBB3_4:
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.function
.Lfunc_end3:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx, .Lfunc_end3-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r4, r2
	mov r5, r1
	mov r6, r0
	ldc r0, 188
	add r0, r6, r0
	bl _ZN4padl3ptp14CandidateTable5clearEv
	ldc r1, 0
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.function
.Lfunc_end4:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx, .Lfunc_end4-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv:
	ENTSP_lu6 2
	ldc r1, 140
	ldc r2, 0
	st8 r2, r0[r1]
	ldc r1, 68
	ld8u r1, r0[r1]
	eq r1, r1, 1
	bf r1, .LBB5_2
	ldaw r0, r0[8]
	bl _ZN4padl3ptp18AveragingEstimator9lose_lockEv
.LBB5_2:
	retsp 2
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.function
.Lfunc_end5:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv, .Lfunc_end5-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv

	.weak	_ZN4padl3ptp14CandidateTable5clearEv
	.p2align	1
	.type	_ZN4padl3ptp14CandidateTable5clearEv,@function
	.cc_top _ZN4padl3ptp14CandidateTable5clearEv.function,_ZN4padl3ptp14CandidateTable5clearEv
	.p2align 2
_ZN4padl3ptp14CandidateTable5clearEv:
	ENTSP_lu6 64
	stw r4, sp[63]
	stw r5, sp[62]
	stw r6, sp[61]
	stw r7, sp[60]
	stw r8, sp[59]
	stw r9, sp[58]
	stw r10, sp[57]
	stw r0, sp[1]
	ldaw r5, sp[2]
	ldc r7, 0
	ldc r2, 220
	mov r0, r5
	mov r1, r7
	bl memset
	ldc r9, 2
	ldc r10, 6
	ldc r4, 26
	mkmsk r8, 4
	mov r6, r7
.LBB6_1:
	add r0, r5, r6
	st16 r7, r0[r7]
	st8 r7, r0[r9]
	add r1, r0, 4
	st16 r7, r1[r7]
	st8 r7, r0[r10]
	ldaw r1, r0[4]
	st16 r7, r1[r7]
	add r0, r0, r4
	ldaw r6, r6[11]
	mov r1, r7
	mov r2, r8
	bl memset
	ldc r0, 220
	eq r0, r6, r0
	bf r0, .LBB6_1
	ldaw r1, sp[2]
	ldc r2, 220
	ldw r0, sp[1]
	bl __memcpy_4
	ldw r10, sp[57]
	ldw r9, sp[58]
	ldw r8, sp[59]
	ldw r7, sp[60]
	ldw r6, sp[61]
	ldw r5, sp[62]
	ldw r4, sp[63]
	retsp 64
	.cc_bottom _ZN4padl3ptp14CandidateTable5clearEv.function
.Lfunc_end6:
	.size	_ZN4padl3ptp14CandidateTable5clearEv, .Lfunc_end6-_ZN4padl3ptp14CandidateTable5clearEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx:
	ENTSP_lu6 46
	stw r4, sp[44]
	stw r5, sp[43]
	stw r6, sp[42]
	stw r7, sp[41]
	stw r8, sp[40]
	stw r9, sp[39]
	mov r5, r3
	mov r6, r2
	mov r4, r0
	ldw r8, r1[1]
	stw r8, sp[2]
	ldw r9, r1[0]
	stw r9, sp[1]
	stw r9, sp[28]
	stw r8, sp[29]
	ldaw r7, sp[30]
	ldaw r1, sp[28]
	mov r0, r7
	bl _ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE
	ldc r0, 34
	ld8u r0, r7[r0]
	eq r0, r0, 1
	bf r0, .LBB7_15
	ldc r0, 4
	ld8u r0, r7[r0]
	ldc r1, 8
	ld8u r1, r4[r1]
	eq r0, r0, r1
	bf r0, .LBB7_15
	ldaw r0, sp[35]
	mov r1, r4
	bl _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_
	bf r0, .LBB7_3
.LBB7_15:
	ldw r9, sp[39]
	ldw r8, sp[40]
	ldw r7, sp[41]
	ldw r6, sp[42]
	ldw r5, sp[43]
	ldw r4, sp[44]
	retsp 46
.LBB7_3:
	ldc r0, 0
	ld8u r0, r7[r0]
	zext r0, 4
	ldc r1, 11
	lsu r1, r1, r0
	bt r1, .LBB7_15
	bru r0
	.jmptable .LBB7_7,.LBB7_10,.LBB7_15,.LBB7_15,.LBB7_15,.LBB7_15,.LBB7_15,.LBB7_15,.LBB7_7,.LBB7_12,.LBB7_15,.LBB7_5
.LBB7_7:
	stw r9, sp[7]
	stw r8, sp[8]
	ldaw r7, sp[11]
	ldaw r1, sp[7]
	mov r0, r7
	bl _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE
	ldc r0, 44
	ld8u r0, r7[r0]
	eq r0, r0, 1
	bf r0, .LBB7_15
	ldaw r1, sp[30]
	mov r0, r4
	bl _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	bf r0, .LBB7_15
	ldaw r1, sp[11]
	mov r0, r4
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx
	bu .LBB7_15
.LBB7_10:
	stw r9, sp[5]
	stw r8, sp[6]
	ldaw r7, sp[11]
	ldaw r1, sp[5]
	mov r0, r7
	bl _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE
	ldc r0, 44
	ld8u r0, r7[r0]
	eq r0, r0, 1
	bf r0, .LBB7_15
	ldaw r1, sp[30]
	mov r0, r4
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx
	bu .LBB7_15
.LBB7_12:
	stw r9, sp[3]
	stw r8, sp[4]
	ldaw r5, sp[11]
	ldaw r1, sp[3]
	mov r0, r5
	bl _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE
	ldc r0, 54
	ld8u r0, r5[r0]
	eq r0, r0, 1
	bf r0, .LBB7_15
	ldaw r1, sp[30]
	mov r0, r4
	bl _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	bf r0, .LBB7_15
	ldaw r1, sp[11]
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE
	bu .LBB7_15
.LBB7_5:
	stw r9, sp[9]
	stw r8, sp[10]
	ldaw r7, sp[11]
	ldaw r1, sp[9]
	mov r0, r7
	bl _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE
	ldc r0, 64
	ld8u r0, r7[r0]
	eq r0, r0, 1
	bf r0, .LBB7_15
	ldaw r1, sp[11]
	mov r0, r4
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx
	bu .LBB7_15
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.function
.Lfunc_end7:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx, .Lfunc_end7-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx

	.weak	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_
	.p2align	1
	.type	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_,@function
	.cc_top _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.function,_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_
	.p2align 2
_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_:
	ENTSP_lu6 2
	ldc r2, 8
	bl _ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE
	retsp 2
	.cc_bottom _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.function
.Lfunc_end8:
	.size	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_, .Lfunc_end8-_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	mov r5, r3
	mov r4, r2
	mov r6, r1
	mov r7, r0
	ldc r0, 6
	ld8u r0, r6[r0]
	zext r0, 1
	ldc r8, 0
	bt r0, .LBB9_3
	ldc r0, 53
	add r0, r6, r0
	mov r1, r7
	bl _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_
	bt r0, .LBB9_3
	ldc r0, 61
	add r1, r6, r0
	ld8u r0, r6[r0]
	mkmsk r2, 1
	ld8u r1, r1[r2]
	shl r1, r1, 8
	or r0, r1, r0
	byterev r0, r0
	shr r0, r0, 16
	mkmsk r1, 8
	lsu r8, r0, r1
.LBB9_3:
	mov r0, r7
	mov r1, r6
	bl _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	bf r0, .LBB9_4
	bf r8, .LBB9_7
	mov r0, r7
	mov r1, r6
	mov r2, r4
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx
	bu .LBB9_7
.LBB9_4:
	stw r5, sp[1]
	mov r0, r7
	mov r1, r6
	mov r2, r8
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx
.LBB9_7:
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.function
.Lfunc_end9:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx, .Lfunc_end9-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE:
	ENTSP_lu6 2
	ldc r2, 128
	ld8u r2, r0[r2]
	eq r2, r2, 2
	bf r2, .LBB10_1
	ldc r2, 144
	add r0, r0, r2
	ldaw r1, r1[5]
	bl _ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE
	retsp 2
.LBB10_1:
	ldc r0, 0
	retsp 2
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.function
.Lfunc_end10:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE, .Lfunc_end10-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx:
	ENTSP_lu6 10
	stw r4, sp[8]
	stw r5, sp[7]
	stw r6, sp[6]
	stw r7, sp[5]
	stw r8, sp[4]
	stw r9, sp[3]
	stw r10, sp[2]
	mov r6, r3
	mov r7, r2
	mov r8, r1
	mov r4, r0
	ldc r0, 30
	add r1, r8, r0
	ld8u r0, r8[r0]
	mkmsk r2, 1
	ld8u r1, r1[r2]
	shl r1, r1, 8
	or r0, r1, r0
	byterev r0, r0
	shr r0, r0, 16
	ldc r1, 408
	add r9, r4, r1
	ldc r5, 0
	ld16s r1, r9[r5]
	zext r1, 16
	eq r1, r1, r0
	ldc r10, 412
	bt r1, .LBB11_2
	st16 r0, r9[r5]
	add r0, r4, r10
	ldc r2, 26
	mov r1, r5
	bl memset
.LBB11_2:
	mov r0, r9
	mov r1, r8
	mov r2, r7
	mov r3, r6
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx
	bf r0, .LBB11_12
	ldaw r0, r4[8]
	ldc r1, 420
	add r1, r4, r1
	ldw r2, r1[1]
	ldw r1, r1[0]
	ldc r3, 428
	add r3, r4, r3
	ldw r11, r3[1]
	ldw r3, r3[0]
	ladd r3, r1, r3, r1, r5
	ladd r3, r2, r11, r2, r3
	add r6, r4, r10
	ldw r3, r6[0]
	ldw r11, r6[1]
	stw r11, sp[1]
	bl _ZN4padl3ptp18AveragingEstimator7on_syncExx
	ldc r0, 440
	add r0, r4, r0
	ldw r2, r0[0]
	ldw r1, r0[1]
	ldw r3, r6[0]
	ldw r11, r6[1]
	eq r6, r1, r11
	bt r6, .LBB11_4
	lss r6, r11, r1
	bf r6, .LBB11_7
	bu .LBB11_8
.LBB11_4:
	lsu r6, r3, r2
	bt r6, .LBB11_8
.LBB11_7:
	mov r1, r11
.LBB11_8:
	bt r6, .LBB11_10
	mov r2, r3
.LBB11_10:
	stw r2, r0[0]
	stw r1, r0[1]
	ldc r0, 67
	ld8u r0, r4[r0]
	eq r0, r0, 1
	bf r0, .LBB11_12
	ldc r0, 184
	ld8u r0, r4[r0]
	ldc r1, 141
	st8 r0, r4[r1]
	ldc r0, 140
	st8 r5, r4[r0]
.LBB11_12:
	ldw r10, sp[2]
	ldw r9, sp[3]
	ldw r8, sp[4]
	ldw r7, sp[5]
	ldw r6, sp[6]
	ldw r5, sp[7]
	ldw r4, sp[8]
	retsp 10
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.function
.Lfunc_end11:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx, .Lfunc_end11-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx:
	ENTSP_lu6 14
	stw r4, sp[12]
	stw r5, sp[11]
	stw r6, sp[10]
	stw r7, sp[9]
	stw r8, sp[8]
	stw r9, sp[7]
	stw r10, sp[6]
	mov r5, r3
	mov r4, r2
	mov r7, r1
	mov r6, r0
	ldc r0, 128
	ld8u r0, r6[r0]
	eq r0, r0, 1
	bf r0, .LBB12_3
	ldc r0, 708
	add r8, r6, r0
	ldw r9, r8[0]
	eq r0, r9, 8
	bt r0, .LBB12_3
	ldc r0, 30
	add r1, r7, r0
	ld8u r0, r7[r0]
	mkmsk r2, 1
	ld8u r1, r1[r2]
	shl r1, r1, 8
	or r0, r1, r0
	byterev r0, r0
	shr r0, r0, 16
	stw r0, sp[2]
	ldaw r1, r7[5]
	ldaw r0, sp[3]
	stw r0, sp[1]
	ldc r2, 10
	bl memcpy
	add r0, r7, 8
	bl __misaligned_load
	mov r10, r0
	ldaw r0, r7[3]
	bl __misaligned_load
	byterev r7, r0
	byterev r10, r10
	add r0, r9, 1
	stw r0, r8[0]
	ldc r0, 484
	ldc r1, 28
	lmul r0, r6, r9, r1, r6, r0
	ldc r0, 0
	ldw r1, sp[2]
	st16 r1, r6[r0]
	add r0, r6, 2
	ldw r1, sp[1]
	ldc r2, 10
	bl memcpy
	stw r10, r6[4]
	stw r7, r6[3]
	stw r5, r6[6]
	stw r4, r6[5]
.LBB12_3:
	ldw r10, sp[6]
	ldw r9, sp[7]
	ldw r8, sp[8]
	ldw r7, sp[9]
	ldw r6, sp[10]
	ldw r5, sp[11]
	ldw r4, sp[12]
	retsp 14
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.function
.Lfunc_end12:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx, .Lfunc_end12-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI13_0:
	.long	1000000000
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE:
	ENTSP_lu6 16
	stw r4, sp[14]
	stw r5, sp[13]
	stw r6, sp[12]
	stw r7, sp[11]
	stw r8, sp[10]
	stw r9, sp[9]
	stw r10, sp[8]
	mov r4, r1
	mov r5, r0
	ldc r0, 34
	add r1, r4, r0
	ldaw r6, sp[5]
	mov r0, r6
	bl _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE
	ldaw r0, r4[11]
	ldw r1, r5[0]
	ldw r2, r5[1]
	stw r2, sp[3]
	stw r1, sp[2]
	ldaw r1, sp[4]
	ldc r7, 0
	ldc r2, 256
	st16 r2, r1[r7]
	ldaw r1, sp[2]
	bl _ZNK4padl3ptp12PortIdentityeqERKS1_
	bf r0, .LBB13_15
	ldc r0, 8
	ld8u r0, r6[r0]
	eq r0, r0, 1
	bf r0, .LBB13_15
	ldc r0, 30
	add r1, r4, r0
	ld8u r0, r4[r0]
	mkmsk r2, 1
	ld8u r1, r1[r2]
	shl r1, r1, 8
	or r0, r1, r0
	byterev r0, r0
	shr r0, r0, 16
	ldc r1, 740
	add r1, r5, r1
	ld16s r1, r1[r7]
	zext r1, 16
	eq r0, r0, r1
	bf r0, .LBB13_15
	ldc r6, 460
	ld8u r0, r5[r6]
	eq r0, r0, 1
	bf r0, .LBB13_15
	ldc r0, 33
	ld8u r0, r4[r0]
	sext r0, 8
	ldc r1, 6
	bl _ZN4padl3ptp11interval_nsEaa
	ldw r2, cp[.LCPI13_0]
	bt r1, .LBB13_5
	lsu r3, r2, r0
	bf r3, .LBB13_8
	bu .LBB13_9
.LBB13_5:
	lss r3, r7, r1
	bt r3, .LBB13_9
.LBB13_8:
	mov r0, r2
.LBB13_9:
	bt r3, .LBB13_11
	mov r1, r7
.LBB13_11:
	add r7, r5, r6
	ldc r2, 464
	add r2, r5, r2
	stw r1, r2[1]
	stw r0, r2[0]
	ldc r0, 64
	ld8u r0, r5[r0]
	eq r0, r0, 1
	bf r0, .LBB13_13
	ldc r0, 452
	add r8, r5, r0
	ldaw r5, r5[8]
	ldw r9, sp[6]
	ldw r10, sp[5]
	add r0, r4, 8
	bl __misaligned_load
	mov r6, r0
	ldaw r0, r4[3]
	bl __misaligned_load
	byterev r0, r0
	byterev r1, r6
	shl r2, r1, 16
	shr r0, r0, 16
	or r0, r0, r2
	ashr r2, r1, 16
	ldc r1, 0
	lsub r0, r1, r10, r0, r1
	lsub r0, r2, r9, r2, r0
	ldw r3, r8[0]
	ldw r0, r8[1]
	stw r0, sp[1]
	mov r0, r5
	bl _ZN4padl3ptp18AveragingEstimator8on_delayExx
.LBB13_13:
	ldc r0, 0
	ld8u r1, r7[r0]
	eq r1, r1, 1
	bf r1, .LBB13_15
	st8 r0, r7[r0]
.LBB13_15:
	ldw r10, sp[8]
	ldw r9, sp[9]
	ldw r8, sp[10]
	ldw r7, sp[11]
	ldw r6, sp[12]
	ldw r5, sp[13]
	ldw r4, sp[14]
	retsp 16
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.function
.Lfunc_end13:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE, .Lfunc_end13-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx:
	ENTSP_lu6 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	mov r5, r3
	mov r6, r2
	mov r7, r1
	mov r4, r0
	ldc r0, 188
	add r0, r7, r0
	mov r1, r6
	mov r2, r5
	bl _ZN4padl3ptp14CandidateTable6expireEx
	ldc r0, 128
	ld8u r0, r7[r0]
	eq r1, r0, 2
	bt r1, .LBB14_6
	eq r1, r0, 1
	bt r1, .LBB14_5
	bt r0, .LBB14_4
	mov r0, r7
	mov r1, r6
	mov r2, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx
.LBB14_4:
	ldc r0, 0
	st8 r0, r4[r0]
	ldc r1, 72
	st8 r0, r4[r1]
	bu .LBB14_7
.LBB14_5:
	mov r0, r4
	mov r1, r7
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx
	bu .LBB14_7
.LBB14_6:
	mov r0, r4
	mov r1, r7
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx
.LBB14_7:
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	retsp 6
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.function
.Lfunc_end14:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx, .Lfunc_end14-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI15_0:
	.long	4115098112
.LCPI15_1:
	.long	3000000000
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r4, r2
	mov r5, r1
	mov r6, r0
	ldc r0, 188
	add r0, r6, r0
	bl _ZNK4padl3ptp14CandidateTable14longest_windowEv
	ldc r2, 9
	ld8u r2, r6[r2]
	bt r2, .LBB15_13
	ldw r2, cp[.LCPI15_0]
	mkmsk r3, 2
	eq r11, r1, 3
	bt r11, .LBB15_2
	lss r11, r1, r3
	bf r11, .LBB15_5
	bu .LBB15_6
.LBB15_2:
	lsu r11, r0, r2
	bt r11, .LBB15_6
.LBB15_5:
	mov r1, r3
.LBB15_6:
	bt r11, .LBB15_8
	mov r0, r2
.LBB15_8:
	ldc r2, 0
	ldw r3, cp[.LCPI15_1]
	ladd r3, r0, r0, r3, r2
	add r1, r1, r3
	ldc r3, 132
	add r3, r6, r3
	ldw r11, r3[1]
	ldw r3, r3[0]
	lsub r3, r2, r5, r3, r2
	lsub r11, r3, r4, r11, r3
	eq r11, r3, r1
	bt r11, .LBB15_9
	lss r0, r3, r1
	bf r0, .LBB15_12
	bu .LBB15_13
.LBB15_9:
	lsu r0, r2, r0
	bt r0, .LBB15_13
.LBB15_12:
	mkmsk r1, 1
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx
.LBB15_13:
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.function
.Lfunc_end15:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx, .Lfunc_end15-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI16_0:
	.long	1000000000
.LCPI16_1:
	.long	125000000
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx:
	ENTSP_lu6 26
	stw r4, sp[24]
	stw r5, sp[23]
	stw r6, sp[22]
	stw r7, sp[21]
	stw r8, sp[20]
	stw r9, sp[19]
	mov r4, r0
	ldc r0, 480
	ld8u r11, r1[r0]
	zext r11, 1
	bf r11, .LBB16_2
	add r0, r1, r0
	ldc r2, 472
	add r2, r1, r2
	ldw r3, r2[1]
	ldw r2, r2[0]
	ldc r11, 0
	st8 r11, r0[r11]
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx
	bu .LBB16_14
.LBB16_2:
	ldc r0, 712
	add r0, r1, r0
	ldw r5, r0[0]
	ldw r11, r0[1]
	eq r6, r3, r11
	bt r6, .LBB16_3
	lss r6, r3, r11
	bt r6, .LBB16_15
.LBB16_6:
	ldc r6, 0
	lsub r7, r8, r2, r5, r6
	lsub r7, r9, r3, r11, r7
	ldw r7, cp[.LCPI16_0]
	bt r9, .LBB16_7
	lsu r8, r8, r7
	bf r8, .LBB16_10
	bu .LBB16_11
.LBB16_3:
	lsu r6, r2, r5
	bf r6, .LBB16_6
.LBB16_15:
	ldc r0, 720
	add r0, r1, r0
	ldw r5, r0[0]
	ldw r11, r0[1]
	eq r6, r3, r11
	bt r6, .LBB16_16
	lss r6, r3, r11
	bt r6, .LBB16_27
.LBB16_19:
	ldc r6, 0
	lsub r7, r8, r2, r5, r6
	lsub r7, r9, r3, r11, r7
	ldw r7, cp[.LCPI16_1]
	bt r9, .LBB16_20
	lsu r8, r8, r7
	bf r8, .LBB16_23
	bu .LBB16_24
.LBB16_7:
	lss r8, r9, r6
	bt r8, .LBB16_11
.LBB16_10:
	mov r11, r3
.LBB16_11:
	bt r8, .LBB16_13
	mov r5, r2
.LBB16_13:
	ladd r3, r2, r5, r7, r6
	add r3, r11, r3
	stw r2, r0[0]
	stw r3, r0[1]
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv
	bu .LBB16_14
.LBB16_16:
	lsu r6, r2, r5
	bf r6, .LBB16_19
.LBB16_27:
	ldc r0, 708
	add r2, r1, r0
	ldw r0, r2[0]
	bf r0, .LBB16_29
	sub r3, r0, 1
	stw r3, r2[0]
	ldc r2, 456
	ldc r3, 28
	lmul r0, r2, r0, r3, r1, r2
	ldaw r5, sp[1]
	mov r0, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE
	ldc r2, 72
	mov r0, r4
	mov r1, r5
	bl __memcpy_4
	mkmsk r0, 1
	bu .LBB16_30
.LBB16_20:
	lss r8, r9, r6
	bt r8, .LBB16_24
.LBB16_23:
	mov r11, r3
.LBB16_24:
	bt r8, .LBB16_26
	mov r5, r2
.LBB16_26:
	ladd r3, r2, r5, r7, r6
	add r3, r11, r3
	stw r2, r0[0]
	stw r3, r0[1]
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv
.LBB16_14:
	ldc r0, 72
	mkmsk r1, 1
	st8 r1, r4[r0]
.LBB16_31:
	ldw r9, sp[19]
	ldw r8, sp[20]
	ldw r7, sp[21]
	ldw r6, sp[22]
	ldw r5, sp[23]
	ldw r4, sp[24]
	retsp 26
.LBB16_29:
	ldc r0, 0
	st8 r0, r4[r0]
.LBB16_30:
	ldc r1, 72
	st8 r0, r4[r1]
	bu .LBB16_31
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.function
.Lfunc_end16:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx, .Lfunc_end16-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI17_0:
	.long	1410065409
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r6, r3
	mov r7, r2
	mov r5, r1
	mov r4, r0
	ldc r0, 144
	add r0, r5, r0
	mkmsk r3, 2
	mov r1, r7
	mov r2, r6
	bl _ZNK4padl3ptp9Candidate9is_recentExi
	bf r0, .LBB17_1
	ldc r0, 440
	add r0, r5, r0
	ldw r1, r0[1]
	ldw r0, r0[0]
	ldc r8, 0
	lsub r2, r0, r7, r0, r8
	lsub r2, r1, r6, r1, r2
	eq r2, r1, 2
	bt r2, .LBB17_3
	ldc r0, 2
	lss r0, r1, r0
	bf r0, .LBB17_6
	bu .LBB17_7
.LBB17_1:
	mov r0, r5
	mov r1, r7
	mov r2, r6
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx
	ldc r8, 0
	bu .LBB17_11
.LBB17_3:
	ldw r1, cp[.LCPI17_0]
	lsu r0, r0, r1
	bt r0, .LBB17_7
.LBB17_6:
	mov r0, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv
.LBB17_7:
	ldc r0, 728
	add r9, r5, r0
	ldw r0, r9[1]
	eq r1, r6, r0
	bt r1, .LBB17_8
	lss r0, r6, r0
	bu .LBB17_10
.LBB17_8:
	ldw r0, r9[0]
	lsu r0, r7, r0
.LBB17_10:
	eq r0, r0, 0
	bt r0, .LBB17_12
.LBB17_11:
	st8 r8, r4[r8]
	bu .LBB17_13
.LBB17_12:
	mov r0, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv
	ladd r2, r0, r0, r7, r8
	ladd r2, r1, r1, r6, r2
	stw r0, r9[0]
	stw r1, r9[1]
	mov r0, r4
	mov r1, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv
	mkmsk r8, 1
.LBB17_13:
	ldc r0, 72
	st8 r8, r4[r0]
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.function
.Lfunc_end17:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx, .Lfunc_end17-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[1]
	stw r5, sp[0]
	ldc r3, 449
	ld8u r11, r0[r3]
	ldc r4, 448
	ld8u r4, r0[r4]
	eq r5, r11, 1
	bf r5, .LBB18_3
	bt r4, .LBB18_3
	ldc r4, 480
	ldc r5, 472
	bu .LBB18_6
.LBB18_3:
	bf r11, .LBB18_7
	eq r4, r4, 1
	bf r4, .LBB18_7
	ldc r4, 460
	ldc r5, 452
.LBB18_6:
	add r5, r0, r5
	stw r2, r5[1]
	stw r1, r5[0]
	mkmsk r1, 1
	st8 r1, r0[r4]
.LBB18_7:
	bf r11, .LBB18_9
	add r0, r0, r3
	ldc r1, 0
	st8 r1, r0[r1]
.LBB18_9:
	ldw r5, sp[0]
	ldw r4, sp[1]
	ldaw sp, sp[2]
	retsp 0
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.function
.Lfunc_end18:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx, .Lfunc_end18-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI19_0:
	.long	705032703
	.text
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r4, r0
	ldc r0, 128
	ld8u r0, r1[r0]
	eq r0, r0, 1
	bf r0, .LBB19_5
	ldc r0, 132
	add r0, r1, r0
	ldw r11, r0[1]
	ldw r0, r0[0]
	ldc r5, 0
	lsub r2, r0, r2, r0, r5
	lsub r3, r2, r3, r11, r2
	eq r3, r2, 1
	bt r3, .LBB19_2
	mkmsk r0, 1
	lss r0, r0, r2
	bf r0, .LBB19_5
	bu .LBB19_7
.LBB19_2:
	ldw r2, cp[.LCPI19_0]
	lsu r0, r2, r0
	bt r0, .LBB19_7
.LBB19_5:
	ldc r0, 140
	ld8u r0, r1[r0]
	bt r0, .LBB19_7
	ldc r0, 68
	ld8u r0, r1[r0]
	eq r0, r0, 1
	bf r0, .LBB19_8
.LBB19_7:
	mkmsk r5, 1
	ldaw r1, r1[8]
	ldc r2, 20
	mov r0, r4
	bl __memcpy_4
.LBB19_9:
	ldc r0, 20
	st8 r5, r4[r0]
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
.LBB19_8:
	ldc r5, 0
	st8 r5, r4[r5]
	bu .LBB19_9
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.function
.Lfunc_end19:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx, .Lfunc_end19-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI20_0:
	.long	705032703
	.text
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx:
	ENTSP_lu6 0
	ldc r3, 128
	ld8u r3, r0[r3]
	eq r3, r3, 1
	bf r3, .LBB20_1
	ldc r3, 132
	add r0, r0, r3
	ldw r3, r0[1]
	ldw r0, r0[0]
	ldc r11, 0
	lsub r1, r0, r1, r0, r11
	lsub r2, r1, r2, r3, r1
	eq r2, r1, 1
	bt r2, .LBB20_3
	mkmsk r0, 1
	lss r0, r0, r1
	retsp 0
.LBB20_1:
	ldc r0, 0
	retsp 0
.LBB20_3:
	ldw r1, cp[.LCPI20_0]
	lsu r0, r1, r0
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.function
.Lfunc_end20:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx, .Lfunc_end20-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv:
	ENTSP_lu6 0
	ldc r1, 128
	ld8u r0, r0[r1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.function
.Lfunc_end21:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv, .Lfunc_end21-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv:
	ENTSP_lu6 0
	ldc r1, 8
	ld8u r0, r0[r1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.function
.Lfunc_end22:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv, .Lfunc_end22-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv:
	ENTSP_lu6 0
	ldc r1, 151
	add r0, r0, r1
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.function
.Lfunc_end23:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv, .Lfunc_end23-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv:
	ENTSP_lu6 0
	ldc r1, 144
	add r0, r0, r1
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.function
.Lfunc_end24:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv, .Lfunc_end24-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv:
	ENTSP_lu6 0
	ldc r1, 100
	add r1, r0, r1
	ldw r0, r1[0]
	ldw r1, r1[1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.function
.Lfunc_end25:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv, .Lfunc_end25-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv:
	ENTSP_lu6 0
	ldc r1, 56
	add r1, r0, r1
	ldw r0, r1[0]
	ldw r1, r1[1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.function
.Lfunc_end26:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv, .Lfunc_end26-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv:
	ENTSP_lu6 0
	ldc r1, 440
	add r1, r0, r1
	ldw r0, r1[0]
	ldw r1, r1[1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.function
.Lfunc_end27:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv, .Lfunc_end27-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx:
	ENTSP_lu6 14
	stw r4, sp[12]
	stw r5, sp[11]
	stw r6, sp[10]
	stw r7, sp[9]
	stw r8, sp[8]
	stw r9, sp[7]
	stw r10, sp[6]
	stw r3, sp[2]
	stw r2, sp[1]
	mov r5, r1
	mov r4, r0
	ldc r6, 0
	ld8u r10, r5[r6]
	zext r10, 4
	ldc r0, 6
	ld8u r7, r5[r0]
	mkmsk r0, 3
	ld8u r8, r5[r0]
	ldc r0, 34
	add r1, r5, r0
	ldaw r9, sp[3]
	mov r0, r9
	bl _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE
	ldc r3, 28
	bt r10, .LBB28_2
	ld8u r0, r4[r3]
	bt r0, .LBB28_9
.LBB28_2:
	eq r0, r10, 0
	eq r0, r0, 0
	shl r1, r8, 8
	or r1, r1, r7
	ldc r2, 2
	and r1, r1, r2
	eq r1, r1, 0
	or r0, r0, r1
	bf r0, .LBB28_10
	ldc r0, 29
	ld8u r1, r4[r0]
	bt r1, .LBB28_9
	ldc r1, 8
	ld8u r1, r9[r1]
	eq r1, r1, 1
	bf r1, .LBB28_9
	bt r10, .LBB28_7
	ldw r1, sp[1]
	stw r1, r4[1]
	ldw r1, sp[2]
	stw r1, r4[2]
	mkmsk r1, 1
	st8 r1, r4[r3]
.LBB28_7:
	ldw r1, sp[3]
	ldw r2, sp[4]
	stw r2, r4[4]
	stw r1, r4[3]
	mkmsk r7, 1
	st8 r7, r4[r0]
	bu .LBB28_8
.LBB28_10:
	ldw r0, sp[1]
	stw r0, r4[1]
	ldw r0, sp[2]
	stw r0, r4[2]
	mkmsk r0, 1
	st8 r0, r4[r3]
	ldc r0, 29
	ld8u r7, r4[r0]
.LBB28_8:
	mov r8, r3
	add r0, r5, 8
	bl __misaligned_load
	mov r6, r0
	ldaw r0, r5[3]
	bl __misaligned_load
	byterev r0, r0
	byterev r1, r6
	shl r2, r1, 16
	shr r0, r0, 16
	or r0, r0, r2
	ashr r1, r1, 16
	ldw r2, r4[6]
	ldw r3, r4[5]
	ldc r11, 0
	ladd r3, r0, r0, r3, r11
	ladd r2, r1, r1, r2, r3
	stw r0, r4[5]
	stw r1, r4[6]
	ld8u r0, r4[r8]
	and r6, r0, r7
.LBB28_9:
	zext r6, 1
	mov r0, r6
	ldw r10, sp[6]
	ldw r9, sp[7]
	ldw r8, sp[8]
	ldw r7, sp[9]
	ldw r6, sp[10]
	ldw r5, sp[11]
	ldw r4, sp[12]
	retsp 14
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.function
.Lfunc_end28:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx, .Lfunc_end28-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI29_0:
	.long	1664525
.LCPI29_1:
	.long	1013904223
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv:
	ENTSP_lu6 0
	ldc r1, 744
	add r1, r0, r1
	ldw r2, r1[0]
	ldw r3, cp[.LCPI29_0]
	mul r2, r2, r3
	ldw r3, cp[.LCPI29_1]
	add r2, r2, r3
	stw r2, r1[0]
	ldc r1, 464
	add r0, r0, r1
	ldw r1, r0[1]
	ldw r0, r0[0]
	shr r2, r2, 16
	ldc r3, 0
	lmul r0, r3, r0, r2, r3, r3
	mul r1, r1, r2
	add r0, r0, r1
	shl r1, r0, 1
	mkmsk r0, 5
	shr r0, r3, r0
	or r0, r1, r0
	shl r0, r0, 16
	mkmsk r2, 4
	shr r2, r3, r2
	zext r2, 16
	or r0, r2, r0
	ashr r1, r1, 16
	retsp 0
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.function
.Lfunc_end29:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv, .Lfunc_end29-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r4, r0
	ldc r0, 9
	ld8u r2, r1[r0]
	mkmsk r0, 32
	mov r3, r0
	bt r2, .LBB30_2
	ldc r3, 10
	ld8u r3, r1[r3]
.LBB30_2:
	ldc r8, 0
	st8 r3, r4[r8]
	bt r2, .LBB30_4
	ldc r0, 11
	ld8u r0, r1[r0]
.LBB30_4:
	mkmsk r9, 1
	st8 r0, r4[r9]
	ldc r0, 12
	ld8u r0, r1[r0]
	ldc r2, 2
	st8 r0, r4[r2]
	add r0, r4, 4
	ldc r2, 14
	add r2, r1, r2
	ld16s r2, r2[r8]
	st16 r2, r0[r8]
	ldc r0, 16
	ld8u r0, r1[r0]
	ldc r2, 6
	st8 r0, r4[r2]
	add r6, r4, 7
	ldw r5, r1[0]
	ldw r7, r1[1]
	add r0, r4, 11
	mov r1, r7
	bl __misaligned_store
	mov r0, r6
	mov r1, r5
	bl __misaligned_store
	ldaw r0, r4[4]
	st16 r8, r0[r8]
	ldc r0, 18
	add r0, r4, r0
	ldc r1, 22
	add r1, r4, r1
	st16 r7, r1[r8]
	st16 r5, r0[r8]
	add r0, r0, 6
	shr r1, r7, 16
	st16 r1, r0[r8]
	ldaw r0, r4[5]
	shr r1, r5, 16
	st16 r1, r0[r8]
	ldc r0, 26
	add r0, r4, r0
	st16 r9, r0[r8]
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.function
.Lfunc_end30:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv, .Lfunc_end30-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r4, r0
	ldw r5, r1[0]
	ldw r1, r1[1]
	add r0, r4, 4
	bl __misaligned_store
	mov r0, r4
	mov r1, r5
	bl __misaligned_store
	ldc r0, 9
	mkmsk r1, 1
	st8 r1, r4[r0]
	ldc r0, 8
	ldc r1, 0
	st8 r1, r4[r0]
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.function
.Lfunc_end31:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv, .Lfunc_end31-_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI32_0:
	.long	705032703
.LCPI32_1:
	.long	1000000000
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r5, r3
	mov r4, r2
	mov r6, r0
	ldc r2, 140
	add r0, r6, r2
	ld8u r11, r6[r2]
	ldc r7, 0
	ldc r2, 128
	ldc r3, 132
	bf r11, .LBB32_2
	mkmsk r11, 1
	bu .LBB32_6
.LBB32_2:
	ld8u r11, r6[r2]
	eq r8, r11, 1
	mov r11, r7
	bf r8, .LBB32_6
	add r11, r6, r3
	ldw r8, r11[1]
	ldw r11, r11[0]
	ldc r9, 0
	lsub r9, r11, r4, r11, r9
	lsub r9, r8, r5, r8, r9
	eq r9, r8, 1
	bt r9, .LBB32_4
	mkmsk r11, 1
	lss r11, r11, r8
	bu .LBB32_6
.LBB32_4:
	ldw r8, cp[.LCPI32_0]
	lsu r11, r8, r11
.LBB32_6:
	st8 r11, r0[r7]
	st8 r1, r6[r2]
	add r0, r6, r3
	stw r5, r0[1]
	stw r4, r0[0]
	ldaw r0, r6[8]
	bl _ZN4padl3ptp18AveragingEstimator13change_masterEv
	ldc r0, 408
	add r0, r6, r0
	ldc r1, 438
	add r8, r6, r1
	ldc r2, 30
	mov r1, r7
	bl memset
	st16 r7, r8[r7]
	ldc r0, 440
	add r0, r6, r0
	stw r5, r0[1]
	stw r4, r0[0]
	ldc r0, 449
	ld8u r1, r6[r0]
	eq r1, r1, 1
	bf r1, .LBB32_8
	add r0, r6, r0
	ldc r1, 0
	st8 r1, r0[r1]
.LBB32_8:
	ldc r0, 460
	ld8u r1, r6[r0]
	eq r1, r1, 1
	bf r1, .LBB32_10
	add r0, r6, r0
	ldc r1, 0
	st8 r1, r0[r1]
.LBB32_10:
	ldc r0, 464
	add r1, r6, r0
	ldc r0, 0
	stw r0, r1[1]
	ldw r2, cp[.LCPI32_1]
	stw r2, r1[0]
	ldc r1, 480
	ld8u r2, r6[r1]
	eq r2, r2, 1
	bf r2, .LBB32_12
	add r1, r6, r1
	st8 r0, r1[r0]
.LBB32_12:
	ldc r1, 708
	add r1, r6, r1
	stw r0, r1[0]
	ldc r0, 712
	add r0, r6, r0
	stw r5, r0[1]
	stw r4, r0[0]
	ldc r0, 720
	add r0, r6, r0
	stw r5, r0[1]
	stw r4, r0[0]
	ldc r0, 728
	add r0, r6, r0
	stw r5, r0[1]
	stw r4, r0[0]
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.function
.Lfunc_end32:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx, .Lfunc_end32-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	mov r4, r3
	mov r5, r2
	mov r6, r0
	ldc r0, 144
	add r0, r6, r0
	ldc r2, 41
	bl memcpy
	ldc r0, 188
	add r0, r6, r0
	ldc r1, 162
	add r1, r6, r1
	add r2, r1, 6
	ldc r3, 0
	ld16s r2, r2[r3]
	shl r2, r2, 16
	add r11, r1, 4
	ld16s r11, r11[r3]
	zext r11, 16
	or r2, r11, r2
	add r11, r1, 2
	ld16s r11, r11[r3]
	shl r11, r11, 16
	ld16s r1, r1[r3]
	zext r1, 16
	or r1, r1, r11
	stw r1, sp[1]
	stw r2, sp[2]
	ldaw r1, sp[3]
	ldc r2, 170
	add r2, r6, r2
	ld16s r2, r2[r3]
	byterev r2, r2
	shr r2, r2, 16
	st16 r2, r1[r3]
	ldaw r1, sp[1]
	bl _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE
	ldc r1, 2
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.function
.Lfunc_end33:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx, .Lfunc_end33-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx:
	ENTSP_lu6 24
	stw r4, sp[22]
	stw r5, sp[21]
	stw r6, sp[20]
	stw r7, sp[19]
	stw r8, sp[18]
	stw r9, sp[17]
	mov r4, r3
	mov r7, r2
	mov r6, r1
	mov r5, r0
	ldaw r0, sp[10]
	bl _ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE
	ldc r0, 9
	ld8u r0, r5[r0]
	bf r0, .LBB34_2
	ldc r1, 0
	bu .LBB34_3
.LBB34_2:
	ldaw r8, sp[2]
	mov r0, r8
	mov r1, r5
	bl _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv
	ldaw r9, sp[9]
	ldaw r1, sp[10]
	mov r0, r9
	mov r2, r8
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ldc r0, 0
	ld8u r1, r9[r0]
	sext r1, 8
	lss r1, r0, r1
.LBB34_3:
	ldc r0, 188
	add r0, r5, r0
	bt r1, .LBB34_5
	bf r7, .LBB34_5
	ldw r7, sp[25]
	mov r1, r6
	mov r2, r4
	mov r3, r7
	bl _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx
	mov r6, r0
	bf r6, .LBB34_10
	ldc r0, 128
	ld8u r0, r5[r0]
	eq r0, r0, 2
	bf r0, .LBB34_9
	ldc r0, 144
	add r2, r5, r0
	ldaw r8, sp[1]
	ldaw r1, sp[10]
	mov r0, r8
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ldc r0, 0
	ld8u r0, r8[r0]
	sext r0, 8
	ashr r0, r0, 32
	bf r0, .LBB34_10
.LBB34_9:
	mov r0, r5
	mov r1, r6
	mov r2, r4
	mov r3, r7
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx
	bu .LBB34_10
.LBB34_5:
	ldaw r1, r6[5]
	bl _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE
.LBB34_10:
	ldw r9, sp[17]
	ldw r8, sp[18]
	ldw r7, sp[19]
	ldw r6, sp[20]
	ldw r5, sp[21]
	ldw r4, sp[22]
	retsp 24
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.function
.Lfunc_end34:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx, .Lfunc_end34-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx:
	ENTSP_lu6 22
	stw r4, sp[20]
	stw r5, sp[19]
	stw r6, sp[18]
	stw r7, sp[17]
	stw r8, sp[16]
	stw r9, sp[15]
	stw r10, sp[14]
	mov r4, r3
	mov r5, r2
	mov r6, r0
	ldaw r8, sp[3]
	mov r0, r8
	bl _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx
	ldc r0, 144
	add r7, r6, r0
	ldc r2, 41
	mov r0, r7
	mov r1, r8
	bl memcpy
	ldc r0, 188
	add r0, r6, r0
	mov r1, r5
	mov r2, r4
	bl _ZNK4padl3ptp14CandidateTable4bestEx
	mov r8, r0
	ldc r10, 0
	bf r8, .LBB35_3
	ldaw r9, sp[2]
	mov r0, r9
	mov r1, r8
	mov r2, r7
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ld8u r0, r9[r10]
	sext r0, 8
	ashr r0, r0, 32
	bt r0, .LBB35_2
.LBB35_3:
	ldc r0, 9
	ld8u r0, r6[r0]
	bt r0, .LBB35_6
	ldaw r8, sp[3]
	mov r0, r8
	mov r1, r6
	bl _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv
	ldaw r9, sp[1]
	mov r0, r9
	mov r1, r7
	mov r2, r8
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ld8u r0, r9[r10]
	sext r0, 8
	mkmsk r1, 1
	lss r0, r0, r1
	bt r0, .LBB35_6
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx
	bu .LBB35_6
.LBB35_2:
	mov r0, r6
	mov r1, r8
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx
.LBB35_6:
	ldw r10, sp[14]
	ldw r9, sp[15]
	ldw r8, sp[16]
	ldw r7, sp[17]
	ldw r6, sp[18]
	ldw r5, sp[19]
	ldw r4, sp[20]
	retsp 22
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.function
.Lfunc_end35:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx, .Lfunc_end35-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx

	.weak	_ZNK4padl3ptp10MasterRankssERKS1_
	.p2align	1
	.type	_ZNK4padl3ptp10MasterRankssERKS1_,@function
	.cc_top _ZNK4padl3ptp10MasterRankssERKS1_.function,_ZNK4padl3ptp10MasterRankssERKS1_
	.p2align 2
_ZNK4padl3ptp10MasterRankssERKS1_:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	mov r5, r2
	mov r6, r1
	mov r4, r0
	ldc r8, 0
	ld8u r0, r6[r8]
	ld8u r1, r5[r8]
	eq r2, r0, r1
	bf r2, .LBB36_1
	mkmsk r1, 1
	ld8u r0, r6[r1]
	ld8u r1, r5[r1]
	eq r2, r0, r1
	bf r2, .LBB36_1
	ldc r1, 2
	ld8u r0, r6[r1]
	ld8u r1, r5[r1]
	eq r2, r0, r1
	bf r2, .LBB36_1
	add r0, r6, 4
	ld16s r0, r0[r8]
	zext r0, 16
	add r1, r5, 4
	ld16s r1, r1[r8]
	zext r1, 16
	eq r2, r0, r1
	bf r2, .LBB36_1
	ldc r1, 6
	ld8u r0, r6[r1]
	ld8u r1, r5[r1]
	eq r2, r0, r1
	bf r2, .LBB36_1
	add r1, r6, 7
	add r2, r5, 7
	ldaw r7, sp[2]
	mov r0, r7
	bl _ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_
	ld8u r0, r7[r8]
	bt r0, .LBB36_11
	ldaw r0, r6[4]
	ld16s r0, r0[r8]
	zext r0, 16
	ldaw r1, r5[4]
	ld16s r1, r1[r8]
	zext r1, 16
	eq r2, r0, r1
	bf r2, .LBB36_1
	ldc r0, 18
	add r1, r6, r0
	add r2, r5, r0
	ldaw r7, sp[1]
	mov r0, r7
	bl _ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_
	ld8u r0, r7[r8]
	bt r0, .LBB36_11
	ldc r0, 26
	add r1, r6, r0
	ld16s r1, r1[r8]
	zext r1, 16
	add r0, r5, r0
	ld16s r0, r0[r8]
	zext r0, 16
	lsu r2, r1, r0
	lsu r0, r0, r1
	bu .LBB36_10
.LBB36_1:
	lsu r2, r0, r1
	lsu r0, r1, r0
.LBB36_10:
	sub r0, r0, r2
.LBB36_11:
	st8 r0, r4[r8]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom _ZNK4padl3ptp10MasterRankssERKS1_.function
.Lfunc_end36:
	.size	_ZNK4padl3ptp10MasterRankssERKS1_, .Lfunc_end36-_ZNK4padl3ptp10MasterRankssERKS1_

	.weak	_ZNK4padl3ptp12PortIdentityeqERKS1_
	.p2align	1
	.type	_ZNK4padl3ptp12PortIdentityeqERKS1_,@function
	.cc_top _ZNK4padl3ptp12PortIdentityeqERKS1_.function,_ZNK4padl3ptp12PortIdentityeqERKS1_
	.p2align 2
_ZNK4padl3ptp12PortIdentityeqERKS1_:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r4, r1
	mov r5, r0
	bl _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_
	ldc r1, 8
	ld8u r2, r5[r1]
	ldc r3, 9
	ld8u r11, r5[r3]
	shl r11, r11, 8
	or r2, r11, r2
	zext r2, 16
	ld8u r1, r4[r1]
	ld8u r3, r4[r3]
	shl r3, r3, 8
	or r1, r3, r1
	zext r1, 16
	eq r1, r2, r1
	and r0, r0, r1
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZNK4padl3ptp12PortIdentityeqERKS1_.function
.Lfunc_end37:
	.size	_ZNK4padl3ptp12PortIdentityeqERKS1_, .Lfunc_end37-_ZNK4padl3ptp12PortIdentityeqERKS1_

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r4, r2
	mov r5, r1
	mov r6, r0
	ldc r0, 188
	add r0, r6, r0
	bl _ZNK4padl3ptp14CandidateTable4bestEx
	mov r1, r0
	bf r1, .LBB38_2
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx
	bu .LBB38_3
.LBB38_2:
	ldc r1, 0
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx
.LBB38_3:
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.function
.Lfunc_end38:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx, .Lfunc_end38-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv:
	ENTSP_lu6 20
	stw r4, sp[19]
	stw r5, sp[18]
	stw r6, sp[17]
	stw r7, sp[16]
	mov r5, r1
	mov r4, r0
	ldc r0, 8
	ld8u r2, r5[r0]
	ldw r0, r5[0]
	ldw r1, r5[1]
	stw r1, sp[3]
	stw r0, sp[2]
	ldaw r0, sp[4]
	ldc r7, 0
	ldc r1, 256
	st16 r1, r0[r7]
	ldc r0, 740
	add r0, r5, r0
	ld16s r1, r0[r7]
	add r1, r1, 1
	st16 r1, r0[r7]
	zext r1, 16
	stw r1, sp[1]
	ldaw r6, sp[5]
	mkmsk r1, 1
	ldaw r3, sp[2]
	mov r0, r6
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 34
	add r0, r6, r0
	st16 r7, r0[r7]
	stw r7, sp[14]
	stw r7, sp[15]
	ldc r0, 33
	mkmsk r1, 7
	st8 r1, r6[r0]
	ldc r0, 460
	ld8u r1, r5[r0]
	eq r1, r1, 1
	bf r1, .LBB39_2
	add r0, r5, r0
	st8 r7, r0[r7]
.LBB39_2:
	ldc r0, 448
	add r0, r5, r0
	ldc r1, 257
	st16 r1, r0[r7]
	ldaw r1, sp[5]
	mov r0, r4
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_
	ldw r7, sp[16]
	ldw r6, sp[17]
	ldw r5, sp[18]
	ldw r4, sp[19]
	retsp 20
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.function
.Lfunc_end39:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv, .Lfunc_end39-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx:
	ENTSP_lu6 28
	stw r4, sp[27]
	stw r5, sp[26]
	stw r6, sp[25]
	stw r7, sp[24]
	stw r8, sp[23]
	stw r9, sp[22]
	stw r10, sp[21]
	mov r5, r3
	mov r7, r2
	mov r8, r1
	mov r4, r0
	ldc r1, 8
	ld8u r2, r8[r1]
	ldw r0, r8[0]
	ldw r3, r8[1]
	stw r3, sp[3]
	stw r0, sp[2]
	ldaw r0, sp[4]
	ldc r10, 0
	ldc r3, 256
	st16 r3, r0[r10]
	ldc r0, 738
	add r0, r8, r0
	ld16s r0, r0[r10]
	zext r0, 16
	stw r0, sp[1]
	ldaw r6, sp[10]
	ldaw r3, sp[2]
	mov r0, r6
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 34
	add r9, r6, r0
	st16 r10, r9[r10]
	stw r10, sp[19]
	stw r10, sp[20]
	ldc r0, 33
	ldc r1, 253
	st8 r1, r6[r0]
	ldaw r1, r8[8]
	ldaw r8, sp[2]
	ldc r2, 20
	mov r0, r8
	bl __memcpy_4
	mov r0, r8
	mov r1, r7
	mov r2, r5
	bl _ZNK4padl3ptp7TimeMap2atEx
	mov r2, r0
	mov r3, r1
	ldaw r5, sp[7]
	mov r0, r5
	mov r1, r2
	mov r2, r3
	bl _ZN4padl3ptp12to_timestampEx
	ldc r2, 10
	mov r0, r9
	mov r1, r5
	bl memcpy
	mov r0, r4
	mov r1, r6
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_
	ldw r10, sp[21]
	ldw r9, sp[22]
	ldw r8, sp[23]
	ldw r7, sp[24]
	ldw r6, sp[25]
	ldw r5, sp[26]
	ldw r4, sp[27]
	retsp 28
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.function
.Lfunc_end40:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx, .Lfunc_end40-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv:
	ENTSP_lu6 24
	stw r4, sp[22]
	stw r5, sp[21]
	stw r6, sp[20]
	stw r7, sp[19]
	stw r8, sp[18]
	mov r7, r1
	mov r4, r0
	stw r7, sp[1]
	ldaw r5, sp[2]
	ldaw r1, sp[1]
	mov r0, r5
	bl _ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv
	ldc r0, 34
	add r0, r5, r0
	ldc r6, 0
	ldc r2, 13
	mov r1, r6
	bl memset
	ldc r0, 10
	ld8u r0, r7[r0]
	ldc r1, 47
	st8 r0, r5[r1]
	ldc r0, 11
	ld8u r0, r7[r0]
	ldc r1, 48
	st8 r0, r5[r1]
	ldc r0, 12
	ld8u r0, r7[r0]
	ldc r1, 49
	st8 r0, r5[r1]
	ldc r0, 50
	add r0, r5, r0
	ldc r1, 14
	add r1, r7, r1
	ld16s r1, r1[r6]
	byterev r1, r1
	shr r1, r1, 16
	st16 r1, r0[r6]
	ldc r0, 16
	ld8u r0, r7[r0]
	ldc r1, 52
	st8 r0, r5[r1]
	ldc r0, 53
	add r0, r5, r0
	ldw r8, r7[1]
	ldw r1, r7[0]
	bl __misaligned_store
	ldc r0, 57
	add r0, r5, r0
	mov r1, r8
	bl __misaligned_store
	ldc r0, 61
	add r1, r5, r0
	mkmsk r2, 1
	st8 r6, r1[r2]
	st8 r6, r5[r0]
	mkmsk r0, 6
	ldc r1, 160
	st8 r1, r5[r0]
	mov r0, r4
	mov r1, r5
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_
	ldw r8, sp[18]
	ldw r7, sp[19]
	ldw r6, sp[20]
	ldw r5, sp[21]
	ldw r4, sp[22]
	retsp 24
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.function
.Lfunc_end41:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv, .Lfunc_end41-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv:
	ENTSP_lu6 22
	stw r4, sp[20]
	stw r5, sp[19]
	stw r6, sp[18]
	stw r7, sp[17]
	stw r8, sp[16]
	mov r5, r1
	mov r4, r0
	ldc r0, 8
	ld8u r2, r5[r0]
	ldw r0, r5[0]
	ldw r1, r5[1]
	stw r1, sp[3]
	stw r0, sp[2]
	ldaw r0, sp[4]
	ldc r6, 0
	ldc r8, 256
	st16 r8, r0[r6]
	ldc r0, 738
	add r0, r5, r0
	ld16s r1, r0[r6]
	add r1, r1, 1
	st16 r1, r0[r6]
	zext r1, 16
	stw r1, sp[1]
	ldaw r7, sp[5]
	ldaw r3, sp[2]
	mov r0, r7
	mov r1, r6
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 34
	add r0, r7, r0
	st16 r6, r0[r6]
	stw r6, sp[14]
	stw r6, sp[15]
	add r0, r7, 6
	ldc r1, 2
	st16 r1, r0[r6]
	ldc r0, 33
	ldc r1, 253
	st8 r1, r7[r0]
	ldc r0, 448
	add r0, r5, r0
	st16 r8, r0[r6]
	mov r0, r4
	mov r1, r7
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_
	ldw r8, sp[16]
	ldw r7, sp[17]
	ldw r6, sp[18]
	ldw r5, sp[19]
	ldw r4, sp[20]
	retsp 22
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.function
.Lfunc_end42:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv, .Lfunc_end42-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.function,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE:
	ENTSP_lu6 32
	stw r4, sp[31]
	stw r5, sp[30]
	stw r6, sp[29]
	stw r7, sp[28]
	stw r8, sp[27]
	stw r9, sp[26]
	stw r10, sp[25]
	mov r5, r2
	mov r8, r1
	stw r0, sp[2]
	ldc r0, 8
	ld8u r2, r8[r0]
	ldw r0, r8[0]
	ldw r1, r8[1]
	stw r1, sp[4]
	stw r0, sp[3]
	ldaw r0, sp[5]
	ldc r10, 0
	ldc r1, 256
	st16 r1, r0[r10]
	ld16s r0, r5[r10]
	zext r0, 16
	stw r0, sp[1]
	ldaw r6, sp[11]
	ldc r1, 9
	ldaw r3, sp[3]
	mov r0, r6
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 34
	add r9, r6, r0
	ldaw r7, sp[22]
	ldc r4, 20
	mov r0, r9
	mov r1, r10
	mov r2, r4
	bl memset
	ldw r0, r5[3]
	ldw r1, r5[4]
	byterev r1, r1
	byterev r0, r0
	stw r0, sp[14]
	stw r1, sp[13]
	ldaw r1, r8[8]
	ldaw r8, sp[3]
	mov r0, r8
	mov r2, r4
	bl __memcpy_4
	ldw r2, r5[6]
	ldw r1, r5[5]
	mov r0, r8
	bl _ZNK4padl3ptp7TimeMap2atEx
	mov r2, r0
	mov r3, r1
	ldaw r4, sp[8]
	mov r0, r4
	mov r1, r2
	mov r2, r3
	bl _ZN4padl3ptp12to_timestampEx
	ldc r8, 10
	mov r0, r9
	mov r1, r4
	mov r2, r8
	bl memcpy
	add r1, r5, 2
	mov r0, r7
	mov r2, r8
	bl memcpy
	ldw r0, sp[2]
	mov r1, r6
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_
	ldw r10, sp[25]
	ldw r9, sp[26]
	ldw r8, sp[27]
	ldw r7, sp[28]
	ldw r6, sp[29]
	ldw r5, sp[30]
	ldw r4, sp[31]
	retsp 32
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.function
.Lfunc_end43:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE, .Lfunc_end43-_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE

	.p2align	1
	.type	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_,@function
	.cc_top _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.function,_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_
	.p2align 2
_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_:
	ENTSP_lu6 14
	stw r4, sp[13]
	stw r5, sp[12]
	stw r6, sp[11]
	stw r7, sp[10]
	mov r4, r1
	mov r5, r0
	ldc r6, 0
	ldc r7, 64
	mov r1, r6
	mov r2, r7
	bl memset
	add r0, r5, r7
	ldc r1, 44
	stw r1, r0[0]
	ld8u r0, r4[r6]
	not r0, r0
	shr r0, r0, 3
	zext r0, 1
	ldc r1, 68
	st8 r0, r5[r1]
	stw r5, sp[1]
	stw r7, sp[2]
	ldaw r0, sp[3]
	ldaw r1, sp[1]
	bl _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE
	ldaw r0, sp[7]
	mov r1, r4
	bl _ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_
	ldw r7, sp[10]
	ldw r6, sp[11]
	ldw r5, sp[12]
	ldw r4, sp[13]
	retsp 14
	.cc_bottom _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.function
.Lfunc_end44:
	.size	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_, .Lfunc_end44-_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_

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
.Lfunc_end45:
	.size	_ZNK4padl3ptp7TimeMap2atEx, .Lfunc_end45-_ZNK4padl3ptp7TimeMap2atEx

	.p2align	1
	.type	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_,@function
	.cc_top _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.function,_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_
	.p2align 2
_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_:
	ENTSP_lu6 14
	stw r4, sp[13]
	stw r5, sp[12]
	stw r6, sp[11]
	stw r7, sp[10]
	mov r4, r1
	mov r5, r0
	ldc r6, 0
	ldc r7, 64
	mov r1, r6
	mov r2, r7
	bl memset
	add r0, r5, r7
	ldc r1, 54
	stw r1, r0[0]
	ld8u r0, r4[r6]
	not r0, r0
	shr r0, r0, 3
	zext r0, 1
	ldc r1, 68
	st8 r0, r5[r1]
	stw r5, sp[1]
	stw r7, sp[2]
	ldaw r0, sp[3]
	ldaw r1, sp[1]
	bl _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE
	ldaw r0, sp[7]
	mov r1, r4
	bl _ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_
	ldw r7, sp[10]
	ldw r6, sp[11]
	ldw r5, sp[12]
	ldw r4, sp[13]
	retsp 14
	.cc_bottom _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.function
.Lfunc_end46:
	.size	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_, .Lfunc_end46-_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_

	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv
	.p2align	1
	.type	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv,@function
	.cc_top _ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.function,_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv
	.p2align 2
_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv:
	ENTSP_lu6 18
	stw r4, sp[17]
	stw r5, sp[16]
	stw r6, sp[15]
	stw r7, sp[14]
	mov r4, r0
	ldw r7, r1[0]
	ldc r0, 8
	ld8u r2, r7[r0]
	ldw r0, r7[0]
	ldw r1, r7[1]
	stw r1, sp[3]
	stw r0, sp[2]
	ldaw r0, sp[4]
	ldc r6, 0
	ldc r1, 256
	st16 r1, r0[r6]
	ldc r0, 736
	add r0, r7, r0
	ld16s r1, r0[r6]
	add r1, r1, 1
	st16 r1, r0[r6]
	zext r1, 16
	stw r1, sp[1]
	ldaw r5, sp[5]
	ldc r1, 11
	ldaw r3, sp[2]
	mov r0, r5
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 141
	ld8u r0, r7[r0]
	bt r0, .LBB47_1
	mov r0, r6
	bu .LBB47_3
.LBB47_1:
	ldc r0, 2048
.LBB47_3:
	add r1, r5, 6
	st16 r0, r1[r6]
	ldc r0, 33
	st8 r6, r5[r0]
	ldc r2, 34
	mov r0, r4
	mov r1, r5
	bl memcpy
	ldw r7, sp[14]
	ldw r6, sp[15]
	ldw r5, sp[16]
	ldw r4, sp[17]
	retsp 18
	.cc_bottom _ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.function
.Lfunc_end47:
	.size	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv, .Lfunc_end47-_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv

	.p2align	1
	.type	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_,@function
	.cc_top _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.function,_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_
	.p2align 2
_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_:
	ENTSP_lu6 14
	stw r4, sp[13]
	stw r5, sp[12]
	stw r6, sp[11]
	stw r7, sp[10]
	mov r4, r1
	mov r5, r0
	ldc r6, 0
	ldc r7, 64
	mov r1, r6
	mov r2, r7
	bl memset
	add r0, r5, r7
	stw r7, r0[0]
	ld8u r0, r4[r6]
	not r0, r0
	shr r0, r0, 3
	zext r0, 1
	ldc r1, 68
	st8 r0, r5[r1]
	stw r5, sp[1]
	stw r7, sp[2]
	ldaw r0, sp[3]
	ldaw r1, sp[1]
	bl _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE
	ldaw r0, sp[7]
	mov r1, r4
	bl _ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_
	ldw r7, sp[10]
	ldw r6, sp[11]
	ldw r5, sp[12]
	ldw r4, sp[13]
	retsp 14
	.cc_bottom _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.function
.Lfunc_end48:
	.size	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_, .Lfunc_end48-_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI49_0:
	.long	4294966272
.LCPI49_1:
	.long	1000000000
.LCPI49_2:
	.long	4294967072
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx:
	ENTSP_lu6 12
	stw r4, sp[10]
	stw r5, sp[9]
	stw r6, sp[8]
	stw r7, sp[7]
	stw r8, sp[6]
	stw r9, sp[5]
	stw r10, sp[4]
	mov r4, r3
	mov r5, r2
	mov r7, r1
	mov r6, r0
	ldc r2, 32
	bl __memcpy_4
	ldw r0, r7[5]
	ldw r1, r7[6]
	stw r4, sp[3]
	stw r4, r6[9]
	stw r5, sp[2]
	stw r5, r6[8]
	stw r1, r6[11]
	stw r0, r6[10]
	ldc r0, 48
	add r10, r6, r0
	ldc r0, 68
	add r9, r6, r0
	ldc r0, 240
	add r0, r6, r0
	ldc r8, 0
	stw r8, r0[1]
	stw r8, r0[0]
	ldc r0, 248
	add r0, r6, r0
	st16 r8, r0[r8]
	ldc r0, 249
	add r0, r6, r0
	stw r0, sp[1]
	ldc r0, 252
	add r0, r6, r0
	st16 r8, r0[r8]
	ldc r0, 254
	st8 r8, r6[r0]
	ldc r0, 256
	add r0, r6, r0
	st16 r8, r0[r8]
	ldc r0, 258
	st8 r8, r6[r0]
	ldc r0, 259
	add r4, r6, r0
	ldc r0, 263
	add r0, r6, r0
	mov r1, r8
	bl __misaligned_store
	mov r0, r4
	mov r1, r8
	bl __misaligned_store
	ldc r0, 268
	add r4, r6, r0
	ldc r0, 296
	add r5, r6, r0
	ldc r2, 19
	mov r0, r10
	mov r1, r8
	bl memset
	ldc r2, 169
	mov r0, r9
	mov r1, r8
	bl memset
	ldc r2, 25
	mov r0, r4
	mov r1, r8
	bl memset
	mov r0, r5
	bl _ZN4padl3ptp14CandidateTableC2Ev
	ldc r0, 516
	add r0, r6, r0
	ldc r2, 1024
	mov r1, r8
	bl memset
	ldw r5, cp[.LCPI49_0]
	ldc r4, 1540
	ldc r10, 1544
	ldc r9, 26
.LBB49_1:
	add r0, r6, r5
	add r1, r0, r4
	st16 r8, r1[r8]
	add r0, r0, r10
	mov r1, r8
	mov r2, r9
	bl memset
	ldaw r5, r5[8]
	bt r5, .LBB49_1
	add r0, r6, r4
	stw r8, r0[1]
	stw r8, r0[0]
	ldc r0, 1548
	add r0, r6, r0
	st16 r8, r0[r8]
	ldc r0, 1552
	st8 r8, r6[r0]
	ldc r0, 1560
	st8 r8, r6[r0]
	ldc r0, 1564
	add r0, r6, r0
	stw r8, r0[1]
	ldw r1, cp[.LCPI49_1]
	stw r1, r0[0]
	ldc r0, 1572
	st8 r8, r6[r0]
	ldc r0, 1580
	st8 r8, r6[r0]
	ldc r0, 1584
	add r0, r6, r0
	ldc r2, 224
	mov r1, r8
	bl memset
	ldw r5, cp[.LCPI49_2]
	ldc r4, 1808
	ldc r10, 1818
	ldc r9, 18
.LBB49_3:
	add r0, r6, r5
	add r1, r0, r4
	st16 r8, r1[r8]
	add r0, r0, r10
	mov r1, r8
	mov r2, r9
	bl memset
	ldaw r5, r5[7]
	bt r5, .LBB49_3
	add r0, r6, r4
	ldc r1, 1844
	add r4, r6, r1
	ldc r2, 34
	mov r1, r8
	bl memset
	mkmsk r0, 1
	stw r0, r4[0]
	ldc r1, 28
	ld8u r1, r7[r1]
	ldw r2, sp[1]
	st8 r1, r2[r8]
	mkmsk r1, 5
.LBB49_5:
	eq r2, r8, 8
	bt r2, .LBB49_6
	ld8u r2, r7[r8]
	mul r0, r0, r1
	add r0, r0, r2
	stw r0, r4[0]
	add r8, r8, 1
	bu .LBB49_5
.LBB49_6:
	ldc r1, 0
	mov r0, r6
	ldw r2, sp[2]
	ldw r3, sp[3]
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx
	ldw r10, sp[4]
	ldw r9, sp[5]
	ldw r8, sp[6]
	ldw r7, sp[7]
	ldw r6, sp[8]
	ldw r5, sp[9]
	ldw r4, sp[10]
	retsp 12
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.function
.Lfunc_end49:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx, .Lfunc_end49-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx:
	ENTSP_lu6 18
	stw r4, sp[16]
	stw r5, sp[15]
	stw r6, sp[14]
	stw r7, sp[13]
	stw r8, sp[12]
	mov r4, r3
	mov r5, r2
	mov r6, r1
	mov r7, r0
	ldaw r8, sp[1]
	mov r0, r8
	mov r1, r7
	bl _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv
	ldc r0, 252
	add r0, r7, r0
	ldc r1, 40
	ldc r2, 0
	st8 r2, r8[r1]
	stw r2, sp[10]
	stw r2, sp[9]
	stw r2, sp[8]
	ldc r2, 41
	mov r1, r8
	bl memcpy
	mov r0, r7
	mov r1, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx
	ldw r8, sp[12]
	ldw r7, sp[13]
	ldw r6, sp[14]
	ldw r5, sp[15]
	ldw r4, sp[16]
	retsp 18
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.function
.Lfunc_end50:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx, .Lfunc_end50-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r4, r0
	ldc r0, 8
	ld8u r11, r4[r0]
	ldc r6, 9
	eq r5, r1, r11
	bf r5, .LBB51_2
	ld8u r11, r4[r6]
	eq r11, r11, r2
	bt r11, .LBB51_4
.LBB51_2:
	ldw r11, sp[5]
	st8 r1, r4[r0]
	st8 r2, r4[r6]
	mov r0, r4
	mov r1, r3
	mov r2, r11
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx
	bt r5, .LBB51_4
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv
.LBB51_4:
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.function
.Lfunc_end51:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx, .Lfunc_end51-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r4, r2
	mov r5, r1
	mov r6, r0
	ldc r0, 296
	add r0, r6, r0
	bl _ZN4padl3ptp14CandidateTable5clearEv
	ldc r1, 0
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.function
.Lfunc_end52:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx, .Lfunc_end52-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv:
	ENTSP_lu6 2
	ldc r1, 248
	ldc r2, 0
	st8 r2, r0[r1]
	ldc r1, 66
	ld8u r1, r0[r1]
	eq r1, r1, 1
	bf r1, .LBB53_2
	ldaw r0, r0[8]
	bl _ZN4padl3ptp17EarliestEstimator9lose_lockEv
.LBB53_2:
	retsp 2
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.function
.Lfunc_end53:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv, .Lfunc_end53-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx:
	ENTSP_lu6 46
	stw r4, sp[44]
	stw r5, sp[43]
	stw r6, sp[42]
	stw r7, sp[41]
	stw r8, sp[40]
	stw r9, sp[39]
	mov r5, r3
	mov r6, r2
	mov r4, r0
	ldw r8, r1[1]
	stw r8, sp[2]
	ldw r9, r1[0]
	stw r9, sp[1]
	stw r9, sp[28]
	stw r8, sp[29]
	ldaw r7, sp[30]
	ldaw r1, sp[28]
	mov r0, r7
	bl _ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE
	ldc r0, 34
	ld8u r0, r7[r0]
	eq r0, r0, 1
	bf r0, .LBB54_15
	ldc r0, 4
	ld8u r0, r7[r0]
	ldc r1, 8
	ld8u r1, r4[r1]
	eq r0, r0, r1
	bf r0, .LBB54_15
	ldaw r0, sp[35]
	mov r1, r4
	bl _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_
	bf r0, .LBB54_3
.LBB54_15:
	ldw r9, sp[39]
	ldw r8, sp[40]
	ldw r7, sp[41]
	ldw r6, sp[42]
	ldw r5, sp[43]
	ldw r4, sp[44]
	retsp 46
.LBB54_3:
	ldc r0, 0
	ld8u r0, r7[r0]
	zext r0, 4
	ldc r1, 11
	lsu r1, r1, r0
	bt r1, .LBB54_15
	bru r0
	.jmptable .LBB54_7,.LBB54_10,.LBB54_15,.LBB54_15,.LBB54_15,.LBB54_15,.LBB54_15,.LBB54_15,.LBB54_7,.LBB54_12,.LBB54_15,.LBB54_5
.LBB54_7:
	stw r9, sp[7]
	stw r8, sp[8]
	ldaw r7, sp[11]
	ldaw r1, sp[7]
	mov r0, r7
	bl _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE
	ldc r0, 44
	ld8u r0, r7[r0]
	eq r0, r0, 1
	bf r0, .LBB54_15
	ldaw r1, sp[30]
	mov r0, r4
	bl _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	bf r0, .LBB54_15
	ldaw r1, sp[11]
	mov r0, r4
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx
	bu .LBB54_15
.LBB54_10:
	stw r9, sp[5]
	stw r8, sp[6]
	ldaw r7, sp[11]
	ldaw r1, sp[5]
	mov r0, r7
	bl _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE
	ldc r0, 44
	ld8u r0, r7[r0]
	eq r0, r0, 1
	bf r0, .LBB54_15
	ldaw r1, sp[30]
	mov r0, r4
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx
	bu .LBB54_15
.LBB54_12:
	stw r9, sp[3]
	stw r8, sp[4]
	ldaw r5, sp[11]
	ldaw r1, sp[3]
	mov r0, r5
	bl _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE
	ldc r0, 54
	ld8u r0, r5[r0]
	eq r0, r0, 1
	bf r0, .LBB54_15
	ldaw r1, sp[30]
	mov r0, r4
	bl _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	bf r0, .LBB54_15
	ldaw r1, sp[11]
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE
	bu .LBB54_15
.LBB54_5:
	stw r9, sp[9]
	stw r8, sp[10]
	ldaw r7, sp[11]
	ldaw r1, sp[9]
	mov r0, r7
	bl _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE
	ldc r0, 64
	ld8u r0, r7[r0]
	eq r0, r0, 1
	bf r0, .LBB54_15
	ldaw r1, sp[11]
	mov r0, r4
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx
	bu .LBB54_15
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.function
.Lfunc_end54:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx, .Lfunc_end54-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	mov r5, r3
	mov r4, r2
	mov r6, r1
	mov r7, r0
	ldc r0, 6
	ld8u r0, r6[r0]
	zext r0, 1
	ldc r8, 0
	bt r0, .LBB55_3
	ldc r0, 53
	add r0, r6, r0
	mov r1, r7
	bl _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_
	bt r0, .LBB55_3
	ldc r0, 61
	add r1, r6, r0
	ld8u r0, r6[r0]
	mkmsk r2, 1
	ld8u r1, r1[r2]
	shl r1, r1, 8
	or r0, r1, r0
	byterev r0, r0
	shr r0, r0, 16
	mkmsk r1, 8
	lsu r8, r0, r1
.LBB55_3:
	mov r0, r7
	mov r1, r6
	bl _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	bf r0, .LBB55_4
	bf r8, .LBB55_7
	mov r0, r7
	mov r1, r6
	mov r2, r4
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx
	bu .LBB55_7
.LBB55_4:
	stw r5, sp[1]
	mov r0, r7
	mov r1, r6
	mov r2, r8
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx
.LBB55_7:
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.function
.Lfunc_end55:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx, .Lfunc_end55-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE:
	ENTSP_lu6 2
	ldc r2, 236
	ld8u r2, r0[r2]
	eq r2, r2, 2
	bf r2, .LBB56_1
	ldc r2, 252
	add r0, r0, r2
	ldaw r1, r1[5]
	bl _ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE
	retsp 2
.LBB56_1:
	ldc r0, 0
	retsp 2
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.function
.Lfunc_end56:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE, .Lfunc_end56-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	stw r9, sp[2]
	mov r7, r3
	mov r8, r2
	mov r9, r1
	mov r4, r0
	ldc r0, 30
	add r1, r9, r0
	ld8u r0, r9[r0]
	mkmsk r2, 1
	ld8u r1, r1[r2]
	shl r1, r1, 8
	or r0, r1, r0
	byterev r1, r0
	shr r0, r1, 16
	ldc r2, 11
	shr r1, r1, r2
	ldc r2, 992
	and r1, r1, r2
	add r1, r4, r1
	ldc r2, 516
	add r6, r1, r2
	ldc r5, 0
	ld16s r1, r6[r5]
	zext r1, 16
	eq r1, r1, r0
	bt r1, .LBB57_2
	st16 r0, r6[r5]
	add r0, r6, 4
	ldc r2, 26
	mov r1, r5
	bl memset
.LBB57_2:
	mov r0, r6
	mov r1, r9
	mov r2, r8
	mov r3, r7
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx
	bf r0, .LBB57_12
	ldaw r0, r4[8]
	ldw r2, r6[4]
	ldw r1, r6[3]
	ldw r3, r6[6]
	ldw r11, r6[5]
	ladd r11, r1, r11, r1, r5
	ladd r3, r2, r3, r2, r11
	ldw r3, r6[1]
	ldw r11, r6[2]
	stw r11, sp[1]
	bl _ZN4padl3ptp17EarliestEstimator7on_syncExx
	ldc r0, 1540
	add r0, r4, r0
	ldw r2, r0[0]
	ldw r1, r0[1]
	ldw r3, r6[1]
	ldw r11, r6[2]
	eq r6, r1, r11
	bt r6, .LBB57_4
	lss r6, r11, r1
	bf r6, .LBB57_7
	bu .LBB57_8
.LBB57_4:
	lsu r6, r3, r2
	bt r6, .LBB57_8
.LBB57_7:
	mov r1, r11
.LBB57_8:
	bt r6, .LBB57_10
	mov r2, r3
.LBB57_10:
	stw r2, r0[0]
	stw r1, r0[1]
	ldc r0, 65
	ld8u r0, r4[r0]
	eq r0, r0, 1
	bf r0, .LBB57_12
	ldc r0, 292
	ld8u r0, r4[r0]
	ldc r1, 249
	st8 r0, r4[r1]
	ldc r0, 248
	st8 r5, r4[r0]
.LBB57_12:
	ldw r9, sp[2]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.function
.Lfunc_end57:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx, .Lfunc_end57-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx:
	ENTSP_lu6 14
	stw r4, sp[12]
	stw r5, sp[11]
	stw r6, sp[10]
	stw r7, sp[9]
	stw r8, sp[8]
	stw r9, sp[7]
	stw r10, sp[6]
	mov r5, r3
	mov r4, r2
	mov r7, r1
	mov r6, r0
	ldc r0, 236
	ld8u r0, r6[r0]
	eq r0, r0, 1
	bf r0, .LBB58_3
	ldc r0, 1808
	add r8, r6, r0
	ldw r9, r8[0]
	eq r0, r9, 8
	bt r0, .LBB58_3
	ldc r0, 30
	add r1, r7, r0
	ld8u r0, r7[r0]
	mkmsk r2, 1
	ld8u r1, r1[r2]
	shl r1, r1, 8
	or r0, r1, r0
	byterev r0, r0
	shr r0, r0, 16
	stw r0, sp[2]
	ldaw r1, r7[5]
	ldaw r0, sp[3]
	stw r0, sp[1]
	ldc r2, 10
	bl memcpy
	add r0, r7, 8
	bl __misaligned_load
	mov r10, r0
	ldaw r0, r7[3]
	bl __misaligned_load
	byterev r7, r0
	byterev r10, r10
	add r0, r9, 1
	stw r0, r8[0]
	ldc r0, 1584
	ldc r1, 28
	lmul r0, r6, r9, r1, r6, r0
	ldc r0, 0
	ldw r1, sp[2]
	st16 r1, r6[r0]
	add r0, r6, 2
	ldw r1, sp[1]
	ldc r2, 10
	bl memcpy
	stw r10, r6[4]
	stw r7, r6[3]
	stw r5, r6[6]
	stw r4, r6[5]
.LBB58_3:
	ldw r10, sp[6]
	ldw r9, sp[7]
	ldw r8, sp[8]
	ldw r7, sp[9]
	ldw r6, sp[10]
	ldw r5, sp[11]
	ldw r4, sp[12]
	retsp 14
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.function
.Lfunc_end58:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx, .Lfunc_end58-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI59_0:
	.long	1000000000
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE:
	ENTSP_lu6 16
	stw r4, sp[14]
	stw r5, sp[13]
	stw r6, sp[12]
	stw r7, sp[11]
	stw r8, sp[10]
	stw r9, sp[9]
	stw r10, sp[8]
	mov r4, r1
	mov r5, r0
	ldc r0, 34
	add r1, r4, r0
	ldaw r6, sp[5]
	mov r0, r6
	bl _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE
	ldaw r0, r4[11]
	ldw r1, r5[0]
	ldw r2, r5[1]
	stw r2, sp[3]
	stw r1, sp[2]
	ldaw r1, sp[4]
	ldc r7, 0
	ldc r2, 256
	st16 r2, r1[r7]
	ldaw r1, sp[2]
	bl _ZNK4padl3ptp12PortIdentityeqERKS1_
	bf r0, .LBB59_15
	ldc r0, 8
	ld8u r0, r6[r0]
	eq r0, r0, 1
	bf r0, .LBB59_15
	ldc r0, 30
	add r1, r4, r0
	ld8u r0, r4[r0]
	mkmsk r2, 1
	ld8u r1, r1[r2]
	shl r1, r1, 8
	or r0, r1, r0
	byterev r0, r0
	shr r0, r0, 16
	ldc r1, 1840
	add r1, r5, r1
	ld16s r1, r1[r7]
	zext r1, 16
	eq r0, r0, r1
	bf r0, .LBB59_15
	ldc r6, 1560
	ld8u r0, r5[r6]
	eq r0, r0, 1
	bf r0, .LBB59_15
	ldc r0, 33
	ld8u r0, r4[r0]
	sext r0, 8
	ldc r1, 6
	bl _ZN4padl3ptp11interval_nsEaa
	ldw r2, cp[.LCPI59_0]
	bt r1, .LBB59_5
	lsu r3, r2, r0
	bf r3, .LBB59_8
	bu .LBB59_9
.LBB59_5:
	lss r3, r7, r1
	bt r3, .LBB59_9
.LBB59_8:
	mov r0, r2
.LBB59_9:
	bt r3, .LBB59_11
	mov r1, r7
.LBB59_11:
	add r7, r5, r6
	ldc r2, 1564
	add r2, r5, r2
	stw r1, r2[1]
	stw r0, r2[0]
	ldc r0, 64
	ld8u r0, r5[r0]
	eq r0, r0, 1
	bf r0, .LBB59_13
	ldc r0, 1552
	add r8, r5, r0
	ldaw r5, r5[8]
	ldw r9, sp[6]
	ldw r10, sp[5]
	add r0, r4, 8
	bl __misaligned_load
	mov r6, r0
	ldaw r0, r4[3]
	bl __misaligned_load
	byterev r0, r0
	byterev r1, r6
	shl r2, r1, 16
	shr r0, r0, 16
	or r0, r0, r2
	ashr r2, r1, 16
	ldc r1, 0
	lsub r0, r1, r10, r0, r1
	lsub r0, r2, r9, r2, r0
	ldw r3, r8[0]
	ldw r0, r8[1]
	stw r0, sp[1]
	mov r0, r5
	bl _ZN4padl3ptp17EarliestEstimator8on_delayExx
.LBB59_13:
	ldc r0, 0
	ld8u r1, r7[r0]
	eq r1, r1, 1
	bf r1, .LBB59_15
	st8 r0, r7[r0]
.LBB59_15:
	ldw r10, sp[8]
	ldw r9, sp[9]
	ldw r8, sp[10]
	ldw r7, sp[11]
	ldw r6, sp[12]
	ldw r5, sp[13]
	ldw r4, sp[14]
	retsp 16
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.function
.Lfunc_end59:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE, .Lfunc_end59-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx:
	ENTSP_lu6 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	mov r5, r3
	mov r6, r2
	mov r7, r1
	mov r4, r0
	ldc r0, 296
	add r0, r7, r0
	mov r1, r6
	mov r2, r5
	bl _ZN4padl3ptp14CandidateTable6expireEx
	ldc r0, 236
	ld8u r0, r7[r0]
	eq r1, r0, 2
	bt r1, .LBB60_6
	eq r1, r0, 1
	bt r1, .LBB60_5
	bt r0, .LBB60_4
	mov r0, r7
	mov r1, r6
	mov r2, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx
.LBB60_4:
	ldc r0, 0
	st8 r0, r4[r0]
	ldc r1, 72
	st8 r0, r4[r1]
	bu .LBB60_7
.LBB60_5:
	mov r0, r4
	mov r1, r7
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx
	bu .LBB60_7
.LBB60_6:
	mov r0, r4
	mov r1, r7
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx
.LBB60_7:
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	retsp 6
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.function
.Lfunc_end60:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx, .Lfunc_end60-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI61_0:
	.long	4115098112
.LCPI61_1:
	.long	3000000000
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r4, r2
	mov r5, r1
	mov r6, r0
	ldc r0, 296
	add r0, r6, r0
	bl _ZNK4padl3ptp14CandidateTable14longest_windowEv
	ldc r2, 9
	ld8u r2, r6[r2]
	bt r2, .LBB61_13
	ldw r2, cp[.LCPI61_0]
	mkmsk r3, 2
	eq r11, r1, 3
	bt r11, .LBB61_2
	lss r11, r1, r3
	bf r11, .LBB61_5
	bu .LBB61_6
.LBB61_2:
	lsu r11, r0, r2
	bt r11, .LBB61_6
.LBB61_5:
	mov r1, r3
.LBB61_6:
	bt r11, .LBB61_8
	mov r0, r2
.LBB61_8:
	ldc r2, 0
	ldw r3, cp[.LCPI61_1]
	ladd r3, r0, r0, r3, r2
	add r1, r1, r3
	ldc r3, 240
	add r3, r6, r3
	ldw r11, r3[1]
	ldw r3, r3[0]
	lsub r3, r2, r5, r3, r2
	lsub r11, r3, r4, r11, r3
	eq r11, r3, r1
	bt r11, .LBB61_9
	lss r0, r3, r1
	bf r0, .LBB61_12
	bu .LBB61_13
.LBB61_9:
	lsu r0, r2, r0
	bt r0, .LBB61_13
.LBB61_12:
	mkmsk r1, 1
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx
.LBB61_13:
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.function
.Lfunc_end61:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx, .Lfunc_end61-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI62_0:
	.long	1000000000
.LCPI62_1:
	.long	125000000
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx:
	ENTSP_lu6 26
	stw r4, sp[24]
	stw r5, sp[23]
	stw r6, sp[22]
	stw r7, sp[21]
	stw r8, sp[20]
	stw r9, sp[19]
	mov r4, r0
	ldc r0, 1580
	ld8u r11, r1[r0]
	zext r11, 1
	bf r11, .LBB62_2
	add r0, r1, r0
	ldc r2, 1572
	add r2, r1, r2
	ldw r3, r2[1]
	ldw r2, r2[0]
	ldc r11, 0
	st8 r11, r0[r11]
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx
	bu .LBB62_14
.LBB62_2:
	ldc r0, 1812
	add r0, r1, r0
	ldw r5, r0[0]
	ldw r11, r0[1]
	eq r6, r3, r11
	bt r6, .LBB62_3
	lss r6, r3, r11
	bt r6, .LBB62_15
.LBB62_6:
	ldc r6, 0
	lsub r7, r8, r2, r5, r6
	lsub r7, r9, r3, r11, r7
	ldw r7, cp[.LCPI62_0]
	bt r9, .LBB62_7
	lsu r8, r8, r7
	bf r8, .LBB62_10
	bu .LBB62_11
.LBB62_3:
	lsu r6, r2, r5
	bf r6, .LBB62_6
.LBB62_15:
	ldc r0, 1820
	add r0, r1, r0
	ldw r5, r0[0]
	ldw r11, r0[1]
	eq r6, r3, r11
	bt r6, .LBB62_16
	lss r6, r3, r11
	bt r6, .LBB62_27
.LBB62_19:
	ldc r6, 0
	lsub r7, r8, r2, r5, r6
	lsub r7, r9, r3, r11, r7
	ldw r7, cp[.LCPI62_1]
	bt r9, .LBB62_20
	lsu r8, r8, r7
	bf r8, .LBB62_23
	bu .LBB62_24
.LBB62_7:
	lss r8, r9, r6
	bt r8, .LBB62_11
.LBB62_10:
	mov r11, r3
.LBB62_11:
	bt r8, .LBB62_13
	mov r5, r2
.LBB62_13:
	ladd r3, r2, r5, r7, r6
	add r3, r11, r3
	stw r2, r0[0]
	stw r3, r0[1]
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv
	bu .LBB62_14
.LBB62_16:
	lsu r6, r2, r5
	bf r6, .LBB62_19
.LBB62_27:
	ldc r0, 1808
	add r2, r1, r0
	ldw r0, r2[0]
	bf r0, .LBB62_29
	sub r3, r0, 1
	stw r3, r2[0]
	ldc r2, 1556
	ldc r3, 28
	lmul r0, r2, r0, r3, r1, r2
	ldaw r5, sp[1]
	mov r0, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE
	ldc r2, 72
	mov r0, r4
	mov r1, r5
	bl __memcpy_4
	mkmsk r0, 1
	bu .LBB62_30
.LBB62_20:
	lss r8, r9, r6
	bt r8, .LBB62_24
.LBB62_23:
	mov r11, r3
.LBB62_24:
	bt r8, .LBB62_26
	mov r5, r2
.LBB62_26:
	ladd r3, r2, r5, r7, r6
	add r3, r11, r3
	stw r2, r0[0]
	stw r3, r0[1]
	mov r0, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv
.LBB62_14:
	ldc r0, 72
	mkmsk r1, 1
	st8 r1, r4[r0]
.LBB62_31:
	ldw r9, sp[19]
	ldw r8, sp[20]
	ldw r7, sp[21]
	ldw r6, sp[22]
	ldw r5, sp[23]
	ldw r4, sp[24]
	retsp 26
.LBB62_29:
	ldc r0, 0
	st8 r0, r4[r0]
.LBB62_30:
	ldc r1, 72
	st8 r0, r4[r1]
	bu .LBB62_31
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.function
.Lfunc_end62:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx, .Lfunc_end62-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI63_0:
	.long	1410065409
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r6, r3
	mov r7, r2
	mov r5, r1
	mov r4, r0
	ldc r0, 252
	add r0, r5, r0
	mkmsk r3, 2
	mov r1, r7
	mov r2, r6
	bl _ZNK4padl3ptp9Candidate9is_recentExi
	bf r0, .LBB63_1
	ldc r0, 1540
	add r0, r5, r0
	ldw r1, r0[1]
	ldw r0, r0[0]
	ldc r8, 0
	lsub r2, r0, r7, r0, r8
	lsub r2, r1, r6, r1, r2
	eq r2, r1, 2
	bt r2, .LBB63_3
	ldc r0, 2
	lss r0, r1, r0
	bf r0, .LBB63_6
	bu .LBB63_7
.LBB63_1:
	mov r0, r5
	mov r1, r7
	mov r2, r6
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx
	ldc r8, 0
	bu .LBB63_11
.LBB63_3:
	ldw r1, cp[.LCPI63_0]
	lsu r0, r0, r1
	bt r0, .LBB63_7
.LBB63_6:
	mov r0, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv
.LBB63_7:
	ldc r0, 1828
	add r9, r5, r0
	ldw r0, r9[1]
	eq r1, r6, r0
	bt r1, .LBB63_8
	lss r0, r6, r0
	bu .LBB63_10
.LBB63_8:
	ldw r0, r9[0]
	lsu r0, r7, r0
.LBB63_10:
	eq r0, r0, 0
	bt r0, .LBB63_12
.LBB63_11:
	st8 r8, r4[r8]
	bu .LBB63_13
.LBB63_12:
	mov r0, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv
	ladd r2, r0, r0, r7, r8
	ladd r2, r1, r1, r6, r2
	stw r0, r9[0]
	stw r1, r9[1]
	mov r0, r4
	mov r1, r5
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv
	mkmsk r8, 1
.LBB63_13:
	ldc r0, 72
	st8 r8, r4[r0]
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.function
.Lfunc_end63:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx, .Lfunc_end63-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[1]
	stw r5, sp[0]
	ldc r3, 1549
	ld8u r11, r0[r3]
	ldc r4, 1548
	ld8u r4, r0[r4]
	eq r5, r11, 1
	bf r5, .LBB64_3
	bt r4, .LBB64_3
	ldc r4, 1580
	ldc r5, 1572
	bu .LBB64_6
.LBB64_3:
	bf r11, .LBB64_7
	eq r4, r4, 1
	bf r4, .LBB64_7
	ldc r4, 1560
	ldc r5, 1552
.LBB64_6:
	add r5, r0, r5
	stw r2, r5[1]
	stw r1, r5[0]
	mkmsk r1, 1
	st8 r1, r0[r4]
.LBB64_7:
	bf r11, .LBB64_9
	add r0, r0, r3
	ldc r1, 0
	st8 r1, r0[r1]
.LBB64_9:
	ldw r5, sp[0]
	ldw r4, sp[1]
	ldaw sp, sp[2]
	retsp 0
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.function
.Lfunc_end64:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx, .Lfunc_end64-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI65_0:
	.long	705032703
	.text
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx:
	ENTSP_lu6 10
	stw r4, sp[8]
	stw r5, sp[7]
	stw r6, sp[6]
	mov r4, r0
	ldc r0, 236
	ld8u r0, r1[r0]
	eq r0, r0, 1
	bf r0, .LBB65_5
	ldc r0, 240
	add r0, r1, r0
	ldw r11, r0[1]
	ldw r0, r0[0]
	ldc r5, 0
	lsub r2, r0, r2, r0, r5
	lsub r3, r2, r3, r11, r2
	eq r3, r2, 1
	bt r3, .LBB65_2
	mkmsk r0, 1
	lss r0, r0, r2
	bf r0, .LBB65_5
	bu .LBB65_7
.LBB65_2:
	ldw r2, cp[.LCPI65_0]
	lsu r0, r2, r0
	bt r0, .LBB65_7
.LBB65_5:
	ldc r0, 248
	ld8u r0, r1[r0]
	bt r0, .LBB65_7
	ldc r0, 66
	ld8u r0, r1[r0]
	eq r0, r0, 1
	bf r0, .LBB65_8
.LBB65_7:
	mkmsk r6, 1
	ldaw r1, r1[8]
	ldaw r5, sp[1]
	mov r0, r5
	bl _ZNK4padl3ptp17EarliestEstimator3mapEv
	ldc r2, 20
	mov r0, r4
	mov r1, r5
	bl __memcpy_4
.LBB65_9:
	ldc r0, 20
	st8 r6, r4[r0]
	ldw r6, sp[6]
	ldw r5, sp[7]
	ldw r4, sp[8]
	retsp 10
.LBB65_8:
	ldc r6, 0
	st8 r6, r4[r6]
	bu .LBB65_9
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.function
.Lfunc_end65:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx, .Lfunc_end65-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI66_0:
	.long	705032703
	.text
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx:
	ENTSP_lu6 0
	ldc r3, 236
	ld8u r3, r0[r3]
	eq r3, r3, 1
	bf r3, .LBB66_1
	ldc r3, 240
	add r0, r0, r3
	ldw r3, r0[1]
	ldw r0, r0[0]
	ldc r11, 0
	lsub r1, r0, r1, r0, r11
	lsub r2, r1, r2, r3, r1
	eq r2, r1, 1
	bt r2, .LBB66_3
	mkmsk r0, 1
	lss r0, r0, r1
	retsp 0
.LBB66_1:
	ldc r0, 0
	retsp 0
.LBB66_3:
	ldw r1, cp[.LCPI66_0]
	lsu r0, r1, r0
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.function
.Lfunc_end66:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx, .Lfunc_end66-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv:
	ENTSP_lu6 0
	ldc r1, 236
	ld8u r0, r0[r1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.function
.Lfunc_end67:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv, .Lfunc_end67-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv:
	ENTSP_lu6 0
	ldc r1, 8
	ld8u r0, r0[r1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.function
.Lfunc_end68:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv, .Lfunc_end68-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv:
	ENTSP_lu6 0
	ldc r1, 259
	add r0, r0, r1
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.function
.Lfunc_end69:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv, .Lfunc_end69-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv:
	ENTSP_lu6 0
	ldc r1, 252
	add r0, r0, r1
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.function
.Lfunc_end70:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv, .Lfunc_end70-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv:
	ENTSP_lu6 0
	ldc r1, 228
	add r1, r0, r1
	ldw r0, r1[0]
	ldw r1, r1[1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.function
.Lfunc_end71:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv, .Lfunc_end71-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv:
	ENTSP_lu6 0
	ldc r1, 56
	add r1, r0, r1
	ldw r0, r1[0]
	ldw r1, r1[1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.function
.Lfunc_end72:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv, .Lfunc_end72-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv:
	ENTSP_lu6 0
	ldc r1, 1540
	add r1, r0, r1
	ldw r0, r1[0]
	ldw r1, r1[1]
	retsp 0
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.function
.Lfunc_end73:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv, .Lfunc_end73-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx:
	ENTSP_lu6 14
	stw r4, sp[12]
	stw r5, sp[11]
	stw r6, sp[10]
	stw r7, sp[9]
	stw r8, sp[8]
	stw r9, sp[7]
	stw r10, sp[6]
	stw r3, sp[2]
	stw r2, sp[1]
	mov r5, r1
	mov r4, r0
	ldc r6, 0
	ld8u r10, r5[r6]
	zext r10, 4
	ldc r0, 6
	ld8u r7, r5[r0]
	mkmsk r0, 3
	ld8u r8, r5[r0]
	ldc r0, 34
	add r1, r5, r0
	ldaw r9, sp[3]
	mov r0, r9
	bl _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE
	ldc r3, 28
	bt r10, .LBB74_2
	ld8u r0, r4[r3]
	bt r0, .LBB74_9
.LBB74_2:
	eq r0, r10, 0
	eq r0, r0, 0
	shl r1, r8, 8
	or r1, r1, r7
	ldc r2, 2
	and r1, r1, r2
	eq r1, r1, 0
	or r0, r0, r1
	bf r0, .LBB74_10
	ldc r0, 29
	ld8u r1, r4[r0]
	bt r1, .LBB74_9
	ldc r1, 8
	ld8u r1, r9[r1]
	eq r1, r1, 1
	bf r1, .LBB74_9
	bt r10, .LBB74_7
	ldw r1, sp[1]
	stw r1, r4[1]
	ldw r1, sp[2]
	stw r1, r4[2]
	mkmsk r1, 1
	st8 r1, r4[r3]
.LBB74_7:
	ldw r1, sp[3]
	ldw r2, sp[4]
	stw r2, r4[4]
	stw r1, r4[3]
	mkmsk r7, 1
	st8 r7, r4[r0]
	bu .LBB74_8
.LBB74_10:
	ldw r0, sp[1]
	stw r0, r4[1]
	ldw r0, sp[2]
	stw r0, r4[2]
	mkmsk r0, 1
	st8 r0, r4[r3]
	ldc r0, 29
	ld8u r7, r4[r0]
.LBB74_8:
	mov r8, r3
	add r0, r5, 8
	bl __misaligned_load
	mov r6, r0
	ldaw r0, r5[3]
	bl __misaligned_load
	byterev r0, r0
	byterev r1, r6
	shl r2, r1, 16
	shr r0, r0, 16
	or r0, r0, r2
	ashr r1, r1, 16
	ldw r2, r4[6]
	ldw r3, r4[5]
	ldc r11, 0
	ladd r3, r0, r0, r3, r11
	ladd r2, r1, r1, r2, r3
	stw r0, r4[5]
	stw r1, r4[6]
	ld8u r0, r4[r8]
	and r6, r0, r7
.LBB74_9:
	zext r6, 1
	mov r0, r6
	ldw r10, sp[6]
	ldw r9, sp[7]
	ldw r8, sp[8]
	ldw r7, sp[9]
	ldw r6, sp[10]
	ldw r5, sp[11]
	ldw r4, sp[12]
	retsp 14
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.function
.Lfunc_end74:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx, .Lfunc_end74-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI75_0:
	.long	1664525
.LCPI75_1:
	.long	1013904223
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv:
	ENTSP_lu6 0
	ldc r1, 1844
	add r1, r0, r1
	ldw r2, r1[0]
	ldw r3, cp[.LCPI75_0]
	mul r2, r2, r3
	ldw r3, cp[.LCPI75_1]
	add r2, r2, r3
	stw r2, r1[0]
	ldc r1, 1564
	add r0, r0, r1
	ldw r1, r0[1]
	ldw r0, r0[0]
	shr r2, r2, 16
	ldc r3, 0
	lmul r0, r3, r0, r2, r3, r3
	mul r1, r1, r2
	add r0, r0, r1
	shl r1, r0, 1
	mkmsk r0, 5
	shr r0, r3, r0
	or r0, r1, r0
	shl r0, r0, 16
	mkmsk r2, 4
	shr r2, r3, r2
	zext r2, 16
	or r0, r2, r0
	ashr r1, r1, 16
	retsp 0
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.function
.Lfunc_end75:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv, .Lfunc_end75-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r4, r0
	ldc r0, 9
	ld8u r2, r1[r0]
	mkmsk r0, 32
	mov r3, r0
	bt r2, .LBB76_2
	ldc r3, 10
	ld8u r3, r1[r3]
.LBB76_2:
	ldc r8, 0
	st8 r3, r4[r8]
	bt r2, .LBB76_4
	ldc r0, 11
	ld8u r0, r1[r0]
.LBB76_4:
	mkmsk r9, 1
	st8 r0, r4[r9]
	ldc r0, 12
	ld8u r0, r1[r0]
	ldc r2, 2
	st8 r0, r4[r2]
	add r0, r4, 4
	ldc r2, 14
	add r2, r1, r2
	ld16s r2, r2[r8]
	st16 r2, r0[r8]
	ldc r0, 16
	ld8u r0, r1[r0]
	ldc r2, 6
	st8 r0, r4[r2]
	add r6, r4, 7
	ldw r5, r1[0]
	ldw r7, r1[1]
	add r0, r4, 11
	mov r1, r7
	bl __misaligned_store
	mov r0, r6
	mov r1, r5
	bl __misaligned_store
	ldaw r0, r4[4]
	st16 r8, r0[r8]
	ldc r0, 18
	add r0, r4, r0
	ldc r1, 22
	add r1, r4, r1
	st16 r7, r1[r8]
	st16 r5, r0[r8]
	add r0, r0, 6
	shr r1, r7, 16
	st16 r1, r0[r8]
	ldaw r0, r4[5]
	shr r1, r5, 16
	st16 r1, r0[r8]
	ldc r0, 26
	add r0, r4, r0
	st16 r9, r0[r8]
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.function
.Lfunc_end76:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv, .Lfunc_end76-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv

	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv
	.p2align	1
	.type	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv,@function
	.cc_top _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.function,_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv
	.p2align 2
_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r4, r0
	ldw r5, r1[0]
	ldw r1, r1[1]
	add r0, r4, 4
	bl __misaligned_store
	mov r0, r4
	mov r1, r5
	bl __misaligned_store
	ldc r0, 9
	mkmsk r1, 1
	st8 r1, r4[r0]
	ldc r0, 8
	ldc r1, 0
	st8 r1, r4[r0]
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.function
.Lfunc_end77:
	.size	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv, .Lfunc_end77-_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI78_0:
	.long	705032703
.LCPI78_1:
	.long	1000000000
	.text
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx:
	ENTSP_lu6 266
	stw r4, sp[264]
	stw r5, sp[263]
	stw r6, sp[262]
	stw r7, sp[261]
	stw r8, sp[260]
	stw r9, sp[259]
	stw r10, sp[258]
	mov r5, r3
	mov r6, r0
	ldc r3, 248
	add r0, r6, r3
	ld8u r11, r6[r3]
	ldc r4, 0
	ldc r9, 236
	ldc r3, 240
	bf r11, .LBB78_2
	mkmsk r11, 1
	bu .LBB78_6
.LBB78_2:
	ld8u r11, r6[r9]
	eq r7, r11, 1
	mov r11, r4
	bf r7, .LBB78_6
	add r11, r6, r3
	ldw r7, r11[1]
	ldw r11, r11[0]
	ldc r8, 0
	lsub r8, r11, r2, r11, r8
	lsub r8, r7, r5, r7, r8
	eq r8, r7, 1
	bt r8, .LBB78_4
	mkmsk r11, 1
	lss r11, r11, r7
	bu .LBB78_6
.LBB78_4:
	ldw r7, cp[.LCPI78_0]
	lsu r11, r7, r11
.LBB78_6:
	st8 r11, r0[r4]
	st8 r1, r6[r9]
	add r0, r6, r3
	stw r5, r0[1]
	stw r2, sp[1]
	stw r2, r0[0]
	ldaw r0, r6[8]
	bl _ZN4padl3ptp17EarliestEstimator13change_masterEv
	ldaw r8, sp[2]
	ldc r9, 1024
	mov r0, r8
	mov r1, r4
	mov r2, r9
	bl memset
	ldc r10, 26
	mov r7, r4
.LBB78_7:
	add r0, r8, r7
	st16 r4, r0[r4]
	add r0, r0, 4
	ldaw r7, r7[8]
	mov r1, r4
	mov r2, r10
	bl memset
	eq r0, r7, r9
	bf r0, .LBB78_7
	ldc r0, 516
	add r0, r6, r0
	ldaw r1, sp[2]
	ldc r2, 1024
	bl __memcpy_4
	ldc r0, 1540
	add r0, r6, r0
	stw r5, r0[1]
	ldw r3, sp[1]
	stw r3, r0[0]
	ldc r0, 1549
	ld8u r1, r6[r0]
	eq r1, r1, 1
	bf r1, .LBB78_10
	add r0, r6, r0
	ldc r1, 0
	st8 r1, r0[r1]
.LBB78_10:
	ldc r0, 1560
	ld8u r1, r6[r0]
	eq r1, r1, 1
	bf r1, .LBB78_12
	add r0, r6, r0
	ldc r1, 0
	st8 r1, r0[r1]
.LBB78_12:
	ldc r0, 1564
	add r1, r6, r0
	ldc r0, 0
	stw r0, r1[1]
	ldw r2, cp[.LCPI78_1]
	stw r2, r1[0]
	ldc r1, 1580
	ld8u r2, r6[r1]
	eq r2, r2, 1
	bf r2, .LBB78_14
	add r1, r6, r1
	st8 r0, r1[r0]
.LBB78_14:
	ldc r1, 1808
	add r1, r6, r1
	stw r0, r1[0]
	ldc r0, 1812
	add r0, r6, r0
	stw r5, r0[1]
	stw r3, r0[0]
	ldc r0, 1820
	add r0, r6, r0
	stw r5, r0[1]
	stw r3, r0[0]
	ldc r0, 1828
	add r0, r6, r0
	stw r5, r0[1]
	stw r3, r0[0]
	ldw r10, sp[258]
	ldw r9, sp[259]
	ldw r8, sp[260]
	ldw r7, sp[261]
	ldw r6, sp[262]
	ldw r5, sp[263]
	ldw r4, sp[264]
	retsp 266
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.function
.Lfunc_end78:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx, .Lfunc_end78-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	mov r4, r3
	mov r5, r2
	mov r6, r0
	ldc r0, 252
	add r0, r6, r0
	ldc r2, 41
	bl memcpy
	ldc r0, 296
	add r0, r6, r0
	ldc r1, 270
	add r1, r6, r1
	add r2, r1, 6
	ldc r3, 0
	ld16s r2, r2[r3]
	shl r2, r2, 16
	add r11, r1, 4
	ld16s r11, r11[r3]
	zext r11, 16
	or r2, r11, r2
	add r11, r1, 2
	ld16s r11, r11[r3]
	shl r11, r11, 16
	ld16s r1, r1[r3]
	zext r1, 16
	or r1, r1, r11
	stw r1, sp[1]
	stw r2, sp[2]
	ldaw r1, sp[3]
	ldc r2, 278
	add r2, r6, r2
	ld16s r2, r2[r3]
	byterev r2, r2
	shr r2, r2, 16
	st16 r2, r1[r3]
	ldaw r1, sp[1]
	bl _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE
	ldc r1, 2
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.function
.Lfunc_end79:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx, .Lfunc_end79-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx:
	ENTSP_lu6 24
	stw r4, sp[22]
	stw r5, sp[21]
	stw r6, sp[20]
	stw r7, sp[19]
	stw r8, sp[18]
	stw r9, sp[17]
	mov r4, r3
	mov r7, r2
	mov r6, r1
	mov r5, r0
	ldaw r0, sp[10]
	bl _ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE
	ldc r0, 9
	ld8u r0, r5[r0]
	bf r0, .LBB80_2
	ldc r1, 0
	bu .LBB80_3
.LBB80_2:
	ldaw r8, sp[2]
	mov r0, r8
	mov r1, r5
	bl _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv
	ldaw r9, sp[9]
	ldaw r1, sp[10]
	mov r0, r9
	mov r2, r8
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ldc r0, 0
	ld8u r1, r9[r0]
	sext r1, 8
	lss r1, r0, r1
.LBB80_3:
	ldc r0, 296
	add r0, r5, r0
	bt r1, .LBB80_5
	bf r7, .LBB80_5
	ldw r7, sp[25]
	mov r1, r6
	mov r2, r4
	mov r3, r7
	bl _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx
	mov r6, r0
	bf r6, .LBB80_10
	ldc r0, 236
	ld8u r0, r5[r0]
	eq r0, r0, 2
	bf r0, .LBB80_9
	ldc r0, 252
	add r2, r5, r0
	ldaw r8, sp[1]
	ldaw r1, sp[10]
	mov r0, r8
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ldc r0, 0
	ld8u r0, r8[r0]
	sext r0, 8
	ashr r0, r0, 32
	bf r0, .LBB80_10
.LBB80_9:
	mov r0, r5
	mov r1, r6
	mov r2, r4
	mov r3, r7
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx
	bu .LBB80_10
.LBB80_5:
	ldaw r1, r6[5]
	bl _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE
.LBB80_10:
	ldw r9, sp[17]
	ldw r8, sp[18]
	ldw r7, sp[19]
	ldw r6, sp[20]
	ldw r5, sp[21]
	ldw r4, sp[22]
	retsp 24
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.function
.Lfunc_end80:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx, .Lfunc_end80-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx:
	ENTSP_lu6 22
	stw r4, sp[20]
	stw r5, sp[19]
	stw r6, sp[18]
	stw r7, sp[17]
	stw r8, sp[16]
	stw r9, sp[15]
	stw r10, sp[14]
	mov r4, r3
	mov r5, r2
	mov r6, r0
	ldaw r8, sp[3]
	mov r0, r8
	bl _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx
	ldc r0, 252
	add r7, r6, r0
	ldc r2, 41
	mov r0, r7
	mov r1, r8
	bl memcpy
	ldc r0, 296
	add r0, r6, r0
	mov r1, r5
	mov r2, r4
	bl _ZNK4padl3ptp14CandidateTable4bestEx
	mov r8, r0
	ldc r10, 0
	bf r8, .LBB81_3
	ldaw r9, sp[2]
	mov r0, r9
	mov r1, r8
	mov r2, r7
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ld8u r0, r9[r10]
	sext r0, 8
	ashr r0, r0, 32
	bt r0, .LBB81_2
.LBB81_3:
	ldc r0, 9
	ld8u r0, r6[r0]
	bt r0, .LBB81_6
	ldaw r8, sp[3]
	mov r0, r8
	mov r1, r6
	bl _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv
	ldaw r9, sp[1]
	mov r0, r9
	mov r1, r7
	mov r2, r8
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ld8u r0, r9[r10]
	sext r0, 8
	mkmsk r1, 1
	lss r0, r0, r1
	bt r0, .LBB81_6
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx
	bu .LBB81_6
.LBB81_2:
	mov r0, r6
	mov r1, r8
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx
.LBB81_6:
	ldw r10, sp[14]
	ldw r9, sp[15]
	ldw r8, sp[16]
	ldw r7, sp[17]
	ldw r6, sp[18]
	ldw r5, sp[19]
	ldw r4, sp[20]
	retsp 22
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.function
.Lfunc_end81:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx, .Lfunc_end81-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r4, r2
	mov r5, r1
	mov r6, r0
	ldc r0, 296
	add r0, r6, r0
	bl _ZNK4padl3ptp14CandidateTable4bestEx
	mov r1, r0
	bf r1, .LBB82_2
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx
	bu .LBB82_3
.LBB82_2:
	ldc r1, 0
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx
.LBB82_3:
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.function
.Lfunc_end82:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx, .Lfunc_end82-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv:
	ENTSP_lu6 20
	stw r4, sp[19]
	stw r5, sp[18]
	stw r6, sp[17]
	stw r7, sp[16]
	mov r5, r1
	mov r4, r0
	ldc r0, 8
	ld8u r2, r5[r0]
	ldw r0, r5[0]
	ldw r1, r5[1]
	stw r1, sp[3]
	stw r0, sp[2]
	ldaw r0, sp[4]
	ldc r7, 0
	ldc r1, 256
	st16 r1, r0[r7]
	ldc r0, 1840
	add r0, r5, r0
	ld16s r1, r0[r7]
	add r1, r1, 1
	st16 r1, r0[r7]
	zext r1, 16
	stw r1, sp[1]
	ldaw r6, sp[5]
	mkmsk r1, 1
	ldaw r3, sp[2]
	mov r0, r6
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 34
	add r0, r6, r0
	st16 r7, r0[r7]
	stw r7, sp[14]
	stw r7, sp[15]
	ldc r0, 33
	mkmsk r1, 7
	st8 r1, r6[r0]
	ldc r0, 1560
	ld8u r1, r5[r0]
	eq r1, r1, 1
	bf r1, .LBB83_2
	add r0, r5, r0
	st8 r7, r0[r7]
.LBB83_2:
	ldc r0, 92
	add r0, r5, r0
	ldw r1, r0[0]
	add r1, r1, 1
	stw r1, r0[0]
	ldc r0, 1548
	add r0, r5, r0
	ldc r1, 257
	st16 r1, r0[r7]
	ldaw r1, sp[5]
	mov r0, r4
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_
	ldw r7, sp[16]
	ldw r6, sp[17]
	ldw r5, sp[18]
	ldw r4, sp[19]
	retsp 20
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.function
.Lfunc_end83:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv, .Lfunc_end83-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx:
	ENTSP_lu6 28
	stw r4, sp[27]
	stw r5, sp[26]
	stw r6, sp[25]
	stw r7, sp[24]
	stw r8, sp[23]
	stw r9, sp[22]
	stw r10, sp[21]
	mov r5, r3
	mov r7, r2
	mov r8, r1
	mov r4, r0
	ldc r1, 8
	ld8u r2, r8[r1]
	ldw r0, r8[0]
	ldw r3, r8[1]
	stw r3, sp[3]
	stw r0, sp[2]
	ldaw r0, sp[4]
	ldc r10, 0
	ldc r3, 256
	st16 r3, r0[r10]
	ldc r0, 1838
	add r0, r8, r0
	ld16s r0, r0[r10]
	zext r0, 16
	stw r0, sp[1]
	ldaw r6, sp[10]
	ldaw r3, sp[2]
	mov r0, r6
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 34
	add r9, r6, r0
	st16 r10, r9[r10]
	stw r10, sp[19]
	stw r10, sp[20]
	ldc r0, 33
	ldc r1, 253
	st8 r1, r6[r0]
	ldaw r1, r8[8]
	ldaw r8, sp[2]
	mov r0, r8
	bl _ZNK4padl3ptp17EarliestEstimator3mapEv
	mov r0, r8
	mov r1, r7
	mov r2, r5
	bl _ZNK4padl3ptp7TimeMap2atEx
	mov r2, r0
	mov r3, r1
	ldaw r5, sp[7]
	mov r0, r5
	mov r1, r2
	mov r2, r3
	bl _ZN4padl3ptp12to_timestampEx
	ldc r2, 10
	mov r0, r9
	mov r1, r5
	bl memcpy
	mov r0, r4
	mov r1, r6
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_
	ldw r10, sp[21]
	ldw r9, sp[22]
	ldw r8, sp[23]
	ldw r7, sp[24]
	ldw r6, sp[25]
	ldw r5, sp[26]
	ldw r4, sp[27]
	retsp 28
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.function
.Lfunc_end84:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx, .Lfunc_end84-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv:
	ENTSP_lu6 24
	stw r4, sp[22]
	stw r5, sp[21]
	stw r6, sp[20]
	stw r7, sp[19]
	stw r8, sp[18]
	mov r7, r1
	mov r4, r0
	stw r7, sp[1]
	ldaw r5, sp[2]
	ldaw r1, sp[1]
	mov r0, r5
	bl _ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv
	ldc r0, 34
	add r0, r5, r0
	ldc r6, 0
	ldc r2, 13
	mov r1, r6
	bl memset
	ldc r0, 10
	ld8u r0, r7[r0]
	ldc r1, 47
	st8 r0, r5[r1]
	ldc r0, 11
	ld8u r0, r7[r0]
	ldc r1, 48
	st8 r0, r5[r1]
	ldc r0, 12
	ld8u r0, r7[r0]
	ldc r1, 49
	st8 r0, r5[r1]
	ldc r0, 50
	add r0, r5, r0
	ldc r1, 14
	add r1, r7, r1
	ld16s r1, r1[r6]
	byterev r1, r1
	shr r1, r1, 16
	st16 r1, r0[r6]
	ldc r0, 16
	ld8u r0, r7[r0]
	ldc r1, 52
	st8 r0, r5[r1]
	ldc r0, 53
	add r0, r5, r0
	ldw r8, r7[1]
	ldw r1, r7[0]
	bl __misaligned_store
	ldc r0, 57
	add r0, r5, r0
	mov r1, r8
	bl __misaligned_store
	ldc r0, 61
	add r1, r5, r0
	mkmsk r2, 1
	st8 r6, r1[r2]
	st8 r6, r5[r0]
	mkmsk r0, 6
	ldc r1, 160
	st8 r1, r5[r0]
	mov r0, r4
	mov r1, r5
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_
	ldw r8, sp[18]
	ldw r7, sp[19]
	ldw r6, sp[20]
	ldw r5, sp[21]
	ldw r4, sp[22]
	retsp 24
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.function
.Lfunc_end85:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv, .Lfunc_end85-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv:
	ENTSP_lu6 22
	stw r4, sp[20]
	stw r5, sp[19]
	stw r6, sp[18]
	stw r7, sp[17]
	stw r8, sp[16]
	mov r5, r1
	mov r4, r0
	ldc r0, 8
	ld8u r2, r5[r0]
	ldw r0, r5[0]
	ldw r1, r5[1]
	stw r1, sp[3]
	stw r0, sp[2]
	ldaw r0, sp[4]
	ldc r6, 0
	ldc r8, 256
	st16 r8, r0[r6]
	ldc r0, 1838
	add r0, r5, r0
	ld16s r1, r0[r6]
	add r1, r1, 1
	st16 r1, r0[r6]
	zext r1, 16
	stw r1, sp[1]
	ldaw r7, sp[5]
	ldaw r3, sp[2]
	mov r0, r7
	mov r1, r6
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 34
	add r0, r7, r0
	st16 r6, r0[r6]
	stw r6, sp[14]
	stw r6, sp[15]
	add r0, r7, 6
	ldc r1, 2
	st16 r1, r0[r6]
	ldc r0, 33
	ldc r1, 253
	st8 r1, r7[r0]
	ldc r0, 1548
	add r0, r5, r0
	st16 r8, r0[r6]
	mov r0, r4
	mov r1, r7
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_
	ldw r8, sp[16]
	ldw r7, sp[17]
	ldw r6, sp[18]
	ldw r5, sp[19]
	ldw r4, sp[20]
	retsp 22
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.function
.Lfunc_end86:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv, .Lfunc_end86-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE
	.p2align	1
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE,@function
	.cc_top _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.function,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE
	.p2align 2
_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE:
	ENTSP_lu6 32
	stw r4, sp[30]
	stw r5, sp[29]
	stw r6, sp[28]
	stw r7, sp[27]
	stw r8, sp[26]
	stw r9, sp[25]
	stw r10, sp[24]
	mov r5, r2
	mov r8, r1
	mov r4, r0
	ldc r0, 8
	ld8u r2, r8[r0]
	ldw r0, r8[0]
	ldw r1, r8[1]
	stw r1, sp[3]
	stw r0, sp[2]
	ldaw r0, sp[4]
	ldc r10, 0
	ldc r1, 256
	st16 r1, r0[r10]
	ld16s r0, r5[r10]
	zext r0, 16
	stw r0, sp[1]
	ldaw r6, sp[10]
	ldc r1, 9
	ldaw r3, sp[2]
	mov r0, r6
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 34
	add r9, r6, r0
	ldaw r7, sp[21]
	ldc r2, 20
	mov r0, r9
	mov r1, r10
	bl memset
	ldw r0, r5[3]
	ldw r1, r5[4]
	byterev r1, r1
	byterev r0, r0
	stw r0, sp[13]
	stw r1, sp[12]
	ldaw r1, r8[8]
	ldaw r8, sp[2]
	mov r0, r8
	bl _ZNK4padl3ptp17EarliestEstimator3mapEv
	ldw r2, r5[6]
	ldw r1, r5[5]
	mov r0, r8
	bl _ZNK4padl3ptp7TimeMap2atEx
	mov r2, r0
	mov r3, r1
	ldaw r8, sp[7]
	mov r0, r8
	mov r1, r2
	mov r2, r3
	bl _ZN4padl3ptp12to_timestampEx
	ldc r10, 10
	mov r0, r9
	mov r1, r8
	mov r2, r10
	bl memcpy
	add r1, r5, 2
	mov r0, r7
	mov r2, r10
	bl memcpy
	mov r0, r4
	mov r1, r6
	bl _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_
	ldw r10, sp[24]
	ldw r9, sp[25]
	ldw r8, sp[26]
	ldw r7, sp[27]
	ldw r6, sp[28]
	ldw r5, sp[29]
	ldw r4, sp[30]
	retsp 32
	.cc_bottom _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.function
.Lfunc_end87:
	.size	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE, .Lfunc_end87-_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE

	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv
	.p2align	1
	.type	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv,@function
	.cc_top _ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.function,_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv
	.p2align 2
_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv:
	ENTSP_lu6 18
	stw r4, sp[17]
	stw r5, sp[16]
	stw r6, sp[15]
	stw r7, sp[14]
	mov r4, r0
	ldw r7, r1[0]
	ldc r0, 8
	ld8u r2, r7[r0]
	ldw r0, r7[0]
	ldw r1, r7[1]
	stw r1, sp[3]
	stw r0, sp[2]
	ldaw r0, sp[4]
	ldc r6, 0
	ldc r1, 256
	st16 r1, r0[r6]
	ldc r0, 1836
	add r0, r7, r0
	ld16s r1, r0[r6]
	add r1, r1, 1
	st16 r1, r0[r6]
	zext r1, 16
	stw r1, sp[1]
	ldaw r5, sp[5]
	ldc r1, 11
	ldaw r3, sp[2]
	mov r0, r5
	bl _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	ldc r0, 249
	ld8u r0, r7[r0]
	bt r0, .LBB88_1
	mov r0, r6
	bu .LBB88_3
.LBB88_1:
	ldc r0, 2048
.LBB88_3:
	add r1, r5, 6
	st16 r0, r1[r6]
	ldc r0, 33
	st8 r6, r5[r0]
	ldc r2, 34
	mov r0, r4
	mov r1, r5
	bl memcpy
	ldw r7, sp[14]
	ldw r6, sp[15]
	ldw r5, sp[16]
	ldw r4, sp[17]
	retsp 18
	.cc_bottom _ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.function
.Lfunc_end88:
	.size	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv, .Lfunc_end88-_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv

	.weak	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE
	.p2align	1
	.type	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE,@function
	.cc_top _ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.function,_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE
	.p2align 2
_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE:
	ENTSP_lu6 2
	bl memcmp
	eq r0, r0, 0
	retsp 2
	.cc_bottom _ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.function
.Lfunc_end89:
	.size	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE, .Lfunc_end89-_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE

	.weak	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_
	.p2align	1
	.type	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_,@function
	.cc_top _ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.function,_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_
	.p2align 2
_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_:
	ENTSP_lu6 6
	stw r4, sp[4]
	mov r3, r2
	add r2, r1, 8
	add r11, r3, 8
	ldaw r4, sp[3]
	stw r4, sp[2]
	stw r11, sp[1]
	bl _ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_
	ldw r4, sp[4]
	retsp 6
	.cc_bottom _ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.function
.Lfunc_end90:
	.size	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_, .Lfunc_end90-_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_

	.weak	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_
	.p2align	1
	.type	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_,@function
	.cc_top _ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.function,_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_
	.p2align 2
_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_:
	ENTSP_lu6 0
	extsp 6
	stw r4, sp[5]
	stw r5, sp[4]
	stw r6, sp[3]
	stw r7, sp[2]
	stw r8, sp[1]
	stw r9, sp[0]
	ldw r11, sp[7]
	sub r2, r2, r1
	sub r11, r11, r3
	lss r4, r11, r2
	mov r5, r11
	bt r4, .LBB91_2
	mov r5, r2
.LBB91_2:
	ldc r6, 0
	lss r7, r6, r5
	bt r7, .LBB91_4
	mov r5, r6
	bu .LBB91_4
.LBB91_5:
	ld8u r7, r1[r6]
	ld8u r8, r3[r6]
	eq r9, r7, r8
	bf r9, .LBB91_8
	add r1, r1, 1
	add r3, r3, 1
	sub r5, r5, 1
.LBB91_4:
	bt r5, .LBB91_5
	lss r1, r2, r11
	sub r1, r4, r1
	bu .LBB91_9
.LBB91_8:
	lsu r1, r7, r8
	lsu r2, r8, r7
	sub r1, r2, r1
.LBB91_9:
	ldc r2, 0
	st8 r1, r0[r2]
	ldw r9, sp[0]
	ldw r8, sp[1]
	ldw r7, sp[2]
	ldw r6, sp[3]
	ldw r5, sp[4]
	ldw r4, sp[5]
	ldaw sp, sp[6]
	retsp 0
	.cc_bottom _ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.function
.Lfunc_end91:
	.size	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_, .Lfunc_end91-_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI92_0:
	.long	8388608
.LCPI92_1:
	.long	4286578687
.LCPI92_2:
	.long	4286578688
.LCPI92_3:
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
	ldw r11, cp[.LCPI92_0]
	lss r4, r2, r11
	ldc r3, 0
	bt r4, .LBB92_2
	mov r1, r3
.LBB92_2:
	bt r4, .LBB92_4
	mov r2, r11
.LBB92_4:
	ldw r11, cp[.LCPI92_2]
	eq r4, r2, r11
	bt r4, .LBB92_5
	ldw r4, cp[.LCPI92_1]
	lss r4, r4, r2
	bf r4, .LBB92_8
	bu .LBB92_9
.LBB92_5:
	mkmsk r4, 1
	bt r4, .LBB92_9
.LBB92_8:
	mov r1, r3
.LBB92_9:
	bt r4, .LBB92_11
	mov r2, r11
.LBB92_11:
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
	ldw r4, cp[.LCPI92_3]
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
.Lfunc_end92:
	.size	_ZNK4padl3ptp7TimeMap6gainedEx, .Lfunc_end92-_ZNK4padl3ptp7TimeMap6gainedEx

	.weak	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE
	.p2align	1
	.type	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE,@function
	.cc_top _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.function,_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE
	.p2align 2
_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE:
	ENTSP_lu6 4
	ldw r2, r1[1]
	stw r2, sp[2]
	ldw r1, r1[0]
	stw r1, sp[1]
	stw r1, r0[0]
	ldc r3, 0
	stw r3, r0[1]
	stw r1, r0[2]
	stw r2, r0[3]
	stw r0, r0[4]
	ldaw r0, r0[5]
	bl _ZNSt3__110error_codeC2B8nn200100Ev
	retsp 4
	.cc_bottom _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.function
.Lfunc_end93:
	.size	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE, .Lfunc_end93-_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE

	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_
	.p2align	1
	.type	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_,@function
	.cc_top _ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.function,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_
	.p2align 2
_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r4, r0
	ldw r0, r4[1]
	bt r0, .LBB94_4
	ldw r0, r4[0]
	ldw r3, r0[3]
	ldw r2, r0[1]
	sub r3, r3, r2
	ldc r11, 43
	lsu r3, r11, r3
	bt r3, .LBB94_3
	add r0, r4, 4
	mkmsk r1, 1
	bl _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_
	bu .LBB94_4
.LBB94_3:
	ldw r0, r0[2]
	add r0, r0, r2
	ldc r5, 44
	mov r2, r5
	bl memcpy
	ldw r0, r4[0]
	mov r1, r5
	bl _ZN9statusbar13MutableBuffer17advance_uncheckedEj
.LBB94_4:
	mov r0, r4
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.function
.Lfunc_end94:
	.size	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_, .Lfunc_end94-_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_

	.weak	_ZNSt3__110error_codeC2B8nn200100Ev
	.p2align	1
	.type	_ZNSt3__110error_codeC2B8nn200100Ev,@function
	.cc_top _ZNSt3__110error_codeC2B8nn200100Ev.function,_ZNSt3__110error_codeC2B8nn200100Ev
	.p2align 2
_ZNSt3__110error_codeC2B8nn200100Ev:
	ENTSP_lu6 2
	stw r4, sp[1]
	mov r4, r0
	ldc r0, 0
	stw r0, r4[0]
	bl _ZNSt3__115system_categoryEv
	stw r0, r4[1]
	ldw r4, sp[1]
	retsp 2
	.cc_bottom _ZNSt3__110error_codeC2B8nn200100Ev.function
.Lfunc_end95:
	.size	_ZNSt3__110error_codeC2B8nn200100Ev, .Lfunc_end95-_ZNSt3__110error_codeC2B8nn200100Ev

	.weak	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_
	.p2align	1
	.type	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_,@function
	.cc_top _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.function,_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_
	.p2align 2
_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_:
	ENTSP_lu6 4
	stw r4, sp[3]
	mov r4, r0
	ldaw r0, sp[1]
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r0, sp[1]
	ldw r1, sp[2]
	stw r1, r4[1]
	stw r0, r4[0]
	mov r0, r4
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.function
.Lfunc_end96:
	.size	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_, .Lfunc_end96-_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_

	.weak	_ZN9statusbar13MutableBuffer17advance_uncheckedEj
	.p2align	1
	.type	_ZN9statusbar13MutableBuffer17advance_uncheckedEj,@function
	.cc_top _ZN9statusbar13MutableBuffer17advance_uncheckedEj.function,_ZN9statusbar13MutableBuffer17advance_uncheckedEj
	.p2align 2
_ZN9statusbar13MutableBuffer17advance_uncheckedEj:
	ENTSP_lu6 0
	ldw r2, r0[2]
	ldw r3, r0[1]
	add r3, r1, r3
	mkmsk r11, 32
	eq r11, r3, r11
	bf r11, .LBB97_2
	ldw r3, r0[3]
.LBB97_2:
	stw r2, r0[0]
	stw r3, r0[1]
	mov r0, r1
	retsp 0
	.cc_bottom _ZN9statusbar13MutableBuffer17advance_uncheckedEj.function
.Lfunc_end97:
	.size	_ZN9statusbar13MutableBuffer17advance_uncheckedEj, .Lfunc_end97-_ZN9statusbar13MutableBuffer17advance_uncheckedEj

	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_
	.p2align	1
	.type	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_,@function
	.cc_top _ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.function,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_
	.p2align 2
_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r4, r0
	ldw r0, r4[1]
	bt r0, .LBB98_4
	ldw r0, r4[0]
	ldw r3, r0[3]
	ldw r2, r0[1]
	sub r3, r3, r2
	ldc r11, 53
	lsu r3, r11, r3
	bt r3, .LBB98_3
	add r0, r4, 4
	mkmsk r1, 1
	bl _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_
	bu .LBB98_4
.LBB98_3:
	ldw r0, r0[2]
	add r0, r0, r2
	ldc r5, 54
	mov r2, r5
	bl memcpy
	ldw r0, r4[0]
	mov r1, r5
	bl _ZN9statusbar13MutableBuffer17advance_uncheckedEj
.LBB98_4:
	mov r0, r4
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.function
.Lfunc_end98:
	.size	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_, .Lfunc_end98-_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_

	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_
	.p2align	1
	.type	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_,@function
	.cc_top _ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.function,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_
	.p2align 2
_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r4, r0
	ldw r0, r4[1]
	bt r0, .LBB99_4
	ldw r0, r4[0]
	ldw r3, r0[3]
	ldw r2, r0[1]
	sub r3, r3, r2
	mkmsk r11, 6
	lsu r3, r11, r3
	bt r3, .LBB99_3
	add r0, r4, 4
	mkmsk r1, 1
	bl _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_
	bu .LBB99_4
.LBB99_3:
	ldw r0, r0[2]
	add r0, r0, r2
	ldc r5, 64
	mov r2, r5
	bl memcpy
	ldw r0, r4[0]
	mov r1, r5
	bl _ZN9statusbar13MutableBuffer17advance_uncheckedEj
.LBB99_4:
	mov r0, r4
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.function
.Lfunc_end99:
	.size	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_, .Lfunc_end99-_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_

	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx
	.type	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx,@function
.set _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx, _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx
	.type	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx,@function
.set _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx, _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp14CandidateTableC2Ev.nstackwords $M __memcpy_4.nstackwords $M __misaligned_store.nstackwords $M memset.nstackwords) + 12)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZN4padl3ptp14CandidateTableC2Ev.maxcores $M __memcpy_4.maxcores $M __misaligned_store.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp14CandidateTableC2Ev.maxtimers $M __memcpy_4.maxtimers $M __misaligned_store.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp14CandidateTableC2Ev.maxchanends $M __memcpy_4.maxchanends $M __misaligned_store.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp14CandidateTableC2Ev.nstackwords
	.weak	_ZN4padl3ptp14CandidateTableC2Ev.nstackwords
	.set	_ZN4padl3ptp14CandidateTableC2Ev.nstackwords,((memset.nstackwords) + 8)
	.globl	_ZN4padl3ptp14CandidateTableC2Ev.maxcores
	.weak	_ZN4padl3ptp14CandidateTableC2Ev.maxcores
	.set	_ZN4padl3ptp14CandidateTableC2Ev.maxcores,memset.maxcores $M 1
	.globl	_ZN4padl3ptp14CandidateTableC2Ev.maxtimers
	.weak	_ZN4padl3ptp14CandidateTableC2Ev.maxtimers
	.set	_ZN4padl3ptp14CandidateTableC2Ev.maxtimers,memset.maxtimers $M 0
	.globl	_ZN4padl3ptp14CandidateTableC2Ev.maxchanends
	.weak	_ZN4padl3ptp14CandidateTableC2Ev.maxchanends
	.set	_ZN4padl3ptp14CandidateTableC2Ev.maxchanends,memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.nstackwords $M memcpy.nstackwords) + 18)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.nstackwords) + 4)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9configureEhbx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp14CandidateTable5clearEv.nstackwords) + 4)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZN4padl3ptp14CandidateTable5clearEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp14CandidateTable5clearEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7restartEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp14CandidateTable5clearEv.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.nstackwords,((_ZN4padl3ptp18AveragingEstimator9lose_lockEv.nstackwords) + 2)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxcores,_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxtimers,_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxchanends,_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxchanends $M 0
	.globl	_ZN4padl3ptp14CandidateTable5clearEv.nstackwords
	.weak	_ZN4padl3ptp14CandidateTable5clearEv.nstackwords
	.set	_ZN4padl3ptp14CandidateTable5clearEv.nstackwords,((__memcpy_4.nstackwords $M memset.nstackwords) + 64)
	.globl	_ZN4padl3ptp14CandidateTable5clearEv.maxcores
	.weak	_ZN4padl3ptp14CandidateTable5clearEv.maxcores
	.set	_ZN4padl3ptp14CandidateTable5clearEv.maxcores,__memcpy_4.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp14CandidateTable5clearEv.maxtimers
	.weak	_ZN4padl3ptp14CandidateTable5clearEv.maxtimers
	.set	_ZN4padl3ptp14CandidateTable5clearEv.maxtimers,__memcpy_4.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp14CandidateTable5clearEv.maxchanends
	.weak	_ZN4padl3ptp14CandidateTable5clearEv.maxchanends
	.set	_ZN4padl3ptp14CandidateTable5clearEv.maxchanends,__memcpy_4.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.nstackwords,((_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.nstackwords $M _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.nstackwords) + 46)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxcores,_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxcores $M _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxtimers,_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxtimers $M _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxchanends,_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxchanends $M _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxchanends $M 0
	.globl	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.nstackwords
	.weak	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.nstackwords
	.set	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.nstackwords,((_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.nstackwords) + 2)
	.globl	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxcores
	.weak	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxcores
	.set	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxcores,_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxcores $M 1
	.globl	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxtimers
	.weak	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxtimers
	.set	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxtimers,_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxtimers $M 0
	.globl	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxchanends
	.weak	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxchanends
	.set	_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxchanends,_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.nstackwords) + 8)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxchanends $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords,((_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.nstackwords) + 2)
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxcores $M 1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxtimers $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.nstackwords $M _ZN4padl3ptp18AveragingEstimator7on_syncExx.nstackwords $M memset.nstackwords) + 10)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxcores $M _ZN4padl3ptp18AveragingEstimator7on_syncExx.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxtimers $M _ZN4padl3ptp18AveragingEstimator7on_syncExx.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxchanends $M _ZN4padl3ptp18AveragingEstimator7on_syncExx.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.nstackwords,((__misaligned_load.nstackwords $M memcpy.nstackwords) + 14)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxcores,__misaligned_load.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxtimers,__misaligned_load.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxchanends,__misaligned_load.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.nstackwords,((_ZN4padl3ptp11interval_nsEaa.nstackwords $M _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.nstackwords $M _ZN4padl3ptp18AveragingEstimator8on_delayExx.nstackwords $M _ZNK4padl3ptp12PortIdentityeqERKS1_.nstackwords $M __misaligned_load.nstackwords) + 16)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxcores,_ZN4padl3ptp11interval_nsEaa.maxcores $M _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxcores $M _ZN4padl3ptp18AveragingEstimator8on_delayExx.maxcores $M _ZNK4padl3ptp12PortIdentityeqERKS1_.maxcores $M __misaligned_load.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxtimers,_ZN4padl3ptp11interval_nsEaa.maxtimers $M _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxtimers $M _ZN4padl3ptp18AveragingEstimator8on_delayExx.maxtimers $M _ZNK4padl3ptp12PortIdentityeqERKS1_.maxtimers $M __misaligned_load.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxchanends,_ZN4padl3ptp11interval_nsEaa.maxchanends $M _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxchanends $M _ZN4padl3ptp18AveragingEstimator8on_delayExx.maxchanends $M _ZNK4padl3ptp12PortIdentityeqERKS1_.maxchanends $M __misaligned_load.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.nstackwords $M _ZN4padl3ptp14CandidateTable6expireEx.nstackwords) + 6)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxcores $M _ZN4padl3ptp14CandidateTable6expireEx.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxtimers $M _ZN4padl3ptp14CandidateTable6expireEx.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4pollEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxchanends $M _ZN4padl3ptp14CandidateTable6expireEx.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZNK4padl3ptp14CandidateTable14longest_windowEv.nstackwords) + 4)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZNK4padl3ptp14CandidateTable14longest_windowEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZNK4padl3ptp14CandidateTable14longest_windowEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14poll_listeningEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZNK4padl3ptp14CandidateTable14longest_windowEv.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.nstackwords $M __memcpy_4.nstackwords) + 26)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxcores $M __memcpy_4.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxtimers $M __memcpy_4.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11poll_masterEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxchanends $M __memcpy_4.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.nstackwords $M _ZNK4padl3ptp9Candidate9is_recentExi.nstackwords) + 8)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxcores $M _ZNK4padl3ptp9Candidate9is_recentExi.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxtimers $M _ZNK4padl3ptp9Candidate9is_recentExi.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13poll_followerEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9lose_timeEv.maxchanends $M _ZNK4padl3ptp9Candidate9is_recentExi.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.nstackwords,2
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxcores,1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxtimers,0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4sentEx.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.nstackwords,((__memcpy_4.nstackwords) + 4)
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxcores,__memcpy_4.maxcores $M 1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxtimers,__memcpy_4.maxtimers $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE4timeEx.maxchanends,__memcpy_4.maxchanends $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10is_settledEx.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE5stateEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6domainEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11grandmasterEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6masterEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10path_delayEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10last_errorEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9last_syncEv.maxchanends,0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.nstackwords,((_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.nstackwords $M __misaligned_load.nstackwords) + 14)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxcores,_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxcores $M __misaligned_load.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxtimers,_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxtimers $M __misaligned_load.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxchanends,_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxchanends $M __misaligned_load.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.nstackwords,0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxcores,1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxtimers,0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE18next_request_delayEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.nstackwords,((__misaligned_store.nstackwords) + 8)
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxcores,__misaligned_store.maxcores $M 1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxtimers,__misaligned_store.maxtimers $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxchanends,__misaligned_store.maxchanends $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.nstackwords,((__misaligned_store.nstackwords) + 4)
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.maxcores,__misaligned_store.maxcores $M 1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.maxtimers,__misaligned_store.maxtimers $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_portEv.maxchanends,__misaligned_store.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.nstackwords,((_ZN4padl3ptp18AveragingEstimator13change_masterEv.nstackwords $M memset.nstackwords) + 8)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxcores,_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxtimers,_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxchanends,_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.nstackwords $M memcpy.nstackwords) + 8)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxcores $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9set_stateENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.nstackwords,((_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.nstackwords $M _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.nstackwords $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.nstackwords $M _ZNK4padl3ptp10MasterRankssERKS1_.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.nstackwords) + 24)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxcores,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxcores $M _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxcores $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxcores $M _ZNK4padl3ptp10MasterRankssERKS1_.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxtimers,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxtimers $M _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxtimers $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxtimers $M _ZNK4padl3ptp10MasterRankssERKS1_.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxchanends,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxchanends $M _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxchanends $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxchanends $M _ZNK4padl3ptp10MasterRankssERKS1_.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.nstackwords $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.nstackwords $M _ZNK4padl3ptp10MasterRankssERKS1_.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.nstackwords $M _ZNK4padl3ptp14CandidateTable4bestEx.nstackwords $M memcpy.nstackwords) + 22)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxcores $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxcores $M _ZNK4padl3ptp10MasterRankssERKS1_.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxcores $M _ZNK4padl3ptp14CandidateTable4bestEx.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxtimers $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxtimers $M _ZNK4padl3ptp10MasterRankssERKS1_.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxtimers $M _ZNK4padl3ptp14CandidateTable4bestEx.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxchanends $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxchanends $M _ZNK4padl3ptp10MasterRankssERKS1_.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE8own_rankEv.maxchanends $M _ZNK4padl3ptp14CandidateTable4bestEx.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZNK4padl3ptp10MasterRankssERKS1_.nstackwords
	.weak	_ZNK4padl3ptp10MasterRankssERKS1_.nstackwords
	.set	_ZNK4padl3ptp10MasterRankssERKS1_.nstackwords,((_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.nstackwords) + 8)
	.globl	_ZNK4padl3ptp10MasterRankssERKS1_.maxcores
	.weak	_ZNK4padl3ptp10MasterRankssERKS1_.maxcores
	.set	_ZNK4padl3ptp10MasterRankssERKS1_.maxcores,_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxcores $M 1
	.globl	_ZNK4padl3ptp10MasterRankssERKS1_.maxtimers
	.weak	_ZNK4padl3ptp10MasterRankssERKS1_.maxtimers
	.set	_ZNK4padl3ptp10MasterRankssERKS1_.maxtimers,_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxtimers $M 0
	.globl	_ZNK4padl3ptp10MasterRankssERKS1_.maxchanends
	.weak	_ZNK4padl3ptp10MasterRankssERKS1_.maxchanends
	.set	_ZNK4padl3ptp10MasterRankssERKS1_.maxchanends,_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxchanends $M 0
	.globl	_ZNK4padl3ptp12PortIdentityeqERKS1_.nstackwords
	.weak	_ZNK4padl3ptp12PortIdentityeqERKS1_.nstackwords
	.set	_ZNK4padl3ptp12PortIdentityeqERKS1_.nstackwords,((_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.nstackwords) + 4)
	.globl	_ZNK4padl3ptp12PortIdentityeqERKS1_.maxcores
	.weak	_ZNK4padl3ptp12PortIdentityeqERKS1_.maxcores
	.set	_ZNK4padl3ptp12PortIdentityeqERKS1_.maxcores,_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxcores $M 1
	.globl	_ZNK4padl3ptp12PortIdentityeqERKS1_.maxtimers
	.weak	_ZNK4padl3ptp12PortIdentityeqERKS1_.maxtimers
	.set	_ZNK4padl3ptp12PortIdentityeqERKS1_.maxtimers,_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxtimers $M 0
	.globl	_ZNK4padl3ptp12PortIdentityeqERKS1_.maxchanends
	.weak	_ZNK4padl3ptp12PortIdentityeqERKS1_.maxchanends
	.set	_ZNK4padl3ptp12PortIdentityeqERKS1_.maxchanends,_ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.nstackwords $M _ZNK4padl3ptp14CandidateTable4bestEx.nstackwords) + 4)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxcores $M _ZNK4padl3ptp14CandidateTable4bestEx.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxtimers $M _ZNK4padl3ptp14CandidateTable4bestEx.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE17leave_lost_masterEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE6followERKNS0_9CandidateEx.maxchanends $M _ZNK4padl3ptp14CandidateTable4bestEx.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.nstackwords) + 20)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_delay_reqEv.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.nstackwords $M _ZN4padl3ptp12to_timestampEx.nstackwords $M _ZNK4padl3ptp7TimeMap2atEx.nstackwords $M __memcpy_4.nstackwords $M memcpy.nstackwords) + 28)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxcores $M _ZN4padl3ptp12to_timestampEx.maxcores $M _ZNK4padl3ptp7TimeMap2atEx.maxcores $M __memcpy_4.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M _ZN4padl3ptp12to_timestampEx.maxtimers $M _ZNK4padl3ptp7TimeMap2atEx.maxtimers $M __memcpy_4.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE14make_follow_upEx.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M _ZN4padl3ptp12to_timestampEx.maxchanends $M _ZNK4padl3ptp7TimeMap2atEx.maxchanends $M __memcpy_4.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.nstackwords,((_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.nstackwords $M _ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.nstackwords $M __misaligned_store.nstackwords $M memset.nstackwords) + 24)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxcores,_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxcores $M _ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxcores $M __misaligned_store.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxtimers,_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M _ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxtimers $M __misaligned_store.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEv.maxchanends,_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M _ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxchanends $M __misaligned_store.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.nstackwords) + 22)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE9make_syncEv.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.nstackwords $M _ZN4padl3ptp12to_timestampEx.nstackwords $M _ZNK4padl3ptp7TimeMap2atEx.nstackwords $M __memcpy_4.nstackwords $M memcpy.nstackwords $M memset.nstackwords) + 32)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxcores $M _ZN4padl3ptp12to_timestampEx.maxcores $M _ZNK4padl3ptp7TimeMap2atEx.maxcores $M __memcpy_4.maxcores $M memcpy.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M _ZN4padl3ptp12to_timestampEx.maxtimers $M _ZNK4padl3ptp7TimeMap2atEx.maxtimers $M __memcpy_4.maxtimers $M memcpy.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M _ZN4padl3ptp12to_timestampEx.maxchanends $M _ZNK4padl3ptp7TimeMap2atEx.maxchanends $M __memcpy_4.maxchanends $M memcpy.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.nstackwords
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.nstackwords
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.nstackwords,((_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.nstackwords $M memset.nstackwords) + 14)
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxcores
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxcores
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxcores,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxtimers
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxtimers
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxtimers,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxchanends
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxchanends
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxchanends,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxchanends $M memset.maxchanends $M 0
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
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.nstackwords
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.nstackwords
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.nstackwords,((_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.nstackwords $M memset.nstackwords) + 14)
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxcores
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxcores
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxcores,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxtimers
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxtimers
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxtimers,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxchanends
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxchanends
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxchanends,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxchanends $M memset.maxchanends $M 0
	.globl	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.nstackwords
	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.nstackwords
	.set	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M memcpy.nstackwords) + 18)
	.globl	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxcores
	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxcores
	.set	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M memcpy.maxcores $M 1
	.globl	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxtimers
	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxtimers
	.set	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxchanends
	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxchanends
	.set	_ZZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEE13make_announceEvENKUlvE_clEv.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.nstackwords
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.nstackwords
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.nstackwords,((_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.nstackwords $M memset.nstackwords) + 14)
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxcores
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxcores
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxcores,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxtimers
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxtimers
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxtimers,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxchanends
	.weak	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxchanends
	.set	_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxchanends,_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends $M _ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp14CandidateTableC2Ev.nstackwords $M __memcpy_4.nstackwords $M __misaligned_store.nstackwords $M memset.nstackwords) + 12)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZN4padl3ptp14CandidateTableC2Ev.maxcores $M __memcpy_4.maxcores $M __misaligned_store.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp14CandidateTableC2Ev.maxtimers $M __memcpy_4.maxtimers $M __misaligned_store.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp14CandidateTableC2Ev.maxchanends $M __memcpy_4.maxchanends $M __misaligned_store.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.nstackwords $M memcpy.nstackwords) + 18)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.nstackwords) + 4)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9configureEhbx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp14CandidateTable5clearEv.nstackwords) + 4)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZN4padl3ptp14CandidateTable5clearEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp14CandidateTable5clearEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7restartEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp14CandidateTable5clearEv.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.nstackwords,((_ZN4padl3ptp17EarliestEstimator9lose_lockEv.nstackwords) + 2)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxcores,_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxtimers,_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxchanends,_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.nstackwords,((_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.nstackwords $M _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.nstackwords) + 46)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxcores,_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxcores $M _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxtimers,_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxtimers $M _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE7receiveENSt3__14spanIKhLj4294967295EEEx.maxchanends,_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxchanends $M _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.nstackwords) + 8)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE16receive_announceERKNS0_15AnnounceMessageEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends $M _ZNSt3__1eqB8nn200100IhLj8EEEbRKNS_5arrayIT_XT0_EEES5_.maxchanends $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.nstackwords,((_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.nstackwords) + 2)
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxcores,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxcores $M 1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxtimers,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxtimers $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14is_from_masterERKNS0_13MessageHeaderE.maxchanends,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.nstackwords $M _ZN4padl3ptp17EarliestEstimator7on_syncExx.nstackwords $M memset.nstackwords) + 8)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxcores $M _ZN4padl3ptp17EarliestEstimator7on_syncExx.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxtimers $M _ZN4padl3ptp17EarliestEstimator7on_syncExx.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE12receive_syncERKNS0_16TimestampMessageEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxchanends $M _ZN4padl3ptp17EarliestEstimator7on_syncExx.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.nstackwords,((__misaligned_load.nstackwords $M memcpy.nstackwords) + 14)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxcores,__misaligned_load.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxtimers,__misaligned_load.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17receive_delay_reqERKNS0_13MessageHeaderEx.maxchanends,__misaligned_load.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.nstackwords,((_ZN4padl3ptp11interval_nsEaa.nstackwords $M _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.nstackwords $M _ZN4padl3ptp17EarliestEstimator8on_delayExx.nstackwords $M _ZNK4padl3ptp12PortIdentityeqERKS1_.nstackwords $M __misaligned_load.nstackwords) + 16)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxcores,_ZN4padl3ptp11interval_nsEaa.maxcores $M _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxcores $M _ZN4padl3ptp17EarliestEstimator8on_delayExx.maxcores $M _ZNK4padl3ptp12PortIdentityeqERKS1_.maxcores $M __misaligned_load.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxtimers,_ZN4padl3ptp11interval_nsEaa.maxtimers $M _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxtimers $M _ZN4padl3ptp17EarliestEstimator8on_delayExx.maxtimers $M _ZNK4padl3ptp12PortIdentityeqERKS1_.maxtimers $M __misaligned_load.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18receive_delay_respERKNS0_16DelayRespMessageE.maxchanends,_ZN4padl3ptp11interval_nsEaa.maxchanends $M _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxchanends $M _ZN4padl3ptp17EarliestEstimator8on_delayExx.maxchanends $M _ZNK4padl3ptp12PortIdentityeqERKS1_.maxchanends $M __misaligned_load.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.nstackwords $M _ZN4padl3ptp14CandidateTable6expireEx.nstackwords) + 6)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxcores $M _ZN4padl3ptp14CandidateTable6expireEx.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxtimers $M _ZN4padl3ptp14CandidateTable6expireEx.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4pollEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxchanends $M _ZN4padl3ptp14CandidateTable6expireEx.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZNK4padl3ptp14CandidateTable14longest_windowEv.nstackwords) + 4)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZNK4padl3ptp14CandidateTable14longest_windowEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZNK4padl3ptp14CandidateTable14longest_windowEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14poll_listeningEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZNK4padl3ptp14CandidateTable14longest_windowEv.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.nstackwords $M __memcpy_4.nstackwords) + 26)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxcores $M __memcpy_4.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxtimers $M __memcpy_4.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11poll_masterEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxchanends $M __memcpy_4.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.nstackwords $M _ZNK4padl3ptp9Candidate9is_recentExi.nstackwords) + 8)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxcores $M _ZNK4padl3ptp9Candidate9is_recentExi.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxtimers $M _ZNK4padl3ptp9Candidate9is_recentExi.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13poll_followerEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9lose_timeEv.maxchanends $M _ZNK4padl3ptp9Candidate9is_recentExi.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.nstackwords,2
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.maxcores,1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.maxtimers,0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4sentEx.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.nstackwords,((_ZNK4padl3ptp17EarliestEstimator3mapEv.nstackwords $M __memcpy_4.nstackwords) + 10)
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.maxcores,_ZNK4padl3ptp17EarliestEstimator3mapEv.maxcores $M __memcpy_4.maxcores $M 1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.maxtimers,_ZNK4padl3ptp17EarliestEstimator3mapEv.maxtimers $M __memcpy_4.maxtimers $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE4timeEx.maxchanends,_ZNK4padl3ptp17EarliestEstimator3mapEv.maxchanends $M __memcpy_4.maxchanends $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10is_settledEx.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE5stateEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6domainEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11grandmasterEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6masterEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10path_delayEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10last_errorEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.nstackwords,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.maxcores,1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.maxtimers,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9last_syncEv.maxchanends,0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.nstackwords,((_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.nstackwords $M __misaligned_load.nstackwords) + 14)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxcores,_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxcores $M __misaligned_load.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxtimers,_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxtimers $M __misaligned_load.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11PendingSync3addERKNS0_16TimestampMessageEx.maxchanends,_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxchanends $M __misaligned_load.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.nstackwords,0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxcores,1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxtimers,0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE18next_request_delayEv.maxchanends,0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.nstackwords,((__misaligned_store.nstackwords) + 8)
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxcores,__misaligned_store.maxcores $M 1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxtimers,__misaligned_store.maxtimers $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxchanends,__misaligned_store.maxchanends $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.nstackwords
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.nstackwords
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.nstackwords,((__misaligned_store.nstackwords) + 4)
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.maxcores
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.maxcores
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.maxcores,__misaligned_store.maxcores $M 1
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.maxtimers
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.maxtimers
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.maxtimers,__misaligned_store.maxtimers $M 0
	.globl	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.maxchanends
	.weak	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.maxchanends
	.set	_ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_portEv.maxchanends,__misaligned_store.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.nstackwords,((_ZN4padl3ptp17EarliestEstimator13change_masterEv.nstackwords $M __memcpy_4.nstackwords $M memset.nstackwords) + 266)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxcores,_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxcores $M __memcpy_4.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxtimers,_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxtimers $M __memcpy_4.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxchanends,_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxchanends $M __memcpy_4.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.nstackwords $M memcpy.nstackwords) + 8)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxcores $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9set_stateENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.nstackwords,((_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.nstackwords $M _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.nstackwords $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.nstackwords $M _ZNK4padl3ptp10MasterRankssERKS1_.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.nstackwords) + 24)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxcores,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxcores $M _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxcores $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxcores $M _ZNK4padl3ptp10MasterRankssERKS1_.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxtimers,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxtimers $M _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxtimers $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxtimers $M _ZNK4padl3ptp10MasterRankssERKS1_.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE10note_otherERKNS0_15AnnounceMessageEbx.maxchanends,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxchanends $M _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxchanends $M _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxchanends $M _ZNK4padl3ptp10MasterRankssERKS1_.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.nstackwords $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.nstackwords $M _ZNK4padl3ptp10MasterRankssERKS1_.nstackwords $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.nstackwords $M _ZNK4padl3ptp14CandidateTable4bestEx.nstackwords $M memcpy.nstackwords) + 22)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxcores $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxcores $M _ZNK4padl3ptp10MasterRankssERKS1_.maxcores $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxcores $M _ZNK4padl3ptp14CandidateTable4bestEx.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxtimers $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxtimers $M _ZNK4padl3ptp10MasterRankssERKS1_.maxtimers $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxtimers $M _ZNK4padl3ptp14CandidateTable4bestEx.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14refresh_masterERKNS0_15AnnounceMessageEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxchanends $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxchanends $M _ZNK4padl3ptp10MasterRankssERKS1_.maxchanends $M _ZNK4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE8own_rankEv.maxchanends $M _ZNK4padl3ptp14CandidateTable4bestEx.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.nstackwords,((_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.nstackwords $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.nstackwords $M _ZNK4padl3ptp14CandidateTable4bestEx.nstackwords) + 4)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxcores $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxcores $M _ZNK4padl3ptp14CandidateTable4bestEx.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxtimers $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxtimers $M _ZNK4padl3ptp14CandidateTable4bestEx.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE17leave_lost_masterEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE11follow_selfENS0_9PortStateEx.maxchanends $M _ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE6followERKNS0_9CandidateEx.maxchanends $M _ZNK4padl3ptp14CandidateTable4bestEx.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.nstackwords) + 20)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_delay_reqEv.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.nstackwords $M _ZN4padl3ptp12to_timestampEx.nstackwords $M _ZNK4padl3ptp17EarliestEstimator3mapEv.nstackwords $M _ZNK4padl3ptp7TimeMap2atEx.nstackwords $M memcpy.nstackwords) + 28)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxcores $M _ZN4padl3ptp12to_timestampEx.maxcores $M _ZNK4padl3ptp17EarliestEstimator3mapEv.maxcores $M _ZNK4padl3ptp7TimeMap2atEx.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M _ZN4padl3ptp12to_timestampEx.maxtimers $M _ZNK4padl3ptp17EarliestEstimator3mapEv.maxtimers $M _ZNK4padl3ptp7TimeMap2atEx.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE14make_follow_upEx.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M _ZN4padl3ptp12to_timestampEx.maxchanends $M _ZNK4padl3ptp17EarliestEstimator3mapEv.maxchanends $M _ZNK4padl3ptp7TimeMap2atEx.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.nstackwords,((_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.nstackwords $M _ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.nstackwords $M __misaligned_store.nstackwords $M memset.nstackwords) + 24)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxcores,_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxcores $M _ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxcores $M __misaligned_store.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxtimers,_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M _ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxtimers $M __misaligned_store.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEv.maxchanends,_ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_15AnnounceMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M _ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxchanends $M __misaligned_store.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.nstackwords) + 22)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE9make_syncEv.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16TimestampMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.nstackwords $M _ZN4padl3ptp12to_timestampEx.nstackwords $M _ZNK4padl3ptp17EarliestEstimator3mapEv.nstackwords $M _ZNK4padl3ptp7TimeMap2atEx.nstackwords $M memcpy.nstackwords $M memset.nstackwords) + 32)
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxcores $M _ZN4padl3ptp12to_timestampEx.maxcores $M _ZNK4padl3ptp17EarliestEstimator3mapEv.maxcores $M _ZNK4padl3ptp7TimeMap2atEx.maxcores $M memcpy.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxtimers $M _ZN4padl3ptp12to_timestampEx.maxtimers $M _ZNK4padl3ptp17EarliestEstimator3mapEv.maxtimers $M _ZNK4padl3ptp7TimeMap2atEx.maxtimers $M memcpy.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE15make_delay_respERKNS3_12DelayRequestE.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M _ZN4padl3ptp12_GLOBAL__N_18outgoingINS0_16DelayRespMessageEEENS0_15OutgoingMessageERKT_.maxchanends $M _ZN4padl3ptp12to_timestampEx.maxchanends $M _ZNK4padl3ptp17EarliestEstimator3mapEv.maxchanends $M _ZNK4padl3ptp7TimeMap2atEx.maxchanends $M memcpy.maxchanends $M memset.maxchanends $M 0
	.globl	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.nstackwords
	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.nstackwords
	.set	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.nstackwords,((_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords $M memcpy.nstackwords) + 18)
	.globl	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxcores
	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxcores
	.set	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxcores,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores $M memcpy.maxcores $M 1
	.globl	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxtimers
	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxtimers
	.set	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxtimers,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxchanends
	.weak	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxchanends
	.set	_ZZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEE13make_announceEvENKUlvE_clEv.maxchanends,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.nstackwords
	.weak	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.nstackwords
	.set	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.nstackwords,((memcmp.nstackwords) + 2)
	.globl	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxcores
	.weak	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxcores
	.set	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxcores,memcmp.maxcores $M 1
	.globl	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxtimers
	.weak	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxtimers
	.set	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxtimers,memcmp.maxtimers $M 0
	.globl	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxchanends
	.weak	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxchanends
	.set	_ZNSt3__124__constexpr_memcmp_equalB8nn200100IhhEEbPKT_PKT0_NS_15__element_countE.maxchanends,memcmp.maxchanends $M 0
	.globl	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.nstackwords
	.weak	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.nstackwords
	.set	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.nstackwords,((_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.nstackwords) + 6)
	.globl	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxcores
	.weak	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxcores
	.set	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxcores,_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxcores $M 1
	.globl	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxtimers
	.weak	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxtimers
	.set	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxtimers,_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxtimers $M 0
	.globl	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxchanends
	.weak	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxchanends
	.set	_ZNSt3__1ssB8nn200100IhLj8EEEDTclL_ZNS_17__synth_three_wayB8nn200100EEclsr3stdE7declvalIRT_EEclsr3stdE7declvalIS2_EEEERKNS_5arrayIS1_XT0_EEES7_.maxchanends,_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxchanends $M 0
	.globl	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.nstackwords
	.weak	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.nstackwords
	.set	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.nstackwords,6
	.globl	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxcores
	.weak	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxcores
	.set	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxcores,1
	.globl	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxtimers
	.weak	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxtimers
	.set	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxtimers,0
	.globl	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxchanends
	.weak	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxchanends
	.set	_ZNSt3__145__lexicographical_compare_three_way_fast_pathB8nn200100IPKhS2_NS_17__synth_three_wayB8nn200100MUlTyTyRKT_RKT0_E_EEEDTclfp3_defp_defp1_EES4_S4_S7_S7_RT1_.maxchanends,0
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
	.globl	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.nstackwords
	.weak	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.nstackwords
	.set	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.nstackwords,((_ZNSt3__110error_codeC2B8nn200100Ev.nstackwords) + 4)
	.globl	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxcores
	.weak	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxcores
	.set	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxcores,_ZNSt3__110error_codeC2B8nn200100Ev.maxcores $M 1
	.globl	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxtimers
	.weak	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxtimers
	.set	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxtimers,_ZNSt3__110error_codeC2B8nn200100Ev.maxtimers $M 0
	.globl	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxchanends
	.weak	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxchanends
	.set	_ZN9statusbar33BufferSerializerBuilderWithBufferC2ENSt3__14spanIhLj4294967295EEE.maxchanends,_ZNSt3__110error_codeC2B8nn200100Ev.maxchanends $M 0
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords,((_ZN9statusbar13MutableBuffer17advance_uncheckedEj.nstackwords $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.nstackwords $M memcpy.nstackwords) + 4)
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores,_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxcores $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers,_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxtimers $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16TimestampMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends,_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxchanends $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZNSt3__110error_codeC2B8nn200100Ev.nstackwords
	.weak	_ZNSt3__110error_codeC2B8nn200100Ev.nstackwords
	.set	_ZNSt3__110error_codeC2B8nn200100Ev.nstackwords,((_ZNSt3__115system_categoryEv.nstackwords) + 2)
	.globl	_ZNSt3__110error_codeC2B8nn200100Ev.maxcores
	.weak	_ZNSt3__110error_codeC2B8nn200100Ev.maxcores
	.set	_ZNSt3__110error_codeC2B8nn200100Ev.maxcores,_ZNSt3__115system_categoryEv.maxcores $M 1
	.globl	_ZNSt3__110error_codeC2B8nn200100Ev.maxtimers
	.weak	_ZNSt3__110error_codeC2B8nn200100Ev.maxtimers
	.set	_ZNSt3__110error_codeC2B8nn200100Ev.maxtimers,_ZNSt3__115system_categoryEv.maxtimers $M 0
	.globl	_ZNSt3__110error_codeC2B8nn200100Ev.maxchanends
	.weak	_ZNSt3__110error_codeC2B8nn200100Ev.maxchanends
	.set	_ZNSt3__110error_codeC2B8nn200100Ev.maxchanends,_ZNSt3__115system_categoryEv.maxchanends $M 0
	.globl	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.nstackwords
	.weak	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.nstackwords
	.set	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.nstackwords,((_ZN9statusbar15make_error_codeENS_11BufferErrorE.nstackwords) + 4)
	.globl	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxcores
	.weak	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxcores
	.set	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxcores,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxcores $M 1
	.globl	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxtimers
	.weak	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxtimers
	.set	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxtimers,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxtimers $M 0
	.globl	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxchanends
	.weak	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxchanends
	.set	_ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxchanends,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxchanends $M 0
	.globl	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.nstackwords
	.weak	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.nstackwords
	.set	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.nstackwords,0
	.globl	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxcores
	.weak	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxcores
	.set	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxcores,1
	.globl	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxtimers
	.weak	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxtimers
	.set	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxtimers,0
	.globl	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxchanends
	.weak	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxchanends
	.set	_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxchanends,0
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords,((_ZN9statusbar13MutableBuffer17advance_uncheckedEj.nstackwords $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.nstackwords $M memcpy.nstackwords) + 4)
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores,_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxcores $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers,_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxtimers $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp16DelayRespMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends,_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxchanends $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.nstackwords,((_ZN9statusbar13MutableBuffer17advance_uncheckedEj.nstackwords $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.nstackwords $M memcpy.nstackwords) + 4)
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxcores,_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxcores $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxtimers,_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxtimers $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends
	.weak	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends
	.set	_ZN9statusbar23BufferSerializerBuilder6appendIN4padl3ptp15AnnounceMessageEQsr6traitsE9WireValueIT_EEERS0_RKS5_.maxchanends,_ZN9statusbar13MutableBuffer17advance_uncheckedEj.maxchanends $M _ZNSt3__110error_codeaSB8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEERS0_S5_.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.nstackwords,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.nstackwords
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxcores
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxtimers
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC1ERKNS0_11ClockConfigEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_18AveragingEstimatorEEC2ERKNS0_11ClockConfigEx.maxchanends
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.nstackwords
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.nstackwords
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.nstackwords,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.nstackwords
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.maxcores
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.maxcores
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.maxcores,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxcores
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.maxtimers
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.maxtimers
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.maxtimers,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxtimers
	.globl	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.maxchanends
	.weak	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.maxchanends
	.set	_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC1ERKNS0_11ClockConfigEx.maxchanends,_ZN4padl3ptp13OrdinaryClockINS0_17EarliestEstimatorEEC2ERKNS0_11ClockConfigEx.maxchanends
